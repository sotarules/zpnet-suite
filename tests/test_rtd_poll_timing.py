"""Deterministic timing tests. No real RTD, GPIO, RPC or heater."""
from collections import deque
from unittest import TestCase
from unittest.mock import Mock, patch

from tests.test_optical_heater_control import reading, rtd_reading
from zpnet.processes.photons import optical_heater
from zpnet.processes.system import rtd, temperature


class EndOfTrace(Exception):
    pass


class RtdPollTest(TestCase):
    def run_trace(self, events):
        # Each event supplies the conversion number, age reported by the
        # Teensy and round trip time. Stop after the last scheduled sleep.
        now = 100.0
        delays = []
        replies = iter(events)

        def request(**kwargs):
            nonlocal now
            self.assertEqual(kwargs["command"], "RTD_REPORT")
            seq, age, duration = next(replies)
            now += duration
            if seq is None:
                raise TimeoutError("simulated missing reply")
            return {"success": True, "payload": rtd_reading(
                seq, age_ms=age, resistance_ohms=1100, temperature_c=28.125)}

        def wait(delay):
            nonlocal now
            delays.append(round(delay, 3))
            if len(delays) == len(events):
                raise EndOfTrace()
            now += delay

        with (patch("zpnet.processes.processes.send_command", side_effect=request),
              patch.object(rtd.time, "sleep", side_effect=wait),
              patch.object(rtd.time, "monotonic", side_effect=lambda: now),
              patch.object(rtd, "accept_temperature") as accept,
              self.assertRaises(EndOfTrace)):
            rtd.rtd_monitor()
        return delays, accept.call_args_list

    def test_poll_just_before_conversion_recovers_phase_and_preserves_age(self):
        delays, calls = self.run_trace([(1, 950, .03), (2, 200, .03), (3, 100, .03)])
        self.assertEqual(delays, [.22, .87, .97])
        self.assertEqual([c.args[1]["age_ms"] for c in calls], [950, 200, 100])
        self.assertAlmostEqual(calls[1].args[3], 100.25)

    def test_only_one_advance_per_key_and_no_retry_burst(self):
        delays, calls = self.run_trace([(1, 970, 0), (1, 1220, 0), (1, 2220, 0),
                                        (1, 3220, 0), (None, 0, .2), (2, 840, 1.2)])
        self.assertEqual(delays, [.25, 1, 1, 1, .8, .05])
        self.assertEqual(calls[4].args[1]["status"], "UNAVAILABLE")

    def test_probe_fault_and_recovery_do_not_change_pd_authority(self):
        heater = {"schema": "PHOTONS_OPTICAL_HEATER_V1", "owner": "PI.PHOTONS",
                  "status": "HOLD", "armed": True, "relay_on": False,
                  "relay_state_ms": 1000, "target_c": 32.0}
        with (patch.object(temperature.time, "monotonic", return_value=10.0),
              patch.dict(temperature._READINGS, receiver=reading(10, 32, temperature_c=32)),
              patch.dict(temperature._OBSERVED_AT, receiver=10.0),
              patch.dict(temperature._LAST_KEY, rtd=None),
              patch.dict(temperature._SAMPLES, rtd=deque(maxlen=30)),
              patch.object(temperature, "_PI_HEATER", None)):
            for seq, status, temp in ((1, "OK", 28), (1, "RTD_FAULT", None), (2, "OK", 30)):
                rtd._accept_reading(rtd_reading(seq, status=status, temperature_c=temp,
                                                resistance_ohms=1100), 10.0)
                pd = temperature.exchange_heater(heater, 10.0)
                context = temperature.build_temperature_context()
                self.assertEqual(pd["source"], "PI.I2C1.BME280.0x77")
                self.assertEqual(context["temperature"]["temperature_c"], 32)
                self.assertEqual(context["environment"]["pd"]["heater"], heater)
                self.assertNotIn("heater", context["rtd"])
                self.assertEqual(context["rtd"]["status"], status)
                self.assertEqual(context["rtd"].get("temperature_c"), temp)
                self.assertEqual(context["rtd"].get("raw_temperature_c"), temp)

            temperature._READINGS["receiver"] = {"status": "UNAVAILABLE"}
            self.assertEqual(temperature.exchange_heater(heater, 10.0)["status"], "UNAVAILABLE")
            self.assertEqual(temperature.build_temperature_context()["temperature"]["status"],
                             "UNAVAILABLE")

    def test_response_transport_delay_still_expires_rtd_reading(self):
        with (patch.object(temperature.time, "monotonic", return_value=103.1),
              patch.dict(temperature._READINGS), patch.dict(temperature._OBSERVED_AT),
              patch.dict(temperature._LAST_KEY), patch.dict(temperature._SAMPLES, rtd=Mock())):
            rtd._accept_reading(rtd_reading(1, resistance_ohms=1100), 100)
            self.assertEqual(rtd.build_rtd_status()["status"], "STALE")


class WatchdogTest(TestCase):
    def setUp(self):
        self.now = 0.0
        self.control = optical_heater.OpticalHeater(lambda: self.now)
        with patch.object(optical_heater, "HeaterRelay") as gpio:
            self.control.open()
            self.output = gpio.return_value
        self.addCleanup(self.control.close)
        self.now = 31.0
        self.control.observe(reading(1), self.now)
        self.assertTrue(self.control.target(32, arm=True)["relay_on"])

    def test_period_includes_time_spent_in_exchange(self):
        for duration, expected in ((.16, .34), (.75, .05)):
            def exchange(send):
                self.now += duration

            with (patch.object(self.control, "poll_once", side_effect=exchange),
                  patch.object(self.control._closed, "wait", side_effect=EndOfTrace) as wait,
                  self.assertRaises(EndOfTrace)):
                self.control._poll(None)
            self.assertAlmostEqual(wait.call_args.args[0], expected)

    def test_pause_records_expired_sample_and_resumes_after_rest(self):
        self.now = 33.5
        self.control.observe(reading(1), self.now)
        self.now = 34.125
        self.control.observe(reading(4, age_ms=125), self.now)
        self.output.write.assert_called_with(False)
        self.assertNotIn("temperature_watchdog", self.control.snapshot())
        state = self.control.snapshot(diagnostics=True)
        self.assertEqual(state["status"], "HOLD")
        self.assertTrue(state["armed"])
        self.assertFalse(state["relay_on"])
        timing = state["temperature_watchdog"]
        self.assertEqual(timing["maximum_age_ms"], 3000)
        self.assertEqual((timing["sample_sequence"], timing["sample_age_ms"]), (4, 125))
        trip = timing["last_stale_trip"]
        self.assertEqual((trip["sample_sequence"], trip["sample_age_ms"], trip["since_exchange_ms"]),
                         (1, 3125, 625))
        self.assertTrue(trip["tripped_at_utc"].endswith("Z"))
        for seq in range(5, 34):
            self.now += 1
            self.control.observe(reading(seq), self.now)
            self.assertFalse(self.control.snapshot()["relay_on"])
        self.now += 1
        self.control.observe(reading(34), self.now)
        self.assertTrue(self.control.snapshot()["armed"])
        self.assertTrue(self.control.snapshot()["relay_on"])
        self.assertEqual(self.control.snapshot(diagnostics=True)["temperature_watchdog"]["last_stale_trip"], trip)

    def test_sensor_fault_waits_for_new_conversion_and_overtemperature_disarms(self):
        self.now += 1
        self.control.observe({"status": "UNAVAILABLE"}, self.now)
        self.assertEqual(self.control.snapshot()["status"], "PD_FAULT")
        self.assertTrue(self.control.snapshot()["armed"])
        self.assertFalse(self.control.snapshot()["relay_on"])
        # Cached conversion cannot clear an intervening failure.
        self.control.observe(reading(1), self.now)
        self.assertEqual(self.control.snapshot()["status"], "PD_FAULT")
        self.now += 31
        self.control.observe(reading(2), self.now)
        self.assertTrue(self.control.snapshot()["relay_on"])
        self.now += 1
        self.control.observe(reading(3, temp=42), self.now)
        self.assertEqual(self.control.snapshot()["status"], "OVERTEMP")
        self.assertFalse(self.control.snapshot()["armed"])
        self.assertFalse(self.control.snapshot()["relay_on"])
