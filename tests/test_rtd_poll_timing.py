"""Deterministic SYSTEM polling and temperature source tests."""
from collections import deque
from unittest import TestCase
from unittest.mock import Mock, patch

from zpnet.processes.system import rtd, temperature


def rtd_reading(seq, **changes):
    return {"schema": "PT1000_MAX31865_V1", "source": "TEENSY.SPI1.MAX31865",
            "sample_sequence": seq, "sampled_at_ms32": seq * 1000, "age_ms": 0,
            "status": "OK", "errors": 0, "temperature_c": 35.0, **changes}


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
        reading = {"status": "OK", "source": "PI.I2C1.BME280.0x77", "age_ms": 0,
                   "raw_temperature_c": 32.0, "temperature_c": 32.0}
        with (patch.object(temperature.time, "monotonic", return_value=10.0),
              patch.dict(temperature._READINGS, receiver=reading),
              patch.dict(temperature._OBSERVED_AT, receiver=10.0),
              patch.dict(temperature._LAST_KEY, rtd=None),
              patch.dict(temperature._SAMPLES, rtd=deque(maxlen=30))):
            for seq, status, temp in ((1, "OK", 28), (1, "RTD_FAULT", None), (2, "OK", 30)):
                rtd._accept_reading(rtd_reading(seq, status=status, temperature_c=temp,
                                                resistance_ohms=1100), 10.0)
                context = temperature.build_temperature_context()
                pd = context["environment"]["pd"]
                self.assertEqual(pd["source"], "PI.I2C1.BME280.0x77")
                self.assertEqual(context["temperature"]["temperature_c"], 32)
                self.assertNotIn("heater", pd)
                self.assertNotIn("heater", context["rtd"])
                self.assertEqual(context["rtd"]["status"], status)
                self.assertEqual(context["rtd"].get("temperature_c"), temp)
                self.assertEqual(context["rtd"].get("raw_temperature_c"), temp)

            temperature._READINGS["receiver"] = {"status": "UNAVAILABLE"}
            self.assertEqual(temperature.build_sensor_status("receiver")["status"], "UNAVAILABLE")
            self.assertEqual(temperature.build_temperature_context()["temperature"]["status"],
                             "UNAVAILABLE")

    def test_response_transport_delay_still_expires_rtd_reading(self):
        with (patch.object(temperature.time, "monotonic", return_value=103.1),
              patch.dict(temperature._READINGS), patch.dict(temperature._OBSERVED_AT),
              patch.dict(temperature._LAST_KEY), patch.dict(temperature._SAMPLES, rtd=Mock())):
            rtd._accept_reading(rtd_reading(1, resistance_ohms=1100), 100)
            self.assertEqual(rtd.build_rtd_status()["status"], "STALE")
