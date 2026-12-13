"""Exercise the real PHOTONS thermostat with a simulated GPIO and monotonic clock."""

from pathlib import Path
from threading import Event, Thread
from unittest import TestCase
from unittest.mock import MagicMock, Mock, call, patch

from zpnet.processes.photons import optical_heater as control
from zpnet.shared.display_format import optical_heater_text
from zpnet.shared.pi_pins import OPTICAL_FAN_PWM, OPTICAL_FAN_TACH, OPTICAL_HEATER_EN


def rtd_reading(seq, temp=22.0, **changes):
    return {"schema": "PT1000_MAX31865_V1", "source": "TEENSY.SPI1.MAX31865",
            "sample_sequence": seq, "sampled_at_ms32": seq * 1000, "age_ms": 0,
            "status": "OK", "errors": 0, "raw_temperature_c": temp,
            "temperature_c": 35.0, **changes}


def reading(seq, temp=22.0, **changes):
    return {"schema": "BME280_V1", "source": "PI.I2C1.BME280.0x77",
            "sample_sequence": seq, "sampled_at_monotonic_ms": seq * 1000, "age_ms": 0,
            "status": "OK", "read_fail_count": 0, "raw_temperature_c": temp,
            "temperature_c": 35.0, **changes}


class HeaterTest(TestCase):
    def setUp(self):
        self.now = 0
        self.h = control.OpticalHeater(lambda: self.now)
        self.relay = Mock()
        with patch.object(control, "HeaterRelay", return_value=self.relay):
            self.h.open()
        self.addCleanup(self.h.close)

    def advance(self, temp, seconds=1):
        for _ in range(seconds):
            self.now += 1
            self.h.observe(reading(int(self.now), temp), self.now)

    def arm(self, target=29.5):
        return self.h.target(target, arm=True)

    def heating(self):
        self.now = 30
        self.advance(21)
        self.assertEqual(self.arm()["status"], "HEATING")

    def test_boot_raw_hysteresis_and_minimum_off(self):
        self.assertEqual(self.h.snapshot()["status"], "OFF")
        self.assertFalse(self.arm()["armed"])
        self.advance(21)
        for target in (14.99, 40.01):
            self.assertFalse(self.arm(target)["armed"])
        self.assertEqual(self.arm()["status"], "HOLD")
        self.advance(21, 28)
        self.relay.write.assert_not_called()
        self.advance(29.45)
        self.advance(29.49, 10)
        self.assertTrue(self.h.snapshot()["relay_on"])
        self.advance(29.5)
        self.assertEqual(self.h.snapshot()["status"], "HOLD")
        self.advance(29.4, 10)
        self.h.stop()
        self.assertFalse(self.arm()["relay_on"])
        self.advance(29.45, 19)
        self.assertFalse(self.h.snapshot()["relay_on"])
        self.advance(29.45)
        self.assertTrue(self.h.snapshot()["relay_on"])
        self.assertEqual(self.h.target(29)["status"], "HOLD")
        self.assertEqual(self.relay.write.call_args_list,
                         [call(True), call(False), call(True), call(False)])

    def test_overtemp_latches_but_data_faults_suspend_until_new_sample(self):
        self.heating()
        self.advance(42)
        self.assertEqual(self.arm()["status"], "OVERTEMP")
        self.advance(21, 35)
        self.assertEqual(self.h.target(30)["status"], "OVERTEMP")
        self.assertTrue(self.arm()["relay_on"])
        for change in ({"status": "UNAVAILABLE"}, {"raw_temperature_c": float("nan")},
                       {"heater": {}}, {"age_ms": -1}, {"source": "wrong"}):
            self.h.observe(reading(self.now + 1, **change), self.now)
            self.assertEqual(self.h.snapshot()["status"], "PD_FAULT")
            self.assertTrue(self.h.snapshot()["armed"])
            self.assertFalse(self.h.snapshot()["relay_on"])
            self.advance(21, 31)
            self.assertTrue(self.h.snapshot()["relay_on"])
        self.assertFalse(self.h.target(42)["armed"])

    def test_duplicate_age_latency_and_late_recovery(self):
        self.heating()
        self.now += 2
        self.h.observe(reading(31, 21), self.now)
        self.now += 1.01
        self.h.observe(reading(32), self.now)
        self.assertEqual(self.h.snapshot()["status"], "HOLD")
        self.assertTrue(self.h.snapshot()["armed"])
        self.assertFalse(self.h.snapshot()["relay_on"])
        self.h.observe(reading(33, age_ms=2850), self.now - 0.2)
        self.assertEqual(self.h.snapshot()["status"], "PD_STALE")
        self.assertTrue(self.h.snapshot()["armed"])
        self.assertFalse(self.h.snapshot()["relay_on"])
        # Repeated or expired evidence does not resume heat.
        self.h.observe(reading(33, age_ms=2850), self.now)
        self.assertEqual(self.h.snapshot()["status"], "PD_STALE")
        self.advance(21, 29)
        self.assertEqual(self.h.snapshot()["status"], "HOLD")
        self.advance(21, 2)
        self.assertEqual(self.h.snapshot()["status"], "HEATING")

    def test_stale_pause_retains_target_and_stop_cancels_recovery(self):
        self.heating()
        self.now += 3.01
        self.h.observe({"status": "STALE"}, self.now)
        before = self.h.snapshot(diagnostics=True)
        self.assertEqual(before["status"], "PD_STALE")
        self.assertEqual(before["target_c"], 29.5)
        self.assertTrue(before["armed"])
        self.assertFalse(before["relay_on"])
        trip = before["temperature_watchdog"]["last_stale_trip"]
        self.now += 4
        self.h.observe({"status": "STALE"}, self.now)
        self.assertEqual(self.h.snapshot(diagnostics=True)["temperature_watchdog"]["last_stale_trip"], trip)
        edited = self.h.target(32)
        self.assertTrue(edited["armed"])
        self.assertEqual(edited["target_c"], 32)
        self.assertFalse(edited["relay_on"])
        self.h.stop()
        self.assertFalse(self.arm()["armed"])
        self.advance(21, 31)
        self.assertFalse(self.h.snapshot()["armed"])
        self.assertFalse(self.h.snapshot()["relay_on"])
        self.assertTrue(self.arm()["relay_on"])

    def test_real_fault_during_stale_pause_cancels_recovery(self):
        self.heating()
        self.now += 4
        self.h.observe({"status": "STALE"}, self.now)
        self.assertTrue(self.h.snapshot()["armed"])
        self.h.observe(reading(int(self.now), temp=42), self.now)
        self.assertEqual(self.h.snapshot()["status"], "OVERTEMP")
        self.assertFalse(self.h.snapshot()["armed"])
        self.advance(21, 35)
        self.assertFalse(self.h.snapshot()["relay_on"])
        self.assertFalse(self.h.snapshot()["armed"])

    def test_system_restart_and_reordered_conversion(self):
        self.now = 32
        self.h.observe(reading(50, sampled_at_monotonic_ms=32000), self.now)
        self.assertTrue(self.arm()["relay_on"])
        self.now += 1
        self.h.observe(reading(1, sampled_at_monotonic_ms=33000), self.now)
        self.assertTrue(self.h.snapshot()["relay_on"])
        self.h.observe(reading(99, sampled_at_monotonic_ms=31000), self.now)
        self.assertEqual(self.h.snapshot()["status"], "PD_FAULT")
        self.assertFalse(self.h.snapshot()["relay_on"])
        self.assertTrue(self.h.snapshot()["armed"])
        self.now += 1
        self.h.observe(reading(2, sampled_at_monotonic_ms=34000, read_fail_count=1), self.now)
        self.assertEqual(self.h.snapshot()["status"], "HOLD")

    def test_legacy_rtd_can_never_drive_heater(self):
        self.heating()
        self.h.observe(rtd_reading(99), self.now)
        self.assertEqual(self.h.snapshot()["status"], "PD_FAULT")
        self.assertFalse(self.h.snapshot()["relay_on"])
        self.assertTrue(self.h.snapshot()["armed"])

    def test_changed_value_under_same_identity_cannot_keep_heat_on(self):
        self.heating()
        self.h.observe(reading(31, 42), self.now)
        self.assertEqual(self.h.snapshot()["status"], "OVERTEMP")
        self.assertFalse(self.h.snapshot()["relay_on"])

    def test_gpio_fault_never_reports_unknown_as_off(self):
        self.heating()
        self.relay.write.side_effect = OSError("GPIO lost")
        result = self.h.stop()
        self.assertIsNone(result["relay_on"])
        self.assertIn("CMD UNKNOWN", optical_heater_text(result))
        self.assertFalse(self.arm()["armed"])
        self.relay.write.side_effect = None
        self.assertIs(self.h.stop()["relay_on"], False)
        self.assertEqual(self.arm()["status"], "HOLD")

    def test_write_high_failure_forces_low_and_requires_rearm(self):
        self.now = 40
        self.advance(21)
        self.relay.write.side_effect = [OSError("failed"), None]
        self.assertEqual(self.arm()["status"], "GPIO_FAULT")
        self.assertEqual(self.relay.write.call_args_list, [call(True), call(False)])
        self.advance(21, 31)
        self.assertFalse(self.h.snapshot()["armed"])

    def test_blocked_rpc_cannot_hold_relay_high(self):
        self.heating()
        blocked, release, low = Event(), Event(), Event()
        self.relay.write.side_effect = lambda on: None if on else low.set()

        def exchange(**kwargs):
            blocked.set()
            release.wait(3)
            return {"success": True, "payload": reading(32)}

        poll = Thread(target=self.h._poll, args=(exchange,))
        guard = Thread(target=self.h._watchdog)
        poll.start()
        guard.start()
        try:
            self.assertTrue(blocked.wait(1))
            self.now += 3.01
            self.assertTrue(low.wait(1))
            self.assertEqual(self.h.snapshot()["status"], "PD_STALE")
            self.assertTrue(self.h.snapshot()["armed"])
        finally:
            self.h.close()
            release.set()
            poll.join(2)
            guard.join(2)
        self.assertFalse(self.h.snapshot()["armed"])

    def test_shutdown_and_no_chatter(self):
        self.now = 40
        self.advance(29.5)
        self.arm()
        for n in range(600):
            self.advance(29.48 if n % 2 else 29.51)
        self.relay.write.assert_not_called()
        self.advance(28)
        self.h.close()
        self.assertEqual(self.relay.mock_calls, [call.write(True), call.write(False), call.close()])
        self.assertFalse(self.arm()["armed"])


class RelayTest(TestCase):
    def test_exclusive_low_acquisition_only_claims_heater(self):
        gpio, line = MagicMock(), MagicMock()
        chip = gpio.Chip.return_value.__enter__.return_value
        chip.get_info.return_value.num_lines = 54
        chip.get_line_info.return_value.name = "GPIO27"
        self.assertEqual((OPTICAL_HEATER_EN, OPTICAL_FAN_PWM, OPTICAL_FAN_TACH), (27, 13, 6))
        with (patch.dict("sys.modules", {"gpiod": gpio, "gpiod.line": line}),
              patch.object(Path, "glob", return_value=[Path("/dev/gpiochip4")])):
            relay = control.HeaterRelay()
            chip.get_line_info.return_value.name = "unrelated"
            with self.assertRaises(RuntimeError):
                control.HeaterRelay()
        gpio.LineSettings.assert_called_once_with(direction=line.Direction.OUTPUT,
                                                  output_value=line.Value.INACTIVE)
        chip.request_lines.assert_called_once_with(consumer="zpnet-photons-heater",
                                                   config={27: gpio.LineSettings.return_value})
        relay.write(True)
        relay.write(False)
        relay.close()
        self.assertEqual(chip.request_lines.return_value.mock_calls, [
            call.set_value(27, line.Value.ACTIVE), call.set_value(27, line.Value.INACTIVE), call.release()])

    def test_gpio_unavailable_fails_closed(self):
        h = control.OpticalHeater()
        with (patch.object(control, "HeaterRelay", side_effect=OSError("busy")),
              self.assertLogs(level="ERROR")):
            h.open()
        self.assertEqual(h.target(29.5, arm=True)["status"], "GPIO_FAULT")
        self.assertIsNone(h.stop()["relay_on"])
