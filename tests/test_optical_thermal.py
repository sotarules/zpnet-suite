"""Deterministic closed-loop tests with the real heater controller and fake PWM."""

from threading import Event
from zpnet.shared.display_format import optical_summary
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch

from tests.test_optical_heater_control import reading
from zpnet.processes.photons import core, optical_heater, optical_thermal
from zpnet.processes.photons.optical_thermal import (
    OpticalThermalServo, ThermalAutoIntent, ThermalTrend,
)


class Fan:
    def __init__(self, relay, duty=0):
        self.relay = relay
        self.duty = duty
        self.error = None
        self.writes = []

    def snapshot(self):
        return {"duty_percent": self.duty, "pwm_error": self.error}

    def control(self, duty=None):
        if duty is not None:
            self.writes.append(duty)
            if duty and self.relay.on:
                raise AssertionError("fan enabled while heater HIGH")
            if not self.error:
                self.duty = duty
        return self.snapshot()


class Relay:
    def __init__(self):
        self.on = False
        self.fan = None

    def write(self, on):
        if on and self.fan.duty != 0:
            raise AssertionError("heater HIGH while fan enabled")
        self.on = on

    def close(self):
        pass


class ThermalTest(TestCase):
    def setUp(self):
        self.now = 60
        self.relay = Relay()
        self.heater = optical_heater.OpticalHeater(lambda: self.now)
        with patch.object(optical_heater, "HeaterRelay", return_value=self.relay):
            self.heater.open()
        self.addCleanup(self.heater.close)
        self.fan = Fan(self.relay)
        self.relay.fan = self.fan
        self.servo = OpticalThermalServo(self.heater, self.fan, lambda: self.now)
        self.now += 31
        self.heater.observe(reading(self.now, temp=31), self.now)

    def advance(self, temp, seconds=1):
        result = None
        for _ in range(seconds):
            self.now += 1
            self.heater.observe(reading(self.now, temp=temp), self.now)
            result = self.servo.tick()
            self.assertFalse(self.relay.on and self.fan.duty)
        return result

    def test_trend_ignores_duplicate_and_restart(self):
        t = ThermalTrend()
        for i in range(31):
            t.add((i, 0xfffffff0 + 1000*i), 32 - i * .01)
        t.add(t.key, 10)  # Do not count a repeated sample.
        current, rate = t.estimate()
        self.assertAlmostEqual(current, 31.72, places=6)
        self.assertAlmostEqual(rate, -.6, places=6)
        t.add((1, t.key[1] + 1000), 32)
        self.assertEqual(t.estimate(), (32, None))

    def test_pid_power_is_not_a_pad_command(self):
        self.assertEqual(self.servo.start(32)["status"], "AUBER_ON")
        for t in (30, 32.1, 33, 34.99, 32, 31):
            self.assertEqual(self.advance(t, 12)["status"], "AUBER_ON")
        self.servo.retarget(29)
        self.assertEqual(self.servo.start(29)["status"], "AUBER_ON")
        self.assertEqual(self.fan.writes, [])
        pd = {"heater": self.heater.snapshot()}
        self.assertEqual(optical_summary({}, fallback_pd=pd)["heater"], "PID ON")
        self.servo.cancel()
        self.heater.target(29, arm=True)
        self.advance(32, 40)
        self.assertFalse(self.relay.on)  # Manual thermostat still honors target.

    def test_cutoff_precedes_fan_tick_and_recovery_obeys_coast(self):
        self.servo.start(32)
        self.now += 1
        self.heater.observe(reading(self.now, temp=35), self.now)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 0)
        self.assertEqual(self.servo.tick()["status"], "COOLING")
        self.assertEqual(self.fan.duty, 100)
        self.advance(33.51, 35)
        self.assertEqual(self.servo.start(32)["status"], "COOLING")
        self.assertEqual(self.advance(33.5)["status"], "POWER_WAIT")
        self.assertEqual(self.fan.writes, [100, 0])
        self.advance(34, 19)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.advance(34)["status"], "AUBER_ON")

    def test_trip_between_ticks_is_not_lost(self):
        self.servo.start(32)
        for temp in (35.2, 34.8):
            self.now += 1
            self.heater.observe(reading(self.now, temp=temp), self.now)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.servo.tick()["status"], "COOLING")
        self.assertEqual(self.fan.duty, 100)

    def test_repeated_start_during_pause_preserves_auto(self):
        intent = self.use_saved_intent()
        self.servo.start(32)
        self.now += 4
        self.assertEqual(self.servo.start(32)["status"], "PD_STALE")
        self.assertTrue(intent.enabled())
        self.assertFalse(self.relay.on)
        self.assertEqual(self.advance(32, 31)["status"], "AUBER_ON")

    def test_short_trip_respects_relay_rest(self):
        self.servo.start(32)
        self.advance(35)
        self.advance(33, 29)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.advance(33)["status"], "AUBER_ON")

    def test_stale_pause_recovers_but_stop_and_actual_fault_do_not(self):
        self.advance(30)
        self.servo.start(31)
        self.assertTrue(self.relay.on)
        self.now += 4
        state = self.servo.tick()
        self.assertEqual(state["status"], "PD_STALE")
        self.assertTrue(state["enabled"])
        self.assertFalse(self.relay.on)
        self.advance(30, 40)
        self.assertTrue(self.relay.on)
        self.servo.stop()
        self.advance(30, 50)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 0)
        self.servo.start(31)
        self.advance(42)
        self.assertFalse(self.servo.snapshot()["enabled"])
        self.assertEqual(self.heater.snapshot()["status"], "OVERTEMP")
        self.advance(30, 50)
        self.assertFalse(self.relay.on)

    def test_fan_fault_cancels_heat_authority_and_requires_start(self):
        self.advance(32)
        self.servo.start(31)
        self.fan.error = "PWM lost"
        state = self.servo.tick()
        self.assertEqual(state["status"], "FAULT")
        self.assertFalse(state["enabled"])
        self.assertFalse(self.heater.snapshot()["armed"])
        self.fan.error = None
        self.advance(30, 100)
        self.assertFalse(self.relay.on)

    def test_retarget_manual_override_and_stop_bypass_acquisition_guards(self):
        self.advance(32)
        enabled = Event()
        enabled.set()
        target = Mock()
        target.settings.return_value = {"target_c": 31}
        target.configure.return_value = {"target_c": 30.5}
        with (patch.object(core, "_heater", self.heater),
              patch.object(core, "_fan", self.fan),
              patch.object(core, "_thermal_servo", self.servo),
              patch.object(core, "_subsystem_enabled", enabled),
              patch.object(core, "_temperature_target", target)):
            self.assertTrue(core.cmd_thermal_start({})["success"])
            self.assertTrue(core.cmd_temperature_target({"target_c": 30.5})["success"])
            self.assertEqual(self.servo.snapshot()["target_c"], 30.5)
            self.assertTrue(core.cmd_fan_speed({"percent": 25})["success"])
            self.assertFalse(self.servo.snapshot()["enabled"])
            self.assertEqual(self.fan.duty, 25)
            self.assertFalse(self.heater.snapshot()["armed"])
            self.assertTrue(core.cmd_thermal_start({})["success"])
            with (patch.object(core, "_hard_failure_active", return_value=True),
                  patch.object(core, "_stats_reset_in_progress") as reset):
                reset.is_set.return_value = True
                self.assertTrue(core.COMMANDS["THERMAL_STOP"]({})["success"])
            self.assertFalse(self.servo.snapshot()["enabled"])
            self.assertEqual(self.fan.duty, 0)
            self.assertFalse(self.relay.on)

    def test_refuses_start_without_fresh_temperature(self):
        self.now += 5
        state = self.servo.start(31)
        self.assertEqual(state["status"], "FAULT")
        self.assertFalse(state["enabled"])
        self.assertFalse(self.relay.on)

    def test_running_fan_pause_and_resume_on_fresh_sample(self):
        self.fan.duty = 20
        self.advance(35.1)
        self.assertTrue(self.servo.start(31)["enabled"])
        self.assertGreaterEqual(self.fan.duty, 20)
        self.now += 4
        state = self.servo.tick()
        self.assertEqual(state["status"], "PD_STALE")
        self.assertEqual(self.fan.duty, 0)
        self.assertTrue(state["enabled"])
        self.advance(34, 31)
        self.assertGreaterEqual(self.fan.duty, 20)
        self.assertFalse(self.relay.on)

    def test_manual_pwm_is_not_an_emergency(self):
        self.fan.duty = 100
        self.advance(34)
        self.assertEqual(self.servo.start(32)["status"], "POWER_WAIT")
        self.assertEqual(self.fan.duty, 0)
        self.advance(34, 19)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.advance(34)["status"], "AUBER_ON")

    def test_hot_auto_restore_cannot_power_pid(self):
        intent = self.use_saved_intent()
        self.servo.start(32)
        self.restart_servo(intent, lambda: 32, power_cycle=True)
        self.assertEqual(self.advance(35, 40)["status"], "COOLING")
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 100)

    def test_pd_fault_during_cooling_recovers_without_new_start(self):
        self.advance(35)
        self.assertTrue(self.servo.start(33)["enabled"])
        self.assertGreaterEqual(self.fan.duty, 20)
        self.heater.observe({"status": "UNAVAILABLE"}, self.now)
        self.assertEqual(self.servo.tick()["status"], "PD_FAULT")
        self.assertTrue(self.servo.snapshot()["enabled"])
        self.assertEqual(self.fan.duty, 0)
        self.assertFalse(self.relay.on)
        self.advance(34, 31)
        self.assertGreaterEqual(self.fan.duty, 20)
        self.assertTrue(self.servo.snapshot()["enabled"])

    def use_saved_intent(self):
        directory = self.enterContext(TemporaryDirectory())
        intent = ThermalAutoIntent(Path(directory) / "auto")
        self.servo = OpticalThermalServo(self.heater, self.fan, lambda: self.now, intent=intent)
        return intent

    def restart_servo(self, intent, target, *, power_cycle=False):
        # A new PHOTONS instance starts with no process-local control state.
        # A power cut also resets the Pi monotonic clock and hardware, and
        # cannot rely on the old servo's graceful shutdown.
        if not power_cycle:
            self.servo.close()
        self.heater.close()
        if power_cycle:
            self.now = 0
            self.relay = Relay()
            self.fan = Fan(self.relay)
            self.relay.fan = self.fan
        self.heater = optical_heater.OpticalHeater(lambda: self.now)
        with patch.object(optical_heater, "HeaterRelay", return_value=self.relay):
            self.heater.open()
        self.addCleanup(self.heater.close)
        self.servo = OpticalThermalServo(self.heater, self.fan, lambda: self.now,
                                         intent=ThermalAutoIntent(intent.path))
        self.servo.prepare_restore(target)

    def test_auto_survives_service_restart_and_waits_for_fresh_pd(self):
        intent = self.use_saved_intent()
        self.assertTrue(self.servo.start(33)["enabled"])
        self.assertTrue(self.relay.on)
        self.assertTrue(intent.enabled())
        admission = Mock(return_value=None)
        self.restart_servo(intent, admission)
        self.assertTrue(intent.enabled())
        self.assertEqual(self.servo.tick()["status"], "RESTORE_PENDING")
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 0)
        admission.return_value = 33
        self.assertEqual(self.servo.tick()["status"], "RESTORE_PENDING")
        self.advance(28, 29)
        self.assertFalse(self.relay.on)  # Full relay rest enforced after restart.
        self.advance(28, 12)
        self.assertTrue(self.relay.on)
        self.assertEqual(self.servo.snapshot()["target_c"], 33)
        self.assertTrue(self.servo.snapshot()["auto_requested"])

    def test_stop_while_restore_pending_persists_off(self):
        intent = self.use_saved_intent()
        self.servo.start(33)
        self.restart_servo(intent, lambda: 33)
        self.assertTrue(self.servo.snapshot()["auto_requested"])
        self.assertFalse(self.servo.snapshot()["enabled"])
        self.assertEqual(self.servo.stop()["status"], "OFF")
        self.assertFalse(intent.enabled())
        self.restart_servo(intent, lambda: 33, power_cycle=True)
        self.advance(28, 60)
        self.assertFalse(self.relay.on)
        self.assertFalse(self.servo.snapshot()["auto_requested"])

    def test_abrupt_restart_does_not_replay_retained_pwm(self):
        intent = self.use_saved_intent()
        self.advance(35)
        self.servo.start(33)
        self.assertGreater(self.fan.duty, 0)
        # Kernel PWM can survive even an ungraceful PHOTONS exit. Reclaim
        # LOW and PWM as a new process without running the old servo's close.
        self.heater.close()
        self.heater = optical_heater.OpticalHeater(lambda: self.now)
        with patch.object(optical_heater, "HeaterRelay", return_value=self.relay):
            self.heater.open()
        self.addCleanup(self.heater.close)
        self.servo = OpticalThermalServo(self.heater, self.fan, lambda: self.now, intent=intent)
        self.servo.prepare_restore(lambda: 33)
        self.assertEqual(self.fan.duty, 0)
        self.assertEqual(self.servo.tick()["status"], "RESTORE_PENDING")
        self.advance(33, 40)
        self.assertTrue(self.relay.on)
        self.assertEqual(self.fan.duty, 0)
        self.assertTrue(self.servo.snapshot()["enabled"])

    def test_overtemp_while_waiting_for_lifecycle_admission_revokes_auto(self):
        intent = self.use_saved_intent()
        self.servo.start(33)
        self.restart_servo(intent, lambda: None)
        self.assertEqual(self.servo.snapshot()["status"], "RESTORE_PENDING")
        self.advance(42)
        self.assertEqual(self.servo.snapshot()["status"], "FAULT")
        self.assertFalse(intent.enabled())
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 100)

    def test_manual_fan_override_revokes_pending_auto(self):
        intent = self.use_saved_intent()
        self.servo.start(33)
        self.restart_servo(intent, lambda: 33)
        with (patch.object(core, "_heater", self.heater),
              patch.object(core, "_fan", self.fan),
              patch.object(core, "_thermal_servo", self.servo)):
            self.assertTrue(core.cmd_fan_speed({"percent": 20})["success"])
        self.assertFalse(intent.enabled())
        self.advance(28, 60)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 20)
        self.restart_servo(intent, lambda: 33, power_cycle=True)
        self.advance(28, 60)
        self.assertFalse(self.relay.on)
        self.assertFalse(self.servo.snapshot()["auto_requested"])

    def test_pd_pause_does_not_revoke_auto_but_overtemp_does(self):
        intent = self.use_saved_intent()
        self.servo.start(33)
        self.now += 4
        self.assertEqual(self.servo.tick()["status"], "PD_STALE")
        self.assertTrue(intent.enabled())
        self.restart_servo(intent, lambda: 33)
        self.advance(28, 45)
        self.assertTrue(self.relay.on)
        self.advance(42)
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 100)
        self.assertFalse(intent.enabled())
        self.restart_servo(intent, lambda: 33, power_cycle=True)
        self.advance(28, 60)
        self.assertFalse(self.relay.on)
        self.assertFalse(self.servo.snapshot()["enabled"])

    def test_hard_trip_before_shutdown_tick_revokes_auto(self):
        intent = self.use_saved_intent()
        self.servo.start(33)
        self.now += 1
        self.heater.observe(reading(self.now, temp=42), self.now)
        # Independent heater watchdog has already stopped heat; the servo
        # has not seen this trip yet when SIGTERM arrives.
        self.restart_servo(intent, lambda: 33)
        self.assertFalse(intent.enabled())
        self.assertFalse(self.servo.snapshot()["auto_requested"])

    def test_pwm_fault_revokes_auto_even_across_power_cycle(self):
        intent = self.use_saved_intent()
        self.servo.start(33)
        self.fan.error = "PWM lost"
        self.assertEqual(self.servo.tick()["status"], "FAULT")
        self.assertFalse(intent.enabled())
        self.fan.error = None
        self.restart_servo(intent, lambda: 33, power_cycle=True)
        self.advance(28, 60)
        self.assertFalse(self.relay.on)
        self.assertFalse(self.servo.snapshot()["auto_requested"])

    def test_auto_restores_after_abrupt_power_cycle(self):
        intent = self.use_saved_intent()
        self.assertTrue(self.servo.start(33)["enabled"])
        self.assertTrue(self.relay.on)
        self.assertEqual(intent.path.read_text(), "AUTO\n")
        self.restart_servo(intent, lambda: 33, power_cycle=True)
        self.assertTrue(self.servo.snapshot()["auto_requested"])
        self.assertEqual(self.servo.tick()["status"], "RESTORE_PENDING")
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 0)
        self.advance(28, 29)
        self.assertFalse(self.relay.on)
        self.advance(28, 12)
        self.assertTrue(self.relay.on)
        self.assertEqual(self.servo.snapshot()["target_c"], 33)

    def test_legacy_boot_token_migrates_across_power_cycle(self):
        intent = self.use_saved_intent()
        intent.path.write_text("1df9bd1b-e5f8-4f96-abbb-d3dc743e226b\n")
        self.restart_servo(intent, lambda: 33, power_cycle=True)
        self.assertEqual(intent.path.read_text(), "AUTO\n")
        self.assertEqual(self.servo.tick()["status"], "RESTORE_PENDING")
        self.advance(28, 41)
        self.assertTrue(self.relay.on)

    def test_missing_or_corrupt_intent_does_not_arm_on_boot(self):
        intent = self.use_saved_intent()
        for token in (None, "", "AUTO", "OFF\n", "not-a-boot-uuid\n"):
            with self.subTest(token=token):
                if token is None:
                    intent.path.unlink(missing_ok=True)
                else:
                    intent.path.write_text(token)
                self.restart_servo(intent, lambda: 33, power_cycle=True)
                self.advance(28, 60)
                self.assertFalse(self.relay.on)
                self.assertFalse(self.servo.snapshot()["auto_requested"])

    def test_auto_and_stop_synchronize_storage(self):
        directory = Path(self.enterContext(TemporaryDirectory()))
        intent = ThermalAutoIntent(directory / "new" / "nested" / "auto")
        with patch.object(optical_thermal.os, "fsync", wraps=optical_thermal.os.fsync) as sync:
            intent.enable()
            # Two new directory entries, the file contents and final rename.
            self.assertGreaterEqual(sync.call_count, 4)
            self.assertEqual(intent.path.read_text(), "AUTO\n")
            count = sync.call_count
            intent.disable()
            self.assertGreater(sync.call_count, count)
            self.assertFalse(intent.enabled())

    def test_file_sync_failure_does_not_arm(self):
        intent = self.use_saved_intent()
        with patch.object(optical_thermal.os, "fsync", side_effect=OSError("sync failed")):
            self.assertEqual(self.servo.start(33)["status"], "FAULT")
        self.assertFalse(intent.enabled())
        self.assertFalse(self.relay.on)

    def test_intent_write_error_cannot_arm_and_stop_error_is_visible(self):
        intent = self.use_saved_intent()
        with patch.object(intent, "enable", side_effect=OSError("write failed")):
            self.assertEqual(self.servo.start(33)["status"], "FAULT")
        self.assertFalse(self.relay.on)
        self.servo.start(33)
        with patch.object(intent, "disable", side_effect=OSError("read-only")):
            result = self.servo.stop()
        self.assertEqual(result["status"], "FAULT")
        self.assertIn("AUTO intent could not be cleared", result["intent_error"])
        self.assertFalse(self.relay.on)
        self.assertEqual(self.fan.duty, 0)
