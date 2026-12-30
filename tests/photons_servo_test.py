"""zt photons_servo_test -v — ordered PHOTONS cuts and an in-memory AD5693R."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_auto_test as auto
from tests.photons_nor12r_test import buckets
from tests.photons_nor14_calibration_test import row, set_high1, set_low1
from tests.photons_nor14_site_test import add_navigation
from tests.photons_readiness_test import sample, score
from tests.photons_voltage_witness import parse_row
from zpnet.processes.photons import core, nor12r, nor15
from zpnet.processes.photons.laser_dac import LaserDac, MAX_CODE, WRITE_DAC_AND_INPUT
from zpnet.processes.photons.servo import High1Servo, STEP_CODES, MIN_CODE


class Servo(unittest.TestCase):
    def setUp(self):
        self.storage = tempfile.TemporaryDirectory()
        self.addCleanup(self.storage.cleanup)
        self.path = Path(self.storage.name) / "state" / "photons-nor12-hold"
        self.seq = 0
        self.now = 0.
        self.code = 45875
        self.writes = []
        self.ready = True
        ctx = patch.multiple(core, _servo=None, _laser_dac=None)
        ctx.start()
        self.addCleanup(ctx.stop)
        self.restart()

    def restart(self):
        dac = self.dac = core._laser_dac = LaserDac()
        dac._read = lambda: self.code
        dac._write = self.write
        self.loop = core._servo = High1Servo(dac, lambda: self.ready,
            lambda: self.seq, lambda: self.now, hold_path=self.path)
        self.loop.restore_hold()
        self.loop.startup_dac()

    def write(self, command, code):
        if command == WRITE_DAC_AND_INPUT:
            self.code = code
            self.writes.append(code)

    def cmd(self, name, ok=True, **args):
        result = core.COMMANDS[name](args)
        self.assertEqual(result["success"], ok, result)
        return result.get("payload")

    def tick(self, high=410, low=250, age=0., change=None):
        self.seq += 1
        self.now = self.seq + age
        x = self.last = row(self.seq)
        x["schema"] = core.PHOTONS_SCHEMA
        del x["campaign"]
        x["environment"] = x["rtd"] = {}
        x["laser_dac"] = self.dac.snapshot()
        set_high1(x, high)
        set_low1(x, low)
        ph = x["photons"]
        ph["stats"]["lap_buckets"] = {}
        x["pd_out_statistics"] = core._pd_out_statistics(ph)
        x["measurement"] = core.Normalizer().measure(x)
        x["nor12r"] = dict(nor12r.raw_result(x), lap_buckets={})
        if change:
            change(x)
        x["servo"] = self.loop.step(x, self.seq)
        return x["servo"]

    def window(self, high=410, low=250):
        for _ in range(5):
            d = self.tick(high, low)
        return d

    def test_cold_start_and_persistent_off(self):
        self.code = 0
        self.restart()
        self.assertEqual(self.writes, [0, 45875])
        self.assertTrue(self.tick()["enabled"])
        self.cmd("SERVO_STOP")
        self.code = 0
        self.restart()
        self.assertFalse(self.tick()["enabled"])
        self.assertEqual(self.writes, [0, 45875])
        self.assertEqual(self.code, 0)

    def test_default_on_headroom_and_manual_override(self):
        self.code = MAX_CODE
        self.restart()
        self.ready = False
        self.assertFalse(self.tick()["enabled"])
        self.ready = True
        self.assertEqual(self.tick()["target_mv"], 410.)
        self.assertEqual(self.dac.snapshot()["mode"], "SERVO")
        self.assertEqual(self.tick()["status"], "SETTLING")
        self.assertEqual(self.window(400)["action"], "LIMIT HIGH")
        self.assertFalse(self.writes)
        self.assertEqual(self.window(420)["action"], "DOWN")
        self.cmd("SET_DAC", code=MIN_CODE)
        self.restart()
        self.assertEqual(self.tick()["reason"], "MANUAL")
        self.cmd("SERVO_START")
        self.tick()
        self.assertEqual(self.window(420)["action"], "LIMIT LOW")
        self.assertEqual(self.code, MIN_CODE)
        self.assertEqual(self.window(405)["action"], "UP")

    def test_commands_restart_and_retarget(self):
        self.cmd("SERVO_START")
        self.tick()
        self.assertEqual(self.window()["status"], "LOCKED")
        for bad in (349, True, 3300, None, "NaN", "inf", "bad"):
            self.cmd("SERVO_TARGET", False, target_mv=bad)
        self.cmd("SERVO_TARGET", False, target=415)
        self.cmd("SERVO_TARGET", target_mv="415.5")
        self.assertEqual(self.tick()["samples"], 1)
        self.assertFalse(self.writes)
        self.assertEqual(self.window()["action"], "UP")
        self.cmd("SERVO_STOP")
        self.cmd("SERVO_TARGET", target_mv=407)
        self.restart()
        self.assertEqual(self.tick()["action"], "OFF")
        self.assertEqual(self.cmd("SERVO_INFO")["target_mv"], 407)
        self.cmd("NOR12_START", False)
        self.cmd("SERVO_START")
        self.restart()
        self.assertTrue(self.tick()["enabled"])
        self.assertEqual(self.dac.snapshot()["servo_target_mv"], 407.)
        self.assertEqual(len(self.writes), 2)

    def test_comparator_persists_without_arming_or_driving(self):
        self.assertEqual(self.dac.snapshot()["threshold_mv"], 349)
        self.cmd("SERVO_STOP")
        info = self.loop.set_threshold("375.5")
        self.assertEqual((info["threshold_mv"], info["reason"]), (375.5, "OPERATOR"))
        for bad in (0, -1, True, 410, 411, "NaN", "inf", "bad", None):
            with self.assertRaises((TypeError, ValueError)):
                self.loop.set_threshold(bad)
        with patch("os.replace", side_effect=OSError("read-only")), self.assertRaises(OSError):
            self.loop.set_threshold(380)
        self.assertEqual(self.dac.snapshot()["threshold_mv"], 375.5)
        self.cmd("SERVO_TARGET", False, target_mv=375.5)
        self.cmd("SERVO_TARGET", target_mv=395)
        self.restart()
        d = self.tick()
        self.assertEqual((d["threshold_mv"], d["target_mv"], d["action"]), (375.5, 395, "OFF"))
        self.assertEqual(self.last["laser_dac"]["threshold_mv"], 375.5)
        self.assertEqual(self.last["laser_dac"]["mode"], "MANUAL")
        self.assertFalse(self.writes)

    def test_comparator_command_and_manual_qfi(self):
        rig = auto.AutomaticTest()
        rig.setUp()
        self.addCleanup(rig.doCleanups)
        rig.boot()
        self.enterContext(patch.multiple(core, _campaign_control_gate=lambda command: None,
            _active_campaign=None, _closing_campaigns=[], _nor15_enabled=False,
            _latest_photons=None, _calibration=rig.svc))
        self.cmd("SERVO_STOP")
        self.tick(454, 296)
        core._latest_photons = self.last
        self.cmd("SET_COMPARATOR", False, target_mv=375)
        self.assertFalse(core._current_drive_receipt(dict(laser_dac=dict(mode="MANUAL"))))
        for blockers in (dict(_closing_campaigns=[{}]), dict(_active_campaign={}), dict(_nor15_enabled=True)):
            with patch.multiple(core, **blockers):
                self.cmd("SET_COMPARATOR", False, threshold_mv=375)
        self.assertEqual(self.cmd("SERVO_INFO")["threshold_mv"], 349)
        result = self.cmd("SET_COMPARATOR", threshold_mv="375")
        self.assertEqual((result["enabled"], result["threshold_mv"]), (False, 375))
        self.cmd("NOR15_START", False, threshold_mv=349)
        args = dict(profile="Fixed375", lap=5143., sensor="q")
        self.cmd("SET_CALIBRATION", False, **args)  # Old receipt.
        self.tick(454, 296)
        core._latest_photons = self.last
        result = self.cmd("SET_CALIBRATION", **args)
        self.assertEqual((result["model"], result["threshold_mv"]), ("NOR14-QFI", 375))
        rig.svc.apply(self.last)
        lap = nor12r.q_result(self.last)
        self.assertEqual(lap["model"], "NOR14-QFI")
        self.assertAlmostEqual(lap["q"], .5, places=5)
        self.assertFalse(self.writes)
        self.cmd("SERVO_START")
        self.cmd("SET_CALIBRATION", False, profile="Servo375", lap="Fixed375", sensor="q")

    def test_comparator_starts_a_clean_window_and_keeps_ingress_setting(self):
        self.cmd("SERVO_START")
        self.tick()
        self.assertEqual(self.window()["status"], "LOCKED")
        info = self.loop.set_threshold(375)
        self.assertEqual((info["status"], info["samples"]), ("WARMUP", 0))
        d = self.tick(change=lambda x: x["laser_dac"].update(threshold_mv=349))
        self.assertEqual((d["reason"], d["threshold_mv"]), ("DAC CHANGED", 349))
        self.assertEqual(self.cmd("SERVO_INFO")["threshold_mv"], 375)
        self.assertEqual(self.tick()["status"], "SETTLING")
        self.assertEqual(self.tick(370)["reason"], "THRESHOLD")
        self.assertEqual(self.window(410, 360)["status"], "LOCKED")
        self.assertFalse(self.writes)

    def test_comparator_and_target_restored_together(self):
        self.loop.set_threshold(310)
        self.cmd("SERVO_TARGET", target_mv=340)
        self.restart()
        d = self.tick()
        self.assertEqual((d["threshold_mv"], d["target_mv"]), (310, 340))
        self.loop.threshold_path.write_text("350")
        self.restart()
        self.assertEqual(self.tick()["reason"], "STORAGE")
        self.assertEqual(self.last["laser_dac"]["threshold_mv"], 350)
        self.cmd("SERVO_START", False)
        self.loop.target_path.write_text("bad")
        self.restart()
        self.assertEqual(self.dac.snapshot()["threshold_mv"], 350)
        self.cmd("SERVO_START", False)
        self.cmd("SERVO_TARGET", target_mv=410)
        self.cmd("SERVO_START")
        self.loop.threshold_path.write_text("bad")
        self.restart()
        self.assertIsNone(self.dac.snapshot()["threshold_mv"])
        self.cmd("SERVO_START", False)
        self.loop.set_threshold(375)
        self.cmd("SERVO_START")
        self.assertFalse(self.writes)

    def test_bounded_closed_loop_with_one_cut_delay_and_witness(self):
        self.cmd("SERVO_START")
        previous = self.code
        for level, direction in ((416., "DOWN"), (405., "UP")):
            actions = set()
            for _ in range(100):
                high = level + 75. * (previous - 45875) * 2.5 / 65536
                previous = self.code
                d = self.tick(high)
                actions.add(d["action"])
                self.assertLessEqual(abs(d["step_codes"]), STEP_CODES)
                self.assertEqual(self.code - previous, d["step_codes"])
                self.assertEqual(self.last["laser_dac"]["commanded_code"], previous)
                self.assertAlmostEqual(d["error_mv"], 410. - high, delta=.001)
                obs = parse_row(self.seq, "Lab", self.last)
                self.assertEqual(obs.servo, d)
                self.assertEqual(obs.published_ns, obs.raw_ns)
            self.assertIn(direction, actions)
            self.assertEqual(d["status"], "LOCKED")
            self.assertLessEqual(abs(d["error_mv"]), .501)

    def test_health_gaps_and_low1_are_not_error_terms(self):
        self.cmd("SERVO_START")
        self.tick()
        for low in (220, 280):
            self.assertEqual(self.window(410, low)["action"], "BAND")
        for change, reason in (
            (lambda x: x["nor14_alpha"].update(n=799), "PAIRS"),
            (lambda x: x["pd_out_statistics"].update(high=None), "ADC"),
            (lambda x: x["photons"]["pd_out"].update(high1_mv=450), "ADC"),
            (lambda x: x["laser_dac"].update(readback_input_code=0), "DAC CHANGED"),
            (lambda x: x["laser_dac"].update(write_count=9), "DAC CHANGED"),
            (lambda x: x["photons"]["race"].update(missed_this_fragment=100), "MISSED RETURNS"),
        ):
            self.assertEqual(self.tick(390, change=change)["reason"], reason)
            self.assertEqual(self.tick(390)["samples"], 1)
        self.assertEqual(self.tick(405, 350)["reason"], "THRESHOLD")
        self.assertEqual(self.tick(390, age=.9)["reason"], "STALE")
        for _ in range(4):
            self.tick(390)
        self.seq += 1
        self.assertEqual(self.tick(390)["samples"], 1)
        self.now += 4
        self.assertEqual(self.cmd("SERVO_INFO")["reason"], "STALE")
        self.assertFalse(self.writes)

    def test_failed_write_disarms_and_is_not_replayed(self):
        self.cmd("SERVO_START")
        self.tick()
        with patch.object(self.dac, "_write", side_effect=OSError("I2C")) as wr, self.assertLogs(level="ERROR"):
            self.assertEqual(self.window(395)["status"], "FAULT")
            self.assertFalse(self.tick(395)["enabled"])
            wr.assert_called_once()
        self.restart()
        self.assertEqual(self.tick(395)["reason"], "DAC")
        self.assertFalse(self.writes)

    def test_live_retarget_and_normalization_switch(self):
        rig = auto.AutomaticTest()
        rig.setUp()
        self.addCleanup(rig.doCleanups)
        rig.boot()
        state = core.AnalysisState()
        self.enterContext(patch.multiple(core, _cadence_mark=lambda *args: None,
            _calibration=rig.svc, _nor15_enabled=False, _campaign_control_gate=lambda name: None,
            _active_campaign=None, _closing_campaigns=[], _latest_photons=None))
        counts = {}
        self.cmd("SERVO_START")

        def publish():
            saved = state.memory()
            def admit(x):
                seq = x["sequence"]
                add_navigation(x, seq)
                x["published_at_utc"] = x["context_timing"]["context_at_utc"]
                x["context_timing"]["fragment_received_at_utc"] = x["published_at_utc"]
                counts[seq] = 2
                buckets(x, counts)
                x["photons"]["nor14"]["f2"] = 5145*960
                x["nor14_alpha"] = core.nor14_alpha.preview(x["photons"], .33)
                state.populations(x, None)
            self.tick(415, change=admit)
            x = self.last
            _, image = state.finish_live(x, saved, None, rig.svc)
            core.LapScatter().restore(x, image)
            core._latest_photons = x
            self.assertNotIn("nor12", x)
            self.assertEqual(parse_row(self.seq, "Lab", x).servo, x["servo"])
            return x

        publish()
        self.cmd("SET_CALIBRATION", profile="NewServo", lap=5143., site="Peninsula")
        for _ in range(6):
            x = publish()
        self.assertEqual(x["nor12r"]["model"], "NOR14-HIGH1")
        self.assertIsNotNone(x["nor12r"]["lap_ns"])
        self.assertEqual(x["servo"]["action"], "DOWN")
        self.assertEqual(self.cmd("NOR15_START", threshold_mv=349)["pin"], nor15.SERVO_PIN)
        x = publish()
        self.assertEqual(x["nor12r"]["model"], "NOR15")
        self.assertEqual(x["servo"]["action"], "DOWN")
        self.assertEqual(x["lap_scatter"]["windows"]["10_min"]["n"], 1)
        self.assertEqual(publish()["lap_scatter"]["windows"]["10_min"]["n"], 2)
        self.cmd("SERVO_TARGET", target_mv=415)
        self.assertEqual(publish()["lap_scatter"]["windows"]["10_min"]["n"], 1)
        self.cmd("NOR15_STOP")
        self.assertEqual(publish()["nor12r"]["model"], "NOR14-HIGH1")
        self.assertEqual(self.last["servo"]["samples"], 2)
        self.cmd("SET_COMPARATOR", threshold_mv=375)
        x = publish()
        self.assertEqual(x["nor12r"]["source"], "UNAVAILABLE")
        self.assertEqual(x["lap_scatter"]["windows"]["10_min"]["n"], 0)
        self.cmd("SET_CALIBRATION", profile="NewQ", lap="NewServo", sensor="q")
        x = publish()
        self.assertEqual(x["lap_scatter"]["windows"]["10_min"]["n"], 1)
        self.assertEqual(x["nor12r"]["model"], "NOR14-QFI")
        self.assertAlmostEqual(x["nor12r"]["q"], (375-250)/(415-250), places=5)
        self.assertEqual((x["servo"]["samples"], x["servo"]["target_mv"]), (1, 415))

    def test_nor15_servo_pin_readiness_and_rolling_boundary(self):
        x = sample()
        del x["nor12"]
        x["laser_dac"].update(mode="SERVO", commanded_code=45555, readback_input_code=45555,
                              servo_target_mv=410.)
        x["servo"] = dict(enabled=True, status="TRACKING", target_mv=410.)
        x["campaign"] = dict(nor14_pin=nor15.pin(x["laser_dac"]))
        self.assertEqual(score(x)["blockers"], ["LASER_DRIVE"])
        self.assertEqual(x["nor12r"]["source"], "PROVISIONAL")
        self.assertEqual(x["nor12r"]["revision"], 2)
        identity = core.lap_scatter_identity(x)
        x["laser_dac"].update(commanded_code=45554, readback_input_code=45554)
        x["servo"]["status"] = "LOCKED"
        self.assertEqual(score(x)["status"], "NOMINAL")
        self.assertEqual(core.lap_scatter_identity(x), identity)
        x["laser_dac"]["servo_target_mv"] = 411.
        self.assertNotEqual(core.lap_scatter_identity(x), identity)
        x["campaign"]["nor14_pin"] = nor15.PIN
        score(x)
        self.assertEqual(x["nor12r"]["reason"], "PIN_MISMATCH")


if __name__ == "__main__":
    unittest.main()
