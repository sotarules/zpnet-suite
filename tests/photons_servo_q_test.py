"""zt photons_servo_q_test -v — simulated Peninsula sweep and PHOTONS display."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_servo_test as old
from tests.photons_servo_metrics_test import cut, metrics
from tests.photons_voltage_witness import check_servo, check_nor12r
from zpnet.processes.photons import core, nor15, nor14_calibration


class ServoQ(unittest.TestCase):
    restart, write, tick, cmd = old.Servo.restart, old.Servo.write, old.Servo.tick, old.Servo.cmd

    def setUp(self):
        old.Servo.setUp(self)
        ctx = patch.multiple(core, _active_campaign=None, _closing_campaigns={},
                             _nor15_enabled=False, _campaign_control_gate=lambda _: None)
        ctx.start()
        self.addCleanup(ctx.stop)
        self.cmd("SET_DAC", code=48496)
        self.cmd("SET_COMPARATOR", threshold_mv=375)

    def arm(self):
        self.cmd("SERVO_START", mode="Q", target_q=.64)
        self.assertEqual(self.tick()["status"], "SETTLING")

    def feed(self, high, n=30, low=270):
        for _ in range(n):
            d = self.tick(high, low)
            check_servo(d, self.last["photons"]["pd_out"])
        return d

    def test_sign_interval_limits_and_restart(self):
        self.arm()
        self.assertEqual(self.feed(440, 29)["status"], "WARMUP")
        self.assertEqual(self.feed(440, 1)["step_codes"], -80)
        self.assertEqual(self.feed(440, 4)["action"], "WAIT")
        self.assertEqual(self.feed(440, 1)["step_codes"], -80)
        self.assertEqual(self.feed(440, 130)["status"], "LIMIT LOW")
        self.assertEqual(self.code, 46531)
        self.assertEqual(self.feed(425, 40)["step_codes"], 80)
        self.assertEqual(self.feed(425, 130)["status"], "LIMIT HIGH")
        self.assertEqual(self.code, 48496)
        self.restart()
        self.assertEqual(self.tick()["target_q"], .64)
        self.assertEqual(self.dac.snapshot()["mode"], "SERVO_Q")
        self.assertEqual(self.code, 48496)

    def test_q_restart_and_overrides(self):
        self.arm()
        self.cmd("SERVO_TARGET", target_q=.625)
        with patch("os.replace", side_effect=OSError("disk full")):
            self.cmd("SERVO_TARGET", False, target_q=.63)
        self.assertEqual(self.dac.snapshot()["servo_target_q"], .625)
        self.code = 0
        self.restart()
        self.assertEqual(self.code, 46531)
        self.assertEqual(self.tick()["target_q"], .625)
        self.cmd("SERVO_STOP")
        self.restart()
        self.assertEqual(self.tick()["reason"], "OPERATOR")
        self.arm()
        self.cmd("SET_DAC", code=48496)
        self.restart()
        self.assertEqual(self.tick()["reason"], "MANUAL")
        for record in ("Q 341 0.40", "Q 375 nan", "Q 375"):
            self.path.write_text(record)
            self.restart()
            self.assertEqual(self.tick()["status"], "FAULT")

    def test_closed_loop(self):
        self.arm()
        for _ in range(180):
            h = 438.15 + (self.code - 48496) * 2.5 / 65536 * 98.1
            d = self.feed(h, 1)
        self.assertEqual(d["status"], "LOCKED")
        self.assertLessEqual(abs(d["mean_q"] - .64), .0025)
        self.assertTrue(all(46531 <= code <= 48496 for code in self.writes))

    def test_hold_and_retarget(self):
        self.arm()
        self.assertEqual(self.feed(434)["action"], "BAND")
        self.assertAlmostEqual(self.feed(434, 1, 280)["q1"], 95/154, places=5)
        self.assertEqual(self.tick(age=1)["reason"], "STALE")
        self.assertEqual(self.feed(434, 1)["samples"], 1)
        self.assertEqual(self.tick(change=lambda x: x["nor14_alpha"].update(n=0))["reason"], "PAIRS")
        self.assertEqual(self.feed(434, 1)["samples"], 1)
        self.cmd("SERVO_TARGET", False, target_mv=410)
        self.cmd("SERVO_TARGET", False, target_q="nan")
        self.cmd("SERVO_TARGET", target_q=.645)
        self.assertEqual(self.tick()["status"], "SETTLING")
        self.assertEqual(self.dac.snapshot()["servo_target_q"], .645)
        self.cmd("SET_DAC", code=48496)
        self.assertFalse(self.tick()["enabled"])
        self.cmd("SERVO_START")
        self.assertEqual(self.dac.snapshot()["mode"], "SERVO")

    def test_341_pair_yield(self):
        self.cmd("SET_COMPARATOR", threshold_mv=341)
        self.loop.start("Q", .415)
        self.assertEqual(self.tick()["status"], "SETTLING")
        self.assertEqual(self.feed(427, 29, 280)["samples"], 29)
        writes = self.writes.copy()
        # Feed the eight observed HIGH_PIN count pairs as consecutive test seconds.
        for n, inputs, samples in ((822, 823, 30), (635, 639, 30), (773, 775, 30),
                                   (813, 818, 30), (761, 776, 0), (713, 728, 0),
                                   (769, 772, 1), (805, 806, 2)):
            with self.subTest(pairs=n, inputs=inputs):
                d = self.tick(427, 280, change=lambda x: x["nor14_alpha"].update(n=n, input=inputs))
                self.assertEqual(d["samples"], samples)
                self.assertEqual(d["reason"] == "PAIRS", samples == 0)
        self.assertEqual(self.writes, writes)

    def test_375_pair_boundary_and_hold(self):
        self.arm()
        self.feed(440, 29)
        d = self.tick(440, change=lambda x: x["nor14_alpha"].update(n=792))
        self.assertEqual((d["samples"], d["step_codes"]), (30, -80))
        # 791/799 would round to 99.00% on a display but must still hold.
        for change in (dict(n=791), dict(n=791, input=799), dict(n=801),
                       dict(n=0, input=0), dict(status="TRANSITION")):
            d = self.tick(440, change=lambda x: x["nor14_alpha"].update(change))
            self.assertEqual((d["reason"], d["samples"], d["step_codes"]), ("PAIRS", 0, 0))
            self.assertEqual(self.tick(440)["samples"], 1)

    def test_guards(self):
        self.cmd("SET_COMPARATOR", threshold_mv=349)
        self.cmd("SERVO_START", False, mode="Q")
        self.cmd("SET_COMPARATOR", threshold_mv=375)
        self.cmd("SERVO_START", False, mode="Q", target_q=375)
        with patch.object(core, "_active_campaign", {}):
            self.cmd("SERVO_START", False, mode="Q")
        self.cmd("SET_DAC", code=45875)
        self.cmd("SERVO_START", False, mode="Q")
        self.assertEqual(self.code, 45875)

    def test_pin_and_history(self):
        self.arm()
        pin = self.cmd("NOR15_START", threshold_mv=375)["pin"]
        self.assertEqual((pin["revision"], pin["target_q"]), (4, .64))
        x = old.sample()
        x["rtd"]["raw_temperature_c"] = 33.
        x["photons"]["nor14"].update(r=3090*800, f2=6150*800)
        x["laser_dac"] = self.dac.snapshot()
        x["servo"] = self.feed(434)
        x["campaign"] = dict(nor14_pin=pin)
        self.assertEqual(old.score(x)["status"], "NOMINAL")
        self.assertEqual(x["nor12r"]["source"], "PROVISIONAL")
        x["measurement"] = dict(normalization_id=nor15.NOR11_MODEL)
        check_nor12r(x, dict(n=800, mean=5141))
        identity = core.lap_scatter_identity(x)
        x["laser_dac"].update(commanded_code=48000, readback_input_code=48000)
        self.assertEqual(core.lap_scatter_identity(x), identity)
        with patch.object(core, "_closing_campaigns", {1: True}):
            self.cmd("SERVO_TARGET", False, target_q=.645)
        self.cmd("SERVO_TARGET", target_q=.645)
        x["laser_dac"] = self.dac.snapshot()
        old.score(x)
        self.assertEqual(x["nor12r"]["reason"], "PIN_MISMATCH")
        self.assertNotEqual(core.lap_scatter_identity(x), identity)
        self.cmd("SERVO_STOP")
        self.assertEqual(nor15.pin(self.dac.snapshot()), nor15.COYOTE)

    def test_qfi_and_raw_witness(self):
        self.arm()
        self.feed(440)
        cfg = nor14_calibration.configuration(self.last)
        self.assertEqual((cfg["drive"], cfg["dac"], cfg["target_q"]), ("SERVO_Q", None, .64))
        self.assertEqual(old.parse_row(self.seq, "Lab", self.last).servo_mode, "Q 0.64")
        self.tick(440)
        self.assertEqual(nor14_calibration.configuration(self.last), cfg)
        self.cmd("SERVO_TARGET", target_q=.65)
        self.tick(440)
        self.assertNotEqual(nor14_calibration.configuration(self.last), cfg)

    def test_failed_write_and_no_replay(self):
        self.arm()
        self.feed(440, 29)
        with patch.object(self.dac, "_write", side_effect=OSError("I2C")) as write, self.assertLogs(level="ERROR"):
            self.assertEqual(self.tick(440)["status"], "FAULT")
            self.assertFalse(self.tick(440)["enabled"])
            write.assert_called_once()
        self.restart()
        self.assertEqual(self.tick()["reason"], "DAC")

    def test_table(self):
        self.arm()
        d = self.feed(440)
        rows = metrics._photons_rolling_rows([cut(1), cut(2, **d)])
        header, line = metrics.alpha_panel.table(rows, 14)
        self.assertIn("ERR Q30", header)
        self.assertIn("0.64000", line)
        self.assertIn("DOWN", line)
        self.assertLessEqual(len(header), 190)


if __name__ == "__main__":
    unittest.main()
