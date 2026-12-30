"""zt photons_servo_calibration_test — independent SERVO and NOR14 ownership."""
from pathlib import Path
import sys
import unittest

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_auto_test as auto
from tests.photons_nor14_calibration_test import row, set_high1, set_low1
from tests.photons_nor14_site_test import add_navigation
from zpnet.processes.photons import nor12r


def sample(seq, target=420, pin=None):
    x = add_navigation(row(seq), seq)
    code = 45875 + seq
    x["laser_dac"].update(mode="SERVO", servo_target_mv=target, write_count=seq,
                          commanded_code=code, readback_input_code=code)
    if pin:
        x["campaign"]["nor14_pin"] = pin
    else:
        del x["campaign"]
    return x


class ServoCalibration(unittest.TestCase):
    def test_qfi_selection_learning_and_pin_survive_restart(self):
        rig = auto.AutomaticTest()
        rig.setUp()
        self.addCleanup(rig.doCleanups)
        rig.boot()
        svc = rig.svc

        def point(seq, pin=None, threshold=375):
            x = sample(seq, target=410, pin=pin)
            x["laser_dac"]["threshold_mv"] = threshold
            set_high1(x, 410)
            set_low1(x, 295)
            return x

        x = point(0)
        svc.select(x, dict(profile="High375", lap=5126.8))
        before = rig.store.load("High375")
        for name, sensor in (("High375", "q"), ("Typo", "bad")):
            with self.assertRaisesRegex(ValueError, "sensor"):
                svc.select(x, dict(profile=name, lap="High375", sensor=sensor))
        reply = svc.select(x, dict(profile="Q375", lap="High375", sensor="Q"))
        self.assertEqual((reply["model"], reply["threshold_mv"]), (nor12r.Q_MODEL, 375))
        for seq in range(1, 421):
            x = point(seq)
            svc.apply(x)
            rig.commit(x)
        model = rig.store.load("Q375")
        self.assertAlmostEqual(model["reference"]["q"], 80/115, places=5)
        self.assertEqual(model["reference"]["lap_ns"], 5126.8)
        self.assertEqual(model["settings"]["threshold_mv"], 375)
        pin = svc.pin()
        self.assertEqual((pin["sensor"], pin["threshold_mv"]), ("q", 375))
        svc.close()
        rig.boot()
        svc = rig.svc
        self.assertEqual(svc.pin(), pin)
        svc.restore_pin(pin)
        x = point(421, pin)
        svc.apply(x)
        lap = nor12r.q_result(x)
        self.assertEqual((lap["model"], lap["revision"]), (nor12r.Q_MODEL, pin["revision"]))
        self.assertAlmostEqual(lap["q"], 80/115, places=5)
        for x in (point(422, pin, 349), point(423, dict(pin, threshold_mv=349)), point(424, threshold=349)):
            svc.apply(x)
            self.assertIsNone(nor12r.q_result(x)["lap_ns"])
            self.assertIsNotNone(x["nor12r"]["raw_ns"])
        with self.assertRaisesRegex(ValueError, "comparator"):
            svc.select(x, dict(profile="Q375", lap="Q375"))
        x = point(425)
        svc.reset(x)
        self.assertEqual(svc.pin()["sensor"], "q")
        self.assertEqual(rig.store.load("Q375", pin["revision"]), model)
        svc.select(x, dict(profile="High375", lap="High375", sensor="high1"))
        self.assertEqual(rig.store.load("High375"), before)
        self.assertEqual(svc.pin()["sensor"], "high1")
        svc.select(x, dict(profile="Q375", lap="Q375"))
        self.assertEqual(svc.pin()["sensor"], "q")

    def test_legacy_implicit_thresholds_cannot_follow_new_setting(self):
        for mode, original in (("SERVO", 349), ("MANUAL", 270)):
            rig = auto.AutomaticTest()
            rig.setUp()
            self.addCleanup(rig.doCleanups)
            rig.boot()
            x = sample(1)
            x["laser_dac"]["mode"] = mode
            svc = rig.svc
            svc.select(x, dict(profile="Old", lap=5126.8))
            saved = rig.store.load("Old")
            self.assertNotIn("threshold_mv", saved["settings"])
            x["laser_dac"]["threshold_mv"] = original
            svc.apply(x)
            self.assertIsNotNone(nor12r.q_result(x)["lap_ns"])
            x["laser_dac"]["threshold_mv"] = 375
            svc.apply(x)
            self.assertIsNone(nor12r.q_result(x)["lap_ns"])
            receipt = svc.select(x, dict(profile="Fresh", sensor="q", lap="Old"))
            self.assertEqual(receipt["threshold_mv"], 375)
            self.assertEqual(rig.store.load("Old"), saved)

    def test_fixed_profile_isolation_dwell_and_pinned_retarget(self):
        rig = auto.AutomaticTest()
        rig.setUp()
        self.addCleanup(rig.doCleanups)
        rig.boot()
        svc = rig.svc
        manual = sample(0)
        manual["laser_dac"].update(mode="MANUAL", servo_target_mv=None)
        svc.select(manual, dict(profile="Coyote1", lap=5126.8))
        original = rig.store.load("Coyote1")
        x = sample(0)  # Same code, different owner.
        svc.apply(x)
        self.assertEqual(nor12r.q_result(x)["source"], "UNAVAILABLE")
        with self.assertRaisesRegex(ValueError, "DAC differs"):
            svc.select(x, dict(profile="Coyote1", lap="Coyote1"))
        svc.select(x, dict(profile="CoyoteServo1", lap="Coyote1"))
        for seq in range(1, 421):
            x = sample(seq)
            svc.apply(x)
            rig.commit(x)
        self.assertEqual(svc.gate["reason"], "LEARNING")
        self.assertEqual(rig.store.load("Coyote1"), original)
        self.assertIsNotNone(rig.store.load("CoyoteServo1")["reference"])
        c = x["nor14_calibration"]
        self.assertEqual(c["threshold_mv"], 349)
        self.assertAlmostEqual(c["q"], (349 - 230) / 150, places=5)
        pin = svc.pin()
        for seq, target, dwell in ((421, 420, 300), (422, 415, 0)):
            x = sample(seq, target, pin)
            svc.apply(x)
            self.assertEqual(svc.gate["dwell_s"], dwell)
            self.assertEqual(x["nor14_calibration"]["revision"], pin["revision"])
            self.assertIsNotNone(nor12r.q_result(x)["lap_ns"])
        bad = sample(423, 415, pin)
        bad["laser_dac"]["readback_input_code"] += 1
        svc.apply(bad)
        self.assertEqual(nor12r.q_result(bad)["source"], "UNAVAILABLE")


if __name__ == "__main__":
    unittest.main()
