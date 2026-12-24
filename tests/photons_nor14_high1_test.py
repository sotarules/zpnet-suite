"""zt photons_nor14_high1_test -v — HIGH1 selection, crossover and campaign custody."""
import copy
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_alpha as alpha, photons_nor14_auto_test as auto
from tests import photons_nor14_production_test as production
from tests.photons_nor14_calibration_test import row, set_low1
from tests.photons_voltage_witness import check_nor14q
from zpnet.processes.photons import core, nor12r, nor14_alpha
from zpnet.processes.photons import nor14_calibration as cal, nor14_offsets as offsets


def promote(store):
    old = store.load(cal.DEFAULT_PROFILE)
    new = cal.to_high1(old)
    audit = SimpleNamespace(profile=cal.DEFAULT_PROFILE, token="convert",
                            mode="HIGH1_CONVERSION", campaign=[None, 0, None])
    store.record(audit, new, {}, detail=0, changed=True)
    return new


class Edges(unittest.TestCase):
    def test_signed_separation_controls_only_crossover_term(self):
        model = cal.initial("high1", row(1), .33, pooled=True)
        model["high1"]["offsets_ns"] = {"379": -.4, "380": -.4, "381": -.4}
        for d in (-2., -1., -.5, 0., .5, 1., 2.):
            for low in (215., 270., 300.):
                with self.subTest(delta=d, low=low):
                    x = row(1)
                    del x["campaign"]
                    set_low1(x, low)
                    ph = x["photons"]
                    e = ph["nor14"]
                    e["f2"] = 2 * (e["r"] + round(d * e["n"] * e["cps"] / 1e9))
                    x["nor14_alpha"] = nor14_alpha.preview(ph, .33)
                    cal.Run("AUTO", cal.DEFAULT_PROFILE, model, x).decorate(x)
                    x["nor12r"] = result = nor12r.q_result(x)
                    self.assertEqual(result["model"], nor12r.HIGH1_MODEL)
                    self.assertAlmostEqual(result["delta_ns"], d)
                    self.assertEqual(result["crossover"], abs(d) < 1.)
                    self.assertAlmostEqual(result["b_ns"], -.4 * max(0., 1.-abs(d)))
                    self.assertAlmostEqual(result["lap_ns"], 5140. + .33*d + result["b_ns"])
                    check_nor14q(ph, dict(n=800, mean=5140.), result)
                    alpha.sample(x, None)

    def test_edge_fit_and_refit_ignore_q_and_distant_edges(self):
        model = cal.initial("high1", row(1), .33, pooled=True)
        model["reference"] = dict(lap_ns=100.)
        # The same mV bin contains crossover and ordinary samples. Even an
        # enormous error at q=.33 must not affect the fit when |D| >= 1.
        samples = [(q, r, r+d, None, None, None, 380., None)
                   for q, r, d in ((.33, 200., -1.), (.33, 400., 9.),
                                   (None, 101., 0.), (.6, 101., .5), (.2, 100., -.25))]
        cal.Continuous().observe(model, (1, 3), samples[2:])
        self.assertNotIn("provisional", model["high1"])
        offsets.accumulate(model["b_evidence"], model, samples, cal.Q.scale)
        model = json.loads(json.dumps(model))
        for w in (.33, .81):
            model["high1"]["curves"]["ALL"]["380"] = dict(weight=dict(n=1, mean=w))
            offsets.refresh(model, cal.MAX_MISSING)
            expected = (-1. + .5*(-1. - .5*w) + .75*(.25*w)) / (10. + 1. + .25 + .75**2)
            self.assertAlmostEqual(model["high1"]["offsets_ns"]["380"], expected)
        self.assertEqual(model["b_evidence"]["q"], {})
        self.assertNotIn("offsets_ns", model)

    def test_conversion_preserves_independent_grid_and_discards_q_gated_offsets(self):
        old = cal.initial("q", row(1), .33, pooled=True)
        old.update(revision=123, target_ns=5140., offsets_ns={"66": .5}, b_evidence=offsets.empty())
        old["high1"].update(offsets_ns={"380": .1}, provisional={"380": dict(current_wf=.6)})
        before = copy.deepcopy(old)
        new = cal.to_high1(old)
        self.assertEqual((new["revision"], new["target_ns"]), (124, 5140.))
        self.assertEqual(new["high1"]["provisional"], old["high1"]["provisional"])
        self.assertEqual(new["high1"]["offsets_ns"], {})
        self.assertNotIn("offsets_ns", new)
        new["high1"]["provisional"].clear()
        self.assertEqual(old, before)
        with self.assertRaises(ValueError):
            cal.to_high1(new)


class Learning(unittest.TestCase):
    def setUp(self):
        self.rig = auto.AutomaticTest()
        self.rig.setUp()
        self.addCleanup(self.rig.doCleanups)

    def test_reference_and_learning_without_low1(self):
        rig = self.rig
        rig.boot()
        zero = rig.svc.pin()
        self.assertEqual((zero["revision"], zero["sensor"]), (0, "high1"))
        with patch.object(cal, "_low1", return_value=None):
            rig.feed(420)
            x = rig.feed(120, 30.1)
        model = rig.store.load(cal.DEFAULT_PROFILE)
        self.assertIsNone(model["reference"]["q"])
        self.assertAlmostEqual(model["reference"]["high1_mv"], 380., places=2)
        self.assertTrue(model["high1"]["curves"]["ALL"])
        self.assertFalse(model["curves"]["ALL"])
        self.assertTrue(model["high1_residual_ps"])
        self.assertGreater(rig.svc.info()["scored"], 0)
        self.assertEqual(rig.svc.info()["comparison_seconds"]["n"], 0)
        self.assertIsNone(x["nor14_calibration"]["q"])
        self.assertEqual(nor12r.q_result(x)["model"], nor12r.HIGH1_MODEL)
        rig.svc.close()
        rig.boot()
        x = rig.feed(1, pin=zero)
        self.assertEqual(nor12r.q_result(x)["model"], nor12r.HIGH1_MODEL)
        self.assertEqual(x["nor14_calibration"]["quality"], "PRIOR")
        old_zero = {k: v for k, v in zero.items() if k != "sensor"}
        x = rig.feed(1, pin=old_zero, name="Legacy")
        self.assertEqual(nor12r.q_result(x)["model"], nor12r.Q_MODEL)

    def test_missing_or_mismatched_high1_pin_does_not_switch_axis(self):
        self.rig.boot()
        old_pin = self.rig.svc.pin()
        del old_pin["sensor"]
        for pin in (None, old_pin):
            x = row(1)
            x["campaign"].update(lap_model=nor12r.HIGH1_MODEL, nor14_pin=pin)
            self.rig.svc.apply(x)
            result = nor12r.q_result(x)
            self.assertEqual((result["model"], result["source"]), (nor12r.HIGH1_MODEL, "UNAVAILABLE"))
            self.assertIsNone(result["lap_ns"])

    def test_frozen_q_keeps_its_own_lap_while_high1_learns(self):
        rig = self.rig
        old = rig.save_profile(23, .22, .64)
        rig.boot()
        pin = rig.svc.pin()
        rig.svc.close()
        promote(rig.store)
        rig.boot()
        rig.svc.restore_pin(pin)
        x = rig.feed(421, 30.165, pin=pin)
        c = x["nor14_calibration"]
        self.assertEqual((c["sensor"], c["revision"]), ("q", 23))
        self.assertAlmostEqual(c["fall_weight"], .22)
        self.assertEqual(c["background"]["sensor"], "high1")
        self.assertNotEqual(c["background"]["lap_ns"], c["lap_ns"])
        saved = rig.store.load(cal.DEFAULT_PROFILE)
        self.assertGreater(saved["revision"], 24)
        self.assertTrue(saved["high1_residual_ps"])
        self.assertEqual(rig.store.load(cal.DEFAULT_PROFILE, 23), old)
        for hold, source in (("ADC", "FIXED"), ("HEALTH", "UNAVAILABLE"), ("PAIRS", "UNAVAILABLE")):
            x = rig.feed(1, optical=hold)
            lap = nor12r.q_result(x)
            self.assertEqual((lap["model"], lap["source"]), (nor12r.HIGH1_MODEL, source))
            self.assertIsNone(lap["high1_mv"])


class Production(unittest.TestCase):
    def test_high1_campaign_rolling_windows_and_restart(self):
        svc = production.Production()
        svc.setUp()
        self.addCleanup(svc.doCleanups)
        self.assertEqual(svc.publish(3)["nor12r"]["model"], nor12r.Q_MODEL)
        svc.rig.svc.close()
        promote(svc.rig.store)
        svc.rig.boot()
        core._calibration = svc.rig.svc
        x = svc.publish(1, 30.165, low_mv=271.)
        lap = x["nor12r"]
        self.assertEqual(lap["lap_buckets"]["60_sec"]["span_seconds"], 1)
        self.assertEqual((lap["model"], lap["source"]), (nor12r.HIGH1_MODEL, "APPLIED"))
        self.assertIsNone(lap["q"])
        self.assertAlmostEqual(lap["fall_weight"], .36)
        self.assertAlmostEqual(x["nor14_alpha"]["fall_weight"], .36)
        self.assertAlmostEqual(lap["lap_ns"], x["nor14_calibration"]["high1"]["lap_ns"])
        svc.start(nor12r.HIGH1_MODEL)
        first = svc.publish(1, 30.165)
        self.assertEqual(first["campaign"]["nor14_pin"]["sensor"], "high1")
        self.assertAlmostEqual(first["nor14_calibration"]["q_prediction"]["fall_weight"], .33)
        base = svc.checkpoint
        # Restart with one completed minute and ten seconds in the next.
        x = svc.publish(69, 30.165)
        delta = core.checkpoint_io._windows(base, svc.checkpoint, restore=False)
        canonical, image = json.loads(json.dumps([x, delta], allow_nan=False))
        image = core.checkpoint_io._windows(base, image, restore=True)
        svc.rig.svc.close()
        svc.rig.boot()
        core._calibration = svc.rig.svc
        core._calibration.restore_pin(core._active_campaign["nor14_pin"])
        svc.state = core._analysis = core.AnalysisState()
        core._restore_photons_pi_state(SimpleNamespace(canonical=canonical, ppb_restore_checkpoint=image))
        last = svc.publish(1, 30.165, final=True)
        self.assertEqual(last["nor12r"]["model"], nor12r.HIGH1_MODEL)
        self.assertEqual(last["nor12r"]["revision"], 202)
        self.assertEqual(last["campaign"]["nor14_population"]["applied_seconds"], 71)
        self.assertEqual(last["nor12r"]["lap_ns"], first["nor12r"]["lap_ns"])
        minute = last["stability"]["windows"]["60"]
        for series in ("raw", "normalized", "applied"):
            self.assertEqual(minute[series]["block_count"], 1, series)
            self.assertEqual(minute[series]["current_block_observed_seconds"], 11, series)
        self.assertEqual(last["stability"]["checkpoint"]["normalization_changes"], 0)


if __name__ == "__main__":
    unittest.main()
