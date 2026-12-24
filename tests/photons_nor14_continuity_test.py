"""zt photons_nor14_continuity_test — frozen restart and live boundary continuity."""
import copy
import json
from pathlib import Path
import sys
import unittest

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_nor14_calibration_test import row
from tests.photons_nor14_site_test import SITE, add_navigation
from zpnet.processes.photons import nor14_calibration as cal
from zpnet.processes.photons.nor14_auto import Automatic

# The first turn establishes a direction. The return puts both predictors
# in the middle of their reversals, at different blend fractions.
TURN = [30.] * 60 + [30.165] * 60 + [30.] * 30


class Continuity(unittest.TestCase):
    def boot(self):
        service = Automatic(None)
        self.addCleanup(service.close)
        service.error, service.site = None, SITE
        for revision in (1, 2):
            model = cal.initial("q", row(1), .33)
            model["revision"] = revision
            for part, keys in ((model, range(52, 57)), (model["high1"], range(377, 382))):
                for leg, base in (("ASC", .30), ("DESC", .35)):
                    for key in keys:
                        w = cal.moments()
                        cal.add(w, base + .01 * revision)
                        part["curves"][leg][str(key)] = dict(weight=w)
            service.loaded = model
            service.pin()
        return service

    def observation(self, i, t=30., rev=1, name="Field"):
        x = add_navigation(row(i, t, name=name), i)
        if rev is None:
            del x["campaign"]
        else:
            x["campaign"]["nor14_pin"] = dict(profile=cal.DEFAULT_PROFILE, revision=rev,
                                               policy=cal.POLICY, seed=.33)
        return x

    def feed(self, svc, temperatures=TURN, **kw):
        for i, t in enumerate(temperatures, 1):
            x = self.observation(i, t, **kw)
            svc.apply(x)
        return x

    def save(self, svc, x):
        image = {}
        svc.save_lookup(x, image)
        return json.loads(json.dumps(image, allow_nan=False))

    def test_frozen_json_restart_at_reversal(self):
        uninterrupted, resumed = self.boot(), self.boot()
        last = self.feed(uninterrupted)
        image = self.save(uninterrupted, last)
        for key in ("q", "high1"):
            self.assertTrue(0 < image["nor14_lookup"][key]["mix"] < 1)
        resumed.restore_lookup(last, image)
        for seq in range(151, 240):
            a, b = self.observation(seq), self.observation(seq)
            uninterrupted.apply(a)
            resumed.apply(b)
            resumed.committed(b, seq)
            self.assertEqual(a["nor14_alpha"], b["nor14_alpha"])
            # The confirming fix restores earned dwell, with no credit
            # for the restart interval. Both frozen lookups must agree.
            for x, dwell in ((a, seq - 1), (b, seq - 2)):
                self.assertEqual(x["nor14_calibration"]["gate"].pop("dwell_s"), dwell)
            for x in (a, b):
                c = x["nor14_calibration"]
                c.pop("session")
                c["background"].pop("session")
                self.assertEqual((c["revision"], c["status"], c["high1"]["status"]),
                                 (1, "APPLIED", "APPLIED"))
            self.assertEqual(a["nor14_calibration"], b["nor14_calibration"])
        self.assertIsNone(resumed.pending)
        self.assertEqual(resumed.ambient.block, [])

    def test_incomplete_windows_and_missing_low(self):
        svc = self.boot()
        x = self.feed(svc, TURN[:59])
        restarted = self.boot()
        restarted.restore_lookup(x, self.save(svc, x))
        x = self.observation(60)
        restarted.apply(x)
        self.assertEqual(x["nor14_calibration"]["status"], "NO_DIRECTION")
        x = self.observation(61)
        del x["photons"]["pd_out"]["low1_mv"]
        restarted.apply(x)
        svc.restore_lookup(x, self.save(restarted, x))
        x = self.observation(62)
        svc.apply(x)
        c = x["nor14_calibration"]
        self.assertEqual((c["status"], c["high1"]["status"]), ("WARMUP", "NO_DIRECTION"))

    def test_only_same_campaign_pin_and_next_physical_second(self):
        svc = self.boot()
        last = self.feed(svc)
        image = self.save(svc, last)
        bad = copy.deepcopy(image)
        bad["nor14_lookup"]["owner"]["update"] -= 1
        with self.assertRaisesRegex(ValueError, "owner mismatch"):
            self.boot().restore_lookup(last, bad)
        changed = self.observation(151)
        changed["laser_dac"]["write_count"] += 1
        generation = self.observation(151)
        generation["photons"]["recovery"] = dict(generation=2)
        for x in [changed, generation, self.observation(152), self.observation(151, rev=2),
                  self.observation(151, name="Other")]:
            restarted = self.boot()
            restarted.restore_lookup(last, image)
            restarted.apply(x)
            c = x["nor14_calibration"]
            self.assertEqual((c["status"], c["high1"]["status"]), ("WARMUP", "WARMUP"))

    def test_start_flash_cut_and_stop_switch_models_without_relearning_direction(self):
        svc = self.boot()
        x = self.feed(svc, TURN[:120], rev=None)
        self.assertEqual(self.save(svc, x), {})
        self.assertEqual(svc.gate["dwell_s"], 119)
        for seq, rev, name, w, h in [(121, 1, "A", .31, .36), (122, 2, "B", .32, .37),
                                     (123, None, None, .32, .37)]:
            x = self.observation(seq, 30.165, rev, name)
            if rev:
                x["campaign"]["final"] = True
            svc.apply(x)
            svc.committed(x, seq)
            c = x["nor14_calibration"]
            self.assertAlmostEqual(c["fall_weight"], w)
            self.assertAlmostEqual(c["high1"]["fall_weight"], h)
            self.assertEqual(self.save(svc, x), {})
        self.assertEqual((svc.gate["reason"], svc.gate["dwell_s"]), ("DWELL", 122))
        self.assertEqual(svc.ambient.block, [])
        x = self.observation(125, 30.165)
        svc.apply(x)
        self.assertEqual(x["nor14_calibration"]["status"], "WARMUP")


if __name__ == "__main__":
    unittest.main(verbosity=2)
