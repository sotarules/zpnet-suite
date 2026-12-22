"""zt photons_nor14_offsets_test — offline replay parity and campaign recovery."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_auto_test as auto, photons_nor14_cells as cells
from tests import photons_nor14_alpha as alpha
from tests.photons_nor14_continuous_test import fresh, batch
from tests.photons_nor14_backfill_test import stream
from zpnet.processes.photons import nor12r, nor14_calibration as cal
from zpnet.processes.photons import nor14_history as history, nor14_offsets as offsets


class Filled(unittest.TestCase):
    def test_refit_matches_full_replay_with_taper_promotion_and_missing_q(self):
        m = fresh()
        m["b_evidence"] = offsets.empty()
        m["provisional"] = {"65": dict(current_wf=.6), "68": dict(current_wf=.32)}
        m["high1"]["provisional"] = {"363": dict(current_wf=.1), "365": dict(current_wf=.7)}
        rows = []
        for q, mv in ((.3199, 361.9), (.323, 362.6), (.331, 363.2), (.341, 365.5),
                      (.346, 367.3), (.354, 368.1), (None, 365.1), (.39, 363.5)):
            rows.extend(batch(q, 100.8, 99.4, mv))
        rows.extend(batch(.326, 101., 101., 362.4))
        offsets.accumulate(m["b_evidence"], m, rows, cal.Q.scale)
        m = json.loads(json.dumps(m))
        for key, high in ((65, 365), (67, 364), (64, 362), (69, 367), (70, 369)):
            for axis, part, k in ((cal.Q, m, key), (cal.HIGH1, m["high1"], high)):
                part["curves"]["ALL"][str(k)] = dict(weight=dict(mean=.43, n=1))
                offsets.refresh(m, cal.MAX_MISSING)
                table = cells.Table(part, m["seed"], axis, 100., rows)
                for i in range(k-10, k+11):
                    for x in (i, i+.314):
                        self.assertAlmostEqual(offsets.lookup(part, x), cells.lookup(table.filled, x))

    def test_gap_holdback_and_bridges(self):
        m = fresh()
        m["revision"] = 1
        rows = (stream(count=70, q=.325, mv=365., rise=101., fall=101.) +
                stream(seq=100, count=79, q=.335, mv=363., rise=101., fall=101.))
        plan = history.replay(rows, m, "token", shadow=offsets.empty())
        self.assertEqual(plan["released"], 20)
        self.assertEqual(plan["q"]["66"], -.5)
        self.assertEqual(plan["high1"]["364"], -.5)
        self.assertNotIn("b_evidence", m)

    def test_activation_catchup_restart_and_frozen_witness(self):
        rig = auto.AutomaticTest()
        rig.setUp()
        self.addCleanup(rig.doCleanups)
        rig.save_profile(7, .34, .36)
        rig.boot()
        rig.feed(375, 31.)
        svc = rig.svc
        old_pin = svc.pin()
        current = svc.ambient.token
        rows = stream(count=80, q=1/3, mv=370., rise=5127., fall=5127.) + stream(session=current)
        with patch.object(history, "archived", return_value=iter(rows)), patch.object(svc.store, "database"):
            token = svc.backfill({"offsets": 1})["token"]
            svc.backfill_job.future.result(timeout=5)
        preview = svc.backfill(dict(status=token))
        self.assertNotIn("history", preview)
        self.assertEqual(preview["released"], 20 + preview["live"])
        rig.feed(60, 31.)
        before = svc.ambient.snapshot[0]
        receipt = svc.backfill(dict(apply=token))
        self.assertEqual(receipt["released"], preview["released"] + 60)
        self.assertEqual(receipt, svc.backfill(dict(apply=token)))
        saved = svc.ambient.snapshot[0]
        for key in ("curves", "provisional", "reference"):
            self.assertEqual(saved.get(key), before.get(key))
        self.assertEqual(saved["high1"]["curves"], before["high1"]["curves"])
        with self.assertRaisesRegex(ValueError, "already active"):
            svc.backfill(dict(offsets=1))
        pin = svc.pin()
        rig.feed(60, 31.)
        self.assertEqual(svc.info()["model"]["offset_seconds"], receipt["released"]+60)
        self.assertNotIn("b_ns", rig.feed(1, 31., pin=old_pin)["nor14_calibration"])
        rig.boot()
        rig.svc.restore_pin(pin)
        for count in (1, 130):
            x = rig.feed(count, 31., pin=pin)
            c = x["nor14_calibration"]
            self.assertEqual(c["revision"], saved["revision"])
            self.assertNotEqual(c["b_ns"], 0.)
            self.assertNotEqual(c["high1"]["b_ns"], 0.)
            x["nor12r"] = lap = nor12r.q_result(x)
            self.assertEqual(lap["lap_ns"], x["nor14_alpha"]["lap_ns"] + c["b_ns"])
            self.assertEqual(lap["normalized_flight_ns"]["mean"], lap["lap_ns"])
            alpha.sample(x, None)
            shifted = rig.feed(1, 31., pin=pin, shift=.5)
            self.assertAlmostEqual(nor12r.q_result(shifted)["lap_ns"] - lap["lap_ns"], .5)
            self.assertAlmostEqual(shifted["nor14_calibration"]["high1"]["lap_ns"] -
                                   c["high1"]["lap_ns"], .5)
            self.assertEqual(rig.svc.info()["model"]["offset_seconds"], receipt["released"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
