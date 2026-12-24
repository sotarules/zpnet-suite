"""zt photons_nor14_profiles_test"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_profiles as report
from tests.photons_nor14_calibration_test import row
from zpnet.processes.photons import nor14_calibration as cal


class Profiles(unittest.TestCase):
    def setUp(self):
        self.a, self.b = [cal.initial("q", row(1), .33, pooled=True) for _ in range(2)]
        self.a.update(profile="Peninsula1", revision=17, reference=dict(lap_ns=5143.858576343927))
        self.b.update(profile="Peninsula3", revision=1, target_ns=5143.858576343927)

    def test_startup_snapshot_and_alias(self):
        self.a["curves"][cal.POOLED]["66"] = dict(weight=dict(n=1, mean=.20))
        self.a["curves"][cal.POOLED]["68"] = dict(weight=dict(n=2, mean=.40))
        with patch("zpnet.shared.db.open_db") as connect, redirect_stdout(StringIO()) as out:
            db = connect.return_value.__enter__.return_value
            db.execute.return_value.fetchone.side_effect = [(self.a,), (self.b,)]
            self.assertEqual(report.main(["Peninsula1", "Peninsula3", "--rev-a", "17"]), 0)
            setup, a, b = db.execute.call_args_list
            self.assertIn("REPEATABLE READ, READ ONLY", setup.args[0])
            self.assertEqual(a.args[1], (cal.LEGACY_PROFILE, 17))
            self.assertEqual(b.args[1], ("Peninsula3",))
        text = out.getvalue()
        self.assertIn("81 levels", text)
        self.assertEqual(text.count("5143.858576343927 ns"), 2)
        self.assertNotIn("WARNING", text)
        self.assertEqual(text.count("PRIOR"), 81)
        self.assertRegex(text, r"0.310 +0.250000 +0.330000 .*ENDPOINT .*PRIOR")
        self.assertRegex(text, r"0.335 +0.300000 +0.330000 .*BRIDGE .*PRIOR")
        self.assertEqual(text.count("n/a"), 3)

    def test_shared_evidence_signed_deltas_and_fitted_zero(self):
        self.b["target_ns"] += 1
        for m, w, b in ((self.a, .25, -.125), (self.b, .20, 0.)):
            m["curves"][cal.POOLED]["66"] = dict(weight=dict(n=2, mean=w))
            m["provisional"] = {"68": dict(current_wf=0., sum_dd=50., seconds=25)}
            m["offsets_ns"] = {"66": b, "67": b / 2, "68": 0.}
            m["b_evidence"] = dict(q={"65/66": dict(n=.5), "68/68": dict(n=1.)})
        with redirect_stdout(StringIO()) as out:
            report.compare(self.a, self.b, range(66, 70))
        text = out.getvalue()
        self.assertIn("WARNING  Baselines", text)
        self.assertRegex(text, r"0.330 +0.250000 +0.200000 +-0.050000 +-125.00 +\+0.00 +\+125.00")
        self.assertRegex(text, r"0.335 .*BRIDGE .*FILL")
        self.assertRegex(text, r"0.340 .*DIRECT +25s +FIT")
        self.assertRegex(text, r"0.345 .*ENDPOINT")
        self.assertRegex(text, r"wF local .*N= +2")
        self.assertRegex(text, r"wF precision only +N= +1")
        self.assertRegex(text, r"b fitted .*N= +2 +mean \+62.50 +RMS 88.39")

    def test_high1_default_compares_same_mv_level_in_both_revisions(self):
        self.b = cal.to_high1(self.b)
        for model, wf in ((self.a, .24), (self.b, .26)):
            model["high1"]["curves"][cal.POOLED]["350"] = dict(weight=dict(n=1, mean=wf))
        self.b["high1"]["offsets_ns"] = {"350": .025}
        self.b["b_evidence"]["high1"] = {"350/350": dict(n=1.)}
        with patch("zpnet.shared.db.open_db") as connect, redirect_stdout(StringIO()) as out:
            db = connect.return_value.__enter__.return_value
            db.execute.return_value.fetchone.side_effect = [(self.a,), (self.b,)]
            self.assertEqual(report.main(["Peninsula1", "Peninsula3"]), 0)
        self.assertIn("NOR14 HIGH1 profiles", out.getvalue())
        self.assertRegex(out.getvalue(), r"350\.0 +0\.240000 +0\.260000 +\+0\.020000 .*\+25\.00 .*FIT")
        self.assertIn("at HIGH1=350 mV", out.getvalue())

    def test_missing_revision_never_uses_latest(self):
        with patch("zpnet.shared.db.open_db") as connect, redirect_stderr(StringIO()) as err:
            db = connect.return_value.__enter__.return_value
            db.execute.return_value.fetchone.side_effect = [(self.a,), None]
            self.assertEqual(report.main(["Peninsula1", "Peninsula3", "--rev-b", "88"]), 1)
            self.assertEqual(db.execute.call_args.args[1], ("Peninsula3", 88))
            self.assertIn("Peninsula3  unknown profile or revision", err.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
