"""Offline frozen estimator checks. No Pi services or database required."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
from pathlib import Path
import sys
import unittest

if __package__:
    from . import photons_nor14_compare as study
    from .photons_nor14_continuous import replay
    from .photons_nor14_continuous_test import archive, fresh
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_compare as study
    from photons_nor14_continuous import replay
    from photons_nor14_continuous_test import archive, fresh


class Comparison(unittest.TestCase):
    def test_taper_both_ends_and_smooth_only_gaps(self):
        part = fresh()
        part["provisional"] = {"10": dict(current_wf=.1), "14": dict(current_wf=.9)}
        curve = study.FrozenAxis(part, .33)
        part["provisional"]["10"]["current_wf"] = .8
        for x, w in ((6, .1), (18, .9)):
            grade, values = curve.predict(x, .33)
            self.assertEqual(grade, "ENDPOINT")
            self.assertAlmostEqual(values[3], (w+.33)/2)
            self.assertAlmostEqual(values[4], (w+.5)/2)
            self.assertEqual(values[5], w)
            self.assertEqual(values[6], values[4])
        grade, values = curve.predict(11, .33)
        self.assertEqual(grade, "BRIDGE")
        self.assertAlmostEqual(values[2], .3)
        self.assertAlmostEqual(values[5], .225)
        self.assertEqual(values[6], values[5])
        self.assertEqual(curve.predict(10, .33)[1][2:], (.1,)*5)
        self.assertEqual(study.FrozenAxis(fresh(), .33).predict(1, .33)[1], (.33,)*7)

    def test_each_cut_matches_existing_replay_and_quality_partitions(self):
        model = fresh()
        model["provisional"] = {"66": dict(current_wf=.98)}
        original = deepcopy(model)
        rows = [s._replace(session="B" if s.sequence > 202 else "A",
                           q=None if s.sequence % 23 == 0 and s.sequence > 120 else s.q)
                for s in archive(352)]
        cuts = (120, 189, 190, 230, 333)
        n, results = study.compare(iter(rows), model, cuts)
        self.assertEqual(n, len(rows))
        self.assertEqual(model, original)
        for cut in cuts:
            scores, counts = replay(iter(rows), model, cut)
            result = results[cut]
            self.assertEqual(result.seconds, n-cut)
            for (axis, group, method), m in scores.items():
                self.assertEqual(result.scores[axis, group][study.METHODS.index(method)], m)
            for axis in ("q", "HIGH1"):
                grades = [(g, cells) for (a, g), cells in result.scores.items()
                          if a == axis and g not in ("all", "old gap", "middle")]
                for grade, cells in grades:
                    self.assertEqual({m["n"] for m in cells}, {counts[axis, grade]})
                self.assertEqual(sum(c[0]["n"] for _, c in grades), result.scores[axis, "all"][0]["n"])

    def test_horizon_no_future_leak_and_short_history(self):
        cuts = (120, 190, 210, 500)
        n, results = study.compare(archive(210), fresh(), cuts, horizon=1)
        self.assertEqual(results[120].seconds, 1)
        self.assertEqual(results[190].seconds, 1)
        self.assertEqual(results[210].seconds, 0)
        self.assertNotIn(500, results)
        self.assertEqual(results[120].scores, study.compare(archive(121), fresh(), (120,))[1][120].scores)
        output = io.StringIO()
        with redirect_stdout(output):
            study.show(n, results, cuts)
        self.assertEqual(output.getvalue().count("No evaluation data"), 2)
        self.assertIn("n/a", output.getvalue())
        self.assertEqual(study.gain(0, 1).strip(), "n/a")
        self.assertEqual(study.gain(100, 80).strip(), "+20.00")


if __name__ == "__main__":
    unittest.main(verbosity=2)
