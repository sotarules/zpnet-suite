"""Offline checks for frozen bounds and residual correction."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
from pathlib import Path
import sys
import unittest

if __package__:
    from . import photons_nor14_crossover as cross, photons_nor14_compare as baseline
    from .photons_nor14_continuous_test import fresh, archive
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_crossover as cross
    import photons_nor14_compare as baseline
    from photons_nor14_continuous_test import fresh, archive


class Crossover(unittest.TestCase):
    def test_limits_both_signs_and_median_taper(self):
        model = fresh()
        model["provisional"] = {
            "60": dict(prior=0., sum_dd=10., sum_dy=-40., current_wf=0.),
            "70": dict(prior=0., sum_dd=10., sum_dy=60., current_wf=1.)}
        model["curves"]["ALL"]["65"] = dict(weight=dict(n=4, mean=.4))
        original = deepcopy(model)
        fit = cross.Frozen(model, .33)
        self.assertEqual(fit.clips, [2, 2, 2, 2, 0])
        for x, expected in ((60, [0., -.25, -.5, -1., -2., 0.]),
                            (70, [1., 1.25, 1.5, 2., 3., 1.])):
            self.assertEqual([w for w, b in fit.predict(x)[1]], expected)
            outside = x + (-4 if x == 60 else 4)
            for (w, _), edge in zip(fit.predict(outside)[1], expected):
                self.assertAlmostEqual(w, (edge + .4)/2)
        self.assertEqual(fit.predict(65)[1], [(.4, 0.)]*6)
        self.assertEqual(model, original)

    def test_zero_separation_only_offset_has_authority(self):
        rows = [s._replace(q=.33, high1_mv=365., rise_ns=101., fall_ns=101.)
                for s in archive(145)]
        _, studies = cross.compare(rows, fresh(), (120,), detail=True)
        result = studies[120]
        self.assertEqual(result.edges[66].zero, 25)
        for name in ("q", "HIGH1"):
            scores = result.scores[name, "cross"]
            for score in scores[:-1]:
                self.assertAlmostEqual(score.errors["mean"], 1000.)
            self.assertAlmostEqual(scores[-1].errors["mean"], 1000/7)
            self.assertEqual(result.axes[name].predict(1000)[1][-1][1], 0.)

    def test_baseline_matches_to_median_at_every_cut(self):
        model = fresh()
        model["provisional"] = {"66": dict(current_wf=.99)}
        original = deepcopy(model)
        rows = [s._replace(q=None if s.sequence > 120 and s.sequence % 13 == 0 else s.q,
                           session="B" if s.sequence > 204 else "A") for s in archive(385)]
        cuts = (120, 189, 190, 215, 335)
        _, reference = baseline.compare(iter(rows), model, cuts)
        _, studies = cross.compare(iter(rows), model, cuts, detail=True)
        for cut in cuts:
            for (axis, group), cells in reference[cut].scores.items():
                if group not in ("old gap", "middle"):
                    self.assertEqual(studies[cut].scores[axis, group][0].errors,
                                     cells[baseline.METHODS.index("to_median")])
            for (axis, group), cells in studies[cut].scores.items():
                self.assertEqual(len({s.errors["n"] for s in cells}), 1)
            self.assertEqual(studies[cut].scores["q","cross"][0].errors["n"],
                             studies[cut].scores["HIGH1","cross"][0].errors["n"])
        self.assertEqual(model, original)

    def test_holdback_gap_and_future_cannot_train_offset(self):
        rows = list(archive(200))
        rows.extend(s._replace(session="B") for s in list(archive(200))[120:])
        _, studies = cross.compare(rows, fresh(), (120, 189, 190, 269, 270), horizon=1)
        self.assertEqual([s.released for s in studies.values()], [60, 120, 130, 140, 150])
        self.assertNotIn(66, studies[189].axes["q"].offsets)
        self.assertIn(66, studies[190].axes["q"].offsets)
        _, early = cross.compare(rows[:191], fresh(), (190,))
        for name in ("q", "HIGH1"):
            self.assertEqual(early[190].axes[name].offsets, studies[190].axes[name].offsets)
            for a, b in zip(early[190].scores[name,"all"], studies[190].scores[name,"all"]):
                self.assertEqual(vars(a), vars(b))

    def test_signed_bins_boundaries_and_missing_q(self):
        rows = list(archive(120))
        for i, (q, d) in enumerate(((.315, -1.), (.355, 0.), (.355, .5), (None, -.3), (.36, 1.)), 121):
            rows.append(rows[-1]._replace(sequence=i, q=q, rise_ns=100., fall_ns=100.+d))
        n, studies = cross.compare(rows, fresh(), (120, 125), detail=True)
        s = studies[120]
        self.assertEqual(s.edges[63].negative, 1)
        self.assertEqual(s.edges[71].zero, 1)
        self.assertEqual(s.edges[71].delta["mean"], .25)
        for axis, expected in (("q", [4,3,2,1]), ("HIGH1", [5,3,3,1])):
            self.assertEqual([s.scores[axis,g][0].errors["n"] for g in
                              ("all","cross","near","outside")], expected)
        with redirect_stdout(io.StringIO()) as out:
            cross.show(n, studies, (120,125))
        self.assertIn("No subsequent evaluation", out.getvalue())
        self.assertIn("q0.355", out.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
