"""Offline checks for crossover offset tables."""
import unittest
from copy import deepcopy
from contextlib import redirect_stdout
import io
from pathlib import Path
import sys

if __package__:
    from . import photons_nor14_cells as cells
    from .photons_nor14_continuous_test import archive, fresh
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_cells as cells
    from photons_nor14_continuous_test import archive, fresh


def sample(q, mv, rise=101.):
    return (q, rise, rise, None, None, None, mv, None)


class Tables(unittest.TestCase):
    def test_fill_both_axes_without_fake_support(self):
        rows = [sample(.325, 365), sample(.335, 363)] * 10
        for axis, value in ((cells.cal.Q, .330), (cells.cal.HIGH1, 364)):
            table = cells.Table(fresh(), .33, axis, 100., rows)
            k = round(value * axis.scale)
            self.assertEqual(table.bridges, {k})
            self.assertNotIn(k, table.support)
            self.assertEqual(table.predict(value, .33)[1], (0., 0., 0., 0., -.5))
            self.assertEqual(table.predict((k+2)/axis.scale, .33)[1][-1], 0.)

    def test_long_gap_and_edges(self):
        rows = [sample(.320, 369), sample(.350, 363)] * 10
        for axis in (cells.cal.Q, cells.cal.HIGH1):
            table = cells.Table(fresh(), .33, axis, 100., rows)
            self.assertFalse(table.bridges)
        table = cells.Table(fresh(), .33, cells.cal.Q, 100., rows + [sample(.315, 370)]*10)
        for q in (.300, .3149, .315, .355, .356, .5):
            self.assertEqual(table.predict(q, q)[1][-1], 0.)
        self.assertAlmostEqual(table.predict(.3175, .3175)[1][-1], -.25)

    def test_high1_only_uses_q_during_training(self):
        table = cells.Table(fresh(), .33, cells.cal.HIGH1, 100.,
                            [sample(.33, 364), sample(.5, 364)] * 5)
        for q in (None, .33, .5):
            self.assertAlmostEqual(table.predict(364, q)[1][-1], -.25)

    def test_same_frozen_baselines_and_holdback(self):
        model = fresh()
        before = deepcopy(model)
        rows = [s._replace(session="B" if s.sequence>230 else "A") for s in archive(450)]
        cuts = [120, 189, 190, 300, 400]
        n, control = cells.replay.compare(rows, model, cuts)
        _, tables = cells.replay.compare(rows, model, cuts, study_factory=cells.Study)
        for cut in cuts:
            self.assertEqual(tables[cut].released, control[cut].released)
            for key, scores in control[cut].scores.items():
                actual = tables[cut].scores[key]
                self.assertEqual(vars(actual[0]), vars(scores[0]))
                self.assertEqual(vars(actual[1]), vars(scores[-1]))
        self.assertEqual(model, before)
        with redirect_stdout(io.StringIO()) as out:
            cells.show(n, tables, cuts, True)
        self.assertIn("filled ps", out.getvalue())

    def test_common_lap_shift_survives_every_method(self):
        prefix = list(archive(190))
        def score(shift):
            s = prefix[-1]._replace(sequence=191, rise_ns=99.+shift, fall_ns=101.+shift)
            return cells.replay.compare(prefix+[s], fresh(), [190], study_factory=cells.Study)[1][190]
        first, second = score(0), score(-1.25)
        for name in first.tables:
            self.assertEqual(first.tables[name].filled, second.tables[name].filled)
            for a, b in zip(first.scores[name,"all"], second.scores[name,"all"]):
                self.assertAlmostEqual(b.errors["mean"] - a.errors["mean"], -1250.)


if __name__ == "__main__":
    unittest.main(verbosity=2)
