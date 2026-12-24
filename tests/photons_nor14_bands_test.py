"""zt photons_nor14_bands_test -v   (offline)"""
from contextlib import redirect_stdout
from copy import deepcopy
from io import StringIO
from math import sqrt
from pathlib import Path
import sys
import unittest

if __package__:
    from . import photons_nor14_bands as bands
    from .photons_nor14_continuous_test import fresh, archive
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_bands as bands
    from photons_nor14_continuous_test import fresh, archive

LOW, MID, HIGH = bands.BANDS


def sample(i, q=.5, mv=360., session="A", segment=1):
    return bands.replay.nor14_history.Sample(i*2, i, session, segment, q, 99., 103., mv)


def model():
    m = fresh()
    m["curves"]["ALL"]["100"] = dict(weight=dict(n=2, mean=.25))
    m["high1"]["curves"]["ALL"]["360"] = dict(weight=dict(n=2, mean=.50))
    return m


class BandsTest(unittest.TestCase):
    def test_raw_q_edges_are_disjoint_and_missing_inputs_are_paired(self):
        s = bands.Study(model(), [])
        for i, q in enumerate((.399999, .4, .499999, .5, .599999, .6, .7, .700001, None)):
            s.score(sample(i, q), False)
        s.score(sample(9, mv=None), False)
        self.assertEqual((s.seconds, s.outside, s.missing), (10, 2, 2))
        for key in bands.BANDS:
            self.assertEqual([w.means["n"] for w in s.all[key].windows[1]], [2, 2])

    def test_gaps_and_exits_never_join_partial_minutes_or_adjacent_pairs(self):
        for change in (dict(session="B"), dict(segment=2), dict(q=None),
                       dict(high1_mv=None), dict(q=.399), dict(q=.49), dict(sequence=300)):
            with self.subTest(change=change):
                s = bands.Study(model(), [])
                for i in range(1, 180):
                    v = sample(i)
                    s.score(v._replace(**change) if i == 90 else v, False)
                for w in s.all[MID].windows[60]:
                    self.assertEqual((w.means["n"], w.pairs), (2, 0))
                    self.assertIsNone(w.values()[-1])
                self.assertEqual(s.all[MID].longest, 89)

    def test_local_drops_endpoint_bridge_and_prior_for_both_axes(self):
        m = model()
        m["high1"]["curves"]["ALL"]["364"] = dict(weight=dict(n=1, mean=.6))
        s = bands.Study(m, [])
        for i in range(1, 121):
            mv = {45: 359., 90: 362.}.get(i, 360.)
            s.score(sample(i, mv=mv), False)
        self.assertEqual((s.coverage[MID,"HIGH1","ENDPOINT"], s.coverage[MID,"HIGH1","BRIDGE"]), (1, 1))
        self.assertEqual(s.local[MID].seconds, 118)
        for w in s.all[MID].windows[60]:
            self.assertEqual((w.means["n"], w.pairs), (2, 1))
        for w in s.local[MID].windows[60]:
            self.assertEqual((w.means["n"], w.pairs), (0, 0))
        s = bands.Study(fresh(), [])
        s.score(sample(1), False)
        self.assertEqual((s.all[MID].seconds, s.local[MID].seconds), (1, 0))
        self.assertEqual(s.coverage[MID,"q","PRIOR"], 1)

    def test_filled_high1_offset_uses_training_q_only(self):
        released = [(.33, 101., 101., None, None, None, 360., None)] * 10
        s = bands.Study(model(), released)
        s.score(sample(1), False)
        q, h = s.all[MID].windows[1]
        self.assertEqual(q.values(), (0., None, 0., None, None))
        # HIGH1 weight .50 plus a -500 ps offset learned at .33, applied at .50.
        self.assertEqual(h.values(), (500., None, 500., None, None))

    def test_converted_high1_uses_edges_in_training_and_scoring(self):
        released = [(None, 101., 101., None, None, None, 360., None)] * 10
        m = dict(model(), sensor="high1")
        s = bands.Study(m, released)
        m["high1"]["curves"]["ALL"]["360"]["weight"]["mean"] = .9
        error, _ = s.predict(sample(1), "HIGH1", 360.)
        self.assertEqual(error, 1000.)  # no offset with FL-RL=4
        crossing = sample(1)._replace(rise_ns=101., fall_ns=101.)
        error, _ = s.predict(crossing, "HIGH1", 360.)
        self.assertEqual(error, 500.)   # offset learned without any q

    def test_complete_minutes_and_ten_minutes_with_partial_tail(self):
        g = bands.Matched()
        for i in range(1200):
            error = (10. if i < 600 else 30.) + (-1 if i % 2 else 1)
            g.add(error, -error, i == 0)
        for i in range(59):
            g.add(9999., -9999., False)
        for tau, count in ((60, 20), (600, 2)):
            for sign, w in zip((1, -1), g.windows[tau]):
                self.assertEqual((w.means["n"], w.pairs), (count, count-1))
                expected = (sign*20, 10*sqrt(count/(count-1)), sqrt(500),
                            sqrt(tau/(tau-1)), 20/sqrt(2*(count-1)))
                for got, want in zip(w.values(), expected):
                    self.assertAlmostEqual(got, want)

    def test_frozen_holdback_horizon_and_parity_with_cells(self):
        m = fresh()
        before = deepcopy(m)
        rows = [v._replace(q=.50) for v in archive(1210)]
        cuts = (120, 190, 600, 1210)
        n, studies = bands.replay.compare(iter(rows), m, cuts, 610, study_factory=bands.Study)
        _, original = bands.replay.compare(iter(rows), m, cuts, 610, study_factory=bands.cells.Study)
        self.assertEqual(m, before)
        self.assertEqual(studies[120].released, 60)
        for cut in cuts[:-1]:
            s = studies[cut]
            self.assertEqual(s.seconds, 610)
            for name, w in zip(("q", "HIGH1"), s.all[MID].windows[1]):
                self.assertEqual(w.means, original[cut].scores[name,"all"][-1].errors)
        with redirect_stdout(StringIO()) as out:
            bands.show(n, studies, cuts)
        for item in ("No subsequent test data", "No matched seconds", "600s", "n/a", "dRMS"):
            self.assertIn(item, out.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
