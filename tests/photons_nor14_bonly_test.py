"""Offline checks for the frozen additive comparison."""
import unittest

if __package__:
    from . import photons_nor14_bonly as b
    from .photons_nor14_continuous_test import archive, fresh
else:
    import photons_nor14_bonly as b
    from photons_nor14_continuous_test import archive, fresh


class Additive(unittest.TestCase):
    def test_allan_ramp_and_hour_limit(self):
        w = b.Window(3600)
        for i in range(7199):
            w.add(i, i == 0)
        self.assertEqual(w.values(), (None, 1799.5, None))
        w.add(7199, False)
        self.assertEqual((w.means["n"], w.pairs), (2, 1))
        self.assertAlmostEqual(w.values()[2], 3600 / 2**.5)

    def test_allan_pools_pairs_without_bridging_runs(self):
        w = b.Window(2)
        for run in ([1, 1, 3, 3, 999], [10, 10, 14, 14, 14, 14]):
            for i, e in enumerate(run):
                w.add(e, i == 0)
        self.assertEqual((w.means["n"], w.pairs), (5, 3))
        self.assertAlmostEqual(w.values()[2], ((4+16+0)/6)**.5)

    def test_stability_matches_existing_replay(self):
        rows = [s._replace(q=None if s.sequence == 241 else s.q,
                           segment=2 if s.sequence > 361 else 1) for s in archive(422)]
        compare = b.partial(b.replay.compare, rows, fresh(), [120], 301)
        old = compare(study_factory=b.Study)[1][120]
        new = compare(study_factory=b.partial(b.Study, stability=True))[1][120]
        self.assertEqual((new.longest, new.skipped), (120, 1))
        for name in new.tables:
            for i in range(2):
                for tau, group in ((1, "all"), (60, "60s")):
                    self.assertEqual(new.windows[name, tau][i].means, old.scores[name, group][i])
                self.assertEqual(new.windows[name, 60][i].pairs, 2)
                self.assertIsNone(new.windows[name, 120][i].values()[2])

    def test_independent_offsets_and_support(self):
        rows = [(q, r, f, None, None, None, h, None) for q, r, f, h in
                [(.32, 101, 101, 361), (.32, 103, 101, 361), (.33, 100, 98, 362)]]
        for axis, k, step, support in ((b.cal.Q, 64, 2, "gap"), (b.cal.HIGH1, 361, 1, "local")):
            fit = b.Offsets(rows, axis, 100)
            self.assertEqual(fit.at(k), (-2, -1.5, "local"))
            self.assertEqual(fit.at(k+step/2), (-1, -.25, support))
            self.assertEqual(fit.at(k+3), (0, 1, "edge"))

    def test_holdback_and_frozen_crossover(self):
        rows = [s._replace(q=.33, high1_mv=365., rise_ns=101., fall_ns=101.) for s in archive(180)]
        for i in range(60, 180):
            rows[i] = rows[i]._replace(rise_ns=102., fall_ns=104.)
        _, studies = b.replay.compare(rows, fresh(), [120], study_factory=b.Study)
        s = studies[120]
        self.assertEqual(s.released, 60)
        for name in s.tables:
            scores = s.scores[name, "cross"]
            self.assertAlmostEqual(scores[0]["mean"], 1000*(2+.33*2-60/70))
            self.assertEqual([m["mean"] for m in scores[1:]], [1000, 2000, 2000])
            self.assertEqual(s.scores[name, "60s"][0]["n"], 1)

    def test_matching_gaps_horizon_and_drift(self):
        rows = [s._replace(q=None if s.sequence == 151 else .25,
                           session="B" if s.sequence > 182 else "A",
                           rise_ns=96.7 + s.sequence/1000) for s in archive(900)]
        _, studies = b.replay.compare(rows, fresh(), [120], 722, study_factory=b.Study)
        s = studies[120]
        for name in s.tables:
            self.assertEqual(s.scores[name, "all"][0]["n"], 721)
            self.assertEqual(s.scores[name, "60s"][0]["n"], 11)
            change = s.scores[name, "10m-diff"][1]
            self.assertEqual(change["n"], 1)
            self.assertAlmostEqual(change["mean"], 600.)


if __name__ == "__main__":
    unittest.main(verbosity=2)
