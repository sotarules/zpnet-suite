"""Offline tests for the unified frozen replay."""
from contextlib import redirect_stdout
from functools import partial
from io import StringIO
import unittest

if __package__:
    from . import photons_nor14_unified as u
    from .photons_nor14_continuous_test import archive, fresh
else:
    import photons_nor14_unified as u
    from photons_nor14_continuous_test import archive, fresh


class UnifiedTest(unittest.TestCase):
    def test_bounded_joint_fit(self):
        for data, weight, offset in (
                ([(-1, -.3), (1, .3)], .3, 0.),
                ([(-1, -.55), (1, .05)], .3, -.20),
                ([(0, -.8)], .3, -.75),
                ([(1, -1)], 0., -.95),
                ([(1, 2)], 1., .95)):
            cell = u.Cell()
            for x, y in data:
                cell.add(x, y)
            w, b = cell.fit(.3, .01, .05)
            self.assertAlmostEqual(w, weight)
            self.assertAlmostEqual(b, offset)

    def test_independent_axes_and_taper(self):
        data = [(q, r, f, None, None, None, mv, None) for q, r, f, mv in
                [(.25, 100., 101., 360.), (.27, 99., 100., 360.), (None, 101., 101., 362.)]]
        q, high = [u.Unified(u.training(axis, data, 100., 1)[0], .5, .1, 1000.)
                   for _, axis in u.replay.AXES]
        self.assertEqual(q.counts, {50: 1, 54: 1})
        self.assertEqual(high.counts, {360: 2, 362: 1})
        self.assertAlmostEqual(q.at(52)[0], .5)
        self.assertAlmostEqual(q.at(58)[0], (.5 + q.at(54)[0])/2)
        self.assertAlmostEqual(high.at(360)[0], .5)

    def test_weighted_cell_means_and_partial_window(self):
        data = [(q, 100.-y, 100.-y+x, 1, None, None, 360., None)
                for q, x, y in [(.25, 1, 1), (.27, 9, 3), (.25, 3, 3),
                                (.27, 7, 1), (.27, 5, 2), (.25, 5, 2)]]
        bins, groups = u.training(u.cal.Q, data, 100., 5)
        self.assertEqual((groups, bins[50].n, bins[54].n), (3, 3, 3))
        self.assertEqual((bins[50].x, bins[50].xx, bins[50].xy), (3., 6., 0.))
        self.assertEqual((bins[54].x, bins[54].xx), (7., 0.))
        raw, count = u.training(u.cal.Q, data, 100., 1)
        self.assertEqual((count, raw[50].xx, raw[50].xy), (6, 8., 2.))
        data[1] = (None, *data[1][1:])
        self.assertEqual(u.training(u.cal.Q, data, 100., 60)[1], 3)
        self.assertEqual(u.training(u.cal.HIGH1, data, 100., 60)[1], 1)

    def test_training_stops_at_gaps_and_holdback(self):
        rows = [s._replace(session="B" if s.sequence > 130 else "A", q=.25, high1_mv=360.,
                           rise_ns=101. if s.sequence <= 140 else 110.,
                           fall_ns=101. if s.sequence <= 140 else 110.) for s in archive(250)]
        factory = partial(u.Study, intervals=(60,), penalties=(25., 200.))
        _, studies = u.replay.compare(rows, fresh(), [200, 220], study_factory=factory)
        s = studies[200]
        self.assertEqual(s.released, 80)
        for name, key in (("q", 50), ("HIGH1", 360)):
            self.assertEqual(s.groups[name, 60], 3)  # 60 + 10 before gap, 10 after
            _, light, strong = s.tables[name]
            self.assertEqual(light.counts[key], 80)
            self.assertAlmostEqual(light.nodes[key][1], -.975)
            self.assertAlmostEqual(strong.nodes[key][1], -.8)
            self.assertNotEqual(studies[220].tables[name][1].nodes, light.nodes)

    def test_sweep_matches_single_runs(self):
        rows = [s._replace(q=None if s.sequence == 155 else .33, high1_mv=360.,
                           rise_ns=101., fall_ns=101.+(-1)**s.sequence) for s in archive(900)]

        def run(**kw):
            return u.replay.compare(rows, fresh(), [120], study_factory=partial(u.Study, **kw))[1][120]

        full = run(intervals=u.INTERVALS, penalties=u.PENALTIES)
        self.assertEqual(len(full.configs), 20)
        self.assertNotEqual(full.tables["q"][1].nodes, full.tables["q"][-1].nodes)
        for i in (1, 20):
            t, p = full.configs[i-1]
            one = run() if i == 1 else run(intervals=(t,), penalties=(p,))
            for key, pair in one.windows.items():
                self.assertEqual([w.values() for w in pair],
                                 [full.windows[key][j].values() for j in (0, i)])
            for name in full.tables:
                diffs = full.scores[name, "10m-diff"]
                self.assertEqual({m["n"] for m in diffs}, {2})
                self.assertEqual(diffs[i], one.scores[name, "10m-diff"][1])
        with redirect_stdout(StringIO()) as out:
            u.report(900, {120: full}, [120])
        self.assertIn("dRMS compares 10m-diff", out.getvalue())
        self.assertEqual(out.getvalue().count("3600s=0"), 2)

    def test_freeze_holdback_and_crossover(self):
        rows = []
        for s in archive(180):
            r = 101. if s.sequence <= 60 else 103.
            rows.append(s._replace(q=.33, high1_mv=365., rise_ns=r, fall_ns=r))
        _, studies = u.replay.compare(rows, fresh(), [120, 130], study_factory=u.Study)
        for name in ("q", "HIGH1"):
            early = studies[120]
            self.assertEqual(early.released, 60)
            self.assertEqual(studies[130].released, 70)
            self.assertAlmostEqual(early.scores[name, "cross"][1]["mean"], 2025.)
            self.assertEqual(early.scores[name, "near"][1]["n"], 60)
            self.assertEqual(early.windows[name, 60][1].means["n"], 1)

    def test_matching_gaps_horizon_and_allan(self):
        rows = [s._replace(q=None if s.sequence == 151 else .25,
                           session="B" if s.sequence > 182 else "A",
                           rise_ns=100+s.sequence/1000, fall_ns=100+s.sequence/1000)
                for s in archive(900)]
        _, studies = u.replay.compare(rows, fresh(), [120], 722, study_factory=u.Study)
        s = studies[120]
        self.assertEqual((s.seconds, s.skipped, s.longest), (722, 1, 660))
        for name in s.tables:
            for i, m in enumerate(s.scores[name, "10m-diff"]):
                self.assertEqual(m["n"], 1)
                self.assertAlmostEqual(m["mean"], 600.)
                minute = s.windows[name, 60][i]
                self.assertEqual((minute.means["n"], minute.pairs), (11, 10))
                self.assertAlmostEqual(minute.values()[2], 60/2**.5)
                self.assertIsNone(s.windows[name, 600][i].values()[2])
        with redirect_stdout(StringIO()) as out:
            u.report(900, studies, [120, 900], True)
        self.assertIn("Freeze 900   no test data", out.getvalue())

    def test_nor14_matches_previous_replay(self):
        rows = [s._replace(q=(.315, .355, .38)[s.sequence % 3]) for s in archive(960)]

        def compare(factory):
            return u.replay.compare(rows, fresh(), [120, 240], study_factory=factory)[1]

        reference = compare(u.old.Study)
        stable = compare(partial(u.old.Study, stability=True))
        for cut, study in compare(u.Study).items():
            for key, pair in study.windows.items():
                self.assertEqual(pair[0].values(), stable[cut].windows[key][0].values())
            for name in study.tables:
                for group in ("cross", "outside", "10m-diff"):
                    self.assertEqual(study.scores[name, group][0], reference[cut].scores[name, group][0])


if __name__ == "__main__":
    unittest.main(verbosity=2)
