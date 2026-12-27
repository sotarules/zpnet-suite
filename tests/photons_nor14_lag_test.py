"""zt photons_nor14_lag_test -v   (offline)"""
from collections import Counter
from contextlib import redirect_stdout
from copy import deepcopy
from io import StringIO
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import photons_nor14_lag as lag
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_lag as lag


def model():
    grid = {"345": dict(weight=dict(n=3, mean=.25)),
            "346": dict(weight=dict(n=1, mean=.5))}
    return dict(seed=.33, reference=dict(lap_ns=100.), high1=dict(curves={"ALL": grid}))


def sample(seq):
    return lag.Second("A", 1, seq, 345., 101., 97., .05, 100.2)


def cycle(k):
    # Static errors at different voltages and unequal dwell cannot decide K.
    rows = []
    for mv, offset, signs in ((345, 120, [1, 1, -1]), (346, -80, [-1, -1, 1])):
        for sign in signs:
            x = sign * .05
            rows.append(lag.Minute(1, 60*(len(rows)+1), mv, x, offset+k*x, 0.))
    return rows


class LagTest(unittest.TestCase):
    def test_predict_before_averaging_and_preserve_auto(self):
        frozen = model()
        before = deepcopy(frozen)
        data = [sample(i) if i % 2 else sample(i)._replace(mv=345.5, rise=103., fall=95.)
                for i in range(60)]
        minute, = lag.minutes(data, frozen, Counter())
        self.assertEqual(minute.mv, 345.25)
        self.assertAlmostEqual(minute.error, 0.)
        self.assertAlmostEqual(minute.auto, 200.)
        self.assertEqual(frozen, before)

    def test_missing_lag_gap_restart_endpoint_and_crossover_break_minutes(self):
        for change in (dict(lag=None), dict(seq=600), dict(session="B"), dict(segment=2),
                       dict(mv=350.), dict(fall=100.5)):
            with self.subTest(change=change):
                rows = [sample(i) for i in range(119)]
                rows[59] = rows[59]._replace(**change)
                self.assertFalse(list(lag.minutes(rows, model(), Counter())))

    def test_ten_minutes_never_cross_a_gap_or_session(self):
        data = [lag.Minute(1, i*60, 345., .012, 80., 40.) for i in range(10)]
        (x, y, a), = lag.blocks(data, 10)
        self.assertAlmostEqual(x, .012)
        self.assertEqual((y, a), (80., 40.))
        for change in (dict(run=2), dict(seq=610)):
            self.assertFalse(list(lag.blocks(data[:9]+[data[9]._replace(**change)], 10)))

    def test_one_slope_cancels_fixed_level_bias(self):
        for k in (-500., 0., 500.):
            self.assertAlmostEqual(lag.fit(list(lag.contrasts(cycle(k)))), k)

    def test_matching_shows_voltage_imbalance_and_archived_auto_separately(self):
        rows = [lag.Minute(1, 60, 345.3, .06, 30., 42.),
                lag.Minute(1, 120, 345.1, -.04, -20., -12.),
                lag.Minute(1, 180, 345.2, .001, 100., -300.)]
        pair, = lag.contrasts(rows)
        self.assertEqual((pair.positive, pair.negative), (1, 1))
        self.assertAlmostEqual(pair.diff_mv, .2)
        self.assertAlmostEqual(pair.lag, .1)
        self.assertEqual((pair.error, pair.auto), (50., 54.))

    def test_quiet_or_unmatched_data_cannot_produce_a_slope(self):
        for rows in (cycle(20.)[:3], [m for m in cycle(20.) if m.lag > 0],
                     [m._replace(lag=.001) for m in cycle(20.)]):
            self.assertIsNone(lag.fit(list(lag.contrasts(rows))))
        with redirect_stdout(StringIO()) as out:
            lag.report(cycle(20.))
        self.assertIn("K unavailable", out.getvalue())

    def test_reversed_test_and_buffer_never_refit_k(self):
        rows = cycle(500.) * 5 + (cycle(-500.) * 9)[:50]
        with redirect_stdout(StringIO()) as out:
            lag.report(rows, True)
        self.assertIn("K = +500.000", out.getvalue())
        self.assertIn("Test  40 min", out.getvalue())
        self.assertIn("with K -100.0 / 100.0", out.getvalue())

    def test_snapshot_rejects_operator_actions_or_different_reference(self):
        m = dict(model(), sensor="high1", settings={"dac": 42})
        with patch.object(lag.cal, "Store") as store:
            db = Mock()
            store.return_value.load.side_effect = [m, m, m, dict(m, reference={"lap_ns": 101.})]
            db.execute.return_value.fetchone.return_value = (10, 20, 1)
            with self.assertRaisesRegex(ValueError, "operator"):
                lag.snapshot(db, "Peninsula3", 10, 100)
            with self.assertRaisesRegex(ValueError, "reference"):
                lag.snapshot(db, "Peninsula3", 10, 100)
            self.assertIn("READ ONLY", db.execute.call_args_list[0].args[0])


if __name__ == "__main__":
    unittest.main()
