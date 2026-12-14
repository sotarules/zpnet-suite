import contextlib
import io
import json
import unittest
from datetime import UTC, datetime
from unittest.mock import patch

from tests import photons_nor_h_timescale as t
from zpnet.shared.photons_voltage import NOR_H_MODELS, FROZEN_QUADRATICS, voltage_application


def row(seq, model=t.NOR11_MODEL, n=8, dac=1.78, reset=0, alt=None):
    code = 450 + seq % 3
    high = code * 3300 / 4095
    adj = t.K * (high - t.REF) if n and model == t.NOR_H_MODEL else 0
    raw = {"n": n, "mean": 5144 + seq * 0.0001}
    pub = dict(raw, mean=raw["mean"] + adj)
    norm = dict(
        FROZEN_QUADRATICS[model],
        model_id=model,
        application=voltage_application(model),
        voltage_source="PD_OUT_HIGH1_MV",
        schema="PHOTONS_VOLTAGE_NORMALIZATION_V1",
        adc_sample_count=8,
        high_mv=high,
        adjustment_ns=adj,
        raw_flight_ns=raw,
        published_flight_ns=pub,
    )
    return {
        "id": seq,
        "p": {
            "sequence": seq,
            "time": datetime.fromtimestamp(seq, UTC).isoformat(),
            "acquisition": t.VOLTAGE_MODELS[model][0],
            "reset": reset,
            "snapshot_ok": True,
            "pd_out": {
                "sample_count": 8,
                "high_sum_counts": 8 * code,
                "high_sum_squares_counts": 8 * code**2,
                "high1_mv": round(high, 6),
            },
            "norm": norm,
            "raw": raw.copy(),
            "race": pub.copy(),
            "pd": {"status": "OK", "age_ms": 50, "raw_temperature_c": 31.0},
            "dac": dac,
            "altitude": alt,
            "gnss_mode": "3D",
            "gnss_fresh": True,
        },
    }


class ReplayTest(unittest.TestCase):
    def test_models_replay_identically(self):
        a, b = [t.point(row(1, m)["p"]) for m in (t.NOR11_MODEL, t.NOR_H_MODEL)]
        self.assertEqual(a, b)
        self.assertAlmostEqual(t.replay([a], (1,))[0][1][1], row(1, t.NOR_H_MODEL)["p"]["race"]["mean"])

    def test_rolling_replays_from_raw_without_second_adjustment(self):
        for n in (5, 10, 15, 30):
            with self.subTest(window=n):
                self.check_rolling(n)

    def check_rolling(self, n):
        rows = [row(i, NOR_H_MODELS[n]) for i in range(1, n + 5)]
        history = []
        for item in rows:
            p = item["p"]
            w = p["norm"]
            history = [w["high_mv"], *history[:n-1]]
            w[f"high{n}_seconds"] = len(history)
            w[f"high{n}_mv"] = sum(history)/len(history)
            for lag, mv in enumerate(history[1:], 1):
                w[f"high1_lag{lag}_mv"] = mv
            w["adjustment_ns"] = t.K * (w[f"high{n}_mv"] - t.REF)
            p["race"]["mean"] += w["adjustment_ns"]
            w["published_flight_ns"] = p["race"].copy()
        runs, counts = t.read(rows)
        self.assertEqual(counts[f"NOR-H{n}"], n + 4)
        for point, (_, lap) in t.replay(runs[0], (n,)):
            self.assertAlmostEqual(lap, rows[point.seq-1]["p"]["race"]["mean"], places=9)

    def test_reject_inconsistent_witness(self):
        for field in ("raw", "race"):
            bad = row(1)
            bad["p"][field]["mean"] += 0.01
            with self.assertRaisesRegex(ValueError, "detail 1"):
                t.read([bad])

    def test_boundaries_and_missing_environment(self):
        r = row(1)
        r["p"]["pd"]["age_ms"] = 4000
        r["p"] = json.dumps(r["p"])
        runs, c = t.read(
            [
                r,
                row(2),
                row(3, n=0),
                row(4),
                row(6),
                row(7, reset=1),
                row(8, reset=1, dac=1.79),
                row(9, t.NOR_H_MODEL, reset=1, dac=1.79),
            ]
        )
        self.assertEqual([len(g) for g in runs], [2, 1, 1, 1, 1, 1])
        self.assertIsNone(runs[0][0].temp)
        self.assertIsNone(runs[0][0].alt)
        self.assertEqual(c["no_lap"], 1)

    def test_causal_and_common_warmup(self):
        g = [t.Point(i, 5000, t.REF + i, None, None, 1.78) for i in range(65)]
        a = t.replay(g, (1, 5))
        self.assertEqual(len(a), 61)
        self.assertEqual(a[0][0].seq, 4)
        self.assertAlmostEqual(a[0][1][2], 5000 + 2 * t.K)
        self.assertEqual(a[:5], t.replay(g[:9], (1, 5)))
        self.assertEqual(len(list(t.minutes([a]))), 1)

    def test_thermal_walk_plus_alternating_noise(self):
        g = [
            t.Point(i, 5144 - t.K * (i // 60), t.REF + i // 60 + (-1) ** i, None, None, 1.78)
            for i in range(360)
        ]
        ms = list(t.minutes([t.replay(g, (1, 2))]))
        a, b, c = ms[0].scatter
        self.assertGreater(b, a)
        self.assertLess(c, b)
        self.assertAlmostEqual(ms[-1].means[2], ms[0].means[2])
        self.assertGreater(ms[0].means[0] - ms[-1].means[0], 0.7)

    def test_real_fast_walk_favors_instantaneous(self):
        g = [t.Point(i, 5144 - t.K * (-1) ** i, t.REF + (-1) ** i, None, None, 1.78) for i in range(130)]
        a, b, c = next(t.minutes([t.replay(g, (1, 2))])).scatter
        self.assertLess(b, 1e-6)
        self.assertAlmostEqual(a, c)
        self.assertAlmostEqual(t.fit([(r.high, r.raw) for r in g])[1], t.K)

    def test_plateau_and_lags_do_not_cross_gaps(self):
        ms = [
            t.Minute(i // 6, i * 60, h, None, (1.0,), (0.0,)) for i, h in enumerate([0] + [2000] * 10 + [0])
        ]
        self.assertIsNone(t.summit(ms, 50, 10))
        self.assertEqual(len(t.differences(ms, 1, 0)), 10)
        self.assertEqual(len(t.differences(ms, 10, 0)), 0)
        self.assertIsNone(t.summit(ms[1:11], 50, 3))

    def test_report_route(self):
        rows = [row(i, alt=2000 if 120 <= i < 840 else 10) for i in range(960)]
        out = io.StringIO()
        with patch.object(t, "campaign_rows", return_value=rows), contextlib.redirect_stdout(out):
            self.assertEqual(t.main(["zt", "Test", "--windows", "5,10", "--split", "--fast"]), 0)
        for word in ("SECOND HALF", "PRE-SUMMIT", "POST-SUMMIT", "top-first", "H10", "H1"):
            self.assertIn(word, out.getvalue())

    def test_short_report(self):
        with (
            patch.object(t, "campaign_rows", return_value=[row(1)]),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            self.assertEqual(t.main(["zt", "short"]), 2)

    def test_thermal_pairs_exclude_large_altitude_change(self):
        ms = [
            t.Minute(0, 60 * i, 0 if i < 8 else 200, 30 + i * 0.1, (5000 + i, 5000), (0, 0))
            for i in range(9)
        ]
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            t.thermal_pairs(ms, ["RAW", "H1"])
        self.assertIn(">=0.05C N=7", out.getvalue())
        self.assertIn("1000.0", out.getvalue())
