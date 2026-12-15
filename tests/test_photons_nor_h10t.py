import io
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

from tests import photons_nor_h10t as report


def sample(i):
    high = 350 + (i % 7)
    pd = 30+i/100
    raw = 5100 - .21*(high-380) + .91*(pd-30)
    return report.Recorded(i*60, raw, None, 5100+i/10, high, pd, 29+i/200, 3)


class H10T(unittest.TestCase):
    def test_frozen_sign_and_reference(self):
        m = sample(0)._replace(raw=5140, high=380, pd=30)
        self.assertAlmostEqual(report.h10t(m), 5140)
        self.assertAlmostEqual(report.h10t(m._replace(q=0, high=370, pd=31)), 5137.1686)

    def test_joint_freezes_slopes_and_preserves_held_out_step(self):
        ms = list(map(sample, range(32)))
        ms[-1] = ms[-1]._replace(raw=ms[-1].raw+.123)
        with redirect_stdout(io.StringIO()):
            out = report.score(ms[:16], ms, 16)
        self.assertAlmostEqual(out["Joint-PD"][-1], 123, places=5)
        self.assertAlmostEqual(out["Joint-RTD"][-1], 123, places=5)
        self.assertEqual(len(out["H10T"]), 32)
        self.assertAlmostEqual(out["Q355"][-1], 3100)

    def test_degenerate_fits(self):
        ms = [sample(i)._replace(high=350+i, rtd=29) for i in range(20)]
        self.assertIsNone(report.coefficients(ms, "pd", joint=True))
        self.assertIsNone(report.coefficients(ms, "rtd"))

    def test_external_campaign_keeps_training_and_test_separate(self):
        train = list(map(sample, range(20)))
        test = list(map(sample, range(24, 37)))
        with patch.object(report, "load_recorded", side_effect=[train, test]), \
                patch.object(report, "score") as score, redirect_stdout(io.StringIO()):
            report.main(["zt", "A", "--validate", "B", "--fast"])
        score.assert_called_once_with(train, test, 0, False)


def live_row(seq):
    from zpnet.shared.photons_voltage import FROZEN_QUADRATICS, VOLTAGE_MODELS
    high = 430*3300/4095
    low = 260*3300/4095
    raw = dict(mean=5150., n=800)
    adj = .19714*(high-380)-.43
    pub = dict(mean=5150.+adj, n=800)
    w = dict(FROZEN_QUADRATICS[report.H10T_MODEL], model_id=report.H10T_MODEL,
             schema="PHOTONS_VOLTAGE_NORMALIZATION_V1", voltage_source="PD_OUT_HIGH1_MV",
             application="UNIFORM_OFFSET_AT_FRAGMENT_DRAIN", pd_cut_ms=4000,
             temperature_status="OK", temperature_source="PI.I2C1.BME280.0x77",
             temperature_c=30.5, temperature_sequence=seq-1, temperature_age_ms=1300,
             high_mv=high, high10_mv=high, high10_seconds=10, adc_sample_count=800,
             raw_flight_ns=raw, published_flight_ns=pub, adjustment_ns=adj)
    w.update({f"high1_lag{i}_mv": high for i in range(1, 10)})
    return {"p": dict(sequence=seq, reset=0, snapshot_ok=True, norm=w, raw=raw, race=pub,
                      acquisition=VOLTAGE_MODELS[report.H10T_MODEL][0], time="2026-12-15T05:20:00+00:00",
                      dac=1.78, gnss_fresh=False, fragment_elapsed_ms=1000,
                      pd=dict(status="OK", age_ms=20, raw_temperature_c=44.),
                      rtd=dict(status="OK", age_ms=80, raw_temperature_c=29.),
                      core=dict(sequence=seq, retained_count=800, retained_mean_cycles=3090,
                                dwt_cycles_per_second=600000000),
                      science=dict(exclusion_reasons=dict(projection_invalid_this_fragment=0)),
                      pd_out=dict(high1_mv=high, sample_count=800, high_sum_counts=430*800,
                                  high_sum_squares_counts=430**2*800, low1_mv=low,
                                  low_sum_counts=260*800, low_sample_count=800))}


class H10TActual(unittest.TestCase):
    def test_recorded_not_system_and_no_cross_gap(self):
        rows = [live_row(i) for i in range(20, 150)]
        del rows[50]["p"]["pd_out"]["low1_mv"]
        with redirect_stdout(io.StringIO()):
            m, = report.recorded_minutes(rows)
        self.assertEqual(m.seq, 80)
        self.assertEqual(m.pd, 30.5)
        self.assertAlmostEqual(m.published, rows[-1]["p"]["race"]["mean"])
        self.assertAlmostEqual(m.q, 5150 + report.q355_adjustment(m.high, 260*3300/4095))
        self.assertAlmostEqual(m.linear-.43, m.published)

    def test_historical_q355_does_not_require_live_h10t_fields(self):
        from zpnet.shared.photons_voltage import FROZEN_QUADRATICS, VOLTAGE_MODELS
        rows = [live_row(i) for i in range(20, 80)]
        for row in rows:
            p = row["p"]
            w = p["norm"]
            for k in list(w):
                if "temperature" in k or k in ("pd_cut_ms", "slope_ns_per_c"):
                    del w[k]
            low = p["pd_out"]["low1_mv"]
            w.update(FROZEN_QUADRATICS[report.Q355_MODEL], model_id=report.Q355_MODEL,
                     low1_mv=low, low10_mv=low)
            w.update({f"low1_lag{i}_mv": low for i in range(1, 10)})
            w["adjustment_ns"] = report.q355_adjustment(w["high10_mv"], low)
            p["race"]["mean"] = p["raw"]["mean"] + w["adjustment_ns"]
            p["acquisition"] = VOLTAGE_MODELS[report.Q355_MODEL][0]
            p["pd"]["raw_temperature_c"] = 30
        with redirect_stdout(io.StringIO()):
            m, = report.recorded_minutes(rows)
        self.assertIsNone(m.published)
        self.assertEqual(m.pd, 30.)
        self.assertAlmostEqual(m.q, p["race"]["mean"])
        self.assertAlmostEqual(report.h10t(m), m.linear)

    def test_reject_wrong_cut_projection_or_low(self):
        for branch, key, error in (("norm", "temperature_sequence", "preceding"),
                                   ("core", "retained_mean_cycles", "DWT"),
                                   ("pd_out", "low1_mv", "LOW1")):
            row = live_row(50)
            row["p"][branch][key] += 1
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, error):
                report.recorded_minutes([row])
