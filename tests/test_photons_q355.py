"""Independent anchor, interpolation, evidence and display checks."""
import unittest
from zpnet.shared.photons_advisory import advisory
from zpnet.shared.photons_voltage import (
    Q355_MODEL, NOR_H_MODELS, FROZEN_QUADRATICS, VOLTAGE_MODELS,
    q355_adjustment, voltage_adjustment, nor_h_label,
)


def publication(h=344., span=135., n=10):
    low = h - span
    witness = dict(FROZEN_QUADRATICS[Q355_MODEL], model_id=Q355_MODEL,
                   schema="PHOTONS_VOLTAGE_NORMALIZATION_V1",
                   application="UNIFORM_OFFSET_AT_FRAGMENT_DRAIN",
                   voltage_source="PD_OUT_HIGH1_MV",
                   raw_flight_ns={"n": 850 if n else 0}, high10_seconds=n,
                   high10_mv=h if n else 0., low10_mv=low if n else 0., low1_mv=low if n else 0.)
    for i in range(1, n):
        witness[f"high1_lag{i}_mv"] = h
        witness[f"low1_lag{i}_mv"] = low
    return {"photons": {"voltage_normalization": witness,
                        "race": {"flight_ns": witness["raw_flight_ns"], "missed_this_fragment": 0},
                        "science": {"excluded": {"count_this_fragment": 0}}}}


class TestHybrid(unittest.TestCase):
    def test_join(self):
        self.assertEqual(nor_h_label(Q355_MODEL), "NOR-H10Q@355")
        self.assertNotEqual(VOLTAGE_MODELS[Q355_MODEL], VOLTAGE_MODELS[NOR_H_MODELS[10]])
        for h in (355, 360, 380, 420):
            self.assertEqual(q355_adjustment(h, 207), .19714*(h-380))
        self.assertAlmostEqual(q355_adjustment(355-1e-9, 197), -4.9285)
        self.assertAlmostEqual(q355_adjustment(345, 209.82072), -7.746526)
        self.assertAlmostEqual(q355_adjustment(352, 215.82072), -5.79955966)

    def test_history(self):
        for n in (0, 1, 5, 10):
            w = publication(345, 135.17928, n)["photons"]["voltage_normalization"]
            self.assertAlmostEqual(voltage_adjustment(w, 345), -7.746526 if n else 0)
        w["low1_lag1_mv"] += 1
        with self.assertRaises(ValueError):
            voltage_adjustment(w, 345)
        w["low10_mv"] += .1
        self.assertAlmostEqual(voltage_adjustment(w, 345), -7.746526+.0118344)

    def test_lamps(self):
        for h, note in [(300,"THRESHOLD"), (324,"CRITICAL HEADROOM"), (325,"LOW HEADROOM"),
                        (335,"NOMINAL"), (344,"NOMINAL"), (350,"TRANSITION"),
                        (355,"FIT GAP"), (358.171,"NOMINAL"), (401,"OUTSIDE FIT")]:
            self.assertEqual(advisory(publication(h))[1], note)
        self.assertEqual(advisory(publication(span=140))[1], "SPAN OUT")
        self.assertEqual(advisory(publication(n=9))[1], "WARMUP")
        self.assertEqual(advisory(publication(n=0))[1], "NO LAPS")
        self.assertEqual(advisory(None)[1], "NO DATA")
        p = publication()
        p["photons"]["race"]["missed_this_fragment"] = 50
        self.assertEqual(advisory(p)[1], "MISSED RETURNS")
