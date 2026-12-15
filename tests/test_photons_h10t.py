"""NOR-H10T producer evidence, independent reconstruction and advisory."""
import unittest

from tests.photons_voltage_witness import parse_row
from zpnet.shared.photons_advisory import advisory
from zpnet.shared.photons_voltage import (
    FROZEN_QUADRATICS, H10T_MODEL, VOLTAGE_MODELS, nor_h_label, voltage_adjustment,
)


def witness(h=350., t=30., seconds=10):
    w = dict(FROZEN_QUADRATICS[H10T_MODEL], model_id=H10T_MODEL,
             schema="PHOTONS_VOLTAGE_NORMALIZATION_V1", voltage_source="PD_OUT_HIGH1_MV",
             application="UNIFORM_OFFSET_AT_FRAGMENT_DRAIN", pd_cut_ms=4000,
             temperature_status="OK", temperature_source="PI.I2C1.BME280.0x77",
             temperature_c=t, temperature_sequence=29, temperature_age_ms=1300,
             high_mv=h, high10_mv=h if seconds else 0., high10_seconds=seconds,
             raw_flight_ns={"n": 800 if seconds else 0})
    for i in range(1, seconds):
        w[f"high1_lag{i}_mv"] = h
    return w


class TestH10T(unittest.TestCase):
    def test_history_and_sign(self):
        self.assertEqual(nor_h_label(H10T_MODEL), "NOR-H10T")
        self.assertEqual(VOLTAGE_MODELS[H10T_MODEL][0], 0x48313054)
        for seconds in (1, 3, 10):
            for t in (-40, 29.123456, 30, 85):
                w = witness(350, t, seconds)
                self.assertAlmostEqual(voltage_adjustment(w, 350), -5.9142 - .86*(t-30))
        w = witness(380, 31, 2)
        w.update(high1_lag1_mv=360., high10_mv=370.)
        self.assertAlmostEqual(voltage_adjustment(w, 380), -2.8314)
        w["high10_mv"] = 380.
        with self.assertRaises(ValueError):
            voltage_adjustment(w, 380)

    def test_sample_contract(self):
        for k, v in (("slope_ns_per_c", .85), ("reference_temperature_c", 32),
                     ("temperature_source", "PI.I2C1.BME280.0x76"),
                     ("temperature_c", float("nan")), ("temperature_c", 30.1234567),
                     ("temperature_age_ms", 3001), ("temperature_age_ms", -1),
                     ("temperature_sequence", 0), ("temperature_status", "NO_FRESH_PD")):
            with self.subTest(k=k, v=v), self.assertRaises(ValueError):
                voltage_adjustment({**witness(), k: v}, 350)
        w = witness(seconds=0)
        self.assertEqual(voltage_adjustment(w, 350), 0.)
        w["temperature_status"] = "NO_FRESH_PD"
        for key in ("temperature_c", "temperature_sequence", "temperature_age_ms"):
            del w[key]
        self.assertEqual(voltage_adjustment(w, 350), 0.)
        self.assertEqual(advisory({"photons": {"voltage_normalization": w}}), ("red", "NO FRESH PD"))

    def test_witness_report(self):
        h = 440*3300/4095
        w = witness(h, 30.5)
        delta = .19714*(h-380)-.43
        raw = dict(n=800, mean=5150., min=5150., max=5150., m2=0., stddev=0., stderr=0.)
        pub = dict(raw, mean=5150.+delta, min=5150.+delta, max=5150.+delta)
        w.update(raw_flight_ns=raw, published_flight_ns=pub, adjustment_ns=delta, adc_sample_count=800)
        payload = dict(sequence=30, published_at_utc="2026-12-15T05:20:00Z",
                       normalization=dict(w, normalization_id=H10T_MODEL),
                       measurement=dict(acquisition_id=0x48313054, normalization_id=H10T_MODEL,
                                        authority="TEENSY.PHOTONS", status="FIRMWARE_CORRECTED",
                                        normalized_flight_ns=pub, raw_flight_ns=raw, correction_ns=-delta),
                       photons=dict(stats=dict(acquisition_id=0x48313054, reset_count=0),
                                    voltage_normalization=w, fragment_elapsed_ms=1000,
                                    science=dict(exclusion_reasons=dict(projection_invalid_this_fragment=0)),
                                    core=dict(sequence=30, retained_count=800, retained_mean_cycles=3090,
                                              dwt_cycles_per_second=600000000),
                                    pd_out=dict(high1_mv=h, sample_count=800, high_sum_counts=440*800,
                                                high_sum_squares_counts=440**2*800),
                                    race=dict(flight_ns=pub)))
        row = parse_row(1, "Trial", payload)
        self.assertAlmostEqual(row.thermal_term_ns, -.43)
        self.assertAlmostEqual(row.voltage_term_ns+row.thermal_term_ns, delta)
        w["temperature_sequence"] = 28
        with self.assertRaises(ValueError):
            parse_row(1, "Trial", payload)

    def test_advisory(self):
        def note(w, low=215):
            return advisory({"photons": {
                "voltage_normalization": w, "pd_out": {"low1_mv": low},
                "race": {"flight_ns": w["raw_flight_ns"], "missed_this_fragment": 0},
                "science": {"excluded": {"count_this_fragment": 0}},
            }})[1]
        self.assertEqual(note(witness(352)), "NOMINAL")
        self.assertEqual(note(witness(356)), "NOMINAL")
        self.assertEqual(note(witness(347.993, 32.183), low=201.491), "NOMINAL")
        # Cold-side operating point: HIGH1 and the applied HIGH10 are distinct.
        cold = dict(witness(384.0, 30.2751), high_mv=384.319)
        self.assertEqual(note(cold, low=237.772), "NOMINAL")
        self.assertEqual(note(dict(cold, high_mv=304), low=237.772), "LOW HEADROOM")
        for high, low, label in [
            (270, 200, "THRESHOLD"), (350, 270, "THRESHOLD"),
            (294, 200, "CRITICAL HEADROOM"), (350, 246, "CRITICAL HEADROOM"),
            (295, 200, "LOW HEADROOM"), (350, 245, "LOW HEADROOM"),
            (335, 235, "NOMINAL"), (365, 200, "NOMINAL"),
            (334, 200, "OUTSIDE BAND"), (390.001, 200, "OUTSIDE BAND"),
            (390, 240, "NOMINAL"), (384, 240.001, "LOW HEADROOM"),
            (384, 245, "LOW HEADROOM"), (384, 245.001, "CRITICAL HEADROOM"),
        ]:
            self.assertEqual(note(witness(high), low), label)
        self.assertEqual(note(dict(witness(), high_mv=290)), "CRITICAL HEADROOM")
        # Warm-side operating point. Widen only the applied BME PD band.
        warm = dict(witness(355.27, 32.6225), high_mv=355.211)
        self.assertEqual(note(warm, low=210.512), "NOMINAL")
        self.assertEqual(note(warm, low=241), "LOW HEADROOM")
        self.assertEqual(note(dict(warm, temperature_status="NO_FRESH_PD")), "NO FRESH PD")
        for t in (29.69, 32.50, 32.75):
            self.assertEqual(note(witness(t=t)), "NOMINAL")
        for t in (29.68, 32.7501):
            self.assertEqual(note(witness(t=t)), "OUTSIDE BAND")
        self.assertEqual(note(witness(seconds=9)), "WARMUP")
