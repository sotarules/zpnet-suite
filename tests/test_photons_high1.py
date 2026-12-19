"""Host checks for one-fragment voltage custody, archival reads and manual DAC control."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from tests.photons_dac_resume_test import fixture
from tests import photons_thermal, photons_multi_fit
from tests.photons_voltage_witness import parse_row, split_epochs
from tests.photons_high1_restore_test import current_row
from zpnet.processes.photons import core
from zpnet.processes.photons.laser_dac import WRITE_DAC_AND_INPUT, requested_code
from zpnet.shared import photons_voltage as voltage


def campaign_row(code, adc_n, race_n, *, old_window=False):
    source = "PD_OUT_HIGH5_MV" if old_window else voltage.HIGH1_VOLTAGE_SOURCE
    high = code * 3300 / 4095 if adc_n else 0.0
    pd = {"sample_count": adc_n, "high_sum_counts": adc_n * code,
          "high_sum_squares_counts": adc_n * code ** 2}
    if adc_n:
        pd["high1_mv"] = round(high, 6)
    population = {"n": race_n, "mean": 5000, "min": 5000, "max": 5000,
                  "stddev": 0, "stderr": 0, "m2": 0}
    normalization = {
        "schema": "PHOTONS_VOLTAGE_NORMALIZATION_V1",
        "application": "UNIFORM_OFFSET_AT_FRAGMENT_DRAIN",
        "model_id": voltage.NOR9_MODEL, "voltage_source": source,
        **voltage.FROZEN_QUADRATICS[voltage.NOR9_MODEL],
        "temperature_model_id": voltage.THERMAL_TEMPERATURE_MODEL_ID,
        "reference_temperature_c": voltage.THERMAL_REFERENCE_C,
        "slope_ns_per_c": voltage.THERMAL_SLOPE_NS_PER_C,
        "rtd_reference_temperature_c": voltage.NOR9_RTD_REFERENCE_C,
        "rtd_span_c": voltage.NOR9_RTD_SPAN_C,
        "rtd_slope_ns_per_c": voltage.NOR9_RTD_SLOPE_NS_PER_C,
        "rtd_window_samples": voltage.NOR9_RTD_WINDOW_SAMPLES,
        "temperature_sequence": 1 if adc_n else 0, "temperature_age_ms": 0,
        "temperature_c": voltage.THERMAL_REFERENCE_C, "rtd_temperature_c": voltage.NOR9_RTD_REFERENCE_C,
        "adc_sample_count": adc_n, "high_mv": high, "adjustment_ns": 0,
        "raw_flight_ns": population, "published_flight_ns": population,
    }
    if old_window:
        # Two recorded seconds with differing codes; the window and HIGH1 disagree.
        total = (code + 800) * adc_n
        window_mv = total * 3300 / (4095 * 2 * adc_n)
        pd["high5_window"] = {
            "sample_count": 2 * adc_n, "elapsed_ms": 2000, "target_ms": 5000,
            "fragments": 2, "reference_mv": 3300, "high_sum_counts": total,
            "high_sum_squares_counts": (code ** 2 + 800 ** 2) * adc_n,
            "high_mean_mv": window_mv,
        }
        normalization.update(high5_sample_count=2 * adc_n, high5_elapsed_ms=2000,
                             high5_fragments=2, high5_complete=False, high_mv=window_mv)
    policy = {**normalization, "normalization_id": voltage.NOR9_MODEL}
    identity = voltage.NOR9_ACQUISITION_ID
    return {
        "sequence": 1, "published_at_utc": "2026-11-29T00:00:00Z", "normalization": policy,
        "photons": {"fragment_elapsed_ms": 1000, "pd_out": pd, "voltage_normalization": normalization,
                    "stats": {"reset_count": 1, "acquisition_id": identity}, "race": {"flight_ns": population}},
        "measurement": {"authority": "TEENSY.PHOTONS", "acquisition_id": identity,
                        "normalization_id": voltage.NOR9_MODEL, "correction_ns": 0,
                        "status": "FIRMWARE_CORRECTED" if race_n else "NO_ACCEPTED_RACES",
                        "raw_flight_ns": population, "normalized_flight_ns": population},
    }


class High1Test(TestCase):
    def test_empty_zero_and_sparse_observations(self):
        empty = campaign_row(0, 0, 0)
        self.assertIsNone(parse_row(1, None, empty))
        empty["photons"]["pd_out"]["high1_mv"] = 0
        with self.assertRaises(ValueError):
            parse_row(1, None, empty)
        # One sample has a mean, even for a measured zero.
        for code in (0, 4095):
            row = parse_row(1, None, campaign_row(code, 1, 1))
            self.assertEqual(row.adc_n, 1)
            self.assertEqual(row.voltage_mv, code * 3300 / 4095)

    def test_reject_disagreement_and_preserve_archived_source(self):
        current = campaign_row(500, 100, 10)
        old = parse_row(1, "trip", campaign_row(500, 100, 10, old_window=True))
        current["sequence"] = 2
        new = parse_row(2, "trip", current)
        self.assertEqual((old.window_n, new.window_n), (200, 100))
        self.assertNotEqual(old.voltage_mv, new.voltage_mv)
        self.assertEqual(split_epochs([old, new]), [[old], [new]])
        current["photons"]["pd_out"]["high1_mv"] = old.voltage_mv
        with self.assertRaises(ValueError):
            parse_row(2, "trip", current)

    def test_calibration_uses_only_fragment_voltage(self):
        self.assertEqual(photons_thermal.arguments(["zt", "Field"]).bin_seconds, 60)
        self.assertEqual(photons_thermal.arguments(["zt", "Field", "--sensor", "high"]).bin_seconds, 1)
        samples = [SimpleNamespace(run=0, time=i, temperature=v, lap_ns=5150+i, fragment_elapsed_ms=1000)
                   for i, v in enumerate((310.0, 390.0))]
        points, omitted = photons_thermal.blocks(samples, 1, high=True)
        self.assertEqual(omitted, 0)
        self.assertEqual([p.temperature for p in points], [310.0, 390.0])
        with self.assertRaises(ValueError):
            photons_thermal.blocks(samples, 2, high=True)

        row = current_row(1, 800)
        ph = row["photons"]
        ph.update(snapshot_ok=True, normalization=ph["voltage_normalization"],
                  flight=ph["race"]["flight_ns"])
        row["time"] = row["published_at_utc"]
        self.assertEqual(photons_multi_fit.observation(1, row)[3], ph["pd_out"]["high1_mv"])
        old = campaign_row(500, 100, 10, old_window=True)["photons"]
        old["pd_out"].pop("high1_mv")
        old.update(snapshot_ok=True, normalization=old["voltage_normalization"])
        self.assertIsNone(photons_multi_fit.observation(2, {"photons": old}))

    def test_raw_measurement_without_driving_dac(self):
        commands = core.COMMANDS
        self.assertTrue({"SET_DAC", "DAC_INFO", "TEMPERATURE_TARGET", "HEATER_START",
                         "HEATER_STOP", "HEATER_INFO"} <= commands.keys())
        self.assertFalse(any(k.startswith(("SERVO_", "SWEEP_")) for k in commands))

        args = {"volts": "1.60"}
        code = requested_code(args)
        dac = fixture(30000, code, code)
        dac.startup(commission=False)  # Retain the manual code in this fixture.
        acc = core.TemperatureAccumulator()
        normalizer = core.Normalizer()
        with patch.object(core, "_laser_dac", dac), patch.object(core, "_nor12") as servo:
            for seq, adc in enumerate((0, 4095, 410, 425, 500), 1):
                row = current_row(seq, 800, adc_code=adc)
                measurement = normalizer.measure(row)
                self.assertEqual(measurement["normalized_flight_ns"], measurement["raw_flight_ns"])
                self.assertEqual(measurement["correction_ns"], 0)
                self.assertIsNotNone(acc.ingest(row)["observed"]["high1"])
                self.assertEqual(dac.snapshot()["commanded_code"], 30000)
            dac._write.assert_not_called()
            result = commands["SET_DAC"](args)
            self.assertTrue(result["success"])
            servo.stop.assert_called_once_with("MANUAL")
            info = commands["DAC_INFO"](None)
            self.assertEqual(info["payload"], result["payload"])
            self.assertEqual(info["payload"]["mode"], "MANUAL")
            self.assertEqual(info["payload"]["commanded_code"], code)
            self.assertFalse({"servo", "target_mv", "feedback", "processed_feedback"}
                             & info["payload"].keys())
            dac._write.assert_called_once_with(WRITE_DAC_AND_INPUT, code)
