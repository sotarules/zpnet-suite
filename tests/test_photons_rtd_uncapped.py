"""Boundary and replay checks for the two published RTD correction contracts."""
from unittest import TestCase

from tests.test_photons_high1 import campaign_row
from zpnet.shared import photons_voltage as voltage


def rtd_witness(model):
    witness = campaign_row(546, 800, 800)["photons"]["voltage_normalization"]
    witness["model_id"] = model
    if model == voltage.NOR9_1_MODEL:
        del witness["rtd_span_c"]
    return witness


class RtdCorrectionTest(TestCase):
    def test_signed_offset_with_synthetic_and_rtd_terms(self):
        # RTD expectations are independently tabulated in ns. Both revisions
        # still subtract the frozen synthetic term when RTD is below onset.
        for model in (voltage.NOR9_MODEL, voltage.NOR9_1_MODEL):
            witness = rtd_witness(model)
            witness["temperature_c"] = voltage.THERMAL_REFERENCE_C + 1.0
            for temp_c, old_ns, new_ns in (
                (31.0, 0.0, 0.0),
                (32.8, 0.0, 0.0),
                (33.0, -0.98, -0.98),
                (33.26, -2.254, -2.254),
                (33.33, -2.254, -2.597),
                (34.8, -2.254, -9.8),
            ):
                with self.subTest(model=model, temp_c=temp_c):
                    witness["rtd_temperature_c"] = temp_c
                    expected = old_ns if model == voltage.NOR9_MODEL else new_ns
                    self.assertAlmostEqual(
                        voltage.voltage_adjustment(witness, 440), expected - 0.848958168665,
                        places=10)

    def test_uncapped_contract_rejects_recorded_span_and_high5(self):
        witness = rtd_witness(voltage.NOR9_1_MODEL)
        self.assertNotIn("rtd_span_c", voltage.voltage_coefficient_fields(witness["model_id"]))
        with self.assertRaises(ValueError):
            voltage.voltage_adjustment(dict(witness, rtd_span_c=0.46), 440)
        with self.assertRaises(ValueError):
            voltage.voltage_adjustment(dict(witness, voltage_source="PD_OUT_HIGH5_MV"), 440)
        old = rtd_witness(voltage.NOR9_MODEL)
        old.update(voltage_source="PD_OUT_HIGH5_MV", rtd_temperature_c=34.8)
        self.assertAlmostEqual(voltage.voltage_adjustment(old, 440), -2.254)

    def test_uncapped_preserves_temperature_lease(self):
        witness = rtd_witness(voltage.NOR9_1_MODEL)
        witness["temperature_sequence"] = 0
        with self.assertRaises(ValueError):
            voltage.voltage_adjustment(witness, 440)
        witness["raw_flight_ns"] = {"n": 0}
        self.assertEqual(voltage.voltage_adjustment(witness, 440), 0.0)
