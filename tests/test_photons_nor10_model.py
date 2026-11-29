"""Replay the NOR10 warming, cooling and transition witnesses."""
from unittest import TestCase

from tests.test_photons_rtd_uncapped import rtd_witness
from zpnet.shared import photons_voltage as v


def directional_witness():
    return dict(rtd_witness(v.NOR9_1_MODEL), model_id=v.NOR10_MODEL,
                temperature_c=v.THERMAL_REFERENCE_C + 1, rtd_temperature_c=33.8,
                warm_reference_temperature_c=v.NOR10_WARM_REFERENCE_C,
                warm_slope_ns_per_c=v.NOR10_WARM_SLOPE_NS_PER_C,
                warm_offset_ns=v.NOR10_WARM_OFFSET_NS, thermal_lag_s=v.NOR10_THERMAL_LAG_S,
                lagged_temperature_c=v.NOR10_WARM_REFERENCE_C + 0.5, warm_weight_permille=0)


class Nor10ModelTest(TestCase):
    def test_signed_adjustment_for_both_branches_and_blend(self):
        witness = directional_witness()
        cool = -0.848958168665 - 4.9
        warm = -4.231  # Frozen Overnight1 fit at 33.2 C.
        for permille, expected in ((0, cool), (250, 0.75 * cool + 0.25 * warm), (1000, warm)):
            with self.subTest(permille=permille):
                witness["warm_weight_permille"] = permille
                self.assertAlmostEqual(v.voltage_adjustment(witness, 440), expected, places=10)

    def test_archived_witness_preserves_its_own_law(self):
        old = rtd_witness(v.NOR9_1_MODEL)
        old.update(temperature_c=v.THERMAL_REFERENCE_C + 1, rtd_temperature_c=33.8)
        self.assertEqual(v.voltage_adjustment(old, 440), v.voltage_adjustment(directional_witness(), 440))
        self.assertNotIn("thermal_lag_s", v.voltage_coefficient_fields(v.NOR9_1_MODEL))
        self.assertNotIn("warm_weight_permille", v.voltage_coefficient_fields(v.NOR10_MODEL))

    def test_reject_inconsistent_witness(self):
        witness = directional_witness()
        for changes in ({"warm_weight_permille": -1}, {"warm_weight_permille": 1001},
                        {"warm_weight_permille": 0.5}, {"lagged_temperature_c": float("nan")},
                        {"warm_slope_ns_per_c": -4}, {"thermal_lag_s": 0},
                        {"voltage_source": "PD_OUT_HIGH5_MV"}, {"rtd_span_c": 0.46}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                v.voltage_adjustment(dict(witness, **changes), 440)

    def test_empty_fragment_needs_no_thermal_observation(self):
        witness = directional_witness()
        witness.update(temperature_sequence=0, raw_flight_ns={"n": 0})
        self.assertEqual(v.voltage_adjustment(witness, 440), 0)
        witness["raw_flight_ns"]["n"] = 1
        with self.assertRaises(ValueError):
            v.voltage_adjustment(witness, 440)
