"""Raw-rail reproduction of reference ratios on TEMPEST archive rows."""

from dataclasses import replace
import unittest

from tests import reference_relaxation_court as court


def sample():
    rate = 600_000_000
    science = {"delta_raw_valid": True, "delta_raw_reference_interval_cycles": rate + 3,
               "delta_raw_clock_interval_cycles": rate}
    campaign = {"ocxo1": {"science": science}, "ocxo2": {"science": science},
                "status": {"timeline_valid": True},
                "disposition": {"status": "ACCEPT", "science_eligible": True}}
    raw = {lane: {"observed_cycles": rate, "snapshot_ok": True, "valid": True}
           for lane in ("pps", "vclock", "ocxo1", "ocxo2")}
    control = {"dither_operator_enabled": False, "ocxo1": {"target_code": 1}, "ocxo2": {"target_code": 2}}
    return campaign, {"dwt_cycles_per_second": rate}, raw, {"reset_count": 1, "update_count": 1000}, control, {}, {}


class TestReferenceFallback(unittest.TestCase):
    def test_excluded_interval_reverses_as_recorded(self):
        state = court.CourtState()
        campaign, anchor, raw, *tail = sample()
        for second in range(1, 60):
            row = court.build_row(second, second, campaign, anchor, raw, *tail, second - 1)
            court.update_state(state, row)
        second = 60
        raw["vclock"]["observed_cycles"] += 231
        row = court.build_row(second, second, campaign, anchor, raw, *tail, second - 1)
        normal, notes = court.update_state(state, row)
        self.assertAlmostEqual(normal.vc_common, 5, places=5)
        self.assertAlmostEqual(normal.ref_minus_v60, (60 * 3 - 231) / 60)
        self.assertIn("REF_V=-228cy", notes)

        raw["vclock"].update(valid=False, observed_cycles=600_000_000 - 231)
        campaign.update(ocxo1={"science": {"delta_raw_valid": False}},
                        ocxo2={"science": {"delta_raw_valid": False}},
                        disposition={"status": "SCIENCE_EXCLUDE", "science_eligible": False})
        row = court.build_row(61, 61, campaign, anchor, raw, *tail, 60)
        after, notes = court.update_state(state, row)
        self.assertIn("RAW_FALLBACK=VCLOCK+OCXO1+OCXO2", notes)
        self.assertEqual(after.pv60, 0)
        self.assertEqual(after.pp_common, 0)
        self.assertAlmostEqual(after.vc_common, (59 * 3 - 231) / 36, places=5)
        self.assertIsNone(after.ref_minus_v60)
        self.assertIsNone(after.ref_minus_cps60)

    def test_missing_rail_only_breaks_windows_that_use_it(self):
        campaign, anchor, raw, *tail = sample()
        del campaign["ocxo1"]
        raw["ocxo1"].update(snapshot_ok=False, observed_cycles=600_000_000)
        row = court.build_row(1, 1, campaign, anchor, raw, *tail, None)
        state = court.CourtState()
        for second in range(1, 61):
            data, notes = court.update_state(state, replace(row, count=second))
        self.assertIsNone(data.vc60["OCXO1"])
        self.assertIsNone(data.pp_common)
        self.assertAlmostEqual(data.vc60["OCXO2"], 5, places=5)
        self.assertAlmostEqual(data.ref_minus_v60, 3)
        self.assertEqual(data.pv60, 0)
        self.assertIn("MISSING=OCXO1", notes)
        after_gap, _ = court.update_state(state, replace(row, count=62, gap=True, previous_count=60))
        self.assertIsNone(after_gap.pv60)

    def test_false_science_flag_retains_words_and_sentinels_are_missing(self):
        campaign, anchor, raw, *tail = sample()
        campaign["ocxo1"]["science"]["delta_raw_valid"] = False
        raw["vclock"]["observed_cycles"] = 0xffffffff
        row = court.build_row(1, 1, campaign, anchor, raw, *tail, None)
        self.assertIsNotNone(row.lanes["OCXO1"])
        self.assertIsNone(row.observed["VCLOCK"])
        campaign["ocxo1"]["science"]["delta_raw_reference_interval_cycles"] = 0xffffffff
        row = court.build_row(1, 1, campaign, anchor, raw, *tail, None)
        self.assertIsNone(row.lanes["OCXO1"])

    def test_conflicting_archived_ref_words_are_detected(self):
        campaign, anchor, raw, *tail = sample()
        campaign["ocxo1"]["science"] = dict(campaign["ocxo1"]["science"], delta_raw_valid=False,
                                             delta_raw_reference_interval_cycles=599_999_000)
        with self.assertRaisesRegex(ValueError, "reference disagreement"):
            court.build_row(1, 1, campaign, anchor, raw, *tail, None)
