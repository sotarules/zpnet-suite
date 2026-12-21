"""zt photons_raw500_test — short-pulse RAW publication, restart and scope witness."""
import io
import json
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_voltage_witness as witness
from tests.photons_high1_restore_test import current_row
from tests.photons_nor12r_test import buckets
from tests.photons_nor13b_test import publish
from zpnet.processes.photons import core
from zpnet.shared.photons_voltage import RAW500_ACQUISITION_ID


def observation(seq, n, counts, code=None):
    row = current_row(seq, n, code or 0, race_cycles=3090)
    del row["campaign"]
    row["gnss"] = {}
    ph = row["photons"]
    if code is None:
        ph["pd_out"] = dict(sample_count=0, high_sum_counts=0, high_sum_squares_counts=0)
        fw = ph["voltage_normalization"]
        fw["adc_sample_count"] = 0
        fw.pop("high_mv", None)
    ph["pd_out"].update(low_acquisition="PRELAUNCH_MEDIAN3_V1", low_sample_count=1,
                        low_sum_counts=300, low_sum_squares_counts=90000, low1_mv=300*3300/4095)
    counts[seq] = n
    buckets(row, counts)
    row["pd_out_statistics"] = core._pd_out_statistics(ph)
    row["measurement"] = core.Normalizer().measure(row)
    row["nor12"] = dict(schema="PI_PHOTONS_NOR12_V1", sequence=seq, enabled=True,
                        mode="rolling", status="FIXED", reason="RAW", samples=0,
                        delta_v=0., next_dac_v=1.749992, midpoint_mv=None, error_mv=None)
    return row


class Raw500(unittest.TestCase):
    def test_races_not_crossings_and_campaign_restart(self):
        analysis, counts = core.AnalysisState(), {}
        owner = dict(campaign="Scope", campaign_id=7, started_at="UTC", start_after_sequence=1,
                     lap_bookend_window="60_min", lap_model="RAW")
        with patch.multiple(core, _active_campaign=owner, _closing_campaigns=[],
                            _latest_photons=None, _cadence_mark=lambda *args: None):
            for seq, code in enumerate((0, None, 4095, 300, None), 1):
                row = observation(seq, 100*seq, counts, code)
                if seq > 1:
                    fw = dict(campaign="Scope", schema=core.LANTERN_FRAGMENT_SCHEMA,
                              start_after_sequence=1, public_count=seq-1, final=seq == 5,
                              stop_after_sequence=5, stats=dict(lap_count=sum(counts.values())-100,
                                                               mean_lap_ns=5150.))
                    row["campaign"] = core._campaign_decoration_from_firmware(fw, {}, row)
                snap = publish(analysis, row)
                result = row["nor12r"]
                self.assertEqual((result["model"], result["adjustment_ns"], result["lap_ns"]),
                                 ("RAW", 0., 5150.))
                self.assertEqual(result["lap_buckets"], row["photons"]["stats"]["lap_buckets"])
                observed = row["temperature_stats"]["observed"]
                self.assertEqual(observed["high1"], row["photons"]["pd_out"].get("high1_mv"))
                self.assertAlmostEqual(observed["low1"], 300*3300/4095, places=6)
                core._latest_photons = row
                if seq == 2:
                    analysis = core.AnalysisState()
                    analysis.restore(row, json.loads(json.dumps(snap)))
            self.assertEqual(row["lap_scatter"]["windows"]["60_min"]["n"], 5)
            self.assertEqual(result["lap_buckets"]["60_min"]["sample_count"], 1500)
            campaign = row["campaign"]
            self.assertEqual(campaign["stats"]["lap_count"], 1400)
            for key in ("start_lap_ns", "mean_lap_ns", "end_lap_ns"):
                self.assertEqual(campaign[key], 5150.)
            self.assertNotIn("nor13b_population", campaign)

    def test_no_races_still_means_no_lap(self):
        row = observation(1, 0, {})
        with patch.object(core, "_cadence_mark"):
            publish(core.AnalysisState(), row)
        self.assertIsNone(row["nor12r"]["lap_ns"])
        self.assertIsNone(row["nor12r"]["normalized_flight_ns"])

    def test_strict_scope_report_without_any_high_samples(self):
        analysis, counts, records = core.AnalysisState(), {}, []
        with patch.object(core, "_cadence_mark"):
            for seq in range(1, 62):
                row = observation(seq, 810+seq%2, counts)
                publish(analysis, row)
                # Replay an archived R500 RAW record, independent of the live QFI4 setting.
                row["photons"]["stats"]["acquisition_id"] = RAW500_ACQUISITION_ID
                row["photons"]["race"]["pulse_ns"] = 500
                row["measurement"]["acquisition_id"] = RAW500_ACQUISITION_ID
                row["measurement"]["acquisition_signature"] = core.acquisition_signature(row)
                records.append((seq, None, row))

        def check(expected, *args):
            out = io.StringIO()
            with patch.object(witness, "database_rows", return_value=reversed(records)), redirect_stdout(out):
                rc = witness.main(["witness", "--fast", "--require-raw", *args])
            self.assertEqual(rc, expected, out.getvalue()[-500:])
            return out.getvalue()

        self.assertIn("unchanged=61/61", check(0))
        self.assertEqual(json.loads(check(0, "--jsonl").splitlines()[-1])["raw_60s_checked"], 2)
        with patch.dict(row["photons"]["race"], pulse_ns=5000):
            self.assertIn("500 ns", check(2))
        with patch.dict(row["nor12r"], adjustment_ns=.01):
            self.assertIn("differs from firmware timing", check(2))
        # Even two identical buckets must close against the observed races.
        for source in (row["photons"]["stats"], row["nor12r"]):
            source["lap_buckets"]["60_sec"]["mean_lap_ns"] += .01
        self.assertIn("race-weighted LAP mismatch", check(2))


if __name__ == "__main__":
    unittest.main(verbosity=2)
