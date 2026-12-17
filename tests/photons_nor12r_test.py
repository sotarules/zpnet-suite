"""zt photons_nor12r_test — D replay, in-memory NOR12, windows and restart. No hardware."""
import copy
from contextlib import redirect_stdout
from datetime import datetime, timedelta, timezone
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor12_test as servo
from tests import photons_voltage_witness as witness
from tests.photons_high1_restore_test import current_row
from tests.photons_voltage_witness import parse_row
from zpnet.processes.photons import core, nor12r
from zpnet.shared.photons_voltage import NOR11_ACQUISITION_ID
from zpnet.processes.photons.lap_scatter import LapScatter, LEGACY_CHECKPOINT, WINDOWS


def sample(seq, n=800, err=-.625, status="LIMIT LOW"):
    row = current_row(seq, n, race_cycles=3090)  # RAW = 5150 ns
    row["photons"]["race"]["pulse_ns"] = 5000
    row["photons"]["stats"]["acquisition_id"] = NOR11_ACQUISITION_ID
    del row["campaign"]
    stamp = (datetime(2026, 12, 15, tzinfo=timezone.utc) + timedelta(seconds=seq)).isoformat()
    row["published_at_utc"] = stamp
    row["context_timing"].update(context_at_utc=stamp, fragment_received_at_utc=stamp)
    with patch.object(core, "ACQUISITION_ID", NOR11_ACQUISITION_ID):
        row["measurement"] = core.Normalizer().measure(row)
    row["nor12"] = dict(schema="PI_PHOTONS_NOR12_V1", sequence=seq, enabled=True,
                        mode="rolling", status=status, samples=5, threshold_mv=270.,
                        error_mv=err, midpoint_mv=270-err, low5_mv=225., high5_mv=315-2*err)
    return row


def buckets(row, counts):
    """Synthetic producer endpoints; counts are indexed by epoch update_count."""
    stats = row["photons"]["stats"]
    update = stats["update_count"]
    stats["lap_buckets"] = {}
    stats["rolling_ppb_checkpoint"] = {}
    for key, span in (*WINDOWS[1:], ("total", update)):
        start = max(0, update - span)
        if span > 600 and start:
            start = 1 + 60 * ((start + 58) // 60)
        n = sum(v for i, v in counts.items() if start < i <= update)
        if n:
            stats["lap_buckets"][key] = dict(sample_count=n, mean_lap_ns=5150.)
            stats["rolling_ppb_checkpoint"][key] = {"anchor": {"sequence": start}}


class Residual(unittest.TestCase):
    def test_signed_ramp_and_no_carry(self):
        for err, weight, adj in ((0., 0., 0.), (-.25, 0., 0.), (-.625, .5, .3125),
                                 (-1., 1., 1.), (-5., 1., 5.)):
            row = sample(1, err=err)
            original = copy.deepcopy(row)
            r = nor12r.result(row)
            self.assertEqual(row, original)
            self.assertEqual((r["weight"], r["adjustment_ns"], r["lap_ns"]),
                             (weight, adj, 5150. + adj))
            flight = original["measurement"]["raw_flight_ns"]
            for key, value in flight.items():
                self.assertEqual(r["normalized_flight_ns"][key],
                                 value + adj if key in ("mean", "min", "max") else value)
        for status in ("LOCKED", "LIMIT HIGH", "TRACKING", "SETTLING", "HOLD",
                       "WAITING", "PAUSED", "FAULT", "WARMUP"):
            self.assertEqual(nor12r.result(sample(1, status=status))["adjustment_ns"], 0)
        row = sample(2)
        for change in (dict(samples=4), dict(enabled=False), dict(sequence=1), dict(threshold_mv=300),
                       dict(error_mv=None), dict(error_mv=float("nan")), dict(error_mv=2)):
            with patch.dict(row["nor12"], change):
                self.assertEqual(nor12r.result(row)["adjustment_ns"], 0)
        del row["nor12"]
        self.assertEqual(nor12r.result(row)["adjustment_ns"], 0)
        empty = nor12r.result(sample(3, n=0))
        self.assertEqual((empty["raw_ns"], empty["lap_ns"], empty["adjustment_ns"]), (None, None, 0))

    def test_fixed_drive_and_historical_residual_witness(self):
        rig = servo.Loop()
        self.addCleanup(rig.doCleanups)
        rig.setUp()
        rig.command("SET_DAC", code=servo.MIN_CODE)
        rig.arm()
        before = len(rig.log)
        seen = []

        def inspect(seq, name, row):
            # Replay these decision values under the archived long-pulse identity.
            row["photons"]["stats"].update(lap_buckets={}, rolling_ppb_checkpoint={},
                                            acquisition_id=NOR11_ACQUISITION_ID)
            row["photons"]["race"]["pulse_ns"] = 5000
            row["measurement"]["acquisition_id"] = NOR11_ACQUISITION_ID
            row["measurement"]["acquisition_signature"] = core.acquisition_signature(row)
            raw = copy.deepcopy(row["photons"])
            row["nor12r"] = nor12r.result(row)
            row["nor12r"]["lap_buckets"] = {}
            obs = parse_row(seq, name, row)
            self.assertEqual(row["photons"], raw)
            seen.append(row)
            return obs

        with patch.object(servo, "parse_row", inspect):
            for _ in range(8):
                rig.tick(lo=225., hi=318.)
            for _ in range(6):
                rig.tick(lo=225., hi=315.)
        self.assertEqual(len(rig.log), before)
        # Fixed drive reports the same optical error but must not apply the preview.
        self.assertAlmostEqual(seen[7]["nor12"]["error_mv"], -1.5, places=3)
        for row in (seen[7], seen[-1]):
            self.assertEqual(row["nor12"]["status"], "FIXED")
            self.assertEqual(row["nor12r"]["adjustment_ns"], 0)
        # Replay the old controller decisions through the independent witness too.
        for original, status, expected in ((seen[-1], "LOCKED", 0.), (seen[7], "LIMIT LOW", 1.5)):
            historical = copy.deepcopy(original)
            historical["nor12"].update(status=status, reason="")
            inspect(historical["sequence"], "Test", historical)
            self.assertAlmostEqual(historical["nor12r"]["adjustment_ns"], expected, places=3)
        historical["nor12r"]["adjustment_ns"] *= -1
        with self.assertRaises(ValueError):
            parse_row(historical["sequence"], "Test", historical)

    def test_race_weighting_expiration_gaps_and_recovery(self):
        acc = LapScatter()
        counts = {}
        for seq in (1, 2, 60, 61, 601, 3601, 28801, 86401):
            counts[seq] = 100 if seq == 1 else 300
            row = sample(seq, n=counts[seq], status="LIMIT LOW" if seq == 1 else "LOCKED")
            buckets(row, counts)
            row["nor12r"] = nor12r.result(row)
            row["lap_scatter"] = acc.ingest(row)
            adjusted = row["nor12r"]["lap_buckets"] = acc.corrected_buckets(row)
            for key, bucket in row["photons"]["stats"]["lap_buckets"].items():
                expected = .3125 * 100 / bucket["sample_count"] if seq <= dict(WINDOWS).get(key, seq) else 0.
                self.assertAlmostEqual(adjusted[key]["mean_lap_ns"], 5150 + expected)
            if seq == 2:
                self.assertEqual(row["lap_scatter"]["windows"]["60_sec"]["mean_ns"], 5150 + .3125/2)
                self.assertEqual(adjusted["60_sec"]["mean_lap_ns"], 5150 + .3125/4)
            image = json.loads(json.dumps(acc.checkpoint()))
            acc = LapScatter()
            acc.restore(row, image)
        image["current"][-1] += 1_000_000
        with self.assertRaises(ValueError):
            LapScatter().restore(row, image)

    def test_missed_hour_boundary_after_restart(self):
        # At cut 3662 the minute anchor is 121. Its prefix must be subtracted
        # even though that cut has expired from the second history.
        acc = LapScatter()
        counts = {1: 100, 121: 200, 122: 300, 3661: 100}
        for seq, n in counts.items():
            row = sample(seq, n, status="LOCKED" if seq == 3661 else "LIMIT LOW")
            buckets(row, counts)
            row["nor12r"] = nor12r.result(row)
            row["lap_scatter"] = acc.ingest(row)
            row["nor12r"]["lap_buckets"] = acc.corrected_buckets(row)
        restored = LapScatter()
        restored.restore(row, json.loads(json.dumps(acc.checkpoint())))
        self.assertNotIn(121, restored.seconds)

        def point(seq):
            n = sum(v for i, v in counts.items() if i <= seq)
            return dict(sequence=seq, lap_count=n, total_lap_gnss_ns=n * 5150)

        image = dict(minute_history=[point(i) for i in range(1, 3664, 60)],
                     second_history=[point(i) for i in range(3063, 3664)])
        self.assertEqual(core._missed_start_lap(image, 3662, "60_min"), 5150.)
        self.assertEqual(core._missed_start_lap(image, 3662, "60_min", restored),
                         5150. + .3125 * 300 / 400)

    def test_admission_restart_and_campaign_bookends(self):
        analysis = core.AnalysisState()
        owner = dict(campaign="Trial", campaign_id=42, started_at="UTC", start_after_sequence=1,
                     lap_bookend_window=core.LANTERN_LAP_BOOKEND_WINDOW)
        with patch.multiple(core, _active_campaign=owner, _closing_campaigns=[],
                            _latest_photons=None, _cadence_mark=lambda *args: None):
            counts = {}
            for seq, count in ((1, 100), (2, 100), (3, 300)):
                row = sample(seq, count, status="LOCKED" if seq == 3 else "LIMIT LOW")
                counts[seq] = count
                buckets(row, counts)
                row["gnss"] = {}
                decision = row.pop("nor12")
                saved = analysis.memory()
                with patch.object(core, "ACQUISITION_ID", NOR11_ACQUISITION_ID):
                    row["measurement"] = analysis.normalizer.measure(row)
                if seq == 1:
                    # The preceding (final) cut is also a legacy campaign, not
                    # a new private B observation. Preserve the old boundary.
                    row["campaign"] = dict(campaign="Prior", campaign_id=41, public_count=1,
                                           final=True, lap_bookend_window="60_min", end_lap_ns=5150.,
                                           stats=dict(lap_count=count, mean_lap_ns=5150.))
                else:
                    fw = dict(campaign="Trial", schema=core.LANTERN_FRAGMENT_SCHEMA, start_after_sequence=1,
                              public_count=seq-1, final=seq == 3, stop_after_sequence=3,
                              stats=dict(lap_count=sum(counts.values())-100, mean_lap_ns=5150.))
                    row["campaign"] = core._campaign_decoration_from_firmware(fw, {}, row)
                analysis.populations(row, None)
                row["nor12"] = decision
                thermal, scatter = analysis.finish_nor12r(row, saved, None)
                self.assertEqual(row["lap_scatter"]["windows"]["60_sec"]["n"], seq)
                self.assertEqual(row["temperature_stats"]["checkpoint"]["total_seconds"], seq)
                self.assertEqual(row["temperature_stats"]["observed"]["adjustment"], row["nor12r"]["adjustment_ns"])
                core._latest_photons = row
                if seq > 1:
                    db = MagicMock()
                    cursor = db.open.return_value.__enter__.return_value.cursor.return_value
                    cursor.rowcount = 1
                    cursor.fetchone.return_value = {"id": seq}
                    with patch.object(core, "_checkpoint_matches_photons_state", return_value=True), \
                            patch.object(core, "_write_photons_recovery_config") as save:
                        core._persist_photons(row, {}, thermal, analysis.normalizer.checkpoint(),
                                              lap_scatter=scatter, db_session=db)
                    self.assertEqual(save.call_args.kwargs["lap_scatter"], scatter)
                    report, boundary = map(json.loads, cursor.execute.call_args_list[1].args[1][:2])
                    self.assertEqual(report["nor12r"], row["nor12r"])
                    self.assertEqual(report["campaign_stats"]["mean_lap_ns"], 5150.)
                    self.assertEqual(boundary["raw_latest_lap_ns"], 5150.)
                    self.assertEqual(boundary["lap_bookend_window"], "60_min")
                    self.assertEqual(boundary["latest_lap_ns"], core._lap_bookend(row, "60_min"))
                    self.assertEqual(boundary["mean_lap_ns"], row["campaign"]["mean_lap_ns"])
                if seq == 2:
                    snapshot = dict(temperature_rolling=thermal, lap_scatter=scatter,
                                    normalization_state=analysis.normalizer.checkpoint())
                    analysis = core.AnalysisState()
                    analysis.restore(row, json.loads(json.dumps(snapshot)))
                    master = dict(owner, master_payload={**boundary, "report": report})
                    core._rehydrate_pi_campaign(master, source=None, live_report=None,
                                               allow_first_public_count_splice=True)
            camp = row["campaign"]
            self.assertEqual((camp["raw_start_lap_ns"], camp["raw_end_lap_ns"], camp["stats"]["mean_lap_ns"]),
                             (5150., 5150., 5150.))
            self.assertEqual(camp["start_lap_ns"], 5150.3125)
            self.assertEqual(camp["end_lap_ns"], 5150.125)
            self.assertEqual(camp["mean_lap_ns"], 5150.078125)
            block = row["stability"]["checkpoint"]["windows"]["60"]["open"]
            self.assertEqual((block["raw_mean_ns"], block["normalized_mean_ns"]), (5150., 5150.078125))

    def test_strict_witness_checks_full_minutes_and_missing_evidence(self):
        acc = LapScatter()
        counts, records = {}, []
        for seq in range(1, 63):
            counts[seq] = 800 if seq % 2 else 400
            row = sample(seq, n=counts[seq], status="LIMIT LOW" if seq % 2 else "LOCKED")
            buckets(row, counts)
            row["nor12r"] = nor12r.result(row)
            acc.ingest(row)
            row["nor12r"]["lap_buckets"] = acc.corrected_buckets(row)
            records.append((seq, None, row))

        def report(expected):
            out = io.StringIO()
            with patch.object(witness, "database_rows", return_value=reversed(records)), redirect_stdout(out):
                code = witness.main(["witness", "--rows", "62", "--jsonl", "--fast", "--require-nor12r"])
            summary = json.loads(out.getvalue().splitlines()[-1])
            self.assertEqual(code, expected, summary)
            return summary

        self.assertEqual(report(0)["nor12r_60s_checked"], 3)
        row["nor12r"]["lap_buckets"]["60_sec"]["mean_lap_ns"] -= .01
        self.assertIn("weighted", report(2)["errors"][0]["reason"])
        del row["nor12r"]
        self.assertIn("missing required", report(2)["errors"][0]["reason"])

    def test_previous_raw_checkpoint_and_epoch_reset(self):
        acc = LapScatter()
        prior = sample(1)
        prior["lap_scatter"] = acc.ingest(prior)
        old = acc.checkpoint()
        old["schema"] = LEGACY_CHECKPOINT
        old["current"].pop()
        for endpoint in old["seconds"] + old["minutes"]:
            endpoint.pop()
        acc.restore(prior, old)
        for seq in (2, 3):
            row = sample(seq, status="LOCKED" if seq == 3 else "LIMIT LOW")
            if seq == 3:
                row["photons"]["stats"].update(reset_count=8, update_count=1)
            buckets(row, {1:800, 2:800})
            row["nor12r"] = nor12r.result(row)
            acc.ingest(row)
            mean = acc.corrected_buckets(row)["total"]["mean_lap_ns"]
            self.assertEqual(mean, 5150 + (.3125/2 if seq == 2 else 0))

    def test_previous_adjustment_lane_survives_cutover(self):
        with patch.object(core, "ADJUSTMENT_SOURCE", core.RAW_ADJUSTMENT_SOURCE):
            before = core.TemperatureAccumulator()
            for seq in range(1, 66):
                prior = sample(seq)
                prior["temperature_stats"] = before.ingest(prior)
            old = before.rolling_checkpoint()
        after = core.TemperatureAccumulator()
        after.restore(prior, old)
        row = sample(66)
        row["nor12r"] = nor12r.result(row)
        surface = after.ingest(row)
        self.assertEqual(surface["checkpoint"]["total_seconds"], 66)
        self.assertEqual(surface["windows"]["60"]["adjustment"]["n"], 60)
        self.assertAlmostEqual(surface["windows"]["60"]["adjustment"]["mean_ns"], .3125 / 60)


if __name__ == "__main__":
    unittest.main(verbosity=2)
