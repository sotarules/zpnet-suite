"""zt photons_nor14_rolling_test — deterministic Pi windows and restore, offline."""
import json
import math
from pathlib import Path
import sys
import unittest

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import checkpoint, nor12r
from zpnet.processes.photons.lap_scatter import LapScatter, WINDOWS


def observe(state, update, source="APPLIED", value=5130., pairs=100, raw=5140., revision=201, profile=None):
    # Firmware owns a separate population with a different count.
    stats = dict(update_count=update, reset_count=1, acquisition_id=1,
                 lap_buckets={}, rolling_ppb_checkpoint={})
    for key, span in (*WINDOWS[1:], ("total", update)):
        start = max(0, update - span)
        if start and span > 600:
            start = 1 + 60 * ((start + 58) // 60)
        stats["lap_buckets"][key] = dict(sample_count=800 * (update - start), mean_lap_ns=5140.)
        stats["rolling_ppb_checkpoint"][key] = {"anchor": {"sequence": start}}
    flight = dict(mean=raw, n=800 if raw is not None else 0)
    row = dict(sequence=update + 999, photons=dict(stats=stats, race=dict(flight_ns=flight),
                                                  voltage_normalization=dict(model_id="RAW")))
    if source == "RAW":
        row["measurement"] = dict(raw_flight_ns=flight)
        lap = row["nor12r"] = nor12r.raw_result(row)
    else:
        lap = row["nor12r"] = dict(schema=nor12r.Q_SCHEMA, model=nor12r.Q_MODEL, revision=revision, profile=profile,
                                   source=source, n=pairs, lap_ns=value, raw_ns=raw)
    row["lap_scatter"] = state.ingest(row)
    lap["lap_buckets"] = state.corrected_buckets(row)
    return row


class RollingQ(unittest.TestCase):
    def test_profile_change_same_revision_survives_checkpoint(self):
        state = LapScatter()
        observe(state, 1, profile="ClosedQH1FI")
        row = observe(state, 2, profile="Peninsula1")
        self.assertEqual(row["nor12r"]["lap_buckets"]["60_sec"]["applied_revision"], 201)
        row = observe(state, 3, profile="Peninsula2")
        self.assertEqual(row["nor12r"]["lap_buckets"]["60_sec"]["applied_revision"], "MIXED")
        resumed = LapScatter()
        resumed.restore(row, json.loads(json.dumps(state.checkpoint())))
        row = observe(resumed, 62, profile="Peninsula2")
        self.assertEqual(row["nor12r"]["lap_buckets"]["60_sec"]["applied_revision"], 201)

    def test_weights_fallback_unavailable_and_raw_independent(self):
        state = LapScatter()
        observe(state, 10)
        observe(state, 11, "FIXED", 5132., 200, raw=5142.)
        observe(state, 12, "UNAVAILABLE", None, 0, raw=5144.)
        row = observe(state, 14, value=5134., pairs=300, raw=None, revision=202)
        surface = row["lap_scatter"]
        window = surface["windows"]["60_sec"]
        bucket = row["nor12r"]["lap_buckets"]["60_sec"]
        for result in (window, bucket):
            self.assertEqual(result["applied_seconds"], 2)
            self.assertEqual(result["applied_revision"], "MIXED")
            self.assertEqual(result["fixed_seconds"], 1)
            self.assertEqual(result["unavailable_seconds"], 1)
            self.assertEqual(result["missing_seconds"], 1)
            self.assertEqual(result["applied_sample_count"], 400)
            self.assertEqual(result["applied_mean_lap_ns"], 5133.)
        self.assertEqual(bucket["sample_count"], 600)
        self.assertAlmostEqual(bucket["mean_lap_ns"], (5130 + 5132*2 + 5134*3)/6)
        self.assertEqual(window["n"], 3)
        self.assertEqual(window["mean_ns"], 5132.)
        self.assertEqual(window["sd_ps"], 2000.)
        self.assertEqual(window["se_ps"], 2000/math.sqrt(3))
        raw = surface["raw_windows"]["60_sec"]
        self.assertEqual((raw["n"], raw["mean_ns"], raw["sd_ps"]), (3, 5142., 2000.))
        self.assertEqual(surface["raw_windows"]["1_sec"]["n"], 0)
        self.assertEqual(row["photons"]["stats"]["lap_buckets"]["60_sec"]["mean_lap_ns"], 5140.)
        cut = state.q_bucket_between(10, 13)
        self.assertEqual(cut["mean_lap_ns"], 5132.)
        self.assertIsNone(cut["applied_mean_lap_ns"])
        self.assertIsNone(cut["applied_revision"])
        self.assertEqual(state.q_bucket_between(10, 14)["applied_revision"], 202)
        self.assertEqual(cut["missing_seconds"], 1)

    def restore_older(self, state, row, version):
        # Reproduce the old checkpoint rings and their published windows.
        absent = ("interpolated_seconds", "clamped_seconds", "provisional_seconds")[version - 4:]
        image = state.checkpoint()
        image["schema"] = f"PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V{version}"
        for prefix in [image["current"], *image["seconds"], *image["minutes"]]:
            for _ in absent:
                self.assertEqual(prefix.pop(), 0)
        for part in (row["lap_scatter"]["windows"], row["nor12r"]["lap_buckets"]):
            for item in part.values():
                for key in absent:
                    del item[key]
        state = LapScatter()
        state.restore(row, image)
        return state

    def test_interpolation_across_v4_restore_restart_and_expiry(self):
        state = LapScatter()
        observe(state, 1)
        row = observe(state, 2, "FIXED", 5131.)
        state = self.restore_older(state, row, 4)
        row = observe(state, 3, "INTERPOLATED", 5133., 200, revision=202)
        bucket = row["nor12r"]["lap_buckets"]["60_sec"]
        for item in (bucket, row["lap_scatter"]["windows"]["60_sec"]):
            self.assertEqual((item["applied_seconds"], item["interpolated_seconds"], item["fixed_seconds"]),
                             (1, 1, 1))
            self.assertEqual(item["applied_revision"], 201)
            self.assertEqual(item["applied_mean_lap_ns"], 5130.)
        self.assertEqual(bucket["mean_lap_ns"], 5131.75)
        resumed = LapScatter()
        resumed.restore(row, json.loads(json.dumps(state.checkpoint())))
        self.assertEqual(observe(resumed, 4), observe(state, 4))
        row = observe(resumed, 63)
        self.assertEqual(row["nor12r"]["lap_buckets"]["60_sec"]["interpolated_seconds"], 0)
        self.assertEqual(row["nor12r"]["lap_buckets"]["total"]["interpolated_seconds"], 1)

    def test_clamp_across_v5_restore_restart_and_expiry(self):
        state = LapScatter()
        observe(state, 1)
        observe(state, 2, "FIXED", 5131.)
        row = observe(state, 3, "INTERPOLATED", 5133., 200)
        state = self.restore_older(state, row, 5)
        row = observe(state, 4, "CLAMPED", 5135., 400, revision=202)
        bucket = row["nor12r"]["lap_buckets"]["60_sec"]
        for item in (bucket, row["lap_scatter"]["windows"]["60_sec"]):
            self.assertEqual((item["applied_seconds"], item["interpolated_seconds"],
                              item["clamped_seconds"], item["fixed_seconds"]), (1, 1, 1, 1))
            self.assertEqual(item["applied_revision"], 201)
            self.assertEqual(item["applied_mean_lap_ns"], 5130.)
        self.assertEqual(bucket["mean_lap_ns"], 5133.375)
        self.assertEqual(row["lap_scatter"]["windows"]["60_sec"]["mean_ns"], 5132.25)
        resumed = LapScatter()
        resumed.restore(row, json.loads(json.dumps(state.checkpoint())))
        self.assertEqual(observe(resumed, 5), observe(state, 5))
        row = observe(resumed, 64)
        self.assertEqual(row["nor12r"]["lap_buckets"]["60_sec"]["clamped_seconds"], 0)
        self.assertEqual(row["nor12r"]["lap_buckets"]["total"]["clamped_seconds"], 1)

    def test_provisional_across_v6_restore_restart_and_expiry(self):
        state = LapScatter()
        observe(state, 1)
        row = observe(state, 2, "CLAMPED", 5131.)
        state = self.restore_older(state, row, 6)
        row = observe(state, 3, "PROVISIONAL", 5132., 200, revision=202)
        bucket = row["nor12r"]["lap_buckets"]["60_sec"]
        window = row["lap_scatter"]["windows"]["60_sec"]
        for item in (bucket, window):
            self.assertEqual((item["applied_seconds"], item["clamped_seconds"],
                              item["provisional_seconds"], item["fixed_seconds"]), (1, 1, 1, 0))
            self.assertEqual(item["applied_revision"], 201)
            self.assertEqual(item["applied_mean_lap_ns"], 5130.)
        self.assertEqual(bucket["mean_lap_ns"], 5131.25)
        self.assertEqual(window["mean_ns"], 5131.)
        resumed = LapScatter()
        resumed.restore(row, json.loads(json.dumps(state.checkpoint())))
        self.assertEqual(observe(resumed, 4), observe(state, 4))
        row = observe(resumed, 63)
        self.assertEqual(row["nor12r"]["lap_buckets"]["60_sec"]["provisional_seconds"], 0)
        self.assertEqual(row["nor12r"]["lap_buckets"]["total"]["provisional_seconds"], 1)

    def test_unavailable_never_fills_from_raw_or_prior_second(self):
        state = LapScatter()
        observe(state, 1)
        row = observe(state, 61, "UNAVAILABLE", None, 0)
        bucket = row["nor12r"]["lap_buckets"]["60_sec"]
        self.assertEqual(bucket["sample_count"], 0)
        self.assertIsNone(bucket["mean_lap_ns"])
        self.assertIsNone(bucket["applied_mean_lap_ns"])
        self.assertEqual(bucket["unavailable_seconds"], 1)
        self.assertEqual(bucket["missing_seconds"], 59)
        self.assertEqual(row["lap_scatter"]["windows"]["60_sec"]["n"], 0)
        self.assertEqual(row["lap_scatter"]["raw_windows"]["60_sec"]["n"], 1)
        self.assertEqual(row["nor12r"]["lap_buckets"]["total"]["mean_lap_ns"], 5130.)

    def test_long_gaps_and_expiry_follow_producer_minute_anchor(self):
        state = LapScatter()
        observe(state, 120, value=5110.)
        observe(state, 121, "FIXED", 5120.)
        row = observe(state, 86520)
        # At update 86520 the 24-hour target 120 advances to minute anchor 121.
        old = row["nor12r"]["lap_buckets"]["24_hour"]
        self.assertEqual(old["mean_lap_ns"], 5130.)
        self.assertEqual(old["fixed_seconds"], 0)
        self.assertEqual(old["missing_seconds"], 86520 - 121 - 1)
        self.assertEqual(row["lap_scatter"]["windows"]["24_hour"]["n"], 1)
        self.assertEqual(row["nor12r"]["lap_buckets"]["total"]["mean_lap_ns"], 5120.)
        observe(state, 1_000_000)
        self.assertLessEqual(len(state.seconds), 601)
        self.assertLessEqual(len(state.minutes), 1441)

    def test_legacy_migration_increment_restart_and_population_checks(self):
        state = LapScatter()
        legacy = observe(state, 602, "RAW")
        restored = LapScatter()
        restored.restore(legacy, state.checkpoint())
        row = observe(restored, 603, "FIXED")
        self.assertEqual(row["lap_scatter"]["windows"]["60_sec"]["n"], 1)
        self.assertEqual(row["nor12r"]["lap_buckets"]["total"]["sample_count"], 100)
        base = dict(lap_scatter=restored.checkpoint())
        for i in range(604, 625):
            row = observe(restored, i, value=5130 + i/1000, pairs=i)
        current = dict(lap_scatter=restored.checkpoint())
        delta = checkpoint._windows(base, current, restore=False)
        image = checkpoint._windows(base, json.loads(json.dumps(delta)), restore=True)
        resumed = LapScatter()
        resumed.restore(row, image["lap_scatter"])
        self.assertEqual(resumed.checkpoint(), current["lap_scatter"])
        self.assertEqual(observe(resumed, 625), observe(restored, 625))
        row["nor12r"]["lap_buckets"]["total"]["fixed_seconds"] += 1
        with self.assertRaisesRegex(ValueError, "rolling LAP"):
            resumed.restore(row, image["lap_scatter"])
        row["lap_scatter"]["raw_windows"]["60_sec"]["n"] -= 1
        with self.assertRaisesRegex(ValueError, "scatter recovery"):
            resumed.restore(row, image["lap_scatter"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
