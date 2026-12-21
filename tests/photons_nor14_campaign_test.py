"""zt photons_nor14_campaign_test — LANTERN boundaries, read models and restart."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_raw500_test import observation
from zpnet.processes.photons import core, nor12r
from zpnet.processes.photons.lap_scatter import LapScatter


class Campaign(unittest.TestCase):
    def setUp(self):
        self.owner = dict(campaign="Drive", campaign_id=7, started_at="UTC", start_after_sequence=1,
                          nor14_pin=dict(profile="ClosedQH1FI", revision=201, policy="WELFORD_MEAN", seed=.33),
                          lap_bookend_window="60_min", lap_model=nor12r.Q_MODEL)
        self.scatter = LapScatter()
        self.counts = {}
        self.enterContext(patch.multiple(core, _active_campaign=self.owner, _closing_campaigns=[],
                                         _latest_photons=None, _calibration=MagicMock()))

    def feed(self, seq, source, n, lap, *, final=False):
        # The firmware retains a different RAW population throughout.
        x = observation(seq, 800, self.counts)
        stats = x["photons"]["stats"]
        stats["mean_lap_ns"] = 5150.
        if seq > 1:
            fw = dict(campaign="Drive", schema=core.LANTERN_FRAGMENT_SCHEMA,
                      start_after_sequence=1, public_count=seq-1, final=final,
                      stop_after_sequence=seq, stats=dict(lap_count=800*(seq-1), mean_lap_ns=5150.))
            x["campaign"] = core._campaign_decoration_from_firmware(fw, {}, x)
        x["nor12r"] = dict(model=nor12r.Q_MODEL, schema=nor12r.Q_SCHEMA, n=n, raw_ns=5150.,
                           lap_ns=lap, source=source, fall_weight=.33 if source == "FIXED" else .31)
        x["lap_scatter"] = self.scatter.ingest(x)
        x["nor12r"]["lap_buckets"] = self.scatter.corrected_buckets(x)
        if seq > 1:
            core._finish_nor12r_campaign(x)
        core._latest_photons = x
        return x

    def persist(self, x):
        db = MagicMock()
        cur = db.open.return_value.__enter__.return_value.cursor.return_value
        cur.rowcount = 1
        cur.fetchone.return_value = {"id": x["sequence"]}
        stats = x["photons"]["stats"]
        thermal = dict(sequence=x["sequence"], update_count=stats["update_count"], reset_count=stats["reset_count"])
        x.update(stability={}, temperature_stats=dict(checkpoint=thermal))
        with patch.object(core, "_checkpoint_matches_photons_state", return_value=True), \
                patch.object(core, "_write_photons_recovery_config"):
            core._persist_photons(x, {}, thermal, {}, lap_scatter=self.scatter.checkpoint(), db_session=db)
        report, boundary = map(json.loads, cur.execute.call_args_list[1].args[1][:2])
        return dict(boundary, report=report)

    def test_campaign_pairs_restart_gap_final_and_listing(self):
        self.feed(1, "FIXED", 200, 5132.)
        first = self.feed(2, "APPLIED", 100, 5130.)
        master = self.persist(first)
        self.assertEqual(master["nor14_start"]["fixed_seconds"], 1)
        self.assertEqual(master["start_lap_ns"], 5132.)
        self.assertEqual(master["raw_start_lap_ns"], 5150.)
        self.assertEqual(master["nor14_population"]["applied_sample_count"], 100)
        image = json.loads(json.dumps(self.scatter.checkpoint()))
        self.scatter = LapScatter()
        self.scatter.restore(first, image)
        core._rehydrate_pi_campaign(dict(self.owner, master_payload=master), source=None, live_report=None,
                                    allow_first_public_count_splice=True)
        core._calibration.restore_pin.assert_called_once_with(self.owner["nor14_pin"])
        self.assertEqual(core._active_campaign["nor14_population"], master["nor14_population"])
        # Recovery from a durable cursor must use its precise population.
        stale = dict(master, nor14_population={}, nor14_pin=dict(self.owner["nor14_pin"], revision=202))
        source = dict(canonical=first, campaign_restore=dict(start_after_sequence=1, public_count=1))
        core._rehydrate_pi_campaign(dict(self.owner, master_payload=stale), source=source, live_report=None,
                                    allow_first_public_count_splice=True)
        core._calibration.restore_pin.assert_called_with(self.owner["nor14_pin"])
        self.feed(4, "UNAVAILABLE", 0, None)
        final = self.feed(5, "FIXED", 300, 5134., final=True)
        result = self.persist(final)
        pop = result["nor14_population"]
        self.assertEqual(pop["sample_count"], 400)
        self.assertEqual(pop["applied_mean_lap_ns"], 5130.)
        self.assertEqual(result["mean_lap_ns"], 5133.)
        self.assertEqual(result["end_lap_ns"], (200*5132 + 400*5133) / 600)
        self.assertEqual(result["raw_end_lap_ns"], 5150.)
        self.assertEqual(result["nor14_end"]["fixed_seconds"], 2)
        self.assertEqual(result["nor14_end"], result["nor14_latest"])
        for key in ("applied_seconds", "fixed_seconds", "missing_seconds", "unavailable_seconds"):
            self.assertEqual(pop[key], 1)
        self.assertEqual(first["campaign"]["nor14_population"]["sample_count"], 100)
        with patch.object(core, "open_db") as db:
            cur = db.return_value.__enter__.return_value.cursor.return_value
            cur.fetchall.return_value = [dict(id=7, campaign_type="LANTERN", campaign="Drive",
                                              active=False, payload=result)]
            listed, = core.cmd_list_campaigns({})["payload"]["campaigns"]
        self.assertEqual(listed["latest_lap_source"], "FIXED")
        self.assertEqual(listed["latest_fall_weight"], .33)
        self.assertEqual(listed["latest_mean_lap_ns"], result["end_lap_ns"])
        self.assertEqual(listed["latest_raw_mean_lap_ns"], 5150.)
        self.assertEqual(listed["raw_mean_lap_ns"], 5150.)
        self.assertEqual(listed["nor14_population"], pop)

    def test_archived_r500_campaign_keeps_its_model_and_paired_mean(self):
        archived = dict(lap_model="NOR14-Q", nor14_pin=dict(profile="ClosedQH1", revision=201),
                        report=dict(instrument_stats=dict(mean_lap_ns=5150.),
                                    campaign_stats=dict(mean_lap_ns=5149.),
                                    nor12r=dict(model="NOR14-Q", source="APPLIED",
                                                lap_buckets=dict(total=dict(mean_lap_ns=5131.)))))
        with patch.object(core, "open_db") as db:
            cur = db.return_value.__enter__.return_value.cursor.return_value
            cur.fetchall.return_value = [dict(id=6, campaign_type="LANTERN", campaign="Previous",
                                              active=False, payload=archived)]
            listed, = core.cmd_list_campaigns({})["payload"]["campaigns"]
        self.assertEqual(listed["lap_model"], "NOR14-Q")
        self.assertEqual(listed["nor14_pin"], archived["nor14_pin"])
        self.assertEqual(listed["latest_mean_lap_ns"], 5131.)
        self.assertEqual(listed["latest_raw_mean_lap_ns"], 5150.)

    def test_legacy_hot_cut_and_empty_pair_population(self):
        first = observation(1, 800, self.counts)
        first["nor12r"] = dict(nor12r.raw_result(first), lap_buckets=first["photons"]["stats"]["lap_buckets"])
        core._latest_photons = first
        campaign = self.feed(2, "UNAVAILABLE", 0, None, final=True)["campaign"]
        self.assertEqual(campaign["raw_start_lap_ns"], 5150.)
        for field in ("nor14_start", "start_lap_ns", "mean_lap_ns", "end_lap_ns"):
            self.assertIsNone(campaign[field])
        self.assertEqual(campaign["nor14_population"]["unavailable_seconds"], 1)

    def test_missed_start_recovers_coverage_at_the_cut(self):
        self.feed(1, "FIXED", 200, 5132.)
        def point(s):
            return dict(sequence=s, lap_count=800*s, total_lap_gnss_ns=800*s*5150)
        proof = dict(minute_history=[point(0), point(1)], second_history=[point(1), point(2)])
        bucket = core._missed_start_lap(proof, 2, "60_min", self.scatter, q_bookend=True)
        self.assertEqual(bucket["mean_lap_ns"], 5132.)
        self.assertEqual(bucket["fixed_seconds"], 1)
        self.assertEqual(bucket["missing_seconds"], 1)
        self.assertIsNone(core._missed_start_lap(proof, 3, "60_min", self.scatter, q_bookend=True))


if __name__ == "__main__":
    unittest.main(verbosity=2)
