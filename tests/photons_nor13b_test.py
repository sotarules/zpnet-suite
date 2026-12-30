"""zt photons_nor13b_test — Pi-only fixed-drive publication, recovery, witness and LANTERN."""
import copy
import io
import json
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import MagicMock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_voltage_witness as witness
from tests.photons_nor12r_test import buckets, sample
from zpnet.processes.photons import core, nor12r


def fixed(seq, lo=220., hi=340., n=800):
    row = sample(seq, n, 270 - (lo + hi) / 2, "FIXED")
    row.update(laser_dac={"commanded_code": 45875}, gnss={})
    row["nor12"].update(low5_mv=lo, high5_mv=hi, target_high5_mv=540-lo,
                        next_code=45875, delta_v=0., next_dac_v=1.749992,
                        reason="NOR13", step_in_window=False)
    return row


def publish(analysis, row):
    decision = row.pop("nor12")
    saved = analysis.memory()
    analysis.populations(row, None)
    row["nor12"] = decision
    thermal, scatter = analysis.finish_nor12r(row, saved, None)
    return dict(temperature_rolling=thermal, lap_scatter=scatter,
                normalization_state=analysis.normalizer.checkpoint())


class Fixed(unittest.TestCase):
    def test_signed_fraction_no_deadband_or_carry(self):
        for lo, hi in ((200., 340.), (200., 339.8), (241., 383.), (193., 336.), (220., 340.)):
            row = fixed(1, lo, hi)
            before = copy.deepcopy(row)
            b = nor12r.fixed_result(row)
            self.assertEqual(before, row)
            self.assertEqual(b["model"], "NOR13-B")
            expected = 39.89854 * (.5 - (270-lo)/(hi-lo))
            self.assertAlmostEqual(b["adjustment_ns"], expected, places=10)
            self.assertAlmostEqual(b["lap_ns"], 5150 + expected, places=10)
            for key, value in row["measurement"]["raw_flight_ns"].items():
                self.assertAlmostEqual(b["normalized_flight_ns"][key],
                                       value + expected if key in ("min", "max", "mean") else value)
        row = fixed(2)
        for change in (dict(sequence=1), dict(samples=4), dict(enabled=False), dict(threshold_mv=271),
                       dict(low5_mv=270), dict(high5_mv=270), dict(step_in_window=True),
                       dict(next_code=45874), dict(delta_v=.01), dict(status="WARMUP"),
                       dict(status="FAULT"), dict(status="LIMIT LOW"), dict(status="HOLD")):
            with patch.dict(row["nor12"], change):
                b = nor12r.fixed_result(row)
                self.assertEqual((b["lap_ns"], b["adjustment_ns"], b["normalized_flight_ns"]), (None,)*3)
        row["laser_dac"]["commanded_code"] -= 1
        self.assertIsNone(nor12r.fixed_result(row)["lap_ns"])
        self.assertIsNone(nor12r.fixed_result(fixed(3, n=0))["lap_ns"])

    def test_archived_fixed_window_and_strict_witness(self):
        # R500 no longer emits NOR13-B holds. Replay the old decision history,
        # including a missed crossing and the four subsequent warm-up seconds.
        analysis = core.AnalysisState()
        records, counts = [], {}
        with patch.object(core, "_cadence_mark"):
            for i in range(65):
                seq = i+1
                row = fixed(seq, 241., 381.)
                d = row["nor12"]
                d["reason"] = "LOW HEADROOM"
                if i < 4 or 12 <= i < 17:
                    d.update(status="HOLD" if i == 12 else "WARMUP", reason="NO CROSS" if i == 12 else "",
                             samples=i if i < 4 else i-12, low5_mv=None, high5_mv=None,
                             midpoint_mv=None, target_high5_mv=None, error_mv=None)
                counts[seq] = 800
                buckets(row, counts)
                publish(analysis, row)
                records.append((seq, "B", row))
        self.assertEqual(records[4][2]["nor12"]["reason"], "LOW HEADROOM")
        self.assertGreater(records[4][2]["nor12r"]["adjustment_ns"], 11)
        self.assertTrue(all(r["nor12r"]["lap_ns"] is None for _, _, r in records[12:17]))
        self.assertEqual(records[-1][2]["lap_scatter"]["windows"]["60_sec"]["n"], 55)

        def check(expected, *args):
            out = io.StringIO()
            with patch.object(witness, "database_rows", return_value=reversed(records)), redirect_stdout(out):
                rc = witness.main(["witness", "--fast", "--require-nor13b", *args])
            self.assertEqual(rc, expected, out.getvalue())
            return out.getvalue()

        self.assertIn("weighted windows verified=6", check(0))
        records[-1][2]["nor12r"]["lap_buckets"]["60_sec"]["mean_lap_ns"] += .01
        self.assertIn("race-weighted", check(2, "--jsonl"))
        records.clear()
        self.assertEqual(json.loads(check(2, "--jsonl"))["checked"], 0)

    def test_legacy_checkpoint_to_private_b_and_missed_hour_cut(self):
        row = fixed(1)
        row["campaign"] = dict(campaign="Old", campaign_id=6, public_count=1, final=True,
                               lap_bookend_window="60_min", end_lap_ns=5150.,
                               stats=dict(lap_count=800, mean_lap_ns=5150.))
        counts = {1: 800, 2: 500, 3: 300}
        buckets(row, counts)
        with patch.multiple(core, _cadence_mark=lambda *args: None,
                            ADJUSTMENT_SOURCE=core.LEGACY_ADJUSTMENT_SOURCE):
            saved = publish(core.AnalysisState(), row)
        self.assertEqual(row["nor12r"]["schema"], nor12r.SCHEMA)
        analysis = core.AnalysisState()
        analysis.restore(row, json.loads(json.dumps(saved)))
        with patch.object(core, "_cadence_mark"):
            for seq in (2, 3):
                row = fixed(seq, n=counts[seq])
                buckets(row, counts)
                if seq == 2:
                    row["nor12"].update(status="WARMUP", samples=1)
                publish(analysis, row)
        self.assertEqual(row["temperature_stats"]["checkpoint"]["total_seconds"], 3)
        self.assertEqual(row["nor12r"]["lap_buckets"]["60_min"]["sample_count"], 300)
        proof = dict(minute_history=[dict(sequence=0, lap_count=0, total_lap_gnss_ns=0)],
                     second_history=[dict(sequence=4, lap_count=2400, total_lap_gnss_ns=2400*5150)])
        self.assertEqual(core._missed_start_lap(proof, 4, "60_min"), 5150.)
        self.assertAlmostEqual(core._missed_start_lap(proof, 4, "60_min", analysis.lap_scatter),
                               5150 + 39.89854 * 10/120, places=6)

    def test_start_requires_current_raw_and_freezes_model(self):
        db, command = MagicMock(), MagicMock(return_value={"payload": {"status": "START_PENDING"}})
        cur = db.return_value.__enter__.return_value.cursor.return_value
        cur.fetchone.side_effect = [None, None, {"id": 7}]
        dac = dict(state="CONFIGURED", mode="MANUAL", threshold_mv=349, commanded_code=45875)
        args, latest = {"campaign": "R500"}, {"nor12r": {"schema": nor12r.SCHEMA}, "laser_dac": dac}
        self.enterContext(patch.object(core._laser_dac, "snapshot", return_value=dac))
        with patch.multiple(core, _active_campaign=None, _closing_campaigns=[],
                            _last_campaign_transition=None, _campaign_start_count=0,
                            _campaign_control_gate=lambda *_: None, open_db=db,
                            _pd_settings=lambda: {"target_c": 30., "tolerance_c": .1},
                            _request_teensy_campaign_command=command,
                            _latest_canonical_photons_snapshot=lambda: latest):
            self.assertFalse(core.cmd_start(args)["success"])
            latest["nor12r"] = nor12r.fixed_result(fixed(1, 200., 340.))
            self.assertFalse(core.cmd_start(args)["success"])
            b = latest["nor12r"] = nor12r.raw_result(fixed(1))
            b["lap_buckets"] = {"60_min": {"mean_lap_ns": 5151.}}
            self.assertFalse(core.cmd_start(args)["success"])
            b["lap_buckets"] = {"10_min": {"mean_lap_ns": 5150.}}
            with patch.dict(b, lap_ns=None, adjustment_ns=None):
                self.assertFalse(core.cmd_start(args)["success"])  # stale mean while on HOLD
            db.assert_not_called()
            command.assert_not_called()
            self.assertTrue(core.cmd_start(args)["success"])  # zero addition, not a missing LAP
            self.assertEqual(core._active_campaign["lap_model"], "NOR14-HIGH1")
            master = json.loads(cur.execute.call_args.args[1][2])
            self.assertEqual((master["lap_model"], master["lap_bookend_window"]), ("NOR14-HIGH1", "10_min"))

    def test_campaign_unequal_races_mid_run_restart_and_missing_pair(self):
        analysis, counts = core.AnalysisState(), {}
        owner = dict(campaign="B", campaign_id=7, started_at="UTC", start_after_sequence=1,
                     lap_bookend_window="60_min", lap_model="NOR13-B")
        with patch.multiple(core, _active_campaign=owner, _closing_campaigns=[],
                            _latest_photons=None, _cadence_mark=lambda *args: None):
            for seq, n in enumerate((100, 100, 900, 300), 1):
                row = fixed(seq, 200., 300. if seq == 4 else 400., n)
                if seq == 3:
                    row["nor12"].update(status="WARMUP", samples=1)
                counts[seq] = n
                buckets(row, counts)
                if seq > 1:
                    fw = dict(campaign="B", schema=core.LANTERN_FRAGMENT_SCHEMA, start_after_sequence=1,
                              public_count=seq-1, final=seq == 4, stop_after_sequence=4,
                              stats=dict(lap_count=sum(counts.values())-100, mean_lap_ns=5150.))
                    row["campaign"] = core._campaign_decoration_from_firmware(fw, {}, row)
                snap = publish(analysis, row)
                self.assertEqual(row["temperature_stats"]["checkpoint"]["total_seconds"], seq)
                self.assertEqual(row["temperature_stats"]["observed"]["adjustment"], row["nor12r"]["adjustment_ns"])
                core._latest_photons = row
                if seq == 2:
                    db = MagicMock()
                    cur = db.open.return_value.__enter__.return_value.cursor.return_value
                    cur.rowcount = 1
                    cur.fetchone.return_value = {"id": seq}
                    with patch.object(core, "_checkpoint_matches_photons_state", return_value=True), \
                            patch.object(core, "_write_photons_recovery_config"):
                        core._persist_photons(row, {}, db_session=db, **snap)
                    report, boundary = map(json.loads, cur.execute.call_args_list[1].args[1][:2])
                    self.assertEqual(report["nor12r"]["model"], "NOR13-B")
                    self.assertEqual(boundary["nor13b_population"]["races"], 100)
                    analysis = core.AnalysisState()
                    analysis.restore(row, json.loads(json.dumps(snap)))
                    master = dict(owner, master_payload={**boundary, "report": report})
                    core._rehydrate_pi_campaign(master, source=None, live_report=None,
                                               allow_first_public_count_splice=True)
            camp = row["campaign"]
            self.assertEqual(camp["raw_start_lap_ns"], 5150.)
            self.assertEqual(camp["raw_end_lap_ns"], 5150.)
            self.assertEqual(camp["nor13b_population"]["races"], 400)
            self.assertEqual(row["nor12r"]["lap_buckets"]["60_min"]["sample_count"], 500)
            self.assertEqual(row["lap_scatter"]["windows"]["60_min"]["n"], 3)
            self.assertEqual(row["stability"]["checkpoint"]["windows"]["60"]["open"]["normalized_n"], 400)
            self.assertAlmostEqual(camp["start_lap_ns"], 5150 + 39.89854 * .15, places=6)
            self.assertAlmostEqual(camp["mean_lap_ns"], 5150 + 39.89854 * (.15 - .2*3)/4, places=6)
            self.assertAlmostEqual(camp["end_lap_ns"], 5150 + 39.89854 * (.15*2 - .2*3)/5, places=6)


if __name__ == "__main__":
    unittest.main(verbosity=2)
