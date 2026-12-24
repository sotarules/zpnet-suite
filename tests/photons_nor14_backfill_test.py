"""zt photons_nor14_backfill_test [--postgres] (optional TEMP tables only)."""
from concurrent.futures import Future
from contextlib import nullcontext
import copy
import json
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_auto_test as automatic
from tests.photons_nor14_calibration_test import row
from zpnet.processes.photons import core, nor14_calibration as cal, nor14_history as hist


def stream(seq=1, count=70, q=.330, mv=360., rise=5140., fall=5100., session="a", segment=1):
    return [hist.Sample(i*3, i, session, segment, q, rise, fall, mv)
            for i in range(seq, seq+count)]


class Discovery(unittest.TestCase):
    def setUp(self):
        self.m = cal.initial("q", row(1), .33, pooled=True)
        self.m.update(revision=153, reference=dict(lap_ns=5126.8))

    def test_crossings_first_estimate_and_60_second_holdback(self):
        rows = (stream(count=10) + stream(11, 10, .340, 358.) +
                stream(21, 10, .330, 360., 5141.) + stream(31, 69, .350, 356.))
        result = hist.replay(rows, self.m, "a")
        self.assertEqual((result["slices"], result["runs"]), (3, 1))
        self.assertEqual(set(result["q"]), {"66", "67", "68"})
        self.assertEqual(set(result["high1"]), {"358", "359", "360"})
        self.assertEqual(result["q"]["66"]["last_sequence"], 10)
        self.assertAlmostEqual(result["q"]["66"]["current_wf"], .33)
        self.assertEqual(result["high1"]["359"]["last_sequence"], 20)
        self.assertNotIn("provisional", self.m)
        self.assertNotIn("provisional", self.m["high1"])

    def test_discontinuities_break_holdback_and_crossings(self):
        for change in (dict(session="b"), dict(segment=2), dict(seq=72)):
            kwargs = dict(seq=71, q=.340, mv=358.)
            kwargs.update(change)
            out = hist.replay(stream() + stream(**kwargs), self.m, "x")
            self.assertEqual((out["runs"], out["slices"]), (2, 2))
            self.assertNotIn("67", out["q"])
            self.assertNotIn("359", out["high1"])
            with self.assertRaises(ValueError):
                hist.replay(stream(count=69) + stream(count=69, **kwargs), self.m, "x")

    def test_null_q_preserves_high1_and_rejected_weights_stay_empty(self):
        result = hist.replay(stream(q=None), self.m, "x")
        self.assertFalse(result["q"])
        self.assertIn("360", result["high1"])
        for r, f in ((5126.5, 5127.), (5140., 5150.)):
            result = hist.replay(stream(rise=r, fall=f), self.m, "x")
            self.assertFalse(result["q"] or result["high1"])

    def test_live_promotion_after_preview_keeps_only_the_other_axis(self):
        plan = hist.replay(stream(), self.m, "x")
        # Precision arrives only for q while the operator reads the preview.
        cal.learn(self.m, cal.PooledTraversal(cal.Q), (.330, 5142., 5100.), [None, 0, None], 120)
        model, receipt = hist.merge(self.m, plan)
        self.assertEqual(receipt["q"], {})
        self.assertEqual(set(receipt["high1"]), {"360"})
        self.assertEqual(model["curves"], self.m["curves"])
        self.assertEqual(model["high1"]["provisional"], plan["high1"])
        self.assertNotIn("66", model.get("provisional", {}))
        self.assertEqual(receipt["revision"], self.m["revision"])
        self.assertEqual(receipt["result_revision"], self.m["revision"] + 1)


class Backfill(unittest.TestCase):
    def setUp(self):
        self.rig = automatic.AutomaticTest()
        self.rig.setUp()
        self.addCleanup(self.rig.doCleanups)
        self.original = self.rig.save_profile(7, .34, .36)
        self.rig.boot()
        self.rig.feed(1)
        self.svc = self.rig.svc
        self.enterContext(patch.multiple(core, _calibration=self.svc, _active_campaign=None,
                         _closing_campaigns=[], _campaign_control_gate=lambda command: None))
        self.cmd = core.COMMANDS["NOR14_CAL_BACKFILL"]

    def preview(self, rows=None):
        with patch.object(hist, "preview", lambda db, model, token:
                          hist.replay(rows or stream(), model, token)):
            begin = self.cmd({})
            self.assertTrue(begin["success"], begin)
            token = begin["payload"]["token"]
            self.svc.backfill_job.future.result(timeout=5)
            result = self.cmd(dict(status=token))["payload"]
        self.assertEqual(result["state"], "PREVIEW")
        return token

    def test_single_commit_keeps_session_pin_dwell_held_minute_and_all_moments(self):
        self.rig.feed(374)
        run = self.svc.ambient
        pin = self.svc.pin()
        held, block, gate = self.svc.held, list(run.block), self.svc.gate.copy()
        self.assertIsNotNone(held)
        token = self.preview()
        old, report = run.snapshot
        before = copy.deepcopy(old)
        self.assertEqual(self.rig.store.load(cal.DEFAULT_PROFILE), before)
        saved = self.cmd(dict(apply=token))
        self.assertTrue(saved["success"], saved)
        self.assertEqual(saved["payload"]["result_revision"], before["revision"]+1)
        self.assertEqual(self.cmd(dict(apply=token)), saved)
        self.assertEqual(self.rig.store.report(token)["mode"], "BACKFILL")
        self.assertIs(self.svc.held, held)
        self.assertEqual(run.block, block)
        self.assertEqual(self.svc.gate, gate)
        self.assertIs(self.svc.active, run)
        self.assertEqual(self.svc.pins[pin["profile"], pin["revision"]], before)
        self.assertEqual(self.rig.store.load(cal.DEFAULT_PROFILE, pin["revision"]), before)
        self.assertEqual(old, before)
        model, latest = run.snapshot
        self.assertEqual(latest, dict(report, revision=model["revision"]))
        expected = copy.deepcopy(before)
        expected["revision"] += 1
        for name, part in (("q", expected), ("high1", expected["high1"])):
            self.assertTrue(saved["payload"][name])
            part.setdefault("provisional", {}).update(saved["payload"][name])
        self.assertEqual(model, expected)
        self.assertEqual(self.rig.store.load(cal.DEFAULT_PROFILE), expected)
        self.assertEqual(self.cmd(dict(apply=self.preview()))["payload"]["state"], "UNCHANGED")
        self.assertEqual(self.svc.pin()["revision"], expected["revision"])
        self.svc.close()
        self.rig.boot()
        self.assertEqual(self.rig.svc.loaded, expected)

    def test_live_discovery_and_precision_win_before_apply(self):
        token = self.preview(stream(q=.265, mv=380., rise=5142.))
        self.rig.feed(421)
        before = copy.deepcopy(self.svc.ambient.snapshot[0])
        self.assertIn("53", before["provisional"])
        self.assertIn("380", before["high1"]["curves"][cal.POOLED])
        self.assertEqual(self.cmd(dict(apply=token))["payload"]["state"], "UNCHANGED")
        self.assertEqual(self.rig.store.load(cal.DEFAULT_PROFILE), before)

    def test_no_unreviewed_write_stale_reset_or_campaign(self):
        token = self.preview()
        for args in (dict(apply="made-up"), dict(apply=token, q={}), dict(target=0)):
            self.assertFalse(self.cmd(args)["success"])
        for active, closing in (({"campaign": "Science"}, []), (None, [{}])):
            core._active_campaign, core._closing_campaigns = active, closing
            self.assertFalse(self.cmd(dict(apply=token))["success"])
        core._active_campaign, core._closing_campaigns = None, []
        self.svc.pending = Future()
        self.assertFalse(self.cmd(dict(apply=token))["success"])
        self.svc.pending = None
        self.assertEqual(self.rig.store.load(cal.DEFAULT_PROFILE), self.original)
        self.svc.reset(self.rig.feed(1))
        self.rig.feed(425)
        self.assertFalse(self.cmd(dict(apply=token))["success"])

    def test_commit_failure_does_not_publish_or_lose_plan(self):
        token = self.preview()
        before = self.svc.ambient.snapshot
        with patch.object(self.svc.store, "record", side_effect=RuntimeError("storage unavailable")):
            self.assertFalse(self.cmd(dict(apply=token))["success"])
        self.assertIs(self.svc.ambient.snapshot, before)
        self.assertEqual(self.rig.store.load(cal.DEFAULT_PROFILE), self.original)
        self.assertEqual(self.cmd(dict(apply=token))["payload"]["state"], "SAVED")


@unittest.skipUnless("--postgres" in sys.argv, "optional temporary PostgreSQL tables")
class Retained(unittest.TestCase):
    def test_snapshot_filters_and_reference_reproduction(self):
        from zpnet.shared.db import open_db
        model = cal.initial("q", row(1), .33, pooled=True)
        model.update(revision=3, reference=dict(lap_ns=5126.8, q=.33, rise_ns=5140.,
                                              fall_ns=5100., high1_mv=360., sequence=60))
        with open_db() as db:
            db.execute("CREATE TEMP TABLE photons_nor14_calibration "
                       "(profile text, revision int, source_detail_id bigint, model jsonb)")
            db.execute("CREATE TEMP TABLE campaign_detail "
                       "(id bigint PRIMARY KEY, sequence bigint, campaign_type text, "
                       "campaign text, viable bool, payload jsonb)")
            for rev, detail, ref in ((1, 3, model["reference"]), (2, 0, None), (3, 180, model["reference"])):
                db.execute("INSERT INTO photons_nor14_calibration VALUES (%s,%s,%s,%s)",
                           (cal.LEGACY_PROFILE, rev, detail, json.dumps(dict(model, reference=ref))))
            for v in stream(count=191):
                c = dict(profile=cal.DEFAULT_PROFILE, mode="AUTO", session=v.session, segment=v.segment,
                         q=v.q, high1=dict(high1_mv=v.high1_mv), gate=dict(reason="LEARNING"))
                campaign = None
                if 30 <= v.sequence <= 121 or v.sequence == 150:
                    # The reference straddles START. Its entire holdback
                    # belongs to a different pin but to the same AUTO run.
                    campaign = "Field" if v.sequence <= 60 else "Next"
                    if v.sequence != 150:  # Pre-upgrade campaigns have no learner.
                        c["background"] = dict(mode="AUTO", profile=c["profile"],
                                               session=v.session, segment=v.segment)
                    c.update(mode="FROZEN", session=campaign, segment=9)
                if v.sequence == 121:
                    c["gate"]["reason"] = "HEALTH"
                p = dict(nor14_calibration=c, nor12r=dict(raw_ns=v.rise_ns),
                         nor14_alpha=dict(status="OK", rise_ns=v.rise_ns, fall_ns=v.fall_ns))
                db.execute("INSERT INTO campaign_detail VALUES (%s,%s,'LANTERN',%s,true,%s)",
                           (v.detail, v.sequence, campaign, json.dumps(p)))
            # Leave entire pages with no matches and a large gap in detail IDs.
            # Sequence 121 is a HEALTH rejection. The final row has HIGH1 only.
            db.execute("UPDATE pg_temp.campaign_detail SET id=id+1000000 WHERE sequence>121")
            db.execute("""
                INSERT INTO pg_temp.campaign_detail
                SELECT n,sequence,campaign_type,campaign,viable,payload
                FROM campaign_detail CROSS JOIN generate_series(364, 500) AS n
                WHERE sequence=121""")
            db.execute("UPDATE pg_temp.campaign_detail SET payload=payload #- '{nor14_calibration,q}' "
                       "WHERE sequence=191")
            original = db.execute("SHOW statement_timeout").fetchone()
            db.commit()
            with patch.object(hist, "ARCHIVE_PAGE_ROWS", 32), \
                 patch.dict(os.environ, ZPNET_PG_STATEMENT_TIMEOUT_MS=""):
                db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
                samples = list(hist.archived(db, model))
                self.assertEqual(db.execute("SHOW statement_timeout").fetchone(), ("3min",))
            self.assertEqual([s.sequence for s in samples], [i for i in range(1, 192) if i not in (121, 150)])
            self.assertEqual((samples[-1].q, samples[-1].high1_mv), (None, 360.))
            db.commit()
            self.assertEqual(db.execute("SHOW statement_timeout").fetchone(), original)
            db.commit()
            with patch.dict(os.environ, ZPNET_PG_STATEMENT_TIMEOUT_MS="90000"):
                db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
                db.execute("SET LOCAL statement_timeout = '90s'")
                self.assertEqual(list(hist.archived(db, model)), samples)
                self.assertEqual(db.execute("SHOW statement_timeout").fetchone(), ("90s",))
            db.commit()
            result = hist.preview(lambda: nullcontext(db), model, "x")
            self.assertEqual((result["seconds"], result["runs"], result["slices"]), (189, 3, 6))
            self.assertEqual(db.execute("SHOW transaction_read_only").fetchone()[0], "on")
            db.commit()
            db.execute("DELETE FROM pg_temp.campaign_detail WHERE sequence=91")
            db.commit()
            with self.assertRaisesRegex(ValueError, "holdback"):
                hist.preview(lambda: nullcontext(db), model, "y")


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]], verbosity=2)
