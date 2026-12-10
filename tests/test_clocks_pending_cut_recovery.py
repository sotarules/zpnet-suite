"""A confirmed, still-running child can outlive its first Pi attachment."""
import os
from contextlib import nullcontext
from unittest import TestCase, skipUnless
from unittest.mock import patch

import psycopg
from psycopg.rows import dict_row
from psycopg.types.json import Jsonb

from zpnet.processes.clocks import core


class TestPendingChild(TestCase):
    def test_missing_child_requires_pending_matching_handoff(self):
        master = {"flash_cut_from": "Closed1", "flash_cut_pending": True}
        frag = {"campaign": "HighLow1", "campaign_state": "STARTED"}
        cases = [
            (master, frag, False, True),
            ({}, frag, False, False),
            (master | {"campaign_dac": {"last_detail_id": 1}}, frag, False, False),
            (master, frag | {"campaign": "Closed1"}, False, False),
            (master, frag | {"campaign_state": "STOPPED"}, False, False),
            (master, frag, True, False),
        ]
        for saved, live, custody, allowed in cases:
            with (
                self.subTest(saved=saved, live=live, custody=custody),
                patch.object(core, "_load_last_recoverable_tempest_detail",
                             side_effect=core._MissingTempestStateDetail),
                patch.object(core, "_recovery_custody_snapshot", return_value={"active": custody}),
                patch.object(core, "_gnss_raw_clock_reset") as reset_face,
            ):
                if allowed:
                    result, skipped, quarantine = core._adopt_campaign_clockface("HighLow1", saved, live, 2278)
                    self.assertEqual(result["first_public_count"], 2278)
                    self.assertEqual((skipped, quarantine), (0, None))
                else:
                    with self.assertRaises(core._MissingTempestStateDetail):
                        core._adopt_campaign_clockface("HighLow1", saved, live, 2278)
                self.assertEqual(reset_face.call_count, int(allowed))

    @skipUnless(os.environ.get("ZPNET_TEST_PG_DSN"), "requires PostgreSQL")
    def test_first_attached_public_count_survives_next_row(self):
        master = {"flash_cut_from": "Closed1", "flash_cut_pending": True}
        raw = {"campaign": {"name": "HighLow1"}, "clocks": {}}
        with psycopg.connect(os.environ["ZPNET_TEST_PG_DSN"], row_factory=dict_row) as conn:
            conn.execute("SET LOCAL search_path TO pg_temp")
            conn.execute("CREATE TEMP TABLE campaign_detail (id bigint, sequence bigint, "
                         "campaign_type text, campaign text, viable bool, payload jsonb)")
            conn.execute("CREATE TEMP TABLE campaign_master (id bigint, campaign_type text, "
                         "campaign text, active bool, payload jsonb)")
            conn.execute("INSERT INTO campaign_master VALUES (1,'TEMPEST','HighLow1',true,%s)", (Jsonb(master),))
            with (patch.object(core, "open_db", return_value=nullcontext(conn)),
                  patch.object(core, "_record_campaign_instruments", return_value=({"campaign_dac": {}}, 1)),
                  patch.object(core, "_clocks_restore_superseded_sql", return_value=("", ()))):
                for count in (2278, 2279):
                    conn.execute("INSERT INTO campaign_detail VALUES (%s,%s,'TEMPEST','HighLow1',true,%s)",
                                 (count, count, Jsonb(raw)))
                    if count == 2278:
                        with self.assertRaises(core._MissingTempestStateDetail):
                            core._load_last_recoverable_tempest_detail("HighLow1")
                    core._attach_tempest_to_state_detail({
                        "campaign": "HighLow1", "sequence": count, "public_count": count,
                        "system_time_utc": "2026-12-08T21:31:46Z", "clocks": {},
                    })
                    saved = conn.execute("SELECT payload FROM campaign_master").fetchone()["payload"]
                    self.assertNotIn("flash_cut_pending", saved)
                    self.assertEqual(saved["flash_cut_first_pps_vclock_count"], 2278)
                    self.assertEqual(saved["report"]["public_count"], count)
