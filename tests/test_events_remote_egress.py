"""Local EVENTS ingress and delivery to ZPNet Server."""

import gzip
import json
import os
import unittest
import uuid
from datetime import datetime, timezone
from unittest.mock import patch

import psycopg
import requests

from zpnet.processes.events import campaign_egress as egress, core
from zpnet.shared import db


class EventsRemoteEgressTests(unittest.TestCase):
    def _start_until_main_sleep(self, enabled):
        with (patch.object(core, "REMOTE_DESPOOL_ENABLED", enabled),
              patch.object(core, "setup_logging"),
              patch.object(core, "install_campaign_egress") as install,
              patch.object(core, "server_setup") as setup,
              patch.object(core.threading, "Thread") as thread,
              patch.object(core.time, "sleep", side_effect=KeyboardInterrupt)):
            with self.assertRaises(KeyboardInterrupt):
                core.run()
            setup.assert_called_once_with(
                subsystem="EVENTS",
                publication_handler=core.on_publication,
                blocking=False,
            )
            # Each campaign worker prepares its table independently after startup.
            install.assert_not_called()
            return thread

    def test_pause_suppresses_all_rest_workers(self):
        thread = self._start_until_main_sleep(False)
        thread.assert_not_called()

    def test_rest_egress_runs_by_default(self):
        self.assertTrue(core.REMOTE_DESPOOL_ENABLED)
        thread = self._start_until_main_sleep(True)
        self.assertEqual(
            [call.kwargs["name"] for call in thread.call_args_list],
            ["events-despooler", "campaign-master-despooler", "campaign-detail-despooler"],
        )
        self.assertEqual(thread.return_value.start.call_count, 3)

    def test_ack_only_after_all_gzipped_rows_are_received(self):
        def response(code, receipt):
            reply = requests.Response()
            reply.status_code = code
            reply._content = json.dumps(receipt).encode()
            return reply

        rows = [egress.CampaignRow(i, datetime.now(timezone.utc), 1, json.dumps({"id": i}))
                for i in (7, 9)]
        with (patch.object(core, "fetch_campaign_rows", return_value=rows),
              patch.object(core, "mark_campaign_rows") as mark,
              patch.object(core.requests, "post") as post):
            for code, receipt, error in ((200, {"message": "POST received"}, RuntimeError),
                                         (200, {"ids": [7]}, RuntimeError),
                                         (503, {}, requests.HTTPError)):
                post.return_value = response(code, receipt)
                with self.assertRaises(error):
                    core._despool_campaign("campaign_detail")
                mark.assert_not_called()
            post.reset_mock()
            post.side_effect = [response(413, {}), response(200, {"ids": [7]}), response(200, {"ids": [9]})]
            core._despool_campaign("campaign_detail")
            sent = [json.loads(gzip.decompress(call.kwargs["data"])) for call in post.call_args_list]
            self.assertEqual(sent, [[{"id": 7}, {"id": 9}], [{"id": 7}], [{"id": 9}]])
            mark.assert_called_once_with("campaign_detail", rows)

    @unittest.skipUnless(os.environ.get("ZPNET_TEST_PG_DSN"), "set ZPNET_TEST_PG_DSN for PostgreSQL tests")
    def test_campaign_backfill_and_inflight_edits(self):
        dsn = os.environ["ZPNET_TEST_PG_DSN"]
        schema = "egress_" + uuid.uuid4().hex
        conn = psycopg.connect(dsn, autocommit=True)
        self.addCleanup(conn.close)
        conn.execute(f"CREATE SCHEMA {schema}")
        self.addCleanup(conn.execute, f"DROP SCHEMA {schema} CASCADE")
        conn.execute(f"SET search_path TO {schema}")
        conn.execute("""CREATE TABLE campaign_master (
            id serial PRIMARY KEY, ts timestamptz DEFAULT now(), campaign_type text,
            campaign text, active boolean, payload jsonb)""")
        conn.execute("""CREATE TABLE campaign_detail (
            id serial PRIMARY KEY, ts timestamptz DEFAULT now(), campaign_type text,
            campaign text, viable boolean, payload jsonb, sequence bigint,
            pps_count bigint, despooled timestamptz)""")
        conn.execute("""INSERT INTO campaign_master (campaign_type, campaign, active, payload)
            VALUES ('LANTERN','Pinos',true,'{}'), ('TEMPEST','Pinos',false,'{}')""")
        conn.execute("""INSERT INTO campaign_detail (ts, campaign_type, viable, payload, sequence, despooled)
            VALUES ('2026-11-29T01:02:03.456789Z','LANTERN',true,'{"cycles":9007199254740993}',1,now())""")
        with (patch.object(db, "PG_DSN", dsn),
              patch.object(db, "PG_SESSION_OPTIONS", f"-c search_path={schema}")):
            egress.install_campaign_egress()
            masters = egress.fetch_campaign_rows("campaign_master", 10)
            self.assertEqual([json.loads(r.document)["campaign_type"] for r in masters], ["LANTERN", "TEMPEST"])
            conn.execute("""UPDATE campaign_master SET active=false, payload='{"end":1}' WHERE id=1""")
            egress.mark_campaign_rows("campaign_master", masters)
            final, = egress.fetch_campaign_rows("campaign_master", 10)
            self.assertGreater(final.revision, masters[0].revision)
            self.assertIs(json.loads(final.document)["active"], False)
            self.assertEqual(json.loads(final.document)["payload"], {"end": 1})
            egress.mark_campaign_rows("campaign_master", [final])
            detail, = egress.fetch_campaign_rows("campaign_detail", 10)
            wire = json.loads(detail.document)
            self.assertEqual(wire["ts"], "2026-11-29T01:02:03.456789Z")
            self.assertIsNone(wire["campaign"])
            self.assertIsNone(wire["pps_count"])
            self.assertEqual(wire["payload"]["cycles"], 9007199254740993)
            # The operator's archive reset reuses numeric IDs with new timestamps.
            conn.execute("TRUNCATE campaign_detail RESTART IDENTITY")
            conn.execute("""INSERT INTO campaign_detail (ts, campaign_type, campaign, sequence)
                VALUES ('2026-11-30T01:02:03Z','LANTERN','Pinos',1)""")
            egress.mark_campaign_rows("campaign_detail", [detail])
            replacement, = egress.fetch_campaign_rows("campaign_detail", 10)
            self.assertEqual(replacement.id, detail.id)
            self.assertNotEqual(replacement.ts, detail.ts)
            egress.mark_campaign_rows("campaign_detail", [replacement])
            egress.install_campaign_egress()
            for table in ("campaign_master", "campaign_detail"):
                self.assertEqual(egress.fetch_campaign_rows(table, 10), [])

    def test_local_teensy_events_still_persist(self):
        with patch.object(core, "create_event") as create:
            core.on_publication(
                "EVENTS",
                {"events": [{"event_type": "FIELD_EVENT", "payload": {"run": 1}}]},
            )
            create.assert_called_once_with("FIELD_EVENT", {"run": 1})


if __name__ == "__main__":
    unittest.main()
