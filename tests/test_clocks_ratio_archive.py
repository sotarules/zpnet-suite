"""Historical RATIO repair and late PPS custody on temporary PostgreSQL tables."""

import os
import unittest

import psycopg
from psycopg.types.json import Jsonb

from zpnet.processes.clocks.core import _persist_tempest_endpoints, _tempest_ratio
from zpnet.processes.clocks.ratio_history import backfill_ratio_bookends


@unittest.skipUnless(os.environ.get("ZPNET_TEST_PG_DSN"), "set ZPNET_TEST_PG_DSN to run PostgreSQL tests")
class TestClocksRatioArchive(unittest.TestCase):
    def test_historical_pairs_and_late_final(self):
        def capture(n, excess, gnss_offset=0):
            ref = n * 1_000_000_000 + gnss_offset
            return _tempest_ratio(dict(n=n, gnss_ns=ref, ocxo1_ns=ref + excess, ocxo2_ns=ref - excess))

        def old_capture(reading):
            return {key: value for key, value in reading.items() if not key.endswith("_tau")}

        first, second, newborn = capture(10138, 8500, 100), capture(274, 200), capture(0, 0)
        with psycopg.connect(os.environ["ZPNET_TEST_PG_DSN"]) as conn:
            conn.execute("SET LOCAL search_path TO pg_temp")
            conn.execute("""CREATE TEMP TABLE campaign_master (
                id serial PRIMARY KEY, ts timestamptz DEFAULT now(), campaign_type text,
                campaign text, active boolean, payload jsonb)""")
            conn.execute("""CREATE TEMP TABLE campaign_detail (
                id serial PRIMARY KEY, ts timestamptz DEFAULT now(), campaign_type text,
                campaign text, sequence int, pps_count int, payload jsonb)""")
            with conn.cursor() as cur:
                cur.executemany("INSERT INTO campaign_master (campaign_type,campaign,active,payload) "
                                "VALUES (%s,%s,%s,%s)", [
                    ("TEMPEST", "Rolling", False, Jsonb({"end_ppb": {"ocxo1": 9, "ocxo2": 9}})),
                    ("TEMPEST", "Ratio1", False, Jsonb({"ratio": old_capture(first)})),
                    ("LANTERN", "Drive", True, Jsonb({})),
                    ("TEMPEST", "Ratio2", False, Jsonb({})),
                    ("TEMPEST", "Ratio3", True, Jsonb({})),
                ])
                # Ratio2's master lost its RATIO. Its latest detail is an older replay.
                for reading in (second, capture(4, 100)):
                    detail = {"schema": "CLOCKS_V4", "campaign": {"name": "Ratio2", "ratio": old_capture(reading)}}
                    cur.execute("INSERT INTO campaign_detail (campaign_type, campaign, payload) "
                                "VALUES ('TEMPEST', 'Ratio2', %s)", (Jsonb(detail),))

            def masters():
                return dict(conn.execute("SELECT campaign, payload FROM campaign_master"))

            backfill_ratio_bookends(conn)
            saved = masters()
            self.assertIsNone(saved["Rolling"].get("end_ratio"))
            self.assertEqual(saved["Ratio1"]["end_ratio"], first)
            self.assertEqual(saved["Ratio1"]["end_ratio"]["ocxo1_tau"], "1.000000000838430")
            self.assertEqual(saved["Ratio1"]["end_ratio"]["ocxo2_tau"], "0.999999999161570")
            self.assertEqual(saved["Ratio2"]["start_ratio"], first)
            self.assertEqual(saved["Ratio2"]["end_ratio"], second)
            self.assertEqual(saved["Ratio3"]["start_ratio"], second)
            self.assertIsNone(saved["Ratio3"].get("ratio"))  # Its first PPS has not arrived yet.
            self.assertIsNone(saved["Ratio3"].get("end_ratio"))
            backfill_ratio_bookends(conn)
            self.assertEqual(masters(), saved)

            # The final outgoing PPS can commit after the successor has opened.
            # An older replay must not replace that final, or the successor's reference.
            final = capture(275, 300)
            with conn.cursor() as cur:
                _persist_tempest_endpoints(cur, {"campaign": {"name": "Ratio3", "ratio": newborn}})
                for observation in (final, second):
                    _persist_tempest_endpoints(cur, {"campaign": {"name": "Ratio2", "ratio": observation}})
            saved = masters()
            self.assertEqual(saved["Ratio2"]["end_ratio"], final)
            self.assertEqual(saved["Ratio3"]["start_ratio"], final)
            self.assertEqual(saved["Ratio3"]["ratio"], newborn)
            self.assertIsNone(saved["Ratio3"]["ratio"]["ocxo1_tau"])
