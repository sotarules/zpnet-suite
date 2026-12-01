"""Historical RATIO repair and late PPS custody on temporary PostgreSQL tables."""

import os
import unittest
from contextlib import nullcontext
from unittest.mock import patch

import psycopg
from psycopg.rows import dict_row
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
                    ("TEMPEST", "Ratio2", False, Jsonb({"ppb_bookend_window": "10_min"})),
                    ("TEMPEST", "Ratio3", True, Jsonb({"flash_cut_from": "Ratio2", "ppb_bookend_window": "60_sec"})),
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
            def row(name, count, ratio, window, lane1, lane2, altitude):
                return {
                    "campaign": {"name": name, "public_count": count, "ratio": ratio,
                                 "ppb_bookend_window": window, "start_ppb": {"ocxo1": 7, "ocxo2": -7}},
                    "clocks": {"stats": {"ocxo1": {"ppb_buckets": {"10_min": lane1}},
                                         "ocxo2": {"ppb_buckets": {"10_min": lane2, "60_sec": 0}}}},
                    "gnss": {"altitude_m": altitude},
                }

            with conn.cursor() as cur:
                _persist_tempest_endpoints(cur, row("Ratio2", 300, final, "10_min", -2.5, 3.5, 2200))
                _persist_tempest_endpoints(cur, row("Ratio3", 1, newborn, "60_sec", 1, 2, 2210))
                # An excluded interval can leave the ratio population unchanged.
                # A late older fragment still cannot overwrite the final rolling PPB or altitude.
                _persist_tempest_endpoints(cur, row("Ratio2", 299, final, "10_min", 10, 20, 2100))
                _persist_tempest_endpoints(cur, row("Ratio2", 298, second, "10_min", 30, 40, 2000))
            saved = masters()
            self.assertEqual(saved["Ratio2"]["end_ratio"], final)
            self.assertEqual(saved["Ratio3"]["start_ratio"], final)
            self.assertEqual(saved["Ratio3"]["ratio"], newborn)
            self.assertIsNone(saved["Ratio3"]["ratio"]["ocxo1_tau"])
            self.assertEqual(saved["Ratio2"]["end_ppb"], {"ocxo1": -2.5, "ocxo2": 3.5})
            self.assertEqual(saved["Ratio2"]["end_altitude_m"], 2200)
            self.assertEqual(saved["Ratio2"]["mean_ppb"], {lane: final[lane + "_ppb"] for lane in ("ocxo1", "ocxo2")})
            self.assertEqual(saved["Ratio3"]["latest_ppb"], {"ocxo1": None, "ocxo2": 0})
            self.assertIsNone(saved["Ratio3"].get("end_ppb"))
            self.assertIsNone(saved["Ratio3"]["mean_ppb"])

            def campaign_list():
                with patch("zpnet.processes.processes.PubSubTapCache.start", lambda tap: tap):
                    from zpnet.metrics import readout_blocks
                with patch.object(conn, "row_factory", dict_row), patch.object(
                    readout_blocks, "open_db", return_value=nullcontext(conn)
                ):
                    return {row["campaign"]: row for row in readout_blocks._get_campaign_rows()}

            listed = campaign_list()
            self.assertEqual(listed["Ratio3"]["end_ppb"], saved["Ratio3"]["latest_ppb"])
            self.assertEqual(float(listed["Ratio3"]["end_altitude_m"]), 2210)
            # Ratio2 has a ten-minute endpoint, but its detail has no one-minute reading.
            self.assertIsNone(listed["Ratio2"]["end_ppb"])

            # A physical STOP may arrive before the Pi marks the master inactive.
            # It owns its own PPS, including its altitude, and is idempotent.
            marker = row("Ratio3", 3, second, "60_sec", -2, 4, 2530)
            del marker["campaign"]
            marker.update(sequence=1004, end_campaign="Ratio3", end_public_count=3,
                          end_ratio=second, published_at_utc="2026-12-01T08:00:04Z")
            marker["clocks"]["stats"]["ocxo1"]["ppb_buckets"]["60_sec"] = -0.75
            with conn.cursor() as cur:
                _persist_tempest_endpoints(cur, marker)
                _persist_tempest_endpoints(cur, marker)
                _persist_tempest_endpoints(cur, row("Ratio3", 3, second, "60_sec", 8, 9, 2000))
            self.assertFalse(conn.execute("SELECT active FROM campaign_master WHERE campaign = 'Ratio3'").fetchone()[0])
            stopped = masters()["Ratio3"]
            self.assertEqual(stopped["stop_after_sequence"], 1004)
            self.assertEqual(stopped["end_ppb"], {"ocxo1": -0.75, "ocxo2": 0})
            self.assertEqual(campaign_list()["Ratio3"]["end_ppb"], stopped["end_ppb"])
            self.assertEqual(stopped["end_altitude_m"], 2530)
            self.assertEqual(stopped["end_ratio"], second)
