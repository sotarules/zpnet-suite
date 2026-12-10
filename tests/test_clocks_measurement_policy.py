"""CLOCKS keeps measured intervals on both sides of a delayed timestamp."""

import os
import unittest
from contextlib import nullcontext
from unittest.mock import patch

import psycopg
from psycopg.types.json import Jsonb
from psycopg.rows import dict_row, tuple_row

from zpnet.processes.clocks import core


def campaign_row(count, reason=None):
    disposition = {"status": "ACCEPT", "science_eligible": True, "control_eligible": True}
    if reason:
        disposition = {"status": "SCIENCE_EXCLUDE", "source": "ALPHA" if reason == 305 else "BETA",
                       "reason_code": reason, "use": "AUDIT_ONLY",
                       "science_eligible": False, "control_eligible": False}
    return {"name": "Latency", "schema": "TEMPEST_FRAGMENT_V1", "state": "STARTED",
            "public_count": count, "status": {"timeline_valid": True},
            "disposition": disposition}


class TestClocksMeasurementPolicy(unittest.TestCase):
    def test_excursion_hold_and_missing_lane_keep_the_identified_second(self):
        for count, reason, offset in ((3742, None, 231), (3743, 305, -231), (3744, 102, 0)):
            with self.subTest(count=count):
                campaign = campaign_row(count, reason)
                campaign["ocxo1"] = {"science": {"delta_raw_valid": True,
                    "delta_raw_clock_interval_cycles": 600_000_000 + offset,
                    "delta_raw_reference_interval_cycles": 600_000_000}}
                fragment = core._tempest_candidate_view(campaign)
                timebase = {"campaign": "Latency", "sequence": 10_000 + count,
                            "public_count": count, "fragment": fragment}
                accepted, verdict = core._timebase_final_court_evaluate(timebase)
                self.assertTrue(accepted)
                self.assertTrue(verdict["science_eligible"])
                self.assertEqual(verdict["control_eligible"], reason is None)
                self.assertTrue(verdict["persist"])
                # Recovery sees the same established timeline with one silent lane.
                self.assertTrue(core._recovery_admission_verdict(
                    fragment=fragment, status={}, pps_vclock_count=count)[0])
                wrong_second = dict(timebase, public_count=count + 1)
                self.assertFalse(core._timebase_final_court_evaluate(wrong_second)[0])

    def test_dac_restart_uses_the_recorded_population_basis(self):
        stats = {"update_count": 3, "ocxo1": {"welford": {"n": 2}},
                 "ocxo2": {"welford": {"n": 3}},
                 "auxiliary_welford": {"ocxo1_dac": {"n": 3}, "ocxo2_dac": {"n": 3}}}
        clocks = {"stats": stats}
        # Older checkpoints sampled each DAC on accepted OCXO intervals only.
        self.assertFalse(core._dac_restore_population_ancestry_court(clocks)["valid"])
        stats["dac_population_basis"] = "COMPLETED_CLOCKS_UPDATE"
        self.assertTrue(core._dac_restore_population_ancestry_court(clocks)["valid"])
        stats["auxiliary_welford"]["ocxo1_dac"]["n"] = 4
        self.assertFalse(core._dac_restore_population_ancestry_court(clocks)["valid"])

    @unittest.skipUnless(os.environ.get("ZPNET_TEST_PG_DSN"), "set ZPNET_TEST_PG_DSN")
    def test_archive_keeps_latency_pair_and_genuine_missing_lane(self):
        ns = 1_000_000_000
        with psycopg.connect(os.environ["ZPNET_TEST_PG_DSN"]) as conn:
            conn.execute("SET LOCAL search_path TO pg_temp")
            conn.execute("CREATE TEMP TABLE config (config_key text, payload jsonb)")
            conn.execute("""CREATE TEMP TABLE campaign_master (
                id serial PRIMARY KEY, campaign_type text, campaign text, active bool, payload jsonb)""")
            conn.execute("""CREATE TEMP TABLE campaign_detail (id serial PRIMARY KEY,
                ts timestamptz DEFAULT now(), campaign_type text, campaign text, viable bool,
                sequence bigint, pps_count bigint, payload jsonb)""")
            settings = {"target_c": 30.0, "tolerance_c": 0.125}
            monitor = core.new_campaign_temperature(30.0, settings)
            conn.execute("""INSERT INTO campaign_master(campaign_type,campaign,active,payload)
                VALUES ('TEMPEST','Latency',true,%s)""", (Jsonb({"temperature_monitor": monitor}),))
            # Keep the original record of an old firmware hold with no measured intervals.
            conn.execute("""INSERT INTO campaign_detail(campaign_type,campaign,viable,sequence,pps_count,payload)
                VALUES ('TEMPEST','Archived',false,1,1,'{"campaign":{"disposition":{"status":"SCIENCE_EXCLUDE"}}}')""")

            def open_db(row_dict=False):
                conn.row_factory = dict_row if row_dict else tuple_row
                return nullcontext(conn)

            with patch.object(core, "open_db", open_db):
                for count, reason, lane1 in ((3742, None, ns + 385), (3743, 305, ns - 385),
                                              (3744, 102, None)):
                    sequence = 10_000 + count
                    clocks = {"stats": {}, "ocxo_sample_second": sequence, "ocxo2_interval_ns": ns}
                    clocks["dac_observation"] = ({"schema": "DAC_OBSERVATION_V1", "sequence": sequence,
                                                  "ocxo1": 20206, "ocxo2": 23136} if reason else None)
                    if lane1 is not None:
                        clocks["ocxo1_interval_ns"] = lane1
                    state = {"schema": "CLOCKS_V4", "sequence": sequence,
                             "published_at_utc": "2026-12-02T19:26:48Z",
                             "campaign": campaign_row(count, reason), "clocks": clocks,
                             "temperature_monitor": core.live_temperature(
                                 {3742: 29.875, 3743: None, 3744: 30.25}[count], settings)}
                    inserted, detail_id = core._persist_clocks_state(state, {})
                    self.assertEqual(inserted, "inserted")
                    self.assertEqual(core._persist_clocks_state(state, {}), ("merged", detail_id))
                    detail = {"campaign": "Latency", "sequence": sequence, "public_count": count,
                              "clocks": clocks, "science_eligible": True, "control_eligible": reason is None}
                    core._attach_tempest_to_state_detail(detail)
                    core._attach_tempest_to_state_detail(detail)  # A retry must preserve the same receipt.
                # A strengthening copy after adjudication retains the archived
                # thermal receipt even if its cached SYSTEM temperature changed.
                replay = dict(state, temperature_monitor=core.live_temperature(32.0, settings))
                self.assertEqual(core._persist_clocks_state(replay, {}), ("merged", detail_id))
                payload = conn.execute("SELECT payload FROM campaign_detail WHERE id=%s",
                                       (detail_id,)).fetchone()[0]
                self.assertTrue(payload["campaign"]["adjudication"]["science_eligible"])
                self.assertEqual(payload["campaign_dac"]["last_detail_id"], detail_id)
                stored = payload["campaign"]["temperature_monitor"]
                self.assertEqual((stored["n"], stored["min_error_c"], stored["max_error_c"],
                                  stored["in_band_n"], stored["current_c"]), (2, -.125, .25, 1, 30.25))
                self.assertEqual(stored, conn.execute(
                    "SELECT payload->'temperature_monitor' FROM campaign_master").fetchone()[0])
                history = core._read_ocxo_history(None)

            self.assertEqual(conn.execute("SELECT viable FROM campaign_detail ORDER BY id").fetchall(),
                             [(False,), (True,), (True,), (True,)])
            receipt = conn.execute("SELECT payload->'campaign_dac' FROM campaign_master").fetchone()[0]
            self.assertEqual((receipt["observations"], receipt["unsampled_observations"],
                              receipt["excluded_observations"], receipt["ocxo1"]["n"]), (3, 1, 0, 2))
            means, measured = history.results()
            self.assertEqual(means["60_sec"], {"ocxo1": ns, "ocxo2": ns})
            self.assertEqual(measured["60_sec"], {"ocxo1": 2, "ocxo2": 3})
