"""A repair must verify the row its writer committed, even if counters repeat."""

import os
import unittest
from contextlib import nullcontext
from unittest.mock import patch

import psycopg
from psycopg.rows import dict_row
from psycopg.types.json import Jsonb

from zpnet.processes.clocks import core


class TestRepairWitness(unittest.TestCase):
    @unittest.skipUnless(os.environ.get("ZPNET_TEST_PG_DSN"), "set ZPNET_TEST_PG_DSN")
    def test_witness_uses_the_committed_row(self):
        stats = {"reset_count": 19, "update_count": 1,
                 "ocxo1": {"welford": {"n": 1}}, "ocxo2": {"welford": {"n": 1}},
                 "auxiliary_welford": {"ocxo1_dac": {"n": 1}, "ocxo2_dac": {"n": 1}}}
        state = {"schema": "CLOCKS_V4", "clocks": {"stats": stats}}
        epoch = {"reset_count": 19, "first_durable_detail_id": 42}
        with psycopg.connect(os.environ["ZPNET_TEST_PG_DSN"], row_factory=dict_row) as conn:
            conn.execute("SET LOCAL search_path TO pg_temp")
            conn.execute("CREATE TEMP TABLE campaign_detail (id bigint PRIMARY KEY, campaign_type text, payload jsonb)")
            for detail_id in (42, 73):
                conn.execute("INSERT INTO campaign_detail VALUES (%s, 'TEMPEST', %s)", (detail_id, Jsonb(state)))
            with patch.object(core, "open_db", return_value=nullcontext(conn)):
                self.assertEqual(core._repair_fresh_epoch_witness(epoch)["first_durable_detail_id"], 42)
                for change in ({"first_durable_detail_id": 45}, {"reset_count": 20}):
                    with self.subTest(change=change), self.assertRaisesRegex(RuntimeError, "missing"):
                        core._repair_fresh_epoch_witness(epoch | change)
