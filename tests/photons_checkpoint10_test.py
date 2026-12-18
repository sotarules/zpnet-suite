"""zt photons_checkpoint10_test — PostgreSQL TEMP tables, no device commands.

Exercise the same reader a new PHOTONS process uses, after every commit.
Only this connection can see the fixtures. Exclude public from its search path.
"""
from contextlib import contextmanager
import copy
from pathlib import Path
import sys
from unittest import TestCase
from unittest.mock import patch

import psycopg
from psycopg.rows import dict_row
from psycopg.types.json import Jsonb

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_high1_restore_test import current_row
from zpnet.processes.photons import core
from zpnet.shared.db import PG_DSN


def observations(state):
    """Warm real temperature, stability and scatter windows past their first eviction."""
    for seq in range(1, 632):
        reset = int(seq >= 623)
        update = seq - 622 * reset
        if update == 1:
            runtime = core._ppb_checkpoint_new_runtime(reason="TEST")
            runtime["second_history"].append(core._ppb_zero_endpoint())
            runtime["minute_history"].append(core._ppb_zero_endpoint())
        endpoint = dict(sequence=update, lap_count=854 * update, total_lap_gnss_ns=4392411 * update)
        runtime["second_history"].append(endpoint)
        if update % 60 == 1:
            runtime["minute_history"].append(endpoint)
        if seq == 619:  # A producer entry unobserved by the Pi.
            continue
        row = current_row(seq, 854, race_cycles=3086 + seq % 3)
        row.update(schema=core.PHOTONS_SCHEMA, publish_count=seq - int(seq > 619), gnss={})
        row["campaign"]["start_after_sequence"] = 1
        row["photons"]["stats"]["lap_buckets"] = {}
        if seq <= 615:
            row["campaign"]["final"] = seq == 615
        elif 617 <= seq <= 627:
            row["campaign"].update(campaign="Night", campaign_id=13, public_count=seq - 616,
                                   start_after_sequence=616, final=seq == 627)
        else:
            del row["campaign"]
        if seq in (615, 627):
            row["campaign"]["stop_after_sequence"] = seq - 1
        row["photons"]["recovery"] = dict(generation=7 + int(seq >= 630), proof_advanced=seq >= 630)
        row["photons"]["stats"].update(
            update_count=update, reset_count=reset, rolling_ppb_current_sequence=update,
            lap_count=endpoint["lap_count"], total_lap_gnss_ns=endpoint["total_lap_gnss_ns"])
        value = 30 + (seq % 31) / 37
        row["rtd"] = dict(temperature_c=value, raw_temperature_c=value, status="OK",
                          sample_sequence=seq, sampled_at_ms32=seq * 1000, age_ms=75)
        row["measurement"] = state.normalizer.measure(row)
        row["temperature_stats"] = state.temperature.ingest(row)
        row["lap_scatter"] = state.lap_scatter.ingest(row)
        row["stability"] = state.stability.ingest(row)
        runtime.update(reset_count=reset, last_update_count=update, origin_valid=True,
                       last_minute_key=core._ppb_minute_key(update), current=endpoint,
                       rolling_sequence=update, current_sequence=update,
                       expected_second_count=len(runtime["second_history"]),
                       expected_minute_count=len(runtime["minute_history"]))
        yield seq, row, runtime


def exercise(conn, database):
    writer = core.CheckpointStore(database)
    state = core.AnalysisState()
    for seq, row, runtime in observations(state):
        if seq < 593:
            if seq % 60 == 0:
                core._store_minute_edges(conn.cursor(), state.temperature.rolling_checkpoint())
            continue
        ppb = core._ppb_checkpoint_snapshot_locked(runtime)
        if 620 <= seq <= 622:
            ppb["second_slots"][ppb["second_slots"].index(619)] = None
            ppb["second_history"] = [v for v in ppb["second_history"] if v["sequence"] != 619]
            ppb.update(second_count=len(ppb["second_history"]), recoverable=False,
                       status="WARMING_AFTER_OBSERVATION_GAP", gap_count=1,
                       last_gap=dict(reason="PI_OBSERVATION_GAP", missing_rows=1))
        assert core._normalize_saved_ppb_checkpoint(ppb) == ppb
        if seq > 593:  # Advance the previously restored calculators alongside the live ones.
            assert resumed.normalizer.measure(row) == row["measurement"]
            assert resumed.temperature.ingest(row) == row["temperature_stats"]
            assert resumed.stability.ingest(row) == row["stability"]
            assert resumed.lap_scatter.ingest(row) == row["lap_scatter"]
        rolling = state.temperature.rolling_checkpoint()
        core._prepare_queued_minute_edges(rolling)
        fields = dict(canonical=row, normalization_state=state.normalizer.checkpoint(),
                      temperature_rolling=rolling, lap_scatter=state.lap_scatter.checkpoint())
        expected = copy.deepcopy(dict(ppb, **fields))
        for minute in expected["temperature_rolling"]["minutes"]:
            minute.pop("detail", None)

        def persist():
            if seq == 593:  # Existing full singleton before deployment.
                detail = conn.execute(
                    "INSERT INTO campaign_detail (payload, sequence) VALUES (%s,%s) RETURNING id",
                    (Jsonb(row), seq)).fetchone()
                expected["durable_source_detail_id"] = detail["id"]
                conn.execute("INSERT INTO config VALUES ('PHOTONS_RECOVERY',%s)", (Jsonb(expected),))
                return
            with patch.object(core, "_checkpoint_store", writer):
                expected["durable_source_detail_id"] = core._persist_photons(
                    row, ppb, rolling, fields["normalization_state"], lap_scatter=fields["lap_scatter"])

        if seq == 609:
            writer = core.CheckpointStore(database)  # Reacquire a committed base after process loss.
        if seq == 602:  # Out-of-band modification must invalidate a hot cache.
            with conn.transaction(force_rollback=True):
                conn.execute("UPDATE config SET payload=payload-'current' WHERE config_key='PHOTONS_RECOVERY_BASE'")
                with TestCase().assertRaises(ValueError):
                    persist()
        if seq in (600, 604):  # Roll back both a minute seal and a scheduled full image.
            with conn.transaction(force_rollback=True):
                persist()
            assert core.CheckpointStore(database).read() == previous
            assert conn.execute("SELECT max(sequence) AS n FROM campaign_detail").fetchone()["n"] == seq - 1
            assert conn.execute("""SELECT payload #>> '{report,sequence}' AS n
                                   FROM campaign_master WHERE id=12""").fetchone()["n"] == str(seq - 1)
        with conn.transaction():
            persist()

        reader = core.CheckpointStore(database)
        restored = reader.load_source()["_recovery_checkpoint"]
        if seq == 630:
            operation["proof"] = dict(generation=8, sequence=630, reset_count=1, update_count=8,
                                      published_at_utc=row["published_at_utc"],
                                      detail_id=expected["durable_source_detail_id"])
        if seq >= 630:
            expected["restore_operation" if seq == 630 else "last_restore"] = operation
        assert restored == expected, seq
        resumed = core.AnalysisState()
        resumed.restore(restored["canonical"], restored)
        assert resumed.temperature.rolling_checkpoint() == state.temperature.rolling_checkpoint()
        assert resumed.lap_scatter.checkpoint() == state.lap_scatter.checkpoint()
        assert resumed.normalizer.checkpoint() == state.normalizer.checkpoint()
        if seq != 593:
            head = conn.execute(
                "SELECT payload FROM config WHERE config_key='PHOTONS_RECOVERY'").fetchone()["payload"]
            assert all(head[k] == ppb[k] for k in ("schema", "valid", "recoverable"))
            assert head["cursor"]["detail"] == expected["durable_source_detail_id"]
            span = head["checkpoint_span"]
            assert ("increment" in head) == bool(span)
            if seq <= 614:
                assert span == (seq - 594) % 10, seq
                if span:
                    assert head["base_hash"] == base_hash
                    assert len(head["increment"]["second_history"]["append"]) == span
                else:
                    base_hash = head["base_hash"]
            if seq in (615, 617, 620, 623, 627, 630):
                assert span == 0, seq
        if seq == 603:
            with conn.transaction(force_rollback=True):
                conn.execute("DELETE FROM config WHERE config_key='PHOTONS_RECOVERY'")
                assert reader.read() is None  # Shared TRUNCATE left an orphaned base.
            for mutation in (
                "DELETE FROM config WHERE config_key='PHOTONS_RECOVERY_BASE'",
                "UPDATE config SET payload=payload-'current' WHERE config_key='PHOTONS_RECOVERY_BASE'",
                "UPDATE config SET payload=payload#-'{increment,canonical}' WHERE config_key='PHOTONS_RECOVERY'",
                "UPDATE config SET payload=payload-'checkpoint_format' WHERE config_key='PHOTONS_RECOVERY'",
            ):
                with conn.transaction(force_rollback=True):
                    assert conn.execute(mutation).rowcount == 1
                    with TestCase().assertRaises((RuntimeError, ValueError)):
                        core.CheckpointStore(database).load_source()
        if seq == 629:
            owner = dict(sequence=seq, reset_count=1, update_count=7)
            writer.begin_restore(dict(owner, db_detail_id=restored["durable_source_detail_id"]), 8)
            operation = dict(generation=8, proof=None,
                             source=dict(owner, detail_id=restored["durable_source_detail_id"]))
            assert reader.read()["restore_operation"] == operation
        if seq == 630:
            assert reader.find_proof(8, 630, 8)["canonical"] == row
            reader.acknowledge_restore(8)
        if seq == 631:
            assert reader.find_proof(8, 630, 8)["canonical"]["sequence"] == 630
        if seq in (593, 594, 603, 631):  # Legacy, full, oldest increment and acknowledged proof.
            with conn.transaction(force_rollback=True):
                core.checkpoint_io.materialize_legacy(conn.cursor())
                literal = conn.execute(
                    "SELECT payload FROM config WHERE config_key='PHOTONS_RECOVERY'").fetchone()
                assert literal["payload"] == expected
                assert not conn.execute(
                    "SELECT 1 FROM config WHERE config_key='PHOTONS_RECOVERY_BASE'").fetchone()
                assert reader.load_source()["_recovery_checkpoint"] == expected
        previous = restored
    assert conn.execute("SELECT count(*) AS n FROM campaign_detail").fetchone()["n"] == 38
    assert conn.execute("SELECT count(*) AS n FROM campaign_master WHERE active").fetchone()["n"] == 0


def main(_argv):
    with psycopg.connect(PG_DSN, autocommit=True, row_factory=dict_row) as conn:
        conn.execute("SET search_path TO pg_temp, pg_catalog")
        conn.execute("CREATE TEMP TABLE config(config_key text PRIMARY KEY, payload jsonb NOT NULL)")
        conn.execute("""CREATE TEMP TABLE campaign_detail (
            id bigint GENERATED ALWAYS AS IDENTITY PRIMARY KEY, payload jsonb NOT NULL,
            ts timestamptz, campaign text, campaign_type text DEFAULT 'LANTERN',
            viable boolean, sequence bigint NOT NULL, pps_count bigint)""")
        conn.execute("""CREATE TEMP TABLE campaign_master (
            id bigint PRIMARY KEY, campaign text, campaign_type text DEFAULT 'LANTERN',
            active boolean DEFAULT true, payload jsonb DEFAULT '{}'::jsonb)""")
        conn.execute("INSERT INTO campaign_master(id,campaign) VALUES (12,'Field'),(13,'Night')")

        @contextmanager
        def database(*, row_dict):
            with conn.transaction():
                yield conn

        with patch.object(core, "open_db", database):
            exercise(conn, database)
    print("PASS: PHOTONS checkpoints 0-9 twice, upgrade, downgrade, rollback, corruption, rings, gap, reset and proof")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
