"""Install the canonical sample lookup; retire the optional clockface mirror."""
import psycopg

from zpnet.shared.db import PG_DSN, PG_CONNECT_TIMEOUT_S, open_db


def main():
    # Everything in the old mirror was derived from campaign_detail. Neither
    # canonical observations nor checkpoints are modified by this migration.
    with open_db() as conn:
        conn.execute("DROP TRIGGER IF EXISTS clocks_ocxo_mirror ON campaign_detail")
        conn.execute("DROP FUNCTION IF EXISTS clocks_ocxo_mirror()")
        conn.execute("DROP VIEW IF EXISTS clocks_ocxo_endpoint_input")
        conn.execute("DROP TABLE IF EXISTS clocks_ocxo_endpoint")

    print("Preparing the CLOCKS interval lookup", flush=True)
    with psycopg.connect(PG_DSN, autocommit=True, connect_timeout=PG_CONNECT_TIMEOUT_S) as conn:
        # CONCURRENTLY can leave an invalid index if a previous run was killed.
        invalid = conn.execute("""
            SELECT 1 FROM pg_index
            WHERE indexrelid = to_regclass('clocks_ocxo_sample_second_id')
              AND indrelid = 'campaign_detail'::regclass AND NOT indisvalid
        """).fetchone()
        if invalid:
            conn.execute("DROP INDEX CONCURRENTLY clocks_ocxo_sample_second_id")
        conn.execute("""
            CREATE INDEX CONCURRENTLY IF NOT EXISTS clocks_ocxo_sample_second_id
            ON campaign_detail (ts, id)
            WHERE campaign_type = 'TEMPEST'
              AND (payload->'clocks') ?| ARRAY['ocxo_sample_second','ocxo1_interval_ns','ocxo2_interval_ns']
              AND NOT (payload @> '{"holistic_restore_superseded":true}')
              AND NOT (payload @> '{"startup_lifetime_unclassified":true}')
        """)
    print("CLOCKS interval lookup ready", flush=True)


if __name__ == "__main__":
    main()
