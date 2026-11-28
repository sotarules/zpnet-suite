"""Install the bounded sequence lookup used by CLOCKS history recovery."""
import psycopg

from zpnet.shared.db import PG_CONNECT_TIMEOUT_S, PG_DSN


def main():
    with psycopg.connect(PG_DSN, autocommit=True, connect_timeout=PG_CONNECT_TIMEOUT_S,
                         application_name="ZPNET:ocxo-history-index") as db:
        print("Preparing the OCXO endpoint lookup", flush=True)
        db.execute("""
            CREATE INDEX CONCURRENTLY IF NOT EXISTS clocks_ocxo_history_seq_id
            ON campaign_detail (sequence, id) WHERE campaign_type = 'TEMPEST'
        """)
        row = db.execute("""
            SELECT indisvalid AND indisready, pg_get_indexdef(indexrelid)
            FROM pg_index WHERE indexrelid = 'clocks_ocxo_history_seq_id'::regclass
                AND indrelid = 'campaign_detail'::regclass
        """).fetchone()
        if not row or not row[0]:
            raise RuntimeError("OCXO history index is incomplete; inspect the interrupted build")
        print("Ready:", row[1])


if __name__ == "__main__":
    main()
