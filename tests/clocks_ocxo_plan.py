"""Read-only CLOCKS restart diagnostic. Supply the pre-recovery source detail ID.

    zt clocks_ocxo_plan 4124159

Omit the ID for a surviving producer. EXPLAIN plans the current retry without
running the history query. The checkpoint snapshot reads a single detail.
"""

import argparse
from contextlib import nullcontext
from pathlib import Path
import sys
from unittest.mock import MagicMock, Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.clocks import core
from zpnet.shared.db import open_db


def history_query(db, ceiling):
    # Reuse the installed reader's exact SQL and bounds. Its two dictionary
    # lookups read config. The history cursor only records execute() arguments.
    samples = Mock()
    cursor = MagicMock()
    samples.cursor.return_value = nullcontext(cursor)

    def capture(*, row_dict=False):
        return nullcontext(db if row_dict else samples)

    with patch.object(core, "open_db", capture):
        core._read_ocxo_history(ceiling)
    samples.cursor.assert_called_once_with(name="ocxo_samples")
    cursor.execute.assert_called_once()
    return cursor.execute.call_args.args


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_id", nargs="?", type=int)
    args = parser.parse_args()
    with open_db(row_dict=True) as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        db.execute("SET LOCAL lock_timeout = '500ms'")
        db.execute("SET LOCAL statement_timeout = '3s'")
        print("OCXO cursor activity", db.execute("""
            SELECT pid, state, wait_event_type, wait_event,
                   EXTRACT(EPOCH FROM clock_timestamp() - query_start)::float AS seconds,
                   pg_blocking_pids(pid) AS blockers
            FROM pg_stat_activity
            WHERE datname = current_database() AND pid <> pg_backend_pid()
              AND query ILIKE '%ocxo_samples%'
        """).fetchall())
        index = db.execute("""
            SELECT indisvalid, indisready, pg_get_indexdef(indexrelid) AS definition
            FROM pg_index WHERE indrelid = 'campaign_detail'::regclass
              AND indexrelid = to_regclass('clocks_ocxo_sample_second_id')
        """).fetchone()
        if index:
            print("OCXO sample index", "valid", index["indisvalid"], "ready", index["indisready"])
            print(index["definition"])
        else:
            print("OCXO sample index missing")
        print("Current durable CLOCKS detail", db.execute("""
            SELECT id, ts::text, sequence, payload #>> '{campaign,public_count}' AS public_count,
                   payload #> '{clocks,ocxo1_interval_ns}' AS ocxo1_ns,
                   payload #> '{clocks,ocxo2_interval_ns}' AS ocxo2_ns,
                   payload #> '{clocks,ocxo_mean_ns,60_min}' AS hour_mean_ns,
                   payload #> '{clocks,ocxo_measured_seconds,60_min}' AS hour_coverage
            FROM campaign_detail
            WHERE id = (SELECT (payload->>'durable_source_detail_id')::bigint
                        FROM config WHERE config_key = 'CLOCKS_RECOVERY')
        """).fetchone(), flush=True)
        query, params = history_query(db, args.source_id)
        print("Estimated OCXO cursor plan, source ceiling", args.source_id)
        for row in db.execute("EXPLAIN DECLARE ocxo_samples CURSOR FOR " + query, params):
            print(row["QUERY PLAN"])


if __name__ == "__main__":
    main()
