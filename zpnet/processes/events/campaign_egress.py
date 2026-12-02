"""PostgreSQL custody for the two campaign REST streams."""

from datetime import datetime
from typing import NamedTuple

from psycopg import sql

from zpnet.shared.db import open_db


# Changes to any scientific field must make the row eligible for redelivery.
_FIELDS = {
    "campaign_master": ("id", "ts", "campaign_type", "campaign", "active", "payload"),
    "campaign_detail": ("id", "ts", "campaign_type", "campaign", "viable", "payload",
                        "sequence", "pps_count"),
}
_PENDING = sql.SQL("(_rev IS NULL OR despooled IS NULL)")


class CampaignRow(NamedTuple):
    id: int
    ts: datetime
    revision: int
    document: str


def install_campaign_egress(*tables: str):
    """Bootstrap existing tables without rewriting the previously delivered rows."""
    trigger = "zpnet_campaign_dirty_v1"
    for table in tables or _FIELDS:
        fields = _FIELDS[table]
        relation = sql.Identifier(table)
        with open_db() as conn:
            # Both workers install the same trigger function when first deployed.
            conn.execute("SELECT pg_advisory_xact_lock(hashtext(current_schema()), hashtext(%s))",
                         (trigger,))
            installed = conn.execute(
                "SELECT 1 FROM pg_trigger WHERE tgrelid = %s::regclass AND tgname = %s",
                (table, trigger),
            ).fetchone()
            if not installed:
                conn.execute("""
                    CREATE OR REPLACE FUNCTION zpnet_campaign_dirty_v1() RETURNS trigger
                    LANGUAGE plpgsql AS $$
                    BEGIN
                        NEW._rev := COALESCE(OLD._rev, 1) + 1;
                        NEW.despooled := NULL;
                        RETURN NEW;
                    END;
                    $$
                """)
                conn.execute(sql.SQL("""
                    ALTER TABLE {} ADD COLUMN IF NOT EXISTS _rev bigint,
                                   ADD COLUMN IF NOT EXISTS despooled timestamptz
                """).format(relation))
                conn.execute(sql.SQL("""
                    CREATE TRIGGER {} BEFORE UPDATE OF {} ON {}
                    FOR EACH ROW EXECUTE FUNCTION zpnet_campaign_dirty_v1()
                """).format(sql.Identifier(trigger), sql.SQL(", ").join(map(sql.Identifier, fields)),
                            relation))

        # A partial index makes idle polls cheap. Building it concurrently lets
        # the acquisition processes continue writing while old data is indexed.
        index = table + "_rest_pending_v1"
        with open_db() as conn:
            conn.autocommit = True
            state = conn.execute(
                "SELECT indisvalid FROM pg_index WHERE indexrelid = to_regclass(%s)",
                (index,),
            ).fetchone()
            if state and state[0]:
                continue
            conn.execute("SET statement_timeout = 0")
            if state:
                conn.execute(sql.SQL("DROP INDEX CONCURRENTLY {}").format(sql.Identifier(index)))
            conn.execute(sql.SQL("CREATE INDEX CONCURRENTLY {} ON {} (id) WHERE {}")
                         .format(sql.Identifier(index), relation, _PENDING))


def fetch_campaign_rows(table: str, limit: int) -> list[CampaignRow]:
    """Keep the scientific JSON in PostgreSQL's representation through the POST."""
    settle = (sql.SQL("AND t.ts <= NOW() - interval '10 seconds'")
              if table == "campaign_detail" else sql.SQL(""))
    with open_db() as conn:
        rows = conn.execute(sql.SQL("""
            SELECT t.id, t.ts, COALESCE(t._rev, 1),
                   ((to_jsonb(t) - 'despooled') || jsonb_build_object(
                       '_rev', COALESCE(t._rev, 1),
                       'ts', to_char(t.ts AT TIME ZONE 'UTC', 'YYYY-MM-DD"T"HH24:MI:SS.US"Z"')
                   ))::text
            FROM {} AS t WHERE {} {}
            ORDER BY t.id LIMIT %s
        """).format(sql.Identifier(table), _PENDING, settle), (limit,)).fetchall()
    return [CampaignRow(*row) for row in rows]


def mark_campaign_rows(table: str, rows: list[CampaignRow]) -> None:
    """Acknowledge only the row version which the receiver actually stored."""
    with open_db() as conn:
        with conn.cursor() as cur:
            cur.executemany(sql.SQL("""
                UPDATE {} SET despooled = CURRENT_TIMESTAMP, _rev = %s
                WHERE id = %s AND ts = %s AND COALESCE(_rev, 1) = %s
            """).format(sql.Identifier(table)),
                            [(row.revision, row.id, row.ts, row.revision) for row in rows])
