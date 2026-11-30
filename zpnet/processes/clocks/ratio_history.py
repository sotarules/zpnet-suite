"""Upgrade TEMPEST campaign bookends using recorded physical RATIO counts."""

from psycopg.rows import dict_row
from psycopg.types.json import Jsonb

from zpnet.shared.display_format import ocxo_tau


def _with_tau(ratio):
    if "ocxo1_tau" in ratio and "ocxo2_tau" in ratio:
        return ratio
    return {**ratio, "ocxo1_tau": ocxo_tau(ratio, "ocxo1"),
            "ocxo2_tau": ocxo_tau(ratio, "ocxo2")}


def _detail_ratio(cur, name, ratio_era):
    # A legacy campaign can have millions of pre-RATIO observations. Probe its
    # terminal observation by (campaign_type, campaign, id). Once a RATIO-era
    # run is identified, a missing master can also recover across a bare tail.
    query = """
        SELECT CASE WHEN payload->>'schema' = 'CLOCKS_V4'
                    THEN payload #> '{campaign,ratio}' END AS ratio
        FROM campaign_detail
        WHERE campaign_type = 'TEMPEST' AND campaign = %s
          AND NOT (payload @> '{"holistic_restore_superseded":true}')
          AND NOT (payload @> '{"startup_lifetime_unclassified":true}')
        """
    if not ratio_era:
        cur.execute(query + " ORDER BY id DESC LIMIT 1", (name,))
        tail = cur.fetchone()
        if not tail or tail["ratio"] is None:
            return None
    # A replay may have been inserted after the last physical interval.
    cur.execute(query + """
        AND payload->>'schema' = 'CLOCKS_V4' AND payload #>> '{campaign,ratio,n}' IS NOT NULL
        ORDER BY (payload #>> '{campaign,ratio,n}')::bigint DESC, id DESC LIMIT 1
        """, (name,))
    row = cur.fetchone()
    return row["ratio"] if row else None


def backfill_ratio_bookends(conn):
    """Complete historical master records before the live CLOCKS worker starts."""
    with conn.cursor(row_factory=dict_row) as cur:
        cur.execute("""
            SELECT 1 FROM campaign_master
            WHERE campaign_type = 'TEMPEST' AND NOT (payload ? 'start_failed_at')
              AND ((NOT active AND NOT (payload ? 'end_ratio'))
                OR (NOT (payload ? 'start_ratio') AND (active OR payload ? 'start_ratio_ppb'
                    OR payload #>> '{ratio,n}' IS NOT NULL OR payload #>> '{end_ratio,n}' IS NOT NULL))
                OR (NOT active AND (payload #>> '{ratio,n}' IS NULL) <>
                                   (payload #>> '{end_ratio,n}' IS NULL))
                OR EXISTS (SELECT 1 FROM (VALUES (payload->'ratio'), (payload->'start_ratio'),
                                                 (payload->'end_ratio')) AS bookend(value)
                           WHERE value ? 'n' AND NOT (value ?& ARRAY['ocxo1_tau','ocxo2_tau'])))
            LIMIT 1
        """)
        if cur.fetchone() is None:
            return
        cur.execute("""
            SELECT id, campaign, active, payload->'ratio' AS ratio,
                   payload ? 'end_ratio' AS has_end, payload->'end_ratio' AS end_ratio,
                   payload ? 'start_ratio' AS has_start, payload->'start_ratio' AS start_ratio,
                   payload ? 'start_ratio_ppb' AS has_start_ppb,
                   payload ? 'start_ratio_source_id' AS bound,
                   (payload->>'start_ratio_source_id')::bigint AS source_id,
                   COALESCE(payload->>'start_ratio_campaign',
                            payload->>'flash_cut_from') AS source_name
            FROM campaign_master
            WHERE campaign_type = 'TEMPEST' AND NOT (payload ? 'start_failed_at')
            ORDER BY id FOR UPDATE
        """)
        masters = cur.fetchall()
        previous = None
        sources = {}
        ratio_era = False
        for row in masters:
            changes = {}
            name = row["campaign"]
            ratio_era = ratio_era or row["has_start_ppb"]
            own = row["end_ratio"] if row["end_ratio"] is not None else row["ratio"]
            if own is None and not row["has_end"] and not (row["active"] and row["has_start"]):
                own = _detail_ratio(cur, name, ratio_era)
            if own is not None:
                ratio_era = True
                own = _with_tau(own)
                if row["ratio"] != own:
                    changes["ratio"] = own
            if not row["active"] and (not row["has_end"] or row["end_ratio"] != own):
                changes["end_ratio"] = own

            if row["start_ratio"] is not None:
                start = _with_tau(row["start_ratio"])
                if start != row["start_ratio"]:
                    changes["start_ratio"] = start
            elif not row["has_start"] and (own is not None or row["has_start_ppb"]
                                           or (row["active"] and ratio_era)):
                # A recorded source ID (including explicit null) wins over any
                # inference from the surviving archive. A deleted/reused name
                # must not silently bind a different predecessor.
                if row["bound"]:
                    source = sources.get(row["source_id"])
                else:
                    source = previous
                    if row["source_name"] and (source is None or source[1] != row["source_name"]):
                        source = None
                    changes["start_ratio_source_id"] = source[0] if source else None
                    changes["start_ratio_campaign"] = source[1] if source else row["source_name"]
                start = source[2] if source else None
                changes["start_ratio"] = start
                if start is not None:
                    changes["start_ratio_ppb"] = (
                        {lane: start[lane + "_ppb"] for lane in ("ocxo1", "ocxo2")}
                        if start["n"] else None)
                elif not row["has_start_ppb"]:
                    changes["start_ratio_ppb"] = None

            if changes:
                cur.execute("UPDATE campaign_master SET payload = payload || %s WHERE id = %s",
                            (Jsonb(changes), row["id"]))
            if not row["active"]:
                previous = (row["id"], name, own)
                sources[row["id"]] = previous
