"""Last measured OCXO windows for displays waiting for a fresh CLOCKS feed."""

import logging
from threading import Lock
from time import monotonic

from zpnet.shared.db import open_db


_lock = Lock()
_next_read = 0.0
_last = {}


def last_ocxo_windows():
    global _last, _next_read
    with _lock:
        if monotonic() < _next_read:
            return _last
        try:
            with open_db() as conn:
                row = conn.execute("""
                    SELECT d.payload #> '{clocks,ocxo_mean_ns}',
                           d.payload #> '{clocks,ocxo_last_measured}',
                           d.payload->>'published_at_utc'
                    FROM config c JOIN campaign_detail d
                      ON d.id = (c.payload->>'durable_source_detail_id')::bigint
                    WHERE c.config_key = 'CLOCKS_RECOVERY'
                      AND d.campaign_type = 'TEMPEST'
                      AND d.payload->>'schema' = 'CLOCKS_V4'
                      AND NOT (d.payload @> '{"holistic_restore_superseded":true}')
                      AND NOT (d.payload @> '{"startup_lifetime_unclassified":true}')
                      AND NOT EXISTS (SELECT FROM config marker
                          WHERE marker.config_key = 'CLOCKS_ALPHA_LINEAGE_CUTOFF'
                            AND d.id <= (marker.payload->>'cutoff_detail_id')::bigint)
                      AND NOT EXISTS (SELECT FROM config marker,
                          jsonb_array_elements(marker.payload->'ranges') r
                          WHERE marker.config_key = 'CLOCKS_RESTORE_SUPERSEDED_RANGES'
                            AND d.id > (r->>'source_detail_id')::bigint
                            AND d.id < (r->>'first_recovered_detail_id')::bigint)
                """).fetchone()
            _last = dict(row[1] or {}) if row else {}
            if row:
                for key, values in (row[0] or {}).items():
                    _last[key] = {**_last.get(key, {}), **values, "at": row[2]}
        except Exception:
            logging.exception("Reading last measured OCXO windows")
        _next_read = monotonic() + 5
        return _last
