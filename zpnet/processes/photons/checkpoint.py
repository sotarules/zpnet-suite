"""PHOTONS-only, single-transaction recovery storage.

PHOTONS_RECOVERY is the authority. A full write also replaces the immutable
PHOTONS_RECOVERY_BASE. Between full writes the head carries ONE cumulative
increment against that base. No previous increment, detail scan, floating-point
replay, device commands or mutable process state are needed on restart.
"""
import json


HEAD = "PHOTONS_RECOVERY"
BASE = "PHOTONS_RECOVERY_BASE"
FORMAT = "PHOTONS_CHECKPOINT_10S_V1"
INTERVAL = 10
CONTROL = ("restore_operation", "last_restore")
READINESS = ("schema", "valid", "recoverable")

# These ordered windows retain a suffix of the previous window and append
# zero or more new endpoints. All other fields, including the slot maps with
# holes, open minute, Welfords, canonical observation and proof, are literal.
RINGS = {
    None: ("second_history", "minute_history"),
    "temperature_rolling": ("seconds", "minutes"),
    "lap_scatter": ("seconds", "minutes"),
}


def _cursor(saved):
    row = saved["canonical"]
    instrument = row["photons"]
    stats = instrument["stats"]
    campaign = row.get("campaign") or {}
    return {
        "detail": saved["durable_source_detail_id"],
        "sequence": row["sequence"],
        "update": stats["update_count"],
        "epoch": [stats["reset_count"], stats.get("acquisition_id"),
                  (instrument.get("recovery") or {}).get("generation"),
                  campaign.get("campaign_id"), campaign.get("campaign"),
                  campaign.get("final")],
    }


def _advance(before, after, steps):
    return (before["epoch"] == after["epoch"] and after["detail"] > before["detail"]
            and after["sequence"] == before["sequence"] + steps
            and after["update"] == before["update"] + steps)


def _splice(old, new):
    # Never infer equality from an endpoint number. For a replaced history
    # (e.g. a producer repaired a hole), keep the entire replacement literally.
    if old and new:
        try:
            start = old.index(new[0])
        except ValueError:
            pass
        else:
            retained = len(old) - start
            if retained <= len(new) and old[start:] == new[:retained]:
                return {"keep": retained, "append": new[retained:]}
    return {"keep": 0, "append": new}


def _windows(base, current, *, restore):
    """Copy just the changed paths. Detached queue snapshots stay immutable."""
    result = dict(current)
    for section, names in RINGS.items():
        if section is None:
            prior, target = base, result
        else:
            if current.get(section) is None:
                continue
            prior = base.get(section) or {}
            target = result[section] = dict(current[section])
        for name in names:
            if name not in target:
                continue
            old = prior.get(name, [])
            if restore:
                change = target[name]
                keep = change["keep"]
                if not 0 <= keep <= len(old):
                    raise ValueError("PHOTONS retained window exceeds its base")
                target[name] = old[len(old) - keep:] + change["append"]
            else:
                target[name] = _splice(old, target[name])
    return result


# Hash the actual jsonb representation, including any PostgreSQL numeric
# normalization. Do not compare Python spellings of floats or object key order.
_HASH = "encode(sha256(convert_to({}::text, 'UTF8')), 'hex')"
_SEALED = "doc || jsonb_build_object('checkpoint_hash', " + _HASH.format("doc") + ")"
_VERIFY = _HASH.format("(payload - 'checkpoint_hash')")


def _replace(cur, key, body):
    text = json.dumps(body, separators=(",", ":"), allow_nan=False)
    cur.execute(f"""
        UPDATE config SET payload = {_SEALED}
        FROM (SELECT %s::jsonb AS doc) s WHERE config_key = %s
        RETURNING payload ->> 'checkpoint_hash' AS digest
    """, (text, key))
    if not cur.rowcount:
        cur.execute(f"""
            INSERT INTO config (config_key, payload)
            SELECT %s, {_SEALED} FROM (SELECT %s::jsonb AS doc) s
            RETURNING payload ->> 'checkpoint_hash' AS digest
        """, (key, text))
    return cur.fetchone()["digest"]


def _checked(row):
    doc = row["payload"]
    if doc.pop("checkpoint_hash", None) != row["digest"]:
        raise ValueError("PHOTONS checkpoint digest mismatch")
    return doc


def _base(row, head):
    if row is None or row["digest"] != head["base_hash"]:
        raise ValueError("Missing or mismatched PHOTONS checkpoint base")
    return _checked(row)


def _head(row):
    doc = row["payload"]
    if "checkpoint_format" not in doc:
        if "checkpoint_span" in doc or "checkpoint_hash" in doc:
            raise ValueError("Missing PHOTONS checkpoint format")
        return doc  # Installed literal singleton, before migration.
    if doc["checkpoint_format"] != FORMAT or not 0 <= doc["checkpoint_span"] < INTERVAL:
        raise ValueError("Unknown PHOTONS checkpoint format or span")
    return _checked(row)


def read(cur, *, lock=False):
    if lock:
        # Wait for any previous commit BEFORE choosing a snapshot of both rows.
        cur.execute("SELECT 1 FROM config WHERE config_key = %s FOR UPDATE", (HEAD,))
    cur.execute(f"""
        SELECT config_key, payload, {_VERIFY} AS digest
        FROM config WHERE config_key IN (%s, %s)
    """, (HEAD, BASE))
    rows = {row["config_key"]: row for row in cur.fetchall()}
    if HEAD not in rows:
        return None  # Shared TRUNCATE may have retired just the authority.
    head = _head(rows[HEAD])
    if "checkpoint_format" not in head:
        return head
    anchor = _base(rows.get(BASE), head)
    span = head["checkpoint_span"]
    if span:
        saved = _windows(anchor, head["increment"], restore=True)
        if not _advance(_cursor(anchor), _cursor(saved), span):
            raise ValueError("PHOTONS increment crosses a recovery boundary")
    else:
        saved = anchor
    if (head["cursor"] != _cursor(saved) or
            any(head.get(k) != saved.get(k) for k in (*READINESS, *CONTROL))):
        raise ValueError("PHOTONS recovery head disagrees with its observation")
    return saved


def materialize_legacy(cur):
    """Offline downgrade with PHOTONS stopped. Keep the latest committed owner."""
    saved = read(cur, lock=True)
    if saved is None:
        return
    cur.execute("""UPDATE config SET payload = %s::jsonb
                   WHERE config_key = %s AND payload ? 'checkpoint_format'""",
                (json.dumps(saved, separators=(",", ":"), allow_nan=False), HEAD))
    if cur.rowcount:
        cur.execute("DELETE FROM config WHERE config_key = %s", (BASE,))


def lock_head(cur):
    # The writer only needs the cursor and operation journal. Take the same
    # lock as begin_restore/acknowledge_restore before touching either row.
    cur.execute(f"""
        SELECT payload - 'increment' AS payload, {_VERIFY} AS digest,
               (SELECT xmin::text FROM config WHERE config_key = %s) AS base_version
        FROM config WHERE config_key = %s FOR UPDATE
    """, (BASE, HEAD))
    row = cur.fetchone()
    if row is None:
        return None
    head = _head(row)
    # Never persist xmin. A rewritten or removed base must invalidate the
    # cache even when an operator left the old head in place.
    head["base_version"] = row["base_version"]
    return head


class Writer:
    def __init__(self):
        # Read-through cache of one immutable committed base. The locked DB
        # head alone selects it and determines cadence, even after a rollback.
        self._cached = (None, None)

    def put(self, cur, saved, previous=None):
        if "canonical" not in saved:
            # The historical migration bridge binds its owner on load_source.
            text = json.dumps(saved, separators=(",", ":"), allow_nan=False)
            cur.execute("UPDATE config SET payload = %s::jsonb WHERE config_key = %s",
                        (text, HEAD))
            if not cur.rowcount:
                cur.execute("INSERT INTO config (config_key, payload) VALUES (%s, %s::jsonb)",
                            (HEAD, text))
            return

        cursor = _cursor(saved)
        head = {k: saved[k] for k in (*READINESS, *CONTROL) if k in saved}
        head.update(checkpoint_format=FORMAT, cursor=cursor)
        # Only normal consecutive 1 Hz observations can extend a base. Any
        # control write, proof transition, discontinuity or new epoch seals it.
        if (previous and previous.get("checkpoint_format") == FORMAT
                and previous["checkpoint_span"] + 1 < INTERVAL
                and _advance(previous["cursor"], cursor, 1)
                and all(previous.get(k) == saved.get(k) for k in CONTROL)):
            digest = previous["base_hash"]
            token = digest, previous["base_version"]
            cached, anchor = self._cached
            if cached != token or token[1] is None:
                cur.execute(f"SELECT payload, {_VERIFY} AS digest FROM config WHERE config_key = %s",
                            (BASE,))
                anchor = _base(cur.fetchone(), previous)
                self._cached = token, anchor
            span = previous["checkpoint_span"] + 1
            if not _advance(_cursor(anchor), cursor, span):
                raise ValueError("PHOTONS increment is not descended from its base")
            head.update(checkpoint_span=span, base_hash=digest,
                        increment=_windows(anchor, saved, restore=False))
        else:
            head.update(checkpoint_span=0, base_hash=_replace(cur, BASE, saved))
        _replace(cur, HEAD, head)
