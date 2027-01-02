"""Disposable CLOCKS interval checkpoints. TEMPEST detail remains authoritative.

The base contains up to a day of exact source tuples. A small cumulative
head advances independently of the live writer. Both are replaced in one
transaction on rollover. Never save a live window (it can contain held or
uncommitted samples), derived means, or firmware recovery state here.
"""

import base64
import hashlib
import json
import logging
import struct
import zlib

BASE = "CLOCKS_INTERVAL_BASE_V1"
HEAD = "CLOCKS_INTERVAL_HEAD_V1"
CUT = "CLOCKS_INTERVAL_CUT_V1"
PERIOD = 4.0
ROLL = 900

# detail ID, assigned UTC, PPS sequence, two interval ns, segment, archive UTC
_RECORD = struct.Struct("<7q")
_MISSING = -(1 << 63)


def _pack(rows, metadata):
    buf = bytearray(json.dumps(metadata, separators=(",", ":")).encode() + b"\n")
    for row in rows:
        buf.extend(_RECORD.pack(*(_MISSING if n is None else n for n in row)))
    data = zlib.compress(buf, 1)
    return dict(data=base64.b64encode(data).decode(), digest=hashlib.sha256(data).hexdigest())


def _unpack(image):
    data = base64.b64decode(image["data"], validate=True)
    if hashlib.sha256(data).hexdigest() != image["digest"]:
        raise ValueError("digest mismatch")
    header, records = zlib.decompress(data).split(b"\n", 1)
    rows = [tuple(None if n == _MISSING else n for n in record)
            for record in _RECORD.iter_unpack(records)]
    return rows, json.loads(header)


def begin(db):
    # A cold scan can take minutes. Publish a small upper bound first.
    # A merge at or below this ID must conflict with our snapshot or leave
    # a durable rewind. Newer writes cannot starve a slow initial scan.
    # open_db closes this dedicated session and releases the advisory lock.
    if not db.execute("SELECT pg_try_advisory_lock(hashtext(%s))", (HEAD,)).fetchone()[0]:
        raise RuntimeError("another CLOCKS interval refresh is running")
    through = db.execute("SELECT coalesce(max(id), 0) FROM campaign_detail").fetchone()[0]
    if not db.execute("""
        UPDATE config SET payload = jsonb_set(payload, '{through}', to_jsonb(%s::bigint))
        WHERE config_key = %s AND jsonb_typeof(payload->'through') = 'number'
          AND (NOT payload ? 'rewind' OR jsonb_typeof(payload->'rewind') = 'number')
        """, (through, CUT)).rowcount:
        clear(db)
        _write(db, CUT, dict(through=through))
    db.commit()
    db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ")
    return through


def _read(db, key):
    row = db.execute("SELECT payload FROM config WHERE config_key = %s", (key,)).fetchone()
    return row[0] if row else None


def _write(db, key, image):
    encoded = json.dumps(image, separators=(",", ":"))
    updated = db.execute("UPDATE config SET payload = %s::jsonb WHERE config_key = %s",
                         (encoded, key)).rowcount
    if not updated:
        db.execute("INSERT INTO config (config_key, payload) VALUES (%s, %s::jsonb)",
                   (key, encoded))


def clear(cur):
    cur.execute("DELETE FROM config WHERE config_key IN (%s, %s, %s)", (HEAD, BASE, CUT))


def rewind(cur, first_changed_id):
    """In the canonical mutation transaction, mark the oldest dirty ID.

    A repeatable-read refresh racing this change cannot overwrite it. The
    common case is a second copy of the most recent PPS.
    """
    cur.execute("""
        UPDATE config SET payload = jsonb_set(payload, '{rewind}',
            least(payload->'rewind', to_jsonb(%s::bigint)))
        WHERE config_key = %s AND payload->'through' >= to_jsonb(%s::bigint)
        """, (first_changed_id, CUT, first_changed_id))


def _base(db, digest):
    base = _read(db, BASE)
    if not base or base["digest"] != digest:
        raise ValueError("base and head disagree")
    return _unpack(base)[0]


def _load(db, since, policy, materialize, cut):
    head = _read(db, HEAD)
    if not head:
        return None
    tail, meta = _unpack(head)
    if since < meta["since"]:
        return None
    # A recovery can add exclusions. Remove those exact archive rows
    # locally. A relaxed policy needs a fresh scan to recover omitted rows.
    changed = meta["policy"] != policy
    if changed:
        old_cutoff, old_bounds = meta["policy"]
        cutoff, bounds = policy
        prior = set(zip(old_bounds[::2], old_bounds[1::2]))
        excluded = set(zip(bounds[::2], bounds[1::2]))
        if cutoff < old_cutoff or not prior.issubset(excluded):
            return None
    # Re-read the latest endpoint, including a possible same-ID strengthening.
    anchor = tail[-1] if tail else meta["last"]
    if not anchor:
        return None
    identity = db.execute("""
        SELECT sequence, floor(extract(epoch FROM ts))::bigint
        FROM campaign_detail WHERE id = %s AND campaign_type = 'TEMPEST'
        """, (anchor[0],)).fetchone()
    if identity != (anchor[2], anchor[-1]) or anchor[-1] < since:
        return None
    dirty = min(cut.get("rewind", anchor[0]), anchor[0])
    rebuild = changed or bool(meta["last"] and dirty <= meta["last"][0])
    base = _base(db, meta["base"]) if materialize or rebuild else None
    if changed:
        added = excluded - prior
        base = [row for row in base + tail if row[0] > cutoff
                and not any(lo < row[0] < hi for lo, hi in added)]
        tail = []
    return base, tail, meta, dirty, rebuild


def refresh(db, read_rows, since, cutoff, bounds, ceiling=None, *, materialize=True):
    """Called in a repeatable-read transaction by a single background owner.

    read_rows(after_id) applies the same SQL predicates for bootstrap and
    replay. A resurrection can read an older prefix without publishing that
    cut as the latest checkpoint.
    """
    cut = _read(db, CUT)
    if cut is None:
        raise RuntimeError("CLOCKS interval checkpoint retired during startup")
    policy = [cutoff, list(bounds)]
    try:
        cached = _load(db, since, policy, materialize, cut)
    except (KeyError, TypeError, ValueError, IndexError, zlib.error, struct.error) as exc:
        logging.warning("[clocks] ignoring damaged interval checkpoint: %s", exc)
        cached = None

    if cached is None:
        base, tail, meta, after, roll = [], [], {}, cutoff, True
    else:
        base, tail, meta, dirty, roll = cached
        if ceiling is not None and ceiling < dirty:
            logging.info("[clocks] interval replay through earlier source %d", ceiling)
            return [r for r in base + tail if r[-1] >= since and r[0] <= ceiling]
        after = max(cutoff, dirty - 1)
        if roll:
            base = [r for r in base if r[0] <= after]
        tail = [r for r in tail if r[0] <= after]

    new = read_rows(after)
    tail.extend(new)
    if materialize:
        logging.info("[clocks] interval %s: %d cached, %d archive rows",
                     "replay" if cached else "bootstrap", len(base) + len(tail) - len(new), len(new))
    if roll or len(tail) >= ROLL:
        if base is None:
            try:
                base = _base(db, meta["base"])
            except (KeyError, TypeError, ValueError, zlib.error, struct.error) as exc:
                logging.warning("[clocks] rebuilding damaged interval base: %s", exc)
                base, tail = [], read_rows(cutoff)
        rows = [r for r in base + tail if r[-1] >= since]
        if not rows:
            clear(db)
            return [] if materialize else None
        # Leave the mutable edge in HEAD so routine strengthening does
        # not cause an immediate second base write.
        base, tail = rows[:-4], rows[-4:]
        image = _pack(base, {})
        _write(db, BASE, image)
        meta = dict(base=image["digest"], policy=policy,
                    last=base[-1] if base else None)
    # A later tail read may have omitted rows outside its timestamp floor.
    # A backwards wall-clock jump must never resurrect just part of that day.
    meta["since"] = since
    _write(db, HEAD, _pack(tail, meta))
    # Always touch the cut. A concurrent rewind must roll back both images.
    _write(db, CUT, dict(through=cut["through"]))
    if materialize:
        return [r for r in base + tail if r[-1] >= since]
