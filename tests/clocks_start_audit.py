"""Compare TEMPEST STARTs against simulated STARTs on the same instrument.

zt clocks_start_audit --self-test
zt clocks_start_audit --hours 8
zt clocks_start_audit --run 10

Only --run sends commands, and only to Pi CLOCKS. Give it exclusive use of
campaign controls. One pair takes about 48 minutes. All output is plain text.
"""

from __future__ import annotations

import argparse
import fcntl
import math
import random
import signal
import sys
import time
from collections import Counter, defaultdict
from datetime import datetime, timedelta, timezone
from itertools import pairwise
from statistics import median
from typing import NamedTuple
from zoneinfo import ZoneInfo

PACIFIC = ZoneInfo("America/Los_Angeles")
NS = 1_000_000_000
WINDOW, PRE, RUN, AFTER = 600, 660, 720, 65
HORIZONS = (30, 60, 120, 300, 600)
LANES = ("ocxo1", "ocxo2")
STRIDE = 10
TOL = 1e-5


def emit(*args):
    print(*args, flush=True)


def query(sql, args=()):
    from zpnet.shared.db import open_db

    with open_db() as db:
        db.execute("SET TRANSACTION READ ONLY")
        db.execute("SET LOCAL TIME ZONE 'UTC'")
        return db.execute(sql, args).fetchall()


def active():
    rows = query("SELECT id,campaign FROM campaign_master WHERE campaign_type='TEMPEST' AND active")
    if len(rows) > 1:
        raise RuntimeError("Multiple active TEMPEST masters")
    return rows[0] if rows else None


def master(name):
    rows = query(
        """
      SELECT id, active, jsonb_build_object(
        'start_after_sequence', payload->'start_after_sequence',
        'stop_after_sequence', payload->'stop_after_sequence',
        'ppb_start_window', payload->'ppb_start_window',
        'ppb_bookend_window', payload->'ppb_bookend_window',
        'start_ppb', payload->'start_ppb', 'end_ppb', payload->'end_ppb',
        'latest_ppb', payload->'latest_ppb',
        'latest_public_count', payload->'latest_public_count',
        'end_public_count', payload->'end_public_count',
        'end_mean_at_utc', payload->'end_mean_at_utc',
        'flash_cut_from', payload->'flash_cut_from')
      FROM campaign_master WHERE campaign_type='TEMPEST' AND campaign=%s
    """,
        (name,),
    )
    return rows[0] if rows else None


def latest():
    rows = query("""SELECT id, COALESCE((payload->>'published_at_utc')::timestamptz,ts)
                    FROM campaign_detail WHERE campaign_type='TEMPEST'
                    ORDER BY id DESC LIMIT 1""")
    if not rows:
        raise RuntimeError("No TEMPEST history")
    return rows[0]


# Page IDs before decoding wide JSON. Never hold a DB transaction across a wait.
PAGE = """
SELECT d.id, COALESCE(p.published_at_utc,d.ts), d.sequence, d.campaign,
       p.campaign->>'public_count', p.campaign->'start_ppb', p.end_campaign,
       p.clocks#>>'{stats,reset_count}',
       p.clocks#>'{stats,rolling_ppb_checkpoint,current}',
       p.clocks#>'{stats,rolling_ppb_checkpoint,10_min}',
       p.clocks#>>'{stats,ocxo1,ppb_buckets,10_min}',
       p.clocks#>>'{stats,ocxo2,ppb_buckets,10_min}',
       p.clocks->'raw_cycles', p.clocks->'control',
       p.temperature_monitor->>'current_c', p.gnss->>'altitude_m',
       p.schema='CLOCKS_V4' AND p.holistic_restore_superseded IS NOT TRUE
         AND p.startup_lifetime_unclassified IS NOT TRUE
         AND p.restored_display_seed IS NOT TRUE
FROM (SELECT id,ts,sequence,campaign,payload FROM campaign_detail
      WHERE campaign_type='TEMPEST' AND id>%s AND id<=%s ORDER BY id DESC LIMIT 128) d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
    schema text, published_at_utc timestamptz, campaign jsonb, clocks jsonb,
    end_campaign text, temperature_monitor jsonb, gnss jsonb,
    holistic_restore_superseded boolean, startup_lifetime_unclassified boolean,
    restored_display_seed boolean)
ORDER BY d.id DESC
"""


def pair(obj):
    return tuple(float(obj[k]) for k in LANES)


def diff(x, y):
    return x[0] - y[0], x[1] - y[1]


def common(x):
    return (x[0] + x[1]) / 2


def split(x):
    return x[0] - x[1]


def same(x, y):
    return all(abs(a - b) <= TOL for a, b in zip(x, y))


def static_codes(ctrl):
    if (
        ctrl
        and ctrl.get("servo_mode") == "OFF"
        and ctrl.get("realization_mode") == "STATIC_ROUNDED"
        and ctrl.get("dither_operator_enabled") is False
    ):
        return tuple(int(ctrl[k]["hw_code"]) for k in LANES)


class Row(NamedTuple):
    id: int
    stamp: datetime
    seq: int
    name: str
    sec: int
    start: tuple
    stop: str
    reset: str
    codes: tuple
    update: int
    count: int
    live: tuple
    raw: tuple
    temp: float
    alt: float
    issue: str


def decode(data):
    (
        i,
        stamp,
        seq,
        name,
        sec,
        start,
        stop,
        epoch,
        cur,
        proof,
        one,
        two,
        raw,
        ctrl,
        temp,
        alt,
        retained,
    ) = data
    update = count = codes = live = cycles = baseline = None
    issue = ""
    try:
        if not retained or epoch is None or seq is None:
            raise ValueError("lineage")
        codes = static_codes(ctrl)
        if not codes:
            raise ValueError("drive")
        if name:
            baseline = pair(start)
        update, count = int(cur["rolling_sequence"]), int(cur["interval_count"])
        anchor = proof["anchor"]
        ref = int(cur["reference_ns"]) - int(anchor["reference_ns"])
        n = count - int(anchor["interval_count"])
        if (
            not proof["valid"]
            or not 0 < n <= WINDOW
            or int(proof["sample_count"]) != n
            or not n <= update - int(anchor["rolling_sequence"]) <= WINDOW
            or ref <= 0
        ):
            raise ValueError("partial-window")
        live = float(one), float(two)
        check = tuple(
            (int(cur[k + "_error_ns"]) - int(anchor[k + "_error_ns"])) * NS / ref for k in LANES
        )
        if not same(live, check):
            raise ValueError("proof-mismatch")
        lanes = [raw[k] for k in ("pps", "vclock", *LANES)]
        cycles = tuple(int(x["observed_cycles"]) for x in lanes)
        if any(x.get("snapshot_ok") is False for x in lanes) or not all(
            0 < x < 0xFFFFFFFF for x in cycles
        ):
            raise ValueError("raw")
    except (KeyError, ValueError, TypeError, AttributeError) as e:
        issue = (
            str(e)
            if str(e) in ("lineage", "drive", "partial-window", "proof-mismatch", "raw")
            else "missing-data"
        )
    return Row(
        i,
        stamp.astimezone(PACIFIC),
        seq,
        name,
        int(sec or 0),
        baseline,
        stop,
        epoch,
        codes,
        update,
        count,
        live,
        cycles,
        float(temp) if temp else None,
        float(alt) if alt else None,
        issue,
    )


def archive(start_id, end_id, since=None):
    rows = []
    while end_id > start_id:
        page = query(PAGE, (start_id, end_id))
        if not page:
            break
        rows.extend(map(decode, page))
        end_id = page[-1][0] - 1
        if len(page) < 128 or (since and rows[-1].stamp <= since):
            break
        if len(rows) % 4096 == 0:
            emit("  read", len(rows), "through", rows[-1].stamp.isoformat())
        time.sleep(0.05)
    return [r for r in reversed(rows) if since is None or r.stamp >= since]


def follows(a, b, step=1):
    return (
        not a.issue
        and not b.issue
        and a.reset == b.reset
        and a.codes == b.codes
        and b.seq - a.seq == b.update - a.update == b.count - a.count == step
        and 0 < (b.stamp - a.stamp).total_seconds() <= step + 1.5
    )


def idle(r):
    return not (r.name or r.stop or r.sec or r.issue)


def raw_rates(rows):
    """Direct count ratios on exactly the same seconds, physical PPS first."""
    p, v, a, b = map(sum, zip(*(r.raw for r in rows)))
    return tuple(tuple((ref - o) * NS / o for o in (a, b)) for ref in (p, v))


def jump(rows, k):
    # Exclude the boundary itself. Even a private START with no saved detail
    # can be compared using the final 30 earlier and first 30 public rows.
    before, after = raw_rates(rows[k - 30 : k]), raw_rates(rows[k + 1 : k + 31])
    return tuple(diff(x, y) for x, y in zip(after, before))


class Score(NamedTuple):
    delta: tuple
    pps: tuple
    vc: tuple


def score(rows, k, baseline):
    return Score(diff(rows[k + WINDOW].live, baseline), *jump(rows, k))


def controls(rows, cutoff=None):
    """Overlapping descriptive controls require an uninterrupted idle ten
    minutes on each side. The preceding baseline cannot include a real RUN.
    """
    span = 0
    for i, r in enumerate(rows):
        if not idle(r):
            span = 0
            continue
        span = span + 1 if span and follows(rows[i - 1], r) else 1
        if span >= 2 * WINDOW + 1 and (span - 1 - 2 * WINDOW) % STRIDE == 0:
            k = i - WINDOW
            if i + 1 < len(rows) and rows[i + 1].name:
                continue  # Last row could be the private boundary of a real START.
            if cutoff is None or rows[k].stamp >= cutoff:
                yield rows[k].codes, score(rows, k, rows[k].live)


def fmt(x):
    return "   --   " if x is None else f"{x:+8.3f}"


def line(label, x):
    return f"{label:22} {fmt(x[0])} {fmt(x[1])} {fmt(common(x))} {fmt(split(x))}"


def heading():
    return f"{'PPB':22}    OCXO1    OCXO2   COMMON    SPLIT"


def report_interval(rows, name, meta=None, mark=None):
    """Use the actual private START, RUN[k] and private STOP separately.
    An idle comparison only freezes an archived ten-minute reading in memory.
    """
    real = meta is not None
    if real:
        if (
            meta.get("ppb_start_window") != "10_min"
            or meta.get("ppb_bookend_window") != "10_min"
            or meta.get("flash_cut_from")
        ):
            raise ValueError("different start policy")
        first = next((i for i, r in enumerate(rows) if r.name == name and r.sec == 1), None)
        if first is None or first < 1:
            raise ValueError("no first public sample or prehistory")
        # Match CLOCKS._tempest_start_identity for a first public row.
        boundary = meta.get("start_after_sequence")
        s = int(boundary) if boundary is not None else rows[first].seq - 1
        start = pair(meta["start_ppb"])
        if rows[first].seq != s + 1:
            raise ValueError("start identity")
        if rows[first - 1].seq == s - 1:
            # No synthetic rate or cycle value for the private edge.
            rows = rows[:first] + [None] + rows[first:]
            first += 1
        k = first - 1
    else:
        k = next((i for i, r in enumerate(rows) if r.id == mark), -1)
        if k < 0 or not idle(rows[k]):
            raise ValueError("missing idle mark")
        start = rows[k].live
        s = rows[k].seq
    if k < WINDOW or len(rows) <= k + WINDOW:
        raise ValueError("need 600 earlier and 600 following seconds")
    if rows[k] and (not idle(rows[k]) or rows[k].seq != s or not same(rows[k].live, start)):
        raise ValueError("boundary label or START differs from archived bucket")
    prior = rows[k - WINDOW : k]
    future = rows[k + 1 : k + 1 + WINDOW]
    around = [r for r in rows[k - WINDOW : k + 1 + WINDOW] if r]
    if any(r.issue for r in around):
        raise ValueError(str(dict(Counter(r.issue for r in around if r.issue))))
    if not all(idle(r) for r in prior):
        raise ValueError("real activity in baseline")
    for a, b in pairwise(around):
        if not follows(a, b, 2 if rows[k] is None and b is future[0] else 1):
            raise ValueError(f"break or DAC change at {b.id}")
    for n, r in enumerate(future, 1):
        if real:
            if r.name != name or r.sec != n or not r.start or not same(start, r.start):
                raise ValueError(f"campaign identity or baseline at {n}")
        elif not idle(r):
            raise ValueError("activity in idle control")
    result = score(rows, k, start)
    emit(
        f"\n{name}  {'REAL' if real else 'IDLE'}  {future[0].stamp:%Y-%m-%d %H:%M:%S %Z} first second"
        f"  PPS0 {s}  DAC {future[0].codes}"
    )
    emit(heading())
    emit(line("START 10 min", start))
    for n in HORIZONS:
        emit(line(f"DELTA at {n}s", diff(future[n - 1].live, start)))
    pre = raw_rates(prior[-30:])[0]
    post = raw_rates(future[:30])[0]
    emit(line("PPS 60 to 31s before", raw_rates(prior[-60:-30])[0]))
    emit(line("PPS before 30s", pre))
    emit(line("PPS after 30s", post))
    emit(line("PPS 31 to 60s after", raw_rates(future[30:60])[0]))
    emit(line("PPS change", result.pps))
    emit(line("VCLOCK change", result.vc))
    pps, vc = raw_rates(future)
    emit(line("PPS rate 1..600", pps))
    emit(line("VCLOCK rate 1..600", vc))
    emit(line("Published 1..600", future[-1].live))
    emit(line("Published minus PPS", diff(future[-1].live, pps)))
    emit(
        f"  PI C {fmt(prior[-1].temp)} -> {fmt(future[-1].temp)}"
        f"   altitude m {fmt(prior[-1].alt)} -> {fmt(future[-1].alt)}"
        f"   max |VC-PPS| {max(abs(r.raw[1] - r.raw[0]) for r in around)} cycles"
    )
    if real:
        if meta.get("stop_after_sequence") is None:
            emit("  No producer STOP yet")
            return result
        last = int(meta["end_public_count"])
        end = pair(meta["end_ppb"])
        emit(line(f"END-START N={last}", diff(end, start)))
        j = k + last + 1
        if (
            last < WINDOW
            or j >= len(rows)
            or rows[j].stop != name
            or rows[j].seq != meta["stop_after_sequence"]
            or rows[j].issue
            or not same(rows[j].live, end)
        ):
            emit("  STOP detail unavailable or mismatched. No STOP comparison.")
            return result
    else:
        j = k + RUN + 1
    if j + 30 < len(rows):
        tail = rows[k + WINDOW : j + 31]
        continuous = all(follows(a, b) for a, b in pairwise(tail))
        correct = (
            all(r.name == name and r.sec == ix for ix, r in enumerate(rows[k + WINDOW : j], WINDOW))
            if real
            else all(idle(r) for r in rows[k + WINDOW : j + 1])
        )
        if continuous and correct and all(idle(r) for r in rows[j + 1 : j + 31]):
            emit(line("STOP PPS change" if real else "Idle end PPS change", jump(rows, j)[0]))
        else:
            emit("  Interrupted tail. No STOP comparison.")
    else:
        emit("  Fewer than 30 seconds after interval")
    return result


def describe(label, scores):
    if not scores:
        emit(label, "no qualifying intervals")
        return
    emit(f"{label}   N={len(scores)}  medians in PPB   [COMMON p05, p95]   downward")
    for key, title in zip(Score._fields, ("DELTA at 600s", "PPS change", "VCLOCK change")):
        values = [getattr(x, key) for x in scores]
        c = sorted(map(common, values))
        d = sorted(map(split, values))
        lo, hi = (c[round((len(c) - 1) * q)] for q in (0.05, 0.95))
        emit(
            f"{title:16} O1 {fmt(median(x[0] for x in values))}  O2 {fmt(median(x[1] for x in values))}"
            f"  split {fmt(median(d))}  common {fmt(median(c))} [{lo:+.3f}, {hi:+.3f}]"
            f"  {sum(x < 0 for x in c)}/{len(c)}"
        )


def historical(hours):
    top, stamp = latest()
    emit(f"Read only through TEMPEST detail {top}, {stamp.astimezone(PACIFIC).isoformat()}")
    cutoff = stamp - timedelta(hours=hours)
    rows = archive(0, top, cutoff - timedelta(seconds=WINDOW + 10))
    groups, runs = defaultdict(list), defaultdict(list)
    skipped = Counter()
    emit(
        f"{len(rows)} rows including lead-in. Row exclusions {dict(Counter(r.issue for r in rows if r.issue))}"
    )
    for codes, sample in controls(rows, cutoff):
        groups[codes].append(sample)
    names = dict.fromkeys(r.name for r in rows if r.name and r.sec == 1 and r.stamp >= cutoff)
    for name in names:
        entry = master(name)
        if not entry:
            skipped["no master"] += 1
            continue
        try:
            score_run = report_interval(rows, name, entry[2])
            codes = next(r.codes for r in rows if r.name == name and r.sec == 1)
            runs[codes].append(score_run)
        except (ValueError, TypeError, KeyError) as e:
            emit(f"  {name} unscored ({e})")
            skipped["incomplete or different setup"] += 1
    emit(f"\n{hours:g} hours. {len(names)} named campaigns seen. Exclusions {dict(skipped)}")
    emit(f"Overlapping simulated starts every {STRIDE}s are descriptive, not independent trials.")
    for codes in sorted(groups.keys() | runs.keys()):
        emit(f"\nServo OFF, static DAC {codes}")
        describe("Real starts", runs[codes])
        describe("Simulated starts", groups[codes])
        if groups[codes] and runs[codes]:
            for key in ("delta", "pps"):
                m = median(common(getattr(x, key)) for x in runs[codes])
                lower = sum(common(getattr(x, key)) <= m for x in groups[codes])
                emit(
                    f"  {key} common at or below real median {m:+.3f} in {lower}/{len(groups[codes])} simulated starts"
                )
    if not groups and not runs:
        emit("No full static, servo-off comparisons in this span.")


def rpc(command, args=None):
    from zpnet.processes.processes import send_command

    reply = send_command(
        machine="PI", subsystem="CLOCKS", command=command, args=args, retries=1, retry_delay_s=0.0
    )
    if reply.get("success") is not True:
        raise RuntimeError(f"CLOCKS.{command} failed {reply.get('message')}")
    return reply.get("payload") or {}


def drive():
    info = rpc("DAC_INFO")
    codes = static_codes(info)
    if not codes or any(info[k]["request_pending"] for k in LANES):
        raise RuntimeError("Need servo OFF, static DACs, dithering off and no pending writes")
    counts = tuple(
        tuple(info[k][key] for key in ("write_attempts", "write_successes", "write_failures"))
        for k in LANES
    )
    return codes, counts


def check_drive(original):
    current = drive()
    if current != original:
        raise RuntimeError(f"DAC codes or write counters changed {original} -> {current}")


def ready():
    info = rpc("REPORT")
    startup = info["startup"]
    if (
        info.get("campaign_state") != "IDLE"
        or info.get("campaign")
        or not startup["startup_control_ready"]
        or startup.get("waiting_for_first_fragment")
        or startup.get("flash_cut_waiting")
        or info["operational_state"]["state"] != "RUNNING"
        or (info.get("repair") or {}).get("active")
        or active() is not None
    ):
        raise RuntimeError(
            f"CLOCKS busy or not ready ({info.get('campaign') or 'check REPORT'}). No START sent."
        )


def fresh():
    ident, stamp = latest()
    if abs((datetime.now(timezone.utc) - stamp).total_seconds()) > 10:
        raise RuntimeError("No fresh TEMPEST detail in the past 10 seconds")
    return ident


cancelled = False


def cancel(signum, frame):
    # Defer through a lifecycle RPC. Inspect durable ownership before cleanup.
    global cancelled
    cancelled = True


def checkpoint():
    if cancelled:
        raise KeyboardInterrupt


def wait_for(seconds, expected, original):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        poll = min(until, time.monotonic() + 15)
        while True:
            checkpoint()
            left = poll - time.monotonic()
            if left <= 0:
                break
            time.sleep(min(left, 1))
        if active() != expected:
            raise RuntimeError("Campaign ownership changed")
        check_drive(original)
        fresh()


def cleanup_read(fn, *args):
    # Only reads can be retried. Avoid abandoning a label on a short DB outage.
    for attempt in range(4):
        try:
            return fn(*args)
        except Exception:
            if attempt == 3:
                raise
            time.sleep(2)


def close_owned(name, ident):
    # STOP in this service has no campaign parameter. Never retry a mutation.
    if cleanup_read(active) != (ident, name):
        raise RuntimeError(f"Ownership lost for {name}. STOP withheld.")
    problem = None
    try:
        rpc("STOP")
    except Exception as exc:  # noqa: BLE001 - verify STOP independently after any transport failure
        problem = str(exc)
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        row = cleanup_read(master, name)
        if row and row[0] == ident and not row[1]:
            meta = row[2]
            if all(
                meta.get(k) is not None
                for k in ("stop_after_sequence", "end_public_count", "end_ppb", "end_mean_at_utc")
            ):
                if problem:
                    emit(f"STOP confirmed from archive despite RPC error {problem}")
                return meta
        time.sleep(1)
    raise RuntimeError(f"STOP unconfirmed for {name}, check pc clocks report. {problem or ''}")


def record(name, original):
    owned = None
    try:
        try:
            result = rpc("START", {"campaign": name})
            if result.get("campaign") != name or result.get("flash_cut") is not False:
                raise RuntimeError(f"Unexpected START response for {name}")
            present = cleanup_read(active)
            if not present or present[1] != name:
                raise RuntimeError("Expected master missing after START")
            owned = present[0]
        except Exception as exc:
            # No mutation retry. Look for this previously unused label even
            # if the caller timed out before the server committed its START.
            for _ in range(180):
                present = cleanup_read(active)
                if present:
                    if present[1] == name:
                        owned = present[0]
                    break
                time.sleep(1)
            raise RuntimeError(
                f"START error for {name}. Check pc clocks report for late acceptance. {exc}"
            ) from exc
        deadline = time.monotonic() + 180
        count = 0
        while True:
            row = master(name)
            if not row or not row[1] or row[0] != owned:
                raise RuntimeError(f"Lost {name} during acquisition")
            checkpoint()
            n = int(row[2].get("latest_public_count") or 0)
            if n >= RUN:
                break
            if time.monotonic() >= deadline or n < count:
                raise RuntimeError(f"Campaign {name} stalled or reset after {count} samples")
            if n > count:
                deadline = time.monotonic() + 60
                if not count or n // 300 > count // 300:
                    emit(f"  {name} {n} public seconds")
                    if all(
                        (row[2].get(key) or {}).get(lane) is not None
                        for key in ("start_ppb", "latest_ppb")
                        for lane in LANES
                    ):
                        emit(heading())
                        emit(
                            line(
                                f"Live DELTA N={n}",
                                diff(pair(row[2]["latest_ppb"]), pair(row[2]["start_ppb"])),
                            )
                        )
                count = n
            wait_for(min(15, RUN - n), (owned, name), original)
    finally:
        if owned:
            meta = close_owned(name, owned)
            emit(
                f"  {name} STOP confirmed, N={meta['end_public_count']} sequence={meta['stop_after_sequence']}"
            )
    return meta


def slot(label, real, original):
    checkpoint()
    ready()
    check_drive(original)
    begin = fresh()
    emit(f"\n{datetime.now(PACIFIC):%H:%M:%S %Z} {label}  {PRE}s idle lead-in")
    wait_for(PRE, None, original)
    # Give the idle and real boundaries the same readiness checks and poll
    # cadence. Do the expensive history extraction after the STOP observation.
    ready()
    check_drive(original)
    if master(label):
        raise RuntimeError(f"Campaign name already used {label}")
    mark = fresh()
    emit(f"  {'START' if real else 'IDLE mark'} {label}  goal {RUN}s")
    if active() is not None:
        raise RuntimeError("Campaign appeared before boundary")
    checkpoint()
    if real:
        meta = record(label, original)
    else:
        meta = None
        until = time.monotonic() + RUN + 1
        while True:
            if master(label):
                raise RuntimeError("Unexpected campaign during idle slot")
            left = until - time.monotonic()
            if left <= 0:
                break
            wait_for(min(left, 15), None, original)
    wait_for(AFTER, None, original)
    end = fresh()
    rows = archive(begin, end)
    check_drive(original)
    if any(r.codes and r.codes != original[0] for r in rows):
        raise RuntimeError("Archived DAC changed during slot")
    idle_scores = [v for codes, v in controls(rows) if codes == original[0]]
    emit(
        f"  detail IDs ({begin},{end}]  static codes {original[0]}  writes unchanged  simulated N={len(idle_scores)}"
    )
    try:
        return report_interval(rows, label, meta, mark), idle_scores
    except (ValueError, KeyError, TypeError) as e:
        emit(f"  {label} UNSCORED ({e})")
        return None, idle_scores


def run(pairs):
    # Lock this installed script read-only. No lock file or stale PID.
    with open(__file__, "rb") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another start audit is running") from None
        ready()
        original = drive()
        seed = random.SystemRandom().getrandbits(32)
        rng = random.Random(seed)
        prefix = datetime.now(timezone.utc).strftime("CA%y%m%d%H%M%S") + f"{seed & 65535:04X}"
        order = [True, False] * (pairs // 2)
        if pairs % 2:
            order.append(bool(rng.getrandbits(1)))
        rng.shuffle(order)
        emit(f"Exclusive CLOCKS run {prefix}  seed {seed}  {pairs} pairs, about {pairs * 48} minutes")
        emit(f"Static DAC {original[0]}, attempts/successes/failures {original[1]}")
        emit("Order", " ".join("real/idle" if x else "idle/real" for x in order))
        paired, simulations = [], []
        trials = {True: [], False: []}
        try:
            for number, real_first in enumerate(order, 1):
                legs = {}
                for real in (real_first, not real_first):
                    label = f"{prefix}{number:03d}" + ("" if real else "Idle")
                    legs[real], extra = slot(label, real, original)
                    simulations.extend(extra)
                    checkpoint()
                if None in legs.values():
                    emit(f"Pair {number} incomplete, excluded from paired summary")
                    continue
                contrast = Score(*(diff(x, y) for x, y in zip(legs[True], legs[False])))
                for real, leg in legs.items():
                    trials[real].append(leg)
                paired.append(contrast)
                emit(f"\nPair {number} REAL minus IDLE")
                emit(heading())
                emit(line("DELTA at 600s", contrast.delta))
                emit(line("PPS change", contrast.pps))
                describe("Paired differences so far", paired)
        finally:
            emit(f"\n{prefix}  complete comparisons {len(paired)}/{pairs}")
            describe("Real starts in complete pairs", trials[True])
            describe("Idle marks in complete pairs", trials[False])
            describe("Real minus idle", paired)
            describe(f"Overlapping idle starts, {STRIDE}s spacing (descriptive only)", simulations)
        if not paired:
            raise RuntimeError("No complete pairs")
        emit("Audit finished. No further START commands.")


def self_test():
    # Both oscillators slow by 4 ppb. The published ten-minute DELTA ramps
    # down for ten minutes while the incoming raw rate is already flat.
    import contextlib
    import io
    from types import SimpleNamespace
    from unittest.mock import patch

    epoch = datetime(2027, 1, 1, tzinfo=timezone.utc)

    def sample(s):
        rate = -4 * max(0, min(s, 600)) / 600
        return Row(
            1000 + s,
            epoch + timedelta(seconds=s),
            5000 + s,
            None,
            0,
            None,
            None,
            "1",
            (12, 23),
            2000 + s,
            1999 + s,
            (rate, rate),
            (500000000, 500000000, 500000000 + 2 * (s > 0), 500000000 + 2 * (s > 0)),
            31.0,
            10.0,
            "",
        )

    rows = [sample(s) for s in range(-660, 790)]
    assert len(list(controls(rows))) == 25
    assert len(list(controls(rows[:1200]))) == 0
    for change in (
        {"stop": "Other"},
        {"reset": "2"},
        {"codes": (7, 8)},
        {"issue": "partial-window"},
        {"seq": 2000},
        {"name": "Other"},
    ):
        broken = rows.copy()
        broken[600] = broken[600]._replace(**change)
        assert not list(controls(broken))
    k = 660
    actual = rows.copy()
    for n in range(1, 721):
        actual[k + n] = actual[k + n]._replace(name="Test", sec=n, start=(0, 0))
    actual[k + 721] = actual[k + 721]._replace(stop="Test")
    meta = {
        "start_ppb": dict.fromkeys(LANES, 0.0),
        "end_ppb": dict.fromkeys(LANES, -4.0),
        "start_after_sequence": 5000,
        "stop_after_sequence": 5721,
        "end_public_count": 720,
        "ppb_start_window": "10_min",
        "ppb_bookend_window": "10_min",
    }
    assert not list(controls(actual))
    output = io.StringIO()
    with contextlib.redirect_stdout(output):
        a = report_interval(actual, "Test", meta)
        b = report_interval(rows, "Idle", mark=1000)
        c = report_interval(actual[:k] + actual[k + 1 :], "Test", meta)
        d = report_interval(actual, "Test", dict(meta, start_after_sequence=None))
        assert a == b == c == d and a.delta == (-4, -4)
        assert same(a.pps, (-4, -4)) and split(a.vc) == 0.0
        assert "STOP PPS change" in output.getvalue()
        # A delayed VCLOCK capture must not appear in the physical PPS ratio.
        shifted = rows.copy()
        edge = shifted[k + 30]
        p, v, o1, o2 = edge.raw
        shifted[k + 30] = edge._replace(raw=(p, v + 90, o1, o2))
        pps, vc = jump(shifted, k)
        assert pps == a.pps and same(vc, (2.0, 2.0))
        damaged = actual.copy()
        damaged[k + 4] = damaged[k + 4]._replace(start=(1, 2))
        try:
            report_interval(damaged, "Test", meta)
        except ValueError:
            pass
        else:
            raise AssertionError("changed baseline scored")
    endpoint = {
        "rolling_sequence": 1000,
        "interval_count": 999,
        "reference_ns": 999 * NS,
        "ocxo1_error_ns": 19,
        "ocxo2_error_ns": 3,
    }
    end = dict(
        endpoint,
        rolling_sequence=1600,
        interval_count=1599,
        reference_ns=1599 * NS,
        ocxo1_error_ns=-2381,
        ocxo2_error_ns=-2397,
    )
    proof = {"anchor": endpoint, "valid": True, "sample_count": 600}
    ctrl = {
        "servo_mode": "OFF",
        "realization_mode": "STATIC_ROUNDED",
        "dither_operator_enabled": False,
        "ocxo1": {"hw_code": 12},
        "ocxo2": {"hw_code": 23},
    }
    lanes = {key: {"observed_cycles": 600000000} for key in ("pps", "vclock", *LANES)}
    record = [
        1,
        epoch,
        5,
        None,
        None,
        None,
        None,
        "1",
        end,
        proof,
        -4.0,
        -4.0,
        lanes,
        ctrl,
        None,
        None,
        True,
    ]
    assert not decode(record).issue
    record[10] = -3.0
    assert decode(record).issue == "proof-mismatch"
    record[13] = dict(ctrl, dither_operator_enabled=True)
    assert decode(record).issue == "drive"
    module = sys.modules[__name__]
    with (
        patch.object(module, "active", return_value=(3, "Elsewhere")),
        patch.object(module, "rpc") as calls,
    ):
        try:
            close_owned("Test", 1)
        except RuntimeError:
            pass
        else:
            raise AssertionError("foreign STOP")
        calls.assert_not_called()
    fake = SimpleNamespace(monotonic=lambda: 0, sleep=lambda s: None)
    with (
        patch.object(module, "active", return_value=(1, "Test")),
        patch.object(
            module, "master", side_effect=[(1, False, {}), (1, False, dict(meta, end_mean_at_utc="T"))]
        ),
        patch.object(module, "time", fake),
        patch.object(module, "rpc") as calls,
    ):
        assert close_owned("Test", 1)["end_public_count"] == 720
        calls.assert_called_once_with("STOP")
    emit("clocks_start_audit self-test passed")


def main():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--self-test", action="store_true", help="offline checks only")
    mode.add_argument(
        "--hours", type=float, help="read-only comparison ending at the latest archive row"
    )
    mode.add_argument(
        "--run", type=int, metavar="PAIRS", help="issue real START/STOP, one campaign per pair"
    )
    args = p.parse_args()
    if args.self_test:
        return self_test()
    if args.hours is not None and (not math.isfinite(args.hours) or args.hours <= 0):
        p.error("choose a positive history span")
    if args.run is not None and args.run < 1:
        p.error("choose a positive pair count")
    emit("TEMPEST start audit. Pacific time. PPB. Common=(O1+O2)/2, split=O1-O2.")
    emit("DELTA = 10-minute rate minus START. Raw change = next 30s minus prior 30s, boundary excluded.")
    try:
        if args.hours is not None:
            return historical(args.hours)
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, cancel)
        run(args.run)
    except KeyboardInterrupt:
        emit("Interrupted. No further STARTs.")
        return 130
    except Exception as exc:  # noqa: BLE001 - send run failures to the same stdout transcript
        emit(f"Audit halted. {type(exc).__name__} {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
