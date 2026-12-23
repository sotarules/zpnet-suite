#!/usr/bin/env python3
"""Read-only comparison of OCXO measurements before a TEMPEST campaign.

    zt clocks_ocxo_witness Lorentz3 --focus 17:12:30
    zt clocks_ocxo_witness Lorentz3 --at 17:12:30 17:18:58 18:20:38

Each comparison uses the same OCXO intervals on both paths. Only the
reference changes. The physical PPS and VCLOCK paths can share a GNSS source.
"""
import argparse
from collections import deque
from datetime import datetime, timedelta
from itertools import groupby
from typing import NamedTuple
from zoneinfo import ZoneInfo

PACIFIC = ZoneInfo("America/Los_Angeles")

# Locate the first named detail without reading all the public campaign JSON.
START = """
SELECT COALESCE(payload->>'start_mean_at_utc', payload->>'started_at')::timestamptz,
       (SELECT id FROM campaign_detail
         WHERE campaign_type = 'TEMPEST' AND campaign = %s ORDER BY id LIMIT 1)
FROM campaign_master WHERE campaign_type = 'TEMPEST' AND campaign = %s
"""
PRE = """
SELECT COALESCE(p.published_at_utc, d.ts), d.sequence, p.clocks#>>'{stats,reset_count}',
       p.clocks#>>'{stats,ocxo1,ppb_buckets,60_sec}',
       p.clocks#>>'{stats,ocxo2,ppb_buckets,60_sec}',
       p.clocks#>>'{raw_cycles,pps,observed_cycles}',
       p.clocks#>>'{raw_cycles,vclock,observed_cycles}',
       p.clocks#>>'{raw_cycles,ocxo1,observed_cycles}',
       p.clocks#>>'{raw_cycles,ocxo2,observed_cycles}',
       p.clocks#>>'{raw_cycles,vclock,service,offset_ticks}',
       p.gnss#>>'{clock,drift_ppb}', p.gnss#>>'{discipline,pps_timing_error_ns}',
       p.temperature_monitor->>'current_c',
       COALESCE(p.power#>'{i2c-2,0x44}', p.environment->'ocxo1_power'),
       COALESCE(p.power#>'{i2c-2,0x41}', p.environment->'ocxo2_power'),
       p.clocks#>>'{raw_cycles,pps,snapshot_ok}',
       p.clocks#>>'{raw_cycles,vclock,snapshot_ok}',
       p.clocks#>>'{raw_cycles,ocxo1,snapshot_ok}',
       p.clocks#>>'{raw_cycles,ocxo2,snapshot_ok}',
       p.power#>'{i2c-1,0x44}', p.power#>'{i2c-1,0x41}',
       p.clocks#>>'{stats,update_count}',
       p.clocks#>'{stats,rolling_ppb_checkpoint,current}'
FROM (
    SELECT id, ts, sequence, payload FROM campaign_detail
    WHERE campaign_type = 'TEMPEST' AND id < %s ORDER BY id DESC LIMIT %s
) d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
    schema text, published_at_utc timestamptz, clocks jsonb, gnss jsonb,
    temperature_monitor jsonb, environment jsonb, power jsonb,
    holistic_restore_superseded boolean,
    startup_lifetime_unclassified boolean)
WHERE p.schema = 'CLOCKS_V4'
  AND p.holistic_restore_superseded IS NOT TRUE
  AND p.startup_lifetime_unclassified IS NOT TRUE
"""


class Sample(NamedTuple):
    stamp: datetime
    seq: int
    reset: str
    fw1: float
    fw2: float
    cycles: tuple
    ticks: int
    drift: float
    error: float
    pi: float
    v1: float
    v2: float
    w1: float
    w2: float
    battery: float
    rail5: float
    updates: int
    endpoint: dict


def reading(rail, field):
    # SYSTEM retains last-good numbers on a failed read.
    if not rail or rail.get("stale") or rail.get("read_ok") is False:
        return None
    return rail.get(field)


def decode(record):
    (stamp, seq, reset, f1, f2, p, v, a, b, ticks, drift, error, pi, o1, o2,
     *flags, battery, rail5, updates, endpoint) = record
    cycles = tuple(int(n) if n and ok != "false" and 0 < int(n) < 0xffffffff else None
                   for n, ok in zip((p, v, a, b), flags))

    def number(x):
        return float(x) if x is not None else None

    return Sample(stamp, seq, reset, number(f1), number(f2), cycles,
                  int(ticks) if ticks is not None else None, number(drift), number(error),
                  number(pi), reading(o1, "volts"), reading(o2, "volts"),
                  reading(o1, "watts"), reading(o2, "watts"),
                  reading(battery, "volts"), reading(rail5, "volts"),
                  int(updates) if updates is not None else None,
                  endpoint or {})


def history(name, minutes):
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        db.execute("SET LOCAL TIME ZONE 'UTC'")
        key = db.execute(START, (name, name)).fetchone()
        if not key or None in key:
            raise ValueError(f"No dated TEMPEST start with details for {name!r}")
        start, first = key
        cutoff = start - timedelta(minutes=minutes)
        # Include a minute of warm-up and a margin for late/recovered rows.
        with db.cursor(name="ocxo_pre") as cur:
            cur.itersize = 250
            cur.execute(PRE, (first, minutes * 60 + 180))
            rows = [decode(r) for r in cur if cutoff - timedelta(seconds=60) <= r[0] < start]
    rows.sort(key=lambda r: r.stamp)
    return start, cutoff, rows


def estimate(window, size=60):
    if len(window) < size:
        return (None,) * 4
    p, v, a, b = map(sum, zip(*window))
    return tuple((ref - osc) * 1e9 / osc for ref in (v, p) for osc in (a, b))


def fmt(x, width, digits):
    return '--'.rjust(width) if x is None else f'{x:+{width}.{digits}f}'


def interruption(prev, r):
    dt = (r.stamp - prev.stamp).total_seconds()
    if r.seq == prev.seq + 1 and r.reset == prev.reset and 0 <= dt <= 2.5:
        return None

    def change(a, b):
        return "--" if None in (a, b) or prev.reset != r.reset else f"{int(b)-int(a):+d}"

    def delta(key):
        return change(prev.endpoint.get(key), r.endpoint.get(key))

    return (f"{r.stamp.astimezone(PACIFIC):%H:%M:%S} seq {prev.seq}->{r.seq} "
            f"reset {prev.reset}->{r.reset} dt {dt:.3f}s "
            f"updates {change(prev.updates, r.updates)} "
            f"ref_ns {delta('reference_ns')} intervals {delta('interval_count')} "
            f"error_ns O1 {delta('ocxo1_error_ns')} O2 {delta('ocxo2_error_ns')}")


def focus_report(cutoff, rows, focus):
    matches = [r for r in rows if r.stamp >= cutoff and
               r.stamp.astimezone(PACIFIC).strftime("%H:%M:%S") == focus]
    if len(matches) != 1:
        raise ValueError(f"Expected one retained row at {focus} Pacific, found {len(matches)}")
    center = matches[0]
    print(f"PRE {center.stamp.astimezone(PACIFIC):%Y-%m-%d %H:%M:%S %Z}  seq {center.seq}")
    print("Times mark block ends. VC and GPIO use the same 10 s of OCXO data (ppb). Gaps split blocks.")
    print("Last row supplies temperature and power. SYSTEM polls power about every 30 s.")
    print("BAT, 5V, V1, V2 in volts. W1, W2 in watts. Missing or stale power shown as --.")
    print("Pacific   N      VC1      VC2    GPIO1    GPIO2   PI C    BAT     5V     V1     V2    W1    W2")
    # Center on a physical sequence, so wall-clock publication jitter never
    # moves a second into an adjacent block. Keep partial blocks at breaks.
    def bucket(r):
        return (r.seq - center.seq) // 10
    local_rows = (r for r in rows if r.stamp >= cutoff
                  and abs((r.stamp-center.stamp).total_seconds()) < 240
                  and -18 <= bucket(r) < 18)
    prev = None
    for _, group in groupby(local_rows, key=bucket):
        batch = []
        for r in group:
            gap = interruption(prev, r) if prev else None
            if gap:
                if batch:
                    print_block(batch)
                    batch = []
                print("BREAK", gap)
            batch.append(r)
            prev = r
        print_block(batch)


def print_block(batch):
    r = batch[-1]
    clocks = [s.cycles for s in batch]
    rates = ((None,) * 4 if any(None in c for c in clocks)
             else estimate(clocks, len(clocks)))
    print(f"{r.stamp.astimezone(PACIFIC):%H:%M:%S} {len(batch):2d}",
          *(fmt(x, 8, 2) for x in rates), fmt(r.pi, 6, 2), fmt(r.battery, 6, 2),
          *(fmt(x, 6, 3) for x in (r.rail5, r.v1, r.v2)),
          fmt(r.w1, 5, 2), fmt(r.w2, 5, 2))


def report(start, cutoff, rows, every, times):
    print(f"START {start.astimezone(PACIFIC):%Y-%m-%d %H:%M:%S %Z}   PRE   rates in ppb")
    print("FW = saved 60 s. VC and GPIO = raw 60 s ratios against VCLOCK and physical PPS.")
    print("V-P = current VCLOCK minus PPS interval in CPU cycles. Ticks = VCLOCK service offset.")
    print("Pacific       FW1      FW2      VC1      VC2    GPIO1    GPIO2      V-P  Ticks   Drift PPSns   PI C     V1     V2")
    window = deque(maxlen=60)
    prev = None
    upcoming = cutoff
    highlights = []
    breaks = []
    shown = set()
    n = missing = 0
    for i, r in enumerate(rows):
        local = r.stamp.astimezone(PACIFIC)
        clock = local.strftime("%H:%M:%S")
        gap = interruption(prev, r) if prev else None
        if gap:
            window.clear()
            if r.stamp >= cutoff:
                breaks.append(gap)
        prev = r
        if None in r.cycles:
            window.clear()
        else:
            window.append(r.cycles)
        if r.stamp < cutoff:
            continue
        n += 1
        missing += None in r.cycles
        p, v, _, _ = r.cycles
        diff = v - p if p is not None and v is not None else None
        if diff is not None and abs(diff) > 128:
            highlights.append((abs(diff), i))
        if clock in times:
            shown.add(clock)
        elif r.stamp < upcoming:
            continue
        while upcoming <= r.stamp:
            upcoming += timedelta(seconds=every)
        rates = (r.fw1, r.fw2, *estimate(window))
        print(clock, *(fmt(x, 8, 2) for x in rates), fmt(diff, 8, 0), fmt(r.ticks, 6, 0),
              fmt(r.drift, 7, 2), fmt(r.error, 5, 0), fmt(r.pi, 6, 2),
              fmt(r.v1, 6, 3), fmt(r.v2, 6, 3))
    if not n:
        raise ValueError("No retained CLOCKS_V4 seconds in the requested pre-campaign interval")
    print(f"{n} rows, {missing} incomplete raw sets, {len(breaks)} breaks, {len(highlights)} |V-P| > 128 cycles")
    for line in breaks[:6]:
        print("BREAK", line)
    for _, i in sorted(sorted(highlights, reverse=True)[:8], key=lambda item: item[1]):
        r = rows[i]
        p, v, a, b = r.cycles
        print(f"EVENT {r.stamp.astimezone(PACIFIC):%H:%M:%S} seq {r.seq} V-P {v-p:+d} cycles",
              "ticks", r.ticks, "P", p, "V", v, "O1", a, "O2", b)
    for t in sorted(times - shown):
        print("No row at", t)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign")
    parser.add_argument("--before", type=int, default=90, help="minutes before START")
    parser.add_argument("--every", type=int, default=180, help="display interval in seconds")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--focus", help="six-minute close-up around one retained Pacific HH:MM:SS")
    mode.add_argument("--at", nargs="+", default=[], help="extra Pacific HH:MM:SS times")
    args = parser.parse_args()
    if args.before <= 0 or args.every <= 0:
        parser.error("--before and --every must be positive")
    print(f"Reading {args.before} minutes before {args.campaign} (read-only)...", flush=True)
    try:
        start, cutoff, rows = history(args.campaign, args.before)
        if args.focus:
            focus_report(cutoff, rows, args.focus)
        else:
            report(start, cutoff, rows, args.every, set(args.at))
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
