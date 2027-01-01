"""Sweep 341 mV SERVO-Q targets 0.380 through 0.430 by 0.005 over eight archived hours.

    zt photons_q_headroom --self-test
    zt photons_q_headroom --end-detail 5640350 --batch-size 128 --batch-pause .05 --read-backoff 1

Only the DAC response is modelled. LOW1 and the measured disturbance on HIGH1
are held fixed. No LAP or calibration is fed back into the controller.
"""
import argparse
from collections import Counter
from datetime import datetime, timedelta
from itertools import groupby
from pathlib import Path
from statistics import fmean, quantiles
import sys
import time
from typing import NamedTuple

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import nor15, servo
from zpnet.shared import report_db


# Bound each page before decompressing any PHOTONS payloads.
PAGE = """
WITH page AS MATERIALIZED (
    SELECT id, sequence, payload FROM campaign_detail
    WHERE campaign_type='LANTERN' AND viable AND id <= %s ORDER BY id DESC LIMIT %s
), x AS MATERIALIZED (
    SELECT d.id, d.sequence, r.* FROM page d
    CROSS JOIN LATERAL jsonb_to_record(d.payload) AS r(
        schema text, published_at_utc text, context_timing jsonb, photons jsonb,
        laser_dac jsonb, servo jsonb, nor14_calibration jsonb)
)
SELECT id, sequence AS seq, schema,
    coalesce(context_timing->>'fragment_received_at_utc',published_at_utc)::timestamptz AS stamp,
    (photons#>>'{stats,update_count}')::bigint AS tick, photons#>>'{stats,reset_count}' AS resets,
    photons#>>'{stats,acquisition_id}' AS acq, photons#>>'{core,algorithm}' AS algorithm,
    photons#>>'{race,pulse_ns}' AS pulse, photons#>>'{race,applied_laps_per_second}' AS hz,
    photons#>>'{pd_out,high_delay_target_ns}' AS delay, nor14_calibration->>'profile' AS profile,
    laser_dac->>'mode' AS drive, (laser_dac->>'threshold_mv')::float8 AS mv,
    (laser_dac->>'servo_target_q')::float8 AS target,
    (laser_dac->>'commanded_code')::int AS code,
    (laser_dac->>'readback_input_code')::int AS readback,
    (servo->>'high1_mv')::float8 AS high, (servo->>'low1_mv')::float8 AS low,
    (servo->>'samples')::int AS samples, servo->>'status' AS status,
    (servo->>'mean_q')::float8 AS q30
FROM x ORDER BY id DESC
"""
V_PER_CODE = servo.REFERENCE_V / servo.CODE_SCALE
TRIM = 300
TARGETS = tuple(milli / 1000 for milli in range(380, 431, 5))


def setup(r):
    return tuple(r[k] for k in ('profile', 'acq', 'algorithm', 'pulse', 'hz', 'delay', 'drive', 'mv', 'target'))


def follows(a, b):
    return (b['samples'] > 1 and b['seq'] == a['seq'] + 1 and b['tick'] == a['tick'] + 1
            and a['resets'] == b['resets'] and .5 <= (b['stamp'] - a['stamp']).total_seconds() <= 1.5)


def history(args, read):
    cursor, end, rows, counts = args.end_detail, None, [], Counter()
    progress = time.monotonic()
    while True:
        start = time.monotonic()
        page = read(PAGE, (cursor, args.batch_size))
        cost = time.monotonic() - start
        if end is None:
            if not page or page[0]['id'] != cursor or page[0]['schema'] != 'PHOTONS_V1':
                raise ValueError('Select a saved PHOTONS detail ID')
            end = page[0]
            if not end['profile'] or setup(end)[3:] != ('4000', '1000', '4700', 'SERVO_Q', 341, .380):
                raise ValueError('Expected a 341 mV SERVO-Q 0.380 endpoint at 4000 ns, 1000 Hz, 4700 ns delay')
            cutoff = end['stamp'] - timedelta(hours=8)
            print(f"Reading {end['profile']} through {end['stamp'].isoformat()}  detail {cursor}", flush=True)
        for r in page:
            if r['schema'] != 'PHOTONS_V1':
                continue
            if r['stamp'] <= cutoff:
                return rows[::-1], counts
            counts['saved'] += 1
            if r['stamp'] > end['stamp'] or setup(r) != setup(end):
                counts['other setup/time'] += 1
            elif (r['status'] not in ('LOCKED', 'TRACKING', 'LIMIT HIGH', 'LIMIT LOW', 'WARMUP')
                  or not r['samples'] or r['code'] is None or r['code'] != r['readback']
                  or None in (r['low'], r['high']) or not 0 < r['low'] < 341 < r['high']):
                counts['no control sample'] += 1
            else:
                rows.append(r)
        if len(page) < args.batch_size:
            return rows[::-1], counts
        cursor = page[-1]['id'] - 1
        if time.monotonic() - progress > 10:
            print(f"  reached detail {cursor + 1}", flush=True)
            progress = time.monotonic()
        time.sleep(min(30, max(args.batch_pause, args.read_backoff * cost)))


class MemoryDAC:
    """Only the numeric command changes. There is no device or saved state."""

    def set_code(self, code):
        self.state = dict(commanded_code=code, commanded_dac_v=code * V_PER_CODE)
        return self.state


class Point(NamedTuple):
    code: int
    status: str
    high: float
    q: float
    q30: float
    run: int


def phase(rows, start):
    # An archive can begin mid-window. Recover only the five-second clock,
    # never the size or direction of any recorded correction.
    samples = rows[start]['samples']
    if samples < servo.Q_WINDOW:
        return (1 - samples) % servo.Q_INTERVAL
    for i in range(start + 1, len(rows)):
        if not follows(rows[i-1], rows[i]):
            break
        if rows[i]['code'] != rows[i-1]['code']:
            return (i - start - servo.Q_WINDOW) % servo.Q_INTERVAL
    return 0


def simulate(rows, target, gain):
    # Use the actual decision window, deadband, clock, step limits and clipping.
    # Only the optical response slope changes in the sensitivity runs.
    dac = MemoryDAC()
    control = servo.High1Servo(dac, lambda: True, lambda: 1, clock=lambda: 1, hold_path=None)
    control.threshold_mv = 341
    control.armed_at = 0
    control._select_mode(target)

    def hold(reason):
        raise ValueError(f"Simulation left the optical range at {r['id']} ({reason})")

    for i, r in enumerate(rows):
        if not i or not follows(rows[i-1], r):
            start = i
            control.pairs.clear()
            dac.set_code(r['code'])
        code = dac.state['commanded_code']
        high = r['high'] + gain * (code - r['code']) * V_PER_CODE
        low = r['low']
        row = dict(sequence=r['seq'], photons=dict(pd_out=dict(low1_mv=low)))
        result = control._control_q(row, high, dac.state, 1, hold)
        if i == start:
            control.next_decision += phase(rows, start)
        if i - start >= TRIM:
            yield r, Point(code, result['status'], high, (341 - low) / (high - low),
                           result['mean_q'], start)


def excursions(points, target):
    # One retained status per second. Never bridge trimmed gaps or resets.
    longest = {'LIMIT HIGH': 0, 'LIMIT LOW': 0}
    for (_, status), streak in groupby(points, key=lambda p: (p.run, p.status)):
        if status in longest:
            longest[status] = max(longest[status], sum(1 for _ in streak))
    # Apply the same 341 mV Q30 test across the sweep, including rail seconds.
    outside = sum(abs(p.q30 - target) > nor15.RISE_Q_TOLERANCE + 1e-12 for p in points)
    return longest['LIMIT HIGH'], longest['LIMIT LOW'], outside


def line(label, points, target):
    counts = Counter(p.status for p in points)
    hi, lo, outside = excursions(points, target)
    volt = [p.code * V_PER_CODE for p in points]
    high = quantiles([p.high for p in points], n=20, method='inclusive')
    print(f"{label:17} {len(points):6} {sum(p.code == servo.MAX_CODE for p in points):6}"
          f" {sum(p.code == servo.RISE_MIN_CODE for p in points):6} {counts['LIMIT HIGH']:6}"
          f" {counts['LIMIT LOW']:6} {counts['LOCKED']/len(points):7.1%}"
          f" {fmean(p.q for p in points):9.6f} {min(volt):7.4f} {max(volt):7.4f}"
          f" {high[0]:8.2f} {high[-1]:8.2f}"
          f" {hi:7} {lo:7} {outside:6} {outside/len(points):7.2%}", flush=True)


def report(rows, counts):
    print(f"Archive {dict(counts)}   Control samples {len(rows)}")
    matched = list(simulate(rows, .380, servo.RISE_GAIN))
    if len(matched) < 2:
        raise ValueError('Insufficient continuous history after settling')
    actual = [Point(r['code'], r['status'], r['high'], (341-r['low'])/(r['high']-r['low']),
                    r['q30'], p.run) for r, p in matched]
    error = fmean(abs(a.code - b.code) for a, (_, b) in zip(actual, matched)) * V_PER_CODE * 1000
    mismatch = sum(a.status != b.status for a, (_, b) in zip(actual, matched))
    print(f"Drop first {TRIM} samples of each run after startup or a gap. Same seconds for every target.")
    print(f"0.380 replay check   mean absolute DAC difference {error:.3f} mV   status differences {mismatch}/{len(matched)}")
    print("Fixed LOW1. HIGH1 response in mV/V. No prediction of timing scatter.")
    print("Max/Min count receipts at a rail. LimHi/LimLo count decisions. H05/H95 are HIGH1 percentiles in mV.")
    print("HiRun_s/LoRun_s are the longest consecutive LIMIT HIGH/LOW decisions in scored seconds.")
    print(f"OutQ_s/OutQ% count seconds with |Q{servo.Q_WINDOW} - target| > {nor15.RISE_Q_TOLERANCE:.3f}"
          " across all scored seconds. Other science holds are separate.")
    for gain in (servo.RISE_GAIN, 85., 92.):
        print("\nQ target  mV/V         N    Max    Min  LimHi  LimLo  Locked    Mean Q    MinV    MaxV"
              "      H05      H95 HiRun_s LoRun_s OutQ_s   OutQ%")
        if gain == servo.RISE_GAIN:
            line("Observed .380", actual, .380)
        for target in TARGETS:
            replay = matched if (target, gain) == (.380, servo.RISE_GAIN) else simulate(rows, target, gain)
            line(f"{target:.3f}   {gain:6.2f}", [p for _, p in replay], target)


def self_test():
    assert TARGETS == (.380, .385, .390, .395, .400, .405, .410, .415, .420, .425, .430)
    # The Q30 boundary is inclusive. Neither a Q1 spike nor a rail alone is outside.
    small = [Point(servo.MAX_CODE, status, 440., .430, q30, 0) for status, q30 in (
        ('LIMIT HIGH', .415), ('LIMIT HIGH', .415001), ('LOCKED', .400),
        ('LIMIT HIGH', .401), ('LIMIT LOW', .385), ('LIMIT LOW', .384999))]
    assert excursions(small, .400) == (2, 2, 2)
    # At the ceiling with Q=0.397 the .390 command is still above its band.
    # At .400 the controller should instead move down and recover lock.
    low, top = 277., servo.MAX_CODE
    rows = [dict(id=i, stamp=datetime(2027, 1, 1) + timedelta(seconds=i), seq=i, tick=i,
                 resets=0, samples=min(i+1, servo.Q_WINDOW), code=top, high=low + (341-low)/.397, low=low)
            for i in range(2 * TRIM + 5)]
    assert phase(rows, 1) == servo.Q_INTERVAL - 1
    assert phase([dict(x, code=top - int(i > 31), samples=30) for i, x in enumerate(rows)], 0) == 2
    for target in TARGETS:
        points = [p for _, p in simulate(rows, target, servo.RISE_GAIN)]
        assert len(points) == len(rows) - TRIM
        if target in (.380, .390):
            assert all(p.status == 'LIMIT HIGH' and p.code == top for p in points)
            assert excursions(points, target) == (len(points), 0, len(points) if target == .380 else 0)
    moved = list(simulate(rows, .400, servo.RISE_GAIN))
    assert len(moved) == len(rows) - TRIM
    assert moved[-1][1].code < top and moved[-1][1].status == 'LOCKED'
    for r in rows:
        r.update(code=servo.RISE_MIN_CODE, high=low + (341-low)/.380)
    rows[TRIM + 2]['samples'] = 1
    limited = list(simulate(rows, .400, servo.RISE_GAIN))
    assert len(limited) == 5 and all(p.status == 'LIMIT LOW' for _, p in limited)
    # Two seconds before the reset, three after the next settling interval.
    assert excursions([p for _, p in limited], .400) == (0, 3, 5)
    print("photons_q_headroom self-test passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument('--end-detail', type=int, help='inclusive LANTERN detail ID')
    choice.add_argument('--self-test', action='store_true')
    report_db.add_read_arguments(parser)
    args = parser.parse_args()
    report_db.validate_read_arguments(parser, args)
    if args.self_test:
        return self_test()
    from zpnet.shared.db import DatabaseWorkerSession
    try:
        with DatabaseWorkerSession(row_dict=True) as db:
            rows, counts = history(args, lambda sql, p: report_db._read(sql, p, session=db, fast=args.fast))
        report(rows, counts)
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
