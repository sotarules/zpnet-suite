"""Read-only PHOTONS comparison using recorded, contemporaneous predictions.

    zt photons_scatter --end-sec 941694
    zt photons_scatter                 # latest persisted second
    zt photons_scatter --self-test

Include always-on as well as campaign seconds. Never refit a curve, look up
today's coefficients, or use the unpaired RAW LAP as the rise measurement.
"""
import argparse
from collections import Counter
from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
from statistics import fmean
import sys
import time
from typing import NamedTuple

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.shared import report_db

WINDOWS = (('60_min', 1), ('8_hour', 8))
METHODS = ('RISE_ONLY', 'NOR14-QFI', 'HIGH1')
PREDICTED = ('APPLIED', 'INTERPOLATED', 'CLAMPED', 'PROVISIONAL')

# Bound the TOAST reads before unpacking. Use the recorded revision, including
# the campaign pin. Only RISE_ONLY needs the explicit background predictions.
PAGE = """
WITH page AS MATERIALIZED (
    SELECT id, sequence, payload FROM campaign_detail
    WHERE campaign_type='LANTERN' AND viable AND id <= %s
    ORDER BY id DESC LIMIT %s
), unpacked AS MATERIALIZED (
    SELECT d.id, d.sequence, p.* FROM page d
    CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
        schema text, published_at_utc text, context_timing jsonb, photons jsonb,
        nor14_alpha jsonb, nor14_calibration jsonb, nor12r jsonb,
        laser_dac jsonb, servo jsonb, lap_scatter jsonb)
)
SELECT id, sequence, schema,
    coalesce(context_timing->>'fragment_received_at_utc', published_at_utc)::timestamptz AS stamp,
    (photons#>>'{stats,update_count}')::bigint AS tick,
    photons#>>'{stats,reset_count}' AS resets,
    photons#>>'{stats,acquisition_id}' AS acq,
    photons#>>'{core,algorithm}' AS algorithm,
    photons#>>'{race,pulse_ns}' AS pulse,
    photons#>>'{race,applied_laps_per_second}' AS hz,
    photons#>>'{pd_out,high_delay_target_ns}' AS delay,
    laser_dac->>'mode' AS drive, (laser_dac->>'threshold_mv')::float8 AS mv,
    (laser_dac->>'servo_target_q')::float8 AS target,
    servo->>'status' AS servo_state,
    (laser_dac->>'commanded_code')::int = (laser_dac->>'max_code')::int AS at_max,
    coalesce(nor14_calibration->>'q', servo->>'q1')::float8 AS q1,
    nor14_alpha->>'status' AS edge, (nor14_alpha->>'n')::int AS pairs,
    (nor14_alpha->>'rise_ns')::float8 AS rise,
    nor14_calibration->>'mode' AS mode,
    coalesce(v->>'profile', nor14_calibration->>'profile', nor12r->>'profile') AS profile,
    v->>'sensor' AS sensor, v->>'revision' AS revision,
    q->>'status' AS qs, q->>'quality' AS qgrade, (q->>'lap_ns')::float8 AS qlap,
    h->>'status' AS hs, h->>'quality' AS hgrade, (h->>'lap_ns')::float8 AS hlap,
    (v->>'q_nodes')::int + (v->>'q_provisional')::int AS qlevels,
    (v->>'high1_nodes')::int + (v->>'high1_provisional')::int AS hlevels,
    nor12r->>'model' AS model, nor12r->>'policy' AS policy,
    nor12r->>'source' AS source, (nor12r->>'lap_ns')::float8 AS published,
    CASE WHEN id=%s THEN lap_scatter->'windows' END AS windows,
    CASE WHEN id=%s THEN nor12r->'lap_buckets' END AS buckets
FROM unpacked
CROSS JOIN LATERAL (SELECT CASE WHEN nor14_calibration->>'mode'='RISE_ONLY'
    OR nor12r->>'policy'='RISE_ONLY_V1' THEN nor14_calibration->'background'
    ELSE nor14_calibration END) AS chosen(v)
CROSS JOIN LATERAL (SELECT CASE WHEN v->>'sensor'='high1'
    THEN v->'q_prediction' ELSE v END, v->'high1') AS axes(q,h)
ORDER BY id DESC
"""


def history(args):
    from zpnet.shared.db import DatabaseWorkerSession

    with DatabaseWorkerSession(row_dict=True) as session:
        def read(sql, params):
            return report_db._read(sql, params, session=session, fast=args.fast)

        sql = "SELECT id FROM campaign_detail WHERE campaign_type='LANTERN' AND viable"
        bound = args.end_seq
        # With CAMPAIGN STOPPED, METRICS SEC is the producer update count.
        # Use the current offset to find it via the relational sequence index.
        # Confirm the exact update count before using the candidate.
        if args.end_sec is not None:
            latest = read("""SELECT sequence, (payload#>>'{photons,stats,update_count}')::bigint AS tick
                             FROM campaign_detail WHERE campaign_type='LANTERN' AND viable
                             ORDER BY id DESC LIMIT 1""", [])
            if not latest or args.end_sec > latest[0]['tick']:
                raise ValueError('SEC outside the current producer run. Use --end-seq for a known sequence.')
            bound = latest[0]['sequence'] - latest[0]['tick'] + args.end_sec
        result = read(sql + (' AND sequence=%s' if bound is not None else '') +
                      ' ORDER BY id DESC LIMIT 1', [] if bound is None else [bound])
        if not result:
            raise ValueError(f'No saved LANTERN record for sequence {bound if bound is not None else "latest"}')
        ceiling = cursor = result[0]['id']
        end = None
        progress = time.monotonic()
        while True:
            start = time.monotonic()
            batch = read(PAGE, (cursor, args.batch_size, ceiling, ceiling))
            cost = time.monotonic() - start
            if not batch:
                break
            for r in batch:
                if end is None:
                    if r['id'] != ceiling or r['schema'] != 'PHOTONS_V1' or not r['windows']:
                        raise ValueError('Selected record has no PHOTONS scatter windows')
                    if args.end_sec is not None and r['tick'] != args.end_sec:
                        raise ValueError('SEC crosses an update reset. Specify the database sequence with --end-seq.')
                    if not r['profile']:
                        raise ValueError('No NOR14 profile at endpoint. Choose a calibrated second.')
                    end = r
                    cutoff = end['stamp'] - timedelta(hours=8)
                    old = end['windows']['8_hour']['start_after_update_count']
                    print(f"Reading 8 hours through update {end['tick']}  {end['stamp'].isoformat()}",
                          file=sys.stderr, flush=True)
                if r['schema'] != 'PHOTONS_V1':
                    continue
                if r['stamp'] <= cutoff and (r['tick'] <= old or epoch(r) != epoch(end)):
                    return
                yield r
            if len(batch) < args.batch_size:
                break
            cursor = batch[-1]['id'] - 1
            if time.monotonic() - progress >= 10:
                print(f"  reached update {batch[-1]['tick']}", file=sys.stderr, flush=True)
                progress = time.monotonic()
            time.sleep(min(30, max(args.batch_pause, args.read_backoff * cost)))


def epoch(r):
    return r['resets'], r['acq'], r['sequence'] - r['tick']


def setup(r):
    return (r['profile'], r['drive'], r['target'], r['mv'], r['acq'], r['algorithm'],
            r['pulse'], r['hz'], r['delay'])


def exclude(r, end):
    if r['edge'] != 'OK' or not r['pairs'] or r['rise'] is None:
        return 'no paired rise'
    if r['mode'] == 'RISE_ONLY' or r['policy'] == 'RISE_ONLY_V1':
        if r['qlevels'] is None or r['hlevels'] is None:
            return 'no background evidence'
    elif r['mode'] not in ('AUTO', 'FROZEN'):
        return 'other mode'
    if not r['profile'] or setup(r) != setup(end):
        return 'other setup/profile'
    if r['sensor'] not in ('q', 'high1'):
        return 'other sensor'
    for axis, label in (('q', 'QFI'), ('h', 'HIGH1')):
        if r[axis+'grade'] == 'PRIOR' or r[axis+'levels'] == 0:
            return label + ' seed only'
        if r[axis+'s'] not in PREDICTED or r[axis+'lap'] is None:
            return 'no ' + label + ' estimate'
    return None


class Second(NamedTuple):
    seq: int
    tick: int
    stamp: datetime
    servo: str
    at_max: bool | None
    q: float | None
    pairs: int
    published: int | None
    values: tuple
    reason: str | None
    mode: str
    revision: str | None
    qs: str | None
    hs: str | None


def sample(r, end):
    reason = exclude(r, end)
    values = () if reason else tuple(round(r[k] * 1_000_000) for k in ('rise', 'qlap', 'hlap'))
    tick = r['tick'] if epoch(r) == epoch(end) else -1
    pub = None if r['source'] == 'UNAVAILABLE' or r['published'] is None else round(r['published'] * 1_000_000)
    return Second(r['sequence'], tick, r['stamp'], r['servo_state'] or 'UNKNOWN', r['at_max'], r['q1'],
                  r['pairs'], pub, values, reason, r['mode'], r['revision'], r['qs'], r['hs'])


def sd(fs):
    # Same integer-femtosecond moments and sample denominator as LapScatter.
    n = len(fs)
    if n >= 2:
        return math.sqrt((n * sum(x*x for x in fs) - sum(fs)**2) / (n * (n-1))) / 1000


def fmt(x, digits=3):
    return '--' if x is None else f'{x:.{digits}f}'


def window(rows, w):
    return [r for r in rows if w['start_after_update_count'] < r.tick <= w['end_update_count']]


def audit(rows, key, end):
    w = end['windows'][key]
    pub = [r.published for r in rows if r.published is not None]
    s = sd(pub)
    check = len(pub) == w['n'] and (s == w['sd_ps'] or (
        s is not None and w['sd_ps'] is not None and math.isclose(s, w['sd_ps'], abs_tol=.0005)))
    bucket = (end['buckets'] or {}).get(key) or {}
    print(f"{key:>7}  {w['span_seconds']:6} {w['n']:6} {fmt(bucket.get('mean_lap_ns'), 6):>13}"
          f" {fmt(w['sd_ps']):>10} {fmt(w['se_ps']):>9}   "
          + ('OK' if check else f"DIFF rebuilt N={len(pub)} SD={fmt(s)}"))
    return check


def blocks(rows, anchor):
    # Whole, non-overlapping 600-second groups aligned backwards from the
    # endpoint. A missing common second disqualifies just its own group.
    sums = []
    buf = []
    for r in rows:  # newest first
        if (anchor - r.seq) % 600 == 0:
            buf = [r]
        elif buf and r.seq == buf[-1].seq - 1 and r.stamp < buf[-1].stamp:
            buf.append(r)
        else:
            buf = []
        if len(buf) == 600:
            sums.append(tuple(map(sum, zip(*(x.values for x in buf)))))
            buf = []
    return sums


def comparison(label, rows, anchor):
    common = [r for r in rows if r.values]
    bins = blocks(common, anchor)
    p = sum(r.pairs for r in common)
    means = []
    base = sd([r.values[0] for r in common])
    for i, name in enumerate(METHODS):
        series = [r.values[i] for r in common]
        mean = sum(r.pairs*r.values[i] for r in common) / (p * 1_000_000) if p else None
        means.append(mean)
        s = sd(series)
        se = s / math.sqrt(len(common)) if s is not None else None
        slow = sd([b[i] for b in bins]) / 600 if len(bins) > 1 else None
        gain = f'{100*(1-s/base):+.1f}%' if base and i else '--'
        print(f"{label:11} {name:10} {len(common):6}/{len(rows):<6} {fmt(mean, 6):>13}"
              f" {fmt(s):>10} {fmt(se):>9} {gain:>8} {len(bins):4} {fmt(slow):>10}")
    return means


def short(label, rows):
    common = [r for r in rows if r.values]
    q = [r.q for r in common if r.q is not None]
    limit = sum(r.servo == 'LIMIT HIGH' for r in rows)
    s = [sd([r.values[i] for r in common]) for i in range(3)]
    print(f"{label:12} {len(common):6}/{len(rows):<6} {limit:6} {fmt(fmean(q) if q else None,6):>10}"
          + ''.join(f'{fmt(x):>12}' for x in s))


def show(end, rows):
    print(f"PHOTONS  {end['profile']}  {end['model']}  {end['drive']}  "
          f"target {fmt(end['target'], 6)}  {fmt(end['mv'], 0)} mV")
    print(f"Through {end['stamp'].astimezone(timezone.utc).isoformat()}  "
          f"update {end['tick']}  sequence {end['sequence']}  detail {end['id']}")
    print("\nMETRICS as published, before matching. Check recomputes N and SD from history.")
    print(" Window    Span      N       Mean ns      SD ps     SE ps   Check")
    groups = []
    checks = []
    for key, hours in WINDOWS:
        group = window(rows, end['windows'][key])
        checks.append(audit(group, key, end))
        groups.append((f'METRICS {hours}h', group))
    by_hour = [[] for _ in range(8)]
    for r in rows:
        age = (end['stamp'] - r.stamp).total_seconds()
        if 0 <= age < 28800:
            by_hour[int(age // 3600)].append(r)
    night = [r for h in by_hour for r in h]
    groups.extend([('Last 1h', by_hour[0]), ('Last 8h', night)])
    print("\nSame seconds and paired edges. Mean weighted by pairs. SD and nominal SE weight seconds equally.")
    print("Gain = SD reduction vs rise. Blocks = complete 600 s groups. SD10m = scatter of their means.")
    print("Window      Method       Match/Saved        Mean ns      SD ps     SE ps     Gain Blks  SD10m ps")
    means = [comparison(label, group, end['sequence']) for label, group in groups]
    for label, hour, long in (('METRICS', means[0], means[1]), ('Trailing', means[2], means[3])):
        if None not in hour + long:
            print(label, 'mean 1h minus 8h (ps)   ', '   '.join(
                f'{m} {(a-b)*1000:+.3f}' for m, a, b in zip(METHODS, hour, long)))

    print("\nTrailing 8 hours, oldest first. HIGH counts LIMIT HIGH on all saved rows. Q and SD use matches.")
    print("Hours ago      Match/Saved    HIGH     Mean Q     Rise ps      QFI ps    HIGH1 ps")
    for i in reversed(range(8)):
        short(f'{i+1} to {i}', by_hour[i])
    short('All 8h', night)
    print("DAC at receipt, then servo decision (separate breakdowns)")
    for at_max, label in ((True, 'Max code'), (False, 'Below max'), (None, 'No DAC code')):
        part = [r for r in night if r.at_max is at_max]
        if part:
            short(label, part)
    for status in sorted({r.servo for r in night}):
        short(status, [r for r in night if r.servo == status])
    common = [r for r in night if r.values]
    print("Matched by mode", dict(Counter(r.mode for r in common)),
          "  Revisions", len({r.revision for r in common}))
    for label, attr in (('QFI', 'qs'), ('HIGH1', 'hs')):
        print(label, 'sources', dict(Counter(getattr(r, attr) for r in common)))
    print('Omitted from saved rows (first reason)', dict(Counter(r.reason for r in night if r.reason)))
    print('Recorded predictions only. RISE_ONLY rows require both background estimates.')
    if not all(checks):
        print('WARNING: published N or SD differs from history. Check coverage before comparing.')
    if len(common) < 2:
        raise ValueError('Insufficient simultaneous RISE_ONLY, QFI and HIGH1 observations.')


def self_test():
    t = datetime(2027, 1, 1, 8, tzinfo=timezone.utc)
    a = dict(sequence=1100, tick=1000, stamp=t, resets='0', acq='1', profile='DracV_341',
             drive='SERVO_Q', target=.380, mv=341., algorithm='DRACONIAN_V5',
             mode='AUTO', policy='CONTINUOUS_V1', sensor='q', revision='11',
             hz='1000', pulse='4000', delay='4700', at_max=True,
             q1=.385, servo_state='LIMIT HIGH', edge='OK', pairs=700, rise=5132.,
             qs='APPLIED', qgrade='REPEATED', qlevels=None, qlap=5130.,
             hs='PROVISIONAL', hgrade='DIRECT', hlevels=None, hlap=5131.,
             source='APPLIED', published=5130.)
    s = sample(a, a)
    assert s.values == (5132000000, 5130000000, 5131000000)
    assert s.at_max and s.servo == 'LIMIT HIGH' and s.published == s.values[1]
    assert sample(dict(a, mode='FROZEN', sensor='high1', published=5131.), a).values == s.values
    bg = dict(a, mode='RISE_ONLY', source='FIXED', published=5132., qlevels=2, hlevels=4)
    assert sample(bg, a).values == s.values
    for change in (dict(hgrade='PRIOR'), dict(qs='FIXED'), dict(hlap=None),
                   dict(edge='PAIRS'), dict(target=.400), dict(profile='Other'), dict(hz='100'),
                   dict(mode='RISE_ONLY'), dict(mode='RISE_ONLY', qlevels=0, hlevels=3)):
        assert not sample(dict(a, **change), a).values
    assert sd([]) is None and sd([1]) is None
    assert sd([5130000000, 5130001000, 5130002000]) == 1.
    rows = [s._replace(seq=s.seq-i, tick=s.tick-i, stamp=t-timedelta(seconds=i)) for i in range(601)]
    w = dict(start_after_update_count=400, end_update_count=1000)
    assert len(window(rows, w)) == 600
    assert not window([sample(dict(a, resets='1'), a)], w)
    assert len(blocks(rows, s.seq)) == 1
    assert not blocks(rows[:10] + rows[11:], s.seq)
    print('photons_scatter self-test passed')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    endpoint = parser.add_mutually_exclusive_group()
    endpoint.add_argument('--end-sec', type=int, help='METRICS SEC while stopped, current producer run')
    endpoint.add_argument('--end-seq', type=int, help='archive sequence, most recent occurrence')
    parser.add_argument('--self-test', action='store_true', help='synthetic checks without database access')
    report_db.add_read_arguments(parser)
    args = parser.parse_args()
    report_db.validate_read_arguments(parser, args)
    if args.self_test:
        self_test()
        return
    stream = history(args)
    end = next(stream)
    rows = [sample(end, end)]
    rows.extend(sample(r, end) for r in stream)
    show(end, rows)


if __name__ == '__main__':
    main()
