"""Compare required NOR14 fall weights and replay two frozen curves, read only.

    zt photons_wf --end-detail 5640350 --batch-size 128 --batch-pause .05 --read-backoff 1
    zt photons_wf --self-test

The eight-hour diagnostic uses stationary minutes. The predictive test uses
the AUTO revision actually observed by the midpoint and only later edges.
No training, replay into PHOTONS, writes, or hardware access.
"""
import argparse
from collections import Counter, defaultdict
from datetime import datetime, timedelta, timezone
from math import sqrt
from pathlib import Path
from statistics import fmean, stdev
import sys
import time
from typing import NamedTuple

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.shared import report_db
from zpnet.shared.nor14_grid import Surface
from zpnet.processes.photons import nor14_offsets


# Like report_db.campaign_rows, limit before decoding large payloads. Always-on
# records have a NULL campaign. A frozen campaign and RISE_ONLY record the
# learning session separately from the published LAP.
PAGE = """
WITH page AS MATERIALIZED (
    SELECT id, sequence, campaign, payload FROM campaign_detail
    WHERE campaign_type='LANTERN' AND viable AND id <= %s
    ORDER BY id DESC LIMIT %s
), unpacked AS MATERIALIZED (
    SELECT d.id,d.sequence,d.campaign,x.* FROM page d
    CROSS JOIN LATERAL jsonb_to_record(d.payload) AS x(
        schema text, published_at_utc text, context_timing jsonb, photons jsonb,
        laser_dac jsonb, servo jsonb, nor12r jsonb, nor14_alpha jsonb, nor14_calibration jsonb)
)
SELECT id, sequence AS seq, schema,
    coalesce(context_timing->>'fragment_received_at_utc',published_at_utc)::timestamptz AS stamp,
    (photons#>>'{stats,update_count}')::bigint AS tick,
    (photons#>>'{stats,acquisition_id}')::bigint AS acq,
    photons#>>'{core,algorithm}' AS algorithm,
    (photons#>>'{race,pulse_ns}')::int AS pulse,
    (photons#>>'{race,applied_laps_per_second}')::int AS hz,
    (photons#>>'{pd_out,high_delay_target_ns}')::int AS delay,
    laser_dac->>'mode' AS drive, (laser_dac->>'threshold_mv')::float8 AS mv,
    (laser_dac->>'servo_target_q')::float8 AS target_q,
    servo->>'status' AS servo_state,
    coalesce(t->>'profile',c->>'profile') AS profile,
    t->>'mode' AS learner, t->>'session' AS session,
    t->>'segment' AS segment, (t->>'revision')::bigint AS rev,
    c#>>'{gate,reason}' AS gate, c#>>'{gate,site}' AS site,
    (c->>'q')::float8 AS q, (c#>>'{high1,high1_mv}')::float8 AS high,
    (nor12r->>'raw_ns') IS NOT NULL AS has_raw, a->>'status' AS edge,
    (a->>'n')::int AS pairs, (a->>'rise_ns')::float8 AS rise,
    (a->>'fall_ns')::float8 AS fall, (a->>'mid_ns')::float8 AS mid
FROM unpacked
CROSS JOIN LATERAL (SELECT nor14_calibration, nor14_alpha) AS data(c,a)
CROSS JOIN LATERAL (SELECT CASE
    WHEN c->>'mode'='RISE_ONLY' THEN c->'background'
    WHEN campaign IS NULL THEN c
    WHEN c->>'mode'='FROZEN' THEN c->'background' END) AS training(t)
ORDER BY id DESC
"""


class Sample(NamedTuple):
    detail: int
    seq: int
    tick: int
    stamp: datetime
    revision: int | None
    run: tuple | None
    q: float | None
    high: float
    rise: float
    fall: float
    mid: float
    servo: str


def setup(r):
    return (r['profile'], r['acq'], r['algorithm'], r['pulse'], r['hz'], r['delay'],
            r['drive'], r['mv'], r['target_q'])


def sample(r):
    # A missing Q interrupts a matched minute but not the underlying HIGH1 run.
    auto = r['learner'] == 'AUTO' and r['session'] and r['segment'] is not None
    run = (r['session'], r['segment'], r['site']) if auto and r['gate'] == 'LEARNING' else None
    return Sample(r['id'], r['seq'], r['tick'], r['stamp'], r['rev'] if auto else None,
                  run, r['q'], r['high'], r['rise'], r['fall'], r['mid'], r['servo_state'])


def scan(args, read):
    # An immutable detail ID still resolves after a Teensy sequence reset.
    cursor = args.end_detail
    if cursor is None:
        latest = read("SELECT id FROM campaign_detail WHERE campaign_type='LANTERN' "
                      "AND viable ORDER BY id DESC LIMIT 1", ())
        if not latest:
            raise ValueError('No LANTERN history')
        cursor = latest[0]['id']
    end = None
    rows, counts = [], Counter()
    progress = time.monotonic()
    while True:
        start = time.monotonic()
        page = read(PAGE, (cursor, args.batch_size))
        cost = time.monotonic() - start
        if not page:
            break
        if end is None:
            end = page[0]
            if end['id'] != cursor or end['schema'] != 'PHOTONS_V1' or not end['profile']:
                raise ValueError('Endpoint is not a saved NOR14 observation')
            cutoff = end['stamp'] - timedelta(hours=8)
            print(f"Reading 8 h through detail {cursor}, update {end['tick']}, "
                  f"{end['stamp'].isoformat()}", file=sys.stderr, flush=True)
        for r in page:
            if r['schema'] != 'PHOTONS_V1':
                continue
            if r['stamp'] <= cutoff:
                return end, rows[::-1], counts
            counts['saved'] += 1
            if r['stamp'] > end['stamp'] or setup(r) != setup(end):
                counts['other setup/time'] += 1
            elif (r['edge'] != 'OK' or not r['pairs'] or not r['has_raw']
                  or None in (r['rise'], r['fall'], r['high'])):
                counts['no usable edges/HIGH1'] += 1
            else:
                rows.append(sample(r))
        if len(page) < args.batch_size:
            break
        cursor = page[-1]['id'] - 1
        if time.monotonic() - progress > 10:
            print(f"  reached update {page[-1]['tick']}", file=sys.stderr, flush=True)
            progress = time.monotonic()
        time.sleep(min(30, max(args.batch_pause, args.read_backoff * cost)))
    if end is None:
        raise ValueError('No LANTERN detail at the requested ID')
    return end, rows[::-1], counts


def snapshot(end, rows, split, read):
    # A writer releases samples at least 60 s late. The training detail alone
    # is not proof that a revision existed yet. Use an actual pre-split lookup.
    before = next((r for r in reversed(rows) if r.stamp <= split and r.revision), None)
    if before is None:
        raise ValueError('No AUTO revision observed in the first four hours')
    profile = end['profile']
    key = 'ClosedQH1FI' if profile == 'Peninsula1' else profile
    saved = read("""
        SELECT p.model, p.source_detail_id,
               (SELECT c.source_detail_id FROM photons_nor14_calibration c
                WHERE c.profile=p.profile AND c.revision<=p.revision AND c.source_detail_id>0
                  AND c.model->'reference'=p.model->'reference'
                ORDER BY c.revision LIMIT 1) AS ref_detail
        FROM photons_nor14_calibration p WHERE p.profile=%s AND p.revision=%s""",
                 (key, before.revision))
    if not saved:
        raise ValueError(f'Missing {profile} Rev {before.revision}. Cannot substitute a later fit.')
    m = saved[0]['model']
    s = m['settings']
    capture = (profile, s['acquisition_id'], m.get('core_algorithm'), s['pulse_ns'],
               s['cadence'], s['delay_ns'], s['drive'], m['q_settings']['threshold_mv'],
               s.get('target_q'))
    if (m['revision'] != before.revision or saved[0]['source_detail_id'] > before.detail
            or m['schema'] != 'PI_PHOTONS_NOR14_CAL_V6' or m['sensor'] != 'q'
            or m.get('reference_policy') != 'FIRST_PAIRED' or not m.get('reference')
            or capture != setup(end) or m['q_settings']['step_q'] != .005
            or m['high1']['step_mv'] != 1):
        raise ValueError('Expected a matching, referenced, pooled FIRST_PAIRED Q profile')
    # Sequence can restart while a reference persists. Compare durable IDs.
    ref_detail = saved[0]['ref_detail']
    if not ref_detail or ref_detail > before.detail:
        raise ValueError('No pre-split source minute for this reference')
    if any(r.detail <= before.detail and r.stamp > split for r in rows):
        raise ValueError('Archive time is out of order across the split')
    return before, m, ref_detail


class Minute(NamedTuple):
    q: float
    high: float
    delta: float
    weight: float


def follows(a, b):
    return b.seq == a.seq + 1 and b.tick == a.tick + 1 and b.stamp > a.stamp


def minutes(rows, ref, ref_detail):
    # Diagnostic minutes start on the first eligible observation inside each
    # uninterrupted in-window learning run. Keep a further minute of evidence
    # before releasing each block, including across AUTO revision changes.
    buf, result, counts = [], [], Counter()
    for r in rows:
        if not r.run or (buf and (buf[-1].run != r.run or not follows(buf[-1], r))):
            buf.clear()
        if not r.run:
            continue
        buf.append(r)
        if len(buf) < 120:
            continue
        block, buf = buf[:60], buf[60:]
        counts['confirmed'] += 1
        if block[0].detail <= ref_detail:
            counts['before/at reference'] += 1
            continue
        if any(x.q is None for x in block):
            counts['missing Q'] += 1
            continue
        rise = fmean(x.rise for x in block)
        delta = fmean(x.fall for x in block) - rise
        if abs(delta) < nor14_offsets.MIN_SEPARATION_NS:
            counts['near crossover'] += 1
            continue
        weight = (ref['lap_ns'] - rise) / delta
        if not 0 <= weight <= 1:
            counts['outside [0,1]'] += 1
        result.append(Minute(fmean(x.q for x in block), fmean(x.high for x in block),
                             delta, weight))
    return result, counts


def sd(x):
    return stdev(x) if len(x) > 1 else None


def rmse(x):
    return sqrt(fmean(v*v for v in x)) if x else None


def fmt(x, n=3):
    return '--' if x is None else f'{x:.{n}f}'


def bins(data, axis):
    result = defaultdict(list)
    for i, m in enumerate(data):
        key = round(round(m.q * 200 if axis == 0 else m.high, 10))
        result[key].append(i)
    return result


def cell_stats(data, members):
    # Omit each minute in turn from its cell mean. This symmetric diagnostic
    # uses other minutes on both sides of it, never the frozen prediction.
    weights = [data[i].weight for i in members]
    center = fmean(weights)
    errors = {}
    n = len(members)
    if n > 1:
        for i in members:
            m = data[i]
            errors[i] = (center - m.weight)*n/(n-1) * m.delta*1000
    return center, sd(weights), errors


def describe(data, axis):
    groups = bins(data, axis)
    print('\n' + ('QFI   0.005 per bin' if not axis else 'HIGH1   1 mV per bin'))
    print('   Center   Mins  Mean wF     SD wF   Out   LOO SD  LOO RMSE     ' +
          ('HIGH1 range (mV)' if not axis else 'Q range'))
    ss, df, errors = 0., 0, {}
    for k, members in sorted(groups.items()):
        mean, s, residual = cell_stats(data, members)
        n = len(members)
        if s is not None:
            ss += (n-1)*s*s
            df += n-1
            errors.update(residual)
        other = [data[i][1-axis] for i in members]
        out = sum(not 0 <= data[i].weight <= 1 for i in members)
        coord, digits = (f'{k/200:.3f}', 2) if not axis else (str(k), 5)
        print(f'{coord:>9} {n:6} {mean:9.6f} {fmt(s,6):>9} {out:5} '
              f'{fmt(sd(residual.values())):>8} {fmt(rmse(residual.values())):>9}     '
              f'{min(other):.{digits}f} .. {max(other):.{digits}f}')
    pooled = sqrt(ss/df) if df else None
    print(f'Within-bin pooled wF SD {fmt(pooled,6)}   df {df}   minutes in repeated bins {len(errors)}')
    return errors


def diagnostic(rows, ref, ref_detail):
    data, counts = minutes(rows, ref, ref_detail)
    print('\nREQUIRED wF   8 h   stationary 60 s means with 60 s confirmation')
    print(f"Minutes {len(data)}   counts {dict(counts)}")
    print('Out = outside [0,1], retained unclipped. Exclude |mean F - mean R| < 1 ns.')
    print('LOO = timing error (ps) using the mean weight of all other minutes in the bin. Descriptive only.')
    errors = [describe(data, axis) for axis in (0, 1)]
    both = sorted(errors[0].keys() & errors[1].keys())
    print(f'\nSame {len(both)} minutes with repeated bins on both axes')
    print('Axis     LOO wF SD    LOO SD ps    LOO RMSE ps')
    for name, axis in zip(('QFI', 'HIGH1'), errors):
        ps = [axis[i] for i in both]
        dw = [axis[i]/(1000*data[i].delta) for i in both]
        print(f'{name:6} {fmt(sd(dw),6):>11} {fmt(sd(ps)):>12} {fmt(rmse(ps)):>14}')
    if not both:
        print('Too few repeated bins to compare the two axes.')


class Curve:
    """The Q profile's two original predictors, including any stored offsets."""
    def __init__(self, part, seed, scale):
        self.part, self.scale = part, scale
        self.surface = Surface.stored(part, seed)
        if not self.surface.keys:
            raise ValueError('Seed-only curve at midpoint. No later fit will be substituted.')
        self.center = self.surface.center()

    def predict(self, s, value):
        x = round(value*self.scale, 10)
        weight, source, _ = self.surface.at(x, endpoint_median=self.center)
        lap = s.mid if weight == .5 and s.mid is not None else (1-weight)*s.rise + weight*s.fall
        if 'offsets_ns' in self.part:
            lap += nor14_offsets.lookup(self.part, x)
        return lap, source


class Score(NamedTuple):
    row: Sample
    errors: tuple
    sources: tuple


def replay(rows, split, model):
    q = Curve(model, model['seed'], 200)
    high = Curve(model['high1'], model['seed'], 1)
    target = model['reference']['lap_ns']
    for r in rows:
        if r.stamp <= split or r.q is None:
            continue
        a, source_a = q.predict(r, r.q)
        b, source_b = high.predict(r, r.high)
        # Arbitrary target shifts affect bias and RMSE, not scatter.
        errors = tuple((round(x*1e6)/1e6 - target)*1000 for x in (r.rise, a, b))
        yield Score(r, errors, (source_a, source_b))


def blocks(scores, anchor):
    # Align with photons_scatter. Never bridge a missing or excluded second.
    batch = []
    for item in reversed(scores):
        if (anchor - item.row.seq) % 600 == 0:
            batch = [item]
        elif batch and follows(item.row, batch[-1].row):
            batch.append(item)
        else:
            batch = []
        if len(batch) == 600:
            yield tuple(map(fmean, zip(*(s.errors for s in batch))))
            batch = []


def compare(label, scores, anchor):
    if not scores:
        print(f'{label:16} no common seconds')
        return
    ten = list(blocks(scores, anchor))
    for i, name in enumerate(('RISE_ONLY', 'NOR14-QFI', 'HIGH1')):
        errors = [s.errors[i] for s in scores]
        means = [v[i] for v in ten]
        print(f'{label:16} {name:10} {len(errors):6} {fmean(errors):+10.3f} '
              f'{fmt(sd(errors)):>10} {fmt(rmse(errors)):>10} {len(ten):4} '
              f'{fmt(sd(means)):>10} {fmt(rmse(means)):>10}')


def frozen(rows, split, m, anchor):
    scores = list(replay(rows, split, m))
    if len(scores) < 2:
        raise ValueError('Insufficient common observations in the test period')
    print('\nFROZEN   last 4 h only   same paired seconds   no refit')
    print('Both stored predictors from the Q profile. Seconds weighted equally. All errors in ps.')
    print('Bias = LAP minus reference. SD10m and RMS10m use complete 600 s blocks.')
    for axis, (label, part) in enumerate((('QFI', m), ('HIGH1', m['high1']))):
        sources = Counter(s.sources[axis] for s in scores)
        print(f"{label:6} precision {len(part['curves']['ALL'])}  provisional "
              f"{len(part.get('provisional', {}))}  offsets {len(part.get('offsets_ns', {}))}  {dict(sources)}")
    print('Group            Method          N       Bias      SD 1s    RMSE 1s Blks      SD10m     RMS10m')
    groups = [('All', scores),
              ('Last 1h', [s for s in scores if s.row.stamp > split + timedelta(hours=3)]),
              ('Both APPLIED', [s for s in scores if s.sources == ('APPLIED', 'APPLIED')]),
              ('No clamp', [s for s in scores if 'CLAMPED' not in s.sources]),
              ('LIMIT HIGH', [s for s in scores if s.row.servo == 'LIMIT HIGH']),
              ('LOCKED', [s for s in scores if s.row.servo == 'LOCKED'])]
    if any(s.row.run is None for s in scores):
        groups.append(('LEARNING', [s for s in scores if s.row.run is not None]))
    for label, group in groups:
        compare(label, group, anchor)
    print('Subgroups overlap. -- means insufficient observations. No wF feasibility cut in replay.')


def run(args):
    from zpnet.shared.db import DatabaseWorkerSession
    with DatabaseWorkerSession(row_dict=True) as db:
        def read(sql, params):
            return report_db._read(sql, params, session=db, fast=args.fast)
        end, rows, counts = scan(args, read)
        split = end['stamp'] - timedelta(hours=4)
        before, m, ref_detail = snapshot(end, rows, split, read)
    ref = m['reference']

    def fmt_time(t):
        return t.astimezone(timezone.utc).isoformat()

    print(f"PHOTONS   {end['profile']}   {end['mv']:g} mV   {end['drive']}   target {end['target_q']}")
    print(f"Through {fmt_time(end['stamp'])}   detail {end['id']}   update {end['tick']}   sequence {end['seq']}")
    print(f"Split {fmt_time(split)}   freeze Rev {before.revision} seen at {fmt_time(before.stamp)} "
          f"(detail {before.detail})")
    print(f"Reference {ref['lap_ns']:.9f} ns  sequence {ref['sequence']}   archive {dict(counts)}")
    print(f"Common test input {sum(r.stamp > split and r.q is not None for r in rows)} seconds "
          f"of nominal 14400. No servo state exclusions.")
    diagnostic(rows, ref, ref_detail)
    frozen(rows, split, m, end['seq'])


def self_test():
    t = datetime(2027, 1, 1, tzinfo=timezone.utc)
    rows = [Sample(5000+i, 100+i, 80+i, t+timedelta(seconds=i), 7 if i <= 599 else 8,
                   ('a', 1, 'site'), .38, 430., 5132., 5127., 5129.5, 'LOCKED')
            for i in range(1200)]
    ref = dict(lap_ns=5130., sequence=60000)

    def study(r):
        return minutes(r, ref, 4900)[0]

    assert not study(rows[:119])
    assert study(rows[:120])[0].weight == .4
    assert not study(rows[:81] + rows[82:121])
    assert not study(rows[:60] + [s._replace(run=None) for s in rows[60:120]])
    assert len(study([rows[0]._replace(q=None)] + rows[1:180])) == 1
    assert not study([s._replace(fall=5131.5) for s in rows[:120]])
    assert study([s._replace(fall=5134.) for s in rows[:120]])[0].weight == -1.
    data = [Minute(.38, 430., -5., .4), Minute(.381, 431., -5., .6)]
    assert len(bins(data, 0)) == 1 and len(bins(data, 1)) == 2
    mean, spread, residual = cell_stats(data, [0, 1])
    assert mean == .5 and abs(spread**2 - .02) < 1e-12
    assert abs(rmse(residual.values()) - 1000) < 1e-9

    def part(key, w):
        return {'curves': {'ALL': {str(key): {'weight': {'n': 3, 'mean': w}}}}}

    model = dict(part(76, .4), high1=dict(part(430, .2), step_mv=1), seed=.33,
                 reference=ref, revision=7, sensor='q', reference_policy='FIRST_PAIRED',
                 schema='PI_PHOTONS_NOR14_CAL_V6', core_algorithm='V5',
                 q_settings=dict(threshold_mv=341, step_q=.005),
                 settings=dict(acquisition_id=1, pulse_ns=4000, cadence=1000,
                               delay_ns=4700, drive='SERVO_Q', target_q=.38))
    end = dict(profile='DracV_341', acq=1, algorithm='V5', pulse=4000, hz=1000,
               delay=4700, drive='SERVO_Q', mv=341, target_q=.38)

    def lookup(sql, params):
        assert params == ('DracV_341', 7)
        return [dict(model=model, ref_detail=4900, source_detail_id=5500)]

    split = rows[599].stamp
    before, saved, _ = snapshot(end, rows, split, lookup)
    assert before == rows[599]
    scores = list(replay(rows, split, saved))
    assert len(scores) == 600 and scores[0].row == rows[600]
    assert scores[0].errors == (2000., 0., 1000.)
    assert len(list(blocks(scores, rows[-1].seq))) == 1
    assert not list(blocks(scores[:2]+scores[3:], rows[-1].seq))
    probe = rows[-1]._replace(q=.4, high=433.)
    assert next(replay([probe], split, saved)).sources == ('CLAMPED', 'CLAMPED')
    print('photons_wf self-test passed')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--end-detail', type=int, help='inclusive campaign_detail ID (default latest LANTERN)')
    parser.add_argument('--self-test', action='store_true', help='run offline checks without PostgreSQL')
    report_db.add_read_arguments(parser)
    args = parser.parse_args()
    report_db.validate_read_arguments(parser, args)
    if args.self_test:
        self_test()
    else:
        try:
            run(args)
        except ValueError as exc:
            parser.error(str(exc))


if __name__ == '__main__':
    main()
