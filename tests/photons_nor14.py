"""Read-only NOR14 paired-edge characterization for stationary R500 campaigns.

    zt photons_nor14 --self-test
    zt photons_nor14 --live 10
    zt photons_nor14 NOR14Heat1 --fast
    zt photons_nor14 NOR14Heat1 --sensor pd --csv > nor14.csv

Use the same threshold, optical path and fixed DAC throughout the cycle.
The Pi stores photons.nor14 in campaign_detail alongside both thermal sensors.
R and F are paired edge intervals relative to their respective MOD writes.
They have different electronic delays. Compare movement, not absolute offsets.
No fitting, hardware commands, DB writes or changes to the published LAP.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
import json
import math
import socket
import statistics as st
import sys
import time

if __package__:
    from . import photons_sd_analyzer as sd
else:
    import photons_sd_analyzer as sd


SCHEMA = 'NOR14_GPIO_BRACKET_V1'
LOSS = ('low_first', 'timeout', 'wide', 'tx_outlier')
# Same paged, read-only scan and fixed campaign ID ceiling as photons_sd_analyzer.
# Keep the wire moments as JSON integers so covariance survives subtraction.
PROJECTION = """
WITH page AS MATERIALIZED (
    SELECT id, ts, campaign, sequence, payload FROM campaign_detail
     WHERE campaign_type='LANTERN' AND campaign=%s AND id>%s AND id<=%s
     ORDER BY id LIMIT %s
), unpacked AS MATERIALIZED (
    SELECT page.id, page.ts, page.campaign AS name, page.sequence, d.*
    FROM page CROSS JOIN LATERAL jsonb_to_record(page.payload) AS d(
        schema jsonb, campaign jsonb, photons jsonb, nor12r jsonb, laser_dac jsonb,
        rtd jsonb, environment jsonb, context_timing jsonb, gnss jsonb)
)
SELECT id, ts, name, sequence, schema #>> '{}' AS report_schema,
       campaign->>'campaign_id' AS campaign_id,
       photons->'nor14' AS edge, photons->>'fragment_period_ns' AS period,
       photons->>'snapshot_ok' AS snapshot, photons->>'fragment_elapsed_ms' AS elapsed_ms,
       photons #>> '{stats,update_count}' AS upd, photons #>> '{stats,reset_count}' AS reset,
       photons #>> '{stats,acquisition_id}' AS acq,
       photons #>> '{core,input_count}' AS inp, photons #>> '{core,dwt_cycles_per_second}' AS cps,
       photons #>> '{core,input_mean_ns}' AS input_mean,
       photons #>> '{race,pulse_ns}' AS pulse, photons #>> '{race,pulse_changes_this_fragment}' AS changes,
       photons #>> '{race,applied_laps_per_second}' AS cadence,
       photons #>> '{race,flight_ns,n}' AS raw_n, photons #>> '{race,flight_ns,mean}' AS raw,
       photons #>> '{voltage_normalization,model_id}' AS model,
       photons #>> '{voltage_normalization,adjustment_ns}' AS adjustment,
       nor12r->>'model' AS pi_model, nor12r->>'adjustment_ns' AS pi_adjustment,
       laser_dac->>'state' AS dac_state, laser_dac->>'commanded_code' AS dac,
       laser_dac->>'write_count' AS writes, laser_dac->>'mode' AS dac_mode,
       photons #>> '{pd_out,high_delay_target_ns}' AS target,
       photons #>> '{pd_out,high1_mv}' AS high, photons #>> '{pd_out,low1_mv}' AS low,
       photons #>> '{pd_out,sample_count}' AS high_n, photons #>> '{pd_out,low_sample_count}' AS low_n,
       context_timing AS timing, rtd, environment->'pd' AS pd,
       environment #>> '{out,temperature_c}' AS outside, gnss->>'altitude_m' AS altitude
FROM unpacked ORDER BY id
"""


def fmt(v, digits=3):
    return 'n/a' if v is None else f'{v:.{digits}f}'


def moments(b):
    """Exact centered integer numerators. F2 uses half cycles, M uses quarter cycles."""
    n, cps = b['n'], b['cps']
    if not n or cps <= 0 or not (0 <= b['short_n'] <= n):
        raise ValueError('invalid NOR14 count, phase count or DWT rate')
    k = 1e9 / cps
    r, f, tx = b['r'], b['f2'], b['tx']
    rx = f - 2*r + 2*tx
    vr = n*b['rr'] - r*r
    vf = n*b['ff4'] - f*f
    cov = n*b['rf2'] - r*f
    vt, vw = n*b['tx_sq'] - tx*tx, n*b['rx2_sq'] - rx*rx
    if (min(vr, vf, vt, vw) < 0 or cov*cov > vr*vf or
            not b['rx2_min']*n <= rx <= b['rx2_max']*n):
        raise ValueError('inconsistent NOR14 joint moments')

    def sigma(numerator, units=1):
        return k / units * math.sqrt(numerator / (n*(n-1))) if n > 1 else None

    a = b['short_n']
    short_diff = b['short_rx2'] - 2*b['short_tx']
    # Two interleaved polling schedules. Watch for a *changing* difference.
    phase = None
    if 0 < a < n:
        phase = k/2 * (short_diff/a - (f-2*r-short_diff)/(n-a))
    return dict(rise_ns=k*r/n, fall_ns=k*f/(2*n), mid_ns=k*(2*r+f)/(4*n),
                diff_ns=k*(f-2*r)/(2*n), tx_ns=k*tx/n, rx_ns=k*rx/(2*n),
                rise_sd_ns=sigma(vr), fall_sd_ns=sigma(vf, 2),
                mid_sd_ns=sigma(4*vr+vf+4*cov, 4), diff_sd_ns=sigma(4*vr+vf-4*cov, 2),
                tx_sd_ns=sigma(vt), rx_sd_ns=sigma(vw, 2),
                corr_rf=cov/math.sqrt(vr*vf) if vr and vf else None,
                bracket_ns=k*b['span']/n, max_bracket_ns=k*b['span_max'],
                rx_min_ns=k*b['rx2_min']/2, rx_max_ns=k*b['rx2_max']/2,
                short_n=a, phase_gap_ns=phase)


def live(count):
    """Observe the ordinary tap only. No RPC or per-race traffic."""
    total = Counter()
    prior = None
    print(' seq  pairs/input   R ns      F ns      M ns     TX ns   RX ns   bracket ns  LOW_FIRST TIMEOUT WIDE TX_OUT')
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(8)
        sock.connect('/tmp/zpnet_pubsub_tap.sock')
        sock.sendall(b'{"type":"set_topics","topics":["PHOTONS_FRAGMENT"]}\n')
        with sock.makefile('rb') as stream:
            deadline = time.monotonic()+8
            while count:
                if time.monotonic() > deadline:
                    raise TimeoutError('waiting for a PHOTONS_FRAGMENT')
                line = stream.readline()
                if not line:
                    raise ConnectionError('PUBSUB tap disconnected')
                msg = json.loads(line)
                if msg.get('type') != 'publish' or msg['topic'] != 'PHOTONS_FRAGMENT':
                    continue
                f = msg['payload']
                ph, seq = f['photons'], f['sequence']
                b = ph.get('nor14')
                if not b or b.get('schema') != SCHEMA or not b['enabled']:
                    raise ValueError('NOR14 absent or off. Check firmware and tc photons nor14')
                if ph['race']['pulse_ns'] != 500 or ph['race']['pulse_changes_this_fragment']:
                    raise ValueError('expected a fixed 500 ns pulse')
                if prior is not None and seq != prior+1:
                    raise ValueError(f'fragment gap {prior} to {seq}')
                prior = seq
                if b['changes']:
                    print(f'{seq} transition skipped')
                    continue
                deadline = time.monotonic()+8
                if b['n'] + sum(b[k] for k in LOSS) > b['input']:
                    raise ValueError(f'inconsistent counts in fragment {seq}')
                stats = moments(b) if b['n'] else {}
                print(f"{seq:5} {b['n']:5}/{b['input']:<5}" +
                      ''.join(f'{fmt(stats.get(x)):>10}' for x in
                              ('rise_ns','fall_ns','mid_ns','tx_ns','rx_ns','bracket_ns')) +
                      ''.join(f'{b[x]:8}' for x in LOSS), flush=True)
                total.update({key:b[key] for key in ('n','input',*LOSS)})
                count -= 1
    print(f"Paired {total['n']:,}/{total['input']:,} pre-CORE returns. "
          "RX and bracket are software observations.")
    if total['n'] < total['input']:
        print(f"Pair yield {100*total['n']/total['input']:.3f}%. Inspect missing pairs before a long run.")
    return 0 if total['n'] else 1


def temperature(row, key):
    item, timing = row.get(key), row.get('timing')
    if not item or item.get('status') != 'OK' or not timing:
        return None
    if key == 'pd' and item.get('source') != 'PI.I2C1.BME280.0x77':
        return None
    age, trip, lag = item.get('age_ms'), timing.get('round_trip_ms'), timing.get('context_after_ingress_ms')
    if (None in (age, trip, lag) or not 0 <= trip <= 500 or not 0 <= lag <= 1500
            or not 0 <= age <= 3000-trip):
        return None
    return sd.num(item.get('raw_temperature_c'))


def exclusion(row):
    b = row['edge']
    if row['report_schema'] != 'PHOTONS_V1' or not b:
        return 'no_nor14'
    if b['schema'] != SCHEMA or b['population'] != 'POST_SEED_PRE_CORE':
        return 'other_population'
    if not b['enabled'] or b['changes']:
        return 'mode_transition_or_off'
    if (row['snapshot'] != 'true' or int(row['period']) != 1_000_000_000 or
            any(row[k] is None for k in ('campaign_id','sequence','upd','reset','acq'))):
        return 'incomplete_identity_or_cadence'
    if (int(row['acq']) != 0x52353030 or row['model'] != 'RAW_FLIGHT_V1'
            or row['pi_model'] != 'RAW' or sd.num(row['adjustment']) != 0
            or sd.num(row['pi_adjustment']) != 0):
        return 'not_raw500'
    if int(row['pulse']) != 500 or int(row['changes']):
        return 'pulse_change'
    if row['dac_state'] != 'CONFIGURED' or row['dac'] != '45875':
        return 'not_fixed_drive'
    if (b['input'] != int(row['inp']) or b['cps'] != int(row['cps']) or
            b['n'] + sum(b[x] for x in LOSS) > b['input']):
        raise ValueError(f"inconsistent NOR14 counts or DWT scale at id {row['id']}")
    if not b['n']:
        return 'no_pairs'
    return None


def decode(row, weight):
    b = row['edge']
    p = moments(b)
    high, low = sd.num(row['high']), sd.num(row['low'])
    raw = sd.num(row['raw'])
    input_mean = sd.num(row['input_mean'])
    result = dict(id=row['id'], db_ts=str(row['ts']), campaign=row['name'],
                  campaign_id=row['campaign_id'], sequence=int(row['sequence']), update=int(row['upd']),
                  reset=row['reset'], cadence=row['cadence'], high_delay_ns=row['target'],
                  dac_code=row['dac'], dac_mode=row['dac_mode'], dac_writes=row['writes'],
                  elapsed_ms=row['elapsed_ms'], cps=b['cps'], pairs=b['n'], inputs=b['input'],
                  yield_pct=100*b['n']/b['input'], raw_n=int(row['raw_n']), raw_ns=raw,
                  pairing_shift_ns=p['rise_ns']-input_mean if input_mean is not None else None,
                  paired_minus_raw_ns=p['rise_ns']-raw if raw is not None else None,
                  **{x:b[x] for x in LOSS}, **p,
                  rtd_c=temperature(row,'rtd'), pd_c=temperature(row,'pd'),
                  outside_c=sd.num(row['outside']), altitude_m=sd.num(row['altitude']),
                  high_n=row['high_n'], low_n=row['low_n'], high_mv=high, low_mv=low,
                  swing_mv=high-low if None not in (high,low) else None)
    if weight is not None:
        result.update(fall_weight=weight, candidate_ns=p['rise_ns'] + weight*p['diff_ns'])
    return result


def regime(x):
    return tuple(x[k] for k in ('campaign','campaign_id','reset','cadence','high_delay_ns',
                                 'dac_code','dac_mode','dac_writes'))


def slope(xs, ys):
    if len(xs) < 3 or min(xs) == max(xs):
        return None
    x0, y0 = st.fmean(xs), st.fmean(ys)
    return (sum((x-x0)*(y-y0) for x,y in zip(xs,ys)) /
            sum((x-x0)**2 for x in xs))


def column(rows, key):
    return [r[key] for r in rows if r[key] is not None]


def block(rows, sensor, deadband, metrics):
    # Equal seconds. Within each second both edges share the exact same shots.
    xs = column(rows, sensor)
    change = slope(range(len(rows)), xs) * 60
    direction = 'warming' if change > deadband else 'cooling' if change < -deadband else 'steady'
    out = dict(temp=st.fmean(xs), direction=direction, first=rows[0]['sequence'], last=rows[-1]['sequence'])
    for key in metrics:
        ys = column(rows, key)
        complete = len(ys) == len(rows)
        out[key] = st.fmean(ys) if complete else None
        out[key+'_sd'] = st.stdev(ys) if complete else None
    return out


def make_blocks(rows, sensor, seconds, deadband, metrics, losses):
    buf = []
    for r in rows:
        if r[sensor] is None:
            losses['no_fresh_'+sensor] += 1
            losses['partial_seconds'] += len(buf)
            buf.clear()
            continue
        if buf and (r['sequence'] != buf[-1]['sequence']+1 or r['update'] != buf[-1]['update']+1):
            losses['partial_seconds'] += len(buf)
            buf.clear()
        buf.append(r)
        if len(buf) == seconds:
            yield block(buf, sensor, deadband, metrics)
            buf.clear()
    losses['partial_seconds'] += len(buf)


def matched(blocks, key):
    # Interpolate both legs to identical temperatures. A common-bin mean
    # would report a false gap even for linear, perfectly reversible drift.
    # Only use adjacent, complete blocks of the same leg, at most 1 C apart.
    grid = defaultdict(lambda: defaultdict(list))
    for a,b in zip(blocks, blocks[1:]):
        leg = a['direction']
        if (leg == 'steady' or leg != b['direction'] or a['last']+1 != b['first']
                or a[key] is None or b[key] is None):
            continue
        lo, hi = sorted((a,b), key=lambda item:item['temp'])
        delta = hi['temp'] - lo['temp']
        if not 0 < delta <= 1.000000001:
            continue
        for i in range(math.ceil(lo['temp']*4), math.floor(hi['temp']*4)+1):
            u = (i/4-lo['temp'])/delta
            grid[i][leg].append(lo[key]+u*(hi[key]-lo[key]))
    diffs = [abs(st.fmean(point['warming']) - st.fmean(point['cooling']))
             for point in grid.values() if point['warming'] and point['cooling']]
    return len(diffs), st.fmean(diffs) if diffs else None


def fit(blocks, key, direction, axis='temp'):
    group = [b for b in blocks if b['direction'] == direction
             and b[key] is not None and b[axis] is not None]
    return slope(column(group, axis), column(group, key))


def summary(rows, args):
    first, last = rows[0], rows[-1]
    total = sum(column(rows,'inputs'))
    n = sum(column(rows,'pairs'))
    gaps = sum(a['sequence']+1 != b['sequence'] or a['update']+1 != b['update']
               for a,b in zip(rows,rows[1:]))
    print(f"\n{first['campaign']} #{first['campaign_id']}  seq {first['sequence']}..{last['sequence']}"
          f"  reset {first['reset']}  cadence {first['cadence']}/s  HIGH_DELAY {first['high_delay_ns']} ns"
          f"  DAC {first['dac_code']} ({first['dac_mode']}, writes={first['dac_writes']})")
    print(f'{len(rows):,} seconds, {gaps} gaps, {n:,}/{total:,} pairs ({100*n/total:.3f}%)')
    dropped = {key:sum(column(rows,key)) for key in LOSS}
    print('Unpaired:', *[f'{k}={v:,}' for k,v in dropped.items()],
          f'other/seed={total-n-sum(dropped.values()):,}')
    for key in ('rtd_c','pd_c','high_mv','low_mv','swing_mv','yield_pct',
                'tx_ns','rx_ns','bracket_ns','phase_gap_ns','pairing_shift_ns','paired_minus_raw_ns'):
        vals = column(rows,key)
        if vals:
            print(f'{key:22} mean {st.fmean(vals):10.4f}  range {min(vals):10.4f} .. {max(vals):10.4f}'
                  f'  seconds={len(vals)}')
        else:
            print(f'{key:22} unavailable')
    print(f"Max bracket including wide rejects {max(column(rows,'max_bracket_ns')):.3f} ns."
          f"  Minimum pairs/second {min(column(rows,'pairs')):,}.")
    print('Median within-second SD (ns):', *[
        f"{k}={fmt(st.median(v))}" for k in ('rise','fall','mid','diff')
        if (v := column(rows,k+'_sd_ns'))])
    metrics = ['rise_ns','fall_ns','mid_ns','diff_ns','raw_ns','pairing_shift_ns','paired_minus_raw_ns',
               'tx_ns','rx_ns','bracket_ns','phase_gap_ns']
    if args.fall_weight is not None:
        print(f'Fixed offline comparison: F weight {args.fall_weight:g}, R weight {1-args.fall_weight:g}')
        metrics.insert(3, 'candidate_ns')
    lost = Counter()
    optical = ['yield_pct','high_mv','low_mv','swing_mv']
    blocks = list(make_blocks(rows, args.sensor+'_c', args.block, args.deadband, metrics+optical, lost))
    print(f"Complete {args.block} s blocks by {args.sensor.upper()} (deadband ±{args.deadband:g} C/min):",
          dict(Counter(b['direction'] for b in blocks)), 'omitted seconds:', dict(+lost))
    if not blocks:
        print('Insufficient contiguous data for thermal comparison.')
        return False
    for direction in ('warming', 'cooling', 'steady'):
        ts = [b['temp'] for b in blocks if b['direction'] == direction]
        if ts:
            print(f'{direction:8} {len(ts):4} blocks  {min(ts):.3f} .. {max(ts):.3f} C')
    print('Times in ps. Slopes use block means. Quiet SD is the median within steady blocks.')
    print('Gap is mean |warming - cooling| on a shared 0.25 C grid, interpolated within legs.')
    print('Range uses all complete blocks. Grid points are not independent observations.')
    print('                             ps/C      ps/C         ps          ps       ps')
    print('                       warming    cooling    quiet SD       range      gap   pts')
    for key in metrics:
        v = column(blocks, key)
        quiet = [b[key+'_sd'] for b in blocks if b['direction']=='steady' and b[key] is not None]
        count, diff = matched(blocks, key)
        values = (fit(blocks,key,'warming'), fit(blocks,key,'cooling'),
                  st.median(quiet) if quiet else None, max(v)-min(v) if v else None, diff)
        print(f"{key.removesuffix('_ns'):19}" +
              ''.join(f'{fmt(None if x is None else x*1000,2):>11}' for x in values) + f'{count:6}')
    print('Quality and optical witnesses: slope per C, warming and cooling.')
    for key in optical:
        print(f"{key:19} {fmt(fit(blocks,key,'warming')):>10} {fmt(fit(blocks,key,'cooling')):>10}")
    print('Timing vs HIGH1 minus LOW1 (ps/mV) by leg. The ADC witnesses are one-second means.')
    for key in ('rise_ns','fall_ns','mid_ns','diff_ns'):
        gains = [fit(blocks,key,d,'swing_mv') for d in ('warming','cooling')]
        print(f"{key.removesuffix('_ns'):19}" +
              ''.join(f'{fmt(None if x is None else 1000*x):>11}' for x in gains))
    quiet = [b for b in blocks if b['direction']=='steady']
    if len(quiet) >= 2:
        start, end = quiet[0], quiet[-1]
        print(f"First to last steady block {start['temp']:.3f} to {end['temp']:.3f} C,"
              f" seq {start['first']} to {end['last']}. Changes in ps:",
              *[f"{k}={1000*(end[k+'_ns']-start[k+'_ns']):.2f}" for k in ('rise','fall','mid')])
    complete = all(fit(blocks,'mid_ns',d) is not None for d in ('warming','cooling'))
    if not complete:
        print('Insufficient two-way coverage: need at least three blocks at varying temperature per leg.')
    if len(quiet) < 2:
        print('No quiet comparison. Include settled holds at both ends.')
    return complete


def analyze(source, args):
    groups, excluded, all_counts = [], Counter(), Counter()
    previous = None
    for row in source:
        b = row['edge']
        if b and b.get('schema') == SCHEMA:
            all_counts.update({k:b[k] for k in ('input','n',*LOSS)})
        reason = exclusion(row)
        if reason:
            excluded[reason] += 1
            # Excluded rows never complete a time block. A setting change
            # starts a new comparison even if the previous setting returns.
            if reason != 'no_pairs':
                previous = None
            continue
        x = decode(row, args.fall_weight)
        if (previous is None or regime(x) != regime(previous)
                or x['sequence'] <= previous['sequence'] or x['update'] <= previous['update']):
            groups.append([])
        groups[-1].append(x)
        previous = x

    out = sys.stderr if args.csv else sys.stdout
    print('NOR14 read-only. All recorded NOR14 seconds including transitions:', dict(all_counts), file=out)
    print('Excluded rows:', dict(excluded), file=out)
    if not groups:
        print('No usable pairs. Check tc photons nor14 and --live 10 before collecting data.', file=sys.stderr)
        return 1
    if args.csv:
        writer = csv.DictWriter(sys.stdout, fieldnames=['segment', *groups[0][0].keys()])
        writer.writeheader()
        for i,group in enumerate(groups,1):
            writer.writerows(dict(segment=i, **row) for row in group)
        return 0
    print('R and F are relative to their respective MOD writes. M=(R+F)/2. Diff=F-R=RX-TX.')
    print('POST_SEED_PRE_CORE pairs only. RAW is the separate published leading population.')
    print('Different capture paths can add offsets. Inspect phase gap, yield and bracket drift.')
    print('Pairing shift compares R to all pre-CORE inputs. Paired minus RAW includes any CORE cut.')
    print('No edge weight fitted. A common thermal delay in both edges survives averaging.')
    for group in groups:
        summary(group, args)
    return 0


def self_test():
    # Two returns with opposite motion and one-cycle TX variation.
    b = dict(schema=SCHEMA, population='POST_SEED_PRE_CORE', enabled=1, changes=0,
             input=2, n=2, cps=600000000, low_first=0, timeout=0, wide=0, tx_outlier=0,
             r=6100, f2=11800, rr=3000**2+3100**2, ff4=6000**2+5800**2,
             rf2=3000*6000+3100*5800, tx=601, tx_sq=300**2+301**2,
             rx2_sq=600**2+202**2, rx2_min=202, rx2_max=600,
             span=24, span_max=12, short_n=1, short_rx2=600, short_tx=300)
    p = moments(b)
    assert p['corr_rf'] == -1 and p['mid_sd_ns']==0 and p['mid_ns']==5000
    assert math.isclose(p['rx_ns']-p['tx_ns'], p['diff_ns'])
    assert math.isclose(p['phase_gap_ns'], 200*5/3)
    try:
        moments(dict(b, rf2=b['rf2']+100000))
    except ValueError:
        pass
    else:
        raise AssertionError('impossible covariance admitted')

    row = dict(id=1, ts='test', name='A', sequence=1, campaign_id='1', reset='1',
               report_schema='PHOTONS_V1', snapshot='true', period='1000000000',
               upd='1', acq=str(0x52353030), model='RAW_FLIGHT_V1', adjustment='0',
               pi_model='RAW', pi_adjustment='0', pulse='500', changes='0',
               dac_state='CONFIGURED', dac='45875', dac_mode='NOR12', writes='0',
               cadence='1000', target='4700', raw='5083', raw_n='2', high=None, low=None,
               low_n='0', high_n='0', outside=None, altitude=None, elapsed_ms='1000',
               timing=dict(round_trip_ms=10, context_after_ingress_ms=5),
               rtd=dict(status='OK',age_ms=100,raw_temperature_c=31), edge=b,
               cps='600000000', inp='2', input_mean='5083.333333333')
    assert exclusion(row) is None and decode(row, None)['high_mv'] is None
    assert exclusion(dict(row,edge=None)) and exclusion(dict(row,edge=dict(b,changes=1)))
    assert exclusion(dict(row,changes='1')) and exclusion(dict(row,dac='45874'))
    assert exclusion(dict(row,pi_adjustment='0.01')) and exclusion(dict(row,edge=dict(b,n=0)))
    assert temperature(dict(row,rtd=dict(row['rtd'],age_ms=2991)), 'rtd') is None
    assert regime(decode(row,None)) != regime(decode(dict(row,target='4800'),None))
    assert regime(decode(row,None)) != regime(decode(dict(row,reset='2'),None))
    assert decode(row,.25)['candidate_ns'] == p['rise_ns']+.25*p['diff_ns']
    for gain in (1, .5):
        series = []
        for j in range(8):
            for i in range(10):
                t = 25 + (j+i/10 if j<4 else 7-j+(9-i)/10)
                r, f = 5140 + t, 5100 - gain*t
                series.append(dict(rtd_c=t, sequence=len(series), update=len(series),
                                   rise_ns=r, fall_ns=f, mid_ns=(r+f)/2))
        keys = ['rise_ns','fall_ns','mid_ns']
        blocks = list(make_blocks(series,'rtd_c',10,.03,keys,Counter()))
        for d in ('warming','cooling'):
            assert math.isclose(fit(blocks,'mid_ns',d),(1-gain)/2,abs_tol=1e-10)
            analog = [dict(q,swing_mv=200-2*q['temp']) for q in blocks]
            assert math.isclose(fit(analog,'rise_ns',d,'swing_mv'),-.5,abs_tol=1e-10)
        points, gap = matched(blocks,'mid_ns')
        assert points == 12 and gap < 1e-10
        offset = [dict(b,mid_ns=b['mid_ns']+0.31) if b['direction']=='cooling' else b
                  for b in blocks]
        assert math.isclose(matched(offset,'mid_ns')[1], .31)
        del series[5]
        series[40]['rtd_c'] = None
        assert len(list(make_blocks(series,'rtd_c',10,.03,keys,Counter()))) == 6
    from contextlib import redirect_stdout
    from io import BytesIO, StringIO
    from unittest.mock import patch

    def message(seq, **changes):
        ph = dict(race=dict(pulse_ns=500,pulse_changes_this_fragment=0), nor14=dict(b,**changes))
        payload = dict(sequence=seq, photons=ph)
        return (json.dumps(dict(type='publish',topic='PHOTONS_FRAGMENT',payload=payload))+'\n').encode()

    with patch.object(socket,'socket') as fake, redirect_stdout(StringIO()) as output:
        tap = fake.return_value.__enter__.return_value
        tap.makefile.side_effect = [
            BytesIO(b'{"type":"hello"}\n'+message(3,changes=1)+message(4,input=3,timeout=1)+message(5)),
            BytesIO(message(6)+message(8)),
            BytesIO(message(9,n=0,timeout=2))]
        assert live(2) == 0 and 'Paired 4/5' in output.getvalue()
        try:
            live(2)
        except ValueError as ex:
            assert 'fragment gap' in str(ex)
        else:
            raise AssertionError('live fragment gap admitted')
        assert live(1) == 1
    print('PASS: NOR14 paired moments, covariance, settings, gaps, sensor age, thermal legs and live tap')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('campaign',nargs='?',help='exact LANTERN campaign name')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live',type=int,metavar='N',help='observe N fragments on the Pi tap')
    mode.add_argument('--self-test',action='store_true')
    parser.add_argument('--csv',action='store_true',help='emit unblocked one-second rows to stdout')
    parser.add_argument('--block',type=int,default=60,metavar='SECONDS')
    parser.add_argument('--sensor',choices=('rtd','pd'),default='rtd')
    parser.add_argument('--deadband',type=float,default=.03,help='direction deadband in C/min')
    parser.add_argument('--fall-weight',type=float,help='optional fixed F weight, offline comparison only')
    if '--self-test' in argv[1:]:
        parser.parse_args(argv[1:])
        self_test()
        return 0
    from zpnet.shared.report_db import add_read_arguments, validate_read_arguments
    add_read_arguments(parser)
    args = parser.parse_args(argv[1:])
    if args.block < 3 or not math.isfinite(args.deadband) or args.deadband < 0:
        parser.error('use blocks of at least three seconds and a nonnegative finite deadband')
    if args.fall_weight is not None and not 0 <= args.fall_weight <= 1:
        parser.error('--fall-weight must be in [0,1]')
    if args.live is not None and (args.live < 1 or args.campaign or args.csv):
        parser.error('use --live N alone with a positive count')
    try:
        if args.live is not None:
            return live(args.live)
        if not args.campaign:
            parser.error('supply an exact campaign name or use --live N')
        validate_read_arguments(parser,args)
        return analyze(sd.scan([args.campaign],args,projection=PROJECTION), args)
    except (ValueError, OSError, KeyError) as e:
        print(f'ERROR: {e}',file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
