"""LANTERN LOW1/HIGH1 waveform translation report (read only).

    zt photons_low_high HighLow1
    zt photons_low_high HighLow1 --threshold-mv 390
    zt photons_low_high Pinos1 ValenciaPinos1 --environment
    zt photons_low_high HighLow1 --fast
    zt photons_low_high --self-test

Only PRELAUNCH_MEDIAN3_V1 LOW1 testimony and matching current HIGH1 data
are analyzed. Every block contains 60 consecutive producer seconds with
both voltage populations and LAP. No per-race pairing is implied: LOW1
and HIGH1 are independent fragment means. Comparator threshold is an
operator-supplied constant, not a recorded instrument setting.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import math
import statistics as st
import sys

# zt uses the tests package; direct script execution also works without ZPNet.
if __package__:
    from . import photons_sd_analyzer as sd
else:
    import photons_sd_analyzer as sd

LOW_MODEL = 'PRELAUNCH_MEDIAN3_V1'
HIGH_MODEL = 'HIGH1_P0_TRIGGER_P48_COMPLETION'
CH1_HIGH = 'HIGH1_QT1_CH1_DMA'
SCALE = 3300.0 / 4095.0
VOLTAGES = ('low1', 'high1', 'swing', 'midpoint', 'low_margin', 'high_margin')
GEOMETRY = VOLTAGES + ('fraction_pct',)
SENSORS = ('rtd_c', 'pd_c', 'pi_c', 'out_c')
# Share the established bounded read-only scan, not the global SQL variable.
PROJECTION = sd.PROJECTION.replace(
    "       photons #>> '{pd_out,high1_mv}' AS high1_mv,",
    """       photons #>> '{pd_out,low_acquisition}' AS low_acquisition,
       photons #>> '{pd_out,acquisition}' AS high_acquisition,
       photons #>> '{pd_out,high_delay_target_ns}' AS high_delay_target_ns,
       photons #>> '{pd_out,low1_mv}' AS low1_mv,
       photons #>> '{pd_out,low_sample_count}' AS low1_n,
       photons #>> '{pd_out,low_sum_counts}' AS low_sum,
       photons #>> '{pd_out,low_sum_squares_counts}' AS low_squares,
       photons #>> '{pd_out,high_sum_counts}' AS high_sum,
       photons #>> '{pd_out,high_sum_squares_counts}' AS high_squares,
       photons #>> '{pd_out,high1_mv}' AS high1_mv,""", 1)


# Read the same status-qualified witnesses as the PHOTONS instrument display.
BME_FIELDS = {
    f'{sensor}_{unit}': f"CASE WHEN environment #>> '{{{sensor},status}}' = 'OK' "
                       f"THEN environment #>> '{{{sensor},{field}}}' END"
    for sensor in ('out', 'pd', 'pi')
    for field, unit in (('pressure_hpa', 'hpa'), ('humidity_pct', 'rh'))
}
ENV_PROJECTION = PROJECTION.replace(
    '       lap_scatter->', ''.join(f'       {sql} AS {key},\n' for key, sql in BME_FIELDS.items())
    + '       lap_scatter->', 1)


def adc_mean(row, lane):
    """Audit the nominal mV value against exact physical ADC moments."""
    n, total, squares = (int(row[k]) for k in
                         (lane + '1_n', lane + '_sum', lane + '_squares'))
    if (min(n, total, squares) < 0 or total > 4095*n
            or squares > 4095*total or n*squares < total*total):
        raise ValueError(f"{lane.upper()} ADC moments inconsistent at id {row['id']}")
    recorded = sd.num(row[lane + '1_mv'])
    if not n:
        if recorded is not None:
            raise ValueError(f"empty {lane.upper()} carries voltage at id {row['id']}")
        return None
    expected = total * SCALE / n
    if recorded is None or not math.isclose(recorded, expected, rel_tol=0, abs_tol=1e-6):
        raise ValueError(f"{lane.upper()} ADC mean mismatch at id {row['id']}")
    return recorded


def geometry(low, high, threshold):
    swing = high-low
    return dict(low1=low, high1=high, swing=swing, midpoint=(high+low)/2,
                low_margin=threshold-low, high_margin=high-threshold,
                fraction_pct=100*(threshold-low)/swing if swing > 0 else None)


def regime(row):
    return (*sd.identity(row), row['low_acquisition'], row['high_acquisition'],
            row.get('high_delay_target_ns'), sd.num(row['dac_v']), row['dac_mode'])


def series(rows, key):
    values = [sd.num(row[key]) for row in rows]
    return values if all(x is not None for x in values) else []


def average(xs):
    return st.fmean(xs) if xs else None


def spread(xs):
    return st.stdev(xs) if len(xs) >= 2 else None


@dataclass
class Block:
    regime: tuple
    end_id: int
    end_time: str
    values: dict
    within_sd: dict
    direction: str
    direction_delta: float | None
    outside: int
    nonpositive_swing: int
    low_votes: int
    high_samples: int


def make_block(rows, threshold, deadband):
    timing, reason = sd.make_block(rows)  # exact persisted LAP SD/SE/mean audit
    if timing is None:
        return None, reason
    per_second = [geometry(adc_mean(r, 'low'), adc_mean(r, 'high'), threshold)
                  for r in rows]
    values, within_sd = {}, {}
    for key in GEOMETRY:
        xs = series(per_second, key)
        values[key] = average(xs)
        within_sd[key] = spread(xs)
    for key in SENSORS:
        values[key] = average(series(rows, key))
    if 'out_hpa' in rows[0]:
        for key in BME_FIELDS:
            values[key] = average(series(rows, key))
        altitude = series(rows, 'altitude_m')
        values['altitude_m'] = average(altitude)
        values['alt_change_m'] = (average(altitude[-15:]) - average(altitude[:15])
                                  if altitude else None)
    values['lap_mean_ns'] = timing.features['lap_mean_ns']
    values['sd60_ps'] = timing.sd_ps
    values['race_sd_ps'] = timing.features['race_sd_ps']
    values['acceptance_pct'] = timing.features['acceptance_pct']
    values['races_per_sec'] = timing.features['races_per_sec']
    rtd = series(rows, 'rtd_c')
    # Compare the first and last 15 seconds of this block to reduce sensor noise.
    # This is a local thermal-direction label, not an inferred lag or derivative.
    delta = average(rtd[-15:])-average(rtd[:15]) if rtd else None
    direction = ('unknown' if delta is None else 'warming' if delta > deadband
                 else 'cooling' if delta < -deadband else 'flat')
    return Block(regime(rows[-1]), timing.end_id, timing.end_time, values, within_sd,
                 direction, delta,
                 sum(g['low_margin'] <= 0 or g['high_margin'] <= 0 for g in per_second),
                 sum(g['swing'] <= 0 for g in per_second),
                 sum(int(r['low1_n']) for r in rows),
                 sum(int(r['high1_n']) for r in rows)), None


def blocks_from(rows, threshold, deadband):
    blocks, losses, pending = [], Counter(), []
    for row in rows:
        # Do not interpret old scheduled LOW or infer a baseline from HIGH.
        if row['low_acquisition'] != LOW_MODEL or row['high_acquisition'] not in (HIGH_MODEL, CH1_HIGH):
            reason = 'other_or_missing_voltage_acquisition'
        elif row['high_acquisition'] == CH1_HIGH and row.get('high_delay_target_ns') is None:
            reason = 'missing_ch1_compare_target'
        else:
            decoded, reason = sd.decode(row)
            low, high = adc_mean(row, 'low'), adc_mean(row, 'high')
            if decoded is not None and (low is None or high is None):
                reason = 'empty_voltage_population'
            elif decoded is not None and sd.num(row['dac_v']) is None:
                reason = 'missing_dac_witness'
        if reason:
            losses[reason] += 1
            losses['discarded_partial_seconds'] += len(pending)
            pending = []
            continue
        if pending and (not sd.contiguous(pending[-1], row)
                        or regime(pending[-1]) != regime(row)):
            losses['chronology_or_setting_breaks'] += 1
            losses['discarded_partial_seconds'] += len(pending)
            pending = []
        pending.append(row)
        if len(pending) == sd.WINDOW:
            block, reason = make_block(pending, threshold, deadband)
            if block is None:
                losses[reason] += 1
                losses['discarded_partial_seconds'] += 1
                pending.pop(0)
            else:
                blocks.append(block)
                pending = []
    losses['discarded_partial_seconds'] += len(pending)
    return blocks, losses


def pairs(blocks, x, y):
    return [(b.values[x], b.values[y]) for b in blocks
            if b.values[x] is not None and b.values[y] is not None]


def slope(xs, ys):
    if len(xs) < 2 or min(xs) == max(xs):
        return None
    mx, my = average(xs), average(ys)
    return math.fsum((x-mx)*(y-my) for x,y in zip(xs,ys))/math.fsum((x-mx)**2 for x in xs)


def relation(blocks, x, y):
    xy = pairs(blocks, x, y)
    xs, ys = zip(*xy) if xy else ((), ())
    return (len(xs), max(xs)-min(xs) if xs else None,
            slope(xs,ys), sd.corr(xs,ys) if len(xs) >= 2 else None,
            sd.spearman(xs,ys) if len(xs) >= 2 else None)


def fmt(x, digits=3):
    return '---' if x is None else f'{x:.{digits}f}'


def coefficient_table(blocks):
    print('  SENSOR     N   SPAN C     LOW mV/C    HIGH mV/C   SWING mV/C     MID mV/C')
    for sensor in SENSORS:
        # Identical rows for all four slopes, including the direct swing slope.
        group = [b for b in blocks if b.values[sensor] is not None]
        xs = [b.values[sensor] for b in group]
        coeff = [slope(xs, [b.values[k] for b in group]) for k in VOLTAGES[:4]]
        print(f'  {sensor:8} {len(xs):5} {fmt(max(xs)-min(xs) if xs else None,4):>8} '
              + ' '.join(f'{fmt(v,5):>12}' for v in coeff))


def report_group(blocks):
    print(f'  Complete blocks={len(blocks):,}; seconds={len(blocks)*60:,}; '
          f'LOW votes={sum(b.low_votes for b in blocks):,}; HIGH samples={sum(b.high_samples for b in blocks):,}')
    print(f'  First={blocks[0].end_time}  Last={blocks[-1].end_time}')
    print(f'  Seconds with threshold outside/equal to voltage levels: {sum(b.outside for b in blocks):,}')
    print(f'  Seconds with nonpositive swing: {sum(b.nonpositive_swing for b in blocks):,}')
    print('\n  WAVEFORM POPULATIONS — equal-weight means of paired producer seconds')
    print(f'  {"METRIC":18} {"N":>6} {"MEAN":>11} {"MIN":>11} {"MAX":>11} {"SD BLOCKS":>11} {"MEDIAN SD60":>12}')
    for key in GEOMETRY + ('lap_mean_ns','sd60_ps','race_sd_ps','acceptance_pct','races_per_sec'):
        xs = [b.values[key] for b in blocks if b.values[key] is not None]
        ws = [b.within_sd[key] for b in blocks if b.within_sd.get(key) is not None]
        fields = (average(xs), min(xs) if xs else None, max(xs) if xs else None,
                  spread(xs), st.median(ws) if ws else None)
        print(f'  {key:18} {len(xs):6} ' + ' '.join(f'{fmt(v):>11}' for v in fields))
    n,span,beta,r,rho = relation(blocks,'low1','high1')
    print(f'\n  HIGH1 vs LOW1: N={n} LOW span={fmt(span)} mV slope={fmt(beta,5)} '
          f'Pearson={fmt(r)} Spearman={fmt(rho)}; pure translation predicts slope=1.')
    print('\n  TEMPERATURE COEFFICIENTS (descriptive OLS, not calibration)')
    coefficient_table(blocks)
    print('\n  THERMAL DIRECTION — first vs last 15 RTD seconds within each block')
    for direction in ('warming','cooling','flat','unknown'):
        group = [b for b in blocks if b.direction == direction]
        if not group:
            continue
        print(f'  {direction.upper()}: {len(group)} blocks; swing mean={fmt(average([b.values["swing"] for b in group]))} mV; '
              f'median LAP SD={fmt(st.median(b.values["sd60_ps"] for b in group))} ps')
        coefficient_table(group)
    print('\n  RELATIONSHIPS — Pearson / Spearman; slopes are Y per X')
    for target in ('lap_mean_ns','sd60_ps'):
        print(f'  TARGET: {target}')
        print(f'  {"PREDICTOR":18} {"N":>6} {"X SPAN":>11} {"SLOPE":>12} {"PEARSON":>10} {"SPEARMAN":>10}')
        for key in SENSORS + GEOMETRY:
            n, span, beta, r, rho = relation(blocks,key,target)
            print(f'  {key:18} {n:6} {fmt(span):>11} {fmt(beta,5):>12} {fmt(r):>10} {fmt(rho):>10}')
    print('\n  CHRONOLOGICAL WITNESSES — up to 12 recent complete blocks')
    print(f'  {"END UTC":26} {"RTD C":>8} {"LOW mV":>9} {"HIGH mV":>9} {"SWING":>9} {"FRAC %":>8} {"LAP ns":>12} {"SD ps":>8}  DIRECTION')
    for b in blocks[-12:]:
        v = b.values
        print(f'  {b.end_time[:26]:26} {fmt(v["rtd_c"]):>8} {fmt(v["low1"]):>9} {fmt(v["high1"]):>9} '
              f'{fmt(v["swing"]):>9} {fmt(v["fraction_pct"],2):>8} {fmt(v["lap_mean_ns"],6):>12} '
              f'{fmt(v["sd60_ps"],2):>8}  {b.direction}')


def environment_report(blocks):
    print('\n  ENVIRONMENT — equal-weight complete 60-second blocks')
    print('  OUT = external sensor, PD = enclosure air by spool, PI = floor under Pi.')
    print('  hPa = measured pressure, RH = relative humidity (%), altitude = GNSS metres.')
    print('  Each sensor requires 60 populated seconds per block. N shows coverage.')
    print('  Slopes per predictor unit. Correlations are descriptive; time, altitude, RH and temperature can co-vary.')
    print(f'  {"PREDICTOR":12} {"N":>5} {"MIN":>9} {"MAX":>9} {"LOW mV":>9} {"HIGH mV":>9} '
          f'{"MID mV":>9} {"SWING mV":>9} {"LAP ns":>9} {"SD ps":>10} {"r(MID)":>8}')
    for key in (*BME_FIELDS, 'altitude_m', *SENSORS):
        group = [b for b in blocks if b.values[key] is not None]
        xs = [b.values[key] for b in group]
        fields = [min(xs) if xs else None, max(xs) if xs else None]
        for target in ('low1', 'high1', 'midpoint', 'swing', 'lap_mean_ns', 'sd60_ps'):
            fields.append(slope(xs, [b.values[target] for b in group]))
        fields.append(sd.corr(xs, [b.values['midpoint'] for b in group]))
        print(f'  {key:12} {len(xs):5} ' + ' '.join(f'{fmt(x):>9}' for x in fields))

    print('\n  RETURN AT COMPARABLE PRESSURE — 10 hPa external-pressure bands')
    print('  Up/down requires >5 m GNSS change between first/last 15-second means in a block.')
    print('  Deltas are descending minus ascending block means in the same band and settings.')
    bands = defaultdict(lambda: defaultdict(list))
    for b in blocks:
        pressure, change = b.values['out_hpa'], b.values['alt_change_m']
        if pressure is not None and change is not None and abs(change) > 5:
            bands[10 * math.floor(pressure / 10)]['up' if change > 0 else 'down'].append(b)
    print('  hPa lower   N up N down    d hPa   d LOW   d HIGH   d MID  d SWING   d LAP ns')
    matched = 0
    for band, legs in sorted(bands.items()):
        if 'up' in legs and 'down' in legs:
            up, down = legs['up'], legs['down']
            deltas = [average([b.values[k] for b in down]) - average([b.values[k] for b in up])
                      for k in ('out_hpa', 'low1', 'high1', 'midpoint', 'swing', 'lap_mean_ns')]
            print(f'  {band:9} {len(up):6} {len(down):6} ' + ' '.join(f'{v:8.3f}' for v in deltas))
            matched += 1
    if not matched:
        print('  No band contained both a climbing and a descending block.')

    print('\n  ROUTE HISTORY — every complete minute, including stops and return')
    keys = ('altitude_m', 'out_hpa', 'out_rh', 'pd_rh', 'pi_rh', 'rtd_c', 'pd_c',
            'low1', 'high1', 'midpoint', 'swing', 'high_margin', 'lap_mean_ns', 'sd60_ps')
    print(f'  {"END UTC":27} ' + ' '.join(f'{key:>11}' for key in keys))
    for b in blocks:
        print(f'  {b.end_time:27} ' + ' '.join(f'{fmt(b.values[key]):>11}' for key in keys))


def report(blocks, losses, threshold, deadband, environment=False):
    print('LANTERN LOW/HIGH WAVEFORM REPORT — READ ONLY')
    print(f'Assumed comparator={threshold:.3f} mV; RTD direction deadband={deadband:.4f} C')
    print('Voltage units nominal mV; fraction_pct is mean of per-second relative positions.')
    print('LOW is the mean of prelaunch median-of-three votes; HIGH is the mean of completed ADC samples.')
    print('Only matched complete nonoverlapping 60-second LAP/LOW/HIGH populations; no per-race pairing.')
    print('Excluded:', ', '.join(f'{k}={v:,}' for k,v in sorted(losses.items()) if v) or 'none')
    groups = defaultdict(list)
    for b in blocks:
        groups[b.regime].append(b)
    for key, group in groups.items():
        name,cid,reset,acq,model,low,high,target,dac,mode = key
        print(f'\nCAMPAIGN {name}#{cid} reset={reset} acquisition={acq} model={model} DAC={dac:.6f} {mode}')
        print(f'  LOW={low} HIGH={high}')
        if high == CH1_HIGH:
            print(f'  CH1 compare target=MOD launch + {target} GNSS ns (not a measured aperture)')
        report_group(group)
        if environment:
            environment_report(group)
    if not groups:
        print('No complete new LOW1/HIGH1 populations; collect more data.')
    print('\nNotes: SD BLOCKS describes dispersion between 60-second means; MEDIAN SD60 describes within-block')
    print('dispersion of one-second voltage means, not individual ADC noise. Temperature slopes and correlations')
    print('are descriptive and serially correlated. BME PI is the local control-tower witness, not case ambient.')
    print('The physical comparator is not controlled or read by this report. Use separate campaigns for settings')
    print('changes. Fraction outside 0..100 is retained; nonpositive swing has no defined fraction. No causal claim,')
    print('calibration, or CFD arrival timestamp is inferred from the two voltage levels alone.')


def fixture(i, code, direction=1, swing=187):
    rows = []
    laps = [round((5145 + i*.001 + (j%2)*.2)*1e6) for j in range(60)]
    total, squares = sum(laps), sum(v*v for v in laps)
    s = math.sqrt((60*squares-total*total)/(60*59))/1000
    w = dict(n=60, span_seconds=60, end_update_count=i+60, start_after_update_count=i,
             mean_ns=total/60e6, sd_ps=s, se_ps=s/math.sqrt(60))
    for j,lap in enumerate(laps):
        r = dict(id=i+j+1, ts='synthetic', name='HighLow1', sequence=i+j+1,
                 report_schema='PHOTONS_V1', campaign_id=1, update_count=i+j+1,
                 reset_count=0, acquisition_id=1, model_id='RAW_FLIGHT_V1', period_ns=1_000_000_000,
                 snapshot_ok='true', races=844, lap_ns=lap/1e6, race_sd_ns=2.4, attempts=844,
                 dac_v=1.78, dac_mode='MANUAL', altitude_m=3,
                 rtd_c=28+i*.001+direction*j*.0005, pd_c=27+i*.001,
                 pi_c=31+i*.001, out_c=25+i*.001,
                 scatter_schema=sd.SCHEMA, scatter_population=sd.POPULATION,
                 scatter=w if j==59 else None,
                 low_acquisition=LOW_MODEL, high_acquisition=HIGH_MODEL)
        for lane,c,n in (('low',code,845),('high',code+swing,844)):
            r.update({lane+'1_n':n, lane+'_sum':n*c, lane+'_squares':n*c*c,
                      lane+'1_mv':round(c*SCALE,6)})
        rows.append(r)
    return rows


def self_test():
    import contextlib
    import io
    rows = fixture(0,370)+fixture(60,360,-1)+fixture(120,350,0)
    blocks, losses = blocks_from(rows,390,.005)
    assert len(blocks)==3 and not any(losses.values())
    assert [b.direction for b in blocks]==['warming','cooling','flat']
    assert all(abs(b.values['swing']-187*SCALE)<1e-6 for b in blocks)
    assert abs(relation(blocks,'low1','high1')[2]-1)<1e-6
    assert abs(relation(blocks,'rtd_c','swing')[2])<1e-4
    assert blocks[0].low_votes==60*845 and blocks[0].high_samples==60*844
    assert blocks[0].values['fraction_pct'] < blocks[-1].values['fraction_pct']
    old = [dict(r,low_acquisition=None) for r in rows[:60]]
    assert not blocks_from(old,390,.005)[0]
    scheduled = [dict(r, high_acquisition=CH1_HIGH, high_delay_target_ns='5000') for r in rows[:60]]
    assert 'AS high_delay_target_ns' in PROJECTION
    ch1_blocks, _ = blocks_from(scheduled,390,.005)
    assert len(ch1_blocks) == 1
    assert not blocks_from(rows[:30]+scheduled[30:],390,.005)[0]
    scheduled[-1]['high_delay_target_ns'] = '5100'
    assert not blocks_from(scheduled,390,.005)[0]
    scheduled[-1]['high_delay_target_ns'] = None
    assert blocks_from(scheduled,390,.005)[1]['missing_ch1_compare_target'] == 1
    assert not blocks_from(rows[:20]+rows[21:60],390,.005)[0]
    changed = rows[:30]+[dict(r,dac_v=1.79) for r in rows[30:60]]
    assert not blocks_from(changed,390,.005)[0]
    bad = [dict(rows[0],low1_mv=1)]+rows[1:60]
    try:
        blocks_from(bad,390,.005)
    except ValueError as exc:
        assert 'ADC mean mismatch' in str(exc)
    else:
        raise AssertionError('bad LOW witness accepted')
    outside,_ = blocks_from(fixture(0,510),390,.005)
    assert outside[0].outside==60 and outside[0].values['fraction_pct']<0
    zero,_ = blocks_from(fixture(0,370,swing=0),390,.005)
    assert zero[0].nonpositive_swing==60 and zero[0].values['fraction_pct'] is None
    buf=io.StringIO()
    with contextlib.redirect_stdout(buf):
        report(blocks + ch1_blocks,losses,390,.005)
    assert 'CH1 compare target=MOD launch + 5000 GNSS ns' in buf.getvalue()
    for marker in ('SWING mV/C','WARMING','COOLING','TARGET: sd60_ps','CHRONOLOGICAL WITNESSES'):
        assert marker in buf.getvalue()
    assert 'AS low_acquisition' in PROJECTION and 'AS high_squares' in PROJECTION
    # Match climbing and descending minutes at one pressure. A partial RH
    # channel must drop only its own statistic, never a waveform or route row.
    for i, row in enumerate(rows):
        row.update(dict.fromkeys(BME_FIELDS, 40))
        row['out_hpa'] = 1002 + i // 60
        row['altitude_m'] = (i if i < 60 else 119-i if i < 120 else 0)
    rows[0]['pd_rh'] = None
    enriched, _ = blocks_from(rows, 390, .005)
    assert enriched[0].values['pd_rh'] is None and enriched[1].values['pd_rh'] == 40
    assert enriched[0].values['alt_change_m'] == 45 and enriched[1].values['alt_change_m'] == -45
    assert all(ENV_PROJECTION.count(f' AS {key},') == 1 for key in BME_FIELDS)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        environment_report(enriched)
    lines = [line.split() for line in buf.getvalue().splitlines()]
    assert any(line[:2] == ['pd_rh', '2'] for line in lines)
    assert any(line[:4] == ['1000', '1', '1', '1.000'] for line in lines)
    assert sum(line[:1] == ['synthetic'] for line in lines) == 3
    print('PHOTONS LOW/HIGH: ADC moments, constant swing, translation, direction, gaps, DAC boundaries, geometry and report PASS')


def main(argv):
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('campaigns',nargs='*',help='explicit new LOW1 campaign names')
    parser.add_argument('--threshold-mv',type=float,default=390.0,help='physical comparator setting, assumed (default 390)')
    parser.add_argument('--direction-deadband-c',type=float,default=.005,help='RTD first/last 15-second mean difference deadband')
    parser.add_argument('--environment', action='store_true',
                        help='include pressure, humidity, GNSS route history and return comparisons')
    parser.add_argument('--self-test',action='store_true')
    if '--self-test' in argv[1:]:
        parser.parse_args(argv[1:])
        self_test()
        return 0
    from zpnet.shared.report_db import add_read_arguments,validate_read_arguments
    add_read_arguments(parser)
    args=parser.parse_args(argv[1:])
    validate_read_arguments(parser,args)
    if not args.campaigns or len(set(args.campaigns))!=len(args.campaigns):
        parser.error('supply one or more distinct campaign names')
    if not math.isfinite(args.threshold_mv) or not 0 <= args.threshold_mv <= 3300:
        parser.error('--threshold-mv must be finite and 0..3300')
    if not math.isfinite(args.direction_deadband_c) or args.direction_deadband_c<0:
        parser.error('--direction-deadband-c must be finite and nonnegative')
    projection = ENV_PROJECTION if args.environment else PROJECTION
    blocks,losses=blocks_from(sd.scan(args.campaigns,args,projection=projection),
                             args.threshold_mv,args.direction_deadband_c)
    report(blocks,losses,args.threshold_mv,args.direction_deadband_c,args.environment)
    return 0


if __name__=='__main__':
    raise SystemExit(main(sys.argv))
