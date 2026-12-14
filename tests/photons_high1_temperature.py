"""Read-only HIGH1 thermal sensitivity by temperature band.

zt photons_high1_temperature RawLegacy1 Overnight2 --fast
"""
import argparse
from collections import defaultdict, Counter
from datetime import datetime
import json
import math
import statistics as st
import sys

from zpnet.shared.report_db import add_read_arguments, validate_read_arguments, campaign_rows

PROJECTION = """
SELECT id, schema #>> '{}' AS report_schema, jsonb_build_object(
 'time', published_at_utc, 'sequence', sequence,
 'reset', photons #> '{stats,reset_count}',
 'acquisition', photons #> '{stats,acquisition_id}',
 'high', photons #> '{pd_out,high1_mv}',
 'n', photons #> '{pd_out,sample_count}',
 'sum', photons #> '{pd_out,high_sum_counts}',
 'pd', COALESCE(environment -> 'pd', receiver),
 'dac', laser_dac -> 'commanded_dac_v') AS p
"""


def observation(p):
    pd = p['pd'] or {}
    if (pd.get('status') != 'OK' or pd.get('stale') is True
            or pd.get('age_ms') is None or not 0 <= pd['age_ms'] <= 3000
            or not p['n'] or p['high'] is None or p['sum'] is None
            or p['dac'] is None or pd.get('raw_temperature_c') is None
            or p['reset'] is None or p['acquisition'] is None):
        return None
    t, h, dac = map(float, (pd['raw_temperature_c'], p['high'], p['dac']))
    if not all(map(math.isfinite, (t, h, dac))):
        return None
    if not math.isclose(h, p['sum'] * 3300 / (4095 * p['n']), abs_tol=1e-6, rel_tol=0):
        raise ValueError('HIGH1 does not match ADC moments')
    stamp = datetime.fromisoformat(p['time'].replace('Z', '+00:00')).timestamp()
    return (int(p['sequence']), stamp, (p['reset'], p['acquisition'], dac), t, h)


def slope(points):
    x, y = zip(*points)
    mx, my = st.fmean(x), st.fmean(y)
    xx = sum((v-mx)**2 for v in x)
    return sum((a-mx)*(b-my) for a,b in points)/xx if xx else None


def collect(rows, width, seconds, min_span):
    bands = defaultdict(list)
    group = []
    previous = None
    counts = Counter()
    for p in rows:
        counts['rows'] += 1
        r = observation(p)
        if r is None:
            counts['excluded'] += 1
            group = []
            previous = None
            continue
        band = math.floor(r[3]/width)
        if previous and (r[0] != previous[0]+1 or not 0 < r[1]-previous[1] < 3
                         or r[2] != previous[2] or band != math.floor(previous[3]/width)):
            group = []
        group.append(r)
        previous = r
        if len(group) == seconds:
            # Nonoverlapping local blocks; no slope across DAC changes, gaps,
            # acquisition epochs or temperature bands. Equal weight per second.
            x = [v[3] for v in group]
            y = [v[4] for v in group]
            span = max(x)-min(x)
            # Average consecutive ten-second observations before fitting.
            points = [(st.fmean(x[i:i+10]), st.fmean(y[i:i+10]))
                      for i in range(0, seconds, 10)]
            bx = [v[0] for v in points]
            beta = slope(points) if max(bx)-min(bx) >= min_span else None
            bands[band].append((st.stdev(y), st.stdev(x), beta, span, st.fmean(y)))
            counts['blocks'] += 1
            group = []
    return bands, counts


def report(label, bands, width):
    print('\n' + label)
    print('BME PD C       blocks  slope N   HIGH1 mV   HIGH1 SD   TEMP SD   slope mV/C   |slope| median   |slope| IQR')
    for band, rows in sorted(bands.items()):
        slopes = [r[2] for r in rows if r[2] is not None]
        absolute = list(map(abs, slopes))
        signed = f'{st.median(slopes):+10.3f}' if slopes else '       n/a'
        magnitude = f'{st.median(absolute):14.3f}' if slopes else '           n/a'
        quartiles = st.quantiles(absolute, n=4, method='inclusive') if len(absolute) >= 4 else None
        iqr = f'{quartiles[0]:.3f}..{quartiles[2]:.3f}' if quartiles else 'n/a'
        print(f'{band*width:5.1f}..{(band+1)*width:5.1f} {len(rows):7d} {len(slopes):8d}'
              f' {st.median(r[4] for r in rows):10.3f} {st.median(r[0] for r in rows):10.3f}'
              f' {st.median(r[1] for r in rows):9.4f} {signed} {magnitude}   {iqr}')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaigns', nargs='+')
    parser.add_argument('--band-c', type=float, default=2)
    parser.add_argument('--block-seconds', type=int, default=120)
    parser.add_argument('--min-span-c', type=float, default=.1)
    add_read_arguments(parser)
    args = parser.parse_args(argv[1:])
    validate_read_arguments(parser, args)
    if (len(set(args.campaigns)) != len(args.campaigns) or not math.isfinite(args.band_c)
            or args.band_c <= 0 or not math.isfinite(args.min_span_c) or args.min_span_c <= 0
            or args.block_seconds < 30 or args.block_seconds % 10):
        parser.error('unique campaigns, positive finite band/span and block seconds >=30 divisible by 10 required')
    pooled = defaultdict(list)
    for name in args.campaigns:
        rows = (json.loads(r['p']) if isinstance(r['p'], str) else r['p']
                for r in campaign_rows(name, PROJECTION, args, include_laser_dac=True))
        bands, counts = collect(rows, args.band_c, args.block_seconds, args.min_span_c)
        print(f'{name}: {dict(counts)}')
        report(name, bands, args.band_c)
        for band, blocks in bands.items():
            pooled[band].extend(blocks)
    if len(args.campaigns) > 1:
        report('POOLED (equal block weight)', pooled, args.band_c)
    print('\nSD columns are medians of within-block sample SDs; slopes use ten-second means.')
    print('Small |slope| suggests low thermal sensitivity; n/a means insufficient temperature excitation.')
    print('Compare campaigns separately: pressure, thermal lag, optical configuration and time trends can confound slopes.')
    print('Descriptive association only; no normalization or database writes.')
    return 0 if pooled else 2


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
