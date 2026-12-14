"""Read-only HIGH1/LOW1 altitude witness (no LAP or normalization inputs).

    zt photons_voltage_altitude VenturaPinos2 VenturaPinos3 --fast
    zt photons_voltage_altitude RawLegacy1 --band-m 100 --dac-v 1.78
    zt photons_voltage_altitude RawLegacy1 --temp-range 31.5 32.5 --fast

Voltage bands use one-second observations. Slopes use nonoverlapping UTC
blocks, including partial blocks with enough readings, and remove a separate
intercept for each campaign/acquisition segment. The optional controlled
comparison uses recorded BME PD and DAC voltage as linear covariates.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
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
    'snapshot_ok', photons #> '{snapshot_ok}',
    'high_sample', photons #> '{pd_out,published_high_sample}',
    'high', photons #> '{pd_out,high1_mv}',
    'nh', photons #> '{pd_out,sample_count}',
    'high_sum', photons #> '{pd_out,high_sum_counts}',
    'low', photons #> '{pd_out,low1_mv}',
    'nl', photons #> '{pd_out,low_sample_count}',
    'low_sum', photons #> '{pd_out,low_sum_counts}',
    'altitude', gnss -> 'altitude_m',
    'gnss_fresh', gnss #> '{announcement,source_fresh}',
    'gnss_mode', gnss #> '{integrity,pos_mode}',
    'pd', COALESCE(environment -> 'pd', receiver),
    'dac', laser_dac -> 'commanded_dac_v') AS p
"""


@dataclass(frozen=True)
class Sample:
    group: tuple
    stamp: float
    altitude: float
    high: float | None
    low: float | None
    temp: float | None
    dac: float | None
    pressure: float | None

    @property
    def delta(self):
        return self.high - self.low if None not in (self.high, self.low) else None


def number(value):
    if value is None or isinstance(value, bool):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def voltage(p, field, ident):
    n = p['nh' if field == 'high' else 'nl']
    v = number(p[field])
    if not n or v is None:
        return None
    total = p[field + '_sum']
    if total is not None and not math.isclose(v, total * (3300 / 4095) / n,
                                               rel_tol=0, abs_tol=1e-6):
        raise ValueError(f'detail {ident}: {field.upper()}1 differs from ADC moments')
    return v


def observations(name, rows, args):
    counts = Counter()
    out = []
    last = None
    segment = 0
    for row in rows:
        counts['scanned'] += 1
        p = json.loads(row['p']) if isinstance(row['p'], str) else row['p']
        epoch = (p['reset'], p['acquisition'])
        seq = int(p['sequence']) if p['sequence'] is not None else None
        # Sequence gaps are not grounds for throwing away the next minute.
        # Run a separate intercept after counter restart or acquisition change.
        if last is not None and (epoch != last[0] or seq is None or last[1] is None
                                 or seq <= last[1]):
            segment += 1
        last = (epoch, seq)
        altitude = number(p['altitude'])
        if p['snapshot_ok'] is False:
            counts['snapshot_not_ok'] += 1
            continue
        if altitude is None or p['gnss_fresh'] is False or p['gnss_mode'] == 'TO':
            counts['missing_stale_or_fixed_altitude'] += 1
            continue
        if p['gnss_fresh'] is None:
            counts['gnss_freshness_not_recorded'] += 1
        hi = voltage(p, 'high', row['id']) if p['high_sample'] in (None, 1) else None
        lo = voltage(p, 'low', row['id'])
        if hi is None and lo is None:
            counts['no_voltage_samples'] += 1
            continue
        pd = p['pd'] or {}
        age = number(pd.get('age_ms'))
        fresh = (pd.get('status') == 'OK' and pd.get('stale') is not True
                 and age is not None and 0 <= age <= 3000
                 and pd.get('source') in (None, 'PI.I2C1.BME280.0x77'))
        temp = number(pd.get('raw_temperature_c')) if fresh else None
        pressure = number(pd.get('pressure_hpa')) if fresh else None
        dac = number(p['dac'])
        if args.dac_v is not None and (dac is None or abs(dac - args.dac_v) > args.dac_tolerance):
            counts['dac_filter'] += 1
            continue
        if args.temp_range is not None and (temp is None or not
                                             args.temp_range[0] <= temp <= args.temp_range[1]):
            counts['temperature_filter'] += 1
            continue
        # A published UTC identity is required for time-block fits.
        dt = datetime.fromisoformat(p['time'].replace('Z', '+00:00'))
        if dt.tzinfo is None:
            raise ValueError(f"detail {row['id']}: publication UTC lacks a timezone")
        out.append(Sample((name, segment), dt.timestamp(), altitude, hi, lo, temp, dac, pressure))
        counts['used'] += 1
        counts['HIGH1'] += hi is not None
        counts['LOW1'] += lo is not None
        counts['paired'] += hi is not None and lo is not None
        counts['fresh_PD'] += temp is not None
        counts['DAC'] += dac is not None
    return out, counts


def known(rows, key):
    return [v for r in rows if (v := getattr(r, key)) is not None]


def cell(values, decimals=3):
    return f'{st.fmean(values):.{decimals}f}' if values else '--'


def voltage_cell(values):
    sd = f'{st.stdev(values):.2f}' if len(values) > 1 else '--'
    return f'{cell(values, 2)}/{sd}'


def altitude_bands(rows, width):
    bands = defaultdict(list)
    for r in rows:
        bands[math.floor(r.altitude / width)].append(r)
    print('Altitude m         N hi/lo/pair    HIGH1 mean/SD    LOW1 mean/SD    DELTA mean/SD   PD C    hPa    DAC min..max V')
    for index, group in sorted(bands.items()):
        h, l, d = (known(group, k) for k in ('high', 'low', 'delta'))
        dac = known(group, 'dac')
        dac_text = f'{min(dac):.6f}..{max(dac):.6f}' if dac else '--'
        print(f'{index*width:6g}..{(index+1)*width:<6g}'
              f' {len(h):5d}/{len(l):5d}/{len(d):5d}'
              f' {voltage_cell(h):>16} {voltage_cell(l):>15} {voltage_cell(d):>15}'
              f' {cell(known(group, "temp"), 2):>7} {cell(known(group, "pressure"), 1):>7} {dac_text}')


def blocks(rows, field, seconds, minimum, controlled=False):
    """Average equal-weight seconds in each UTC block; never cross a segment."""
    groups = defaultdict(list)
    for r in rows:
        y = getattr(r, field)
        if y is None or (controlled and None in (r.temp, r.dac)):
            continue
        groups[(r.group, math.floor(r.stamp / seconds))].append(r)
    result = []
    for (group, _), members in groups.items():
        if len(members) < minimum:
            continue
        x = st.fmean(r.altitude for r in members) / 1000
        y = st.fmean(getattr(r, field) for r in members)
        if controlled:
            result.append((group, x, y, st.fmean(r.temp for r in members),
                           st.fmean(r.dac for r in members)))
        else:
            result.append((group, x, y))
    return result


def dot(a, b):
    return math.fsum(x*y for x, y in zip(a, b))


def centered(data, col):
    """Campaign/segment fixed intercepts; do not confuse run offsets with altitude."""
    groups = defaultdict(list)
    for r in data:
        groups[r[0]].append(r[col])
    means = {k: st.fmean(v) for k, v in groups.items()}
    return [r[col] - means[r[0]] for r in data]


def residual(v, basis):
    for q in basis:
        scale = dot(v, q)
        v = [x-scale*y for x, y in zip(v, q)]
    return v


def fit(data, min_span, controlled=False):
    """Return descriptive altitude slope and partial correlation, or no estimate."""
    if len(data) < 5:
        return None
    groups = defaultdict(list)
    for r in data:
        groups[r[0]].append(r[1])
    span = 1000 * max(max(v)-min(v) for v in groups.values())
    if span < min_span:
        return None
    x, y = centered(data, 1), centered(data, 2)
    xx = dot(x, x)
    if xx <= 0:
        return None
    basis = []
    if controlled:
        # Remove the nuisance subspace without imposing any correction on HIGH1
        # or LOW1 in storage. Constant/redundant controls have no independent axis.
        for col in (3, 4):
            v = centered(data, col)
            length = math.sqrt(dot(v, v))
            if length == 0:
                continue
            v = residual([z/length for z in v], basis)
            length = math.sqrt(dot(v, v))
            if length > 1e-8:
                basis.append([z/length for z in v])
    rx, ry = residual(x, basis), residual(y, basis)
    rx2, ry2 = dot(rx, rx), dot(ry, ry)
    free_sd = 1000 * math.sqrt(rx2/len(data))
    # If altitude is effectively determined by the controls, an adjusted
    # coefficient would amplify noise and does not establish a separate effect.
    if (rx2 <= 0 or free_sd < min_span/4 or rx2/xx < .01
            or len(data) <= len(groups) + len(basis) + 1):
        return None
    xy = dot(rx, ry)
    # Constant DELTA can acquire tiny binary rounding residuals from H-L.
    # Do not give those a spurious correlation coefficient.
    corr = xy/math.sqrt(rx2*ry2) if ry2 > len(data)*1e-18 else None
    return xy/rx2, corr, span, free_sd


def show_fit(result):
    if result is None:
        return 'insufficient independent altitude variation'
    slope, corr, span, free_sd = result
    return (f'{slope:+.3f} mV/km  r={corr:+.3f}' if corr is not None
            else f'{slope:+.3f} mV/km  r=--') + f'  span={span:.0f}m residual-alt-SD={free_sd:.1f}m'


def slopes(rows, args):
    print(f'Altitude associations (equal-weight {args.block_seconds}s block means; '
          f'>={args.min_block_rows} observations/block)')
    for field, label in (('high', 'HIGH1'), ('low', 'LOW1'), ('delta', 'DELTA')):
        raw = blocks(rows, field, args.block_seconds, args.min_block_rows)
        joint = blocks(rows, field, args.block_seconds, args.min_block_rows, controlled=True)
        print(f'  {label:5s} raw       N={len(raw):5d}  {show_fit(fit(raw, args.min_alt_span_m))}')
        print(f'        matched    N={len(joint):5d}  {show_fit(fit(joint, args.min_alt_span_m))}')
        print(f'        PD/DAC adj N={len(joint):5d}  {show_fit(fit(joint, args.min_alt_span_m, True))}')
    print('HIGH1 and LOW1 may have different coverage; DELTA always uses paired seconds.')
    paired = [r for r in rows if r.delta is not None]
    if paired:
        # Compare both slopes on exactly the same rows and blocks as DELTA.
        for field in ('high', 'low'):
            data = blocks(paired, field, args.block_seconds, args.min_block_rows)
            print(f'  paired {field.upper()}1 N={len(data):5d}  {show_fit(fit(data, args.min_alt_span_m))}')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('campaigns', nargs='+')
    parser.add_argument('--band-m', type=float, default=250, help='altitude band width in meters')
    parser.add_argument('--block-seconds', type=int, default=60)
    parser.add_argument('--min-block-rows', type=int, default=5)
    parser.add_argument('--min-alt-span-m', type=float, default=100)
    parser.add_argument('--dac-v', type=float, help='optional fixed DAC voltage selection')
    parser.add_argument('--dac-tolerance', type=float, default=.0001)
    parser.add_argument('--temp-range', nargs=2, type=float, metavar=('MIN_C', 'MAX_C'))
    add_read_arguments(parser)
    args = parser.parse_args(argv[1:])
    validate_read_arguments(parser, args)
    if (len(set(args.campaigns)) != len(args.campaigns)
            or not 1 <= args.min_block_rows <= args.block_seconds
            or not all(math.isfinite(v) and v > 0 for v in (args.band_m, args.min_alt_span_m, args.dac_tolerance))
            or (args.dac_v is not None and not math.isfinite(args.dac_v))
            or (args.temp_range is not None and
                (not all(map(math.isfinite, args.temp_range)) or args.temp_range[0] > args.temp_range[1]))):
        parser.error('check campaign names, band/span, block size and optional filters')
    pooled = []
    print('PHOTONS HIGH1 / LOW1 vs GNSS altitude — READ ONLY')
    print('No timing or accepted-LAP criteria. Missing LOW1 does not exclude HIGH1.')
    print(f'Filters: DAC={args.dac_v if args.dac_v is not None else "all"} '
          f'PD temperature={args.temp_range if args.temp_range is not None else "all"}')
    for name in args.campaigns:
        rows, counts = observations(name, campaign_rows(name, PROJECTION, args, include_laser_dac=True,
                                                        include_gnss=True), args)
        print(f'\n{name}: {dict(counts)}')
        if not rows:
            print('No usable voltage/altitude observations.')
            continue
        altitude_bands(rows, args.band_m)
        slopes(rows, args)
        pooled.extend(rows)
    if len(args.campaigns) > 1 and pooled:
        print('\nPOOLED WITHIN-CAMPAIGN / ACQUISITION ASSOCIATIONS (not pooled voltage levels)')
        slopes(pooled, args)
    print('\nRaw bands and slopes are descriptive, not normalized measurements.')
    print('PD/DAC adj is an observational partial slope, not a causal correction.')
    print('DAC servo feedback, pressure, thermal lag, optical configuration, and time drift may confound it.')
    print('Adjacent observations/blocks can be correlated; no IID significance claims.')
    return 0 if pooled else 2


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
