"""Read-only LANTERN dropout report. Example: zt photons_dropout NOR-H2 17077"""

import argparse
from itertools import groupby
from statistics import fmean
import time
import sys

from zpnet.shared.db import DatabaseWorkerSession
from zpnet.shared.report_db import _read


ANCHOR = """
SELECT id, sequence, payload -> 'campaign' AS run
FROM campaign_detail
WHERE campaign_type = 'LANTERN' AND campaign = %s
ORDER BY id DESC LIMIT 1
"""

# Unpack only this sequence page, once per detail. No recovery or hardware RPC.
PAGE = """
SELECT d.sequence, p.campaign AS run, p.published_at_utc AS utc,
 (p.photons #>> '{stats,reset_count}')::bigint AS epoch,
 (p.photons #>> '{pd_out,high1_mv}')::float8 AS hi,
 (p.photons #>> '{pd_out,low1_mv}')::float8 AS lo,
 (p.photons #>> '{pd_out,sample_count}')::bigint AS nh,
 (p.photons #>> '{pd_out,low_sample_count}')::bigint AS nl,
 (p.pd_out_statistics #>> '{high,sd}')::float8 AS high_sd,
 (p.pd_out_statistics #>> '{low,sd}')::float8 AS low_sd,
 (p.photons #>> '{pd_out,high_start_after_entry_mean_cycles}')::float8 * 1e9
 / (p.photons #>> '{pd_out,dwt_cycles_per_second}')::float8 AS start_ns,
 (p.photons #>> '{race,rejected_excursion_this_fragment}')::bigint AS excursion,
 (p.photons #>> '{race,rejected_isr_delay_this_fragment}')::bigint AS isr,
 (p.photons #>> '{core,input_count}')::bigint AS core_in,
 (p.photons #>> '{race,attempts_this_fragment}')::bigint AS attempts,
 (p.photons #>> '{race,completed_this_fragment}')::bigint AS completed,
 (p.photons #>> '{race,missed_this_fragment}')::bigint AS missed,
 (p.photons #>> '{race,spurious_this_fragment}')::bigint AS spurious,
 (p.photons #>> '{race,spurious_early_this_fragment}')::bigint AS early,
 (p.photons #>> '{race,spurious_duplicate_this_fragment}')::bigint AS dup,
 (p.photons #>> '{race,spurious_late_this_fragment}')::bigint AS late,
 (p.photons #>> '{race,spurious_unarmed_this_fragment}')::bigint AS unarmed,
 (p.photons #>> '{race,rejected_launch_timing_this_fragment}')::bigint AS rejected,
 (p.photons #>> '{race,capture_min_ns}')::float8 AS gate,
 (p.photons #>> '{race,pulse_ns}')::float8 AS pulse,
 (p.photons #>> '{science,excluded,count_this_fragment}')::bigint AS excluded,
 (p.measurement #>> '{raw_flight_ns,n}')::bigint AS n,
 (p.measurement #>> '{raw_flight_ns,mean}')::float8 AS raw,
 (p.measurement #>> '{normalized_flight_ns,mean}')::float8 AS lap,
 (p.rtd ->> 'raw_temperature_c')::float8 AS rtd,
 (p.environment #>> '{pd,raw_temperature_c}')::float8 AS bme_pd,
 (p.environment #>> '{pi,raw_temperature_c}')::float8 AS bme_pi,
 (p.environment #>> '{out,raw_temperature_c}')::float8 AS bme_out,
 COALESCE(p.environment #>> '{pd,heater,status}', p.rtd #>> '{heater,status}') AS heater,
 COALESCE(p.environment #>> '{pd,heater,relay_on}', p.rtd #>> '{heater,relay_on}') AS relay,
 (p.optical_fan ->> 'duty_percent')::float8 AS duty,
 (p.optical_fan ->> 'rpm')::float8 AS rpm,
 (p.laser_dac ->> 'commanded_dac_v')::float8 AS dac
FROM campaign_detail d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
 schema text, campaign jsonb, published_at_utc text, photons jsonb,
 measurement jsonb, pd_out_statistics jsonb, rtd jsonb, environment jsonb, optical_fan jsonb, laser_dac jsonb)
WHERE d.campaign_type = 'LANTERN' AND d.campaign = %s AND d.id <= %s
 AND d.sequence BETWEEN %s AND %s AND p.schema = 'PHOTONS_V1'
ORDER BY d.sequence
"""


def history(campaign, sec):
    rows = {}
    with DatabaseWorkerSession(row_dict=True) as session:
        anchors = _read(ANCHOR, (campaign,), session=session)
        if not anchors:
            raise ValueError(f'No LANTERN records for {campaign}')
        anchor = anchors[0]
        run = anchor['run']
        origin = run['start_after_sequence']
        end = run['public_count']
        if anchor['sequence'] != origin + end:
            raise ValueError('Latest campaign SEC disagrees with sequence')
        if not 1 <= sec <= end:
            raise ValueError(f'SEC must be in 1..{end} for the latest run')
        first, last = max(1, sec - 599), min(end, sec + 600)
        for start in range(first, last + 1, 32):
            params = (campaign, anchor['id'], origin + start, origin + min(last, start + 31))
            tick = time.monotonic()
            page = _read(PAGE, params, session=session)
            delay = max(0.5, 4 * (time.monotonic() - tick))
            for r in page:
                label = r.pop('run')
                if label['campaign_id'] != run['campaign_id']:
                    continue
                k = r['sequence'] - origin
                if label['start_after_sequence'] != origin or label['public_count'] != k or k in rows:
                    raise ValueError(f'Inconsistent or duplicate campaign SEC {k}')
                r['delta'] = r['hi'] - r['lo'] if None not in (r['hi'], r['lo']) else None
                if not r['n']:
                    r['raw'] = r['lap'] = None
                rows[k] = r
            if start + 32 <= last:
                time.sleep(delay)
    return run['campaign_id'], first, last, rows


def show(value):
    if isinstance(value, float):
        return f'{value:.6f}'.rstrip('0').rstrip('.')
    return '?' if value is None else str(value)


def summary(rows, a, b):
    batch = [rows[k] for k in range(a, b + 1) if k in rows]
    good = sum(bool(r['n']) for r in batch)
    zero = sum(r['n'] == 0 for r in batch)
    print(f'SEC {a}..{b}  rows {len(batch)}/{b-a+1}  LAP seconds {good}  '
          f'empty {zero}  unknown {b-a+1-good-zero}')
    if not batch:
        return

    def fields(names, total=False):
        result = []
        for name in names.split():
            vals = [r[name] for r in batch if r[name] is not None]
            if not vals:
                result.append('?')
            else:
                s = str(sum(vals)) if total else f'{fmean(vals):.3f}'
                result.append(s if len(vals) == len(batch) else f'{s}@{len(vals)}')
        return '/'.join(result)

    print('  HIGH1/LOW1/delta mV', fields('hi lo delta'), 'samples', fields('nh nl', True),
          'raw/published ns', fields('raw lap'), 'RTD C', fields('rtd'),
          'duty%/RPM', fields('duty rpm'))
    print('  BME PD/PI/OUT C', fields('bme_pd bme_pi bme_out'))
    print('  mean within-second SD high/low mV', fields('high_sd low_sd'),
          'ISR entry to ADC start ns', fields('start_ns'),
          'ISR rejects/excursions/core inputs', fields('isr excursion core_in', True))
    print('  attempts/completed/missed', fields('attempts completed missed', True),
          'accepted/excluded/timing-reject', fields('n excluded rejected', True),
          'spurious', fields('spurious', True), 'early/dup/late/unarmed', fields('early dup late unarmed', True))


def report(campaign, sec, campaign_id, first, last, rows):
    print(f'{campaign} #{campaign_id}  SEC {sec}  UTC {rows.get(sec, {}).get("utc") or "?"}  '
          f'following window {last-sec}/600 SEC')
    print('Means weight seconds equally. Counts are sums. @N = N known rows. ? = unavailable.')
    for width in (600, 60, 13):
        summary(rows, max(first, sec - width + 1), sec)
    if sec in rows:
        summary(rows, sec, sec)
    if last > sec:
        summary(rows, sec + 1, last)

    def lap_state(k):
        r = rows.get(k)
        if not r or r['n'] is None:
            return '?'
        if r['n']:
            return 'LAP'
        if r['attempts'] is None:
            return 'empty, attempts ?'
        return 'no returns accepted' if r['attempts'] else 'no attempts'

    def spans(keys):
        runs = []
        for state, seconds in groupby(range(first, last + 1), keys):
            s = list(seconds)
            runs.append((s[0], s[-1], state))
        return runs

    def compact(items):
        if len(items) > 12:
            middle = min(range(len(items)), key=lambda i: abs(items[i][0] - sec))
            keep = {*range(2), *range(middle - 3, middle + 4), len(items)-2, len(items)-1}
            keep.update(i for i, (a, b, _) in enumerate(items) if a <= sec <= b)
            print(f'  {len(items)} spans, showing endpoints and spans near SEC {sec}')
            items = [v for i, v in enumerate(items) if i in keep]
        for a, b, value in items:
            print(f'  {a:>7}..{b:<7} {value}')

    print('LAP spans by SEC')
    compact(spans(lap_state))
    print('Observed settings by SEC: heater / relay / fan % / DAC V / capture minimum ns / pulse ns / reset count')
    compact(spans(lambda k: ' / '.join(show(rows.get(k, {}).get(name))
                                     for name in ('heater', 'relay', 'duty', 'dac', 'gate', 'pulse', 'epoch'))))
    print('Adjacent LAP observations: SEC, UTC, HIGH1/LOW1 mV, raw/published ns, RTD C, BME PD/PI/OUT C, heater, duty %, RPM')
    before = [k for k in rows if k <= sec and rows[k]['n']]
    after = [k for k in rows if k > sec and rows[k]['n']]
    for k in sorted({sec, *before[-1:], *after[:1]}):
        r = rows.get(k, {})
        print(' ', k, *(show(r.get(n)) for n in ('utc', 'hi', 'lo', 'raw', 'lap', 'rtd', 'bme_pd', 'bme_pi', 'bme_out', 'heater', 'duty', 'rpm')))


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaign')
    parser.add_argument('sec', type=int)
    args = parser.parse_args(argv[1:])
    print(f'Reading {args.campaign} around SEC {args.sec} in paced read-only pages...', flush=True)
    report(args.campaign, args.sec, *history(args.campaign, args.sec))
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
