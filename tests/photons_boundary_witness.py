"""Investigate a LANTERN START/FLASH_CUT LAP bookend using persisted PHOTONS.

Install in zpnet-suite/tests/ and run:
    zt photons_boundary_witness HeatTest2
    zt photons_boundary_witness HeatTest2 --before 120 --after 120

Uses ZPNet's existing psycopg/open_db configuration through the zt runner.
Read-only PostgreSQL queries; all results go to STDOUT (PuTTY).
No files, device commands, changes to firmware, or campaign mutations.
"""

from __future__ import annotations

import argparse
import math
import sys
from datetime import timezone

from zpnet.shared.db import open_db
from zpnet.shared.photons_voltage import NOR_H_WINDOWS, Q_MODELS


# Each field comes from the canonical PHOTONS_V1 campaign_detail.payload.
DETAIL_SQL = """
    SELECT id, ts, campaign, sequence,
           CASE WHEN payload ? 'nor12r'
                THEN payload #>> '{{nor12r,lap_buckets,{window},mean_lap_ns}}'
                ELSE COALESCE(payload #>> '{{photons,stats,lap_buckets,{window},mean_lap_ns}}',
                              CASE WHEN '{window}' = '60_sec' THEN payload ->> 'lap_60s_ns' END)
                END AS window_lap,
           CASE WHEN payload ? 'nor12r'
                THEN payload #>> '{{nor12r,lap_buckets,{window},sample_count}}'
                ELSE payload #>> '{{photons,stats,lap_buckets,{window},sample_count}}'
                END AS window_n,
           CASE WHEN payload ? 'nor12r' THEN payload #>> '{{nor12r,lap_ns}}'
                ELSE payload #>> '{{photons,race,flight_ns,mean}}' END AS lap1,
           payload #>> '{{measurement,raw_flight_ns,mean}}' AS raw1,
           payload #>> '{{photons,voltage_normalization,model_id}}' AS model_id,
           payload #>> '{{nor12r,model}}' AS lap_model,
           payload #>> '{{nor12r,source}}' AS lap_source,
           payload #>> '{{nor12r,reason}}' AS lap_reason,
           payload #>> '{{nor12r,lap_buckets,{window},applied_seconds}}' AS window_applied,
           payload #>> '{{nor12r,lap_buckets,{window},interpolated_seconds}}' AS window_interpolated,
           payload #>> '{{nor12r,lap_buckets,{window},clamped_seconds}}' AS window_clamped,
           payload #>> '{{nor12r,lap_buckets,{window},provisional_seconds}}' AS window_provisional,
           payload #>> '{{nor12r,lap_buckets,{window},fixed_seconds}}' AS window_fixed,
           payload #>> '{{nor12r,lap_buckets,{window},span_seconds}}' AS window_span,
           CASE WHEN payload ? 'nor12r' THEN payload #>> '{{nor12r,adjustment_ns}}'
                ELSE payload #>> '{{photons,voltage_normalization,adjustment_ns}}' END AS adj1,
           payload #>> '{{photons,pd_out,high1_mv}}' AS high1,
           payload #>> '{{laser_dac,commanded_dac_v}}' AS dac,
           payload #>> '{{photons,stats,rolling_ppb_current_sequence}}' AS rolling_sequence,
           payload #>> '{{photons,stats,rolling_ppb_checkpoint,{window},anchor,sequence}}' AS anchor_sequence
      FROM campaign_detail
     WHERE campaign_type = 'LANTERN' AND id {comparator} %s
     ORDER BY id {direction} LIMIT %s
"""


def number(value):
    return None if value is None else float(value)


def display(value, digits=3):
    return '---' if value is None else f'{number(value):,.{digits}f}'


def stamp(value):
    return value.astimezone(timezone.utc).strftime('%H:%M:%S')


def run(campaign, before, after):
    with open_db(row_dict=True) as db:
        db.execute('SET TRANSACTION READ ONLY')
        master = db.execute("""
            SELECT id, ts, campaign, active, payload
              FROM campaign_master
             WHERE campaign_type = 'LANTERN' AND campaign = %s
             ORDER BY id DESC LIMIT 1
        """, (campaign,)).fetchone()
        if master is None:
            raise ValueError(f'No LANTERN campaign named {campaign!r}')

        payload = master['payload']
        window = payload.get('lap_bookend_window', '60_sec')
        label = {'60_sec': '60-SEC', '10_min': '10-MIN', '60_min': '1-HOUR'}[window]
        boundary_sequence = int(payload['start_after_sequence'])
        saved_start = number(payload['start_lap_ns'])
        first = db.execute("""
            SELECT id, sequence, ts FROM campaign_detail
             WHERE campaign_type = 'LANTERN' AND campaign = %s
             ORDER BY id ASC LIMIT 1
        """, (campaign,)).fetchone()
        if first is None:
            raise ValueError(f'{campaign!r} has no persisted PHOTONS detail yet')

        earlier = db.execute(DETAIL_SQL.format(comparator='<=', direction='DESC', window=window),
                             (first['id'], before + 1)).fetchall()
        later = db.execute(DETAIL_SQL.format(comparator='>', direction='ASC', window=window),
                           (first['id'], after)).fetchall()
        rows = sorted(earlier + later, key=lambda row: row['id'])

        previous_name = payload.get('flash_cut_from')
        previous = (db.execute("""
            SELECT payload FROM campaign_master
             WHERE campaign_type = 'LANTERN' AND campaign = %s
             ORDER BY id DESC LIMIT 1
        """, (previous_name,)).fetchone()
                    if previous_name else None)

    predecessor = next((r for r in reversed(rows)
                        if r['id'] < first['id'] and int(r['sequence']) == boundary_sequence), None)
    print('PHOTONS CAMPAIGN BOUNDARY WITNESS (READ ONLY)')
    print('Campaign:', campaign, '| master id:', master['id'],
          '| command time UTC:', master['ts'].astimezone(timezone.utc).isoformat())
    print('First public row: id', first['id'], '| sequence', first['sequence'],
          '| UTC', first['ts'].astimezone(timezone.utc).isoformat())
    print('Firmware START-after sequence:', boundary_sequence)
    print('Stored START LAP:', display(saved_start, 6), 'ns')
    if previous_name:
        print('Flash-cut from:', previous_name,
              '| stored prior END LAP:', display(previous['payload'].get('end_lap_ns'), 6)
              if previous else '---')
    if predecessor is None:
        print('BOUNDARY ROW NOT IN SELECTED HISTORY. Rerun with --before 500.')
    else:
        actual = number(predecessor['window_lap'])
        print('Physical boundary row:', predecessor['id'],
              '| previous campaign:', predecessor['campaign'],
              '| UTC:', stamp(predecessor['ts']))
        print(f'Boundary published {label} LAP:', display(actual, 6), 'ns',
              '| difference (stored - boundary):',
              display(saved_start - actual, 6) if saved_start is not None and actual is not None else '---', 'ns')
        print(f'{label} window sample count:', predecessor['window_n'],
              '| rolling sequence:', predecessor['rolling_sequence'],
              '| anchor sequence:', predecessor['anchor_sequence'])
    print()
    print(f'REL    UTC       CAMPAIGN          {label} LAP(ns)  LAP1(ns)  RAW1(ns)  ADJ1(ns)  HIGH1(mV)  DAC(V)  span(s)  APPLIED(s)  INTERPOLATED(s)  CLAMPED(s)  PROVISIONAL(s)  FIXED(s)  LAP1 source')
    for row in rows:
        rel = int(row['sequence']) - boundary_sequence
        lap1 = number(row['lap1'])
        high1 = number(row['high1'])
        # The historical 435 mV trigger would flag the entire NOR-H fit interval.
        show = (rel % 10 == 0 or -5 <= rel <= 5
                or (lap1 is not None and lap1 > 5155.0)
                or (row['lap_model'] not in ('RAW', *Q_MODELS) and row['model_id'] not in NOR_H_WINDOWS
                    and high1 is not None and high1 < 435.0))
        if not show:
            continue
        span = (int(row['rolling_sequence']) - int(row['anchor_sequence'])
                if row['rolling_sequence'] is not None and row['anchor_sequence'] is not None
                else None)
        source = row['lap_model'] or 'firmware'
        interpolated = clamped = provisional = '---'
        if source in Q_MODELS:
            span = row['window_span']
            interpolated = row['window_interpolated'] or '0'
            clamped = row['window_clamped'] or '0'
            provisional = row['window_provisional'] or '0'
            source += ' ' + row['lap_source']
            if row['lap_source'] == 'FIXED':
                source += ' 0.33'
            if row['lap_source'] != row['lap_reason']:
                source += ' ' + row['lap_reason']
        print(f'{rel:+5d}  {stamp(row["ts"])}  {str(row["campaign"] or "-")[:19]:19s}'
              f' {display(row["window_lap"]):>10s} {display(lap1):>9s}'
              f' {display(row["raw1"]):>9s} {display(row["adj1"]):>9s} {display(high1):>10s}'
              f' {display(row["dac"], 4):>7s}'
              f' {str(span) if span is not None else "---":>9s}  {row["window_applied"] or "---":>10}'
              f'  {interpolated:>15}  {clamped:>10}  {provisional:>14}  {row["window_fixed"] or "---":>8}  {source}')
    model = payload.get('lap_model')
    if predecessor and model in Q_MODELS and predecessor['lap_model'] != model:
        print(f'\n{model} has no prior bookend at this model transition. START LAP should be absent.')
    else:
        print(f'\nREADOUT: Boundary {label} should match stored START LAP.')
    paired = [m for m in Q_MODELS if any(row['lap_model'] == m for row in rows)]
    if paired:
        print(f"{'/'.join(paired)} {label} LAP counts direct coverage, interpolated gaps, clamped endpoints, provisional estimates and fixed 0.33 fallback separately.")
    elif any(row['lap_model'] == 'RAW' for row in rows):
        print('R500 publishes RAW. HIGH1 is a short-pulse observation, not a plateau or timing test.')
    elif any(row['model_id'] in NOR_H_WINDOWS for row in rows):
        print('NOR-H family publishes LAP1 = RAW1 + ADJ1. Compare RAW1 and HIGH1 near REL 0 for acquisition transients.')
    else:
        print('A high LAP1 and low HIGH1 near REL 0 indicate an acquisition or DAC transient rather than a bookend-copy error.')
    print('All data are immutable recorded observations; the script performs no writes.')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('campaign', nargs='?', default='HeatTest2')
    parser.add_argument('--before', type=int, default=100)
    parser.add_argument('--after', type=int, default=100)
    args = parser.parse_args(argv[1:])
    if not 10 <= args.before <= 1200 or not 10 <= args.after <= 1200:
        parser.error('--before and --after must be between 10 and 1200')
    run(args.campaign, args.before, args.after)
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
