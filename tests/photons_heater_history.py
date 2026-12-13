"""Read-only campaign snapshots. Example: zt photons_heater_history NOR-H2 18951"""

import argparse
from collections import Counter
from datetime import datetime, timedelta, timezone
from itertools import groupby, pairwise
from statistics import fmean
import sys
import time

from psycopg.errors import LockNotAvailable, QueryCanceled

from zpnet.shared.db import DatabaseWorkerSession
from zpnet.shared.report_db import _read

ANCHOR = """
SELECT id, sequence, payload -> 'campaign' AS run FROM campaign_detail
WHERE campaign_type = 'LANTERN' AND campaign = %s ORDER BY id DESC LIMIT 1
"""
PAGE = """
SELECT d.id, d.sequence, p.campaign AS run, p.published_at_utc AS utc, p.rtd, p.context_timing AS timing,
       COALESCE(p.environment -> 'pd', p.receiver) AS pd, COALESCE(p.environment #> '{pd,heater}', p.receiver -> 'heater', p.rtd -> 'heater') AS heat
FROM campaign_detail d CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
 schema text, campaign jsonb, published_at_utc text, rtd jsonb, environment jsonb, receiver jsonb,
 context_timing jsonb)
WHERE d.campaign_type = 'LANTERN' AND d.campaign = %s AND d.id <= %s
 AND d.sequence BETWEEN %s AND %s AND p.schema = 'PHOTONS_V1' ORDER BY d.sequence
"""

# IDs bound the amount of JSON to read. They do not establish when either
# producer ran. The two campaigns have unrelated names and sequence numbers.
STREAM_PAGE = """
SELECT d.id, d.campaign_type, d.sequence, d.ts, p.published_at_utc AS utc,
       p.rtd, p.environment #>> '{{pd,sample_sequence}}' AS pd,
       p.environment #> '{{pd,heater}}' AS pd_heater,
       p.gnss #>> '{{announcement,received_count}}' AS gnss,
       p.gnss #>> '{{announcement,source_received_at_utc}}' AS gnss_source,
       p.gnss #>> '{{announcement,received_at_utc}}' AS gnss_received,
       p.context_timing ->> 'context_at_utc' AS context_utc,
       CASE WHEN current_setting('track_commit_timestamp') = 'on'
            THEN pg_xact_commit_timestamp(d.xid) END AS committed
FROM (SELECT id, campaign_type, sequence, ts, xmin AS xid, payload FROM campaign_detail
      WHERE id {direction} %s ORDER BY id {order} LIMIT 32) d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
 schema text, published_at_utc text, rtd jsonb, environment jsonb, gnss jsonb, context_timing jsonb)
WHERE (d.campaign_type, p.schema) IN (('LANTERN','PHOTONS_V1'), ('TEMPEST','CLOCKS_V4'))
"""

# A time predicate and a small result LIMIT can still scan the entire archive.
# A partial index for pending events cannot answer a historical query.
EVENT_ACCESS = """
SELECT to_regclass('zpnet_events') IS NOT NULL AS present, ARRAY(
    SELECT a.attname::text
    FROM pg_index i JOIN pg_class c ON c.oid = i.indexrelid
    JOIN pg_am m ON m.oid = c.relam
    JOIN pg_attribute a ON a.attrelid = i.indrelid AND a.attnum = i.indkey[0]
    WHERE i.indrelid = to_regclass('zpnet_events') AND i.indisvalid
      AND i.indpred IS NULL AND m.amname = 'btree' AND a.attname IN ('id','ts')
) AS leading
"""
EVENTS = """
SELECT id, ts::timestamptz AS ts, event_type,
       CASE WHEN event_type = 'SYSTEM_STATUS' THEN payload::jsonb -> 'rtd' END AS rtd
FROM zpnet_events e WHERE e.ts BETWEEN %s AND %s ORDER BY e.ts, id LIMIT 33
"""
EVENT_PAGE = """
SELECT id, ts::timestamptz AS ts, event_type,
       CASE WHEN ts BETWEEN %s AND %s AND event_type = 'SYSTEM_STATUS'
            THEN payload::jsonb -> 'rtd' END AS rtd
FROM zpnet_events {cursor} ORDER BY id DESC LIMIT 256
"""


def history(campaign, sec, radius=180):
    with DatabaseWorkerSession(row_dict=True) as session:
        anchors = _read(ANCHOR, (campaign,), session=session)
        if not anchors:
            raise ValueError(f'No LANTERN records for {campaign}')
        anchor = anchors[0]
        run = anchor['run']
        origin, end = run['start_after_sequence'], run['public_count']
        if anchor['sequence'] != origin + end or not 1 <= sec <= end:
            raise ValueError(f'Check campaign sequence and requested SEC (1..{end})')
        first, last = max(1, sec - radius), min(end, sec + radius)
        rows = dict.fromkeys(range(first, last + 1))
        for start in range(first, last + 1, 32):
            params = (campaign, anchor['id'], origin + start, origin + min(last, start + 31))
            tick = time.monotonic()
            for row in _read(PAGE, params, session=session):
                label = row['run']
                if label['campaign_id'] != run['campaign_id']:
                    continue
                k = row['sequence'] - origin
                if label['start_after_sequence'] != origin or label['public_count'] != k or rows[k]:
                    raise ValueError(f'Inconsistent or duplicate campaign SEC {k}')
                rows[k] = row
            if start + 32 <= last:
                time.sleep(max(0.5, 4 * (time.monotonic() - tick)))
    return run['campaign_id'], rows


def raw(sensor):
    if sensor.get('status') == 'OK':
        return sensor.get('raw_temperature_c')


def sensor_summary(name, series):
    counts = Counter(x.get('status', 'missing') for x in series)
    ages = [x['age_ms'] for x in series if x.get('age_ms') is not None]
    temps = [raw(x) for x in series]
    worst = max((len(list(g)) for missing, g in groupby(temps, lambda t: t is None) if missing), default=0)
    seq = [x.get('sample_sequence') if raw(x) is not None else None for x in series]
    steps = [b-a for a, b in pairwise(seq) if a is not None and b is not None]
    print(f'{name} {dict(counts)}  raw OK {len(temps)-temps.count(None)}/{len(series)}  '
          f'longest gap in raw data {worst} SEC  max age ms {max(ages, default="?")}')
    if steps:
        print(f'  adjacent sequence pairs {len(steps)}  repeats {steps.count(0)}  '
              f'jumps >1 {sum(d > 1 for d in steps)}  backwards {sum(d < 0 for d in steps)}')
    return temps


def report(campaign, sec, run_id, rows):
    print(f'{campaign} #{run_id} SEC {min(rows)}..{max(rows)}  missing campaign rows {list(rows.values()).count(None)}')
    rtd = sensor_summary('MAX31865', [(r or {}).get('rtd') or {} for r in rows.values()])
    pd = sensor_summary('BME PD', [(r or {}).get('pd') or {} for r in rows.values()])
    pairs = [b-a for a, b in zip(rtd, pd) if a is not None and b is not None]
    if pairs:
        print(f'Paired campaign seconds {len(pairs)}  PD minus RTD C mean {fmean(pairs):+.3f}  '
              f'range {min(pairs):+.3f}..{max(pairs):+.3f}')
    stale = next((k for k, r in rows.items() if r and (r['heat'] or {}).get('status') in ('RTD_STALE', 'PD_STALE', 'PD_FAULT')), None)
    pivot = stale or sec
    reason = (rows[stale]['heat']['status'] if stale else 'RTD_STALE')
    print(f'First observed {reason} in window: {stale or "none"}. Snapshot times may lag a trip.')
    print('SEC UTC  RTD status/seq/age_ms/raw_C/errors  heater/relay_on  BME_PD status/seq/age_ms/raw_C')
    for k in range(max(min(rows), pivot - 6), min(max(rows), pivot + 4) + 1):
        row = rows[k]
        if not row:
            print(k, 'missing campaign row')
            continue
        def fields(key, names):
            obj = row[key] or {}
            return '/'.join(str(obj.get(n)) if obj.get(n) is not None else '?' for n in names.split())
        common = 'status sample_sequence age_ms raw_temperature_c'
        print(k, row['utc'], fields('rtd', common + ' errors'), fields('heat', 'status relay_on'), fields('pd', common))


def utc_time(value):
    return datetime.fromisoformat(value.replace('Z', '+00:00'))


def utc_step(before, after):
    if before and after:
        return (utc_time(after) - utc_time(before)).total_seconds() * 1000


def sample_step(before, after):
    # Compare successive samples on the Teensy's own clock. An RTD
    # conversion can still have a timestamp after its temperature expires.
    a, b = before.get('sampled_at_ms32'), after.get('sampled_at_ms32')
    i, j = before.get('sample_sequence'), after.get('sample_sequence')
    if None in (a, b, i, j) or j < i:
        return None
    elapsed = (b - a) % (1 << 32)
    if elapsed < (1 << 31) and (i != j or elapsed == 0):
        return elapsed


def timing_report(campaign, sec, run_id, rows):
    print(f'{campaign} #{run_id} around SEC {sec}. All times in ms except UTC.')
    print('RX and PUB steps use Pi UTC. WAIT is receipt to SYSTEM request. '
          'RPC is SYSTEM round trip. SAMPLE step uses Teensy uptime.')
    print('SEC    PUBLISHED UTC       RXstep   WAIT    RPC  PUBstep  RTDseq SAMPLEstep   age   RTD / heater')
    def ms(value):
        return '?' if value is None else f'{value:.1f}'
    previous = {}
    for k, row in rows.items():
        if not row:
            print(k, 'missing campaign row')
            previous = {}
            continue
        rtd, timing = row['rtd'] or {}, row['timing'] or {}
        old = previous.get('timing') or {}
        rx = utc_step(old.get('fragment_received_at_utc'), timing.get('fragment_received_at_utc'))
        pub = utc_step(previous.get('utc'), row['utc'])
        rpc = timing.get('round_trip_ms')
        midpoint = timing.get('context_after_ingress_ms')
        wait = midpoint - rpc / 2 if None not in (midpoint, rpc) else None
        step = sample_step(previous.get('rtd') or {}, rtd)
        stamp = utc_time(row['utc']).strftime('%H:%M:%S.%f')[:12] if row['utc'] else '?'
        seq = rtd.get('sample_sequence')
        print(f"{k:<6} {stamp:<16} {ms(rx):>7} {ms(wait):>6} {ms(rpc):>6} {ms(pub):>8} "
              f"{seq if seq is not None else '?':>7} {ms(step):>10} {ms(rtd.get('age_ms')):>6} "
              f"{rtd.get('status','?')} / {(row['heat'] or {}).get('status','?')}")
        previous = row


def stream_rows(anchor, center):
    rows = []
    with DatabaseWorkerSession(row_dict=True) as session:
        for direction, order in (('<=', 'DESC'), ('>', 'ASC')):
            query = STREAM_PAGE.format(direction=direction, order=order)
            tick = time.monotonic()
            for row in _read(query, (anchor['id'],), session=session):
                if row['utc']:
                    stamp = utc_time(row['utc'])
                    if abs((stamp - center).total_seconds()) <= 7:
                        rows.append((stamp, row))
            time.sleep(max(0.5, 4 * (time.monotonic() - tick)))
    return sorted(rows, key=lambda pair: pair[0])


def clock_text(stamp):
    return stamp.astimezone(timezone.utc).strftime('%H:%M:%S.%f')[:12]


def recent_events(start, end, session):
    # Insertion order can differ from client timestamps. Read one extra page
    # past the window and identify bounded results even if no matches turn up.
    events = []
    cursor = ()
    oldest = None
    for _ in range(12):
        sql = EVENT_PAGE.format(cursor='WHERE id < %s' if cursor else '')
        tick = time.monotonic()
        page = _read(sql, (start, end, *cursor), session=session)
        if not page:
            break
        events.extend(row for row in page if start <= row['ts'] <= end)
        crossed = oldest is not None and oldest < start
        page_start = min(row['ts'] for row in page)
        oldest = min(oldest, page_start) if oldest else page_start
        if len(page) < 256 or crossed:
            break
        cursor = (page[-1]['id'],)
        time.sleep(max(0.5, 4 * (time.monotonic() - tick)))
    if oldest:
        print(f'Bounded ID search. Oldest timestamp checked {oldest.astimezone(timezone.utc).isoformat()}. '
              'Out-of-order events outside these pages may be missed.')
        if oldest > start:
            print('The pages did not reach the start of the event window.')
    return sorted(events, key=lambda r: (r['ts'], r['id']))


def event_report(center):
    margin = timedelta(seconds=20)
    start, end = center - margin, center + margin
    try:
        with DatabaseWorkerSession(row_dict=True) as session:
            access = _read(EVENT_ACCESS, (), session=session)[0]
            if not access['present']:
                print('zpnet_events unavailable.')
                return
            if 'ts' in access['leading']:
                events = _read(EVENTS, (start, end), session=session)
            elif 'id' in access['leading']:
                events = recent_events(start, end, session)
            else:
                print('zpnet_events skipped. No full B-tree index starting with ts or id.')
                return
    except (QueryCanceled, LockNotAvailable) as exc:
        print(f'Optional zpnet_events lookup incomplete ({type(exc).__name__}). Campaign rows above are unaffected.')
        return
    print(f"zpnet_events +/-20 s, including despooled events: {len(events) if len(events) <= 32 else 'first 32'}")
    for event in events[:32]:
        rtd = event['rtd']
        detail = (f" RTD {rtd.get('sample_sequence', '?')} {rtd.get('status', '?')} "
                  f"age {rtd.get('age_ms', '?')} ms" if rtd else '')
        print(f"{clock_text(event['ts'])} {event['event_type']}{detail}")


def stream_report(campaign, sec, run_id, history_rows):
    anchor = history_rows[sec]
    if not anchor or not anchor['utc']:
        raise ValueError(f'No published PHOTONS row for SEC {sec}')
    center = utc_time(anchor['utc'])
    rows = stream_rows(anchor, center)
    print(f"{campaign} #{run_id} SEC {sec} at {center.isoformat()} (*)")
    print("Up to 32 detail IDs per side, +/-7 s by publication UTC. "
          "P = PHOTONS, C = CLOCKS. Both read the same SYSTEM cache.")
    print("Step = publication interval per stream. N = RTD mean sample count. "
          "PD / GNSS = BME PD sequence / announcements received.")
    print("Row = detail.ts minus publication. Commit = current row version commit minus publication "
          "when tracked. Updates can change Commit. Times in ms. ? = unavailable.")
    print("RTDms = Teensy sample uptime. GNlag = matched GNSS announcement to SYSTEM. "
          "Ctx = PHOTONS SYSTEM request midpoint UTC.")
    print("UTC          Src   Sequence    Step   RTDseq   Age  State   N    PD    GNSS   Heater / relay ms        RTDms  GNlag Ctx UTC         Row  Commit")
    previous = {}
    clocks = []

    def ms(a, b):
        if a and b and a.tzinfo and b.tzinfo:
            return f'{(b - a).total_seconds() * 1000:.0f}'
        return '?'

    def col(value, width):
        return str(value if value is not None else '?').rjust(width)

    for stamp, row in rows:
        src = 'P' if row['campaign_type'] == 'LANTERN' else 'C'
        if src == 'C':
            clocks.append((stamp, row))
        rtd = row['rtd'] or {}
        heater = row.get('pd_heater') or rtd.get('heater') or {}
        count = (rtd.get('smoothing') or {}).get('sample_count')
        mark = '*' if row['id'] == anchor['id'] else ' '
        heat = f"{heater.get('status', '?')}/{heater.get('relay_state_ms', '?')}"
        lag = utc_step(row.get('gnss_source'), row.get('gnss_received'))
        context = clock_text(utc_time(row['context_utc'])) if row.get('context_utc') else '?'
        print(f"{clock_text(stamp)} {src}{mark} {row['sequence']:>10} "
              f"{ms(previous.get(src), stamp):>7} {col(rtd.get('sample_sequence'), 8)} "
              f"{col(rtd.get('age_ms'), 5)} {rtd.get('status', '?'):<6} {col(count, 2)} "
              f"{col(row['pd'], 5)} {col(row['gnss'], 7)}   {heat:<19} "
              f"{col(rtd.get('sampled_at_ms32'), 10)} {col(round(lag) if lag is not None else None, 6)} "
              f"{context:<12} "
              f"{ms(stamp, row['ts']):>6} {ms(stamp, row['committed']):>7}")
        previous[src] = stamp
    before = history_rows.get(sec - 1)
    if not clocks:
        print('No CLOCKS publications found in this bounded search.')
    elif before and before['utc']:
        start = utc_time(before['utc'])
        if clocks[0][0] <= start < center <= clocks[-1][0]:
            between = [r for t, r in clocks if start < t < center]
            print(f'CLOCKS publications strictly between PHOTONS SEC {sec-1} and {sec} in these rows: {len(between)}')
        else:
            print('CLOCKS coverage does not bracket both PHOTONS publications.')

    event_report(center)


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaign')
    parser.add_argument('sec', type=int)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--timing', action='store_true',
                      help='compare recorded receipt, processing and RTD times over 15 campaign seconds')
    mode.add_argument('--streams', action='store_true',
                      help='compare nearby PHOTONS and CLOCKS publications and PostgreSQL events')
    args = parser.parse_args(argv[1:])
    print('Reading heater history in paced, read-only pages...', flush=True)
    if args.streams:
        stream_report(args.campaign, args.sec, *history(args.campaign, args.sec, radius=1))
    elif args.timing:
        timing_report(args.campaign, args.sec, *history(args.campaign, args.sec, radius=7))
    else:
        report(args.campaign, args.sec, *history(args.campaign, args.sec))
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
