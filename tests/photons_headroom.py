"""Read-only laser DAC headroom diagnostic; all times are UTC."""
import argparse
import math
import sys
from collections import Counter, defaultdict
from datetime import datetime, timezone
from itertools import groupby
from statistics import median

from zpnet.shared.report_db import add_read_arguments, validate_read_arguments, campaign_rows


SQL = """SELECT id, schema #>> '{}' AS report_schema, sequence #>> '{}' AS seq,
 published_at_utc #>> '{}' AS utc, photons #>> '{stats,reset_count}' AS reset,
 photons #>> '{snapshot_ok}' AS ok,
 photons #>> '{pd_out,high1_mv}' AS high1_mv,
 photons #>> '{pd_out,sample_count}' AS sample_count,
 environment #>> '{pd,temperature_c}' AS pd,
 temperature #>> '{components,rtd,temperature_c}' AS rtd,
 laser_dac #>> '{commanded_code}' AS code, laser_dac #>> '{max_code}' AS cap,
 laser_dac #>> '{commanded_dac_v}' AS v, laser_dac #>> '{mode}' AS mode,
 laser_dac #>> '{state}' AS dac_state"""


def analyze(rows):
    skipped = Counter()
    data = []
    segment = 0
    for r in rows:
        why = None
        if r['ok'] != 'true' or r['dac_state'] != 'CONFIGURED':
            why = 'missing acquisition or configured DAC'
        elif r['high1_mv'] is None or not int(r['sample_count'] or 0):
            why = 'HIGH1 not recorded'
        elif any(r[k] is None for k in ('utc','reset','seq','code','cap','mode','v')):
            why = 'missing witness'
        if why:
            skipped[why] += 1
            segment += 1
            continue
        ts = datetime.fromisoformat(r['utc'].replace('Z','+00:00'))
        if ts.utcoffset() is None:
            raise ValueError('publication timestamp lacks timezone')
        ts = ts.astimezone(timezone.utc)
        seq = int(r['seq'])
        if data:
            prev = data[-1]
            if (seq != prev['seq'] + 1 or r['reset'] != prev['reset'] or r['cap'] != prev['cap']
                    or r['mode'] != prev['mode'] or not 0 < (ts-prev['ts']).total_seconds() <= 2.5):
                segment += 1
        high = float(r['high1_mv'])
        at_cap = int(r['code']) == int(r['cap'])
        data.append(dict(ts=ts, seq=seq, reset=r['reset'], cap=r['cap'], segment=segment,
                         high=high, v=float(r['v']), at_cap=at_cap,
                         mode=r['mode'], code=int(r['code']),
                         pd=None if r['pd'] is None else float(r['pd']),
                         rtd=None if r['rtd'] is None else float(r['rtd'])))
    print('Usable one-second observations:',len(data),' omitted:',dict(skipped))
    if not data:
        print('No eligible DAC and HIGH1 observations.')
        return 1
    def med(group,k):
        a = [x[k] for x in group if x[k] is not None]
        return f'{median(a):.4f}' if a else '-'
    def line(g):
        return (f"{g[0]['ts'].isoformat(timespec='seconds')}  {g[0]['mode']} n={len(g)}"
                f"  PD_C={med(g,'pd')} RTD_C={med(g,'rtd')} DAC_V={med(g,'v')}"
                f" HIGH1_mV={med(g,'high')} at_cap={sum(x['at_cap'] for x in g)}")
    print('Chronological 30-minute bins by mode (medians and count at DAC cap):')
    for _,g in groupby(data,lambda x:(x['mode'], int(x['ts'].timestamp())//1800)):
        print(line(list(g)))
    episodes = []
    for (seg,at_cap),g in groupby(enumerate(data),lambda pair:(pair[1]['segment'],pair[1]['at_cap'])):
        indexes = [i for i,_ in g]
        if at_cap and len(indexes)>=30:
            episodes.append((indexes[0],indexes[-1]))
    print('Sustained runs at DAC cap (>=30 consecutive observations):',len(episodes))
    for a,b in episodes[:10]:
        print(' start',line(data[a:b+1]),' through',data[b]['ts'].isoformat(timespec='seconds'))
    if episodes:
        a,b = episodes[0]
        print('First sustained run at DAC cap: five-minute lead-in and follow-up bins within continuous segment:')
        for off in range(-3,4):
            subset=[x for x in data[max(0,a+off*300):max(0,a+(off+1)*300)]
                    if x['segment']==data[a]['segment']]
            if subset:
                print(line(subset))
        regained=next((x for x in data[b+1:] if x['segment']==data[b]['segment'] and not x['at_cap']),None)
        print('First subsequent sample below cap in same segment:',
              line([regained]) if regained else 'not observed')
    split = (data[-1]['ts']-data[0]['ts'])/2 + data[0]['ts']
    for sensor in ('pd','rtd'):
        bins=defaultdict(lambda:[[],[]])
        for x in data:
            if x[sensor] is not None:
                key = (x['mode'], x['code'], math.floor(x[sensor]*2))
                bins[key][int(x['ts']>=split)].append(x['high'])
        print(sensor,'matched DAC codes and 0.5 C bins. Early/late half median HIGH1 mV, counts, delta mV:')
        matched=0
        for (mode,code,k),(early,late) in sorted(bins.items()):
            if min(len(early),len(late)) >= 60:
                matched+=1
                print(f' {mode} code={code} {k/2:.1f}..{(k+1)/2:.1f}: {median(early):.4f}/{median(late):.4f}'
                      f' n={len(early)}/{len(late)} delta={median(late)-median(early):+.4f}')
        if not matched:
            print(' No bins with 60 observations in each half; revisit comparison inconclusive.')
    print('DAC is the Pi command at receipt. A command at cap alone does not establish a power shortage.')
    return 0


def main(argv):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('campaign')
    add_read_arguments(p)
    args=p.parse_args(argv[1:])
    validate_read_arguments(p,args)
    print('PHOTONS LASER DAC HEADROOM:',args.campaign,flush=True)
    return analyze(campaign_rows(args.campaign,SQL,args,include_laser_dac=True))


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
