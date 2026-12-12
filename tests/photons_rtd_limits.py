"""Report observed MAX31865 temperatures at DAC cap and photon-race transitions."""
import argparse
import math
import sys
from collections import Counter, defaultdict, deque
from datetime import datetime, timezone
from statistics import median

from zpnet.shared.report_db import add_read_arguments, validate_read_arguments, campaign_rows

SQL = """SELECT id, schema #>> '{}' AS report_schema, sequence #>> '{}' AS seq,
 published_at_utc #>> '{}' AS utc, photons #>> '{stats,reset_count}' AS reset,
 photons #>> '{snapshot_ok}' AS ok, photons #>> '{fragment_period_ns}' AS period,
 temperature #>> '{components,rtd,status}' AS rstatus,
 temperature #>> '{components,rtd,source}' AS source,
 temperature #>> '{components,rtd,temperature_c}' AS temp,
 temperature #>> '{components,rtd,smoothing,window_samples}' AS smoothing,
 photons #>> '{race,active}' AS active,
 photons #>> '{race,attempts_this_fragment}' AS attempts,
 measurement #>> '{raw_flight_ns,n}' AS n,
 laser_dac #>> '{commanded_code}' AS code, laser_dac #>> '{max_code}' AS cap,
 laser_dac #>> '{mode}' AS mode, laser_dac #>> '{state}' AS dac_state"""


class Detector:
    def __init__(self):
        self.reset()
        self.events = []

    def reset(self):
        self.confirmed = self.pending = self.last = None
        self.count = 0

    def observe(self, bad, point, length):
        if bad is None:
            self.reset()
            return
        if self.pending != bad:
            self.pending, self.count, self.first = bad, 0, point
        self.count += 1
        if self.count == length and self.confirmed != bad:
            if self.last is not None:
                self.events.append((bad, self.last, self.first))
            self.confirmed = bad
        if self.confirmed == bad:
            self.last = point


def analyze(rows, length):
    rail, race = Detector(), Detector()
    bins = defaultdict(Counter)
    stats = Counter()
    prev = None
    history = deque(maxlen=61)
    for r in rows:
        stats['read'] += 1
        if not (r['ok']=='true' and r['active']=='true' and r['mode'] is not None
                and r['period']=='1000000000' and r['rstatus']=='OK'
                and r['source']=='TEENSY.SPI1.MAX31865' and r['temp'] is not None
                and all(r[k] is not None for k in ('utc','seq','reset'))):
            prev = None
            stats['excluded context'] += 1
            continue
        t = datetime.fromisoformat(r['utc'].replace('Z','+00:00'))
        if t.utcoffset() is None:
            raise ValueError('timestamp lacks timezone')
        t = t.astimezone(timezone.utc)
        temp = float(r['temp'])
        if not math.isfinite(temp):
            raise ValueError('nonfinite RTD')
        seq = int(r['seq'])
        config = (r['reset'],r['smoothing'],r['cap'],r['mode'])
        if prev is None or not (prev[1]+1==seq and prev[2]==config and
                                0 < (t-prev[0]).total_seconds() <= 2.5):
            rail.reset()
            race.reset()
            history.clear()
            stats['segments'] += 1
        prev = (t,seq,config)
        history.append((t,temp))
        slope = ((temp-history[0][1])*60/(t-history[0][0]).total_seconds()
                 if len(history)==61 else None)
        point = (t,temp,slope,seq,r['mode'])
        b = bins[r['mode'],math.floor(temp*2)]
        b['rows'] += 1
        at_cap = None
        if r['dac_state']=='CONFIGURED' and r['cap'] is not None and r['code'] is not None:
            at_cap = int(r['code'])==int(r['cap'])
            b['rail_n']+=1
            b['rail']+=at_cap
        rail.observe(at_cap,point,length)
        zero = None
        if r['attempts'] is not None and int(r['attempts'])>0 and r['n'] is not None:
            zero=int(r['n'])==0
            b['race_n']+=1
            b['zero']+=zero
        race.observe(zero,point,length)
    print('Counts:',dict(stats))
    print('mode    RTD bin C     rows    at cap/known    zero accepted/known (attempted fragments)')
    for (mode,k),b in sorted(bins.items()):
        print(f"{mode:7} {k/2:5.1f}..{(k+1)/2:4.1f} {b['rows']:7}    {b['rail']}/{b['rail_n']}                 {b['zero']}/{b['race_n']}")
    for name,det in [('DAC commanded at cap',rail),
                     ('zero accepted races despite attempts',race)]:
        print(f'\n{name}: {len(det.events)} confirmed transitions; persistence={length} fragments')
        groups=defaultdict(list)
        for bad,before,after in det.events:
            t,c,s,seq,mode=after
            direction='unknown' if s is None else 'warming' if s>.02 else 'cooling' if s<-.02 else 'flat'
            label=('at cap' if bad else 'below cap') if det is rail else ('onset' if bad else 'recovery')
            groups[(mode,label,direction)].append(c)
            print(f' {mode:7} {label:9} {t.isoformat(timespec="seconds")} seq={seq} {direction}:'
                  f' last previous state {before[1]:.2f} C -> first sustained new state {c:.2f} C')
        for (mode,label,direction),v in sorted(groups.items()):
            print(f' {mode} observed {direction} {label}: median {median(v):.2f} C, range {min(v):.2f}..{max(v):.2f} C, events={len(v)}')
        if not det.events:
            print(' No witnessed change between sustained states; no crossing temperature estimated.')
    print('Initial states after gaps are not crossings. Counts are observations, not independent trials.')
    return 0 if bins else 1


def main(argv):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('campaign')
    p.add_argument('--consecutive',type=int,default=30)
    add_read_arguments(p)
    a=p.parse_args(argv[1:])
    validate_read_arguments(p,a)
    if a.consecutive<1:
        p.error('--consecutive must be positive')
    print('MAX31865 operating limits |',a.campaign,'| UTC | read-only',flush=True)
    return analyze(campaign_rows(a.campaign,SQL,a,include_laser_dac=True),a.consecutive)


if __name__=='__main__':
    raise SystemExit(main(sys.argv))
