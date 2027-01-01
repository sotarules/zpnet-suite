#!/usr/bin/env python3
"""Read the TEMPEST campaign DELTA PPB timeline from archived CLOCKS_V4 rows.

    zt clocks_delta_ppb ClockAudit4 --every 60
    zt clocks_delta_ppb ClockAudit4 --at 127 191 243 433 601
    zt clocks_delta_ppb ClockAudit4 --csv > ClockAudit4.csv
    zt clocks_delta_ppb ClockAudit4 --html > ClockAudit4.html
    zt clocks_delta_ppb --self-test
"""
import argparse
import csv
import html
import json
import sys
from datetime import datetime, timezone
from typing import NamedTuple
from zoneinfo import ZoneInfo

PACIFIC = ZoneInfo("America/Los_Angeles")
LANES = ("ocxo1", "ocxo2")
NS = 1_000_000_000
TOLERANCE = 0.00001  # Same as CLOCKS firmware proof verification.

# Extract just the selected window, its two cumulative endpoints and context.
# The private START/STOP measurements live on the master, separately from RUN.
DETAIL = """
SELECT d.id, COALESCE(p.published_at_utc, d.ts), d.sequence,
       p.campaign->>'public_count', p.clocks#>>'{stats,reset_count}',
       p.campaign->'start_ppb', w.win,
       p.clocks#>'{stats,ocxo1,ppb_buckets}' ->> w.win,
       p.clocks#>'{stats,ocxo2,ppb_buckets}' ->> w.win,
       p.clocks#>'{stats,rolling_ppb_checkpoint,current}',
       p.clocks#>'{stats,rolling_ppb_checkpoint}' -> w.win,
       p.gnss->>'altitude_m', p.temperature_monitor->>'current_c'
FROM campaign_detail d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
    schema text, published_at_utc timestamptz, campaign jsonb, clocks jsonb,
    gnss jsonb, temperature_monitor jsonb, holistic_restore_superseded boolean,
    startup_lifetime_unclassified boolean)
CROSS JOIN LATERAL (SELECT COALESCE(p.campaign->>'ppb_bookend_window', %s) AS win) w
WHERE d.campaign_type = 'TEMPEST' AND d.campaign = %s AND p.schema = 'CLOCKS_V4'
  AND p.holistic_restore_superseded IS NOT TRUE
  AND p.startup_lifetime_unclassified IS NOT TRUE
ORDER BY d.id
"""


def number(x):
    return float(x) if x is not None else None


def pair(obj):
    return tuple(number((obj or {}).get(k)) for k in LANES)


def difference(a, b):
    return tuple(x - y if x is not None and y is not None else None for x, y in zip(a, b))


class Endpoint(NamedTuple):
    seq: int
    count: int
    ref: int
    err1: int
    err2: int


def endpoint(obj):
    if obj:
        return Endpoint(*(int(obj[k]) for k in (
            "rolling_sequence", "interval_count", "reference_ns", "ocxo1_error_ns", "ocxo2_error_ns")))


class Rates(NamedTuple):
    n: int = None
    one: float = None
    two: float = None


def rates(a, b):
    """Subtract signed integer nanoseconds before conversion to PPB."""
    if a is None or b is None or b.seq < a.seq:
        return Rates()
    n, ref = b.count - a.count, b.ref - a.ref
    if n == ref == 0 and a.err1 == b.err1 and a.err2 == b.err2:
        return Rates(0)
    if n <= 0 or ref <= 0:
        return Rates()
    return Rates(n, (b.err1 - a.err1) * NS / ref, (b.err2 - a.err2) * NS / ref)


class Row(NamedTuple):
    id: int
    stamp: datetime
    seq: int
    sec: int
    epoch: str
    baseline: tuple
    window: str
    live: tuple
    current: Endpoint
    anchor: Endpoint
    n: int
    alt: float
    temp: float

    @property
    def changes(self):
        a, b = difference(self.live, self.baseline)
        if a is None or b is None:
            return a, b, None, None
        return a, b, (a + b) / 2, round(a - b, 12) + 0.0

    def check(self):
        if self.current is None or self.anchor is None:
            return 'NO_PROOF'
        measured = rates(self.anchor, self.current)
        if (not measured.n or self.n != measured.n or
                any(v is None or abs(v - w) > TOLERANCE for v, w in zip(self.live, measured[1:]))):
            return 'MISMATCH'
        return 'OK'


def decode(record):
    ident, stamp, seq, sec, epoch, start, win, v1, v2, current, proof, alt, temp = record
    proof = proof or {}
    return Row(ident, stamp.astimezone(PACIFIC), seq, int(sec), epoch, pair(start),
               win, (number(v1), number(v2)), endpoint(current), endpoint(proof.get("anchor")),
               int(proof["sample_count"]) if proof.get("valid") else None, number(alt), number(temp))


def read_campaign(name):
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        db.execute("SET LOCAL TIME ZONE 'UTC'")
        master = db.execute("""
            SELECT active, payload FROM campaign_master
            WHERE campaign_type = 'TEMPEST' AND campaign = %s
        """, (name,)).fetchone()
        if not master:
            raise ValueError(f"No TEMPEST campaign named {name!r}")
        active, meta = master
        seen = {}
        duplicates = 0
        with db.cursor(name="clocks_delta") as cur:
            cur.itersize = 128
            cur.execute(DETAIL, (meta.get("ppb_bookend_window", "60_sec"), name))
            for record in cur:
                if record[3] is None or int(record[3]) < 1:
                    continue
                row = decode(record)
                # Recovery can persist a replacement late. Highest retained id wins.
                duplicates += row.sec in seen
                seen[row.sec] = row
    if not seen:
        raise ValueError(f"No public CLOCKS_V4 samples for {name!r}")
    return active, meta, [seen[s] for s in sorted(seen)], duplicates


def discontinuity(a, b):
    return (b.sec != a.sec + 1 or a.seq is None or b.seq != a.seq + 1 or
            a.epoch != b.epoch or a.window != b.window or a.baseline != b.baseline or
            (a.current and b.current and b.current.seq != a.current.seq + 1))


def turnover(a, b):
    # For overlapping windows [A0, C0] and [A1, C1], C1-C0 entered and
    # A1-A0 left. This holds even if the two sample counts differ.
    if (a is None or a.check() != 'OK' or b.check() != 'OK' or
            b.anchor.seq > a.current.seq or b.anchor.ref > a.current.ref):
        return Rates(), Rates()
    incoming = rates(a.current, b.current)
    outgoing = rates(a.anchor, b.anchor)
    if incoming.n is None or outgoing.n is None or a.n + incoming.n - outgoing.n != b.n:
        return Rates(), Rates()
    return incoming, outgoing


def timeline(rows, baseline):
    prev = None
    segment = 0
    for r in rows:
        tags = []
        if prev and discontinuity(prev, r):
            segment += 1
            tags.append('BREAK')
        if r.baseline != baseline:
            tags.append('START_DIFF')
        if None in r.changes:
            tags.append('NO_DELTA')
        check = r.check()
        if check != 'OK':
            tags.append(check)
        yield r, segment, ' '.join(tags)
        prev = r


def selected(points, every, at):
    if at:
        missing = set(at).difference(r.sec for r, _, _ in points)
        if missing:
            raise ValueError(f"No retained row for campaign second(s) {sorted(missing)}")
    previous = last_segment = None
    for i, (r, segment, tags) in enumerate(points):
        if at:
            if r.sec not in at:
                continue
        elif i not in (0, len(points)-1) and r.sec % every and 'BREAK' not in tags:
            continue
        if previous and segment != last_segment:
            previous = None
            if 'BREAK' not in tags:
                tags = 'BREAK ' + tags
        entered, left = turnover(previous, r)
        yield r, previous.sec if previous else None, entered, left, tags.strip()
        previous, last_segment = r, segment


def val(x, width=10, digits=6):
    return '--'.rjust(width) if x is None else f'{x:+{width}.{digits}f}'


def both(xs):
    return ' / '.join(val(x).strip() for x in xs)


def summary(name, active, meta, points, duplicates):
    last = points[-1][0]
    win = meta.get('ppb_bookend_window', '60_sec')
    start = pair(meta.get('start_ppb'))
    yield f"TEMPEST  {name}  {'ACTIVE snapshot' if active else 'STOPPED'}  {last.stamp:%Y-%m-%d %H:%M:%S %Z}  PPB"
    yield (f"START {meta.get('ppb_start_window', win)}  {both(start)}    "
           f"Latest detail {last.window}  {both(last.live)}    DELTA {both(last.changes[:2])}")
    if win == '10_min' and 'ppb_start_window' not in meta:
        yield "Legacy campaign. Saved PPB shown here. METRICS can use reconstructed 60 s bookends."
    if not active:
        end = pair(meta.get('end_ppb'))
        yield f"Saved END {win}  {both(end)}    END minus START {both(difference(end, start))}"
    yield (f"{len(points)} rows through second {last.sec}   {last.sec - len(points)} absent   "
           f"{duplicates} duplicates   {points[-1][1]} breaks   "
           f"{sum('NO_PROOF' in t for _, _, t in points)} without proof   "
           f"{sum('MISMATCH' in t for _, _, t in points)} proof mismatches   "
           f"{sum('NO_DELTA' in t for _, _, t in points)} incomplete deltas   "
           f"{sum('START_DIFF' in t for _, _, t in points)} differ from saved START")
    for j in range(2):
        values = [(r.changes[j], r.sec) for r, _, _ in points if r.changes[j] is not None]
        if values:
            lo, hi = min(values), max(values, key=lambda z: z[0])
            yield f"OCXO{j+1} DELTA   min {val(lo[0])} at {lo[1]} s   max {val(hi[0])} at {hi[1]} s"


def text_report(lines, samples):
    print(*lines, sep='\n')
    print("D1/D2 = live minus row START. COMMON = (D1 + D2)/2. SPLIT = D1 - D2.")
    print("N counts intervals in the window. IN and OUT are mean rates added and removed since the previous printed row.")
    print("A break restarts comparisons. -- means unavailable, no intervals, or disjoint windows. Times are Pacific.")
    print("Pacific      SEC    N      LIVE1      LIVE2         D1         D2     COMMON      SPLIT"
          "   +N     IN1     IN2   -N    OUT1    OUT2   ALT m   PI C")
    for r, _, incoming, outgoing, tags in samples:
        cells = ' '.join(val(x) for x in (*r.live, *r.changes))
        flow = ' '.join(f"{n if n is not None else '--':>4} {val(a,7,3)} {val(b,7,3)}"
                        for n, a, b in (incoming, outgoing))
        print(f"{r.stamp:%H:%M:%S} {r.sec:7} {r.n or '--':>4} {cells} {flow} "
              f"{val(r.alt,7,1)} {val(r.temp,6,2)} {tags}".rstrip())


def csv_report(samples):
    out = csv.writer(sys.stdout, lineterminator='\n')
    out.writerow("campaign_s pacific sequence detail_id reset_count window n start1 start2 live1 live2 "
                 "delta1_ppb delta2_ppb common_ppb split_ppb since_s in_n in1_ppb in2_ppb "
                 "out_n out1_ppb out2_ppb alt_m pi_c notes".split())
    for r, since, incoming, outgoing, tags in samples:
        out.writerow((r.sec, r.stamp.isoformat(), r.seq, r.id, r.epoch, r.window, r.n,
                      *r.baseline, *r.live, *(round(v, 9) if v is not None else '' for v in r.changes),
                      since, *incoming, *outgoing, r.alt, r.temp, tags))


# Standalone offline chart. Every retained second is available for inspection.
PAGE = """<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>TEMPEST · DELTA PPB</title>
<style>
*{box-sizing:border-box}body{max-width:1280px;margin:auto;padding:2% 3%;font:15px/1.5 system-ui;
color:#183247;background:#f4f7fa}h1{font-size:25px;margin:0}small{letter-spacing:.15em;color:#16645a}
main{background:white;border:1px solid #d8e3e9;border-radius:12px;padding:16px;margin:16px 0}
nav,header{display:flex;align-items:center;flex-wrap:wrap;gap:16px}header{justify-content:space-between}
button,select{padding:6px;border-radius:5px;border:1px solid #8faabb;background:white;color:inherit}
button[aria-pressed=true]{background:#183247;color:white}button{cursor:pointer}
#read,footer{font:14px/1.6 ui-monospace,monospace;white-space:pre-wrap;overflow-wrap:anywhere}
#read{min-height:48px;padding:8px 0}canvas{width:100%;height:575px;display:block;cursor:crosshair}
#wrap{position:relative}#cursor{position:absolute;top:0;left:0}p,footer{color:#465d6b}
</style>
<small>TEMPEST &nbsp; / &nbsp; CLOCKS</small>
<header><h1>DELTA PPB · @NAME@</h1>
<nav><button id="all" aria-pressed="true">Full campaign</button>
<button id="early" aria-pressed="false">First 20 minutes</button></nav></header>
<p>@HEAD@</p>
<main>
<nav><b style="color:#0066a4">● OCXO1</b><b style="color:#bc4909">● OCXO2</b>
<b style="color:#7540a8">● Split</b><b style="color:#02765a">● Entering</b>
<b style="color:#a54264">● Leaving</b>
<label>Window rates <select id="lane"><option value="0">OCXO1</option><option value="1">OCXO2</option></select></label>
</nav>
<div id="read" aria-live="polite"></div>
<div id="wrap"><canvas id="plot"></canvas><canvas id="cursor" tabindex="0"
aria-label="Campaign timeline. Use left or right arrow keys to inspect each sample."></canvas></div>
</main>
<p>Move the pointer or use the arrow keys to inspect one second. The upper panel subtracts each saved
START from its live rate. The split is OCXO1 delta minus OCXO2 delta. The lower panel uses the two ends
of the rolling window over the preceding 60 campaign seconds. Gaps and resets interrupt the traces.</p>
<footer>@CHECKS@</footer>
<script>
const rows = [
"""

SCRIPT = """];
const $=id=>document.getElementById(id), colors=['#0066a4','#bc4909','#7540a8','#02765a','#a54264'];
let width, shown, layers, index=rows.length-1, early=false, xmax;
const x=s=>63+(width-80)*s/xmax;
function ctx(id){
  const el=$(id), scale=window.devicePixelRatio||1;
  el.width=width*scale;el.height=575*scale;
  const c=el.getContext('2d');c.scale(scale,scale);return c;
}
function line(c,x1,y1,x2,y2,color){
  c.beginPath();c.strokeStyle=color;c.lineWidth=1;
  c.moveTo(x1,y1);c.lineTo(x2,y2);c.stroke();
}
function draw(){
  shown=early?rows.filter(r=>r[0]<=1200):rows;
  width=$('wrap').clientWidth;
  xmax=shown[shown.length-1][0];
  const c=ctx('plot'), lane=Number($('lane').value), steps=Math.max(2,Math.floor(width/125));
  ctx('cursor');layers=[];
  const panels=[['Change from START (ppb)',[4,5],0],['Split change (ppb)',[7],2],
                ['OCXO'+(lane+1)+' entering and leaving (ppb)',[8+lane,10+lane],3]];
  panels.forEach(([title,cols,base],j)=>{
    const top=26+177*j, bottom=top+130;
    c.textAlign='left';c.font='bold 14px system-ui';c.fillStyle='#183247';c.fillText(title,0,top-8);
    c.font='12px system-ui';c.fillStyle='#455e73';
    for(let k=0;k<=steps;k++){
      const s=Math.round(xmax*k/steps);
      line(c,x(s),top,x(s),bottom,'#edf1f6');
      if(j===2){c.textAlign=k===steps?'right':'center';c.fillText(s+' s',x(s),bottom+21)}
    }
    let lo=Infinity,hi=-Infinity;
    for(const r of shown)for(const k of cols)if(r[k]!=null){lo=Math.min(lo,r[k]);hi=Math.max(hi,r[k])}
    if(!isFinite(lo)){c.textAlign='left';c.fillText('No comparable samples',65,top+60);return}
    if(j<2){lo=Math.min(0,lo);hi=Math.max(0,hi)}
    const pad=Math.max(.005,(hi-lo)*.08);lo-=pad;hi+=pad;
    const y=v=>bottom-(v-lo)*130/(hi-lo);
    for(let k=0;k<=4;k++){
      const v=lo+k*(hi-lo)/4;line(c,63,y(v),width-17,y(v),'#e3eaf0');
      c.textAlign='right';c.fillStyle='#455e73';c.fillText(v.toFixed(hi-lo<.1?3:2),57,y(v)+4);
    }
    if(lo<=0&&hi>=0)line(c,63,y(0),width-17,y(0),'#7a91a5');
    cols.forEach((k,i)=>{
      const color=colors[base+i];layers.push({k,y,color});
      c.beginPath();c.strokeStyle=color;c.lineWidth=1.8;let seg=null;
      for(const r of shown){
        if(r[k]==null){seg=null;continue}
        if(seg!==r[1])c.moveTo(x(r[0])-.65,y(r[k]));
        c.lineTo(x(r[0]),y(r[k]));seg=r[1];
      }
      c.stroke();
    });
  });
  inspect(index);
}
function inspect(i){
  index=Math.max(0,Math.min(shown.length-1,i));
  const r=shown[index], c=$('cursor').getContext('2d'), X=x(r[0]);
  c.clearRect(0,0,width,575);line(c,X,26,X,510,'#6a8498');
  for(const {k,y,color} of layers)if(r[k]!=null){
    c.beginPath();c.fillStyle=color;c.arc(X,y(r[k]),3.6,0,Math.PI*2);c.fill();
  }
  const f=k=>r[k]==null?'—':(r[k]>0?'+':'')+r[k].toFixed(6), lane=Number($('lane').value);
  $('read').textContent=r[0]+' s   '+r[2]+'   N '+(r[3]??'—')+'   '+r[12]+'\\n'+
    'Δ1 '+f(4)+'    Δ2 '+f(5)+'    Common '+f(6)+'    Split '+f(7)+
    '    In '+f(8+lane)+'    Out '+f(10+lane);
}
$('cursor').onpointermove=e=>{
  const s=(e.offsetX-63)*xmax/(width-80);
  let a=0,b=shown.length-1;
  while(a<b){const m=(a+b)>>1;if(shown[m][0]<s)a=m+1;else b=m}
  inspect(a>0&&s-shown[a-1][0]<shown[a][0]-s?a-1:a);
};
$('cursor').onkeydown=e=>{
  if(['ArrowLeft','ArrowRight'].includes(e.key)){e.preventDefault();inspect(index+(e.key==='ArrowLeft'?-1:1))}
};
$('early').disabled=rows[0][0]>1200;
for(const id of ['early','all'])$(id).onclick=()=>{
  early=id==='early';$('early').setAttribute('aria-pressed',early);$('all').setAttribute('aria-pressed',!early);draw()
};
$('lane').onchange=draw;window.onresize=draw;draw();
</script></html>"""


def html_report(name, lines, points):
    print(PAGE.replace('@CHECKS@', html.escape('\n'.join(lines[2:])))
          .replace('@HEAD@', '<br>'.join(map(html.escape, lines[:2])))
          .replace('@NAME@', html.escape(name)))
    for i, (r, segment, tags) in enumerate(points):
        previous = points[i-60][0] if i >= 60 and points[i-60][1] == segment else None
        entered, left = turnover(previous, r)
        values = [r.sec, segment, r.stamp.strftime('%m-%d %H:%M:%S %Z'), r.n, *r.changes,
                  *entered[1:], *left[1:], tags]
        print(json.dumps(values, allow_nan=False, separators=(',', ':')) + ',')
    print(SCRIPT)


def self_test():
    # A 599-interval window becomes 600. 190 enter, 189 leave.
    base = (-4.996661, -9.190317)

    def sample(s, current, anchor):
        n, v1, v2 = rates(anchor, current)
        return Row(s, datetime.now(timezone.utc), 1200+s, s, '1', base, '10_min',
                   (round(v1, 6), round(v2, 6)), current, anchor, n, 1, 34)

    a = sample(243, Endpoint(1243, 1242, 1242*NS, -320, -1287),
               Endpoint(643, 643, 643*NS, 2679, 4219))
    b = sample(433, Endpoint(1433, 1432, 1432*NS, -507, -2234),
               Endpoint(833, 832, 832*NS, 1247, 1973))
    assert (a.n, b.n) == (599, 600)
    assert tuple(round(x, 6) for x in b.changes[:2]) == (2.073328, 2.178650)
    assert turnover(a, b) == (Rates(190, -187/190, -947/190), Rates(189, -1432/189, -2246/189))
    assert rates(a.anchor, a.anchor) == Rates(0)
    assert rates(Endpoint(1, 0, 0, 0, 0), Endpoint(2, 1, 2*NS, 3, -7)) == Rates(1, 1.5, -3.5)
    assert b._replace(live=(0, 0)).check() == 'MISMATCH'
    assert b._replace(anchor=None).check() == 'NO_PROOF'
    assert b._replace(live=(None, 1)).changes[2:] == (None, None)
    assert discontinuity(a, b)
    points = list(timeline([a, b], base))
    assert list(selected(points, 60, [243, 433]))[-1][2] == Rates()
    assert discontinuity(a, a._replace(sec=a.sec+1, seq=a.seq+1, current=None, epoch='2'))
    c = sample(1040, Endpoint(2040, 2039, 2039*NS, -900, -5400),
               Endpoint(1440, 1439, 1439*NS, -510, -2250))
    assert c.check() == 'OK' and turnover(b, c) == (Rates(), Rates())
    d = sample(434, Endpoint(1434, 1433, 1433*NS, -508, -2236),
               Endpoint(834, 833, 833*NS, 1240, 1960))
    points = list(timeline([b, d], base))
    assert list(selected(points, 60, [433, 434]))[-1][2:4] == (Rates(1, -1, -2), Rates(1, -7, -13))
    assert discontinuity(b, d._replace(baseline=(1, 2)))
    print("clocks_delta_ppb self-test passed")


def main():
    p = argparse.ArgumentParser(description="TEMPEST DELTA PPB history and rolling window changes.")
    p.add_argument("campaign", nargs="?")
    p.add_argument("--self-test", action="store_true", help="test offline without a database")
    sampling = p.add_mutually_exclusive_group()
    sampling.add_argument("--every", type=int, help="sample interval in seconds (text 60, CSV 1)")
    sampling.add_argument("--at", type=int, nargs='+', help="compare exact campaign seconds in order")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--csv", action="store_true", help="CSV with rates between successive output rows")
    mode.add_argument("--html", action="store_true", help="offline chart of every second with 60 s comparisons")
    args = p.parse_args()
    if args.self_test:
        return self_test()
    if not args.campaign:
        p.error("specify a TEMPEST campaign")
    if args.every is not None and args.every < 1:
        p.error("--every must be positive")
    if args.at and (args.at[0] < 1 or args.at != sorted(set(args.at))):
        p.error("--at takes increasing positive campaign seconds")
    if args.html and (args.every or args.at):
        p.error("--html always plots all retained seconds")
    try:
        active, meta, rows, duplicates = read_campaign(args.campaign)
        points = list(timeline(rows, pair(meta.get('start_ppb'))))
        lines = list(summary(args.campaign, active, meta, points, duplicates))
        if args.html:
            return html_report(args.campaign, lines, points)
        every = args.every or (1 if args.csv else 60)
        samples = selected(points, every, args.at)
        if args.csv:
            csv_report(samples)
        else:
            text_report(lines, samples)
    except ValueError as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
