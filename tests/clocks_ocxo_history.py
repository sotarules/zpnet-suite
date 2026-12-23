#!/usr/bin/env python3
"""Read-only TEMPEST frequency history. Run in the ZPNet Python environment.

    zt clocks_ocxo_history Lorentz3
    zt clocks_ocxo_history Lorentz3 --every 60 --before 120
    zt clocks_ocxo_history Lorentz3 --csv > Lorentz3.csv
    zt clocks_ocxo_history Lorentz3 --html > Lorentz3.html

--before is in minutes. --every is the text sampling interval in seconds.
HTML and CSV include all retained observations. No plotting packages required.
"""
import argparse
import csv
import html
import json
import sys
from collections import Counter
from datetime import datetime, timedelta, timezone
from typing import NamedTuple
from zoneinfo import ZoneInfo

PACIFIC = ZoneInfo("America/Los_Angeles")

# Expand the large CLOCKS document once per row on the server. Return only
# scalar readings, including the published rolling windows used by METRICS.
DETAIL = """
SELECT d.id, COALESCE(p.published_at_utc, d.ts), d.sequence,
       p.campaign->>'public_count', p.clocks#>>'{stats,reset_count}',
       p.clocks#>>'{stats,ocxo1,ppb_buckets,60_min}',
       p.clocks#>>'{stats,ocxo2,ppb_buckets,60_min}',
       p.clocks#>>'{stats,ocxo1,ppb_buckets,60_sec}',
       p.clocks#>>'{stats,ocxo2,ppb_buckets,60_sec}',
       p.clocks#>>'{stats,ocxo1,ppb_buckets,10_min}',
       p.clocks#>>'{stats,ocxo2,ppb_buckets,10_min}',
       p.gnss->>'altitude_m', p.temperature_monitor->>'current_c',
       p.clocks#>>'{control,ocxo1,target_code}', p.clocks#>>'{control,ocxo2,target_code}',
       COALESCE(p.gnss->>'freq_mode_name', p.gnss#>>'{discipline,freq_mode_name}'),
       COALESCE(p.gnss->>'traim', p.gnss#>>'{integrity,traim}')
FROM (
    SELECT id, ts, sequence, payload FROM campaign_detail
    WHERE campaign_type = 'TEMPEST' AND {selection}
) d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
    schema text, published_at_utc timestamptz, campaign jsonb, clocks jsonb,
    gnss jsonb, temperature_monitor jsonb, holistic_restore_superseded boolean,
    startup_lifetime_unclassified boolean)
WHERE p.schema = 'CLOCKS_V4'
  AND p.holistic_restore_superseded IS NOT TRUE
  AND p.startup_lifetime_unclassified IS NOT TRUE
"""


class Row(NamedTuple):
    id: int
    when: datetime
    seq: int
    count: int
    epoch: str
    h1: float
    h2: float
    m1: float
    m2: float
    t1: float
    t2: float
    alt: float
    pi: float
    dac1: float
    dac2: float
    disc: str
    traim: str


def number(v):
    return None if v is None else float(v)


def details(db, selection, args):
    with db.cursor(name="ocxo_history") as cur:
        cur.itersize = 500
        cur.execute(DETAIL.replace("{selection}", selection), args)
        for ident, when, seq, count, epoch, *cells in cur:
            yield Row(ident, utc(when), seq, int(count) if count is not None else None,
                      epoch, *map(number, cells[:-2]), *cells[-2:])


def utc(ts):
    if isinstance(ts, str):
        ts = datetime.fromisoformat(ts.replace("Z", "+00:00"))
    if ts.tzinfo is None:
        ts = ts.replace(tzinfo=timezone.utc)
    return ts.astimezone(timezone.utc)


def boundary(meta, edge, count):
    # START and STOP can be private PPS readings. Never relabel a detail as either.
    stamp = meta.get(edge + "_mean_at_utc")
    window = meta.get("ppb_start_window" if edge == "start" else "ppb_bookend_window",
                      meta.get("ppb_bookend_window"))
    pair = meta.get(edge + "_ppb") or {}
    if window != "60_min":
        pair = {}
    sequence = meta.get("start_after_sequence" if edge == "start" else "stop_after_sequence")
    return Row(None, utc(stamp) if stamp else None, sequence,
               count, None, number(pair.get("ocxo1")), number(pair.get("ocxo2")),
               None, None, None, None, number(meta.get(edge + "_altitude_m")),
               number(meta.get(edge + "_temperature_c")), None, None, None, None)


def read_history(name, before):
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
        start = boundary(meta, "start", 0)
        end = None if active else boundary(meta, "end", meta.get("end_public_count"))
        # Recovery can write a previous second late. Keep the newest copy
        # of each campaign PPS, then order by campaign time, not insert order.
        seen = {}
        skipped = duplicates = 0
        for r in details(db, "campaign = %s ORDER BY id", (name,)):
            if r.count is None or r.count < 1:
                skipped += 1
                continue
            if r.count in seen:
                duplicates += 1
                if r.id < seen[r.count].id:
                    continue
            seen[r.count] = r
        if not seen:
            raise ValueError(f"No recorded CLOCKS_V4 seconds for {name!r}")
        run = [seen[k] for k in sorted(seen)]
        pre = []
        if before:
            origin = start.when or utc(meta.get("started_at") or run[0].when)
            cutoff = origin - timedelta(minutes=before)
            first = min(r.id for r in run)
            # Bound the lookback even when no earlier observations survive.
            for r in details(db, "id < %s ORDER BY id DESC LIMIT %s",
                             (first, before * 60 + 120)):
                if cutoff <= r.when < origin and r.seq != start.seq:
                    pre.append(r._replace(count=None))
            pre.sort(key=lambda r: (r.when, r.id))
        return active, pre, start, run, end, skipped, duplicates


def delta(r, start):
    if None in (r.h1, r.h2, start.h1, start.h2):
        return None, None
    a, b = r.h1 - start.h1, r.h2 - start.h2
    return (a + b) / 2, a - b


def gap(prev, r):
    if prev is None:
        return False
    return (prev.epoch != r.epoch or r.seq != prev.seq + 1
            or (prev.count is not None and r.count != prev.count + 1)
            or not 0 <= (r.when - prev.when).total_seconds() <= 2.5)


def samples(pre, start, run, end):
    for phase, rows in (("PRE", pre), ("START", [start]), ("RUN", run),
                        ("END", [end] if end else [])):
        prev = None
        for r in rows:
            yield phase, r, gap(prev, r)
            prev = r


def local(r):
    return r.when.astimezone(PACIFIC) if r.when else None


def csv_report(pre, start, run, end):
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow("phase pacific utc campaign_s sequence detail_id reset_count break_before "
                 "ocxo1_1h_ppb ocxo2_1h_ppb mean_change_ppb split_change_ppb "
                 "ocxo1_60s_ppb ocxo2_60s_ppb ocxo1_10m_ppb ocxo2_10m_ppb "
                 "alt_m bme_pi_c dac1_target_code dac2_target_code discipline traim".split())
    for phase, r, br in samples(pre, start, run, end):
        out.writerow([phase, local(r).isoformat() if r.when else "",
                      utc(r.when).isoformat() if r.when else "", r.count, r.seq, r.id,
                      r.epoch, int(br), r.h1, r.h2,
                      *(f"{v:.9f}" if v is not None else "" for v in delta(r, start)), *r[7:]])


def fmt(x, spec="+10.6f"):
    return format(x, spec) if x is not None else "--".rjust(len(format(0, spec)))


def text_report(name, active, pre, start, run, end, skipped, duplicates, every):
    print(f"TEMPEST  {name}  {'ACTIVE' if active else 'STOPPED'}  |  Pacific time  |  PPB")
    print(f"{len(pre)} earlier rows   {len(run)} campaign rows   "
          f"{run[-1].count - len(run)} missing through PPS {run[-1].count}   "
          f"{duplicates} duplicate PPS   {skipped} without campaign count")
    print("Recorded rolling values. dMEAN = (d1 + d2)/2 and dSPLIT = d1 - d2, "
          "where each d is the 1-hour change from START.")
    if not pre:
        print("No earlier rows shown. An onset before START cannot be timed from campaign rows alone.")
    if None in (start.h1, start.h2):
        print("No complete 1-hour START pair. Changes from START are unavailable.")
    print(f"Snapshots every {every} s plus boundaries, breaks (*) and 1-hour extrema for PRE and RUN.")
    print("        Pacific         CAMP s    OCXO1 1h    OCXO2 1h       dMEAN      dSPLIT"
          "    OCXO1 60s   OCXO2 60s   ALT m   PI C  DISC / TRAIM")
    events = {}
    for segment in (pre, run):
        for j, attr in enumerate(("h1", "h2"), 1):
            rows = [r for r in segment if getattr(r, attr) is not None]
            if not rows:
                continue
            for tag, op in (("min", min), ("max", max)):
                r = op(rows, key=lambda x: getattr(x, attr))
                events.setdefault(r.id, []).append(f"{tag}{j}")
    for phase, r, br in samples(pre, start, run, end):
        if phase == "RUN" and r not in (run[0], run[-1]) and not br and r.id not in events:
            if r.count % every:
                continue
        if phase == "PRE" and r not in (pre[0], pre[-1]) and not br and r.id not in events:
            if int((r.when - pre[0].when).total_seconds() + .5) % every:
                continue
        t = local(r).strftime("%m-%d %H:%M:%S") if r.when else "             -"
        cells = " ".join(fmt(x, "+11.6f") for x in (r.h1, r.h2, *delta(r, start), r.m1, r.m2))
        tag = " ".join(events.get(r.id, ()))
        print(f"{phase:5}{'*' if br else ' '} {t} {fmt(r.count,'7d')} {cells} "
              f"{fmt(r.alt,'7.0f')} {fmt(r.pi,'6.2f')}  {r.disc or '-'} / {r.traim or '-'} {tag}".rstrip())
    missing = sum(r.h1 is None or r.h2 is None for r in run)
    print(f"Campaign rows missing either 1-hour value: {missing}. "
          "START and END are separately saved readings.")
    for phase, segment in (("PRE", pre), ("RUN", run)):
        for attr in ("dac1", "dac2", "disc", "traim"):
            values = Counter(getattr(r, attr) for r in segment if getattr(r, attr) is not None)
            if values:
                print(f"{phase} {attr.upper()}  {len(values)} distinct  "
                      + "  ".join(f"{v} ({n} s)" for v, n in values.most_common(4)))


def html_report(name, active, pre, start, run, end):
    # Use real timestamps along the horizontal axis. Each path starts over
    # at a discontinuity. The master START and END are independent markers.
    print(PAGE.replace("@NAME@", html.escape(name))
          .replace("@STATE@", "Active snapshot" if active else "Stopped")
          .replace("@ROWS@", str(len(run))).replace("@PRE@", str(len(pre))))
    sep = ""
    for phase, r, br in samples(pre, start, run, end):
        if r.when is None:
            continue
        vals = [round(r.when.timestamp() * 1000), phase, r.count, br,
                r.h1, r.h2, r.m1, r.m2, *delta(r, start), r.alt, r.pi, r.disc, r.traim]
        print(sep + json.dumps(vals, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c"))
        sep = ","
    print(SCRIPT)


PAGE = """<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>@NAME@ | TEMPEST OCXO history</title>
<style>
*{box-sizing:border-box}body{max-width:1300px;margin:0 auto;padding:22px 3%;color:#153040;
font:15px/1.45 system-ui,sans-serif;background:#f7f9fb}h1{font-size:clamp(22px,3vw,32px);margin:3px 0}
small{letter-spacing:.14em;color:#245875;font-weight:700}p{color:#496075;margin:4px 0 12px}
header,.key,nav{display:flex;gap:8px;align-items:center;flex-wrap:wrap}header{justify-content:space-between}
button{color:#164667;background:white;border:1px solid #9fb8ca;border-radius:6px;padding:8px 12px;cursor:pointer}
button[aria-pressed=true]{color:white;background:#164667}#card{background:white;border:1px solid #dce4eb;border-radius:12px;padding:12px}
#readout{font:14px/1.65 ui-monospace,monospace;font-variant-numeric:tabular-nums;min-height:49px}
.key{font-weight:650;gap:18px;margin:8px 0}canvas{width:100%;height:655px;display:block;cursor:crosshair;touch-action:pan-y}
#graph{position:relative}#cursor{position:absolute;top:0;left:0}footer{font-size:13px;color:#456071;margin-top:8px}
</style>
<small>TEMPEST &nbsp; / &nbsp; OCXO HISTORY</small>
<header><h1>@NAME@</h1><nav><button id="full" aria-pressed="true">Full history</button>
<button id="early" aria-pressed="false">Near START (±2 h)</button></nav></header>
<p>@STATE@ · @ROWS@ campaign samples · @PRE@ earlier samples · Pacific time</p>
<div id="card"><div class="key"><span style="color:#0564a5">● OCXO1</span><span style="color:#bd480c">● OCXO2</span>
<span style="color:#007664">● Mean change</span><span style="color:#8244ae">● Split change</span></div>
<div id="readout"><div id="stamp"></div><div id="values"></div></div>
<div id="graph"><canvas id="plot"></canvas><canvas id="cursor" tabindex="0" aria-label="Move pointer or use arrow keys to inspect recorded samples"></canvas></div></div>
<footer>Move across the plots or use the arrow keys to inspect a sample. Shading marks earlier history.
The dashed line marks the saved START time when available. Lines break at gaps and resets.
Mean change is the average of both 1-hour changes from START. Split change is the OCXO1 change minus the OCXO2 change.</footer>
<script>
const rows = [
"""

SCRIPT = """].sort((a,b)=>a[0]-b[0]);
const $=id=>document.getElementById(id), start=rows.find(r=>r[1]==='START'),
 origin=(start||rows.find(r=>r[1]==='RUN'))[0],
 clock=new Intl.DateTimeFormat('en-US',{timeZone:'America/Los_Angeles',month:'2-digit',day:'2-digit',
 hour:'2-digit',minute:'2-digit',second:'2-digit',hourCycle:'h23'}),
 colors=['#0564a5','#bd480c','#007664','#8244ae','#51677f'],
 panels=[['1-hour PPB',[4,5],0],['60-second PPB',[6,7],0],
 ['1-hour changes from START (PPB)',[8,9],2],['GNSS altitude (m)',[10],4]];
let data, width, first, last, ix, closeup=false, transforms=[];
const left=69, right=16, height=655, X=t=>left+(width-left-right)*(t-first)/(last-first);
function context(id){
 const el=$(id), d=window.devicePixelRatio||1;
 el.width=width*d;el.height=height*d;
 const ctx=el.getContext('2d');ctx.scale(d,d);return ctx;
}
function line(c,x,y,x2,y2,color){
 c.beginPath();c.lineWidth=1;c.strokeStyle=color;c.moveTo(x,y);c.lineTo(x2,y2);c.stroke();
}
function draw(){
 width=$('graph').clientWidth;
 const c=context('plot');context('cursor');
 data=closeup?rows.filter(r=>Math.abs(r[0]-origin)<=7200000):rows;
 first=data[0][0];last=Math.max(first+1000,data[data.length-1][0]);
 const n=Math.max(2,Math.floor((width-left-right)/108));
 transforms=[];
 panels.forEach(([title,cols,color],j)=>{
   const top=28+j*156, bottom=top+113;
   c.font='bold 14px system-ui';c.fillStyle='#123248';c.textAlign='left';c.fillText(title,0,top-9);
   c.fillStyle='#edf2f6';c.fillRect(left,top,Math.max(0,X(origin)-left),bottom-top);
   c.font='12px system-ui';c.fillStyle='#50687c';
   for(let k=0;k<=n;k++){
     let t=first+(last-first)*k/n,x=X(t);
     line(c,x,top,x,bottom,'#e3eaf1');
     if(j===3){c.textAlign=k===n?'right':k===0?'left':'center';c.fillText(clock.format(t).slice(-8),x,bottom+20)}
   }
   if(start){c.setLineDash([4,3]);line(c,X(origin),top,X(origin),bottom,'#526674');c.setLineDash([])}
   let lo=Infinity,hi=-Infinity;
   for(const r of data) for(const col of cols) if(r[col]!=null){lo=Math.min(lo,r[col]);hi=Math.max(hi,r[col])}
   if(!isFinite(lo)){c.fillText('No recorded values',left+16,top+56);transforms.push(null);return}
   const pad=Math.max((hi-lo)*.08,j===3?1:.005);
   lo-=pad;hi+=pad;
   const Y=y=>bottom-(y-lo)/(hi-lo)*(bottom-top);
   transforms.push(Y);
   for(let k=0;k<=3;k++){
     const v=lo+(hi-lo)*k/3;
     line(c,left,Y(v),width-right,Y(v),'#d9e3eb');c.textAlign='right';c.fillStyle='#50687c';
     c.fillText(v.toFixed(j===3?0:hi-lo<.1?3:2),left-7,Y(v)+4);
   }
   if(lo<0 && hi>0 && j===2) line(c,left,Y(0),width-right,Y(0),'#9bb1be');
   cols.forEach((col,k)=>{
     c.strokeStyle=colors[color+k];c.beginPath();c.lineWidth=1.7;
     let prev=null;
     for(const r of data){
       if(r[col]==null){prev=null;continue}
       const x=X(r[0]),y=Y(r[col]);
       if(!prev||r[3]||prev[1]!==r[1]){c.moveTo(x-.45,y);c.lineTo(x+.45,y)}
       else c.lineTo(x,y);
       prev=r;
     }
     c.stroke();
   });
 });
 inspect(data.findIndex(r=>r[1]==='START'||r[1]==='RUN'));
}
function inspect(i){
 ix=Math.max(0,Math.min(i,data.length-1));
 const r=data[ix],x=X(r[0]),c=$('cursor').getContext('2d');
 c.clearRect(0,0,width,height);
 const f=(k,n=6)=>r[k]==null?'—':r[k].toFixed(n);
 $('stamp').textContent=clock.format(r[0])+'  '+r[1]+(r[2]!=null?'  '+r[2]+' s':'')+
  '  |  '+f(10,0)+' m  ·  PI '+f(11,2)+' °C  ·  '+(r[12]||'—')+' / '+(r[13]||'—');
 $('values').textContent='1h  '+f(4)+' / '+f(5)+'   |   60s  '+f(6)+' / '+f(7)+
  '   |   Δmean '+f(8)+'   Δsplit '+f(9);
 panels.forEach(([,cols,color],j)=>{
   const top=28+j*156;line(c,x,top,x,top+113,'#384e67');
   for(let k=0;k<cols.length;k++) if(r[cols[k]]!=null){
     c.fillStyle=colors[color+k];c.beginPath();c.arc(x,transforms[j](r[cols[k]]),3.7,0,7);c.fill();
   }
 });
}
$('cursor').onpointermove=e=>{
 const t=first+(last-first)*(e.offsetX-left)/(width-left-right);
 let l=0,h=data.length-1;
 while(l<h){let m=(l+h)>>1;if(data[m][0]<t)l=m+1;else h=m}
 inspect(l>0 && t-data[l-1][0]<data[l][0]-t?l-1:l);
};
$('cursor').onkeydown=e=>{
 if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();inspect(ix+(e.key==='ArrowLeft'?-1:1))}
};
for(const id of ['full','early']) $(id).onclick=()=>{
 closeup=id==='early';$('full').setAttribute('aria-pressed',!closeup);
 $('early').setAttribute('aria-pressed',closeup);draw();
};
window.onresize=draw;draw();
</script></html>"""


def main():
    p = argparse.ArgumentParser(description="Read published TEMPEST OCXO frequency history.")
    p.add_argument("campaign", nargs="?", default="Lorentz3")
    p.add_argument("--every", type=int, default=600, help="seconds between text samples (600)")
    p.add_argument("--before", type=int, default=120, help="minutes of earlier history (120)")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--csv", action="store_true", help="all observations to stdout as CSV")
    mode.add_argument("--html", action="store_true", help="standalone interactive chart to stdout")
    args = p.parse_args()
    if args.before < 0 or args.every <= 0:
        p.error("--before must be nonnegative and --every must be positive")
    try:
        active, pre, start, run, end, skipped, duplicates = read_history(args.campaign, args.before)
    except ValueError as e:
        p.error(str(e))
    if args.csv:
        csv_report(pre, start, run, end)
    elif args.html:
        html_report(args.campaign, active, pre, start, run, end)
    else:
        text_report(args.campaign, active, pre, start, run, end, skipped, duplicates, args.every)


if __name__ == "__main__":
    main()
