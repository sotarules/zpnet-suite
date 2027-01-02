"""Always-on CLOCKS history, exactly the two LIVE 10-MIN readings in METRICS.

    zt clocks_10min --hours 8 --every 300
    zt clocks_10min --hours 2 --every 60 --end-detail 5688988
    zt clocks_10min --hours 24 --csv
    zt clocks_10min --hours 8 --html
    zt clocks_10min --self-test

Read-only. No campaign name, live hardware reads, or DAC policy required.
Output goes to stdout. The text table samples rows. CSV and HTML keep every row.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from datetime import datetime, timedelta, timezone
from itertools import pairwise
from typing import NamedTuple
from zoneinfo import ZoneInfo

PACIFIC = ZoneInfo("America/Los_Angeles")
PAGE_SIZE = 128

# Limit before unpacking the large JSON documents. Keep the raw page length
# and last ID even if a whole page consists of superseded recovery rows.
PAGE = """
SELECT d.id, d.ts::timestamptz, COALESCE(p.published_at_utc, d.ts::timestamptz), d.sequence,
       p.clocks#>>'{stats,reset_count}', p.clocks#>>'{stats,update_count}',
       p.clocks#>>'{stats,ocxo1,ppb_buckets,10_min}',
       p.clocks#>>'{stats,ocxo2,ppb_buckets,10_min}',
       p.clocks#>>'{stats,rolling_ppb_checkpoint,10_min,sample_count}',
       p.temperature_monitor->>'current_c', d.campaign, p.end_campaign,
       p.schema = 'CLOCKS_V4' AND p.holistic_restore_superseded IS NOT TRUE
         AND p.startup_lifetime_unclassified IS NOT TRUE
         AND p.restored_display_seed IS NOT TRUE
FROM (
    SELECT id, ts, sequence, campaign, payload FROM campaign_detail
    WHERE campaign_type = 'TEMPEST' AND id <= %s ORDER BY id DESC LIMIT %s
) d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
    schema text, published_at_utc timestamptz, clocks jsonb, temperature_monitor jsonb,
    end_campaign text, holistic_restore_superseded boolean,
    startup_lifetime_unclassified boolean, restored_display_seed boolean)
ORDER BY d.id DESC
"""


class Reading(NamedTuple):
    ident: int
    stamp: datetime
    seq: int
    reset: str
    update: int
    one: float
    two: float
    n: int
    temp: float
    campaign: str
    stop: str

    def values(self):
        a, b = self.one, self.two
        if a is None or b is None:
            return a, b, None, None
        return a, b, (a + b) / 2, a - b

    def label(self):
        tag = self.campaign or "IDLE"
        return f"{tag}  END {self.stop}" if self.stop else tag


def decode(record):
    ident, _, stamp, seq, reset, update, a, b, n, temp, campaign, stop, _ = record
    return Reading(
        ident,
        stamp,
        seq,
        reset,
        int(update) if update is not None else None,
        float(a) if a is not None else None,
        float(b) if b is not None else None,
        int(n) if n is not None else None,
        float(temp) if temp is not None else None,
        campaign,
        stop,
    )


def fetch(ceiling):
    from zpnet.shared.db import open_db

    with open_db() as db:
        db.execute("SET TRANSACTION READ ONLY")
        db.execute("SET LOCAL TIME ZONE 'UTC'")
        return db.execute(PAGE, (ceiling, PAGE_SIZE)).fetchall()


def history(hours, ceiling, progress=False):
    rows = []
    cutoff = None
    scanned = 0
    while True:
        page = fetch(ceiling)
        if not page:
            break
        for record in page:
            if not record[-1]:
                continue
            r = decode(record)
            if cutoff is None:
                cutoff = r.stamp - timedelta(hours=hours)
            if r.stamp <= cutoff:
                continue
            # An adjacent strengthened copy can follow the bare PPS. Prefer
            # its newer detail, but never collapse sequences across reboots.
            if (
                rows
                and None not in r[2:5]
                and r[2:5] == rows[-1][2:5]
                and abs((r.stamp - rows[-1].stamp).total_seconds()) < 1
            ):
                continue
            rows.append(r)
        scanned += len(page)
        if len(page) < PAGE_SIZE or (cutoff and all(max(x[1], x[2]) <= cutoff for x in page)):
            break
        ceiling = page[-1][0] - 1
        if progress and scanned % 8192 == 0:
            print(f"  Read {scanned:,} records through detail {ceiling + 1}", flush=True)
        time.sleep(0.05)
    rows.reverse()
    return rows


def gap(a, b):
    if a is None:
        return False
    return (
        a.reset != b.reset
        or a.seq is None
        or b.seq != a.seq + 1
        or (a.update is not None and b.update != a.update + 1)
        or not 0 < (b.stamp - a.stamp).total_seconds() <= 2.5
    )


def selected(rows, every):
    # Use actual archived observations on both sides of a break. Keep changes
    # in availability or campaign visible even between scheduled print times.
    keep = {0, len(rows) - 1}
    for i in range(1, len(rows)):
        a, b = rows[i - 1], rows[i]
        if every == 1 or a.stamp.timestamp() // every != b.stamp.timestamp() // every:
            keep.add(i)
        if (
            gap(a, b)
            or a.campaign != b.campaign
            or b.stop
            or (a.one is None, a.two is None) != (b.one is None, b.two is None)
        ):
            keep.update((i - 1, i))
    return sorted(keep)


def local(r):
    return r.stamp.astimezone(PACIFIC)


def fmt(value, spec="+11.6f"):
    return format(value, spec) if value is not None else "--".rjust(len(format(0, spec)))


def table(rows, every):
    print(
        f"TEMPEST  LIVE 10-MIN  PPB   {local(rows[0]):%Y-%m-%d %H:%M:%S %Z} to "
        f"{local(rows[-1]):%Y-%m-%d %H:%M:%S %Z}   through detail {rows[-1].ident}"
    )
    print(
        f"First reading per {every}s plus endpoints and transitions.  "
        "COMMON = (O1 + O2)/2   SPLIT = O1 - O2   N = intervals   * = break"
    )
    print(
        f"  {'Pacific':14} {'OCXO1':>11} {'OCXO2':>11} {'COMMON':>11} {'SPLIT':>11}     N    PI C  CAMPAIGN"
    )
    for i in selected(rows, every):
        r = rows[i]
        flag = "*" if i and gap(rows[i - 1], r) else " "
        cells = " ".join(fmt(v) for v in r.values())
        print(
            f"{flag} {local(r):%m-%d %H:%M:%S} {cells}  {fmt(r.n, '4d')}  {fmt(r.temp, '6.2f')}  {r.label()}"
        )
    breaks = sum(gap(a, b) for a, b in pairwise(rows))
    print(
        f"All {len(rows):,} readings   {breaks} breaks   "
        f"{sum(r.one is None or r.two is None for r in rows)} missing either value"
    )
    for key, title in (("one", "OCXO1"), ("two", "OCXO2")):
        present = [r for r in rows if getattr(r, key) is not None]
        if present:
            lo = min(present, key=lambda r: getattr(r, key))
            hi = max(present, key=lambda r: getattr(r, key))
            print(
                f"{title}  low {fmt(getattr(lo, key))} at {local(lo):%m-%d %H:%M:%S}   "
                f"high {fmt(getattr(hi, key))} at {local(hi):%m-%d %H:%M:%S}"
            )


def csv_report(rows):
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(
        [
            "pacific",
            "detail_id",
            "sequence",
            "ocxo1_10m_ppb",
            "ocxo2_10m_ppb",
            "common_ppb",
            "split_ppb",
            "intervals",
            "pi_c",
            "campaign",
            "end_campaign",
            "break_before",
        ]
    )
    prev = None
    for r in rows:
        out.writerow(
            [
                local(r).isoformat(),
                r.ident,
                r.seq,
                *(round(v, 9) if v is not None else None for v in r.values()),
                r.n,
                r.temp,
                r.campaign,
                r.stop,
                int(gap(prev, r)),
            ]
        )
        prev = r


def html_report(rows):
    print(PAGE_TOP)
    prev = None
    for r in rows:
        point = [
            round(r.stamp.timestamp() * 1000),
            r.one,
            r.two,
            r.values()[3],
            r.n,
            r.campaign,
            r.stop,
            gap(prev, r),
        ]
        print(json.dumps(point, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c") + ",")
        prev = r
    print(PAGE_BOTTOM)


PAGE_TOP = """<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>TEMPEST | 10-minute clock history</title>
<style>
*{box-sizing:border-box}body{margin:auto;padding:32px 4%;max-width:1400px;background:#0b1520;
color:#edf5fc;font:15px/1.45 system-ui,sans-serif}small{letter-spacing:.18em;color:#8fbed2;font-weight:700}
h1{font-size:clamp(22px,3vw,33px);letter-spacing:-.035em;margin:4px 0}
p{color:#a8bdce;font-size:14px;margin:6px 0 18px}header,section{display:flex;justify-content:space-between;
align-items:center;gap:12px;flex-wrap:wrap}section{font:15px/1.5 ui-monospace,monospace;background:#172737;
border-radius:6px;padding:12px 16px;margin-bottom:12px}b{font-weight:600;white-space:nowrap}
#o1{color:#57e1c1}#o2{color:#ffbe73}#sp{color:#b7abff}
button{background:#1b3043;color:#e4f1fb;padding:8px 15px;border:1px solid #42617d;border-radius:6px;cursor:pointer}
button:disabled{opacity:.55;cursor:auto}#plot{position:relative}canvas{display:block;width:100%;height:500px}
#cursor{position:absolute;inset:0;touch-action:pan-y;cursor:crosshair}
</style>
<small>TEMPEST &nbsp; / &nbsp; CLOCKS</small>
<header><h1>10-minute frequency history</h1><button id="reset">Show full history</button></header>
<p id="range"></p>
<section aria-live="off"><span id="when"></span><b id="o1"></b><b id="o2"></b><b id="sp"></b></section>
<div id="plot"><canvas id="base"></canvas>
<canvas id="cursor" tabindex="0" aria-label="Clock readings. Use the arrow keys to inspect adjacent seconds."></canvas></div>
<p>Shading marks campaign samples. Lines break at gaps and resets. Move the pointer or use the arrow keys
to inspect readings. Drag across a time range to zoom.</p>
<script>
const rows = [
"""

PAGE_BOTTOM = r"""];
const $=id=>document.getElementById(id), cursor=$('cursor'), full=rows.length-1,
  colors=['','#57e1c1','#ffbe73','#b7abff'], zone='America/Los_Angeles',
  fmt=new Intl.DateTimeFormat('en-US',{timeZone:zone,month:'short',day:'numeric',hour:'2-digit',
    minute:'2-digit',second:'2-digit',hourCycle:'h23',timeZoneName:'short'}),
  ppb=x=>x===null?'—':(x>=0?'+':'')+x.toFixed(6);
let first=0,last=full,index=full,drag=null,width,t0,t1,overlay,picks;
const L=72, H=500, X=t=>L+(width-L-14)*(t-t0)/(t1-t0);
function ctx(el){
  const d=window.devicePixelRatio||1;
  el.width=width*d; el.height=H*d;
  const c=el.getContext('2d'); c.scale(d,d); return c;
}
function draw(){
  width=$('plot').clientWidth;
  const c=ctx($('base'));
  overlay=ctx(cursor);
  picks=Array.from({length:last-first+1},(_,i)=>i+first).sort((a,b)=>rows[a][0]-rows[b][0]);
  t0=rows[picks[0]][0]; t1=Math.max(t0+1000,rows[picks.at(-1)][0]);
  $('range').textContent=fmt.format(t0)+'  –  '+fmt.format(rows[picks.at(-1)][0])+
    '    ·    '+picks.length.toLocaleString()+' saved readings';
  $('reset').disabled=first===0&&last===full;
  for(const [top,bottom,cols,title,steps] of [[36,290,[1,2],'OCXO1 and OCXO2  /  PPB',5],
                                           [350,466,[3],'Split  /  OCXO1 minus OCXO2  /  PPB',3]]){
    const W=width-L-14;
    c.fillStyle='#112132';c.fillRect(L,top,W,bottom-top);
    c.font='600 14px system-ui'; c.fillStyle='#d3e1ef'; c.textAlign='left';
    c.fillText(title,0,top-14);
    let lo=Infinity,hi=-Infinity,start=null;
    for(let i=first;i<=last;i++){
      const r=rows[i];
      for(const j of cols)if(r[j]!==null){lo=Math.min(lo,r[j]);hi=Math.max(hi,r[j])}
      if(start!==null&&(!r[5]||r[7]||r[5]!==rows[i-1][5])){
        c.fillStyle='#21364a'; c.fillRect(start,top,Math.max(1,X(rows[i-1][0])-start),bottom-top);start=null;
      }
      if(r[5]&&start===null) start=X(r[0]);
    }
    if(start!==null){c.fillStyle='#21364a';c.fillRect(start,top,Math.max(1,X(rows[last][0])-start),bottom-top)}
    if(!Number.isFinite(lo)){c.fillText('No values',L+15,top+28);continue}
    const pad=Math.max(0.005,(hi-lo)*0.08);lo-=pad;hi+=pad;
    const Y=v=>bottom-(v-lo)*(bottom-top)/(hi-lo);
    c.font='12px monospace'; c.textAlign='right';
    for(let k=0;k<=steps;k++){
      const v=lo+(hi-lo)*k/steps, y=Y(v);
      c.fillStyle='#294052';c.fillRect(L,y,W,1);c.fillStyle='#a5bed0';
      c.fillText(v.toFixed(hi-lo<1?3:2).replace(/^-0(\.0+)$/,'0$1'),L-9,y+4);
    }
    if(lo<0&&hi>0){c.fillStyle='#607888';c.fillRect(L,Y(0),W,1)}
    for(const j of cols){
      c.beginPath();c.lineWidth=1.5;c.strokeStyle=c.fillStyle=colors[j];
      let on=false;
      for(let i=first;i<=last;i++){
        const r=rows[i];
        if(r[j]===null){on=false;continue}
        const x=X(r[0]),y=Y(r[j]);
        if(!on||r[7]){c.moveTo(x,y);c.fillRect(x-1,y-1,2,2)}else c.lineTo(x,y);
        on=true;
      }
      c.stroke();
    }
  }
  c.font='12px monospace';c.fillStyle='#a5bed0';
  const ticks=Math.max(1,Math.floor((width-L-14)/96));
  const hm=new Intl.DateTimeFormat('en-US',{timeZone:zone,hourCycle:'h23',hour:'2-digit',minute:'2-digit',
    second:t1-t0<ticks*60000?'2-digit':undefined,day:t1-t0>=86400000?'2-digit':undefined,
    month:t1-t0>=86400000?'2-digit':undefined});
  for(let k=0;k<=ticks;k++){
    const t=t0+k*(t1-t0)/ticks;
    c.textAlign=k===0?'left':k===ticks?'right':'center'; c.fillText(hm.format(t),X(t),490);
  }
  show(index);
}
function show(i){
  index=Math.max(first,Math.min(last,i));
  const r=rows[index],x=X(r[0]);
  $('when').textContent=fmt.format(r[0])+' · '+(r[5]||'IDLE')+(r[6]?' END '+r[6]:'')+' · N '+(r[4]??'—');
  for(const [id,j,label] of [['o1',1,'OCXO1'],['o2',2,'OCXO2'],['sp',3,'SPLIT']])
    $(id).textContent=label+' '+ppb(r[j]);
  overlay.clearRect(0,0,width,H);
  if(drag!==null){const a=X(rows[drag][0]);overlay.fillStyle='#8acaff33';overlay.fillRect(a,36,x-a,430)}
  overlay.fillStyle='#ccdbea';overlay.fillRect(x,36,1,430);
}
function locate(e){
  const x=e.clientX-cursor.getBoundingClientRect().left;
  let a=0,b=picks.length-1;
  while(b>a){const m=(a+b)>>1;if(X(rows[picks[m]][0])<x)a=m+1;else b=m}
  if(a&&Math.abs(X(rows[picks[a-1]][0])-x)<Math.abs(X(rows[picks[a]][0])-x))a--;
  return picks[a];
}
cursor.onpointermove=e=>show(locate(e));
cursor.onpointerdown=e=>{cursor.setPointerCapture(e.pointerId);drag=locate(e);show(drag)};
cursor.onpointerup=e=>{
  if(drag===null)return;
  const a=drag,b=locate(e);drag=null;
  if(Math.abs(X(rows[a][0])-X(rows[b][0]))>6){first=Math.min(a,b);last=Math.max(a,b);index=b;draw()}else show(b);
};
cursor.onpointercancel=()=>{drag=null;show(index)};
cursor.onkeydown=e=>{
  if(['ArrowLeft','ArrowRight'].includes(e.key)){e.preventDefault();show(index+(e.key==='ArrowRight'?1:-1))}
};
$('reset').onclick=()=>{first=0;last=full;draw()};
window.onresize=draw;draw();
</script></html>"""


def self_test():
    from contextlib import redirect_stdout
    from io import StringIO
    from unittest.mock import patch

    t = datetime(2027, 1, 1, 8, tzinfo=timezone.utc)

    def raw(i, seq, a, b, name=None, stop=None, retained=True):
        stamp = t + timedelta(seconds=i)
        return i, stamp, stamp, seq, "42", str(3000 + seq), a, b, "598", "30.1", name, stop, retained

    # Oldest first. A strengthened copy replaces the adjacent bare PPS.
    data = [
        raw(1, 1, "99", "99"),
        raw(2, 2, "1.25", "-3.75"),
        raw(3, 3, "0.000000", None),
        raw(4, 4, "2", "3"),
        raw(4, 4, "2.5", "3.5"),
        raw(5, 5, "3", "4", "Run"),
        raw(6, 6, "5", "6", stop="Run"),
        raw(7, 7, "1", "2"),
        raw(8, 9, "9", "9", retained=False),
        raw(9, 10, "2", "4"),
        raw(10, 11, "2", "4"),
    ]

    # Simulate multiple pages including an entirely excluded one.
    def page(top):
        return [x for x in reversed(data) if x[0] <= top][:1]

    data = [(i, *r[1:]) for i, r in enumerate(data, 1)]
    with patch.dict(globals(), {"PAGE_SIZE": 1, "fetch": page}), patch.object(time, "sleep"):
        rows = history(9 / 3600, 11)
    assert [r.ident for r in rows] == [2, 3, 5, 6, 7, 8, 10, 11]
    assert rows[0].values() == (1.25, -3.75, -1.25, 5.0) and rows[0].n == 598
    assert rows[1].values() == (0.0, None, None, None)
    assert rows[2].one == 2.5 and rows[3].campaign == "Run" and rows[4].stop == "Run"
    with redirect_stdout(StringIO()) as out:
        table(rows, 300)
    assert "IDLE" in out.getvalue() and "END Run" in out.getvalue() and "+0.000000" in out.getvalue()
    assert gap(rows[5], rows[6]) and gap(rows[0], rows[1]._replace(reset="43"))
    assert not gap(rows[0], rows[1])
    assert selected(rows, 300) == list(range(8))
    assert selected(
        [
            r._replace(
                seq=i, stamp=t + timedelta(seconds=i), campaign=None, stop=None, one=0, two=0, update=i
            )
            for i, r in enumerate(rows)
        ],
        3,
    ) == [0, 3, 6, 7]
    with redirect_stdout(StringIO()) as out:
        csv_report(rows)
    parsed = list(csv.reader(StringIO(out.getvalue())))
    assert len(parsed) == 9 and parsed[2][3:7] == ["0.0", "", "", ""]
    with redirect_stdout(StringIO()) as out:
        html_report([rows[0]._replace(campaign="</script>")])
    assert out.getvalue().count("</script>") == 1
    print("clocks_10min self-test passed")


def main():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument(
        "--hours", type=float, default=8, help="lookback from newest retained sample (default 8)"
    )
    p.add_argument("--every", type=int, help="text spacing in seconds (default 300)")
    p.add_argument("--end-detail", type=int, help="inclusive upper bound on archive detail ID")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--csv", action="store_true", help="every retained observation as CSV")
    mode.add_argument("--html", action="store_true", help="standalone interactive plot of every reading")
    mode.add_argument("--self-test", action="store_true", help="offline checks")
    args = p.parse_args()
    if args.self_test:
        return self_test()
    if not math.isfinite(args.hours) or args.hours <= 0:
        p.error("--hours must be positive")
    if args.every is not None and (args.every < 1 or args.csv or args.html):
        p.error("--every takes positive seconds and applies to the text table only")
    if args.end_detail is not None and args.end_detail < 1:
        p.error("--end-detail must be positive")
    text = not (args.csv or args.html)
    if text:
        print(f"Reading {args.hours:g} hours of always-on TEMPEST history (read only)...", flush=True)
    rows = history(args.hours, args.end_detail or 2**63 - 1, progress=text)
    if not rows:
        print("No retained CLOCKS_V4 samples in this selection.")
        return 1
    if args.csv:
        csv_report(rows)
    elif args.html:
        html_report(rows)
    else:
        table(rows, args.every or 300)
    return 0


if __name__ == "__main__":
    sys.exit(main())
