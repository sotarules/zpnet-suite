"""Stationary NOR-H10QT experiment. No writes, producer commands or new dependencies.

zt photons_nor_h_qt H10Q-1 --fast
zt photons_nor_h_qt H10Q-1 --lags 0,1,2,3,5 --fast
zt photons_nor_h_qt H10Q-1 --validate H10Q-2 --fast
"""
import argparse
import json
import math
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from statistics import fmean, stdev
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import photons_nor_h_timescale as t
from zpnet.shared.photons_voltage import Q355_MODEL

SQL = t.PROJECTION.replace("'dac', laser_dac", """
    'rtd', measurement #> '{thermal,sensors,rtd}',
    'dac', laser_dac""")
if SQL == t.PROJECTION:
    raise RuntimeError("Timescale projection changed; check RTD path")


class Sample(NamedTuple):
    seq: int
    raw: float
    linear: float
    q: float
    pd: float | None
    rtd: float | None
    high: float
    low: float
    alt: float | None


def read(rows):
    counts = Counter()
    runs = []
    last = None
    for row in rows:
        counts["read"] += 1
        p = row["p"]
        if isinstance(p, str):
            p = json.loads(p)
        w = p["norm"] or {}
        if not p["snapshot_ok"] or w.get("model_id") != Q355_MODEL:
            counts["other_or_bad"] += 1
            last = None
            continue
        x = t.point(p)  # ADC custody, model, raw + adjustment = published
        if x is None or x.dac is None or w["high10_seconds"] != 10:
            counts["empty_warmup_or_no_DAC"] += 1
            last = None
            continue
        stamp = datetime.fromisoformat(p["time"]).timestamp()
        key = (p["reset"], x.dac)
        if last is None or last[:2] != (key, x.seq-1) or stamp < last[2]:
            runs.append([])
        last = key, x.seq, stamp
        sensor = p["rtd"] or {}
        age = sensor.get("age_ms")
        rtd = None
        if (sensor.get("status") == "OK" and not sensor.get("stale")
                and age is not None and 0 <= age <= 3000):
            rtd = sensor.get("raw_temperature_c")
        h = w["high10_mv"]
        runs[-1].append(Sample(x.seq, x.raw, x.raw+t.K*(h-t.REF),
                               p["race"]["mean"], x.temp, rtd, h, w["low10_mv"], x.alt))
    print("Scan:", dict(counts), "continuous Q355 runs:", len(runs))
    return runs


def fresh_mean(values):
    good = [v for v in values if v is not None and math.isfinite(v)]
    return fmean(good) if len(good) >= 48 else None


def blocks(runs):
    # Never compare across gaps or silently compress time after a missing probe.
    spans = []
    rejected = tails = 0
    for run in runs:
        tails += len(run) % 60
        active = None
        for i in range(0, len(run)-59, 60):
            chunk = run[i:i+60]
            seq, raw, lin, q, pd, rtd, high, low, alt = zip(*chunk)
            p, r = fresh_mean(pd), fresh_mean(rtd)
            if p is None or r is None:
                active = None
                rejected += 1
                continue
            if active is None:
                active = []
                spans.append(active)
            active.append(Sample(seq[0], fmean(raw), fmean(lin), fmean(q), p, r,
                                 fmean(high), fmean(low), fresh_mean(alt)))
    best = max(spans, key=len, default=[])
    print("Minutes: selected longest continuous span", len(best),
          "other complete", sum(map(len, spans))-len(best),
          "probe exclusions", rejected, "partial seconds", tails)
    return best


def load(name, args):
    print("\nCampaign:", name)
    rows = t.campaign_rows(name, SQL, args, include_gnss=True, include_laser_dac=True)
    ms = blocks(read(rows))
    if not ms:
        raise ValueError("No complete paired Q355 minutes")
    print(f"Sequence {ms[0].seq}..{ms[-1].seq+59}")
    for field in ("pd", "rtd", "high", "low", "alt"):
        v = [getattr(m, field) for m in ms if getattr(m, field) is not None]
        if v:
            print(f"  {field}: {min(v):.4f}..{max(v):.4f} N={len(v)}")
            if field == "alt" and max(v)-min(v) > 30:
                print("WARNING: check stationarity before interpreting this fit.")
    return ms


def fit(ms, lag, kind, field="q"):
    """Centered least squares with intercept. Return slopes only, ps/C."""
    temps = ms[:len(ms)-lag]
    def center(v):
        avg = fmean(v)
        return [x-avg for x in v]
    def dot(x, y):
        return math.fsum(a*b for a, b in zip(x, y))
    p = center([m.pd for m in temps])
    r = center([m.rtd for m in temps])
    y = center([1000*getattr(m, field) for m in ms[lag:]])
    pp, rr, pr = dot(p,p), dot(r,r), dot(p,r)
    py, ry = dot(p,y), dot(r,y)
    if kind == "PD":
        return (py/pp, 0.) if pp > 1e-10 else None
    if kind == "RTD":
        return (0., ry/rr) if rr > 1e-10 else None
    if kind == "AVG":
        # A single fitted slope on the arithmetic mean; report half per sensor.
        g = [a+b for a,b in zip(p,r)]
        gg = dot(g,g)
        return (dot(g,y)/gg,)*2 if gg > 1e-10 else None
    if kind == "GAP":
        g = [a-b for a,b in zip(p,r)]
        gg = dot(g,g)
        return (dot(g,y)/gg, -dot(g,y)/gg) if gg > 1e-10 else None
    det = pp*rr-pr*pr
    if min(pp, rr) <= 1e-10 or det <= 1e-6*pp*rr:
        return None
    return (py*rr-ry*pr)/det, (ry*pp-py*pr)/det


def rms(v):
    return math.sqrt(fmean(x*x for x in v)) if v else None


def score(train, ms, start, lags, detail=False):
    # Common anchor after the longest lag. Test levels remain relative to that
    # anchor, not re-zeroed at the turn. Lagged inputs use only earlier data.
    anchor = max(lags)
    print(f"Train {len(train)} min; anchor minute {anchor+1}; test {start+1}..{len(ms)}")
    print("ps relative to anchor: end, RMS and max absolute test DELTA; SD of test means;")
    print("RMS changes wholly within test. PD/RTD slopes subtracted from Q355 in ps/C.")
    print("model       end     RMS  maxAbs      SD     1m     5m    10m       PD      RTD  OOR")
    output = {}
    def show(name, vals, slopes=None, outside=None):
        v = [x-vals[0] for x in vals]
        output[name] = v
        test = v[start-anchor:]
        metrics = [test[-1], rms(test), max(map(abs, test)), stdev(test)]
        for k in (1, 5, 10):
            metrics.append(rms([b-a for a,b in zip(test, test[k:])]))
        print(f"{name:9}"+''.join(f"{x:7.1f}" if x is not None else "     --" for x in metrics)
              + (f" {slopes[0]:8.1f} {slopes[1]:8.1f} {outside:4}" if slopes else ""))
    for label, field in (("RAW","raw"), ("H10","linear"), ("Q355","q")):
        show(label, [1000*getattr(m, field) for m in ms[anchor:]])
    print("T- = temperature only on RAW; no voltage input. AVG = equal probe blend.")
    print("BOTH = separate fitted probe slopes. H-PD = linear H10 + PD. Q- = Q355 + thermal.")
    for lag in lags:
        for field, prefix, kinds in (("raw", "T-", ("PD","RTD","AVG","BOTH")),
                                     ("linear", "H-", ("PD",)),
                                     ("q", "Q-", ("PD","RTD","GAP","BOTH"))):
            for kind in kinds:
                name = f"{prefix}{kind}@{lag}"
                coef = fit(train, lag, kind, field)
                if coef is None:
                    print(name, "skipped: insufficient independent temperature variation")
                    continue
                a, b = coef
                def features(m):
                    return {"PD":(m.pd,), "RTD":(m.rtd,), "GAP":(m.pd-m.rtd,), "AVG":((m.pd+m.rtd)/2,),
                            "BOTH":(m.pd,m.rtd)}[kind]
                limits = [(min(v),max(v)) for v in zip(*(features(m) for m in train[:len(train)-lag]))]
                outside = sum(any(x < lo or x > hi for x,(lo,hi) in zip(features(ms[i-lag]),limits))
                              for i in range(start,len(ms)))
                show(name, [1000*getattr(ms[i],field)-a*ms[i-lag].pd-b*ms[i-lag].rtd
                            for i in range(anchor,len(ms))], coef, outside)
    if detail:
        names = [k for k in ("RAW","H10","Q355","T-PD@0","T-RTD@0","T-AVG@0","T-BOTH@0","H-PD@0","Q-PD@0") if k in output]
        print("minute seq phase PD RTD PD-RTD HIGH10 LOW10", *names, "(ps)")
        for i in range(anchor,len(ms)):
            m = ms[i]
            print(i+1, m.seq, "TEST" if i >= start else "EARLY",
                  *(f"{x:.4f}" for x in (m.pd,m.rtd,m.pd-m.rtd,m.high,m.low)),
                  *(f"{output[k][i-anchor]:.1f}" for k in names))
    return output


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign")
    parser.add_argument("--validate", help="different stationary Q355 campaign")
    parser.add_argument("--lags", default="0", help="comma-separated past minutes, 0 always included")
    parser.add_argument("--train-minutes", type=int)
    parser.add_argument("--limit-minutes", type=int, help="only first N complete minutes of source span")
    parser.add_argument("--test-start", type=int, help="first scored minute, one-based")
    parser.add_argument("--minutes", action="store_true", help="print minute detail")
    t.add_read_arguments(parser)
    args = parser.parse_args(argv[1:])
    t.validate_read_arguments(parser, args)
    try:
        lags = sorted({0, *map(int, args.lags.split(","))})
        if lags[0] < 0 or args.validate == args.campaign:
            parser.error("use nonnegative lags and a distinct validation campaign")
        print("READ ONLY | stationary Q355 | equal seconds; >=48 fresh readings/probe/minute")
        print("@ = delay in minutes. GAP = PD minus RTD. OOR = test minutes outside training input ranges.")
        print("Minute replay only; no claims about within-minute jitter or statistical significance.")
        data = load(args.campaign, args)
        if args.limit_minutes is not None:
            if not 1 <= args.limit_minutes <= len(data):
                parser.error("requested minute count unavailable")
            data = data[:args.limit_minutes]
            print("Source restricted to first", len(data), "minutes, through sequence", data[-1].seq+59)
        n = args.train_minutes if args.train_minutes is not None else (
            len(data) if args.validate else len(data)//2)
        if not max(lags)+10 <= n <= len(data):
            parser.error("need at least 10 training minutes after lag and enough data")
        ms = load(args.validate, args) if args.validate else data
        first = max(lags) if args.validate else n
        start = first if args.test_start is None else args.test_start-1
        if not first <= start <= len(ms)-2:
            parser.error("need at least two test minutes after training or external warm-up")
        score(data[:n], ms, start, lags, args.minutes)
    except ValueError as exc:
        parser.error(str(exc))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
