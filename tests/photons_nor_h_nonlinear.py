"""Read-only PHOTONS nonlinear time-walk replay. No live or database changes.

zt photons_nor_h_nonlinear H10-1 --fast
zt photons_nor_h_nonlinear H10-1 --validate HIGH1-1 --fast

Install beside photons_nor_h_timescale.py. All fitted curves use voltage only.
Fit a single shape with a separate nuisance intercept per continuous run.
Subtract changes in predicted RAW, never the fitted LAP level itself.
"""
import argparse
import json
import math
import sys
from collections import Counter, deque
from dataclasses import dataclass
from datetime import datetime
from statistics import fmean as mean, median, stdev
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import photons_nor_h_timescale as t

SQL = t.PROJECTION.replace("'dac', laser_dac", """
    'lo', photons #> '{pd_out,low1_mv}',
    'rtd', measurement #> '{thermal,sensors,rtd}',
    'dac', laser_dac""")
if SQL == t.PROJECTION:
    raise RuntimeError("Check timescale report projection before replay")


@dataclass(frozen=True)
class Second:
    raw: float
    high: float
    low: float | None
    pd: float | None
    rtd: float | None
    alt: float | None
    seq: int


def fresh(node):
    if node and node.get("status") == "OK" and node.get("age_ms") is not None and 0 <= node["age_ms"] <= 3000:
        return node.get("raw_temperature_c")


def read(rows, threshold):
    counts = Counter()
    runs = []
    history = deque(maxlen=10)
    last = None
    active = False
    dacs = set()
    for row in rows:
        counts["read"] += 1
        p = row["p"]
        if isinstance(p, str):
            p = json.loads(p)
        model = (p["norm"] or {}).get("model_id")
        if not p["snapshot_ok"] or model not in (t.NOR11_MODEL, *t.NOR_H_WINDOWS):
            counts["unsupported_or_bad"] += 1
            last = None
            continue
        r = t.point(p)
        if r is None or r.dac is None:
            counts["no_lap_or_dac"] += 1
            last = None
            continue
        dacs.add(r.dac)
        key = model, p["reset"], r.dac
        stamp = datetime.fromisoformat(p["time"]).timestamp()
        if not last or key != last[0] or r.seq != last[1]+1 or stamp < last[2]:
            history.clear()
            active = False
            counts["runs"] += 1
        last = key, r.seq, stamp
        lo = p.get("lo")
        if r.high <= threshold or (lo is not None and not lo < threshold):
            counts["threshold_fail"] += 1
            history.clear()
            active = False
            continue
        history.append((r.high, lo))
        if len(history) < 10:
            counts["warmup"] += 1
            continue
        high = mean(x for x, _ in history)
        low = mean(y for _, y in history) if all(y is not None for _, y in history) else None
        if not active:
            runs.append([])
            active = True
        if t.NOR_H_WINDOWS.get(model) == 10:
            w = p["norm"]
            if w["high10_seconds"] != 10 or abs(w["high10_mv"] - high) > 1e-6:
                raise ValueError(f"detail {row['id']}: stored and replayed H10 disagree")
            counts["H10_verified"] += 1
        runs[-1].append(Second(r.raw, high, low, r.temp, fresh(p.get("rtd")), r.alt, r.seq))
    return runs, counts, dacs


def optional(xs):
    vals = [v for v in xs if v is not None]
    return mean(vals) if len(vals) >= 48 else None


@dataclass
class Minute:
    run: int
    start: int
    rows: list
    pd: float
    rtd: float
    alt: float


def minutes(runs):
    return [Minute(i, b[0].seq, b, *(optional(getattr(s, k) for s in b)
                                   for k in ("pd", "rtd", "alt")))
            for i, run in enumerate(runs) for j in range(0, len(run)-59, 60)
            for b in [run[j:j+60]]]


def features(s, threshold):
    # Scale polynomial columns for stability. LogRC is time to cross a
    # fixed threshold for a hypothetical rising exponential, not a waveform fit.
    x = (s.high - 345)/10
    margin = s.high - threshold
    f = dict(H=x, H2=x*x, H3=x*x*x, INV=10/margin)
    if s.low is not None:
        f.update(D=(s.high-s.low-135)/10, RC=math.log((s.high-s.low)/margin))
    return f


def dot(a, b):
    return math.fsum(x*y for x, y in zip(a, b))


def solve(matrix):
    # Least squares by modified Gram-Schmidt QR with reorthogonalization.
    cols = list(zip(*matrix))
    y = cols.pop()
    q, rhs = [], []
    R = [[0.0]*len(cols) for _ in cols]
    for j, col in enumerate(cols):
        v = list(col)
        for _ in range(2):
            for i, u in enumerate(q):
                z = dot(u, v)
                R[i][j] += z
                v = [a-z*b for a, b in zip(v, u)]
        norm = math.sqrt(dot(v, v))
        if norm < 1e-7*max(1, math.sqrt(dot(col, col))):
            return None
        R[j][j] = norm
        q.append([a/norm for a in v])
        rhs.append(dot(q[-1], y))
    for i in reversed(range(len(cols))):
        rhs[i] = (rhs[i]-dot(R[i][i+1:], rhs[i+1:]))/R[i][i]
    return rhs


def fit(blocks, names, threshold):
    groups = {}
    for b in blocks:
        fs = [features(s, threshold) for s in b.rows]
        row = [mean(f[n] for f in fs) for n in names] + [mean(s.raw for s in b.rows)]
        groups.setdefault(b.run, []).append(row)
    matrix = []
    for rows in groups.values():
        center = list(map(mean, zip(*rows)))
        matrix.extend([[v-c for v, c in zip(row, center)] for row in rows])
    if len(matrix)-len(groups) < max(10, 4*len(names)):
        return None
    return solve(matrix)


def lag_pairs(blocks, lag):
    index = {(b.run, b.start): i for i, b in enumerate(blocks)}
    return [(i, index[key]) for i, b in enumerate(blocks)
            for key in [(b.run, b.start+60*lag)] if key in index]


def slope(x, y):
    if len(x) < 5 or max(x)-min(x) < .02:
        return None
    mx, my = mean(x), mean(y)
    return sum((u-mx)*(v-my) for u, v in zip(x, y))/sum((u-mx)**2 for u in x)


def fmt(v, decimals=1):
    return "--" if v is None else f"{v:.{decimals}f}"


JOINS = (355, 360, 365, 370, 375)


@dataclass(frozen=True)
class Hybrid:
    """Predict RAW relative to the H10 zero. Same intercept at every crossover.

    H10R and H10Q join at J with possible slope change. Only the pulse-span
    term tapers in [J-5,J]. H10QB blends the whole anchored Q with H10 over
    [J-5,J+5] (zero weight derivative at both ends). Coefficients are the
    unrestricted training fits, not optimized again for each transition.
    """
    family: str
    join: float
    coeff: dict
    threshold: float
    anchor: float

    def predict(self, s):
        h, j = s.high, self.join
        linear = -t.K*(h-t.REF)
        blend = self.family == "H10QB"
        if h >= j + (5 if blend else 0):
            return linear
        span = h-s.low
        c = self.coeff
        if self.family == "H10R":
            shape = c["RC"]*math.log((j-self.threshold)/(h-self.threshold))
            amplitude = c["RC"]*math.log(span/self.anchor)
        else:
            x, xj = (h-345)/10, (j-345)/10
            shape = c["H"]*(x-xj) + c["H2"]*(x*x-xj*xj)
            amplitude = c["D"]*(span-self.anchor)/10
        low = -t.K*(j-t.REF) + shape
        if not blend:
            return low + min(1.0, (j-h)/5)*amplitude
        u = min(1.0, (j+5-h)/10)
        return linear + u*u*(3-2*u)*(low+amplitude-linear)


def hybrids(fits, threshold, anchor):
    return {f"{family}@{j}": Hybrid(family, j, fits[source], threshold, anchor)
            for family, source in (("H10R","LogRC"), ("H10Q","QuadDelta"),
                                   ("H10QB","QuadDelta"))
            if source in fits for j in JOINS}


def replay_minutes(blocks, coef, threshold):
    if isinstance(coef, Hybrid):
        predict = coef.predict
    else:
        def predict(s):
            f = features(s, threshold)
            return sum(c*f[k] for k, c in coef.items())
    means, scatter = [], []
    for b in blocks:
        laps = [s.raw-predict(s) for s in b.rows]
        means.append(mean(laps))
        scatter.append(stdev(laps)*1000)
    return means, scatter


def band_key(b):
    return 5*math.floor(mean(s.high for s in b.rows)/5)


def band_report(train, test, results, detail):
    # Center once per continuous test run, NEVER separately by voltage band.
    # Thus systematic shifts between voltage bands contribute to band RMS.
    training = Counter(map(band_key, train))
    by_run, bins = {}, {}
    for i,b in enumerate(test):
        by_run.setdefault(b.run, []).append(i)
        bins.setdefault(band_key(b), []).append(i)
    residual = {}
    for name,(ys,_) in results.items():
        center = {r:mean(ys[i] for i in idx) for r,idx in by_run.items()}
        residual[name] = [1000*(y-center[b.run]) for y,b in zip(ys,test)]
    print("\n5 mV bands by minute-mean HIGH10 [mV,mV+5); counts in complete minutes.")
    print("RMS ps of minute means about each test run's mean, NOT band mean. "
          "Includes real motion. Sparse bands are exploratory.")
    print(" mV train test runs   PD C range        DELTA10 mV range     sec outside train H/D")
    tr = [s for b in train for s in b.rows]
    hmin, hmax = min(s.high for s in tr), max(s.high for s in tr)
    d = [s.high-s.low for s in tr if s.low is not None]
    dmin, dmax = (min(d),max(d)) if d else (None,None)
    for v, idx in sorted(bins.items()):
        rows = [s for i in idx for s in test[i].rows]
        spans = [s.high-s.low for s in rows if s.low is not None]
        h_out = sum(not hmin <= s.high <= hmax for s in rows)
        d_out = (sum(not dmin <= x <= dmax for x in spans)
                 if d and len(spans)==len(rows) else "--")
        print(f"{v:3} {training[v]:5} {len(idx):4} {len({test[i].run for i in idx}):4}   "
              f"{span(test[i].pd for i in idx):<17} {span(spans):<20} {h_out}/{d_out} of {len(rows)}")
    metrics = ["RMS"] + (["BIAS", "SD60"] if detail else [])
    for metric in metrics:
        print(metric, "ps | columns = lower HIGH10 edge; BIAS signed run-centered; SD60 median within minute")
        # Avoid overflowing a standard terminal on campaigns with a large span.
        for start in range(0, len(bins), 9):
            cols = sorted(bins)[start:start+9]
            print(f"{'model':<10}"+"".join(f"{v:>10}" for v in cols))
            for name, errors in residual.items():
                if name not in ("RAW","H10","LogRC","QuadDelta") and "@" not in name:
                    continue
                cells = []
                for v in cols:
                    idx = bins[v]
                    if metric == "SD60":
                        value = median(results[name][1][i] for i in idx)
                    elif metric == "BIAS":
                        value = mean(errors[i] for i in idx)
                    else:
                        value = math.sqrt(mean(errors[i]**2 for i in idx))
                    cells.append(f" {value:9.1f}")
                print(f"{name:<10}"+"".join(cells))


def score(blocks, pairs, coef, threshold, replay=None):
    means, scatter = replay if replay is not None else replay_minutes(blocks, coef, threshold)
    def delta(i, j):
        return 1000*(means[j]-means[i])
    rms = [math.sqrt(mean(delta(i,j)**2 for i,j in ps)) if ps else None for ps in pairs]
    slopes, direction = [], [[], []]
    for key in ("pd", "rtd"):
        x, y = [], []
        for i,j in pairs[1]:
            a, b = getattr(blocks[i], key), getattr(blocks[j], key)
            if a is None or b is None:
                continue
            x.append(b-a)
            y.append(means[j]-means[i])
            if key == "pd" and abs(x[-1]) >= .05:
                direction[int(x[-1] < 0)].append(abs(delta(i,j)))
        slopes.append(slope(x,y))
    end = delta(0,-1) if blocks[0].run == blocks[-1].run else None
    return [median(scatter), stdev(means)*1000, *rms, end,
            *(median(d) if d else None for d in direction), *slopes]


def span(xs):
    vals = [x for x in xs if x is not None]
    return f"{min(vals):.3f}..{max(vals):.3f}" if vals else "--"


def compare(label, train, test, threshold, bands="rms"):
    print(f"\n{label}: train/test minutes {len(train)}/{len(test)}")
    if len(train) < 15 or len(test) < 5:
        print("Insufficient minutes.")
        return False
    have_low = all(s.low is not None for b in train+test for s in b.rows)
    models = {"Linear":"H", "Quad":"H H2", "Cubic":"H H2 H3", "Inverse":"INV"}
    if have_low:
        models.update(LogRC="RC", HighLow="H D", QuadDelta="H H2 D")
    else:
        print("Missing LOW1: skipping paired models, retaining all HIGH minutes.")
    h = [s.high for b in train for s in b.rows]
    lo, hi = min(h), max(h)
    obs = [s.high for b in test for s in b.rows]
    outside = sum(not lo <= v <= hi for v in obs)
    print(f"Test sequence {test[0].start}..{test[-1].start+59}; minimum H10 margin {min(obs)-threshold:.2f} mV")
    print(f"H10 train {span(h)} test {span(obs)} mV; outside train H range {outside}/{len(obs)}")
    if have_low:
        print("DELTA10 train/test mV", *(span(s.high-s.low for b in group for s in b.rows)
                                          for group in (train, test)))
    pairs = [lag_pairs(test,k) for k in (1,10,60)]
    print("Pairs 1/10/60m:", *(len(ps) for ps in pairs),
          "| test runs:", len({b.run for b in test}))
    changes = [test[j].pd-test[i].pd for i,j in pairs[1]
               if test[j].pd is not None and test[i].pd is not None]
    print("Warm/cool 10m pairs:", sum(x>=.05 for x in changes), sum(x<=-.05 for x in changes))
    print("model        SD60   SDmins     RMS1    RMS10    RMS60      end     warm     cool      PD     RTD")
    fits = {"RAW":{}, "H10":{"H":-10*t.K}}
    for name, spec in models.items():
        keys = spec.split()
        coeff = fit(train, keys, threshold)
        if coeff is not None:
            fits[name] = dict(zip(keys,coeff))
        else:
            print(name, "omitted: insufficient independent voltage variation")
    candidates = fits.copy()
    if have_low:
        anchor = median(s.high-s.low for b in train for s in b.rows)
        candidates.update(hybrids(fits, threshold, anchor))
    results = {}
    for name,coef in candidates.items():
        results[name] = replay_minutes(test,coef,threshold)
        vals = score(test,pairs,coef,threshold,results[name])
        print(f"{name:<10}"+"".join(f" {fmt(v, 3 if i>=8 else 1):>8}" for i,v in enumerate(vals)))
    print("Fitted RAW coefficients (to subtract):", " | ".join(
        name+" "+",".join(f"{k}={v:.6g}" for k,v in c.items())
        for name,c in fits.items() if name not in ("RAW","H10")))
    if have_low:
        print(f"Training median DELTA anchor {anchor:.5f} mV; test coverage in seconds:")
        print(" join    below J-5    J-5..J    J..J+5    >=J+5")
        for j in JOINS:
            a,b,c = [sum(x < edge for x in obs) for edge in (j-5,j,j+5)]
            print(f"{j:5} {a:12} {b-a:9} {c-b:9} {len(obs)-c:9}")
    if bands != "off":
        band_report(train,test,results,bands=="full")
    return True


def load(name, args):
    rows = t.campaign_rows(name, SQL, args, include_gnss=True, include_laser_dac=True)
    runs, counts, dacs = read(rows, args.threshold)
    blocks = minutes(runs)
    print(name, dict(counts), "DAC V",span(dacs), "complete minutes", len(blocks),
          "tail seconds omitted",sum(len(r)%60 for r in runs))
    for key in ("pd","rtd","alt"):
        vals = [getattr(b,key) for b in blocks]
        print(key, span(vals), "minutes",sum(v is not None for v in vals))
    if len(dacs) > 1:
        print("CAUTION: variable DAC; run splits may leave little data.")
    return blocks,dacs


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("campaign")
    p.add_argument("--validate", metavar="OTHER_CAMPAIGN", action="append",
                   help="repeat to reuse one frozen training snapshot")
    p.add_argument("--bands", choices=("off","rms","full"), default="rms",
                   help="5 mV residual RMS; full also prints bias and short-term SD")
    p.add_argument("--threshold",type=float,default=300.0,help="Comparator threshold in mV")
    t.add_read_arguments(p)
    args = p.parse_args(argv)
    t.validate_read_arguments(p,args)
    if not 0 < args.threshold < min(JOINS) or args.campaign in (args.validate or []):
        p.error("Use 0 < threshold < 355 mV and a distinct validation campaign")
    print("READ ONLY | 10s trailing voltage; threshold mV",args.threshold)
    print("H=(HIGH10-345)/10; D=(HIGH10-LOW10-135)/10; H2,H3=powers of H.")
    print("INV=10/(HIGH10-threshold); RC=ln((HIGH10-LOW10)/(HIGH10-threshold)).")
    print("Equal-weight full minute fits; per-run intercepts removed. Scores are changes, not absolute LAP.")
    print("ps: median within-minute SD, SD of minute means, RMS changes at 1/10/60 min, last-first minute,")
    print("median absolute 10m changes on PD warming/cooling >=0.05 C; PD/RTD: 10m change slope ns/C.")
    print("SDmins includes run offsets. No end across runs. Overlapping pairs; no significance claims.")
    print("H10R=LogRC, H10Q=QuadDelta below J; DELTA effect fades over last 5 mV. "
          "H10QB=smooth QuadDelta/H10 blend J +/- 5 mV. Above transition: production H10.")
    print("All fits use training data only. Train on stationary campaigns. No automatic selection.")
    blocks,dacs = load(args.campaign,args)
    if args.validate:
        ok = True
        for name in args.validate:
            test,other = load(name,args)
            if other != dacs:
                print("CAUTION: DAC selections differ.")
            ok &= compare(f"EXTERNAL: {args.campaign} -> {name}",blocks,test,args.threshold,args.bands)
    else:
        # Purge boundary minute: neither fold shares trailing voltage samples.
        mid = len(blocks)//2
        a,b = blocks[:mid],blocks[mid+1:]
        ok = compare("FIRST -> SECOND",a,b,args.threshold,args.bands)
        ok &= compare("SECOND -> FIRST (retrospective)",b,a,args.threshold,args.bands)
    print("Check excursions outside training range. On moving runs, reduced drift can erase real changes.")
    return 0 if ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
