"""Read-only stationary fixed-DAC replay. No service, database or hardware access.

zt photons_fixed fixed.csv --baseline 5143.858576344
zt photons_fixed sweep.csv --baseline 5143.858576344 --steps 1 17

zt photons_fixed fixed185.csv --baseline 5143.858576344 --live --minutes

For one step, split measurement time around a ten-minute exclusion.
For two separate visits, train on the earlier one and test on the later.
Keep the physical threshold and optics unchanged throughout the recording.
"""
import argparse
import csv
import math
from collections import defaultdict
from statistics import fmean, stdev


def read(path, steps=None, live=False):
    visits = defaultdict(list)
    settings = set()
    with open(path, newline="", encoding="utf-8-sig") as stream:
        # The sweep writes one physical line per receipt.
        lines = (line for line in stream if line.endswith("\n")) if live else stream
        for r in csv.DictReader(lines):
            step = int(r["step"])
            if steps and step not in steps:
                continue
            if r["phase"] != "measure":
                continue
            settings.add((r["profile"], r["revision"], int(r["dac_code"]), float(r["dac_v"])))
            seq = int(r["sequence"])
            if visits[step] and seq != visits[step][-1]["sequence"] + 1:
                raise ValueError("sequence gap or reset within measurement")
            r["sequence"] = seq
            for k in ("pd_c", "rtd_c", "high_mv", "low_mv", "delta_ns",
                      "local_lap_ns", "wf", "b_ns"):
                r[k] = float(r[k]) if r[k] else None
                if r[k] is not None and not math.isfinite(r[k]):
                    raise ValueError(f"nonfinite {k} at {seq}")
            visits[step].append(r)
    if live and not visits:
        print("Waiting for the first complete measurement row.")
        return [], []
    if len(settings) != 1 or (steps and list(visits) != steps):
        raise ValueError("select one fixed DAC/profile/revision and existing steps in time order")
    profile, rev, code, volts = settings.pop()
    print(f"{profile} rev {rev}  {volts:.6f} V  code {code}  measurement only")
    if steps:
        a, b = visits.values()
        if b[0]["sequence"] <= a[-1]["sequence"]:
            raise ValueError("overlapping visits")
        return a, b
    if len(visits) != 1:
        raise ValueError("use --steps FIRST SECOND for two visits")
    rows, = visits.values()
    if live:
        # Fixed partition for the planned two-hour measurement, even during collection.
        if len(rows) > 7200:
            raise ValueError("--live expects one 7200-second measurement")
        print(f"Snapshot {len(rows)}/7200 s. Fit 1..3300, omit 3301..3900, test 3901..7200.")
        return rows[:3300], rows[3900:]
    n = (len(rows) - 600) // 2
    if n < 600:
        raise ValueError("need at least 1800 measurement seconds for a single visit")
    return rows[:n], rows[-n:]


def point(r, baseline):
    d = r["delta_ns"]
    if (d is None or abs(d) < 1 or r["high_mv"] is None or
            int(r["pairs"]) <= 0 or int(r["pairs"]) != int(r["input"]) or
            any(r[k] is None for k in ("local_lap_ns", "wf", "b_ns"))):
        return None
    # Invert the recorded local predictor. RAW can cover a different population.
    rise = r["local_lap_ns"] - r["wf"] * d - r["b_ns"]
    return rise - baseline, d, r["high_mv"]


def keys(p):
    _, d, h = p
    return ("constant", 0), ("HIGH1", round(h)), ("FL-RL", round(2*d))


def fit(points):
    # Least squares for R + w*D = baseline, one weight per bin.
    sums = defaultdict(lambda: [0, 0., 0.])
    for p in points:
        if p is None:
            continue
        y, d, _ = p
        for k in keys(p):
            s = sums[k]
            s[0] += 1
            s[1] -= y*d
            s[2] += d*d
    return {k: num/den for k, (n, num, den) in sums.items() if n >= 10}


def predict(model, p):
    if p is None:
        return {}
    y, d, _ = p
    return {k[0]: 1000*(y + d*model[k]) for k in keys(p) if k in model}


def fit_lines(points):
    # Minimize sum((R - baseline + D*(a + b*(X-center)))**2).
    # D²-weighted centering gives a equal to the constant least-squares weight.
    rows = [p for p in points if p is not None]
    lines = {}
    if len(rows) < 10:
        return lines
    mass = math.fsum(d*d for y, d, h in rows)
    a = -math.fsum(y*d for y, d, h in rows)/mass
    for name, i in (("Dlin", 1), ("Hlin", 2)):
        xs = [p[i] for p in rows]
        lo, hi = min(xs), max(xs)
        if lo == hi:
            continue
        center = math.fsum(p[i]*p[1]**2 for p in rows)/mass
        z = [(p[i]-center)*p[1] for p in rows]
        b = -math.fsum(t*(p[0]+a*p[1]) for t, p in zip(z, rows))/math.fsum(t*t for t in z)
        lines[name] = i, lo, hi, center, a, b
    return lines


def predict_lines(lines, p):
    if p is None:
        return {}
    y, d, _ = p
    return {name: 1000*(y + d*(a + b*(p[i]-center)))
            for name, (i, lo, hi, center, a, b) in lines.items() if lo <= p[i] <= hi}


def blocks(errors, size):
    for i in range(0, len(errors)-size+1, size):
        chunk = errors[i:i+size]
        if None not in chunk:
            yield fmean(chunk)


def describe(name, rows):
    print(f"{name} {len(rows)} s  {rows[0]['utc']} to {rows[-1]['utc']}")
    for k in ("pd_c", "rtd_c", "high_mv", "low_mv", "delta_ns"):
        v = [r[k] for r in rows if r[k] is not None]
        if v:
            print(f"  {k:10} {min(v):8.3f} .. {max(v):8.3f}  "
                  f"first/last minute means {minute(rows[:60], k)} / {minute(rows[-60:], k)}")
    print("  |D| < 1 ns:", sum(r["delta_ns"] is not None and abs(r["delta_ns"]) < 1
                               for r in rows), "s")


def minute(rows, k):
    v = [r[k] for r in rows if r[k] is not None]
    return f"{fmean(v):.3f}" if v else "--"


def report(train, test, baseline, minutes=False):
    if not train:
        return
    if not test:
        describe("FIT snapshot", train)
        print("Waiting for measurement second 3901. No test scores yet.")
        return
    print(f"Reference {baseline:.9f} ns. Full pairs, |D| >= 1 ns, measured HIGH1.")
    print("1 mV / 0.5 ns nearest bins, >=10 fit seconds, no extrapolation.")
    describe("FIT", train)
    describe("TEST", test)
    points = [point(r, baseline) for r in train]
    model = fit(points)
    print("Eligible fit seconds", sum(p is not None for p in points),
          " constant wF", model.get(("constant", 0), "--"))
    lines = fit_lines(points)
    for name, (i, lo, hi, center, a, b) in lines.items():
        axis = "FL-RL (ns)" if i == 1 else "HIGH1 (mV)"
        print(f"{name} wF = {a:.12g} {b:+.12g} * (X - ({center:.12g})), "
              f"X = {axis}, fit range {lo:.6f} .. {hi:.6f}")
    out = []
    for r in test:
        p = point(r, baseline)
        out.append({**predict(model, p), **predict_lines(lines, p)})
    names = ("constant", "HIGH1", "FL-RL", "Hlin", "Dlin")
    print("Test coverage (seconds):", {k: sum(k in r for r in out) for k in names})
    print("Common test seconds", sum(len(r) == len(names) for r in out), "/", len(test))
    print("Support  Weight      Block      N     Bias ps      SD ps     RMS ps")
    groups = [("full", names[:1]), ("linear", ("constant", "Hlin", "Dlin")),
              ("lookup", names[:3]), ("all", names)]
    groups.extend((k, ("constant", k)) for k in names[1:])
    for label, required in groups:
        for name in required:
            errors = [r[name] if all(k in r for k in required) else None for r in out]
            for size in (1, 60, 600):
                v = list(blocks(errors, size))
                prefix = f"{label:8} {name:9} {size:5}s {len(v):6}"
                if not v:
                    print(prefix, " --")
                    continue
                sd = f"{stdev(v):10.2f}" if len(v) > 1 else "        --"
                print(f"{prefix} {fmean(v):11.2f} {sd} {math.sqrt(fmean(x*x for x in v)):10.2f}")
    print("Compare only within a support group. Blocks are disjoint, anchored at test start.")
    if not any(len(r) == len(names) for r in out):
        print("No common support for all five models.")
    if minutes:
        print("Test minute means in ps relative to reference. -- requires more coverage.")
        print(" min     PD C    RTD C   HIGH mV     D ns", *(f"{k:>10}" for k in names))
        for i in range(0, len(test)-59, 60):
            chunk = test[i:i+60]
            sensors = [minute(chunk, k) for k in ("pd_c", "rtd_c", "high_mv", "delta_ns")]
            values = []
            for k in names:
                v = [r.get(k) for r in out[i:i+60]]
                values.append("        --" if None in v else f"{fmean(v):10.2f}")
            print(f"{i//60+1:4}", *(f"{v:>8}" for v in sensors), *values)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv")
    parser.add_argument("--baseline", type=float, required=True, help="stationary reference LAP in ns")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--live", action="store_true",
                      help="snapshot a growing single-step 7200-second CSV once")
    parser.add_argument("--minutes", action="store_true", help="print complete test minutes")
    mode.add_argument("--steps", type=int, nargs=2, metavar=("FIRST", "SECOND"))
    args = parser.parse_args()
    if not math.isfinite(args.baseline) or args.baseline <= 0:
        parser.error("positive finite reference required")
    try:
        report(*read(args.csv, args.steps, args.live), args.baseline, args.minutes)
    except (OSError, KeyError, ValueError, TypeError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
