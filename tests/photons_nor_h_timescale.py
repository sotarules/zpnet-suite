"""Compare fixed NOR-H at different bandwidths on exactly matched LAP seconds.

    zt photons_nor_h_timescale HIGH1-1 --fast
    zt photons_nor_h_timescale Bench1 Bench2 --windows 1,5,10,30,60

No writes, live commands, coefficient changes or future samples in the filter.
"""

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass
from datetime import datetime
from statistics import fmean, median

from zpnet.shared.photons_voltage import (
    NOR11_MODEL,
    NOR_H_COEFFICIENTS,
    NOR_H_MODEL,
    NOR_H_WINDOWS, nor_h_label,
    VOLTAGE_MODELS,
    fragment_high1,
    voltage_adjustment,
)
from zpnet.shared.report_db import (
    add_read_arguments,
    campaign_rows,
    validate_read_arguments,
)

WINDOWS = (1, 5, 10, 15, 30, 60, 120, 300)
K = NOR_H_COEFFICIENTS["slope_ns_per_mv"]
REF = NOR_H_COEFFICIENTS["reference_mv"]
PROJECTION = """
SELECT id, schema #>> '{}' AS report_schema, jsonb_build_object(
    'time', published_at_utc, 'sequence', sequence,
    'acquisition', photons #> '{stats,acquisition_id}',
    'reset', photons #> '{stats,reset_count}',
    'snapshot_ok', photons #> '{snapshot_ok}',
    'pd_out', jsonb_strip_nulls(jsonb_build_object(
        'sample_count', photons #> '{pd_out,sample_count}',
        'high_sum_counts', photons #> '{pd_out,high_sum_counts}',
        'high_sum_squares_counts', photons #> '{pd_out,high_sum_squares_counts}',
        'low1_mv', photons #> '{pd_out,low1_mv}',
        'low_sample_count', photons #> '{pd_out,low_sample_count}',
        'low_sum_counts', photons #> '{pd_out,low_sum_counts}',
        'high1_mv', photons #> '{pd_out,high1_mv}')),
    'norm', photons #> '{voltage_normalization}',
    'race', photons #> '{race,flight_ns}',
    'raw', measurement -> 'raw_flight_ns',
    'altitude', gnss -> 'altitude_m',
    'gnss_fresh', gnss #> '{announcement,source_fresh}',
    'gnss_mode', gnss #> '{integrity,pos_mode}',
    'pd', COALESCE(environment -> 'pd', receiver),
    'dac', laser_dac -> 'commanded_dac_v') AS p
"""


@dataclass(frozen=True)
class Point:
    seq: int
    raw: float
    high: float
    temp: float | None
    alt: float | None
    dac: float | None


def point(p):
    """Use the recorded pre-correction mean, never correct published NOR-H twice."""
    w = p["norm"]
    if p["acquisition"] != VOLTAGE_MODELS[w["model_id"]][0]:
        raise ValueError("acquisition/model mismatch")
    adc = p["pd_out"]
    fragment_high1(w, adc)
    raw, pub = w["raw_flight_ns"], w["published_flight_ns"]
    if raw != p["raw"] or pub != p["race"] or raw["n"] != pub["n"]:
        raise ValueError("inconsistent flight populations")
    high = adc["high_sum_counts"] / adc["sample_count"] * 3300 / 4095 if adc["sample_count"] else 0
    adj = voltage_adjustment(w, high)
    if not math.isclose(adj, w["adjustment_ns"], rel_tol=0, abs_tol=1e-9):
        raise ValueError("recorded adjustment mismatch")
    if not raw["n"]:
        return None
    if not math.isclose(raw["mean"] + adj, pub["mean"], rel_tol=0, abs_tol=1e-8):
        raise ValueError("published LAP != raw + adjustment")
    pd = p["pd"] or {}
    age = pd.get("age_ms")
    fresh = (
        pd.get("status") == "OK"
        and pd.get("stale") is not True
        and age is not None
        and 0 <= age <= 3000
        and pd.get("source") in (None, "PI.I2C1.BME280.0x77")
    )
    alt = p["altitude"] if p["gnss_fresh"] is True and p["gnss_mode"] != "TO" else None
    return Point(
        int(p["sequence"]), raw["mean"], high, pd.get("raw_temperature_c") if fresh else None, alt, p["dac"]
    )


def read(rows):
    counts = Counter()
    runs = []
    last = None
    for row in rows:
        counts["scanned"] += 1
        p = json.loads(row["p"]) if isinstance(row["p"], str) else row["p"]
        model = (p["norm"] or {}).get("model_id")
        if p["snapshot_ok"] is not True or (model != NOR11_MODEL and model not in NOR_H_WINDOWS):
            counts["bad_snapshot" if p["snapshot_ok"] is not True else "unsupported_model"] += 1
            last = None
            continue
        try:
            r = point(p)
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"detail {row['id']}: {exc}") from exc
        if r is None:
            counts["no_lap"] += 1
            last = None
            continue
        stamp = datetime.fromisoformat(p["time"]).timestamp()
        key = model, p["reset"], r.dac
        # Sequence is the instrument cadence, not the jittery Pi publication time.
        if last is None or key != last[0] or r.seq != last[1] + 1 or stamp < last[2]:
            runs.append([])
        runs[-1].append(r)
        last = key, r.seq, stamp
        counts["RAW" if model == NOR11_MODEL else nor_h_label(model)] += 1
    return runs, counts


def replay(run, windows):
    """Trailing rectangular means including this second. Same warm-up for RAW."""
    sums = [0.0]
    out = []
    for i, r in enumerate(run, 1):
        sums.append(sums[-1] + (r.high - REF))
        if i >= max(windows):
            laps = (r.raw,) + tuple(r.raw + K * (sums[i] - sums[i - w]) / w for w in windows)
            out.append((r, laps))
    return out


def sd(xs):
    m = fmean(xs)
    return math.sqrt(math.fsum((x - m) ** 2 for x in xs) / (len(xs) - 1))


def fit(pairs):
    """Observed Pearson r and additive slope minimizing variance, not a calibration."""
    if len(pairs) < 3:
        return None, None
    x, y = zip(*pairs)
    a, b = fmean(x), fmean(y)
    xx = math.fsum((v - a) ** 2 for v in x)
    yy = math.fsum((v - b) ** 2 for v in y)
    xy = math.fsum((v - a) * (u - b) for v, u in pairs)
    if xx < 1e-18:
        return None, None
    return (xy / math.sqrt(xx * yy) if yy > 1e-18 else None), -xy / xx


def fmt(x, n=2):
    return "--" if x is None else f"{x:.{n}f}"


def span(xs):
    xs = [x for x in xs if x is not None]
    return f"{min(xs):.4f}..{max(xs):.4f}" if xs else "--"


def chunks(run, size):
    for i in range(0, len(run) - size + 1, size):
        yield run[i : i + size]


def sensitivity(runs, scales):
    print("Adjacent changes of nonoverlapping block means (no fitted correction applied)")
    print("seconds    pairs   r(dHIGH,dRAW)   best additive ns/mV  SD dHIGH mV")
    for size in scales:
        pairs = []
        for run in runs:
            prev = None
            for block in chunks(run, size):
                h = fmean(r.high for r in block)
                y = fmean(r.raw for r in block)
                if prev is not None:
                    pairs.append((h - prev[0], y - prev[1]))
                prev = h, y
        corr, slope = fit(pairs)
        noise = sd([p[0] for p in pairs]) if len(pairs) >= 2 else None
        print(f"{size:7} {len(pairs):8} {fmt(corr, 3):>14} {fmt(slope, 5):>20} {fmt(noise, 4):>12}")


@dataclass
class Minute:
    run: int
    seq: int
    alt: float | None
    temp: float | None
    means: tuple
    scatter: tuple


def minutes(series):
    for j, run in enumerate(series):
        for block in chunks(run, 60):
            rows, values = zip(*block)
            alt = [r.alt for r in rows if r.alt is not None]
            temp = [r.temp for r in rows if r.temp is not None]
            cols = list(zip(*values))
            yield Minute(
                j,
                rows[0].seq,
                median(alt) if len(alt) >= 48 else None,
                fmean(temp) if len(temp) >= 48 else None,
                tuple(map(fmean, cols)),
                tuple(1000 * sd(c) for c in cols),
            )


def summit(ms, margin, duration):
    heights = [m.alt for m in ms if m.alt is not None]
    if not heights or max(heights) - min(heights) < max(150, 3 * margin):
        return None
    floor = max(heights) - margin
    best = []
    current = []
    for i, m in enumerate(ms):
        if m.alt is None or m.alt < floor:
            current = []
            continue
        if current and m.run != ms[i - 1].run:
            current = []
        current.append(i)
        if len(current) > len(best):
            best = current
    if len(best) < duration:
        return None
    return best[0], best[-1] + 1


def differences(ms, lag, col):
    return [(a, b, b.means[col] - a.means[col]) for a, b in zip(ms, ms[lag:]) if a.run == b.run]


def table(label, ms, names):
    if not ms:
        print(label, "no complete matched minutes")
        return
    print(
        f"\n{label}: {len(ms)} full minutes; alt m {span(m.alt for m in ms)}; "
        f"PD C {span(m.temp for m in ms)}"
    )
    print("model   medSD60  p90SD60  win%   SDmeans  RMS1m  RMS10m  RMS60m  dLAP/dPD  dLAP/dALT")
    print("           ps       ps             ps       ps      ps      ps      ns/C      ns/km")
    for i, name in enumerate(names):
        scatter = sorted(m.scatter[i] for m in ms)
        wins = 100 * sum(m.scatter[i] < m.scatter[0] for m in ms) / len(ms)
        long_sd = 1000 * sd([m.means[i] for m in ms]) if len(ms) > 1 else None
        rms = []
        for lag in (1, 10, 60):
            d = differences(ms, lag, i)
            rms.append(1000 * math.sqrt(fmean(v * v for _, _, v in d)) if d else None)
        # First differences prevent level offsets across resets from entering slopes.
        d = differences(ms, 1, i)
        temp = [(b.temp - a.temp, v) for a, b, v in d if None not in (a.temp, b.temp)]
        alt = [((b.alt - a.alt) / 1000, v) for a, b, v in d if None not in (a.alt, b.alt)]
        t = (
            -fit(temp)[1]
            if len(temp) >= 5 and max(x for x, _ in temp) - min(x for x, _ in temp) >= 0.02
            else None
        )
        h = (
            -fit(alt)[1]
            if len(alt) >= 5 and max(x for x, _ in alt) - min(x for x, _ in alt) >= 0.05
            else None
        )
        print(
            f"{name:7} {median(scatter):7.1f} {scatter[math.ceil(0.9 * len(ms)) - 1]:8.1f} "
            f"{fmt(wins, 1) if i else '--':>5} {fmt(long_sd, 1):>9} "
            + " ".join(f"{fmt(x, 1):>7}" for x in rms)
            + f" {fmt(t, 3):>9} {fmt(h, 3):>10}"
        )
    print(
        "RMS pairs at 1/10/60 min:",
        *(len(differences(ms, k, 0)) for k in (1, 10, 60)),
        "| adjacent PD/alt pairs:",
        len(temp),
        len(alt),
    )


def thermal_pairs(ms, names):
    """Compare larger PD changes with quiet intervals at similar endpoint altitude."""
    for lag in (1, 10, 60):
        pairs = [
            (a, b)
            for a, b, _ in differences(ms, lag, 0)
            if None not in (a.temp, b.temp, a.alt, b.alt) and abs(b.alt - a.alt) <= 30
        ]
        moving = [(a, b) for a, b in pairs if abs(b.temp - a.temp) >= 0.05]
        quiet = [(a, b) for a, b in pairs if abs(b.temp - a.temp) <= 0.01]
        print(
            f"\n{lag}m pairs with endpoint altitude within 30m: PD change >=0.05C N={len(moving)}, "
            f"<=0.01C N={len(quiet)}"
        )
        if len(moving) < 5 and len(quiet) < 5:
            print("Insufficient pairs; no thermal comparison at this lag.")
            continue
        print("Median absolute change in minute LAP (ps); pairs may overlap")
        print("PD change  " + "".join(f"{n:>10}" for n in names))
        for label, group in [(">=0.05C", moving), ("<=0.01C", quiet)]:
            if len(group) >= 5:
                changes = [
                    1000 * median(abs(b.means[i] - a.means[i]) for a, b in group) for i in range(len(names))
                ]
                print(f"{label:11}" + "".join(f"{v:10.1f}" for v in changes))


def route(ms, names, args):
    plateau = summit(ms, args.summit_margin_m, args.summit_minutes)
    if not plateau:
        print("No resolved summit; skipping route contrasts.")
        return
    start, end = plateau
    up, top, down = ms[:start], ms[start:end], ms[end:]
    print(f"High plateau candidate: run {top[0].run + 1}, sequence {top[0].seq}..{top[-1].seq + 59}")
    for label, part in [("PRE-SUMMIT", up), ("SUMMIT", top), ("POST-SUMMIT", down)]:
        table(label, part, names)
    if not up or not down:
        return
    first, last = up[:10], down[-10:]
    print(f"\nMean contrasts ns; first {len(first)}, plateau {len(top)}, last {len(last)} minutes.")
    print("model   top-first  last-top  last-first  change in top-first vs RAW")
    for i, name in enumerate(names):
        a, b, c = (fmean(m.means[i] for m in part) for part in (first, top, last))
        if not i:
            baseline = b - a
        print(f"{name:7} {b - a:+9.4f} {c - b:+9.4f} {c - a:+11.4f} {b - a - baseline:+15.4f}")
    bands = defaultdict(lambda: [[], []])
    for side, part in enumerate((up, down)):
        for m in part:
            if m.alt is not None:
                bands[math.floor(m.alt / 250) * 250][side].append(m)
    print("Same altitude band: post minus pre, ns (250m bins; not matched temperatures)")
    print("lower m   pre/post  " + "".join(f"{n:>9}" for n in names))
    for low, (a, b) in sorted(bands.items()):
        if a and b:
            delta = [fmean(m.means[i] for m in b) - fmean(m.means[i] for m in a) for i in range(len(names))]
            print(f"{low:7} {len(a):5}/{len(b):4}  " + "".join(f"{v:+9.3f}" for v in delta))


def paired_check(runs):
    # Even very short or interrupted acquisitions can answer this first question.
    blocks = [block for run in runs for block in chunks(run, 60)]
    if not blocks:
        return
    raw, corrected, adjustment = [], [], []
    for block in blocks:
        adj = [K * (r.high - REF) for r in block]
        raw.append(1000 * sd([r.raw for r in block]))
        corrected.append(1000 * sd([r.raw + a for r, a in zip(block, adj)]))
        adjustment.append(1000 * sd(adj))
    print(
        f"All {len(blocks)} full minutes before filter warm-up exclusions: median SD ps "
        f"RAW={median(raw):.1f} H1={median(corrected):.1f} ADJ={median(adjustment):.1f} "
        f"H1 wins={sum(c < r for c, r in zip(corrected, raw))}/{len(blocks)}"
    )


def report(name, rows, args):
    runs, counts = read(rows)
    print(f"\n{name}: {dict(counts)}; continuous runs={len(runs)}")
    if not runs:
        return False
    print(
        "Longest run:",
        max(map(len, runs)),
        "s; DAC V",
        span(r.dac for g in runs for r in g),
        "HIGH1 mV",
        span(r.high for g in runs for r in g),
    )
    paired_check(runs)
    sensitivity(runs, args.windows)
    names = ["RAW"] + [f"H{w}" for w in args.windows]
    series = [replay(run, args.windows) for run in runs]
    n = sum(map(len, series))
    ms = list(minutes(series))
    print(
        "Unmatched warm-up seconds:",
        sum(map(len, runs)) - n,
        "| unused partial-minute seconds:",
        n - 60 * len(ms),
        "| scored seconds:",
        60 * len(ms),
    )
    if not ms:
        print("No common full minute. Try --windows 1,5,10 or a longer fixed-DAC campaign.")
        return False
    if len({m.run for m in ms}) > 1:
        print("Multiple runs: level SD and route contrasts can include baseline changes.")
    table("ALL", ms, names)
    thermal_pairs(ms, names)
    if args.split:
        table("FIRST HALF", ms[: len(ms) // 2], names)
        table("SECOND HALF", ms[len(ms) // 2 :], names)
    route(ms, names, args)
    return True


def windows(text):
    values = {1, *(int(x) for x in text.split(","))}
    if min(values) < 1 or max(values) > 3600:
        raise argparse.ArgumentTypeError("windows must be 1..3600 seconds")
    return tuple(sorted(values))


def main(argv):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("campaign", nargs="+")
    parser.add_argument(
        "--windows",
        type=windows,
        default=WINDOWS,
        help="comma-separated trailing seconds (H1 always included)",
    )
    parser.add_argument("--split", action="store_true", help="also report chronological halves")
    parser.add_argument("--summit-margin-m", type=float, default=50)
    parser.add_argument("--summit-minutes", type=int, default=10)
    add_read_arguments(parser)
    args = parser.parse_args(argv[1:])
    validate_read_arguments(parser, args)
    if not 0 < args.summit_margin_m < math.inf or args.summit_minutes < 1:
        parser.error("summit margin and minutes must be positive and finite")
    print(f"READ ONLY | Hn = raw + {K}*(trailing n-second HIGH1 mean - {REF}) ns; H1 = NOR-H; Hn = NOR-Hn")
    print("Equal-weight LAP seconds. Windows restart at gaps, resets, model/DAC changes or reversed UTC.")
    print("SD60: within complete 60s blocks; win%: blocks beating RAW. SDmeans: SD of minute means.")
    print("RMS: change between minute means at each lag, within runs. Includes real movement.")
    print("H1 check uses all full minutes; model tables restart blocks after longest filter warm-up.")
    print("Slopes use adjacent minute changes, not controls; require 5 pairs and change span 0.02 C / 50m.")
    print("PD/alt minute requires >=48 fresh readings. -- means insufficient data. No significance tests.")
    results = []
    for name in args.campaign:
        rows = campaign_rows(name, PROJECTION, args, include_gnss=True, include_laser_dac=True)
        results.append(report(name, rows, args))
    print("\nCheck quiet-period SD AND long-lag drift. Check route contrasts separately.")
    print("A smaller scatter can hide a real signal. Validate the selected window on another campaign.")
    return 0 if all(results) else 2


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
