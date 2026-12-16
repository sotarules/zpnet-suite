"""Read-only NOR12R replay on the stored NOR12 optical servo trajectory.

    zt photons_nor12r NOR12-1 --fast
    zt photons_nor12r NOR12-1 --fast --floor --minutes
    zt photons_nor12r NOR12-1 --fast --compare

No fit, no actuator access, no alternate servo simulation. The proposed live
quantity is RAW(t) - K*ERR5(t), not a correction to the five preceding rows.
The separate endpoint comparison reproduces the calibration experiment.
--compare scores RAW and five frozen alternatives on the same observations.
"""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict, deque
from dataclasses import dataclass
from datetime import datetime
from math import sqrt
from pathlib import Path
from statistics import fmean, median, stdev
import sys

# zt runs a file, not necessarily an importable 'tests' package.
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
import photons_voltage_witness as witness
from zpnet.shared.report_db import add_read_arguments, campaign_rows, validate_read_arguments

K_NS_MV = 0.2271
K_PS_MV = 1000 * K_NS_MV
REFERENCE_END = 2784300
REFERENCE_ROWS = 1800
LOW = "LIMIT LOW"
STATES = ("LOCKED", LOW, "LIMIT HIGH", "TRACKING", "SETTLING")

# Same closure evidence as photons_voltage_witness, plus the receipt DAC
# (NOT next_code, which includes writes made after this fragment).
PROJECTION = """
    SELECT id, schema #>> '{}' AS report_schema, campaign,
           sequence, published_at_utc, normalization, measurement, nor12,
           laser_dac #> '{commanded_code}' AS code,
           laser_dac #>> '{observation_at_utc}' AS receipt,
           jsonb_build_object(
               'fragment_elapsed_ms', photons -> 'fragment_elapsed_ms',
               'core', photons -> 'core',
               'science', jsonb_build_object(
                   'exclusion_reasons', photons #> '{science,exclusion_reasons}'),
               'pd_out', photons -> 'pd_out',
               'voltage_normalization', photons -> 'voltage_normalization',
               'race', jsonb_build_object('flight_ns', photons #> '{race,flight_ns}'),
               'stats', jsonb_build_object(
                   'acquisition_id', photons #> '{stats,acquisition_id}',
                   'reset_count', photons #> '{stats,reset_count}',
                   'update_count', photons #> '{stats,update_count}')
           ) AS photons
"""


@dataclass(frozen=True)
class Sample:
    index: int       # position among ALL PHOTONS rows, before any exclusions
    id: int
    seq: int
    reset: int
    update: int
    time: float
    mode: str
    status: str
    code: int
    err: float       # recorded five-second ERR, mV
    raw: float       # ps

    @property
    def adj(self):
        return -K_PS_MV * self.err

    @property
    def replay(self):
        return self.raw + self.adj


def sample(row, index, skips):
    d = row["nor12"]
    if not d or not d["enabled"]:
        skips[d["status"] if d else "no decision"] += 1
        return
    status = d["status"]
    if status not in STATES or d["samples"] != 5 or d["error_mv"] is None:
        skips[status + (": " + d["reason"] if d.get("reason") else " (no ERR5)")] += 1
        return

    o = witness.parse_row(int(row["id"]), row["campaign"], row)
    if o is None:
        skips["empty LAP"] += 1
        return
    if (o.model != witness.NOR11_MODEL or o.adjustment_ns != 0
            or o.servo_mode not in ("settled", "rolling")
            or d["schema"] != "PI_PHOTONS_NOR12_V1" or d["threshold_mv"] != 270):
        raise ValueError("expected NOR12 on unadjusted RAW at 270 mV")
    err = witness.finite(d["error_mv"], "ERR5")
    mid = (d["low5_mv"] + d["high5_mv"]) / 2
    witness.expect_close(d["midpoint_mv"], mid, "MID")
    witness.expect_close(err, 270 - mid, "ERR5")
    code = int(row["code"])
    witness.expect_close(d["delta_v"], (d["next_code"] - code) * 2.5 / 65536, "DAC step")
    if status in ("LOCKED", LOW, "LIMIT HIGH") and d["next_code"] != code:
        raise ValueError("fixed setting changed code")
    if status == LOW and err >= 0:
        raise ValueError("LIMIT LOW without negative ERR5")
    stamp = datetime.fromisoformat((row["receipt"] or o.stamp).replace("Z", "+00:00"))
    return Sample(index, o.id, o.sequence, o.reset, row["photons"]["stats"]["update_count"],
                  stamp.timestamp(), o.servo_mode, status, code, err, o.raw_ns * 1000)


def scan(args):
    ids, rows, skips = [], [], Counter()
    for row in campaign_rows(args.campaign, PROJECTION, args,
                             include_laser_dac=True, include_nor12=True):
        ids.append(int(row["id"]))
        try:
            s = sample(row, len(ids) - 1, skips)
        except (ValueError, KeyError, TypeError, ZeroDivisionError) as exc:
            raise ValueError(f"witness failed at id={ids[-1]}: {exc}") from exc
        if s is not None:
            rows.append(s)
    return ids, rows, skips


def runs(rows, fixed=False, original=False):
    """Do not join disjoint samples just because they passed the same filter."""
    run = []
    for s in rows:
        if run:
            p = run[-1]
            gap = (s.seq != p.seq + 1 or s.reset != p.reset or s.mode != p.mode
                   or (fixed and s.code != p.code))
            # Exact reference follows the original awk reset/sequence/code cuts.
            if not original:
                gap |= (s.index != p.index + 1 or s.update != p.update + 1
                        or not 0.5 <= s.time - p.time <= 1.5)
            if gap:
                yield run
                run = []
        run.append(s)
    if run:
        yield run


def rms(xs):
    return sqrt(fmean(x*x for x in xs))


def number(x):
    return "--" if x is None else f"{x:.1f}"


def pair(values):
    if not values:
        return "--"
    a, b = zip(*values)
    return f"{rms(a):.1f}/{rms(b):.1f}"


def five_test(name, rows, original=False):
    # Adjacent non-overlapping 5+5 s, constant receipt code, same state cohort.
    # Last ERR5 covers exactly its block, not the previous four filtered ERR5s.
    dx, endpoint, live = [], [], []
    for run in runs(rows, fixed=True, original=original):
        for i in range(0, len(run) - 9, 10):
            a, b = run[i:i+5], run[i+5:i+10]
            x = b[-1].err - a[-1].err
            y = fmean(s.raw for s in b) - fmean(s.raw for s in a)
            z = fmean(s.replay for s in b) - fmean(s.replay for s in a)
            dx.append(x)
            endpoint.append(y - K_PS_MV * x)
            live.append((y, z))
    if not dx:
        print(f"{name:29} {0:6d}")
        return
    raw, corrected = zip(*live)
    print(f"{name:29} {len(dx):6d} {rms(dx):9.4f} {rms(raw):10.1f}"
          f" {rms(endpoint):10.1f} {rms(corrected):10.1f}")


def reference(ids, rows):
    # The source command selected the last 1800 *before* filtering LOCKED.
    end = bisect_right(ids, REFERENCE_END)
    start = max(0, end - REFERENCE_ROWS)
    ref = [s for s in rows if start <= s.index < end]
    print(f"\nK source: {end-start}/{REFERENCE_ROWS} archived rows through id={REFERENCE_END}"
          " (before filtering). REF is not a holdout.")
    if end - start != REFERENCE_ROWS or ids[end-1] != REFERENCE_END:
        print("WARNING: reference boundary not fully confirmed in this archive.")
    print("FORWARD omits the first four post-reference rows for the trailing ERR5 window.")
    return [("EARLIER", [s for s in rows if s.index < start]), ("REF", ref),
            ("FORWARD", [s for s in rows if s.index >= end + 4])]


def windows(run, step=1):
    """Complete matched 60-second means only. Return RAW and replay in ps."""
    for i in range(0, len(run) - 59, step):
        block = run[i:i+60]
        yield fmean(s.raw for s in block), fmean(s.replay for s in block)


def summarize(label, rows):
    if not rows:
        print(f"{label:29} {0:6d}")
        return
    d1, d60, d600, sd = [], [], [], []
    for run in runs(rows):
        d1.extend((b.raw-a.raw, b.replay-a.replay) for a, b in zip(run, run[1:]))
        means = list(windows(run))
        for lag, changes in ((60, d60), (600, d600)):
            changes.extend((b[0]-a[0], b[1]-a[1]) for a, b in zip(means, means[lag:]))
        for i in range(0, len(run) - 59, 60):
            block = run[i:i+60]
            sd.append((stdev(s.raw for s in block), stdev(s.replay for s in block)))
    scatter = "/".join(number(median(v)) for v in zip(*sd)) or "--"
    print(f"{label:29} {len(rows):6d} {fmean(s.adj for s in rows):+9.1f}"
          f" {pair(d1):>15} {scatter:>15} {pair(d60):>16} {pair(d600):>16}"
          f"  {len(sd)}/{len(d60)}/{len(d600)}")


def anchored(label, means, anchor):
    delta = [(a-anchor[0], b-anchor[1]) for a, b in means]
    if not delta:
        print(f"{label:29} {0:6d}  --")
        return
    peak = "/".join(number(max(map(abs, col))) for col in zip(*delta))
    print(f"{label:29} {len(delta):6d} {pair(delta):>17} {peak:>17}"
          f" {delta[-1][0]:+10.1f}/{delta[-1][1]:+.1f}")


def floor_errors(lows, anchor):
    # A constant rail offset disappears from a within-episode SD. Include even
    # isolated clipped seconds in this comparison with a common time reference.
    print("\nLIMIT LOW by |ERR5|. Individual seconds vs the same minute anchor; not minute averages.")
    print("  |ERR5| mV        N   mean ADJ ps      mean dLAP RAW/R ps     RMS dLAP RAW/R ps")
    edges = (0, 0.5, 1, 2, 5, float("inf"))
    for lo, hi in zip(edges, edges[1:]):
        group = [s for s in lows if lo < abs(s.err) <= hi]
        if not group:
            continue
        delta = [(s.raw-anchor[0], s.replay-anchor[1]) for s in group]
        band = f"({lo:g},{hi:g}]" if hi < float("inf") else f">{lo:g}"
        bias = "/".join(f"{fmean(col):+.1f}" for col in zip(*delta))
        print(f"{band:>12} {len(group):7} {fmean(s.adj for s in group):+13.1f}"
              f" {bias:>23} {pair(delta):>21}")


def details(rows, lows, anchor, args):
    if args.floor:
        print("\nLIMIT LOW episodes (including short ones). dLAP = episode mean minus anchor, ps.")
        print("firstID   mode      seq start..end       N  code     ERR min..max mV    avgADJ ps    dLAP RAW/R ps")
        for run in runs(lows, fixed=True):
            a, b = run[0], run[-1]
            errs = [s.err for s in run]
            delta = "--"
            if anchor:
                delta = (f"{fmean(s.raw for s in run)-anchor[0]:+.1f}/"
                         f"{fmean(s.replay for s in run)-anchor[1]:+.1f}")
            print(f"{a.id:<9} {a.mode:7} {a.seq:7}..{b.seq:<7} {len(run):5} {a.code:5}"
                  f" {min(errs):+9.3f}..{max(errs):+7.3f} {fmean(s.adj for s in run):+11.1f} {delta:>18}")
    if args.minutes and anchor:
        print("\nDisjoint full minutes by continuous run; residual tails omitted. LOW = LIMIT LOW seconds.")
        print("run  firstID   mode    firstSeq LOW  DACavg V ERRavg mV  adj ps   RAW ns       R ns       dLAP RAW/R ps")
        for n, run in enumerate(runs(rows), 1):
            for j, (a, b) in enumerate(windows(run, 60)):
                block = run[60*j:60*(j+1)]
                s = block[0]
                print(f"{n:3} {s.id:9} {s.mode:7} {s.seq:8} {sum(x.status == LOW for x in block):3}"
                      f" {fmean(x.code for x in block)*2.5/65536:9.6f} {fmean(x.err for x in block):+9.3f}"
                      f" {b-a:+8.1f} {a/1000:11.6f} {b/1000:11.6f} {a-anchor[0]:+10.1f}/{b-anchor[1]:+.1f}")


MODELS = ("RAW", "A .2271", "B 1.0", "C HARD", "D RAMP", "E AVG30")


@dataclass(frozen=True)
class Minute:
    first: Sample
    last: Sample
    low: int
    codes: frozenset
    means: tuple
    scatter: tuple


def corrections(run):
    """Signed adjustments in ps, computed in order on one unfiltered continuous run."""
    recent = deque(maxlen=30)
    previous_code = None
    for s in run:
        full = -1000.0 * s.err  # K = 1 ns/mV
        if s.status != LOW or s.code != previous_code:
            recent.clear()
        previous_code = s.code
        if s.status == LOW:
            recent.append(full)
            # Fade by magnitude, not time. The status gate can still switch
            # abruptly; measure the resulting jumps rather than assuming none.
            weight = min(1.0, max(0.0, (-s.err - 0.25) / 0.75))
            yield 0.0, s.adj, full, full, full * weight, fmean(recent)
        else:
            yield 0.0, s.adj, full, 0.0, 0.0, 0.0


def difference(a, b):
    return tuple(x - y for x, y in zip(a, b))


def peak(xs):
    return max(map(abs, xs))


def heading(title):
    print(f"\n{title} (ps)")
    print(f"{'cohort':<29} {'N':>6}" + "".join(f"{m:>10}" for m in MODELS))


def score(label, vectors, statistic=rms):
    cells = "".join(f"{statistic(xs):10.1f}" for xs in zip(*vectors)) if vectors else "  --"
    print(f"{label:<29} {len(vectors):6d}{cells}")


def compare(rows, lows, rails, args):
    print("\nEach second: A = RAW - 0.2271*ERR5; B = RAW - 1.0*ERR5 (ns, mV).")
    print("C/D/E stay RAW except at LIMIT LOW. C uses B's full correction.")
    print("D scales C from 0% at |ERR5| <= 0.25 to 100% at >= 1 mV, linearly between.")
    print("E averages up to 30 trailing C corrections; resets on exit, gap, code or mode change.")
    print("No fitting. NOR12-1 informed these choices; compare on stationary data only.")
    lap = {}
    minutes = []
    edges = defaultdict(list)
    jumps = defaultdict(list)
    changes = defaultdict(list)
    for run in runs(rows):
        # Simulate first, then select cohorts. Do not filter out the seconds
        # on either side of a rail transition or bridge an excluded row.
        previous = None
        for s, adj in zip(run, corrections(run)):
            values = tuple(s.raw + a for a in adj)
            lap[s.index] = values
            if previous is not None and (previous.status == LOW) != (s.status == LOW):
                key = s.mode + (" enter" if s.status == LOW else " exit")
                edges[key].append(difference(values, lap[previous.index]))
                jumps[key].append(difference(adj, prior_adj))
            previous, prior_adj = s, adj

        # Same disjoint minute alignment as --minutes. Count LOW seconds
        # inside each block, including brief rolling episodes and mixed minutes.
        history = []
        for i in range(0, len(run) - 59, 60):
            block = run[i:i+60]
            columns = list(zip(*(lap[s.index] for s in block)))
            means = tuple(map(fmean, columns))
            scatter = tuple(map(stdev, columns))
            minutes.append(Minute(block[0], block[-1], sum(s.status == LOW for s in block),
                                  frozenset(s.code for s in block), means, scatter))
            for lag in (1, 10):
                if len(history) >= lag:
                    changes[(block[0].mode, lag)].append(difference(means, history[-lag]))
            history.append(means)

    modes = sorted({s.mode for s in rows})
    if minutes:
        start = minutes[0]
        anchor = start.means
        print(f"\nFirst matched minute ids={start.first.id}..{start.last.id}, LOW={start.low}/60.")
        print("Each model uses its own mean on that minute as the common-time DELTA LAP anchor.")
        print("Disjoint minutes within continuous runs; incomplete tails omitted. N = windows or pairs.")
        if start.low:
            print("CAUTION: anchor includes saturation; off-floor DELTAs can differ even at zero correction.")
        deltas = [difference(m.means, anchor) for m in minutes]
        heading("60s DELTA LAP: RMS unless marked peak")
        score("ALL", deltas)
        score("ALL peak |DELTA|", deltas, peak)
        if lows:
            # One long excursion can dominate the pooled score. Do not splice
            # minutes around it: omit every block touching the episode.
            longest = max(runs(lows, fixed=True), key=len)
            lo, hi = longest[0].index, longest[-1].index
            score(f"Excl longest LOW ({len(longest)}s)", [d for m, d in zip(minutes, deltas)
                                                         if m.last.index < lo or m.first.index > hi])
        for mode in modes:
            group = [(m.low, d) for m, d in zip(minutes, deltas) if m.first.mode == mode]
            score(mode + " no LOW", [d for n, d in group if n == 0])
            score(mode + " mixed LOW", [d for n, d in group if 0 < n < 60])
        for label, group in rails:
            s = group[0]
            score(label, [d for m, d in zip(minutes, deltas)
                          if m.low == 60 and m.first.mode == s.mode and m.codes == {s.code}])
        heading("Median within-minute SD and RMS changes between minute means")
        for mode in modes:
            score(mode + " SD60", [m.scatter for m in minutes if m.first.mode == mode], median)
            for lag in (1, 10):
                score(f"{mode} d{lag}m", changes[mode, lag])
        if lows:
            heading("Individual LOW seconds: RMS DELTA LAP including all brief episodes")
            for label, group in rails:
                score(label, [difference(lap[s.index], anchor) for s in group])
        if args.floor and lows:
            heading("Mean signed DELTA LAP per LOW episode; label = mode / DAC code / first sequence")
            for episode in runs(lows, fixed=True):
                s = episode[0]
                score(f"{s.mode} {s.code} seq {s.seq}",
                      [difference(lap[t.index], anchor) for t in episode], fmean)
        if args.minutes:
            heading("Signed minute DELTA LAP; label = mode / first sequence / LOW seconds")
            for m, d in zip(minutes, deltas):
                score(f"{m.first.mode} seq {m.first.seq} LOW {m.low}", [d], fmean)
    else:
        print("No complete matched minute; only adjacent transition scores are available.")

    heading("Adjacent LOW transitions: RMS of LAP step and largest absolute correction step")
    for mode in modes:
        for side in ("enter", "exit"):
            key = mode + " " + side
            score(key + " RMS dLAP", edges[key])
            score(key + " max |dADJ|", jumps[key], peak)
    if not lows:
        print("No LIMIT LOW rows: C/D/E did not engage.")
    print("\n-- = no matched observations. No database, RAW or servo changes.")
    return 0


def report(ids, rows, skips, args):
    title = "COMPARE" if args.compare else f"R_ns = RAW_ns - {K_NS_MV} * ERR5_mV"
    print(f"PHOTONS NOR12R | READ ONLY | {args.campaign} | {title}")
    print(f"PHOTONS={len(ids)}  matched={len(rows)}  excluded={sum(skips.values())} {dict(skips)}")
    if not rows:
        print("No complete enabled NOR12 ERR5 + RAW observations. No estimates.")
        return 1
    lows = [s for s in rows if s.status == LOW]
    rails = []
    for mode, code in sorted({(s.mode, s.code) for s in lows}):
        subset = [s for s in lows if s.mode == mode and s.code == code]
        name = f"{mode} LOW {code} ({code*2.5/65536:.2f}V)"
        rails.append((name, subset))
    print(f"IDs {rows[0].id}..{rows[-1].id}; equal seconds. Missing ERR never filled.")
    print("LOW = LIMIT LOW only, not LOCKED at the same voltage. Codes are at receipt.")
    print(f"LIMIT LOW: {len(lows)} seconds; {sum(1 for _ in runs(lows, fixed=True))} episodes.")
    if args.compare:
        return compare(rows, lows, rails, args)
    for name, group in rails:
        e = [s.err for s in group]
        print(f"  {name}: n={len(e)} ERR={min(e):+.4f}..{max(e):+.4f} mV;"
              f" adjustment={-K_PS_MV*max(e):+.1f}..{-K_PS_MV*min(e):+.1f} ps")
    splits = reference(ids, rows) if args.campaign == "NOR12-1" else []
    groups = [("ALL", rows), *splits]
    print("\nRMS of adjacent 5s mean changes (ps), same code, disjoint ten-second pairs.")
    print("END uses each block's last ERR5 as in K estimation. LIVE averages corrected seconds.")
    print("cohort                         pairs   dERR mV        RAW        END       LIVE")
    for name, group in splits or groups:
        locked = [s for s in group if s.mode == "rolling" and s.status == "LOCKED"]
        five_test(name + " rolling LOCKED", locked, original=name == "REF")
    for name, group in rails:
        five_test(name, group)

    print("\nLive replay, ps: RAW/R. Mean signed ADJ; RMS 1s changes; median SD of disjoint minutes;")
    print("RMS changes of trailing 60s means 1/10 min apart. Counts: SD blocks/1m pairs/10m pairs.")
    print("Within each cohort: split at gaps, resets and mode changes. -- = insufficient data.")
    print("cohort                        seconds    adj ps          d1 RAW/R        SD60 RAW/R         d1m RAW/R        d10m RAW/R  counts")
    for name, group in groups:
        summarize(name, group)
    for mode in sorted({s.mode for s in rows}):
        group = [s for s in rows if s.mode == mode]
        summarize(mode + " all", group)
        for status in STATES:
            subset = [s for s in group if s.status == status]
            if subset and status != LOW:
                summarize(mode + " " + status, subset)
    for name, group in rails:
        summarize(name, group)

    first = next((run[:60] for run in runs(rows) if len(run) >= 60), None)
    anchor = None
    if first:
        anchor = next(windows(first))
        print(f"\nOffline DELTA LAP: first matched minute ids {first[0].id}..{first[-1].id},"
              f" LOW={sum(s.status == LOW for s in first)}/60.")
        print(f"Separate RAW/R anchors {anchor[0]/1000:.6f}/{anchor[1]/1000:.6f} ns;"
              " not the saved dashboard bookend.")
        print("Rolling 60s endpoints relative to that fixed reference, even after interruptions.")
        print("cohort                           N60      RMS RAW/R ps       maxAbs ps       last ps")
        for name, group in groups + rails:
            anchored(name, (w for run in runs(group) for w in windows(run)), anchor)
        if lows:
            floor_errors(lows, anchor)
    else:
        print("\nNo continuous matched minute: no anchor or DELTA LAP.")
    details(rows, lows, anchor, args)
    print("\nDescriptive only: overlapping windows; LIMIT LOW extrapolates beyond locked calibration.")
    print("No refit, no synthetic fill, no changes to RAW, the database or the servo.")
    return 0


def main(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("campaign", help="exact LANTERN campaign name")
    p.add_argument("--compare", action="store_true", help="compare RAW and frozen A-E candidates in one scan")
    p.add_argument("--floor", action="store_true", help="list all contiguous LIMIT LOW episodes")
    p.add_argument("--minutes", action="store_true", help="list non-overlapping matched minute means")
    add_read_arguments(p)
    args = p.parse_args(argv[1:])
    validate_read_arguments(p, args)
    try:
        return report(*scan(args), args)
    except Exception as exc:
        print(f"NOR12R read/replay failed: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
