"""Frozen NOR14 replay. Does the falling edge improve on RISE + b alone?"""
import argparse
from bisect import bisect_left
from collections import defaultdict, deque
from contextlib import nullcontext
from functools import partial
from math import log, sqrt
from pathlib import Path
from statistics import fmean
import sys

if __package__:
    from . import photons_nor14_cells as cells
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_cells as cells

cal, replay = cells.cal, cells.replay
METHODS = ("filled", "RISE+b", "MID+b", "RAW")
TAUS = (1, 5, 10, 30, 60, 120, 300, 600, 1800, 3600)


class Window:
    """Adjacent non-overlapping means of measured LAP residuals, in ps."""
    def __init__(self, tau):
        self.tau = tau
        self.means = cal.moments()
        self.pairs = self.diff2 = 0
        self.last = None
        self.block = []

    def add(self, error, start):
        if start:
            self.block.clear()
            self.last = None
        self.block.append(error)
        if len(self.block) == self.tau:
            mean = fmean(self.block)
            self.block.clear()
            cal.add(self.means, mean)
            if self.last is not None:
                self.diff2 += (mean-self.last)**2
                self.pairs += 1
            self.last = mean

    def values(self):
        rms = replay.rms(self.means) if self.means["n"] else None
        adev = sqrt(self.diff2/(2*self.pairs)) if self.pairs else None
        return cal.sd(self.means), rms, adev


class Offsets:
    """Fit two independent additive curves at the observed center of each bin."""
    def __init__(self, released, axis, target):
        bins = defaultdict(lambda: [cal.moments() for _ in range(3)])
        for q, r, f, _, _, _, mv, _ in released:
            value = q if axis == cal.Q else mv
            if value is None:
                continue
            x = value * axis.scale
            for m, y in zip(bins[round(x)], (x, target-r, target-(r+f)/2)):
                cal.add(m, y)
        self.nodes = {k: tuple(m["mean"] for m in v) for k, v in bins.items()}
        self.keys = sorted(self.nodes)
        self.xs = [self.nodes[k][0] for k in self.keys]

    def at(self, x):
        i = bisect_left(self.xs, x)
        a = self.keys[max(0, i-1)]
        b = self.keys[min(i, len(self.keys)-1)]
        lo, r, m = self.nodes[a]
        hi, rr, mm = self.nodes[b]
        if x == hi:
            return rr, mm, "local"
        if a == b:
            return r, m, "edge"
        t = (x-lo)/(hi-lo)
        return r+t*(rr-r), m+t*(mm-m), "local" if b-a == 1 else "gap"


class Study:
    def __init__(self, model, released, *, stability=False):
        self.run = self.longest = 0
        self.windows = {}
        self.target = model["reference"]["lap_ns"]
        self.released = len(released)
        self.seconds = self.skipped = 0
        self.previous = None
        self.tables = {}
        self.blocks = {}
        self.scores = defaultdict(lambda: [cal.moments() for _ in METHODS])
        for name, axis in replay.AXES:
            part = model if axis == cal.Q else model["high1"]
            base = cells.Table(part, model["seed"], axis, self.target, released)
            self.tables[name] = base, Offsets(released, axis, self.target)
            self.blocks[name] = [], deque(maxlen=10)
            if stability:
                for tau in TAUS:
                    self.windows[name, tau] = Window(tau), Window(tau)

    def record(self, name, group, errors):
        for m, e in zip(self.scores[name, group], errors):
            cal.add(m, e)

    def score(self, s, detail):
        self.seconds += 1
        if s.q is None or s.high1_mv is None:
            self.skipped += 1
            self.previous = None
            return
        start = not s.follows(self.previous)
        self.run = 1 if start else self.run + 1
        self.longest = max(self.longest, self.run)
        region = "cross" if cells.LO <= s.q <= cells.HI else "outside"
        r, f = s.rise_ns, s.fall_ns
        for name, axis in replay.AXES:
            base, offsets = self.tables[name]
            x = round((s.q if axis == cal.Q else s.high1_mv)*axis.scale, 10)
            br, bm, support = offsets.at(x)
            production = r + base.weight(x)*(f-r) + cells.lookup(base.filled, x)
            errors = [1000*(p-self.target) for p in (production, r+br, (r+f)/2+bm, r)]
            if self.windows:
                for tau in TAUS:
                    a, b = self.windows[name, tau]
                    a.add(errors[0], start)
                    b.add(errors[1], start)
                continue
            for group in ("all", region, support):
                self.record(name, group, errors)
            block, history = self.blocks[name]
            if start:
                block.clear()
                history.clear()
            block.append(errors)
            if len(block) == replay.MINUTE:
                minute = [fmean(col) for col in zip(*block)]
                self.record(name, "60s", minute)
                if len(history) == 10:
                    self.record(name, "10m-diff", [a-b for a, b in zip(minute, history[0])])
                history.append(minute)
                block.clear()
        self.previous = s


def show(n, studies, cuts, detail):
    print(f"{n} retained AUTO seconds. Frozen, read-only. No campaign rows. Cuts may overlap.")
    print("filled = rebuilt wF + crossover b. RISE+b and MID+b fit separate mean offsets.")
    print("Matched residuals in ps. Negative dRMS beats filled. Cross = q .315-.355 inclusive.")
    print("60s = complete consecutive minute means. 10m-diff = change between means 10 min apart.")
    print("Local interpolates adjacent centers, gap spans missing bins, edge holds nearest center.")
    for cut in sorted(set(cuts)):
        s = studies.get(cut)
        if not s or not s.seconds:
            print(f"Freeze {cut}   no test data")
            continue
        print(f"\nFreeze {cut}   released {s.released}   test {s.seconds}   skipped {s.skipped}")
        print("Axis  Subset    Method        N      Mean        SD       RMS      dRMS")
        for name in s.tables:
            groups = ["all", "cross", "outside", "60s", "10m-diff"]
            if detail:
                groups += ["local", "gap", "edge"]
            for group in groups:
                scores = s.scores.get((name, group))
                if not scores:
                    print(f"{name:5} {group:9} no samples")
                    continue
                baseline = replay.rms(scores[0])
                for method, m in zip(METHODS, scores):
                    sd = f"{cal.sd(m):9.2f}" if m["n"] > 1 else "      n/a"
                    rms = replay.rms(m)
                    print(f"{name:5} {group:9} {method:7} {m['n']:7} {m['mean']:9.2f} {sd}"
                          f" {rms:9.2f} {rms-baseline:+9.2f}")


def stability_report(n, studies, cuts):
    print(f"{n} retained AUTO seconds. Read-only frozen replay. Test periods may overlap.")
    print("Matched LAP residuals in ps. NOR14 includes filled offsets. Tau in seconds.")
    print("N = complete non-overlapping means. Pairs = adjacent means in the same run.")
    print("ADEV = sqrt(mean(squared change)/2). No detrending. Missing results are n/a.")
    for cut in sorted(set(cuts)):
        s = studies.get(cut)
        if not s or not s.seconds:
            print(f"Freeze {cut}   no test data")
            continue
        print(f"\nFreeze {cut}   released {s.released}   test {s.seconds}"
              f"   skipped {s.skipped}   longest matched run {s.longest} s")
        print("                              -------- NOR14 ---------   -------- RISE+b --------")
        print("Axis    Tau       N   Pairs         SD      RMS     ADEV        SD      RMS     ADEV")
        for (name, tau), (a, b) in s.windows.items():
            def fmt(w):
                return "".join("      n/a" if v is None else f"{v:9.2f}" for v in w.values())
            print(f"{name:5} {tau:5} {a.means['n']:7} {a.pairs:7}  {fmt(a)} {fmt(b)}")


def plot(path, studies):
    """Standalone SVG with paired curves and a separate scale for each panel."""
    panels = [(cut, s, name) for cut, s in sorted(studies.items()) if s.longest for name in s.tables]
    colors = ("#1865aa", "#b44700")
    with path.open("x", encoding="utf-8") as out:
        def emit(line):
            print(line, file=out)
        emit(f'<svg xmlns="http://www.w3.org/2000/svg" width="1140" height="{60+220*len(panels)}"'
             ' font-family="sans-serif" font-size="14" fill="#203447">')
        emit('<rect width="100%" height="100%" fill="white"/>')
        emit('<text x="24" y="30">Frozen LAP residuals (ps)     /     Averaging time (log scale)</text>')
        for i, label in enumerate(("NOR14", "RISE+b")):
            emit(f'<text x="{790+i*150}" y="30" fill="{colors[i]}">● {label}</text>')
        for row, (cut, s, name) in enumerate(panels):
            for j, metric in enumerate(("SD", "RMS", "Allan deviation")):
                emit(f'<g transform="translate({60+375*j},{85+220*row})">')
                emit(f'<text y="-15">{name} · Freeze {cut} · {metric}</text>')
                data = [[s.windows[name, t][i].values()[j] for t in TAUS] for i in range(2)]
                top = max((v for series in data for v in series if v is not None), default=0.) or 1.
                for y, v in ((0, top), (70, top/2), (140, 0)):
                    emit(f'<path d="M0 {y}h290" stroke="#d0dae4"/>')
                    emit(f'<text x="-6" y="{y+5}" text-anchor="end">{v:.1f}</text>')
                for t in (1, 10, 60, 600, 3600):
                    emit(f'<text x="{290*log(t,3600)}" y="161" text-anchor="middle">{t}s</text>')
                for color, series in zip(colors, data):
                    points = [(290*log(t,3600), 140*(1-v/top)) for t, v in zip(TAUS, series)
                              if v is not None]
                    if points:
                        line = " ".join(f"{x},{y}" for x, y in points)
                        emit(f'<polyline points="{line}" fill="none" stroke="{color}" stroke-width="2"/>')
                        for x, y in points:
                            emit(f'<circle cx="{x}" cy="{y}" r="3" fill="{color}"/>')
                emit('</g>')
        emit('</svg>')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze-after", nargs="+", type=int)
    p.add_argument("--horizon", type=int, help="limit retained test seconds per cut")
    p.add_argument("--detail", action="store_true", help="split by additive support")
    p.add_argument("--stability", action="store_true", help="compare 1 s through 1 h block means")
    p.add_argument("--svg", type=Path, help="new plot file for --stability")
    args = p.parse_args()
    if (args.stability and args.detail) or (args.svg and not args.stability):
        p.error("use --stability with optional --svg, or --detail separately")
    if args.freeze_after is None:
        args.freeze_after = (11000, 14000, 16000, 18000) if args.stability else replay.CUTS
    if min(args.freeze_after) < 2*replay.MINUTE or (args.horizon is not None and args.horizon < 1):
        p.error("cutoffs must be at least 120 seconds and horizon positive")
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load(cal.DEFAULT_PROFILE)
        rows = replay.nor14_history.archived(db, model)
        factory = partial(Study, stability=args.stability)
        n, studies = replay.compare(rows, model, args.freeze_after, args.horizon, study_factory=factory)
    print(f"NOR14 {cal.DEFAULT_PROFILE}   target {model['reference']['lap_ns']:.9f} ns")
    if args.stability:
        stability_report(n, studies, args.freeze_after)
        if args.svg:
            plot(args.svg, studies)
    else:
        show(n, studies, args.freeze_after, args.detail)


if __name__ == "__main__":
    main()
