"""Read-only frozen replay of NOR14 vs one bounded affine fit per cell."""
import argparse
from bisect import bisect_left
from collections import defaultdict, deque
from contextlib import nullcontext
from dataclasses import dataclass
from functools import partial
from math import copysign, inf
from pathlib import Path
from statistics import median
import sys

if __package__:
    from . import photons_nor14_bonly as old
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_bonly as old

cal, replay = old.cal, old.replay
CUTS = (11000, 14000, 16000, 18000)
RIDGE, THRESHOLD_PS = replay.PRIOR_NS2, 25.
INTERVALS = (1, 5, 10, 30, 60)
PENALTIES = (THRESHOLD_PS, 50., 100., 200.)


@dataclass
class Cell:
    """Means and centered sums for x = FL - RL and y = target - RL."""
    n: int = 0
    x: float = 0.
    y: float = 0.
    xx: float = 0.
    xy: float = 0.

    def add(self, x, y, count=1):
        self.n += count
        dx = x - self.x
        self.x += count * dx / self.n
        self.y += count * (y - self.y) / self.n
        self.xx += count * dx * (x - self.x)
        self.xy += count * dx * (y - self.y)

    def fit(self, seed, ridge, t):
        """Minimize sum((y-w*x-b)^2) + ridge*(w-seed)^2 + 2*n*t*abs(b), in ns."""
        a, c = self.xx + ridge, self.xy + ridge * seed
        w = (c + self.n*self.x*self.y) / (a + self.n*self.x**2)
        r = self.y - w*self.x
        if abs(r) > t:
            w = (c + self.n*self.x*copysign(t, r)) / a
        # The objective minimized over b is convex in w. Refit b at the bound.
        w = min(1., max(0., w))
        r = self.y - w*self.x
        return w, r - copysign(t, r) if abs(r) > t else 0.


def training(axis, released, target, seconds):
    """Each disjoint time window contributes a separate weighted mean per cell."""
    bins, block = defaultdict(Cell), defaultdict(Cell)
    age = groups = 0
    previous = None

    def flush():
        for k, v in block.items():
            # Keep the effective prior and offset penalty in units of seconds.
            bins[k].add(v.x, v.y, v.n)
        size = len(block)
        block.clear()
        return size

    for q, rise, fall, run, _, _, mv, _ in released:
        value = q if axis == cal.Q else mv
        if run != previous or age == seconds or value is None:
            groups += flush()
            age = 0
        previous = run
        if value is None:
            continue
        k = round(value * axis.scale)
        if axis == cal.Q:
            k = min(axis.scale-1, max(1, k))
        block[k].add(fall-rise, target-rise)
        age += 1
    groups += flush()
    return bins, groups


class Unified:
    def __init__(self, bins, seed, ridge, threshold_ps):
        self.nodes = {k: v.fit(seed, ridge, threshold_ps/1000) for k, v in bins.items()}
        self.counts = {k: v.n for k, v in bins.items()}
        self.keys = sorted(bins)
        self.center = median(w for w, b in self.nodes.values()) if bins else seed

    def at(self, x):
        if not self.keys:
            return self.center, 0.
        i = bisect_left(self.keys, x)
        if i < len(self.keys) and self.keys[i] == x:
            return self.nodes[x]
        if i == 0 or i == len(self.keys):
            k = self.keys[0 if i == 0 else -1]
            w, b = self.nodes[k]
            f = 4 / (4 + abs(x-k))
            return self.center + f*(w-self.center), f*b
        lo, hi = self.keys[i-1], self.keys[i]
        t = (x-lo)/(hi-lo)
        return tuple(a*(1-t) + b*t for a, b in zip(self.nodes[lo], self.nodes[hi]))


class Study:
    def __init__(self, model, released, ridge=RIDGE, intervals=(1,), penalties=(THRESHOLD_PS,)):
        self.target = model["reference"]["lap_ns"]
        self.released = len(released)
        self.seconds = self.skipped = self.run = self.longest = 0
        self.previous = None
        self.tables, self.windows, self.history = {}, {}, {}
        self.configs = [(t, p) for t in intervals for p in penalties]
        self.groups = {}
        size = len(self.configs) + 1
        self.scores = defaultdict(lambda: tuple(cal.moments() for _ in range(size)))
        for name, axis in replay.AXES:
            part = model if axis == cal.Q else model["high1"]
            base = old.cells.Table(part, model["seed"], axis, self.target, released)
            self.tables[name] = [base]
            for t in intervals:
                bins, self.groups[name, t] = training(axis, released, self.target, t)
                self.tables[name].extend(Unified(bins, model["seed"], ridge, p) for p in penalties)
            self.history[name] = deque(maxlen=10)
            for tau in old.TAUS:
                self.windows[name, tau] = tuple(old.Window(tau) for _ in range(size))

    def record(self, name, group, values):
        for m, v in zip(self.scores[name, group], values):
            cal.add(m, v)

    def score(self, s, detail):
        self.seconds += 1
        if s.q is None or s.high1_mv is None:
            self.skipped += 1
            self.previous = None
            return
        start = not s.follows(self.previous)
        self.previous = s
        self.run = 1 if start else self.run + 1
        self.longest = max(self.longest, self.run)
        region = "cross" if old.cells.LO <= s.q <= old.cells.HI else "outside"
        d = s.fall_ns - s.rise_ns
        for name, axis in replay.AXES:
            base, *fits = self.tables[name]
            x = round((s.q if axis == cal.Q else s.high1_mv)*axis.scale, 10)
            laps = [s.rise_ns + base.weight(x)*d + old.cells.lookup(base.filled, x)]
            for fit in fits:
                w, b = fit.at(x)
                laps.append(s.rise_ns + w*d + b)
            errors = [1000*(lap-self.target) for lap in laps]
            self.record(name, region, errors)
            if abs(d) < 1:
                self.record(name, "near", errors)
            for tau in old.TAUS:
                for window, e in zip(self.windows[name, tau], errors):
                    window.add(e, start)
            history = self.history[name]
            if start:
                history.clear()
            if self.run % 60 == 0:
                minute = tuple(win.last for win in self.windows[name, 60])
                if len(history) == 10:
                    self.record(name, "10m-diff", [a-b for a, b in zip(minute, history[0])])
                history.append(minute)


def sweep(s, name):
    groups = ("10m-diff", "cross", "outside", "near")
    taus = (60, 120, 300, 600, 1800, 3600)
    print(f"\n{name} N", *(f"{g}={s.scores[name, g][0]['n']}" for g in groups),
          "  ADEV pairs", *(f"{t}s={s.windows[name, t][0].pairs}" for t in taus))
    print("Train    b ps   b/cells  s/mean  10m-diff      dRMS     Cross   Outside      Near"
          "      RMS1    RMS600   RMS3600" + "".join(f"{'A'+str(t):>10}" for t in taus))
    baseline = s.scores[name, "10m-diff"][0]
    for i, table in enumerate(s.tables[name]):
        label = "NOR14".ljust(31)
        if i:
            t, p = s.configs[i-1]
            active = sum(b != 0 for w, b in table.nodes.values())
            count = s.groups[name, t]
            depth = sum(table.counts.values()) / count if count else 0.
            label = f"{t:4}s{p:8g}{active:6}/{len(table.nodes):<3}{depth:8.2f}"
        scores = (s.scores[name, g][i] for g in groups)
        values = [replay.rms(m) if m["n"] else None for m in scores]
        values.insert(1, values[0] - replay.rms(baseline) if baseline["n"] else None)
        values.extend(s.windows[name, t][i].values()[1] for t in (1, 600, 3600))
        values.extend(s.windows[name, t][i].values()[2] for t in taus)
        print(label + "".join(f"{v:10.2f}" if v is not None else "       n/a" for v in values))


def report(n, studies, cuts, cells=False):
    print(f"{n} retained AUTO seconds. Frozen tests may overlap. All errors in ps.")
    print("Cross = q .315-.355 inclusive on both axes. Near = |FL-RL| < 1 ns.")
    print("10m-diff = change between complete minute means 10 min apart within a run.")
    print("Timed rows use complete disjoint blocks. ADEV = RMS change of adjacent means / sqrt(2).")
    print("No detrending or differences across gaps. N counts observations, differences or complete blocks.")
    print("Negative dRMS favors unified. Missing statistics show n/a.")
    print("Training uses per-cell means in disjoint windows, including partial windows at gaps and freezes.")
    print("Means are weighted by contributing seconds. Scoring always uses individual held-out seconds.")
    for cut in sorted(set(cuts)):
        s = studies.get(cut)
        if not s or not s.seconds:
            print(f"Freeze {cut}   no test data")
            continue
        print(f"\nFreeze {cut}   released {s.released}   test {s.seconds}   skipped {s.skipped}"
              f"   longest matched run {s.longest} s")
        if len(s.configs) > 1:
            print("b ps = penalty threshold. b/cells = nonzero offsets / fitted cells. s/mean = seconds per mean.")
            print("10m-diff through Near are RMS. dRMS compares 10m-diff with NOR14. A = ADEV.")
            for name, _ in replay.AXES:
                sweep(s, name)
            continue
        for name, axis in replay.AXES:
            base, fit = s.tables[name]
            active = sum(b != 0 for w, b in fit.nodes.values())
            print(f"\n{name}   nonzero b at {active}/{len(fit.nodes)} unified cells")
            if cells:
                print("   Level  Train s    NOR14 wF      b ps  Unified wF      b ps")
                for k in fit.keys:
                    w, b = fit.nodes[k]
                    print(f"{k/axis.scale:8.3f}{fit.counts[k]:9}{base.weight(k):12.6f}"
                          f"{1000*base.filled.get(k, 0.):10.2f}{w:12.6f}{1000*b:10.2f}")
            print(" "*24 + " NOR14 ".center(40, "-") + " Unified ".center(40, "-"))
            print("Sample         N   Pairs" + "      Bias        SD       RMS      ADEV"*2 + "      dRMS")
            for group in ("cross", "outside", "near", "10m-diff", *old.TAUS):
                windows = s.windows.get((name, group))
                label = f"{group}s" if windows else group
                a, b = (w.means for w in windows) if windows else s.scores[name, group]
                if not a["n"]:
                    print(f"{label:9}       0   n/a")
                    continue
                pairs = windows[0].pairs if windows else "-"
                values = []
                for i, m in enumerate((a, b)):
                    adev = windows[i].values()[2] if windows else None
                    values.extend((m["mean"], cal.sd(m), replay.rms(m), adev))
                values.append(replay.rms(b)-replay.rms(a))
                print(f"{label:9}{a['n']:7}{pairs:>8}" +
                      "".join(f"{v:10.2f}" if v is not None else "       n/a" for v in values))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze-after", type=int, nargs="+", default=CUTS)
    p.add_argument("--horizon", type=int, help="maximum retained test seconds per cut")
    p.add_argument("--cells", action="store_true", help="show both fits at each trained level")
    p.add_argument("--ridge-ns2", type=float, default=RIDGE, help="weight prior strength in ns^2")
    p.add_argument("--sweep", action="store_true", help="compare all training intervals and 25/50/100/200 ps")
    p.add_argument("--train-seconds", type=int, nargs="+", choices=INTERVALS, help="training window lengths")
    p.add_argument("--threshold-ps", type=float, nargs="+", help="soft thresholds for b in ps")
    a = p.parse_args()
    intervals = sorted(set(a.train_seconds or (INTERVALS if a.sweep else (1,))))
    penalties = sorted(set(a.threshold_ps or (PENALTIES if a.sweep else (THRESHOLD_PS,))))
    if a.cells and len(intervals)*len(penalties) > 1:
        p.error("--cells needs one training interval and one threshold")
    if min(a.freeze_after) < 120 or (a.horizon is not None and a.horizon < 1):
        p.error("freeze after at least 120 seconds and use a positive horizon")
    if not (0 < a.ridge_ns2 < inf and all(0 <= t < inf for t in penalties)):
        p.error("use finite positive ridge and nonnegative threshold")
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load(cal.DEFAULT_PROFILE)
        print(f"Read-only {cal.DEFAULT_PROFILE}   target {model['reference']['lap_ns']:.9f} ns"
              f"   ridge {a.ridge_ns2:g} ns^2   training {intervals} s   b thresholds {penalties} ps", flush=True)
        factory = partial(Study, ridge=a.ridge_ns2, intervals=intervals, penalties=penalties)
        n, studies = replay.compare(replay.nor14_history.archived(db, model), model,
                                    a.freeze_after, a.horizon, study_factory=factory)
    report(n, studies, a.freeze_after, a.cells)


if __name__ == "__main__":
    main()
