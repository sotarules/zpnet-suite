"""Read-only crossover table experiment. Use --cells to inspect each frozen table."""
import argparse
from collections import Counter, defaultdict
from contextlib import nullcontext
from copy import deepcopy
from pathlib import Path
import sys

if __package__:
    from . import photons_nor14_crossover as replay
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_crossover as replay

from zpnet.shared.nor14_grid import Surface

cal = replay.cal
LO, HI = replay.CROSS
LEFT, RIGHT = round(LO * cal.Q.scale), round(HI * cal.Q.scale)
METHODS = ("production", "everywhere", "hard_q", "local", "filled")


def window(q):
    """One q step inside each boundary reaches full correction."""
    return max(0., min(1., round((q-LO)*cal.Q.scale, 10), round((HI-q)*cal.Q.scale, 10)))


def lookup(nodes, x):
    return sum(f * nodes.get(k, 0.) for k, f in replay.basis(x))


class Table:
    """Only weights and offsets survive fitting. The second axis uses mV alone at lookup."""
    def __init__(self, part, seed, axis, target, released):
        self.axis = axis
        self.curve = deepcopy(Surface.stored(part, seed))
        self.center = self.curve.center()
        self.support = Counter()
        self.inside = Counter()
        totals = Counter()
        for q, rise, fall, _, _, _, mv, _ in released:
            x = q if axis == cal.Q else mv
            if x is None:
                continue
            pos = x * axis.scale
            w = self.weight(pos)
            correction = target - (rise + w*(fall-rise))
            for k, f in replay.basis(pos):
                self.support[k] += f
                totals[k] += f * correction
                # Estimate the crossover footprint on the mV grid from training only.
                if q is not None:
                    self.inside[k] += f * window(q)
        self.everywhere = {k: totals[k] / (s + replay.OFFSET_PRIOR)
                           for k, s in self.support.items()}
        self.local = {}
        for k, value in self.everywhere.items():
            factor = window(k / axis.scale) if axis == cal.Q else self.inside[k] / self.support[k]
            self.local[k] = value * factor
        self.filled = self.local.copy()
        self.bridges = set()
        keys = sorted(self.local)
        for a, b in zip(keys, keys[1:]):
            if b-a-1 > cal.MAX_MISSING:
                continue
            if axis == cal.Q and not (LEFT < a < b < RIGHT):
                continue
            if axis != cal.Q and not (self.inside[a] and self.inside[b]):
                continue
            for k in range(a+1, b):
                self.bridges.add(k)
                self.filled[k] = self.local[a] + (k-a)/(b-a)*(self.local[b]-self.local[a])

    def weight(self, pos):
        return self.curve.at(pos, endpoint_median=self.center)[0]

    def predict(self, value, q):
        pos = value*self.axis.scale
        full = lookup(self.everywhere, pos)
        # Only this benchmark uses live q to switch HIGH1. Missing q leaves it off.
        hard = full if q is not None and LO <= q <= HI else 0.
        return self.weight(pos), (0., full, hard, lookup(self.local, pos), lookup(self.filled, pos))

    def display(self, name):
        if self.axis == cal.Q:
            levels = range(LEFT, RIGHT+1)
        else:
            active = [k for k in self.inside if self.inside[k]]
            if not active:
                print("HIGH1 has no released crossover support.")
                return
            levels = range(min(active)-1, max(active)+2)
        print(f"{name} level      wF   train s    full ps   local ps  filled ps  offset evidence")
        for k in levels:
            origin = ("bridge" if k in self.bridges else "no samples" if not self.support[k]
                      else "boundary" if not self.inside[k] or (self.axis == cal.Q and k in (LEFT, RIGHT))
                      else "observed")
            print(f"{k/self.axis.scale:8.3f} {self.weight(k):9.6f} {self.support[k]:9.2f}"
                  f" {1000*self.everywhere.get(k,0):10.2f} {1000*self.local.get(k,0):10.2f}"
                  f" {1000*self.filled.get(k,0):10.2f}  {origin}")


class Study:
    def __init__(self, model, released):
        self.target = model["reference"]["lap_ns"]
        self.tables = {name: Table(model if axis == cal.Q else model["high1"],
                                   model["seed"], axis, self.target, released)
                       for name, axis in replay.AXES}
        self.seconds = 0
        self.released = len(released)
        self.scores = defaultdict(lambda: [replay.Score() for _ in METHODS])

    def score(self, sample, detail):
        self.seconds += 1
        q = sample.q
        d = sample.fall_ns - sample.rise_ns
        common = ["all"]
        if q is not None:
            common.append("cross" if LO <= q <= HI else "outside")
            if min(abs(q-LO), abs(q-HI)) <= 1/cal.Q.scale + 1e-12:
                common.append("boundary")
        if abs(d) < 1:
            common.append("near")
        for name, axis in replay.AXES:
            value = q if axis == cal.Q else sample.high1_mv
            if value is None:
                continue
            table = self.tables[name]
            w, offsets = table.predict(value, q)
            groups = common + ["bridge"] if any(k in table.bridges for k, _ in
                                                 replay.basis(value*axis.scale)) else common
            for group in groups:
                for cell, offset in zip(self.scores[name, group], offsets):
                    cell.add(1000*(sample.rise_ns + w*d + offset - self.target), w, offset)


def show(n, studies, cuts, cells):
    print(f"{n} retained AUTO seconds including eligible background training. Read-only frozen replay.")
    print("Production wF for every method. Offsets use 10 prior seconds at zero.")
    print("hard_q switches both axes on q .315-.355. Local tapers inward one q step.")
    print("HIGH1 local learns taper from training q and uses only mV in the field.")
    print("Filled bridges up to four missing interior offsets. train s is fractional support.")
    print("Boundary within .005 of either edge. Near |F-R| < 1 ns. Bridge = touches a filled offset.")
    print("Subsets and test windows overlap. Positive gain = lower RMS vs production. Errors in ps.")
    for cut in sorted(set(cuts)):
        s = studies.get(cut)
        if not s or not s.seconds:
            print(f"Freeze {cut}   No subsequent data.")
            continue
        print(f"\nFreeze {cut}   released {s.released}   test {s.seconds}")
        if cells:
            for name, table in s.tables.items():
                table.display(name)
        print("Axis  Subset    Method           N      Bias        SD       RMS    Gain%    MaxAbs   >1ns  MaxOffset")
        for name in s.tables:
            for group in ("all", "cross", "near", "outside", "boundary", "bridge"):
                scores = s.scores.get((name, group))
                if not scores:
                    print(f"{name:5} {group:9} no test samples")
                    continue
                base = replay.rms(scores[0].errors)
                for label, score in zip(METHODS, scores):
                    m = score.errors
                    sd = f"{cal.sd(m):9.2f}" if m["n"] > 1 else "      n/a"
                    rms = replay.rms(m)
                    print(f"{name:5} {group:9} {label:10} {m['n']:7} {m['mean']:9.2f} {sd} {rms:9.2f}"
                          f" {replay.gain(base, rms)} {score.peak:9.2f} {score.large:6} {score.max_offset:10.2f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze-after", nargs="+", type=int, default=replay.CUTS)
    parser.add_argument("--horizon", type=int)
    parser.add_argument("--cells", action="store_true")
    args = parser.parse_args()
    if min(args.freeze_after) < 2*replay.MINUTE or (args.horizon is not None and args.horizon < 1):
        parser.error("cutoffs must be at least 120 seconds and horizon positive")
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load()
        print(f"NOR14-QFI   {model['profile']}   revision {model['revision']}")
        n, studies = replay.compare(replay.nor14_history.archived(db, model), model,
                                    args.freeze_after, args.horizon, study_factory=Study)
    show(n, studies, args.freeze_after, args.cells)


if __name__ == "__main__":
    main()
