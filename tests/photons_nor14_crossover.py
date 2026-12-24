"""Read-only frozen NOR14 replay of coefficient limits and additive residuals.

zt photons_nor14_crossover
zt photons_nor14_crossover --freeze-after 6000 11000 --horizon 1200 --detail

Hold precision visits, regularization, cell priors and admission constant.
Change the output constraint on continuous fits at each cut. Recompute each
candidate's endpoint median. No training or target fitting on test seconds.
"""
import argparse
from collections import defaultdict, deque
from contextlib import nullcontext
from copy import deepcopy
from math import floor, sqrt
from pathlib import Path
import sys

if __package__:
    from .photons_nor14_continuous import Trial, MINUTE, STEP
    from .photons_nor14_compare import CUTS, gain, rms
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from photons_nor14_continuous import Trial, MINUTE, STEP
    from photons_nor14_compare import CUTS, gain, rms

from zpnet.processes.photons import nor14_calibration as cal, nor14_history
from zpnet.shared.nor14_grid import PRIOR_NS2, Surface

# Extra allowed beyond either boundary of [0, 1]. None removes clipping.
LIMITS = (("production", 0.), ("quarter", .25), ("half", .5), ("one", 1.), ("unbounded", None))
METHODS = tuple(label for label, _ in LIMITS) + ("additive",)
AXES = (("q", cal.Q), ("HIGH1", cal.HIGH1))
CROSS = (.315, .355)
OFFSET_PRIOR = 10.  # equivalent seconds at zero correction per grid node


def basis(x):
    """Adjacent grid nodes receive fractional evidence, including at zero separation."""
    x = round(x, 10)
    k = floor(x)
    yield k, 1 - (x - k)
    if x > k:
        yield k + 1, x - k


class Frozen:
    def __init__(self, part, seed):
        self.curves = []
        self.clips = []
        self.offsets = {}
        for _, margin in LIMITS:
            curve = Surface.stored(deepcopy(part), seed)
            clipped = 0
            for node in curve.nodes.values():
                if "weight" in node or "sum_dd" not in node:
                    continue
                w = ((PRIOR_NS2 * node["prior"] + node["sum_dy"])
                     / (PRIOR_NS2 + node["sum_dd"]))
                bounded = w if margin is None else min(1 + margin, max(-margin, w))
                clipped += bounded != w
                if margin != 0:
                    node["current_wf"] = bounded
            self.clips.append(clipped)
            self.curves.append((curve, curve.center()))

    def fit_offsets(self, released, axis, target):
        # A second pass over the released prefix estimates the residual of
        # the *frozen* production curve. A node without support gets zero.
        sums = defaultdict(float)
        support = defaultdict(float)
        curve, center = self.curves[0]
        for q, rise, fall, _, _, _, high, _ in released:
            value = q if axis == cal.Q else high
            if value is None:
                continue
            x = value * axis.scale
            w = curve.at(x, endpoint_median=center)[0]
            residual = target - (rise + w * (fall - rise))
            for k, fraction in basis(x):
                sums[k] += fraction * residual
                support[k] += fraction
        self.offsets = {k: total / (support[k] + OFFSET_PRIOR) for k, total in sums.items()}

    def predict(self, x):
        values = [curve.at(x, endpoint_median=center) for curve, center in self.curves]
        offset = sum(f * self.offsets.get(k, 0.) for k, f in basis(x))
        return values[0][2], [(v[0], 0.) for v in values] + [(values[0][0], offset)]


class Score:
    def __init__(self):
        self.errors = cal.moments()
        self.peak = self.max_offset = 0.
        self.outside = self.large = 0
        self.low, self.high = float("inf"), -float("inf")

    def add(self, error, w, offset):
        cal.add(self.errors, error)
        self.peak = max(self.peak, abs(error))
        self.large += abs(error) > 1000
        self.outside += w < 0 or w > 1
        self.low = min(self.low, w)
        self.high = max(self.high, w)
        self.max_offset = max(self.max_offset, abs(offset) * 1000)


class Edges:
    def __init__(self):
        self.delta = cal.moments()
        self.negative = self.zero = 0

    def add(self, d):
        cal.add(self.delta, d)
        self.negative += d < 0
        self.zero += d == 0


class Study:
    def __init__(self, model, released):
        self.target = model["reference"]["lap_ns"]
        self.axes = {}
        for name, axis in AXES:
            fit = Frozen(model if axis == cal.Q else model["high1"], model["seed"])
            fit.fit_offsets(released, axis, self.target)
            self.axes[name] = fit
        self.released = len(released)
        self.seconds = self.missing_q = 0
        self.scores = defaultdict(lambda: [Score() for _ in METHODS])
        self.edges = defaultdict(Edges)

    def score(self, sample, detail):
        self.seconds += 1
        q = sample.q
        self.missing_q += q is None
        d = sample.fall_ns - sample.rise_ns
        common = ["all"]
        if abs(d) < 1.:
            common.append("near")
        if q is not None:
            if CROSS[0] <= q <= CROSS[1]:
                common.append("cross")
                key = round(q * cal.Q.scale)
                self.edges[key].add(d)
                if detail:
                    common.append(f"q{key/cal.Q.scale:.3f}")
            else:
                common.append("outside")
        for name, axis in AXES:
            value = q if axis == cal.Q else sample.high1_mv
            if value is None:
                continue
            grade, estimates = self.axes[name].predict(value * axis.scale)
            groups = common + [grade] if detail else common
            for j, (w, offset) in enumerate(estimates):
                error = 1000 * (sample.rise_ns + w * d + offset - self.target)
                for group in groups:
                    self.scores[name, group][j].add(error, w, offset)


def compare(rows, model, cuts=CUTS, horizon=None, detail=False, *, study_factory=Study, sensor="q"):
    """One stream. Keep at most the longest training prefix for additive fitting."""
    trial = Trial(model["reference"], model["seed"], True)
    trial.model["sensor"] = sensor
    pending, batch, released = deque(), [], []
    studies = {}
    last = max(cuts)
    previous = None
    n = 0
    for n, sample in enumerate(rows, 1):
        for study in studies.values():
            if horizon is None or study.seconds < horizon:
                study.score(sample, detail)
        if n > last:
            continue
        if not sample.follows(previous):
            run = n
            pending.clear()
            batch.clear()
            trial.reset()
        previous = sample
        pending.append(sample)
        if len(pending) > MINUTE:
            s = pending.popleft()
            # Keep run boundaries in an unused replay field for training averages.
            batch.append((s.q, s.rise_ns, s.fall_ns, run, None, None, s.high1_mv, None))
            first = not released
            if len(batch) == MINUTE or (not first and len(batch) % STEP == 0):
                trial.release(batch, s, first)
                released.extend(batch if first else batch[-STEP:])
                if len(batch) == MINUTE:
                    batch.clear()
        if n in cuts and released:
            studies[n] = study_factory(trial.model, released)
    return n, studies


def show(n, studies, cuts):
    print(f"Read-only frozen replay, {n} retained AUTO seconds including eligible background training.")
    print("Production [0,1], quarter [-.25,1.25], half [-.5,1.5], one [-1,2], unbounded regularized.")
    print("Only continuous output bounds vary. Precision and priors shared. Median taper on every axis.")
    print(f"Additive = production + local residual, shrunk toward zero by {OFFSET_PRIOR:g} seconds per node.")
    print("Cross = q .315 through .355 for BOTH axes. Outside excludes missing q. Near = |F-R| < 1 ns.")
    print("Subsets and test windows may overlap. No pooling. Positive gain means lower RMS vs production.")
    print("Errors and max |offset| in ps. >1ns and wOut count large errors and weights outside [0,1].")
    for cut in sorted(set(cuts)):
        study = studies.get(cut)
        if not study or not study.seconds:
            print(f"\nFreeze {cut}   No subsequent evaluation data.")
            continue
        print(f"\nFreeze {cut}   released {study.released}   test {study.seconds}   missing q {study.missing_q}")
        for name, fit in study.axes.items():
            print(name, "clipped training cells", " ".join(
                f"{method}={v}" for (method, _), v in zip(LIMITS, fit.clips)))
        if study.edges:
            print("q bin       N   mean F-R ns   RMS F-R ns   negative   zero   positive")
            for k, edge in sorted(study.edges.items()):
                m = edge.delta
                print(f"{k/cal.Q.scale:.3f} {m['n']:7} {m['mean']:13.4f} {rms(m):12.4f}"
                      f" {edge.negative:10} {edge.zero:6} {m['n']-edge.negative-edge.zero:10}")
        else:
            print("No crossover seconds in this test window.")
        print("Axis  Subset    Method           N      Bias        SD       RMS    Gain%    MaxAbs   >1ns"
              "     min w     max w   wOut  MaxOffset")
        for name, _ in AXES:
            main = ["all", "cross", "near", "outside"]
            extra = sorted(g for a, g in study.scores if a == name and g not in main)
            for group in main + extra:
                cells = study.scores.get((name, group))
                if not cells:
                    continue
                base = rms(cells[0].errors)
                for method, cell in zip(METHODS, cells):
                    m = cell.errors
                    sd = f"{cal.sd(m):9.2f}" if m["n"] > 1 else "      n/a"
                    print(f"{name:5} {group:9} {method:10} {m['n']:7} {m['mean']:9.2f} {sd}"
                          f" {rms(m):9.2f} {gain(base, rms(m))} {cell.peak:9.2f} {cell.large:6}"
                          f" {cell.low:9.4f} {cell.high:9.4f} {cell.outside:6} {cell.max_offset:10.2f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze-after", nargs="+", type=int, default=CUTS, metavar="N",
                        help="retained seconds (default 3000 6000 9000 11000)")
    parser.add_argument("--horizon", type=int, help="limit subsequent retained seconds per cut")
    parser.add_argument("--detail", action="store_true", help="add crossover bins and production quality groups")
    args = parser.parse_args()
    if min(args.freeze_after) < 2 * MINUTE or (args.horizon is not None and args.horizon < 1):
        parser.error("cutoffs must be at least 120 seconds and horizon must be positive")
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load()
        print(f"NOR14-QFI   {model['profile']}   target {model['reference']['lap_ns']:.9f} ns   seed {model['seed']:.6f}")
        n, studies = compare(nor14_history.archived(db, model), model, args.freeze_after,
                             args.horizon, args.detail)
    show(n, studies, args.freeze_after)


if __name__ == "__main__":
    main()
