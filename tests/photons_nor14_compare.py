"""Read-only NOR14 frozen estimator study on retained stationary AUTO data.

zt photons_nor14_compare
zt photons_nor14_compare --freeze-after 3000 6000 9000 --horizon 1200
"""
import argparse
from bisect import bisect_left
from collections import defaultdict, deque
from contextlib import nullcontext
from copy import deepcopy
from math import sqrt
from pathlib import Path
from statistics import median
import sys

if __package__:
    from .photons_nor14_continuous import Trial, MINUTE, STEP
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from photons_nor14_continuous import Trial, MINUTE, STEP

from zpnet.processes.photons import nor14_calibration as cal, nor14_history
from zpnet.shared.nor14_grid import Surface

CUTS = (3000, 6000, 9000, 11000)
METHODS = ("seed", "previous", "continuous", "to_seed", "to_median", "smooth", "combined")


class FrozenAxis:
    """Change only lookup. All alternatives share the same released training data."""
    def __init__(self, part, seed):
        self.curve = Surface.stored(deepcopy(part), seed)
        self.center = median(self.curve.at(k)[0] for k in self.curve.keys) if self.curve.keys else seed

    def predict(self, x, previous):
        x = round(x, 10)
        curve = self.curve
        base, _, grade = curve.at(x)
        to_seed = to_median = smooth = combined = base
        keys = curve.keys
        if grade == "ENDPOINT":
            distance = max(keys[0] - x, x - keys[-1])
            # Four grid steps = 0.020 q or 4 mV. No hard transition.
            blend = distance / (4 + distance)
            to_seed += blend * (curve.seed - base)
            to_median += blend * (self.center - base)
            combined = to_median
        elif grade == "BRIDGE":
            i = bisect_left(keys, x)
            lo, hi = keys[i-1], keys[i]
            t = (x - lo) / (hi - lo)
            left, right = curve.at(lo)[0], curve.at(hi)[0]
            smooth = combined = left + (right - left) * t*t*(3 - 2*t)
        return grade, (curve.seed, previous, base, to_seed, to_median, smooth, combined)


class Study:
    def __init__(self, old, new):
        self.previous = deepcopy(old)
        m = new.model
        self.target = m["reference"]["lap_ns"]
        self.axes = {"q": FrozenAxis(m, m["seed"]), "HIGH1": FrozenAxis(m["high1"], m["seed"])}
        self.scores = defaultdict(lambda: [cal.moments() for _ in METHODS])
        self.seconds = 0

    def score(self, sample):
        self.seconds += 1
        for name, axis, value in (("q", cal.Q, sample.q), ("HIGH1", cal.HIGH1, sample.high1_mv)):
            if value is None:
                continue
            previous, source = self.previous.predict(axis, value)
            grade, weights = self.axes[name].predict(value * axis.scale, previous)
            # Group on continuous quality once so every comparison is paired.
            groups = ["all", grade]
            if source == "FIXED":
                groups.append("old gap")
            if name == "q" and .3225 <= value <= .3475:
                groups.append("middle")
            delta = sample.fall_ns - sample.rise_ns
            errors = [1000 * (sample.rise_ns + w * delta - self.target) for w in weights]
            for group in groups:
                for m, error in zip(self.scores[name, group], errors):
                    cal.add(m, error)


def compare(rows, model, cuts=CUTS, horizon=None):
    """One archive pass. Snapshot after each cutoff, including only released batches."""
    old, new = [Trial(model["reference"], model["seed"], flag) for flag in (False, True)]
    pending, batch, studies = deque(), [], {}
    previous = None
    first = True
    n = 0
    last = max(cuts)
    for n, sample in enumerate(rows, 1):
        for study in studies.values():
            if horizon is None or study.seconds < horizon:
                study.score(sample)
        if n > last:
            continue
        if not sample.follows(previous):
            pending.clear()
            batch.clear()
            old.reset()
            new.reset()
        previous = sample
        pending.append(sample)
        if len(pending) > MINUTE:
            s = pending.popleft()
            batch.append((s.q, s.rise_ns, s.fall_ns, None, None, None, s.high1_mv, None))
            if len(batch) == MINUTE or (not first and len(batch) % STEP == 0):
                for trial in (old, new):
                    trial.release(batch, s, first)
                first = False
                if len(batch) == MINUTE:
                    batch.clear()
        if n in cuts and not first:
            studies[n] = Study(old, new)
    return n, studies


def rms(m):
    return sqrt(m["mean"]**2 + m["m2"] / m["n"])


def gain(ref, value):
    return f"{100*(1-value/ref):+8.2f}" if ref else "     n/a"


def show(n, studies, cuts, summary=False):
    print(f"{n} retained seconds. Stationary residuals in ps. Positive gain = lower RMS.")
    print("Previous uses seed for missing coverage. Continuous is the current lookup.")
    print("to_seed / to_median taper endpoints halfway at 4 steps toward seed / median of populated cells.")
    print("smooth uses cubic smoothstep across gaps. combined uses to_median and smooth.")
    print("Quality is continuous lookup evidence. Old gap and q middle are overlapping subsets.")
    print("Middle = 0.3225 through 0.3475. Cutoffs can share test seconds. Do not pool them.")
    for cut in sorted(set(cuts)):
        study = studies.get(cut)
        print(f"\nFrozen after {cut} retained seconds")
        if not study or not study.seconds:
            print("No evaluation data after this cutoff.")
            continue
        print(f"Test seconds {study.seconds}   Missing q {study.seconds-study.scores['q','all'][0]['n']}"
              if ("q", "all") in study.scores else f"Test seconds {study.seconds}   All q missing")
        print("Axis   Subset    Method            N       Bias         SD        RMS   Gain% vs previous / continuous")
        for (axis, group), cells in sorted(study.scores.items(), key=lambda p: (
                p[0][0] != "q", p[0][1] != "all", p[0][1])):
            if summary and group not in ("all", "old gap", "middle", "ENDPOINT", "BRIDGE"):
                continue
            for method, m in zip(METHODS, cells):
                if summary and ((method == "smooth" and group == "ENDPOINT") or
                                (method in ("to_seed", "to_median") and group == "BRIDGE")):
                    continue
                sd = f"{cal.sd(m):10.2f}" if m["n"] > 1 else "       n/a"
                value = rms(m)
                print(f"{axis:6} {group:9} {method:11} {m['n']:7} {m['mean']:10.2f} {sd} {value:10.2f}"
                      f"   {gain(rms(cells[1]), value)}   {gain(rms(cells[2]), value)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze-after", nargs="+", type=int, default=CUTS, metavar="N",
                        help="retained training seconds (default 3000 6000 9000 11000)")
    parser.add_argument("--horizon", type=int, help="score at most N subsequent retained seconds per cutoff")
    parser.add_argument("--summary", action="store_true", help="focus on endpoints, bridges and overall results")
    args = parser.parse_args()
    if min(args.freeze_after) < 2 * MINUTE or (args.horizon is not None and args.horizon < 1):
        parser.error("cutoffs must be at least 120 seconds and horizon must be positive")
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load()
        n, studies = compare(nor14_history.archived(db, model), model, args.freeze_after, args.horizon)
    print(f"Read-only NOR14-QFI   {model['profile']}   reference {model['reference']['lap_ns']:.9f} ns   seed {model['seed']:.6f}")
    show(n, studies, args.freeze_after, args.summary)


if __name__ == "__main__":
    main()
