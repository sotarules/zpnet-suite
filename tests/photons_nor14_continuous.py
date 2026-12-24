"""zt photons_nor14_continuous [--freeze-after N]

Read-only chronological comparison on retained stationary LEARNING seconds.
Rebuild both curves from scratch. Never use today's weights to predict yesterday.
"""
import argparse
from collections import Counter, defaultdict, deque
from contextlib import nullcontext
import math
from pathlib import Path
from statistics import fmean
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import nor14_calibration as cal, nor14_history
from zpnet.shared.nor14_grid import Surface

STEP = cal.DISCOVERY_SECONDS
MINUTE = cal.SECONDS


class Trial:
    def __init__(self, reference, seed, continuous):
        self.model = dict(reference=reference, revision=0, schema=cal.POOLED_SCHEMA,
                          seed=seed, curves={"ALL": {}}, trained_on=[],
                          high1=dict(curves={"ALL": {}}))
        self.continuous = continuous
        self.reset()

    def reset(self):
        self.discovery = cal.Continuous() if self.continuous else cal.Discovery()
        self.q = cal.PooledTraversal(cal.Q)
        self.high = cal.PooledTraversal(cal.HIGH1)

    def predict(self, axis, value):
        part = self.model if axis == cal.Q else self.model["high1"]
        if self.continuous:
            w, _, grade = Surface.stored(part, self.model["seed"]).at(value * axis.scale)
            return w, grade
        source, w = cal.Lookup(axis).select(part, {}, value)
        return (self.model["seed"], "FIXED") if w is None else (w, source)

    def release(self, batch, sample, first):
        if len(batch) == MINUTE:
            q, r, f, _, _, _, h, _ = zip(*batch)
            edges = fmean(r), fmean(f)
            if None in q:
                self.q = cal.PooledTraversal(cal.Q)
            block = None if None in q else (fmean(q), *edges)
            cal.learn(self.model, self.q, block, [None, 0, None], sample.sequence,
                      (self.high, (fmean(h), *edges)))
        self.discovery.observe(self.model, (sample.segment, sample.sequence),
                               batch if first else batch[-STEP:])


def replay(rows, model, freeze_after=None):
    target, seed = model["reference"]["lap_ns"], model["seed"]
    old, new = [Trial(model["reference"], seed, flag) for flag in (False, True)]
    pending, batch = deque(), []
    scores, counts = defaultdict(cal.moments), Counter()
    previous = None
    first = True
    for i, s in enumerate(rows, 1):
        counts["rows"] += 1
        if not s.follows(previous):
            counts["runs"] += 1
            pending.clear()
            batch.clear()
            for trial in (old, new):
                trial.reset()
        previous = s
        frozen = freeze_after is not None and i > freeze_after
        # Score before this second can release a prior observation.
        if not first and (freeze_after is None or frozen):
            for name, axis, value in (("q", cal.Q, s.q), ("HIGH1", cal.HIGH1, s.high1_mv)):
                if value is None:
                    counts[name, "missing"] += 1
                    continue
                w0, source = old.predict(axis, value)
                w1, grade = new.predict(axis, value)
                counts[name, grade] += 1
                groups = ["all"]
                if source == "FIXED":
                    groups.append("old gap")
                if name == "q" and .3225 <= value <= .3475:
                    groups.append("middle")
                for group in groups:
                    for label, weight in (("seed", seed), ("previous", w0), ("continuous", w1)):
                        residual = s.rise_ns + weight * (s.fall_ns - s.rise_ns) - target
                        cal.add(scores[name, group, label], 1000 * residual)
        if frozen:
            continue
        pending.append(s)
        if len(pending) <= MINUTE:
            continue
        released = pending.popleft()
        batch.append((released.q, released.rise_ns, released.fall_ns, None, None, None,
                      released.high1_mv, None))
        if len(batch) == MINUTE or (not first and len(batch) % STEP == 0):
            for trial in (old, new):
                trial.release(batch, released, first)
            first = False
            if len(batch) == MINUTE:
                batch.clear()
    return scores, counts


def show(model, scores, counts, freeze):
    print(f"Read-only NOR14-QFI   {model['profile']}   reference {model['reference']['lap_ns']:.9f} ns   "
          f"{counts['rows']} retained seconds in {counts['runs']} runs")
    print(f"Frozen after {freeze} retained seconds" if freeze else "Prediction before update")
    print("Stationary target residuals in ps. Same seconds for each comparison.")
    print("Axis   Subset   Method           N       Bias         SD        RMS")
    if not scores:
        print("No evaluation seconds after reference holdback or freeze boundary.")
    for (name, group, method), m in scores.items():
        n, mean = m["n"], m["mean"]
        sd = f"{cal.sd(m):10.2f}" if n > 1 else "       n/a"
        rms = math.sqrt(mean**2 + m["m2"] / n)
        print(f"{name:6} {group:8} {method:11} {n:7} {mean:10.2f} {sd} {rms:10.2f}")
    for name in ("q", "HIGH1"):
        print(name, "seconds", " ".join(f"{k[1]}={n}" for k, n in counts.items()
                                         if isinstance(k, tuple) and k[0] == name))
    print("Old gap = previous lookup needed seed. Middle = q 0.3225 to 0.3475 inclusive.")
    print("Previous HIGH1 uses seed when unavailable for this comparison only.")
    print("Eligible AUTO measurements only, including background training. No installed weights or writes.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze-after", type=int, metavar="N",
                        help="stop learning after N eligible seconds and score only the rest")
    args = parser.parse_args()
    if args.freeze_after is not None and args.freeze_after < 2 * MINUTE:
        parser.error("need at least 120 seconds to establish the reference")
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load()
        scores, counts = replay(nor14_history.archived(db, model), model, args.freeze_after)
    show(model, scores, counts, args.freeze_after)


if __name__ == "__main__":
    main()
