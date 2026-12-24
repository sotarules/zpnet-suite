"""Compare frozen q and HIGH1 predictions on the same warm-range observations.

    zt photons_nor14_bands
    zt photons_nor14_bands --freeze-after 11000 --horizon 7200

For a converted profile, compare the historical q policy with the HIGH1
edge-separation policy. Earlier q profiles retain the historical comparison.
Only scoring is restricted by measured q.
"""
import argparse
from collections import Counter
from copy import deepcopy
from contextlib import nullcontext
from math import sqrt
from pathlib import Path
import sys

if __package__:
    from . import photons_nor14_cells as cells
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14_cells as cells

cal, replay = cells.cal, cells.replay
BANDS = ("[0.400,0.500)", "[0.500,0.600)", "[0.600,0.700]")
TAUS = (1, 60, 600)


def band(q):
    if .400 <= q < .500:
        return BANDS[0]
    if .500 <= q < .600:
        return BANDS[1]
    if .600 <= q <= .700:
        return BANDS[2]


class Window:
    """Complete disjoint blocks, retaining within-block scatter and adjacent changes."""
    def __init__(self, tau):
        self.tau = tau
        self.means = cal.moments()
        self.block = cal.moments()
        self.last = None
        self.pairs = 0
        self.diff2 = self.within = 0.

    def add(self, error, start):
        if start:
            self.block = cal.moments()
            self.last = None
        cal.add(self.block, error)
        if self.block["n"] == self.tau:
            mean = self.block["mean"]
            cal.add(self.means, mean)
            self.within += self.block["m2"]
            if self.last is not None:
                self.pairs += 1
                self.diff2 += (mean - self.last)**2
            self.last = mean
            self.block = cal.moments()

    def values(self):
        n = self.means["n"]
        df = n * (self.tau - 1)
        return (self.means["mean"] if n else None, cal.sd(self.means),
                replay.rms(self.means) if n else None,
                sqrt(max(0., self.within) / df) if df else None,
                sqrt(self.diff2 / (2 * self.pairs)) if self.pairs else None)


class Matched:
    def __init__(self):
        self.seconds = self.run = self.longest = 0
        self.windows = {t: (Window(t), Window(t)) for t in TAUS}

    def add(self, q_error, high_error, start):
        self.seconds += 1
        self.run = 1 if start else self.run + 1
        self.longest = max(self.longest, self.run)
        for q, high in self.windows.values():
            q.add(q_error, start)
            high.add(high_error, start)


class Study(cells.Study):
    """Use the existing frozen weights, endpoint medians and filled offsets."""
    def __init__(self, model, released):
        self.edge = model.get("sensor") == "high1"
        if self.edge:
            self.target = model["reference"]["lap_ns"]
            self.released = len(released)
            self.seconds = 0
            self.tables = {"q": cells.Table(model, model["seed"], cal.Q, self.target, released)}
            # Freeze only the training prefix. Never use the saved profile's
            # final mV weights or its offset history to score earlier data.
            self.high = deepcopy(model["high1"])
            data = cal.nor14_offsets.empty()
            cal.nor14_offsets.accumulate(data, model, released, cal.Q.scale)
            self.high["offsets_ns"] = cal.nor14_offsets.fit(
                self.high, model["seed"], data["high1"], False, cal.MAX_MISSING)
            self.curve = cal.nor14_grid.Surface.stored(self.high, model["seed"])
            self.center = self.curve.center()
        else:
            super().__init__(model, released)
        self.all = {key: Matched() for key in BANDS}
        self.local = {key: Matched() for key in BANDS}
        self.coverage = Counter()
        self.missing = self.outside = 0
        self.previous = self.last_band = None
        self.last_local = False

    def predict(self, sample, name, x):
        delta = sample.fall_ns - sample.rise_ns
        if self.edge and name == "HIGH1":
            weight, _, grade = self.curve.at(x, endpoint_median=self.center)
            b = cal.nor14_offsets.lookup(self.high, round(x, 10)) * cal.nor14_offsets.edge_factor(delta)
        else:
            table = self.tables[name]
            weight, _, grade = table.curve.at(x, endpoint_median=table.center)
            b = cells.lookup(table.filled, x)
        lap = sample.rise_ns + weight * delta + b
        return 1000 * (lap - self.target), grade

    def score(self, sample, detail):
        self.seconds += 1
        if sample.q is None or sample.high1_mv is None:
            self.missing += 1
            self.previous = None
            return
        key = band(sample.q)
        if key is None:
            self.outside += 1
            self.previous = None
            return

        q_error, q_grade = self.predict(sample, "q", sample.q * cal.Q.scale)
        h_error, h_grade = self.predict(sample, "HIGH1", sample.high1_mv * cal.HIGH1.scale)
        self.coverage[key, "q", q_grade] += 1
        self.coverage[key, "HIGH1", h_grade] += 1
        start = key != self.last_band or not sample.follows(self.previous)
        self.all[key].add(q_error, h_error, start)
        local = all(g not in ("ENDPOINT", "BRIDGE", "PRIOR") for g in (q_grade, h_grade))
        if local:
            self.local[key].add(q_error, h_error, start or not self.last_local)
        self.previous, self.last_band, self.last_local = sample, key, local


def number(x):
    return f"{x:9.2f}" if x is not None else "      n/a"


def show_windows(label, group):
    for tau, (q, high) in group.windows.items():
        a, b = q.values(), high.values()
        n = q.means["n"]
        delta = f"{b[2]-a[2]:+9.2f}" if n else "      n/a"
        print(f"{label:5} {tau:3}s {n:6} {q.pairs:6}" + "".join(map(number, a + b)) + delta)


def show(n, studies, cuts):
    print(f"{n} retained AUTO seconds including eligible background learning. Read-only frozen replay.")
    print("Test windows can overlap across freezes. Compare q and HIGH1 within each freeze.")
    print("Filled wF + b on identical observations. Measured q selects the band for both predictors.")
    print("All includes endpoint estimates. Local excludes wF ENDPOINT, BRIDGE and PRIOR on either axis.")
    print("Local includes provisional observations. Both predictors use the same complete blocks in each set.")
    print("Coverage counts are seconds in q/HIGH1 order. Local rows omitted when identical to All or empty.")
    print("N = complete disjoint blocks. Gaps, band exits and excluded seconds break the corresponding run.")
    print("Bias, SD and RMS describe block means relative to baseline. InSD pools scatter within complete blocks.")
    print("Adj = RMS change between adjacent block means / sqrt(2). Pairs never cross runs.")
    print("All errors in ps. dRMS = HIGH1 minus q. Negative favors HIGH1. Insufficient data shows n/a.")
    for cut in sorted(set(cuts)):
        s = studies.get(cut)
        if not s or not s.seconds:
            print(f"\nFreeze {cut}   No subsequent test data.")
            continue
        print(f"\nFreeze {cut}   released {s.released}   test {s.seconds}"
              f"   missing {s.missing}   outside bands {s.outside}")
        print("Set    Tau      N  Pairs" + "   q Bias       SD      RMS     InSD      Adj"
              "  H1 Bias       SD      RMS     InSD      Adj     dRMS")
        for key in BANDS:
            group, local = s.all[key], s.local[key]
            if not group.seconds:
                print(f"q {key}   No matched seconds.")
                continue
            coverage = "  ".join(f"{g} {s.coverage[key,'q',g]}/{s.coverage[key,'HIGH1',g]}"
                                 for g in ("ENDPOINT", "BRIDGE", "PRIOR"))
            print(f"q {key}   All {group.seconds}   Local {local.seconds}"
                  f"   longest {group.longest}/{local.longest} s (All/Local)   {coverage}")
            show_windows("All", group)
            if 0 < local.seconds < group.seconds:
                show_windows("Local", local)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--freeze-after", nargs="+", type=int, default=replay.CUTS,
                        help="retained seconds before each freeze (default %(default)s)")
    parser.add_argument("--horizon", type=int, help="subsequent retained seconds per freeze, before band selection")
    args = parser.parse_args(argv)
    if min(args.freeze_after) < 2 * replay.MINUTE or (args.horizon is not None and args.horizon < 1):
        parser.error("cutoffs must be at least 120 seconds and horizon positive")
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load()
        sensor = model["sensor"]
        label = "NOR14-HIGH1 (FL-RL crossover)" if sensor == "high1" else "NOR14-QFI (legacy q crossover)"
        print(f"{label}   {model['profile']}   archive revision {model['revision']}", flush=True)
        n, studies = replay.compare(replay.nor14_history.archived(db, model), model,
                                    args.freeze_after, args.horizon, study_factory=Study, sensor=sensor)
    print(f"Baseline LAP {model['reference']['lap_ns']:.9f} ns")
    show(n, studies, args.freeze_after)


if __name__ == "__main__":
    main()
