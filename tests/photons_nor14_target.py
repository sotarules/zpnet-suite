"""Read-only q coverage experiment for the selected NOR14-QFI calibration.

    zt photons_nor14_target --self-test
    zt photons_nor14_target

Requires the NOR14 campaign readiness report. Replays archived learning
opportunities with today's pooled rules. Never installs a trial model.
"""
import argparse
from collections import Counter, defaultdict
from contextlib import nullcontext
from functools import lru_cache
from pathlib import Path
from statistics import fmean
import sys

if __package__:
    from . import photons_nor14 as report
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14 as report

from zpnet.processes.photons import nor14_calibration as cal, nor14_history

RANGE = (.200, .600)
MIDDLE = (.315, .430)
MINUTE = cal.SECONDS
SLICE = cal.DISCOVERY_SECONDS


def history():
    """Use a single read-only snapshot, starting with this reference minute."""
    from zpnet.shared.db import open_db

    with open_db() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        model = cal.Store(lambda: nullcontext(db)).load()
        runs, previous = [], None
        for s in nor14_history.archived(db, model):
            if not s.follows(previous):
                runs.append([])
            runs[-1].append((s.q, s.rise_ns, s.fall_ns))
            previous = s
    return model, runs


def visits(runs):
    """Generate before the weight gate, including trials the saved table lacks."""
    for run in runs:
        for step in (MINUTE, SLICE):
            traversal = cal.PooledTraversal(cal.Q)
            # Each cut needs a further uninterrupted minute before release.
            for start in range(0, len(run) - MINUTE - step + 1, step):
                q, r, f = zip(*run[start:start+step])
                if None in q:
                    traversal = cal.PooledTraversal(cal.Q)
                    continue
                block = fmean(q), fmean(r), fmean(f)
                if step == MINUTE:
                    for _, key, rise, fall in traversal.crossings(block):
                        yield step, int(key), rise, fall
                else:
                    for key, (rise, fall) in traversal.candidates(block, .5).items():
                        yield step, key, rise, fall


def gaps(model):
    ranges, _ = report.q_coverage(model, *RANGE)
    return tuple(r for r in ranges if r.source == "FIXED")


@lru_cache(maxsize=512)
def trial(cells):
    # Only key presence determines the source. These placeholders never
    # produce reported timing estimates or enter a calibration store.
    learned = {str(k): dict(weight=dict(mean=.33, n=1, m2=0.))
               for step, k in cells if step == MINUTE}
    rough = {str(k): dict(current_wf=.33) for step, k in cells
             if step == SLICE and str(k) not in learned}
    return gaps(dict(schema=cal.POOLED_SCHEMA, curves={cal.POOLED: learned}, provisional=rough))


def measure(fixed):
    inside = sum(max(0., min(r.high, MIDDLE[1]) - max(r.low, MIDDLE[0])) for r in fixed)
    total = sum(r.high - r.low for r in fixed)
    return round(inside, 10), round(total - inside, 10)


def search_bounds(ref):
    # A target specified at creation can lie outside the first local edge pair.
    values = ref["rise_ns"], ref["fall_ns"], ref["lap_ns"]
    return min(values), max(values)


def sweep(samples, ref):
    """Visit all constant-coverage intervals and exact endpoints, including ties."""
    low, high = search_bounds(ref)
    opens, closes = defaultdict(list), defaultdict(list)
    for step, k, r, f in samples:
        if abs(f-r) < cal.MIN_SEPARATION_NS:
            continue
        left, right = max(low, min(r, f)), min(high, max(r, f))
        if left <= right:
            opens[left].append((step, k))
            closes[right].append((step, k))
    cuts = sorted({low, high, ref["lap_ns"], *opens, *closes})
    active = Counter()
    for i, x in enumerate(cuts):
        active.update(opens[x])
        yield x, x, trial(frozenset(+active))
        active.subtract(closes[x])
        if i + 1 < len(cuts):
            yield x, cuts[i+1], trial(frozenset(+active))


def choose(cases, t, outside_limit):
    best = (float("inf"), float("inf"))
    bands = []
    for a, b, fixed in cases:
        score = measure(fixed)
        if score[1] > outside_limit or score > best:
            continue
        if score < best:
            best, bands = score, []
        # Keep separate bands if a FIXED boundary or isolated point changes.
        point = a == b
        if bands and bands[-1][1] == a and (point or bands[-1][3]) and bands[-1][4] == fixed:
            bands[-1][1], bands[-1][3] = b, point
        else:
            bands.append([a, b, point, point, fixed])
    return max(bands, key=lambda v: (v[1]-v[0], -abs((v[0]+v[1])/2-t)))


def optimize(samples, ref):
    t = ref["lap_ns"]
    cases = list(sweep(samples, ref))
    base = next(g for a, b, g in cases if a == b == t)
    return base, choose(cases, t, measure(base)[1]), choose(cases, t, float("inf"))


def show(title, fixed):
    middle, outside = measure(fixed)
    print(f"{title:25} {middle:10.4f} {outside:10.4f} {middle+outside:10.4f}")
    print("  FIXED  " + (",  ".join(r.label() for r in fixed) or "none"))


def show_choice(title, choice, base, t):
    a, b, left, right, fixed = choice
    show(title, fixed)
    if measure(base) == measure(fixed):
        print("No reduction in FIXED span from changing the target under this constraint.")
    else:
        print(f"Best band {'[' if left else '('}{a:.9f}, {b:.9f}{']' if right else ')'} ns"
              f"   width {1000*(b-a):.3f} ps")
        print(f"Trial midpoint {(a+b)/2:.9f} ns   shift {1000*((a+b)/2-t):+.3f} ps")
        if a == b:
            print("Endpoint only. No finite margin around this solution.")


def analyze(model, runs):
    ref = model["reference"]
    samples = list(visits(runs))
    if not samples:
        raise ValueError("No released q candidates in retained history.")
    base, guarded, best = optimize(samples, ref)
    t = ref["lap_ns"]
    low, high = search_bounds(ref)
    print(f"NOR14-QFI TARGET STUDY   {model['profile']}   revision {model['revision']}")
    print(f"Reference seq {ref['sequence']}   target {t:.9f} ns   "
          f"search {low:.9f} to {high:.9f} ns")
    print(f"Retained LEARNING seconds {sum(map(len, runs))} in {len(runs)} runs")
    print("q 0.2000 to 0.6000   middle 0.3150 to 0.4300   widths in q units")
    print("FIXED span                    middle    outside      total")
    show("Saved profile", gaps(model))
    show("Replay current target", base)
    show_choice("Replay outside capped", guarded, base, t)
    if measure(best[4]) < measure(guarded[4]):
        show_choice("Replay middle first", best, base, t)
        print("Smaller middle gap requires more FIXED span outside it.")
    else:
        print("Allowing more FIXED span outside the middle yields no further gain.")
    print("Interior q levels by candidate type (before lookup)")
    for step in (MINUTE, SLICE):
        seen, separated, accepted = set(), set(), set()
        interior = {k for k in range(cal.Q.scale) if MIDDLE[0] < k/cal.Q.scale < MIDDLE[1]}
        for size, k, r, f in samples:
            if size == step and k in interior:
                seen.add(k)
                if abs(f-r) >= cal.MIN_SEPARATION_NS:
                    separated.add(k)
                    if cal._weight(t, r, f) is not None:
                        accepted.add(k)
        print(f"  {step}s   no candidate {len(interior-seen)}   only <1 ns {len(seen-separated)}"
              f"   target misses {len(separated-accepted)}   admitted {len(accepted)}")
    print("Modern pooled rules on retained AUTO data. Minimize middle then outside FIXED span.")
    print("Outside cap equals current replay outside span. Boundaries rounded for display.")
    print("Coverage only. No accuracy or HIGH1 test. No changes to data, target or seed.")


def self_test():
    ref = dict(lap_ns=10., rise_ns=8., fall_ns=12.)
    samples = [(MINUTE, k, 8., 12.) for k in (63, 80, 86)]
    samples += [(MINUTE, k, 12., 10.5) for k in (67, 71, 75, 83)]
    samples += [(MINUTE, 70, 9.9, 10.1), (SLICE, 70, 9., 11.)]
    base, guarded, best = optimize(samples, ref)
    assert guarded == best
    assert measure(base)[0] > 0 and measure(best[4])[0] == 0
    assert best[:4] == [10.5, 12., True, True]
    for a, b, fixed in sweep(samples, ref):
        keys = frozenset((s, k) for s, k, r, f in samples
                         if cal._weight((a+b)/2, r, f) is not None)
        assert trial(keys) == fixed
    shared = [(MINUTE, k, 8., 11.) for k in (63, 67, 71, 75)]
    shared += [(MINUTE, k, 11., 12.) for k in (80, 83, 86)]
    assert optimize(shared, ref)[1][:2] == [11., 11.]
    outside = dict(ref, rise_ns=12., fall_ns=11.)
    assert optimize(samples, outside)[0] == base
    trade = samples + [(MINUTE, k, 8., 10.) for k in range(40, 63)]
    _, guarded, best = optimize(trade, ref)
    assert measure(guarded[4])[0] > measure(best[4])[0]
    assert measure(guarded[4])[1] < measure(best[4])[1]
    run = [(.300, 8., 12.)] * 120
    assert not list(visits([run[:60], run[60:]]))
    assert len(list(visits([run[:70]]))) == 1
    assert len(list(visits([run]))) == 7
    print("PASS: target intervals, reversed edges, separation, shared endpoint, holdback and gaps")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    if parser.parse_args().self_test:
        self_test()
    else:
        try:
            analyze(*history())
        except ValueError as exc:
            sys.exit(f"ERROR: {exc}")
