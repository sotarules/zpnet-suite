"""Compare saved NOR14 HIGH1 or q profiles using today's continuous lookup.

    zt photons_nor14_profiles Peninsula1 Peninsula3
    zt photons_nor14_profiles Peninsula1 Peninsula3 --mv-min 320 --mv-max 400
    zt photons_nor14_profiles Peninsula1 Peninsula3 --q-min .315 --q-max .360
"""
import argparse
from contextlib import nullcontext
from pathlib import Path
from statistics import fmean
import sys
from typing import NamedTuple

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import nor14_calibration as cal, nor14_offsets
from zpnet.processes.photons.nor14_auto import DEFAULT_SEED
from zpnet.shared.nor14_grid import Surface, baseline_ns


class Cell(NamedTuple):
    wf: float
    evidence: str
    count: str
    b_ps: float
    source: str


def cells(model, keys, axis=cal.Q):
    name = "high1" if axis == cal.HIGH1 else "q"
    part = model["high1"] if axis == cal.HIGH1 else model
    surface = Surface.stored(part, model["seed"])
    center = surface.center()
    # The second index in interval/node identifies the node receiving support.
    fitted = {key.split("/")[1] for key, terms in model.get("b_evidence", {}).get(name, {}).items()
              if terms["n"] > 0}
    result = {}
    for k in keys:
        wf, _, grade = surface.at(k, endpoint_median=center)
        node = surface.nodes.get(k, {})
        count = "-"
        if "weight" in node:
            count = f"{node['weight']['n']}v"
        elif "seconds" in node:
            count = f"{node['seconds']}s"
        b, source = 0., "-"
        if str(k) in part.get("offsets_ns", {}):
            b = 1000 * nor14_offsets.lookup(part, k)
            source = "FIT" if str(k) in fitted else "FILL"
        result[k] = Cell(wf, grade, count, b, source)
    return result


def summary(label, differences, digits, axis):
    print(f"{label:20} N={len(differences):3}", end="  ")
    if not differences:
        print("n/a")
        return
    worst = max(differences, key=lambda k: abs(differences[k]))
    values = differences.values()
    where = f"HIGH1={worst/axis.scale:g} mV" if axis == cal.HIGH1 else f"q={worst/axis.scale:.3f}"
    print(f"mean {fmean(values):+.{digits}f}  RMS {fmean(d*d for d in values)**.5:.{digits}f}"
          f"  largest |delta| {abs(differences[worst]):.{digits}f} at {where}")


def compare(a, b, keys, axis=cal.Q):
    name = "HIGH1" if axis == cal.HIGH1 else "q"
    print(f"NOR14 {name} profiles   Continuous lookup   Signed differences B - A")
    targets = baseline_ns(a), baseline_ns(b)
    for side, model, lap in zip("AB", (a, b), targets):
        target = "unset" if lap is None else f"{lap} ns"
        print(f"{side}  {model['profile']}  revision {model['revision']}  Baseline LAP {target}"
              f"   Primary {model.get('sensor', 'q')}")
    if None in targets or targets[0] != targets[1]:
        print("WARNING  Baselines differ or are unset. Check targets before judging convergence.")
    if a.get("settings") != b.get("settings"):
        print("WARNING  Capture settings differ.")

    if axis == cal.HIGH1:
        print("HIGH1 in mV. b is shown at FL=RL. HIGH1 revisions taper b with |FL-RL|.")
    left, right = cells(a, keys, axis), cells(b, keys, axis)
    print(f"{len(keys)} levels   v = precision visits   s = fast seconds   "
          "b source = FIT, FILL or - (implicit zero)")
    print(f"{name:>5}      A wF      B wF        d wF    A b(ps)    B b(ps)    d b(ps)"
          "   A evidence   N    b   B evidence   N    b")
    local, precision, fitted = {}, {}, {}
    digits = 1 if axis == cal.HIGH1 else 3
    for k in keys:
        x, y = left[k], right[k]
        dw, db = y.wf - x.wf, y.b_ps - x.b_ps
        print(f"{k/axis.scale:5.{digits}f}  {x.wf:8.6f}  {y.wf:8.6f}  {dw:+10.6f}"
              f"  {x.b_ps:+9.2f}  {y.b_ps:+9.2f}  {db:+9.2f}"
              f"   {x.evidence:8} {x.count:>5} {x.source:>4}   {y.evidence:8} {y.count:>5} {y.source:>4}")
        if all(c.evidence in ("SINGLE", "REPEATED") for c in (x, y)):
            precision[k] = dw
        if all(c.evidence not in ("BRIDGE", "ENDPOINT", "PRIOR") for c in (x, y)):
            local[k] = dw
        if x.source == y.source == "FIT":
            fitted[k] = db
    print(f"\nShared evidence only. Each {name} level counts once.")
    summary("wF local incl. fast", local, 6, axis)
    summary("wF precision only", precision, 6, axis)
    summary("b fitted (ps)", fitted, 2, axis)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("a", metavar="PROFILE_A")
    parser.add_argument("b", metavar="PROFILE_B")
    parser.add_argument("--rev-a", type=int, help="saved A revision (default latest)")
    parser.add_argument("--rev-b", type=int, help="saved B revision (default latest)")
    parser.add_argument("--q-min", type=float, help="q lower limit (default .200)")
    parser.add_argument("--q-max", type=float, help="q upper limit (default .600)")
    parser.add_argument("--mv-min", type=float, help="HIGH1 lower limit in mV (default 320)")
    parser.add_argument("--mv-max", type=float, help="HIGH1 upper limit in mV (default 400)")
    args = parser.parse_args(argv)
    if any(r is not None and r < 1 for r in (args.rev_a, args.rev_b)):
        parser.error("saved revisions start at 1")
    q = args.q_min is not None or args.q_max is not None
    mv = args.mv_min is not None or args.mv_max is not None
    if q and mv:
        parser.error("choose either q or mV limits")
    q_min = .200 if args.q_min is None else args.q_min
    q_max = .600 if args.q_max is None else args.q_max
    mv_min = 320. if args.mv_min is None else args.mv_min
    mv_max = 400. if args.mv_max is None else args.mv_max
    if not 0 <= q_min <= q_max <= 1:
        parser.error("require 0 <= q-min <= q-max <= 1")
    if not 0 <= mv_min <= mv_max <= 3300:
        parser.error("require 0 <= mv-min <= mv-max <= 3300")

    import psycopg
    from zpnet.shared.db import open_db

    def load(name, rev):
        try:
            model = store.load(name, rev, report_seed=DEFAULT_SEED)
        except ValueError as exc:
            raise ValueError(f"{name}  {exc}") from exc
        if model["schema"] != cal.POOLED_SCHEMA:
            raise ValueError(f"{name} requires a pooled revision")
        return dict(model, profile=cal.profile_name(name))

    try:
        with open_db() as db:
            db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
            store = cal.Store(lambda: nullcontext(db))
            a, b = load(args.a, args.rev_a), load(args.b, args.rev_b)
    except (ValueError, psycopg.Error) as exc:
        print(exc, file=sys.stderr)
        return 1
    # Compare on the same axis, even if the two revisions use different primaries.
    if mv or (not q and "high1" in (a.get("sensor"), b.get("sensor"))):
        axis, low, high = cal.HIGH1, mv_min, mv_max
    else:
        axis, low, high = cal.Q, q_min, q_max
    keys = [k for k in range(int(low * axis.scale), int(high * axis.scale) + 2)
            if low <= k / axis.scale <= high]
    if not keys:
        parser.error("no grid levels in range")
    compare(a, b, keys, axis)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
