"""Append HIGH1 revisions to registered NOR14 profiles. Default is a read-only preview.

    zt photons_nor14_convert
    zt photons_nor14_convert --all
    zt photons_nor14_convert Peninsula1 Peninsula3 --apply
    zt photons_nor14_convert Peninsula1 --weights-only --apply

Run --apply on the Pi with zpnet-photons.service stopped. Start PHOTONS again
after conversion. Unconverted q profiles keep using q until you convert them.
Earlier campaign pins continue to own their original revisions.
"""
import argparse
from contextlib import nullcontext
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import uuid

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import nor14_calibration as cal, nor14_history
from zpnet.processes.photons.nor14_auto import DEFAULT_SEED, require_learned_341


def require_stopped():
    state = subprocess.check_output(
        ["systemctl", "show", "zpnet-photons.service", "-p", "ActiveState", "--value"],
        text=True, timeout=5).strip()
    if state != "inactive":
        raise ValueError(f"Stop zpnet-photons.service before --apply (current state {state}).")


def profiles(settings, names, all_profiles):
    sites = settings["sites"]
    if all_profiles:
        return sorted(sites)
    if not names:
        return [settings["profile"]]
    registered = {name.lower(): name for name in sites}
    registered[cal.LEGACY_PROFILE.lower()] = cal.DEFAULT_PROFILE
    result = []
    for name in names:
        canonical = registered.get(name.lower())
        if canonical not in sites:
            raise ValueError(f"Unknown NOR14 profile {name}. Registered profiles: {', '.join(sites)}")
        if canonical not in result:
            result.append(canonical)
    return result


def prepare(db, names, all_profiles, weights_only):
    """Build all candidates from one snapshot without holding writer locks."""
    db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
    store = cal.Store(lambda: nullcontext(db))
    selection = store.selection(db)
    plans = {}
    requested = profiles(selection, names, all_profiles)
    others = sorted(set(selection["sites"]) - set(requested))
    if others:
        print("Other profiles unchanged:", ", ".join(others), "(preview all with --all)")
    for name in requested:
        old = store.load(name, report_seed=DEFAULT_SEED)
        if not old["revision"]:
            print(f"{name}   Empty profile. No saved revision to convert.")
            continue
        if old["sensor"] == "high1":
            print(f"{name}   Already HIGH1 at revision {old['revision']}.")
            continue
        print(f"{name}   candidate revision {old['revision']} -> {old['revision'] + 1}", flush=True)
        new = cal.to_high1(old)
        if new["settings"].get("drive") == "SERVO_Q" and new["q_settings"]["threshold_mv"] == 341:
            require_learned_341(new)
        seconds = 0
        if old["reference"] and not weights_only:
            if old["schema"] == cal.Q_SCHEMA:
                raise ValueError(f"{name} has directional V5 curves. Use --weights-only to pool them.")
            print("  Replaying retained AUTO seconds for FL-RL crossover offsets...", flush=True)
            try:
                seconds = nor14_history.rebuild_high1_offsets(db, dict(old, profile=name), new)
            except ValueError as exc:
                raise ValueError(f"{name}: {exc} Use --weights-only to start offset learning fresh.") from exc
        h = new["high1"]
        curve = h["curves"][cal.POOLED]
        visits = sum(node["weight"]["n"] for node in curve.values())
        print(f"  HIGH1   learned levels {len(curve)}   visits {visits}   "
              f"provisional levels {len(h.get('provisional', {}))}")
        baseline = cal.nor14_grid.baseline_ns(new)
        if baseline is not None:
            print(f"  Baseline LAP {baseline:.9f} ns")
        print(f"  FL-RL offsets   levels {len(h['offsets_ns'])}   released seconds {seconds}" if seconds else
              "  FL-RL offsets start empty and learn from future releases.")
        plans[name] = (old["revision"], new, seconds)
    return selection, plans


def save(db, selection, plans):
    """Append all successors and their audit records in one short transaction."""
    db.execute("LOCK TABLE photons_nor14_selection, photons_nor14_calibration "
               "IN SHARE ROW EXCLUSIVE MODE")
    require_stopped()
    store = cal.Store(lambda: nullcontext(db))
    if store.selection(db) != selection:
        raise ValueError("NOR14 profile selection changed during conversion. Run again.")
    for name, (previous, new, seconds) in plans.items():
        if store.load(name)["revision"] != previous:
            raise ValueError(f"{name} changed during conversion. Run again.")
        run = SimpleNamespace(profile=name, token=uuid.uuid4().hex,
                              mode="HIGH1_CONVERSION", campaign=[None, 0, None])
        report = dict(session=run.token, mode=run.mode, profile=name, sensor="high1",
                      previous_revision=previous, revision=new["revision"], offset_seconds=seconds)
        store.record(run, new, report, detail=0, changed=True, conn=db)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("profiles", nargs="*", metavar="NAME", help="default is the selected profile")
    parser.add_argument("--all", action="store_true", help="convert all registered profiles together")
    parser.add_argument("--apply", action="store_true", help="append revisions with PHOTONS stopped")
    parser.add_argument("--weights-only", action="store_true",
                        help="retain the HIGH1 curve but start FL-RL offsets empty, without replay")
    args = parser.parse_args(argv)
    if args.profiles and args.all:
        parser.error("choose profile names or --all")
    from psycopg import Error
    from zpnet.shared.db import open_db
    try:
        if args.apply:
            require_stopped()
        with open_db() as db:
            selection, plans = prepare(db, args.profiles, args.all, args.weights_only)
        if args.apply and plans:
            with open_db() as db:
                save(db, selection, plans)
            print("Saved HIGH1 revisions for", ", ".join(plans))
            print("Previous revisions and selection retained.")
        elif not plans:
            print("No changes needed.")
        else:
            print("Preview only. Stop zpnet-photons.service and repeat with --apply to save.")
    except (ValueError, OSError, subprocess.SubprocessError, Error) as exc:
        print(f"Conversion failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
