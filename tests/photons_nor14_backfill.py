"""Preview provisional coefficients or filled crossover offsets from retained AUTO runs.

    zt photons_nor14_backfill
    zt photons_nor14_backfill --offsets
    zt photons_nor14_backfill --apply TOKEN
"""
import argparse
from pathlib import Path
import sys
import time

if __package__:
    from . import photons_nor14 as report
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import photons_nor14 as report

from zpnet.processes.photons import nor14_calibration as cal
from zpnet.processes.processes import send_command


def request(args):
    reply = send_command(machine="PI", subsystem="PHOTONS", command="NOR14_CAL_BACKFILL",
                         args=args, retries=1, timeout_s=15)
    if not reply["success"]:
        raise ValueError((reply.get("payload") or {}).get("error") or reply["message"])
    return reply["payload"]


def show(result):
    state, revision = result["state"], result["revision"]
    print(f"NOR14 BACKFILL   {result['profile']}   {state}   base revision {revision}")
    if state == "SAVED":
        print(f"Saved revision {result['result_revision']}.")
    elif state == "PREVIEW":
        print("Preview only. No calibration changes.")
    else:
        print("No new revision needed.")
    print(f"Target LAP {result['target_ns']:.9f} ns   Precision statistics unchanged")
    if result.get("kind") == "OFFSETS":
        print(f"Filled offsets   {result['released']} released seconds including {result['live']} live")
        for name, axis in (("q", cal.Q), ("high1", cal.HIGH1)):
            print(f"{axis.coordinate:>10}       b ps")
            for key, b in sorted(result[name].items(), key=lambda pair: int(pair[0])):
                print(f"{int(key)/axis.scale:10.3f} {1000*b:+10.2f}")
        if state == "PREVIEW":
            print("Apply includes later releases and refits against the latest weights.")
            print(f"zt photons_nor14_backfill --apply {result['token']}")
        return
    print(f"LEARNING seconds {result['seconds']}   runs {result['runs']}   "
          f"released slices {result['slices']}   "
          f"details {result['first_detail_id']} through {result['last_detail_id']}")
    for name, axis, label in (("q", cal.Q, "q"), ("high1", cal.HIGH1, "HIGH1 mV")):
        nodes = result[name]
        print(f"{label}   {len(nodes)} new PROVISIONAL levels")
        for key in sorted(nodes, key=int):
            node = nodes[key]
            print(f"  {int(key)/axis.scale:8.3f}   wF {node['current_wf']:.6f}   "
                  f"seq {node['last_sequence']}")

    # Use the immutable base from this reply even if AUTO has advanced since.
    base = report.load_coefficients(result["profile"], revision)
    after = dict(base, provisional={**base.get("provisional", {}), **result["q"]})
    print("Legacy lookup only   FIXED (NO_COVERAGE) for q 0.2000 through 0.6000")
    for label, model in (("Before", base), ("After", after)):
        ranges, _ = report.q_coverage(model, .200, .600)
        gaps = [r.label() for r in ranges if r.source == "FIXED"]
        print(f"  {label:6}  " + (",  ".join(gaps) or "none"))
    if state == "PREVIEW" and (result["q"] or result["high1"]):
        print(f"To save this preview, run\nzt photons_nor14_backfill --apply {result['token']}")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--offsets", action="store_true", help="preview activation of filled offsets")
    action.add_argument("--apply", metavar="TOKEN", help="save a preview issued by PHOTONS")
    args = parser.parse_args(argv[1:])
    try:
        if args.apply is not None:
            result = request({"apply": args.apply})
        else:
            print("Scanning retained learning data for a read-only preview...", flush=True)
            result = request({"offsets": 1} if args.offsets else {})
            while result["state"] == "SCANNING":
                time.sleep(1)
                result = request({"status": result["token"]})
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        if args.apply is not None and isinstance(exc, (RuntimeError, OSError)):
            print(f"Save outcome unknown. Check pc photons nor14_cal_info session={args.apply} "
                  "for the audit record.", file=sys.stderr)
        return 1

    try:
        show(result)
    except (RuntimeError, ValueError, OSError, ImportError) as exc:
        print(f"Coverage report unavailable. {exc}", file=sys.stderr)
        return 0 if result["state"] == "SAVED" else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
