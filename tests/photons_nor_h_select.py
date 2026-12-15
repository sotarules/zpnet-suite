"""Edit the two build settings in a development checkout, never live hardware.

Use zt photons_nor_h_select 10 --h10t for BME PD compensation,
10 --q355 for the quadratic hybrid, or 10 alone for linear NOR-H10.
Use 5 to revert to NOR-H5, 1 for NOR-H or 0 for RAW. Review the diff,
build and deploy both sides together, then start a new campaign.
"""
import argparse
from importlib.util import cache_from_source
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SETTINGS = {
    "pnc/firmware/teensy/process_photons.h": "#define PHOTONS_NOR_H_SECONDS ",
    "zpnet/processes/photons/core.py": "PHOTONS_NOR_H_SECONDS = ",
}


def select(root, seconds, q355=False, h10t=False):
    if h10t and q355:
        raise ValueError("H10T and Q355 cannot be combined")
    if (h10t or q355) and seconds != 10:
        raise ValueError("H10T and Q355 require ten seconds")
    if type(seconds) is not int or not 0 <= seconds <= 30:
        raise ValueError("Expected 0 (RAW) or 1..30 seconds")
    changes = []
    for name, prefix in SETTINGS.items():
        path = root / name
        original = path.read_bytes()
        updated, matches = re.subn(rb"^" + re.escape(prefix.encode()) + rb"[0-9]+(?=\r?$)",
                                   (prefix + str(seconds)).encode(), original, flags=re.M)
        if matches != 1:
            raise ValueError(f"{path}: expected exactly one selection")
        for key, enabled in (("Q355", q355), ("H10T", h10t)):
            switch = prefix.replace("NOR_H_SECONDS", "USE_" + key)
            updated, switches = re.subn(rb"^" + re.escape(switch.encode()) + rb"[01](?=\r?$)",
                                        (switch + str(int(enabled))).encode(), updated, flags=re.M)
            if switches != 1:
                raise ValueError(f"{path}: expected one {key} setting")
        if updated != original:
            changes.append((path, original, updated))
    written = []
    try:
        for path, original, updated in changes:
            written.append((path, original))
            path.write_bytes(updated)
            if path.suffix == ".py":
                # Q355 ↔ H10T keeps the byte count. A same-second switch
                # can otherwise boot the Pi with the previous model.
                Path(cache_from_source(str(path))).unlink(missing_ok=True)
    except OSError:
        for path, original in reversed(written):
            path.write_bytes(original)
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seconds", type=int, choices=range(31), metavar="0..30")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--q355", action="store_true", help="10 --q355 selects the quadratic hybrid")
    mode.add_argument("--h10t", action="store_true", help="10 --h10t selects linear HIGH10 plus BME PD")
    args = parser.parse_args()
    n = args.seconds
    if (args.h10t or args.q355) and n != 10:
        parser.error("--h10t and --q355 require 10 seconds")
    select(ROOT, n, args.q355, args.h10t)
    name = "NOR-H10T" if args.h10t else "NOR-H10Q@355" if args.q355 else {0: "NOR11 RAW", 1: "NOR-H"}.get(n, f"NOR-H{n}")
    print("Selected", name, "in source only. Rebuild and deploy Teensy and Pi together.")
