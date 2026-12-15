"""Edit the two build settings in a development checkout, never live hardware.

From the repository root: python3 tests/photons_nor_h_select.py 10 --q355
Use 5 to revert to NOR-H5, 1 for NOR-H or 0 for RAW. Review the diff,
build and deploy both sides together, then start a new campaign.
"""
import argparse
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SETTINGS = {
    "pnc/firmware/teensy/process_photons.h": "#define PHOTONS_NOR_H_SECONDS ",
    "zpnet/processes/photons/core.py": "PHOTONS_NOR_H_SECONDS = ",
}


def select(root, seconds, q355=False):
    if q355 and seconds != 10:
        raise ValueError("Q355 requires ten seconds")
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
        switch = prefix.replace("NOR_H_SECONDS", "USE_Q355")
        updated, switches = re.subn(rb"^" + re.escape(switch.encode()) + rb"[01](?=\r?$)",
                                    (switch + str(int(q355))).encode(), updated, flags=re.M)
        if switches != 1:
            raise ValueError(f"{path}: expected one Q355 setting")
        if updated != original:
            changes.append((path, original, updated))
    written = []
    try:
        for path, original, updated in changes:
            written.append((path, original))
            path.write_bytes(updated)
    except OSError:
        for path, original in reversed(written):
            path.write_bytes(original)
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seconds", type=int, choices=range(31), metavar="0..30")
    parser.add_argument("--q355", action="store_true", help="10 --q355 selects the hybrid; 10 alone restores linear")
    args = parser.parse_args()
    n = args.seconds
    select(ROOT, n, args.q355)
    print("Selected", "NOR-H10Q@355" if args.q355 else {0: "NOR11 RAW", 1: "NOR-H"}.get(n, f"NOR-H{n}"),
          "in source only. Rebuild and deploy Teensy and Pi together.")
