"""Prime the disposable CLOCKS history once before deploying the new service."""
import argparse
import logging
from pathlib import Path
import sys
import time

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.clocks import core


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prime", action="store_true", required=True,
                        help="populate the interval cache and time a warm restore")
    parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    # During initial deployment the older service cannot signal corrections
    # yet. Stay outside its two-second merge window on every pass.
    for label in ("Build", "Catch up", "Warm"):
        with core.open_db() as db:
            last = db.execute("""
                SELECT id FROM campaign_detail WHERE campaign_type = 'TEMPEST'
                    AND ts < now() - interval '5 seconds' ORDER BY id DESC LIMIT 1
                """).fetchone()
        if not last:
            raise SystemExit("No settled TEMPEST detail yet. CLOCKS will populate its cache automatically.")
        print(f"{label} through TEMPEST detail {last[0]}", flush=True)
        start = time.monotonic()
        history = core._restore_ocxo_history(last[0])
        elapsed = time.monotonic() - start
        if history.second is None:
            raise SystemExit("No recent OCXO intervals. CLOCKS will populate its cache automatically.")
        print(f"{label} {elapsed:.3f}s   sequence {history.sequence}   "
              f"24h interval counts {history.windows['24_hour'].counts}", flush=True)
    print("Warm load under 5s" if elapsed < 5 else "Warm load exceeded target")


if __name__ == "__main__":
    main()
