"""Watch RAW and published NOR14-alpha on the read-only PHOTONS tap.

zt photons_nor14_alpha --live 10
zt photons_nor14_alpha --live 10 --fall-weight 0.33

PI verifies the published preview. LOCAL calculates from the same fragment
when the service predates alpha or the operator supplies a local weight.
Dual profiles show q and HIGH1 (temperature and HIGH1 on older profiles)
on the same paired returns. q is the threshold fraction above LOW1.
"""
import argparse
import json
from pathlib import Path
import socket
import sys
import time

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import nor14_alpha as alpha


def sample(row, override):
    recorded = row.get("nor14_alpha")
    if override is not None or recorded is None:
        weight = alpha.DEFAULT_FALL_WEIGHT if override is None else override
        return "LOCAL", alpha.preview(row["photons"], weight)
    expected = alpha.preview(row["photons"], recorded["fall_weight"])
    if recorded != expected:
        raise ValueError(f"NOR14-alpha disagrees with paired moments at {row['sequence']}")
    high = (row.get("nor14_calibration") or {}).get("high1")
    if high and high["status"] == "APPLIED":
        predicted = alpha.preview(row["photons"], high["fall_weight"])
        if predicted["status"] != "OK" or high["lap_ns"] != predicted["lap_ns"]:
            raise ValueError(f"HIGH1 disagrees with paired moments at {row['sequence']}")
    return "PI", recorded


def ns(value):
    return f"{value:12.6f}" if value is not None else "           -"


def prediction(index, state, result, digits=3):
    reading = f"{index:.{digits}f}" if index is not None else "-"
    applied = state["status"] == "APPLIED"
    weight = f"{result['fall_weight']:.6f}" if applied else "-"
    lap = ns(result["lap_ns"] if applied else None)
    return f"{reading:>8} {state['direction']:6} {weight:>8} {lap} {state['status']:<12}"


def watch(stream, count, override):
    heading = None
    previous, usable = None, 0
    deadline = time.monotonic() + 8
    while count:
        if time.monotonic() > deadline:
            raise TimeoutError("waiting for PHOTONS")
        line = stream.readline()
        if not line:
            raise ConnectionError("PHOTONS tap closed")
        msg = json.loads(line)
        if msg.get("type") != "publish" or msg["topic"] != "PHOTONS":
            continue
        row = msg["payload"]
        seq = row["sequence"]
        if previous is not None and seq != previous + 1:
            raise ValueError(f"PHOTONS sequence gap {previous} to {seq}")
        source, p = sample(row, override)
        raw = row["nor12r"]["raw_ns"]
        pairs = "-" if p["n"] is None else f"{p['n']}/{p['input']}"
        cal = row.get("nor14_calibration") if source == "PI" else None
        high = cal.get("high1") if cal else None
        is_q = cal and cal.get("sensor") == "q"
        if high or is_q:
            if heading != cal["session"]:
                heading = cal["session"]
                sensor = "q" if is_q else cal["sensor"].upper() + " C"
                primary = "q lap" if is_q else "TEMP lap"
                print(f"PI {cal['mode']} {cal['profile']}   Lookup values and applied predictions only. Laps in ns.")
                print(f"{'seq':>7} {'rev':>5} {'pairs/input':>11} {'RAW':>12} | "
                      f"{sensor:>8} dir          wF {primary:>12} status       | "
                      "HIGH1 mV dir          wF    HIGH1 lap status")
            first = prediction(cal["q"], cal, p, 6) if is_q else prediction(cal["temperature_c"], cal, p)
            adc = prediction(high["high1_mv"], high, high) if high else "HIGH1 unavailable"
            print(f"{seq:7} {cal['revision']:5} {pairs:>11} {ns(raw)} | {first} | {adc}", flush=True)
        else:
            if heading != "alpha":
                heading = "alpha"
                print("All times in ns. MID is always 50/50. Only ALPHA uses the selected F weight.")
                print("    seq source pairs/input           RAW           R           F         MID       ALPHA      wF  status")
            suffix = (f" {cal['mode']} {cal['profile']} v{cal['revision']} "
                      f"{cal['direction']} {cal['status']}") if cal else ""
            print(f"{seq:7} {source:6} {pairs:>11}  {ns(raw)}{ns(p['rise_ns'])}{ns(p['fall_ns'])}"
                  f"{ns(p['mid_ns'])}{ns(p['lap_ns'])} {p['fall_weight']:>7.5g}  {p['status']}{suffix}", flush=True)
        usable += p["status"] == "OK"
        previous = seq
        count -= 1
        deadline = time.monotonic() + 8
    if not usable:
        print("No paired preview in this window. Check tc photons nor14.", file=sys.stderr)
        return 1
    return 0


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", type=int, default=10, metavar="N", help="number of PHOTONS rows")
    parser.add_argument("--fall-weight", type=alpha.weight, help="LOCAL override in [0, 1]")
    args = parser.parse_args(argv[1:])
    if args.live < 1:
        parser.error("--live requires a positive count")
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(8)
            sock.connect("/tmp/zpnet_pubsub_tap.sock")
            sock.sendall(b'{"type":"set_topics","topics":["PHOTONS"]}\n')
            with sock.makefile("rb") as stream:
                return watch(stream, args.live, args.fall_weight)
    except (OSError, KeyError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
