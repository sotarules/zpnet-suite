"""Watch NOR14-HIGH1, NOR14-QFI, historical NOR14-Q and RAW on the read-only tap.

zt photons_nor14_alpha --live 10
zt photons_nor14_alpha --live 10 --fall-weight 0.33

PI verifies the published LAP against the paired returns. LOCAL calculates
when the service predates alpha or the operator supplies a local weight.
HIGH1 profiles show FL-RL, applied b and crossover state. Older profiles
show q or temperature alongside HIGH1 on the same paired returns.
"""
import argparse
import json
from pathlib import Path
import socket
import sys
import time

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import nor12r, nor14_alpha as alpha
from zpnet.shared.photons_voltage import RAW500_ACQUISITION_ID, QFI4_ACQUISITION_ID

PREDICTIONS = ("APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL")


def sample(row, override):
    recorded = row.get("nor14_alpha")
    if override is not None or recorded is None:
        weight = alpha.DEFAULT_FALL_WEIGHT if override is None else override
        return "LOCAL", alpha.preview(row["photons"], weight)
    expected = alpha.preview(row["photons"], recorded["fall_weight"])
    if recorded != expected:
        raise ValueError(f"NOR14-alpha disagrees with paired moments at {row['sequence']}")
    lap = row["nor12r"]
    if lap.get("model") in nor12r.Q_MODELS:
        acquisition = RAW500_ACQUISITION_ID if lap["model"] == nor12r.LEGACY_Q_MODEL else QFI4_ACQUISITION_ID
        if row["photons"]["stats"]["acquisition_id"] != acquisition:
            raise ValueError(f"{lap['model']} acquisition mismatch at {row['sequence']}")
        canonical = nor12r.q_result(row, model=lap["model"])
        if any(lap[key] != value for key, value in canonical.items()):
            raise ValueError(f"{lap['model']} disagrees with paired moments or source at {row['sequence']}")
    high = (row.get("nor14_calibration") or {}).get("high1")
    if high and high["status"] in PREDICTIONS:
        predicted = alpha.preview(row["photons"], high["fall_weight"])
        if predicted["status"] != "OK" or high["lap_ns"] != predicted["lap_ns"] + high.get("b_ns", 0.):
            raise ValueError(f"HIGH1 disagrees with paired moments at {row['sequence']}")
    return "PI", recorded


def ns(value):
    return f"{value:12.6f}" if value is not None else "           -"


def prediction(index, state, result, digits=3, *, canonical=False):
    reading = f"{index:.{digits}f}" if index is not None else "-"
    status = result["source"] if canonical else state["status"]
    status = state.get("application", status)
    predicted = status in PREDICTIONS
    available = predicted or (canonical and status == "FIXED")
    if canonical and not predicted:
        status += "/" + result["reason"]
    weight = f"{result['fall_weight']:.6f}" if available else "-"
    lap = ns(result["lap_ns"] if available else None)
    width = 29 if canonical else 12
    direction = "" if state.get("direction") == "ALL" else f" {state['direction']:6}"
    return f"{reading:>8}{direction} {weight:>8} {lap:>13} {status:<{width}}"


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
        model = row["nor12r"].get("model")
        is_high = cal and cal.get("sensor") == "high1"
        canonical = (is_q or is_high) and model in nor12r.Q_MODELS
        if high or is_q or is_high:
            gate = cal.get("gate")
            pooled = cal.get("direction") == "ALL"
            if heading != (cal.get("session"), cal["mode"], model, pooled):
                heading = (cal.get("session"), cal["mode"], model, pooled)
                direction = "" if pooled else " dir   "
                sensor = "HIGH1 mV" if is_high else "q" if is_q else cal["sensor"].upper() + " C"
                primary = f"{model} LAP" if canonical else "q lap" if is_q else "TEMP lap"
                status = f"{'source/reason':29}" if canonical else f"{'status':12}"
                note = "FIXED uses wF 0.33." if canonical else "Lookup values and predictions only."
                if cal["mode"] == "RISE_ONLY":
                    note = "Paired rise only, wF and b both zero."
                if cal.get("lookup"):
                    note = "Continuous lookup."
                print(f"PI {cal['mode']} {cal['profile']}   {note} Laps in ns.")
                comparison = ("   FL-RL ns   b ps     crossover" if is_high else
                              f"HIGH1 mV{direction}       wF     HIGH1 lap status")
                print(f"{'seq':>7} {'rev':>5} {'pairs/input':>11} {'RAW':>12} | "
                      f"{sensor:>8}{direction}       wF {primary:>13} {status} | "
                      f"{comparison}" +
                      ("       | Learning" if gate else ""))
            index = cal.get("high1_mv") if is_high else cal["q"] if is_q else cal["temperature_c"]
            first = prediction(index, cal, row["nor12r"] if canonical else p, 6 if is_q else 3, canonical=canonical)
            if is_high:
                delta = cal.get("delta_ns")
                second = (f"{delta:+11.6f} {1000*cal.get('b_ns', 0.):+8.2f} {'YES' if cal['crossover'] else 'NO':>11}"
                          if delta is not None else "          -        -           -")
            else:
                second = prediction(high["high1_mv"], high, high) if high else "HIGH1 unavailable"
            reason = f" | {gate['reason']}" if gate else ""
            if cal.get("error"):
                reason += f"  {cal['error']}"
            revision = cal["revision"] if cal["revision"] is not None else "-"
            print(f"{seq:7} {revision:>5} {pairs:>11} {ns(raw)} | {first} | {second}{reason}", flush=True)
        else:
            if heading != "alpha":
                heading = "alpha"
                print("All times in ns. MID is always 50/50. Only ALPHA uses the selected F weight.")
                print("    seq source pairs/input           RAW           R           F         MID       ALPHA      wF  status")
            suffix = (f" {cal['mode']} {cal['profile']} v{cal['revision']} "
                      f"{cal['direction']} {cal['status']}") if cal else ""
            print(f"{seq:7} {source:6} {pairs:>11}  {ns(raw)}{ns(p['rise_ns'])}{ns(p['fall_ns'])}"
                  f"{ns(p['mid_ns'])}{ns(p['lap_ns'])} {p['fall_weight']:>7.5g}  {p['status']}{suffix}", flush=True)
        usable += row["nor12r"]["lap_ns"] is not None if canonical else p["status"] == "OK"
        previous = seq
        count -= 1
        deadline = time.monotonic() + 8
    if not usable:
        print("No usable paired LAP in this window. Check the reported reasons.", file=sys.stderr)
        return 1
    return 0


def rise_check(rows):
    """Compare the same accepted seconds, newest first, up to the mode boundary."""
    from statistics import mean, stdev
    rises, falls = [], []
    last = first = None
    for row in rows:
        lap = row["lap"] or {}
        if lap.get("policy") != nor12r.RISE_ONLY:
            break
        seq = int(row["seq"])
        if first is not None and seq != first - 1:
            raise ValueError(f"PHOTONS sequence gap at {seq}")
        if last is None:
            last = seq
        first = seq
        if lap["source"] == "UNAVAILABLE":
            if lap["lap_ns"] is not None or lap["n"]:
                raise ValueError(f"Held LAP at {seq} has data")
            continue
        p = row["pair"]
        if (lap["source"] != "FIXED" or lap["reason"] != "RISE_ONLY" or
                lap["fall_weight"] != 0 or lap["b_ns"] != 0 or not p["n"] or lap["n"] != p["n"]):
            raise ValueError(f"Invalid rise-only decision at {seq}")
        tick = 1e9 / p["cps"]
        rise = tick * p["r"] / p["n"]
        if abs(lap["lap_ns"] - rise) > 1e-9:
            raise ValueError(f"Saved LAP differs from paired rise at {seq}")
        rises.append(rise)
        falls.append(tick * p["f2"] / (2*p["n"]))
    if last is None:
        raise ValueError("Latest saved second is not RISE_ONLY")
    print(f"SEQ {first}..{last}   verified LAP = RL {len(rises)}/{last-first+1} seconds")
    if len(rises) < 2:
        raise ValueError("Need at least two accepted seconds for scatter")
    for name, data in (("RISE", rises), ("FALL", falls)):
        print(f"{name}  mean {mean(data):.6f} ns   SD {1000*stdev(data):.1f} ps")
    return 0


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--live", type=int, default=10, metavar="N", help="number of PHOTONS rows")
    mode.add_argument("--rise-check", type=int, metavar="N", help="verify up to N saved rise-only seconds")
    parser.add_argument("--fall-weight", type=alpha.weight, help="LOCAL override in [0, 1]")
    args = parser.parse_args(argv[1:])
    if args.live < 1:
        parser.error("--live requires a positive count")
    try:
        if args.rise_check is not None:
            if args.rise_check < 2 or args.fall_weight is not None:
                parser.error("--rise-check requires N >= 2 and no local override")
            from types import SimpleNamespace
            from zpnet.shared.report_db import campaign_rows
            opts = SimpleNamespace(fast=False, batch_size=32, batch_pause=.5, read_backoff=4)
            sql = """SELECT id, schema #>> '{}' AS report_schema, sequence #>> '{}' AS seq,
                     nor12r - 'lap_buckets' AS lap, photons->'nor14' AS pair"""
            return rise_check(campaign_rows(None, sql, opts, descending=True,
                                            include_nor12=True, limit=args.rise_check))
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
