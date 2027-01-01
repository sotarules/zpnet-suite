"""Peninsula NOR15 sweep. Use --fast --threshold-mv 341 for a local comparison.

Away from 375 mV stop NOR15, declare the measured setting and keep SERVO off.
Use --rise-only --threshold-mv 341 for a paired rise round trip without correction.
For other local comparisons the 375 mV coefficients are applied to paired observations in this test only.
"""
import argparse
from collections import Counter
import csv
import fcntl
import json
import signal
import socket
import sys
from datetime import datetime, timezone
from pathlib import Path
from statistics import fmean, stdev

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import photons_laser_sweep as sweep
from coyote375_watch import TAP, requested_code, sample
from zpnet.processes.photons import nor14_alpha, nor14_site, nor15

DESCENT = (1.850, 1.825, 1.800, 1.775, 1.750, 1.725, 1.700)
VOLTS = DESCENT + tuple(reversed(DESCENT[:-1]))
CODES = [requested_code({"volts": v}) for v in VOLTS]
FAST_VOLTS = tuple(mv / 1000 for mv in range(1100, 1851, 50))
RISE_DOWN = tuple(mv / 1000 for mv in range(1850, 1599, -25))
RISE_VOLTS = RISE_DOWN + RISE_DOWN[-2::-1]
HOME = CODES[0]
CFG = nor15.COYOTE
RTD_MIN, RTD_MAX = CFG["rtd_range_c"]


def measured_mv(value):
    mv = float(value)
    if not 0 < mv < 3300:
        raise argparse.ArgumentTypeError("Comparator must be between 0 and 3300 mV")
    return int(mv) if mv.is_integer() else mv


def rtd_reference(threshold):
    # Reporting only. The sweep never controls the heater.
    return 33 if threshold == CFG["threshold_mv"] else 33.5


def check(state, code, count, threshold=375):
    sweep.verified(state, code)
    if state["threshold_mv"] != threshold:
        raise RuntimeError(f"Expected comparator {threshold} mV, got {state['threshold_mv']} mV")
    if (state["mode"], state["write_count"]) != ("MANUAL", count):
        raise RuntimeError("Drive ownership or write count changed")
    return state


def observe(row, site, code, count, fast=False, threshold=375, rise_only=False):
    check(row["laser_dac"], code, count, threshold)
    parked = nor14_site.evidence(row, site)
    if parked["reason"] != "PARKED":
        raise RuntimeError(f"Peninsula {parked}")
    ph = row["photons"]
    local = threshold != CFG["threshold_mv"]
    c = row["nor14_calibration"]
    if local:
        if c.get("mode") == nor15.NOR15_MODEL or row["nor12r"]["model"] == nor15.NOR15_MODEL:
            raise RuntimeError(f"Stop NOR15 for the {threshold} mV comparison")
        if (ph["stats"]["acquisition_id"] != nor15.QFI4_ACQUISITION_ID
                or ph["voltage_normalization"]["model_id"] != nor15.NOR11_MODEL):
            raise RuntimeError("Expected QFI4 on RAW")
        # The ambient NOR14 profile can be incompatible. Recompute from firmware sums.
        if rise_only and (threshold != 341 or c.get("mode") != "RISE_ONLY"
                          or row["nor12r"].get("policy") != "RISE_ONLY_V1"):
            raise RuntimeError("Expected persistent RISE_ONLY at 341 mV")
        row = dict(row, nor14_alpha=nor14_alpha.preview(ph, 0. if rise_only else CFG["fall_weight"]))
    else:
        expected = "APPLIED" if code == HOME else "DRIVE"
        if (c.get("profile"), c.get("revision"), c.get("status")) != ("NOR15", 3, expected):
            raise RuntimeError(f"Expected NOR15 rev 3 {expected}, got {c.get('status')}")
    s = sample(row, code, threshold)
    if s["laser_c"] is None or not RTD_MIN <= s["laser_c"] <= RTD_MAX or s["pd_c"] is None:
        raise RuntimeError(f"Need laser {RTD_MIN}..{RTD_MAX} C and fresh PD. Got {s['laser_c']}, {s['pd_c']}")
    health = nor15.race_health(row["photons"])
    if (s["edge_status"] not in ("OK", "NO_PAIRS")
            or health in ("QUEUE LOSS", "INVALID ENDPOINT")):
        raise RuntimeError(f"Acquisition fault at {s['sequence']}: {s['edge_status']} / {health}")
    reason = ""
    if health != "NOMINAL":
        reason = health
    elif s["edge_status"] == "NO_PAIRS":
        reason = "NO PAIRS"
    elif not 0 < CFG["min_pair_pct"]*s["inputs"] <= 100*s["pairs"] <= 100*s["inputs"]:
        reason = "PAIR LOSS"
    elif s["q"] is None:
        reason = "SIGNAL"
    elif not rise_only and not nor15.separated(CFG, s["d_ns"]):
        reason = "CROSSOVER" if abs(s["d_ns"]) < CFG["min_delta_ns"] else "OTHER SIDE"
    # The edge order at the top of a local scan is itself a measurement.
    sign_only = local and reason in ("CROSSOVER", "OTHER SIDE")
    if reason and (not fast or (code == HOME and not sign_only)):
        raise RuntimeError(f"Acquisition boundary at {s['sequence']}: {reason} {s}")
    if local or fast:
        s.update({key: ph["nor14"][key] for key in nor14_alpha.QFI_LOSSES})
    if fast:
        s["scan_reason"] = reason
    if rise_only:
        # The home profile may withhold LAP at other DAC codes. Never fill live data.
        lap = s["rise_ns"]
        live = row["nor12r"]
        if code == HOME or live.get("lap_ns") is not None:
            if (live.get("reason") != "RISE_ONLY" or live.get("fall_weight") != 0
                    or live.get("lap_ns") is None or abs(live["lap_ns"] - lap) > 1e-5):
                raise RuntimeError("Published RISE_ONLY LAP does not match paired rise")
        s.update(live_reason=live.get("reason"), fall_weight=0., b_ns=0.)
    else:
        lap = None if reason else s["rise_ns"] + CFG["fall_weight"]*s["d_ns"] + CFG["b_ns"]
    if not local and code == HOME and abs(lap - c["lap_ns"]) > 1e-5:
        raise RuntimeError("Local LAP differs from production")
    flight = ph["race"]["flight_ns"]
    live_ns = None if local else c["lap_ns"]
    status = f"LOCAL_{threshold}" if local else c["status"]
    if rise_only:
        live_ns, status = live.get("lap_ns"), "RISE_ONLY_LOCAL"
    return dict(s, experimental_ns=lap, live_ns=live_ns, status=status,
                raw_ns=flight["mean"] if flight["n"] else None,
                volts=row["laser_dac"]["commanded_dac_v"], distance_m=parked["distance_m"])


def results(means, target_c=33):
    temps = [m["laser_c"] for m in means]
    span = max(temps) - min(temps)
    print(f"RTD STEP MEANS {min(temps):.4f}..{max(temps):.4f} C  SPAN {span:.4f} C")
    if span > 0.2:
        print("THERMAL DRIFT: voltage response may include temperature effects.")
    if min(temps) < target_c - .2 or max(temps) > target_c + .2:
        print(f"OFF TARGET: results include step means outside {target_c} +/- 0.2 C.")
    base = (means[0]["experimental_ns"] + means[-1]["experimental_ns"])/2
    print("RETURN - START ps %+.1f" % (1000*(means[-1]["experimental_ns"]-means[0]["experimental_ns"])))
    print("  DAC V    DROP mV   LAP CHANGE ps   ps/mV DAC   RETURN-DOWN ps")
    turn = len(means) // 2
    for i in range(1, turn + 1):
        a, b = means[i], means[-1-i]
        dv = 1000*(a["volts"]-means[0]["volts"])
        shift = 1000*((a["experimental_ns"]+b["experimental_ns"])/2-base)
        diff = "%+.1f" % (1000*(b["experimental_ns"]-a["experimental_ns"])) if i < turn else "---"
        print(f"{a['volts']:7.5f} {-dv:10.3f} {shift:+15.1f} {shift/dv:+11.3f} {diff:>16}")
    print("Positive LAP CHANGE means reducing drive lengthened LAP. First row is nearest nominal.")


def fast_summary(rows):
    laps = [r["experimental_ns"] for r in rows if r["experimental_ns"] is not None]
    reasons = Counter(r["scan_reason"] for r in rows if r["scan_reason"])

    def total(key):
        values = [r[key] for r in rows]
        return sum(values) if None not in values else "--"

    print("  LASER", sweep.show(sweep.avg(rows, "laser_c")), "PD", sweep.show(sweep.avg(rows, "pd_c")),
          "HIGH", sweep.show(sweep.avg(rows, "high_mv"), 2), "LOW", sweep.show(sweep.avg(rows, "low_mv"), 2),
          "Q", sweep.show(sweep.avg(rows, "q"), 5), f"({sum(r['q'] is not None for r in rows)}/{len(rows)})",
          "R", sweep.show(sweep.avg(rows, "rise_ns")), "F", sweep.show(sweep.avg(rows, "fall_ns")),
          "F-R ns", sweep.show(sweep.avg(rows, "d_ns")))
    label = "N15-LOCAL" if rows[0]["threshold_mv"] != CFG["threshold_mv"] else "N15"
    print(f"  PAIRS {total('pairs')}/{total('inputs')} MISSED {total('missed')}/{total('attempts')}",
          f"USED {len(laps)}/{len(rows)} {label}", sweep.show(sweep.avg(rows, "experimental_ns"), 6),
          "ns SD", sweep.show(sweep.sd_ps(laps), 1), "ps",
          " ".join(f"{k}={n}" for k, n in reasons.items()), flush=True)
    print("  " + " ".join(f"{key}={total(key)}" for key in nor14_alpha.QFI_LOSSES), flush=True)


def run(call, tap, site, out, settle, seconds, preflight=False, *, fast=False, threshold=375, rise_only=False):
    codes = [requested_code({"volts": v}) for v in FAST_VOLTS] if fast else CODES
    if rise_only:
        if fast or threshold != 341:
            raise ValueError("RISE_ONLY requires 341 mV and the round trip")
        codes = [requested_code({"volts": v}) for v in RISE_VOLTS]
    report = sweep.idle_report(call)
    if call("SERVO_INFO")["enabled"]:
        raise RuntimeError("SERVO must be off")
    state = call("DAC_INFO")
    count = state["write_count"]
    check(state, HOME, count, threshold)
    first = report["latest_photons"] if preflight else tap.matched(state)
    start = observe(first, site, HOME, count, fast, threshold, rise_only)
    print(f"START RTD {start['laser_c']:.4f} C  PD {start['pd_c']:.4f} C")
    if start.get("scan_reason"):
        print("HOME", start["scan_reason"], "F-R ns", sweep.show(start["d_ns"]), "LAP withheld")
    if preflight:
        test = ("NOR15 closure" if threshold == CFG["threshold_mv"]
                else f"{threshold} mV local acquisition")
        if rise_only:
            test = "341 mV RISE_ONLY LAP = paired rise"
        print(f"PASS Peninsula, MANUAL 48496, laser, pairing and {test}. No writes.")
        return
    prev = sweep.identity(first)
    means, writer = [], None
    code = HOME
    print("Manual recovery if interrupted and still idle: pc photons set_dac code=48496", flush=True)
    try:
        for step, target in enumerate(codes, 1):
            sweep.idle_report(call)
            if rise_only and call("SERVO_INFO")["enabled"]:
                raise RuntimeError("SERVO enabled during sweep")
            check(call("DAC_INFO"), code, count, threshold)
            if target != code:
                code, count = target, count+1
                state = check(call("SET_DAC", {"code": str(code)}), code, count, threshold)
            print(f"STEP {step}/{len(codes)}  {state['commanded_dac_v']:.6f} V  code {code}", flush=True)
            rows = []
            for i in range(settle+seconds+1):
                row = tap.matched(state)
                if i == 0:
                    now = sweep.identity(row)
                    if now[2:] != prev[2:] or not 1 <= now[0]-prev[0] <= 3:
                        raise RuntimeError("Acquisition changed")
                    prev = now
                    continue  # potentially mixed exposure
                prev = sweep.consecutive(prev, row)
                s = observe(row, site, code, count, fast, threshold, rise_only)
                s.update(step=step, phase="settle" if i <= settle else "measure")
                if writer is None:
                    writer = csv.DictWriter(out, fieldnames=list(s))
                    writer.writeheader()
                writer.writerow(s)
                if i > settle:
                    rows.append(s)
            check(call("DAC_INFO"), code, count, threshold)
            if fast:
                fast_summary(rows)
                continue
            keys = "volts laser_c pd_c high_mv low_mv rise_ns fall_ns experimental_ns".split()
            m = {k: fmean(r[k] for r in rows) for k in keys}
            temps = [r["laser_c"] for r in rows]
            delta = m["laser_c"] - (means[0]["laser_c"] if means else m["laser_c"])
            print(f"  RTD RANGE {min(temps):.4f}..{max(temps):.4f} C  FROM STEP 1 {delta:+.4f} C",
                  flush=True)
            means.append(m)
            label = "RISE_ONLY" if rise_only else "N15"
            print(f"  LASER %.3f PD %.3f HIGH %.2f LOW %.2f R %.6f F %.6f {label} %.6f ns" %
                  tuple(m[k] for k in keys[1:]),
                  f"Q {fmean(r['q'] for r in rows):.5f}",
                  "SD %.1f ps LOST %d" % (1000*stdev(r["experimental_ns"] for r in rows),
                                          sum(r["inputs"]-r["pairs"] for r in rows)), flush=True)
    finally:
        current = call("DAC_INFO")
        if current["commanded_code"] != HOME:
            sweep.idle_report(call)
            if rise_only and call("SERVO_INFO")["enabled"]:
                raise RuntimeError("SERVO owns DAC, cannot restore manual drive")
            check(current, code, count, threshold)
            call("SET_DAC", {"code": str(HOME)})
            count += 1
        check(call("DAC_INFO"), HOME, count, threshold)
        print("VERIFIED MANUAL 48496", flush=True)
    if not fast:
        results(means, rtd_reference(threshold))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--run", action="store_true")
    mode.add_argument("--check", action="store_true")
    plan = parser.add_mutually_exclusive_group()
    plan.add_argument("--rise-only", action="store_true", help="341 mV, 1.850 to 1.600 V and back")
    plan.add_argument("--fast", action="store_true", help="one pass from 1.100 to 1.850 V in 50 mV steps")
    parser.add_argument("--threshold-mv", type=measured_mv, default=375,
                        help="measured comparator in mV, must match SET_COMPARATOR. "
                             "375 (default) checks live NOR15. Other settings use local comparison only")
    parser.add_argument("--settle", type=int, help="settling seconds (60, fast 3)")
    parser.add_argument("--seconds", type=int, help="measurement seconds (120, fast 12)")
    args = parser.parse_args()
    if args.rise_only and args.threshold_mv != 341:
        parser.error("--rise-only requires --threshold-mv 341")
    if args.settle is None:
        args.settle = 3 if args.fast else 5 if args.rise_only else 60
    if args.seconds is None:
        args.seconds = 12 if args.fast else 30 if args.rise_only else 120
    if args.settle < 1 or args.seconds < 2:
        parser.error("settle >= 1 and seconds >= 2 required")
    volts = RISE_VOLTS if args.rise_only else FAST_VOLTS if args.fast else VOLTS
    target_c = rtd_reference(args.threshold_mv)
    print(f"Peninsula {args.threshold_mv} mV, RTD reference {target_c} C, limits {RTD_MIN}..{RTD_MAX} C", volts,
          "%.1f min" % (len(volts)*(1+args.settle+args.seconds)/60))
    if args.rise_only:
        print(f"RISE_ONLY local LAP = paired rise. SERVO off. {args.settle}s settle + {args.seconds}s measure.")
    elif args.threshold_mv != CFG["threshold_mv"]:
        print("LOCAL ONLY. NOR15 and SERVO off. Using 375 mV coefficients for comparison.")
    if args.fast:
        print(f"FAST UP: {args.settle}s settle + {args.seconds}s measure. N15 and SD use accepted seconds only.")
    if not (args.run or args.check):
        print("PREVIEW ONLY. Use --run for actual DAC writes.")
        return
    with sweep.read_only() as db:
        [(site,)] = db.execute("SELECT payload FROM locations WHERE lower(location)='peninsula'").fetchall()
    if isinstance(site, str):
        site = json.loads(site)
    prefix = "rise341" if args.rise_only else "nor15"
    path = Path.home()/f"{prefix}_sweep_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}.csv"
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, sweep.terminate)
    with open("/tmp/zpnet-photons-laser-sweep.lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            options = dict(fast=args.fast, threshold=args.threshold_mv, rise_only=args.rise_only)
            if args.check:
                run(sweep.command, None, site, None, 0, 0, True, **options)
                return
            sock.settimeout(8)
            sock.connect(TAP)
            sock.sendall(b'{"type":"set_topics","topics":["PHOTONS"]}\n')
            with sock.makefile("rb") as stream, path.open("x", newline="", buffering=1) as out:
                print("CSV", path, flush=True)
                run(sweep.command, sweep.Tap(stream), site, out, args.settle, args.seconds, **options)


if __name__ == "__main__":
    main()
