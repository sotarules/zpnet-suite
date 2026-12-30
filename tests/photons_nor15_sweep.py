"""Peninsula NOR15-COYOTE drive authority. Preview unless --run."""
import argparse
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
from zpnet.processes.photons import nor14_site, nor15

VOLTS = (1.850, 1.825, 1.800, 1.775, 1.800, 1.825, 1.850)
CODES = [requested_code({"volts": v}) for v in VOLTS]
HOME = CODES[0]
CFG = nor15.COYOTE
RTD_MIN, RTD_MAX = CFG["rtd_range_c"]


def check(state, code, count):
    sweep.verified(state, code)
    if (state["mode"], state["threshold_mv"], state["write_count"]) != ("MANUAL", 375, count):
        raise RuntimeError("Drive ownership, comparator or write count changed")
    return state


def observe(row, site, code, count):
    check(row["laser_dac"], code, count)
    parked = nor14_site.evidence(row, site)
    if parked["reason"] != "PARKED":
        raise RuntimeError(f"Peninsula {parked}")
    c = row["nor14_calibration"]
    expected = "APPLIED" if code == HOME else "DRIVE"
    if (c.get("profile"), c.get("revision"), c.get("status")) != ("NOR15", 3, expected):
        raise RuntimeError(f"Expected NOR15 rev 3 {expected}, got {c.get('status')}")
    s = sample(row, code)
    if s["laser_c"] is None or not RTD_MIN <= s["laser_c"] <= RTD_MAX or s["pd_c"] is None:
        raise RuntimeError(f"Need laser {RTD_MIN}..{RTD_MAX} C and fresh PD. Got {s['laser_c']}, {s['pd_c']}")
    if (s["edge_status"] != "OK" or not 0 < .99*s["inputs"] <= s["pairs"] <= s["inputs"]
            or s["q"] is None or not nor15.separated(CFG, s["d_ns"])
            or nor15.race_health(row["photons"]) != "NOMINAL"):
        raise RuntimeError(f"Acquisition boundary at {s['sequence']}: {s}")
    lap = s["rise_ns"] + CFG["fall_weight"]*s["d_ns"] + CFG["b_ns"]
    if code == HOME and abs(lap - c["lap_ns"]) > 1e-5:
        raise RuntimeError("Local LAP differs from production")
    return dict(s, experimental_ns=lap, live_ns=c["lap_ns"], status=c["status"],
                raw_ns=row["photons"]["race"]["flight_ns"]["mean"],
                volts=row["laser_dac"]["commanded_dac_v"], distance_m=parked["distance_m"])


def results(means):
    temps = [m["laser_c"] for m in means]
    span = max(temps) - min(temps)
    print(f"RTD STEP MEANS {min(temps):.4f}..{max(temps):.4f} C  SPAN {span:.4f} C")
    if span > 0.2:
        print("THERMAL DRIFT: voltage response may include temperature effects.")
    if min(temps) < 32.8 or max(temps) > 33.2:
        print("OFF TARGET: results include step means outside 33 +/- 0.2 C.")
    base = (means[0]["experimental_ns"] + means[-1]["experimental_ns"])/2
    print("RETURN - START ps %+.1f" % (1000*(means[-1]["experimental_ns"]-means[0]["experimental_ns"])))
    print("  DAC V    DROP mV   LAP CHANGE ps   ps/mV DAC   RETURN-DOWN ps")
    for i in (1, 2, 3):
        a, b = means[i], means[-1-i]
        dv = 1000*(a["volts"]-means[0]["volts"])
        shift = 1000*((a["experimental_ns"]+b["experimental_ns"])/2-base)
        diff = "%+.1f" % (1000*(b["experimental_ns"]-a["experimental_ns"])) if i < 3 else "---"
        print(f"{a['volts']:7.5f} {-dv:10.3f} {shift:+15.1f} {shift/dv:+11.3f} {diff:>16}")
    print("Positive LAP CHANGE means reducing drive lengthened LAP. First row is nearest nominal.")


def run(call, tap, site, out, settle, seconds, preflight=False):
    report = sweep.idle_report(call)
    if call("SERVO_INFO")["enabled"]:
        raise RuntimeError("SERVO must be off")
    state = call("DAC_INFO")
    count = state["write_count"]
    check(state, HOME, count)
    first = report["latest_photons"] if preflight else tap.matched(state)
    start = observe(first, site, HOME, count)
    print(f"START RTD {start['laser_c']:.4f} C  PD {start['pd_c']:.4f} C")
    if preflight:
        print("PASS Peninsula, MANUAL 48496, laser, pairing and NOR15 closure. No writes.")
        return
    prev = sweep.identity(first)
    means, writer = [], None
    code = HOME
    print("Manual recovery if interrupted and still idle: pc photons set_dac code=48496", flush=True)
    try:
        for step, target in enumerate(CODES, 1):
            sweep.idle_report(call)
            check(call("DAC_INFO"), code, count)
            if target != code:
                code, count = target, count+1
                state = check(call("SET_DAC", {"code": str(code)}), code, count)
            print(f"STEP {step}/7  {state['commanded_dac_v']:.6f} V  code {code}", flush=True)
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
                s = observe(row, site, code, count)
                s.update(step=step, phase="settle" if i <= settle else "measure")
                if writer is None:
                    writer = csv.DictWriter(out, fieldnames=list(s))
                    writer.writeheader()
                writer.writerow(s)
                if i > settle:
                    rows.append(s)
            check(call("DAC_INFO"), code, count)
            keys = "volts laser_c pd_c high_mv low_mv rise_ns fall_ns experimental_ns".split()
            m = {k: fmean(r[k] for r in rows) for k in keys}
            temps = [r["laser_c"] for r in rows]
            delta = m["laser_c"] - (means[0]["laser_c"] if means else m["laser_c"])
            print(f"  RTD RANGE {min(temps):.4f}..{max(temps):.4f} C  FROM STEP 1 {delta:+.4f} C",
                  flush=True)
            means.append(m)
            print("  LASER %.3f PD %.3f HIGH %.2f LOW %.2f R %.6f F %.6f N15 %.6f ns" %
                  tuple(m[k] for k in keys[1:]),
                  "SD %.1f ps LOST %d" % (1000*stdev(r["experimental_ns"] for r in rows),
                                          sum(r["inputs"]-r["pairs"] for r in rows)), flush=True)
    finally:
        current = call("DAC_INFO")
        if current["commanded_code"] != HOME:
            sweep.idle_report(call)
            check(current, code, count)
            call("SET_DAC", {"code": str(HOME)})
            count += 1
        check(call("DAC_INFO"), HOME, count)
        print("VERIFIED MANUAL 48496", flush=True)
    results(means)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--run", action="store_true")
    mode.add_argument("--check", action="store_true")
    parser.add_argument("--settle", type=int, default=60)
    parser.add_argument("--seconds", type=int, default=120)
    args = parser.parse_args()
    if args.settle < 1 or args.seconds < 2:
        parser.error("settle >= 1 and seconds >= 2 required")
    print(f"Peninsula 375 mV, target 33 C, RTD limits {RTD_MIN}..{RTD_MAX} C", VOLTS,
          "%.1f min" % (7*(1+args.settle+args.seconds)/60))
    if not (args.run or args.check):
        print("PREVIEW ONLY. Use --run for actual DAC writes.")
        return
    with sweep.read_only() as db:
        [(site,)] = db.execute("SELECT payload FROM locations WHERE lower(location)='peninsula'").fetchall()
    if isinstance(site, str):
        site = json.loads(site)
    path = Path.home()/f"nor15_sweep_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}.csv"
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, sweep.terminate)
    with open("/tmp/zpnet-photons-laser-sweep.lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            if args.check:
                run(sweep.command, None, site, None, 0, 0, True)
                return
            sock.settimeout(8)
            sock.connect(TAP)
            sock.sendall(b'{"type":"set_topics","topics":["PHOTONS"]}\n')
            with sock.makefile("rb") as stream, path.open("x", newline="", buffering=1) as out:
                print("CSV", path, flush=True)
                run(sweep.command, sweep.Tap(stream), site, out, args.settle, args.seconds)


if __name__ == "__main__":
    main()
