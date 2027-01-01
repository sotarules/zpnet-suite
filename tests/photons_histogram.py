"""PHOTONS population histogram versus laser DAC drive, optionally before and after selection."""
import argparse
from collections import Counter
import fcntl
from pathlib import Path
import signal
import socket
from statistics import fmean
import sys
import time

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

STEPS = range(1800, 1099, -50)
BUCKETS = tuple(range(3020, 3102, 2))
SETTLE = 5


def bucket_counts(p, *, kept=False):
    """Map fragment-relative one-cycle bins into fixed two-cycle buckets."""
    source = "input_histogram" if kept else "before"
    origin = p[source + "_origin_cycles"]
    h = Counter(UF=p[source + "_underflow"], OF=p[source + "_overflow"])
    for key, count in p["input_bins" if kept else "before_bins"].items():
        cycle = origin + int(key[1:])
        bucket = cycle - cycle % 2
        h[bucket if bucket in BUCKETS else
          "BELOW" if bucket < BUCKETS[0] else "ABOVE"] += count
    field = "retained_count" if kept else "before_count"
    if sum(h.values()) != p["latest"][field]:
        raise RuntimeError(f"{source} histogram count differs from {field}")
    return h


def teensy(name, args=None):
    from zpnet.processes.processes import send_command
    r = send_command(machine="TEENSY", subsystem="PHOTONS", command=name,
                     args=args, retries=1)
    if not r["success"]:
        raise RuntimeError(f"PHOTONS.{name}: {r['message']}")
    return r["payload"]


def pulse_width(tc, ns):
    p = tc("PULSE_WIDTH", {"ns": str(ns)})
    deadline = time.monotonic() + 8
    while p["requested_ns"] == ns:
        if p["applied_ns"] == ns:
            return
        if time.monotonic() >= deadline:
            break
        time.sleep(.1)
        p = tc("PULSE_WIDTH")
    raise RuntimeError(f"Pulse width {ns} ns not applied: {p}")


def cadence(tc, hz):
    p = tc("LAPS", {"laps": str(hz)})
    deadline = time.monotonic() + 8
    while p["requested_laps_per_second"] == hz:
        if p["applied_laps_per_second"] == hz:
            return
        if time.monotonic() >= deadline:
            break
        time.sleep(.1)
        p = tc("LAPS")
    raise RuntimeError(f"Cadence {hz} Hz not applied: {p}")


def preflight(pc, tc):
    rpt = pc("REPORT")["lantern"]
    if rpt["active"] or rpt["closing_window_count"]:
        raise RuntimeError("Stop LANTERN and wait for closing windows")
    if pc("SERVO_INFO")["enabled"]:
        raise RuntimeError("Disable the servo")
    if tc("SCOPE")["status"] == "RUNNING":
        raise RuntimeError("Stop the scope")
    d = pc("DAC_INFO")
    if (d["mode"], d["threshold_mv"], d["state"], d["readback_input_code"]) != (
            "MANUAL", 341, "CONFIGURED", d["commanded_code"]):
        raise RuntimeError("Expected verified MANUAL drive at 341 mV")
    return d


def run(pc, tc, tap, args):
    import photons_laser_sweep as sweep
    from zpnet.processes.photons.laser_dac import requested_code

    original = preflight(pc, tc)
    home = original["commanded_code"]
    p = tc("PULSE_WIDTH")
    old_ns = p["requested_ns"]
    if old_ns != p["applied_ns"]:
        raise RuntimeError("Existing pulse-width change is pending")
    if not p["min_ns"] <= args.pulse_ns <= p["max_ns"]:
        raise ValueError(f"Pulse width must be {p['min_ns']}..{p['max_ns']} ns")
    old_hz = None
    if args.hz is not None:
        rate = tc("LAPS")
        old_hz = rate["applied_laps_per_second"]
        if old_hz != rate["requested_laps_per_second"]:
            raise RuntimeError("Existing cadence change is pending")
        if not rate["min_laps_per_second"] <= args.hz <= rate["max_laps_per_second"]:
            raise ValueError("Requested cadence outside firmware limits")
    if args.both and tc("REPORT_CORE")["selection"] != "DRACONIAN_V5":
        raise RuntimeError("--both requires DRACONIAN V firmware")
    columns = ("UF", "BELOW", *BUCKETS, "ABOVE", "OF")
    mode = "BEFORE / KEPT" if args.both else "BEFORE"
    hz = f"  {args.hz} Hz" if args.hz is not None else ""
    print(f"MOD pulse {args.pulse_ns} ns{hz}  threshold 341 mV  {mode}  "
          f"{args.seconds}s/level  settle {args.settle}s", flush=True)
    restore = f"; tc photons laps laps={old_hz}" if old_hz is not None else ""
    print(f"Restore: pc photons set_dac code={home}; tc photons pulse_width ns={old_ns}{restore}", flush=True)
    print(f"{'DAC':>5} {'SEC':>5} {'RTD':>7} {'PD':>7} {'HIGH1':>7} {'LOW1':>7}"
          + ("    CUT" if args.both else "") + f" {'RACES':>7}"
          + "".join(f" {c:>6}" for c in columns), flush=True)
    try:
        if old_hz is not None:
            cadence(tc, args.hz)
        pulse_width(tc, args.pulse_ns)
        for mv in STEPS:
            preflight(pc, tc)
            code = requested_code({"volts": mv / 1000})
            d = sweep.verified(pc("SET_DAC", {"code": str(code)}), code)
            # The first matched publication can straddle the DAC write.
            row = tap.matched(d)
            # A short settling interval also excludes the pulse-width transition.
            for _ in range(args.settle):
                row = tap.matched(d)
            prev = sweep.identity(row)
            h = Counter()
            kept = Counter()
            values = []
            for _ in range(args.seconds):
                row = tap.matched(d)
                prev = sweep.consecutive(prev, row)
                ph = row["photons"]
                race = ph["race"]
                if args.hz is not None and race["applied_laps_per_second"] != args.hz:
                    raise RuntimeError("Cadence changed during measurement")
                if (race["pulse_ns"], race["pulse_ns_at_fragment_start"]) != (
                        args.pulse_ns, args.pulse_ns):
                    raise RuntimeError("Pulse width changed during measurement")
                p = tc("REPORT_CORE")
                if p["latest"]["sequence"] != ph["core"]["sequence"]:
                    continue  # The live command crossed a fragment boundary.
                h.update(bucket_counts(p))
                if args.both:
                    # Same fragment, same sample set. Firmware already applied the cut.
                    kept.update(bucket_counts(p, kept=True))
                pd = ph["pd_out"]
                values.append((sweep.sensor(row["rtd"]),
                               sweep.sensor(row["environment"]["pd"]),
                               pd.get("high1_mv"), pd.get("low1_mv")))
            if not values:
                raise RuntimeError("No matching BEFORE fragments collected")
            def mean(i):
                nums = [v[i] for v in values if v[i] is not None]
                return sweep.show(fmean(nums) if nums else None, 2)
            prefix = (f"{mv/1000:5.3f} {len(values):2}/{args.seconds:<2}"
                      + "".join(f" {mean(i):>7}" for i in range(4)))
            rows = ((" BEFORE", h), ("   KEPT", kept)) if args.both else (("", h),)
            for label, counts in rows:
                print(prefix + label + f" {sum(counts.values()):7}"
                      + "".join(f" {counts[c]:6}" for c in columns), flush=True)
    finally:
        # Attempt all restorations even if one fails.
        try:
            sweep.verified(pc("SET_DAC", {"code": str(home)}), home)
        finally:
            try:
                pulse_width(tc, old_ns)
            finally:
                if old_hz is not None:
                    cadence(tc, old_hz)
        rate_note = f" and cadence {old_hz} Hz" if old_hz is not None else ""
        print(f"Restored DAC {home} and MOD pulse {old_ns} ns{rate_note}.", flush=True)


def self_test():
    p = dict(before_origin_cycles=3019, before_underflow=2, before_overflow=3,
             before_bins={"b00": 5, "b01": 7, "b02": 11, "b03": 13,
                          "b82": 17, "b83": 19}, latest={"before_count": 77})
    h = bucket_counts(p)
    assert h == Counter({"UF": 2, "OF": 3, "BELOW": 5, "ABOVE": 19,
                         3020: 18, 3022: 13, 3100: 17})
    p.update(input_histogram_origin_cycles=3019, input_histogram_underflow=0,
             input_histogram_overflow=0, input_bins={"b01": 0, "b02": 11, "b03": 13})
    p["latest"]["retained_count"] = 24
    kept = bucket_counts(p, kept=True)
    assert kept[3020] == 11 and kept[3022] == 13 and bucket_counts(p) == h
    p.update(input_bins={}, latest={"retained_count": 0, "before_count": 77})
    assert sum(bucket_counts(p, kept=True).values()) == 0
    # Changing relative origins must not move an absolute histogram population.
    assert bucket_counts(dict(p, before_origin_cycles=3020,
                              before_bins={"b00": 18}, before_underflow=0,
                              before_overflow=0, latest={"before_count": 18}))[3020] == 18
    print("photons_histogram self-test passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pulse-ns", type=int, default=4000)
    parser.add_argument("--hz", type=int, help="Temporary launch rate in Hz, restored on exit")
    parser.add_argument("--both", action="store_true", help="Print matched BEFORE and KEPT rows")
    parser.add_argument("--seconds", type=int, default=30)
    parser.add_argument("--settle", type=int, default=SETTLE)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if args.seconds <= 0 or args.settle < 1:
        parser.error("--seconds and --settle must be positive")
    import photons_laser_sweep as sweep
    from coyote375_watch import TAP
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, sweep.terminate)
    with open("/tmp/zpnet-photons-laser-sweep.lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(8)
            sock.connect(TAP)
            sock.sendall(b'{"type":"set_topics","topics":["PHOTONS"]}\n')
            with sock.makefile("rb") as stream:
                run(sweep.command, teensy, sweep.Tap(stream), args)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Sweep stopped.")
        sys.exit(130)
