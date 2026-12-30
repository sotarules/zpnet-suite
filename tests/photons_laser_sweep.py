"""Stationary NOR14-HIGH1 laser authority experiment (Pi DAC, local frozen LAP).

    zt photons_laser_sweep Peninsula3
    zt photons_laser_sweep Peninsula3 --run --pd-range 30 34
    zt photons_laser_sweep Peninsula3 --revision 13548 --run --pd-range 30 34

Stop the science campaign and let temperatures settle before running.
The saved revision is read once and never written. Production configuration
checks remain intact: a different DAC code/drive can make live LAP unavailable.
Only this experiment evaluates the unchanged coefficients across DAC settings.
"""
import argparse
from collections import Counter
from contextlib import contextmanager
import csv
from datetime import datetime, timezone
import fcntl
import json
import math
from pathlib import Path
import signal
import socket
from statistics import fmean, stdev
import sys
import time

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

VOLTS = (1.85, 1.75, 1.65, 1.55, 1.45, 1.35, 1.25, 1.15, 1.10)
PREDICTED = {"APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL"}
FIELDS = ("step", "direction", "phase", "sequence", "utc", "profile", "revision",
          "dac_code", "dac_v", "pd_c", "pi_c", "out_c", "rtd_c", "high_mv",
          "low_mv", "pairs", "input", "raw_ns", "delta_ns", "wf", "b_ns",
          "local_lap_ns", "source", "quality")


def command(name, args=None):
    from zpnet.processes.processes import send_command
    reply = send_command(machine="PI", subsystem="PHOTONS", command=name,
                         args=args, retries=1, timeout_s=5)
    if not reply.get("success"):
        raise RuntimeError(f"PHOTONS.{name}: {reply.get('message')}")
    return reply["payload"]


@contextmanager
def read_only():
    from zpnet.shared.db import open_db
    with open_db() as db:
        db.execute("SET TRANSACTION READ ONLY")
        yield db


def saved_model(profile, revision):
    from zpnet.processes.photons import nor14_calibration as cal
    model = cal.Store(read_only).load(profile, revision)
    if (model["schema"] != cal.POOLED_SCHEMA or model["sensor"] != "high1"
            or not model["reference"]):
        raise ValueError("a calibrated pooled HIGH1 revision is required")
    return model


def signature(state):
    return (state["state"], state["mode"], state["commanded_code"], state["write_count"])


def verified(state, code):
    if (state["state"] != "CONFIGURED" or state["commanded_code"] != code
            or state["readback_input_code"] != code):
        raise RuntimeError("DAC input register does not match requested setting")
    return state


def idle_report(call):
    report = call("REPORT")
    if report["lantern"]["active"] or report["lantern"]["closing_window_count"]:
        raise RuntimeError("Stop the LANTERN campaign and wait for its closing window")
    return report


def sensor(data):
    if (data and data.get("status") == "OK"
            and data.get("age_ms") is not None and 0 <= data["age_ms"] <= 3000):
        return data.get("raw_temperature_c")
    return None


def environment(row, bounds):
    env = row["environment"]
    pd = sensor(env.get("pd"))
    if pd is None or not bounds[0] <= pd <= bounds[1]:
        raise RuntimeError(f"BME PD {pd} outside measurement range {bounds} C or stale")
    return dict(pd_c=pd, pi_c=sensor(env.get("pi")), out_c=sensor(env.get("out")),
                rtd_c=sensor(row.get("rtd")))


class FrozenPredictor:
    """Test-only binding. Never change the saved revision or production admission."""
    def __init__(self, model, profile):
        from zpnet.processes.photons import nor14_calibration as cal, nor14_alpha, nor12r
        self.cal, self.alpha, self.nor12r = cal, nor14_alpha, nor12r
        self.model, self.profile = model, profile
        self.run = None

    def raw(self, row):
        return dict(row, nor12r=self.nor12r.raw_result(row),
                    nor14_alpha=self.alpha.preview(row["photons"], self.model["seed"]))

    def configuration(self, row):
        return self.cal.configuration(self.raw(row))

    def start(self, row):
        work = self.raw(row)
        actual = self.cal.configuration(work)
        saved = self.model["settings"]
        if any(actual[k] != v for k, v in saved.items() if k not in ("dac", "drive")):
            raise RuntimeError("Capture configuration differs from frozen profile")
        # In-memory copy only. This deliberate experimental DAC/drive exception
        # never reaches the service, archive, or stored calibration revision.
        local = dict(self.model, settings=actual)
        self.run = self.cal.Run("FROZEN", self.profile, local, work)
        # Match the median taper captured by a newly pinned campaign.
        self.run.endpoint_medians = {
            axis.coordinate: self.cal.nor14_grid.Surface.stored(part, local["seed"]).center()
            for axis, part in ((self.cal.Q, local), (self.cal.HIGH1, local["high1"]))
        }

    def sample(self, row):
        work = self.raw(row)
        edge = work["nor14_alpha"]
        self.run.decorate(work)
        c = work["nor14_calibration"]
        pd = row["photons"]["pd_out"]
        rl, fl = edge["rise_ns"], edge["fall_ns"]
        return dict(high_mv=pd.get("high1_mv"), low_mv=pd.get("low1_mv"),
                    pairs=edge["n"], input=edge["input"], raw_ns=work["nor12r"]["raw_ns"],
                    delta_ns=fl-rl if None not in (fl, rl) else None,
                    wf=c["fall_weight"], b_ns=c.get("b_ns"),
                    local_lap_ns=c["lap_ns"] if c["status"] in PREDICTED else None,
                    source=c["status"], quality=c.get("quality"))


class Tap:
    def __init__(self, stream):
        self.stream = stream

    def row(self, deadline):
        while time.monotonic() < deadline:
            line = self.stream.readline()
            if not line:
                raise ConnectionError("PHOTONS tap closed")
            msg = json.loads(line)
            if msg.get("type") == "publish" and msg["topic"] == "PHOTONS":
                return msg["payload"]
        raise TimeoutError("waiting for PHOTONS")

    def matched(self, state):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            row = self.row(deadline)
            got = row["laser_dac"]
            if got["write_count"] < state["write_count"]:
                continue
            if signature(got) != signature(state):
                raise RuntimeError("Unexpected DAC write or ownership change")
            if row.get("campaign") and not row["campaign"].get("final"):
                raise RuntimeError("A science campaign started during sweep")
            return row
        raise TimeoutError("no publication for verified DAC exposure")


def identity(row):
    p = row["photons"]
    return (row["sequence"], p["stats"]["update_count"], p["stats"]["reset_count"],
            p["stats"]["acquisition_id"], (p.get("recovery") or {}).get("generation"))


def consecutive(before, row):
    now = identity(row)
    if now != (before[0]+1, before[1]+1, *before[2:]):
        raise RuntimeError("PHOTONS sequence, acquisition or reset changed mid-step")
    return now


def avg(rows, key):
    values = [r[key] for r in rows if r[key] is not None]
    return fmean(values) if values else None


def complete_means(rows, seconds):
    # Rows include rejected seconds. Never pack gaps into a nominal minute.
    blocks = (rows[i:i+seconds] for i in range(0, len(rows), seconds))
    return [fmean(r["local_lap_ns"] for r in b) for b in blocks
            if len(b) == seconds and all(r["local_lap_ns"] is not None for r in b)]


def sd_ps(values):
    return 1000 * stdev(values) if len(values) >= 2 else None


def summary(rows, baseline):
    n = len(rows)
    laps = [r["local_lap_ns"] for r in rows if r["local_lap_ns"] is not None]
    minutes, tens = complete_means(rows, 60), complete_means(rows, 600)
    ni = sum(r["input"] or 0 for r in rows)
    pairs = sum(r["pairs"] or 0 for r in rows)
    return dict(n=n, used=len(laps), coverage=len(laps)/n, pairs=pairs, input=ni,
                yield_pct=100*pairs/ni if ni else 0.0, high=avg(rows,"high_mv"),
                low=avg(rows,"low_mv"), pd=avg(rows,"pd_c"), pi=avg(rows,"pi_c"),
                out=avg(rows,"out_c"), rtd=avg(rows,"rtd_c"),
                pd_span=max(r["pd_c"] for r in rows)-min(r["pd_c"] for r in rows),
                raw=avg(rows,"raw_ns"), lap=fmean(laps) if laps else None,
                bias=1000*(fmean(laps)-baseline) if laps else None, sd=sd_ps(laps),
                minutes=len(minutes), minute_sd=sd_ps(minutes), tens=len(tens),
                ten_mean=fmean(tens) if tens else None, ten_sd=sd_ps(tens),
                cross=sum(r["delta_ns"] is not None and abs(r["delta_ns"]) < 1
                          for r in rows),
                quality=Counter(r["quality"] or r["source"] for r in rows))


def show(v, digits=3):
    return "--" if v is None else f"{v:.{digits}f}"


def print_summary(v):
    print(f"  HIGH1 {show(v['high'])} LOW1 {show(v['low'])} mV  "
          f"BME PD {show(v['pd'])} C (span {show(v['pd_span'])})  "
          f"PI/OUT/RTD {show(v['pi'])}/{show(v['out'])}/{show(v['rtd'])} C", flush=True)
    print(f"  paired {v['pairs']}/{v['input']} ({v['yield_pct']:.3f}%)  "
          f"predicted {v['used']}/{v['n']}  crossover {v['cross']} s  {dict(v['quality'])}")
    print(f"  RAW {show(v['raw'],6)} LOCAL LAP {show(v['lap'],6)} ns  "
          f"bias {show(v['bias'],1)} ps  1s SD {show(v['sd'],1)} ps")
    print(f"  complete 60s blocks {v['minutes']} SD of means {show(v['minute_sd'],1)} ps  "
          f"complete 600s blocks {v['tens']} mean {show(v['ten_mean'],6)} ns "
          f"SD of means {show(v['ten_sd'],1)} ps", flush=True)


def run_step(call, tap, predictor, state, code, step, direction, args, writer):
    before = verified(call("DAC_INFO"), state["commanded_code"])
    if signature(before) != signature(state):
        raise RuntimeError("DAC changed before next step")
    idle_report(call)
    # No save or publish from this tool. DAC writes use the sole Pi owner.
    state = verified(call("SET_DAC", {"code": str(code)}), code)
    if state["mode"] != "MANUAL":
        raise RuntimeError("SET_DAC did not acquire manual ownership")
    print(f"STEP {step} {direction} code {code} {state['commanded_dac_v']:.6f} V", flush=True)
    first = tap.matched(state)  # first exposed fragment may straddle the write
    environment(first, args.pd_range)
    predictor.start(first)
    prev = identity(first)
    samples = []
    for i in range(args.settle + args.seconds):
        row = tap.matched(state)
        prev = consecutive(prev, row)
        env = environment(row, args.pd_range)
        phase = "settle" if i < args.settle else "measure"
        sample = dict(step=step, direction=direction, phase=phase, sequence=row["sequence"],
                      utc=row["published_at_utc"], profile=args.profile,
                      revision=predictor.model["revision"], dac_code=code,
                      dac_v=state["commanded_dac_v"], **env, **predictor.sample(row))
        writer.writerow(sample)
        if phase == "measure":
            samples.append(sample)
        if (i+1) % 60 == 0:
            print(f"  {i+1}/{args.settle+args.seconds}s HIGH1 {show(sample['high_mv'])} "
                  f"PD {show(sample['pd_c'])} pairs {sample['pairs']}/{sample['input']}", flush=True)
    if signature(verified(call("DAC_INFO"), code)) != signature(state):
        raise RuntimeError("DAC changed during step")
    v = summary(samples, predictor.model["reference"]["lap_ns"])
    print_summary(v)
    return state, v


def run_sweep(call, tap, predictor, codes, args, writer):
    idle_report(call)
    original = call("DAC_INFO")
    code = original["commanded_code"]
    verified(original, code)
    if original["mode"] == "SERVO":
        raise RuntimeError("SERVO owns the DAC. Stop it explicitly before a fixed-drive sweep.")
    servo = call("NOR12_INFO")
    if original["mode"] not in ("MANUAL", "NOR12") or servo["enabled"] != (original["mode"] == "NOR12"):
        raise RuntimeError("Unsupported initial DAC ownership")
    if servo["enabled"] and code != 45875:
        raise RuntimeError("NOR12_START restores 1.75 V; cannot restore this initial NOR12 setting")
    first = tap.matched(original)
    environment(first, args.pd_range)
    if predictor.configuration(first) != predictor.model["settings"]:
        raise RuntimeError("Initial physical capture must match frozen revision")
    predictor.start(first)
    if predictor.sample(first)["local_lap_ns"] is None:
        raise RuntimeError("Wait for usable paired LAP before starting sweep")
    if max(codes) > original["max_code"]:
        raise RuntimeError("Sweep exceeds device ceiling")
    print(f"Frozen local {args.profile} rev {predictor.model['revision']} "
          f"baseline {predictor.model['reference']['lap_ns']:.9f} ns; original code {code} "
          f"mode {original['mode']}.", flush=True)
    print(f"Emergency restore: pc photons set_dac code={code}"
          + (" ; pc photons nor12_start" if servo["enabled"] else ""), flush=True)
    state, good, count, attempted, incomplete = original, [], 0, False, False
    try:
        for target in codes:
            count += 1
            attempted = True
            state, v = run_step(call, tap, predictor, state, target, count, "DOWN", args, writer)
            if v["coverage"] < args.min_coverage or v["yield_pct"] < 99:
                print("Pair/coverage boundary reached; no lower voltage will be attempted.", flush=True)
                incomplete = True
                break
            good.append(target)
        if not args.one_way:
            # If the downward boundary failed, return through all good steps.
            # Otherwise the turnaround point has already been measured.
            reverse = good[::-1] if incomplete else good[-2::-1]
            for target in reverse:
                count += 1
                state, v = run_step(call, tap, predictor, state, target, count, "UP", args, writer)
                if v["coverage"] < args.min_coverage or v["yield_pct"] < 99:
                    print("Return sweep lost pair/coverage; stopping.", flush=True)
                    incomplete = True
                    break
    finally:
        if attempted:
            try:
                restored = verified(call("SET_DAC", {"code": str(code)}), code)
                if servo["enabled"]:
                    call("NOR12_START")
                    restored = verified(call("DAC_INFO"), code)
                if restored["mode"] != original["mode"]:
                    raise RuntimeError("Original DAC mode not restored")
                print(f"Restored DAC code {code}, mode {restored['mode']}", flush=True)
            except Exception as exc:
                raise RuntimeError(f"RESTORE FAILED. Use printed emergency restore commands: {exc}") from exc
    return 2 if incomplete else 0


def terminate(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile")
    parser.add_argument("--revision", type=int, help="explicit immutable revision (default latest at launch)")
    parser.add_argument("--volts", nargs="+", type=float, default=VOLTS, help="strictly descending DAC volts")
    parser.add_argument("--settle", type=int, default=120)
    parser.add_argument("--seconds", type=int, default=600, help="measurement seconds per step")
    parser.add_argument("--pd-range", nargs=2, type=float, metavar=("MIN_C","MAX_C"),
                        help="required measurement temperature bounds for --run")
    parser.add_argument("--min-coverage", type=float, default=.95)
    parser.add_argument("--one-way", action="store_true")
    parser.add_argument("--csv", type=Path, help="new output file (default timestamped CSV)")
    parser.add_argument("--run", action="store_true", help="explicitly authorize real DAC writes")
    args = parser.parse_args(argv)
    if (not all(math.isfinite(v) and 1.10 <= v <= 1.85 for v in args.volts)
            or any(a <= b for a,b in zip(args.volts,args.volts[1:]))
            or args.seconds < 1 or args.settle < 1 or not 0 < args.min_coverage <= 1
            or (args.revision is not None and args.revision < 1)
            or (args.run and (not args.pd_range or not all(map(math.isfinite,args.pd_range))
                              or args.pd_range[0] >= args.pd_range[1]))):
        parser.error("descending 1.10..1.85 V, positive durations/revision, valid coverage and --pd-range for --run required")
    steps = len(args.volts) if args.one_way else 2*len(args.volts)-1
    print(f"{'EXECUTE' if args.run else 'PREVIEW (no writes)'}: {args.volts}; "
          f"up to {steps} steps, {(args.settle+args.seconds+1)*steps/60:.1f} min", flush=True)
    if not args.run:
        return 0
    from zpnet.processes.photons.laser_dac import requested_code
    codes = [requested_code({"volts": v}) for v in args.volts]
    if len(set(codes)) != len(codes):
        parser.error("voltage points resolve to duplicate DAC codes")
    path = args.csv or Path(f"photons_laser_sweep_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}.csv")
    signal.signal(signal.SIGTERM, terminate)
    try:
        with open("/tmp/zpnet-photons-laser-sweep.lock", "a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            model = saved_model(args.profile, args.revision)
            predictor = FrozenPredictor(model, args.profile)
            with path.open("x", newline="", buffering=1) as out:
                writer = csv.DictWriter(out, fieldnames=FIELDS)
                writer.writeheader()
                print(f"Per-second experimental receipts: {path}", flush=True)
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
                    sock.settimeout(8)
                    sock.connect("/tmp/zpnet_pubsub_tap.sock")
                    sock.sendall(b'{"type":"set_topics","topics":["PHOTONS"]}\n')
                    with sock.makefile("rb") as stream:
                        return run_sweep(command, Tap(stream), predictor, codes, args, writer)
    except KeyboardInterrupt:
        print("Sweep interrupted. See DAC restoration receipt above.", file=sys.stderr)
        return 130
    except (OSError, RuntimeError, ValueError, KeyError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
