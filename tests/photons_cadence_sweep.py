"""Peninsula paired-edge cadence sweep at 341 mV. Preview unless --run."""
import argparse, cmath, csv, fcntl, json, signal, socket, sys, time
from datetime import datetime, timezone
from pathlib import Path
from statistics import fmean, stdev

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import photons_laser_sweep as sw
from coyote375_watch import TAP, sample
from zpnet.processes.photons import nor14_alpha as edge, nor14_site

RATES = (1000, 997, 950, 900, 800, 1000)
HOME = RATES[0]
REQ, APP = "requested_laps_per_second", "applied_laps_per_second"


def laps(rate=None):
    from zpnet.processes.processes import send_command
    reply = send_command(machine="TEENSY", subsystem="PHOTONS", command="LAPS",
                         args={} if rate is None else {"laps": rate}, retries=1, timeout_s=5)
    p = reply.get("payload") or {}
    if not reply["success"] or p.get("status") not in ("laps_report", "laps_pending", "laps_configured"):
        raise RuntimeError(reply)
    if rate is not None and p[REQ] != rate:
        raise RuntimeError(p)
    return p


def verify(rate):
    p = laps()
    if not p["laser_cadence_running"] or (p[REQ], p[APP]) != (rate, rate):
        raise RuntimeError(p)
    return p


def observe(row, site, hz):
    ph = row["photons"]
    if nor14_site.evidence(row, site)["reason"] != "PARKED":
        raise RuntimeError("Not parked at Peninsula")
    if row["nor12r"]["model"] == "NOR15" or row["nor14_calibration"].get("mode") == "NOR15":
        raise RuntimeError("Stop NOR15 first")
    race = ph["race"]
    if race[REQ] != hz or ph["stats"]["acquisition_id"] != edge.QFI4_ACQUISITION_ID:
        raise RuntimeError("Acquisition changed")
    s = sample(dict(row, nor14_alpha=edge.preview(ph)), 48496, 341, hz)
    if s["edge_status"] != "OK" or not s["pairs"]:
        raise RuntimeError(f"Unusable paired second {s}")
    s.update({k: ph["nor14"][k] for k in edge.QFI_LOSSES})
    return dict(s, applied_hz=race[APP], interval_ns=race["cadence_ns"],
                ticks=race["cadence_ticks_this_fragment"])


def spectrum(y):
    n = len(y)
    t = [i-(n-1)/2 for i in range(n)]
    mean = fmean(y)
    slope = sum(a*(b-mean) for a,b in zip(t,y))/sum(a*a for a in t)
    z = [b-mean-slope*a for a,b in zip(t,y)]
    def amplitude(k):
        return 2*abs(sum(v*cmath.exp(-2j*cmath.pi*k*i/n) for i,v in enumerate(z)))/n
    amp, k = max((amplitude(k), k) for k in range(1, n//2))
    return n/k, amp, amplitude(n/6)


def report(rows):
    def total(k):
        return sum(r[k] for r in rows)
    print(f"  attempts/s {total('attempts')/len(rows):.2f}  pairs {total('pairs')}/{total('inputs')}"
          f"  missed {total('missed')}  early {total('early')}")
    for key in ("rise_ns", "fall_ns"):
        y = [r[key] for r in rows]
        period, amp, six = spectrum(y)
        print(f"  {key} mean {fmean(y):.4f} ns SD {1000*stdev(y):.1f} ps"
              f"  peak {period:.3f} s {amp:.4f} ns  A6 {six:.4f} ns", flush=True)


def run(tap, state, site, out):
    last = HOME
    writer = None
    try:
        for step, hz in enumerate(RATES, 1):
            sw.idle_report(sw.command)
            verify(last)
            if hz != last:
                last = hz
                laps(hz)
            print(f"STEP {step}/6  {hz} Hz", flush=True)
            for _ in range(10):
                row = tap.matched(state)
                race = row["photons"]["race"]
                if race[REQ] == race[APP] == hz:
                    break
            else:
                raise RuntimeError("Rate did not settle")
            prev = sw.identity(row)
            rows = []
            for i in range(123):
                row = tap.matched(state)
                prev = sw.consecutive(prev, row)
                s = dict(step=step, requested_hz=hz, phase="settle" if i < 3 else "measure",
                         **observe(row, site, hz))
                if writer is None:
                    writer = csv.DictWriter(out, fieldnames=list(s))
                    writer.writeheader()
                writer.writerow(s)
                if i >= 3:
                    rows.append(s)
            report(rows)
    finally:
        p = laps()
        if p[REQ] not in (last, HOME):
            raise RuntimeError("External cadence change, check tc photons laps")
        if p[REQ] != HOME:
            sw.idle_report(sw.command)
            laps(HOME)
        for _ in range(10):
            if laps()[APP] == HOME:
                break
            time.sleep(.5)
        verify(HOME)
        print("VERIFIED 1000 Hz")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    for name in ("check", "run", "self-test"):
        mode.add_argument("--"+name, action="store_true")
    args = parser.parse_args()
    if args.self_test:
        for k in (20, 36):
            y = [5100+3*cmath.sin(2*cmath.pi*k*i/120).real for i in range(120)]
            period, amp, six = spectrum(y)
            assert period == 120/k and abs(amp-3) < .02
            assert abs(six-(3 if k == 20 else 0)) < .02
        print("PASS spectral peaks and six-second amplitude")
        return
    print("Peninsula 341 mV MANUAL 48496", RATES, "3 s settle + 120 s per step")
    if not (args.check or args.run):
        print("PREVIEW ONLY")
        return
    with open("/tmp/zpnet-photons-laser-sweep.lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with sw.read_only() as db:
            [(site,)] = db.execute("SELECT payload FROM locations WHERE lower(location)='peninsula'").fetchall()
        if isinstance(site, str):
            site = json.loads(site)
        p = verify(HOME)
        if p["min_laps_per_second"] > min(RATES) or p["max_laps_per_second"] < HOME:
            raise RuntimeError(p)
        if sw.command("SERVO_INFO")["enabled"]:
            raise RuntimeError("Stop servo first")
        state = sw.verified(sw.command("DAC_INFO"), 48496)
        row = sw.idle_report(sw.command)["latest_photons"]
        s = observe(row, site, HOME)
        if sw.signature(state) != sw.signature(row["laser_dac"]) or state["threshold_mv"] != 341:
            raise RuntimeError("Wait for stable drive")
        print("PASS preflight", s["sequence"], "RTD", s["laser_c"], "PD", s["pd_c"])
        if args.check:
            return
        for sig in (signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, sw.terminate)
        path = Path.home()/f"cadence_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}.csv"
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(8)
            sock.connect(TAP)
            sock.sendall(b'{"type":"set_topics","topics":["PHOTONS"]}\n')
            with sock.makefile("rb") as stream, path.open("x", buffering=1, newline="") as out:
                print("CSV", path, flush=True)
                run(sw.Tap(stream), state, site, out)


if __name__ == "__main__":
    main()
