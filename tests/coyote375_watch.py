"""Read-only PHOTONS watch at 375 mV with a fixed manual DAC voltage.

    zt coyote375_watch --self-test
    zt coyote375_watch 10
    zt coyote375_watch 20 --volts 1.85

Save one CSV row per second and print one summary per complete minute.
Each second must pair at least 99% of its inputs. Seconds have equal weight.
The 0.33 blend and Coyote1 reference are diagnostic only.
"""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import socket
from statistics import fmean, stdev
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons.laser_dac import requested_code

BASELINE = 5143.858576343927
TAP = "/tmp/zpnet_pubsub_tap.sock"


def temp(sensor):
    if sensor and sensor["status"] == "OK" and sensor.get("age_ms") is not None and 0 <= sensor["age_ms"] <= 3000:
        return sensor["raw_temperature_c"]


def sample(row, code, expected_mv=375, expected_hz=1000):
    dac, ph, edge = row["laser_dac"], row["photons"], row["nor14_alpha"]
    threshold = dac["threshold_mv"]
    if (dac["mode"], dac["state"], dac["commanded_code"], dac["readback_input_code"], threshold) != (
            "MANUAL", "CONFIGURED", code, code, expected_mv):
        raise ValueError(f"Expected MANUAL code/readback {code} at {expected_mv} mV, got {dac['mode']} "
                         f"{dac['commanded_code']}/{dac['readback_input_code']} at {threshold} mV.")
    race, pd = ph["race"], ph["pd_out"]
    if (race["pulse_ns"], race["applied_laps_per_second"], pd["high_delay_target_ns"]) != (4000, expected_hz, 4700):
        raise ValueError(f"Expected 4000 ns pulse, {expected_hz} Hz, 4700 ns HIGH1 request.")
    high, low = pd.get("high1_mv"), pd.get("low1_mv")
    q = (threshold-low)/(high-low) if None not in (high, low) and low < threshold < high else None
    r, f = edge["rise_ns"], edge["fall_ns"]
    d = f-r if None not in (r, f) else None
    return dict(sequence=row["sequence"], utc=row["published_at_utc"],
                threshold_mv=threshold, dac_code=dac["commanded_code"], writes=dac["write_count"],
                laser_c=temp(row.get("rtd")), pd_c=temp((row.get("environment") or {}).get("pd")),
                high_mv=high, low_mv=low, q=q,
                pairs=edge["n"], inputs=edge["input"], edge_status=edge["status"],
                attempts=race.get("attempts_this_fragment"), missed=race.get("missed_this_fragment"),
                early=race.get("spurious_early_this_fragment"), rise_ns=r, fall_ns=f, d_ns=d,
                blend33_ns=r+0.33*d if d is not None else None)


def summary(i, block):
    def mean(key):
        values = [s[key] for s in block]
        return None if None in values else fmean(values)

    def fmt(x, places=3):
        return "--" if x is None else f"{x:.{places}f}"

    sums = [sum(s[k] or 0 for s in block) for k in ("pairs", "inputs")]
    counts = f"{sums[0]}/{sums[1]}"
    line = (f"{i:3} {block[0]['sequence']}-{block[-1]['sequence']} "
            f"{fmt(mean('laser_c'),2):>6} {fmt(mean('pd_c'),2):>6} "
            f"{fmt(mean('high_mv'),2):>7} {fmt(mean('low_mv'),2):>7} {fmt(mean('q'),4):>6}")
    if any(s["edge_status"] != "OK" or not s["pairs"]
           or not .99 * s["inputs"] <= s["pairs"] <= s["inputs"] for s in block):
        return f"{line} INCOMPLETE PAIRS  {counts}  (see CSV)"
    if sums[0] < sums[1]:
        counts += f"  LOST {sums[1] - sums[0]}"
    for key in ("rise_ns", "fall_ns", "blend33_ns"):
        line += f" {mean(key):9.3f} {1000*stdev(s[key] for s in block):6.0f}"
    d = mean("d_ns")
    wf = (BASELINE-mean("rise_ns"))/d if abs(d) >= 1 else None
    fit = "CROSS" if wf is None else ("IN" if 0 <= wf <= 1 else "OUT")
    cross = sum(abs(s["d_ns"]) < 1 for s in block)
    return f"{line} {d:8.3f} {cross:3} {fmt(wf):>7} {fit:5} {counts}"


def capture(stream, out, minutes, code):
    last = None
    block = []
    count = 0
    for line in stream:
        msg = json.loads(line)
        if msg.get("type") != "publish" or msg["topic"] != "PHOTONS":
            continue
        row = msg["payload"]
        s = sample(row, code)
        ph = row["photons"]
        stats = ph["stats"]
        current = (s["sequence"], stats["update_count"], s["writes"], stats["reset_count"],
                   stats["acquisition_id"], (ph.get("recovery") or {}).get("generation"))
        if last is None:
            writer = csv.DictWriter(out, fieldnames=list(s))
            writer.writeheader()
        elif current != (last[0]+1, last[1]+1, *last[2:]):
            raise ValueError(f"Gap, DAC write, reset or acquisition change between {last} and {current}.")
        writer.writerow(s)
        last = current
        block.append(s)
        if len(block) == 60:
            count += 1
            print(summary(count, block), flush=True)
            block.clear()
            if count == minutes:
                return
    raise ConnectionError("Tap disconnected before completion.")


def self_test():
    from io import StringIO
    from contextlib import redirect_stdout

    ph = dict(stats=dict(reset_count=0, acquisition_id=1363560756),
              race=dict(pulse_ns=4000, applied_laps_per_second=1000),
              pd_out=dict(high1_mv=450, low1_mv=300, high_delay_target_ns=4700))
    row = dict(published_at_utc="TEST", photons=ph,
               laser_dac=dict(mode="MANUAL", state="CONFIGURED", threshold_mv=375,
                              commanded_code=45875, readback_input_code=45875, write_count=1),
               nor14_alpha=dict(n=850, input=850, status="OK", rise_ns=5142, fall_ns=5132))
    lines = []
    for seq in range(60):
        ph["stats"]["update_count"] = seq
        lines.append(json.dumps(dict(type="publish", topic="PHOTONS", payload=dict(row, sequence=seq))))
    out, report = StringIO(), StringIO()
    code = requested_code({"volts": 1.75})
    with redirect_stdout(report):
        capture(lines, out, 1, code)
    out.seek(0)
    rows = list(csv.DictReader(out))
    assert len(rows) == 60 and rows[-1]["q"] == "0.5" and float(rows[-1]["blend33_ns"]) == 5138.7
    assert "OUT" in report.getvalue() and "51000/51000" in report.getvalue()
    code = requested_code({"volts": 1.85})
    row["laser_dac"].update(commanded_code=48496, readback_input_code=48496)
    block = [sample(dict(row, sequence=i), code) for i in range(60)]
    block[0]["pairs"] = 849
    result = summary(1, block)
    assert "OUT" in result and "50999/51000  LOST 1" in result
    block[0].update(pairs=792, inputs=800)
    assert "OUT" in summary(1, block)
    block[0]["pairs"] = 791
    assert "INCOMPLETE PAIRS" in summary(1, block)
    print("PASS: 1.75/1.85 V, q, paired blend, Coyote1 reference, CSV and 99% pair threshold")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("minutes", type=int, nargs="?", default=10, help="capture duration (default 10)")
    parser.add_argument("--volts", type=float, default=1.75,
                        help="expected manual DAC voltage (default 1.75 V). Never writes the DAC")
    parser.add_argument("--self-test", action="store_true", help="run offline without opening the tap or writing files")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    if args.minutes < 1:
        parser.error("minutes must be positive")
    code = requested_code({"volts": args.volts})
    print(f"Expecting MANUAL DAC {args.volts:g} V (code {code}), comparator 375 mV.")
    path = Path(datetime.now(timezone.utc).strftime("coyote375_%Y%m%dT%H%M%SZ.csv"))
    print("SD is across one-second means. BLEND is R + 0.33*(F-R).")
    print("X counts seconds with |F-R| < 1 ns. FIT tests whether the minute can reach Coyote1 at 0 <= wF <= 1.")
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(15)
        sock.connect(TAP)
        sock.sendall(b'{"type":"set_topics","topics":["PHOTONS"]}\n')
        with sock.makefile("rb") as stream, path.open("x", newline="", buffering=1) as out:
            print("CSV", path.absolute())
            print("MIN SEQUENCE        LASER     PD    HIGH     LOW      q      R ns  SD ps      F ns  SD ps"
                  "  BLEND ns  SD ps     D ns   X  REF wF FIT   PAIRS/IN", flush=True)
            capture(stream, out, args.minutes, code)
    print("COMPLETE", path.absolute())


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError) as exc:
        raise SystemExit(f"CAPTURE STOPPED. {exc}") from exc
