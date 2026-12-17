"""NOR13 read-only optical calibration extract; no fitting, writes or DAC access.

    zt photons_nor13 NOR12R-4 --fast --block 300
    zt photons_nor13 NOR12R-4 --fast --split-limits
    zt photons_nor13 NOR13-1 --fast
    zt photons_nor13 NOR13B-1 --fast --block 60

CSV to stdout, metadata/comment lines start with '#'. Progress goes to stderr.
Use --block 1 with inclusive --from-id and --through-id for exact chronology.
The shared reader scans the named campaign even for a selected output range.
"""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass
from datetime import datetime, timezone
from hashlib import sha256
from math import cos, hypot, radians, sqrt
from pathlib import Path
from statistics import fmean, median, stdev
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
import photons_voltage_witness as witness
from zpnet.shared.report_db import add_read_arguments, campaign_rows, validate_read_arguments

LOW, HIGH = "LIMIT LOW", "LIMIT HIGH"
STATES = (LOW, HIGH, "LOCKED", "TRACKING", "SETTLING", "FIXED")
PART_SIZE = 64
LSB = 2.5 / 65536
# Supply the existing independent witness with both the firmware evidence and
# the Pi residual. Don't use Pi-adjusted LAP as a response or 'next' as input.
PROJECTION = """
    SELECT id, schema #>> '{}' AS report_schema, campaign, sequence,
           published_at_utc, normalization, measurement, nor12, nor12r,
           laser_dac -> 'commanded_code' AS code,
           laser_dac ->> 'observation_at_utc' AS receipt,
           gnss -> 'altitude_m' AS alt, gnss -> 'latitude_deg' AS lat,
           gnss -> 'longitude_deg' AS lon, gnss #> '{announcement,source_fresh}' AS fresh,
           gnss #>> '{integrity,pos_mode}' AS pos_mode,
           environment #> '{out,pressure_hpa}' AS pressure,
           jsonb_build_object(
               'snapshot_ok', photons -> 'snapshot_ok',
               'fragment_elapsed_ms', photons -> 'fragment_elapsed_ms',
               'core', photons -> 'core',
               'pd_out', photons -> 'pd_out',
               'voltage_normalization', photons -> 'voltage_normalization',
               'race', jsonb_build_object('flight_ns', photons #> '{race,flight_ns}'),
               'stats', jsonb_build_object(
                   'acquisition_id', photons #> '{stats,acquisition_id}',
                   'reset_count', photons #> '{stats,reset_count}',
                   'update_count', photons #> '{stats,update_count}',
                   'lap_buckets', photons #> '{stats,lap_buckets}')
           ) AS photons
"""


@dataclass(frozen=True)
class Point:
    id: int
    time: float
    reset: int
    seq: int
    update: int
    mode: str
    pi_model: str | None
    status: str
    code: int
    next_code: int
    step: bool | None
    races: int
    m2: float
    raw: float
    adj: float | None
    lo1: float
    hi1: float
    lo5: float
    hi5: float
    err: float
    sensors: tuple
    position: tuple | None


def context(row):
    # These are the Pi's time-aligned witnesses, not rolling display buckets.
    sensors = (row["measurement"].get("thermal") or {}).get("sensors", {})

    def temperature(name):
        s = sensors.get(name) or {}
        age = s.get("age_ms")
        if (s.get("status") == "OK" and not s.get("stale")
                and age is not None and 0 <= age <= 3000):
            return witness.finite(s["raw_temperature_c"], name)

    temps = tuple(map(temperature, ("pd", "rtd", "out", "pi")))
    pressure = None
    if temps[2] is not None and row["pressure"] is not None:
        pressure = witness.finite(row["pressure"], "OUT hPa")
    pos = None
    keys = ("lat", "lon", "alt")
    if (row["fresh"] is True and row["pos_mode"] == "NAV"
            and all(row[k] is not None for k in keys)):
        pos = tuple(witness.finite(row[k], k) for k in keys)
    return temps + (pressure,), pos


def low1(pd):
    n, total, squares = (pd[k] for k in ("low_sample_count", "low_sum_counts",
                                         "low_sum_squares_counts"))
    if (pd["low_acquisition"] != "PRELAUNCH_MEDIAN3_V1"
            or any(type(v) is not int for v in (n, total, squares)) or n <= 0
            or not 0 <= total <= 4095*n or not total*total <= n*squares <= n*4095*total):
        raise ValueError("inconsistent LOW1 ADC moments")
    mv = total * witness.ADC_SCALE_MV / n
    witness.expect_close(pd["low1_mv"], mv, "LOW1")
    return mv


def point(row):
    """Return a witnessed observation or a reason for a break. Never impute ERR."""
    d = row["nor12"]
    if (row["nor12r"] or {}).get("schema") == witness.RAW_SCHEMA:
        return "R500: HIGH1 is witness only"
    # Check B even on a hold: those seconds must have no Pi LAP.
    is_b = (row["nor12r"] or {}).get("schema") == witness.NOR13B_SCHEMA
    if is_b:
        o = witness.parse_row(int(row["id"]), row["campaign"], row)
    if not d:
        return "no decision"
    if not d["enabled"] or d["status"] not in STATES:
        return d["status"] + (": " + d["reason"] if d.get("reason") else "")
    if d["samples"] != 5 or d["error_mv"] is None:
        return d["status"] + " without ERR5"
    ph = row["photons"]
    if not ph["snapshot_ok"]:
        return "bad snapshot"
    if row["code"] is None or not row["receipt"]:
        return "missing DAC receipt"
    if not is_b:
        o = witness.parse_row(int(row["id"]), row["campaign"], row)
    if o is None:
        return "no measured LAP"
    if is_b and o.nor12r["lap_ns"] is None:
        return "no NOR13-B LAP"
    if (o.model != witness.NOR11_MODEL or o.adjustment_ns != 0
            or o.servo_mode not in ("rolling", "settled")
            or d["schema"] != "PI_PHOTONS_NOR12_V1" or d["threshold_mv"] != 270):
        raise ValueError("expected NOR12 on RAW at 270 mV")
    lo, hi = d["low5_mv"], d["high5_mv"]
    if not 0 <= lo < 270 < hi <= 3300:
        raise ValueError("LOW5/HIGH5 do not bracket 270 mV")
    mid = (lo + hi) / 2
    err = witness.finite(d["error_mv"], "ERR5")
    witness.expect_close(d["midpoint_mv"], mid, "MID5")
    witness.expect_close(err, 270 - mid, "ERR5")
    witness.expect_close(d["target_high5_mv"], 540 - lo, "HIGH5 target")
    status = d["status"]
    code, nxt = row["code"], d["next_code"]
    witness.expect_close(d["delta_v"], (nxt - code) * LSB, "command step")
    if status in ("FIXED", "LOCKED", LOW, HIGH) and nxt != code:
        raise ValueError("unexpected write at held code")
    if (status == LOW and err >= 0) or (status == HIGH and err <= 0):
        raise ValueError("limit direction disagrees with ERR5")
    stamp = datetime.fromisoformat(row["receipt"].replace("Z", "+00:00"))
    if stamp.tzinfo is None:
        raise ValueError("missing DAC receipt timezone")
    pd = ph["pd_out"]
    # FIXED still has mode=rolling. Split it from feedback even within one epoch.
    mode = "fixed" if status == "FIXED" else o.servo_mode
    return Point(o.id, stamp.timestamp(), o.reset, o.sequence, ph["stats"]["update_count"],
                 mode, o.pi_model, status, code, nxt, d.get("step_in_window"), o.races,
                 witness.finite(row["measurement"]["raw_flight_ns"]["m2"], "RAW M2"),
                 o.raw_ns, o.nor12r["adjustment_ns"] if o.nor12r is not None else None,
                 low1(pd), pd["high_sum_counts"] * witness.ADC_SCALE_MV / o.adc_n,
                 lo, hi, err, *context(row))


def contiguous(p, q):
    # campaign_detail IDs interleave with other producers. Never use id+1.
    return (p.reset == q.reset and p.seq+1 == q.seq and p.update+1 == q.update
            and .5 <= q.time-p.time <= 1.5 and p.mode == q.mode
            and p.next_code == q.code and p.pi_model == q.pi_model)


def limit(s):
    return s.status if s.status in (LOW, HIGH) else None


def field(x, digits=5):
    if x is None:
        return "."
    return str(round(x, digits)) if x else "0"


def navigation(group, prior):
    fixes = [s.position for s in group if s.position is not None]
    if not fixes:
        return (0, ".", ".", ".", ".")
    lat, lon, alt = zip(*fixes)
    # Approximate horizontal extent, not a path length or proof of rest.
    box = 111195 * hypot(max(lat)-min(lat), (max(lon)-min(lon))*cos(radians(fmean(lat))))
    # Carry the immediate neighbor only inside a continuous run. At --block 1
    # this still shows motion without printing a trail of exact coordinates.
    east = cos(radians(fmean(lat)))
    hops = []
    for s in group:
        a, b = prior, s.position
        if a is not None and b is not None:
            hops.append(111195 * hypot(b[0]-a[0], (b[1]-a[1])*east))
        prior = b
    return (len(fixes), field(fmean(alt), 2),
            field(max(alt)-min(alt), 2) if len(fixes) > 1 else ".",
            field(box, 1) if len(fixes) > 1 else ".", field(max(hops, default=None), 1))


COLUMNS = ("run,id0,id1,utc,reset,seq,update,mode,n,low,high,lock,track,settle,fixed,"
           "writes,step5,cmin,cmean,cmax,next,gt170,races,raw,adj,sd,piSD,raceSD,medSD60,"
           "L1,H1,L5,H5,E,B,F,EE,EB,BB,FF,EF,yE,yB,yF,Emin,Emax,Amin,Amax,"
           "pd,rtd,out,pi,hPa,nGPS,alt,dAlt,box,hop,pi_model")


def summarize(run, group, prior):
    """All nonlinear features are formed BEFORE averaging, on the same seconds."""
    p, q = group[0], group[-1]
    n = len(group)
    counts = Counter(s.status for s in group)
    codes = [s.code for s in group]
    races = sum(s.races for s in group)
    raw = [s.raw for s in group]
    mean = fmean(raw)
    adj = pi_sd = None
    if p.adj is not None:
        adj = fmean(s.adj for s in group)
        if n > 1:
            pi_sd = 1000 * stdev(s.raw + s.adj for s in group)
    race_sd = 1000 * sqrt(sum(s.m2 for s in group)/(races-n)) if races > n else None
    minute_sd = [1000 * stdev(raw[i:i+60]) for i in range(0, n-59, 60)]
    # E,B are an invertible re-expression of LOW5,HIGH5. F is in parts per
    # thousand about the midpoint. yX lets us score linear scatter offline.
    e = [s.err for s in group]
    span = [s.hi5 - s.lo5 for s in group]
    b = [v - 140 for v in span]
    f = [1000 * err / v for err, v in zip(e, span)]
    y = [(v-mean)*1000 for v in raw]

    def product(a, b):
        return fmean(x*z for x, z in zip(a, b))

    optics = [fmean(getattr(s, k) for s in group) for k in ("lo1", "hi1", "lo5", "hi5")]
    features = [fmean(e), fmean(b), fmean(f), product(e, e), product(e, b),
                product(b, b), product(f, f), product(e, f),
                product(y, e), product(y, b), product(y, f),
                min(e), max(e), min(span), max(span)]
    sensors = []
    for values in zip(*(s.sensors for s in group)):
        known = [v for v in values if v is not None]
        sensors.append(field(fmean(known), 4) if len(known) * 5 >= n * 4 else ".")
    row = [run, p.id, q.id, datetime.fromtimestamp(p.time, timezone.utc).isoformat(
        timespec="milliseconds").replace("+00:00", "Z"), p.reset, p.seq, p.update, p.mode, n,
        *(counts[k] for k in STATES), sum(s.next_code != s.code for s in group),
        sum(s.step for s in group) if all(s.step is not None for s in group) else ".",
        min(codes), field(fmean(codes), 2), max(codes), q.next_code,
        sum(c*LSB > 1.70 for c in codes), races,
        field(mean, 6), field(adj, 6), field(1000*stdev(raw) if n > 1 else None, 2),
        field(pi_sd, 2), field(race_sd, 2), field(median(minute_sd) if minute_sd else None, 2),
        *(field(x, 6) for x in optics + features), *sensors, *navigation(group, prior), p.pi_model or "."]
    return ",".join(map(str, row))


def extract(rows, args):
    """Bound working history to one block. Buffer text until the reader succeeds."""
    lines, block = [], []
    skips, states = Counter(), Counter()
    first = last = previous = prior_position = None
    seen = runs = 0

    def flush():
        if block:
            lines.append(summarize(runs, block, prior_position))
            block.clear()

    for row in rows:
        rid = int(row["id"])
        if rid < args.from_id or (args.through_id is not None and rid > args.through_id):
            continue
        seen += 1
        if first is None:
            first = rid
        last = rid
        try:
            s = point(row)
        except (KeyError, ValueError, TypeError, ArithmeticError) as exc:
            raise ValueError(f"witness failed at id={rid}: {exc}") from exc
        if isinstance(s, str):
            skips[s] += 1
            flush()
            previous = None
            continue
        if previous is None or not contiguous(previous, s):
            flush()
            runs += 1
            previous = None
        elif args.split_limits and limit(previous) != limit(s):
            flush()
        if not block:
            prior_position = previous.position if previous else None
        states[s.status] += 1
        block.append(s)
        if len(block) == args.block:
            flush()
        previous = s
    flush()
    if not lines:
        raise ValueError(f"no usable rows: campaign={args.campaign!r} PHOTONS={seen} skips={dict(skips)}")
    parts = (len(lines)+PART_SIZE-1)//PART_SIZE
    if args.part is not None and not 1 <= args.part <= parts:
        raise ValueError(f"--part must be 1..{parts}")
    print(f"# PHOTONS NOR13 v2 READ ONLY campaign={args.campaign} ids={first}..{last} "
          f"block={args.block} split_limits={int(args.split_limits)}")
    print(f"# PHOTONS={seen} kept={sum(states.values())} excluded={sum(skips.values())} "
          f"runs={runs} blocks={len(lines)} parts={parts}")
    print(f"# Kept {dict(states)}; excluded {dict(skips)}")
    print("# Disjoint equal seconds incl short tails. utc/reset/seq/update at first receipt. "
          "Break on gaps, epoch, DAC discontinuity, mode or Pi model change.")
    print("# low..fixed=count by status (low/high=LIMIT only); writes=code changes commanded; "
          "step5=windows containing a step. gt170=count above 1.70 V.")
    print("# c*=commanded codes at receipt, not per-race settings; next=final decision; V=code*2.5/65536.")
    print("# races=sum N. ns: raw=measured mean, adj=signed Pi addition (Pi=raw+adj). "
          "ps: sd/piSD=sample SD of 1s means; raceSD=pooled within-second race SD.")
    print("# medSD60=median RAW sd (ps) of disjoint complete 60s slices within this block.")
    print("# mV: L1,H1,L5,H5. E=270-(H5+L5)/2; A=H5-L5; B=A-140; F=1000*E/A. "
          "Products averaged per second; y=1000*(raw_i-raw) ps. Crossing fraction=.5+F/1000.")
    print("# pi_model identifies the recorded Pi policy. NOR13-B: adj=-39.89854*F/1000 ns.")
    print("# pd,rtd,out,pi C and OUT hPa require >=80% fresh. nGPS=fresh NAV rows; "
          "meters: alt=mean,dAlt=range,box=horizontal extent,hop=max adjacent horizontal step. .=missing.")
    print("# Fixed versus feedback is observational. Keep travel out of calibration. "
          "Do not fit Pi LAP or treat overlapping 5s windows as independent.")
    print(COLUMNS)
    for start in range(0, len(lines), PART_SIZE):
        part = 1 + start//PART_SIZE
        if args.part is not None and part != args.part:
            continue
        chunk = lines[start:start+PART_SIZE]
        data = "\n".join(chunk)
        print(f"# BEGIN {args.campaign} part={part}/{parts} rows={len(chunk)}")
        print(data)
        print(f"# END part={part}/{parts} sha256_16={sha256(data.encode()).hexdigest()[:16]}")
    print("# END NOR13")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("campaign")
    parser.add_argument("--block", type=int, default=60, help="1..600 seconds (default 60; 1 for detail)")
    parser.add_argument("--split-limits", action="store_true", help="also cut blocks on entry/exit at either limit")
    parser.add_argument("--from-id", type=int, default=1, help="first detail ID, inclusive")
    parser.add_argument("--through-id", type=int, help="last detail ID, inclusive")
    parser.add_argument("--part", type=int, help=f"print just one numbered part ({PART_SIZE} blocks each)")
    add_read_arguments(parser)
    args = parser.parse_args(argv[1:])
    validate_read_arguments(parser, args)
    if not 1 <= args.block <= 600:
        parser.error("--block must be 1..600")
    if args.from_id < 1 or (args.through_id is not None and args.through_id < args.from_id):
        parser.error("expected 1 <= from-id <= through-id")
    if args.part is not None and args.part < 1:
        parser.error("--part starts at 1")
    rows = campaign_rows(args.campaign, PROJECTION, args, include_laser_dac=True,
                         include_nor12=True, include_gnss=True)
    try:
        extract(rows, args)
    except ValueError as exc:
        print(f"NOR13: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
