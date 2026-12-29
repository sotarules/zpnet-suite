#!/usr/bin/env python3
"""Trace a LANTERN QFI4 campaign using only its archived publications.

    zt lantern_reversal Lorentz3 --from 18:45 --to 19:50 --every 60
    zt lantern_reversal Lorentz3 --from 19:08:00 --to 19:10:00 --every 1 --detail
    zt lantern_reversal Lorentz3 --every 300 --clocks
    zt lantern_reversal Lorentz3 --every 600 --detail --environment

Times are Pacific. --every groups consecutive campaign seconds, never subsamples
the optics. A one-second block shows the actual calculator inputs. No refit,
live profile lookup, pre-START reconstruction or production changes.
The time-of-day filter applies on each day. Give both limits on overnight runs.
"""
import argparse
from collections import Counter
from datetime import datetime
from math import fsum
import sys
from types import SimpleNamespace
from zoneinfo import ZoneInfo


PACIFIC = ZoneInfo("America/Los_Angeles")

# The full PHOTONS document contains substantial unrelated firmware history.
# Expand it once on the server. Use the same saved 60_min bucket as METRICS,
# including pre-campaign observations and all application sources.
LIGHT = """
SELECT d.id, d.sequence, COALESCE(p.published_at_utc, d.ts) AS stamp,
       (p.campaign->>'public_count')::bigint AS sec,
       (p.photons#>>'{stats,update_count}')::bigint AS upd,
       p.photons#>>'{stats,reset_count}' AS epoch,
       p.photons#>>'{stats,acquisition_id}' AS acq,
       p.nor12r->>'model' AS model, p.nor12r->>'profile' AS profile,
       p.nor12r->>'revision' AS rev, p.nor12r->>'source' AS source,
       p.nor12r->>'reason' AS reason, p.nor12r->>'quality' AS evidence,
       (p.gnss->>'altitude_m')::float8 AS alt,
       (p.gnss#>>'{navigation,speed_knots}')::float8 * (1852.0 / 1609.344) AS mph,
       (p.temperature_monitor->>'current_c')::float8 AS pd_c,
       (p.photons#>>'{pd_out,high1_mv}')::float8 AS high,
       (p.photons#>>'{pd_out,low1_mv}')::float8 AS low,
       (p.nor14_calibration->>'threshold_mv')::float8 AS threshold,
       (p.nor12r->>'q')::float8 AS q,
       (p.nor14_alpha->>'rise_ns')::float8 AS rl,
       (p.nor14_alpha->>'fall_ns')::float8 AS fl,
       (p.nor12r->>'fall_weight')::float8 AS wf,
       CASE WHEN p.nor12r->>'lap_ns' IS NOT NULL
            THEN COALESCE((p.nor12r->>'b_ns')::float8, 0.0) END AS b,
       (p.nor12r->>'n')::bigint AS n, (p.nor12r->>'lap_ns')::float8 AS lap,
       (p.nor12r->>'raw_ns')::float8 AS raw,
       (p.nor12r#>>'{lap_buckets,60_sec,mean_lap_ns}')::float8 AS minute,
       (p.nor12r#>>'{lap_buckets,10_min,mean_lap_ns}')::float8 AS ten,
       CASE WHEN (p.campaign->>'final')::boolean THEN (p.campaign->>'end_lap_ns')::float8
            ELSE (p.nor12r#>>'{lap_buckets,60_min,mean_lap_ns}')::float8 END AS hour,
       (p.nor12r#>>'{lap_buckets,60_min,sample_count}')::bigint AS pairs,
       (p.nor12r#>>'{lap_buckets,60_min,span_seconds}')::int AS span,
       p.nor12r#>>'{lap_buckets,60_min,applied_revision}' AS hrev,
       CASE WHEN p.environment#>>'{pd,status}' = 'OK'
                 AND (p.environment#>>'{pd,age_ms}')::float8 BETWEEN 0 AND 3000
            THEN (p.environment#>>'{pd,raw_temperature_c}')::float8 END AS bme_pd,
       CASE WHEN p.environment#>>'{pi,status}' = 'OK'
                 AND (p.environment#>>'{pi,age_ms}')::float8 BETWEEN 0 AND 3000
            THEN (p.environment#>>'{pi,raw_temperature_c}')::float8 END AS bme_pi,
       CASE WHEN p.environment#>>'{out,status}' = 'OK'
                 AND (p.environment#>>'{out,age_ms}')::float8 BETWEEN 0 AND 3000
            THEN (p.environment#>>'{out,raw_temperature_c}')::float8 END AS bme_out,
       CASE WHEN p.rtd->>'status' = 'OK'
                 AND (p.rtd->>'age_ms')::float8 BETWEEN 0 AND 3000
            THEN (p.rtd->>'raw_temperature_c')::float8 END AS rtd_c,
       CASE WHEN p.environment#>>'{pd,status}' = 'OK'
                 AND (p.environment#>>'{pd,age_ms}')::float8 BETWEEN 0 AND 3000
            THEN (p.environment#>>'{pd,pressure_hpa}')::float8 END AS pd_hpa,
       CASE WHEN p.environment#>>'{out,status}' = 'OK'
                 AND (p.environment#>>'{out,age_ms}')::float8 BETWEEN 0 AND 3000
            THEN (p.environment#>>'{out,pressure_hpa}')::float8 END AS out_hpa,
       (p.measurement#>>'{thermal,values,pd.lag_120_c}')::float8 AS pd_lag,
       (p.laser_dac->>'commanded_dac_v')::float8 AS dac_v
FROM campaign_detail AS d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
    schema text, campaign jsonb, published_at_utc timestamptz, gnss jsonb,
    photons jsonb, nor12r jsonb, nor14_alpha jsonb, nor14_calibration jsonb,
    temperature_monitor jsonb, environment jsonb, rtd jsonb,
    measurement jsonb, laser_dac jsonb)
WHERE d.campaign_type='LANTERN' AND d.campaign=%s AND d.viable
  AND p.schema='PHOTONS_V1' AND p.campaign->>'public_count' IS NOT NULL
ORDER BY d.id
"""

# TEMPEST has its own boundaries, counters and sampling times. Never join by
# campaign second or make an oscillator reading an optical input.
CLOCKS = """
SELECT d.id, d.sequence, COALESCE(p.published_at_utc, d.ts) AS stamp,
       (p.campaign->>'public_count')::bigint AS sec,
       (p.gnss->>'altitude_m')::float8 AS alt,
       (p.clocks#>>'{stats,ocxo1,ppb_buckets,60_min}')::float8 AS one,
       (p.clocks#>>'{stats,ocxo2,ppb_buckets,60_min}')::float8 AS two
FROM campaign_detail AS d
CROSS JOIN LATERAL jsonb_to_record(d.payload) AS p(
    schema text, campaign jsonb, published_at_utc timestamptz, gnss jsonb,
    clocks jsonb, holistic_restore_superseded boolean, startup_lifetime_unclassified boolean)
WHERE d.campaign_type='TEMPEST' AND d.campaign=%s AND d.viable
  AND p.schema='CLOCKS_V4' AND p.campaign->>'public_count' IS NOT NULL
  AND p.holistic_restore_superseded IS NOT TRUE
  AND p.startup_lifetime_unclassified IS NOT TRUE
ORDER BY d.id
"""


def clock(s):
    for pattern in ("%H:%M:%S", "%H:%M"):
        try:
            return datetime.strptime(s, pattern).time()
        except ValueError:
            pass
    raise argparse.ArgumentTypeError("use Pacific HH:MM or HH:MM:SS")


def selected(t, start, stop):
    if start and stop and start > stop:
        return t >= start or t <= stop
    return (start is None or t >= start) and (stop is None or t <= stop)


def read(db, args, kind):
    master = db.execute("""
        SELECT payload FROM campaign_master WHERE campaign_type=%s AND campaign=%s
    """, (kind, args.campaign)).fetchone()
    if not master:
        raise ValueError(f"No {kind} campaign named {args.campaign!r}")
    meta = master["payload"]
    if kind == "LANTERN":
        if meta.get("lap_model") not in ("NOR14-QFI", "NOR14-HIGH1") or meta.get("lap_bookend_window") != "60_min":
            raise ValueError("This report requires a QFI4 campaign with 1-hour bookends.")
        if meta.get("start_lap_ns") is None:
            raise ValueError("Missing LANTERN START LAP. Cannot compute the displayed delta.")
    elif (meta.get("ppb_bookend_window") != "60_min"
          or meta.get("ppb_start_window", "60_min") != "60_min"):
        raise ValueError("This TEMPEST campaign does not have 1-hour bookends.")

    print(f"Reading {kind} {args.campaign} (read-only)...", file=sys.stderr, flush=True)
    seen = {}
    duplicates = 0
    with db.cursor(name="reversal_" + kind.lower()) as cur:
        cur.itersize = 256
        cur.execute(LIGHT if kind == "LANTERN" else CLOCKS, (args.campaign,))
        for row in cur:
            stamp = row["stamp"].astimezone(PACIFIC)
            if not selected(stamp.time().replace(microsecond=0), args.start, args.stop):
                continue
            # A recovery write may be late. Keep the latest detail for each second.
            row["stamp"] = stamp
            sec = row["sec"]
            duplicates += sec in seen
            seen[sec] = SimpleNamespace(**row)
    if not seen:
        raise ValueError(f"No {kind} observations in that Pacific time range.")
    return meta, [seen[k] for k in sorted(seen)], duplicates


def diff(a, b, scale=1):
    return None if a is None or b is None else scale * (a - b)


def fmt(value, spec):
    return format(value, spec) if value is not None else "--".rjust(len(format(0, spec)))


def follows(a, b):
    return (b.sec == a.sec + 1 and b.sequence == a.sequence + 1 and b.upd == a.upd + 1
            and a.epoch == b.epoch and a.acq == b.acq
            and 0 <= b.stamp.timestamp() - a.stamp.timestamp() < 2.5)


def blocks(rows, every):
    """Return prior endpoint, consecutive block and reason for starting a new run."""
    prior, part, mark = None, [], ""
    for r in rows:
        if part:
            last = part[-1]
            gap = not follows(last, r)
            changed = (last.profile, last.rev) != (r.profile, r.rev)
            if gap or changed or len(part) == every or r.stamp.date() != last.stamp.date():
                yield prior, part, mark
                prior = None if gap else last
                part = []
                mark = "BREAK" if gap else ("CHANGE" if changed else "")
        part.append(r)
    if part:
        yield prior, part, mark


def turnover(prior, part):
    """Split movement into arrivals and inferred expirations, in ps.

    N1*(M1-M0) = sum_new n*(L-M0) - sum_expired n*(L-M0).
    This uses the actual pair counts and producer's femtosecond rounding.
    An anchor can drop a whole minute at once. Never invent a 3600-row cut.
    """
    end = part[-1]
    if (prior is None or prior.hour is None or end.hour is None or not prior.pairs
            or not end.pairs or end.span is None or end.span < len(part)):
        return None, None
    added = sum(r.n for r in part)
    expired = prior.pairs + added - end.pairs
    if not 0 <= expired <= prior.pairs:
        return None, None
    incoming = 1000 * fsum(
        r.n * (round(r.lap * 1_000_000) / 1_000_000 - prior.hour)
        for r in part if r.n
    ) / end.pairs
    outgoing = diff(end.hour, prior.hour, 1000) - incoming
    if not expired:
        if abs(outgoing) > 1e-5:
            return None, None
        outgoing = 0.0
    return incoming, outgoing


def optics(part):
    """Average products after evaluating each observation with its recorded coefficients."""
    admitted = [r for r in part if r.n]
    n = sum(r.n for r in admitted)

    def mean(fn):
        if not n:
            return None
        values = [fn(r) for r in admitted]
        if None in values:
            return None
        return fsum(r.n * x for r, x in zip(admitted, values)) / n

    return SimpleNamespace(
        used=len(admitted), n=n, q=mean(lambda r: r.q), hi=mean(lambda r: r.high),
        lo=mean(lambda r: r.low), rl=mean(lambda r: r.rl), fl=mean(lambda r: r.fl),
        d=mean(lambda r: r.fl - r.rl), wf=mean(lambda r: r.wf),
        wd=mean(lambda r: 1000 * r.wf * (r.fl - r.rl)), b=mean(lambda r: 1000 * r.b),
        adj=mean(lambda r: 1000 * (r.wf * (r.fl - r.rl) + r.b)),
        lap=mean(lambda r: r.lap), raw=mean(lambda r: r.raw),
        raw_adj=mean(lambda r: diff(r.lap, r.raw, 1000)))


def environmental_fields(part):
    """Match environmental means to the same seconds and weights as optics."""
    admitted = [r for r in part if r.n]
    n = sum(r.n for r in admitted)

    def values(name):
        return [getattr(r, name) for r in admitted]

    def mean(name):
        x = values(name)
        return (fsum(r.n * v for r, v in zip(admitted, x)) / n
                if n and None not in x else None)

    dac = values("dac_v")
    dac_min = min(dac) if dac and None not in dac else None
    dac_max = max(dac) if dac and None not in dac else None
    return [
        ("ALTmean", mean("alt"), "7.1f"), ("mphMean", mean("mph"), "7.1f"),
        ("BME_PD", mean("bme_pd"), "6.3f"), ("BME_PI", mean("bme_pi"), "6.3f"),
        ("BME_OUT", mean("bme_out"), "7.3f"), ("RTD_C", mean("rtd_c"), "6.3f"),
        ("PD_hPa", mean("pd_hpa"), "7.2f"), ("OUT_hPa", mean("out_hpa"), "7.2f"),
        ("PDlag_C", mean("pd_lag"), "+8.4f"),
        ("H-L_mV", diff(mean("high"), mean("low")), "7.3f"),
        ("DACmin", dac_min, "8.6f"), ("DACmax", dac_max, "8.6f"),
    ]


def extrema(rows, start):
    available = [r for r in rows if r.hour is not None]
    if not available:
        print("No saved 1-hour means in this selection.")
        return
    for label, r in (("LOW", min(available, key=lambda x: x.hour)),
                     ("HIGH", max(available, key=lambda x: x.hour))):
        print(f"{label}  {r.stamp:%m-%d %H:%M:%S}  sec {r.sec}  "
              f"dLAP {1000*(r.hour-start):+.3f} ps  alt {fmt(r.alt, '.0f')} m")
    jumps = ((b.hour - a.hour, a, b) for a, b in zip(rows, rows[1:])
             if a.hour is not None and b.hour is not None and follows(a, b))
    move, old, r = max(jumps, key=lambda x: x[0], default=(0, None, None))
    if move > 0:
        inc, out = turnover(old, [r])
        print(f"Largest 1 s rise in 1h mean  {r.stamp:%m-%d %H:%M:%S}  "
              f"sec {r.sec}  {1000*move:+.3f} ps  IN {fmt(inc, '+.3f')}  OUT {fmt(out, '+.3f')} ps")


def line(fields, heading=False):
    return " ".join(label.rjust(len(format(0, spec))) if heading else fmt(v, spec)
                    for label, v, spec in fields)


def report(args, meta, rows, duplicates):
    start = meta["start_lap_ns"]
    pin = meta.get("nor14_pin") or {}
    origin = meta.get("nor14_start") or {}
    model = meta.get("lap_model", "NOR14-QFI")
    if any(r.model != model for r in rows):
        raise ValueError("Selected history contains a different LAP model.")
    missing = sum(b.sec - a.sec - 1 for a, b in zip(rows, rows[1:]))
    print(f"LANTERN  {args.campaign}  {model}  {pin.get('profile')} rev {pin.get('revision')}"
          f"  START LAP {start:.9f} ns  ALT {fmt(meta.get('start_altitude_m'), '.1f')} m"
          f"  START applied revision {origin.get('applied_revision', '--')}")
    print(f"{rows[0].stamp:%Y-%m-%d %H:%M:%S %Z} through {rows[-1].stamp:%Y-%m-%d %H:%M:%S %Z}"
          f"  {len(rows)} rows  {missing} absent seconds  {duplicates} duplicates")
    print("Evidence (seconds)  " + "  ".join(f"{k}={n}" for k, n in Counter(
        (r.evidence or r.source) if r.n else 'UNAVAILABLE/' + str(r.reason) for r in rows).items()))
    print("Comparator mV", ", ".join(map(str, sorted({r.threshold for r in rows if r.threshold is not None}))) or "--",
          "   q=(threshold-LOW1)/(HIGH1-LOW1)   HIGH1 and LOW1 in mV")
    print("End of block: Pacific, campaign SEC, altitude m, mph, temperature-monitor C and saved rolling LAPs."
          " dLAP, d60s, d10m = each mean minus START in ps.")
    print("Lppb = 1e9*(1h-START)/START (optical duration). IN + OUT = movement of the 1h mean in ps,"
          " new pairs and inferred expiration. -- = unavailable.")
    print("U/N = used/recorded seconds. Pair-weighted block means: D=FL-RL, wD=wF*D, ADJ=wD+b, LAP=RL+ADJ."
          " Products computed before averaging.")
    print("RL, FL, D, LAP in ns. wD, b, ADJ in ps. * = mixed applied revisions in the hour.")
    if args.detail:
        print("Detail: RAW and RAWadj=LAP-RAW use the same admitted seconds and pair weights."
              " PairN and HourN count pairs in the block and hour. Span is in seconds.")
    if args.environment:
        print("Environment: ALTmean, mphMean, BME_PD/PI/OUT and RTD_C (C), PD/OUT pressure (hPa),"
              " archived PDlag_C and H-L (mV) use the same admitted seconds and pair weights as LAP.")
        print("DACmin/max are commanded volts over those seconds. Sensors require OK and age 0..3000 ms."
              " Missing context is --, never filled."
              " PD_C remains the end-of-block temperature-monitor reading.")
    worst = max((abs(r.lap - (r.rl + r.wf*(r.fl-r.rl) + r.b)) * 1000
                 for r in rows if r.n), default=None)
    date = None
    for i, (prior, part, mark) in enumerate(blocks(rows, args.every)):
        r = part[-1]
        if mark:
            print(f"{mark} before sec {part[0].sec}  sequence {part[0].sequence}  "
                  f"{r.profile} rev {r.rev}")
        v = optics(part)
        inc, out = turnover(prior, part)
        fields = [
            ("ALT", r.alt, "4.0f"), ("mph", r.mph, "5.1f"), ("PD_C", r.pd_c, "5.2f"),
            ("1h_ns", r.hour, "11.6f"), ("dLAPps", diff(r.hour, start, 1000), "+8.2f"),
            ("Lppb", diff(r.hour, start, 1e9/start), "+7.0f"),
            ("d60s", diff(r.minute, start, 1000), "+6.0f"), ("d10m", diff(r.ten, start, 1000), "+5.0f"),
            ("INps", inc, "+7.2f"), ("OUTps", out, "+7.2f"),
            ("q", v.q, "8.6f"), ("HIGH1", v.hi, "7.3f"), ("LOW1", v.lo, "7.3f"),
            ("RL_ns", v.rl, "11.6f"), ("FL_ns", v.fl, "11.6f"), ("D_ns", v.d, "+9.5f"),
            ("wF", v.wf, "8.6f"), ("wDps", v.wd, "+8.2f"), ("b_ps", v.b, "+7.2f"),
            ("ADJps", v.adj, "+8.2f"), ("LAP_ns", v.lap, "11.6f"),
        ]
        if args.detail:
            fields.extend([("RAW_ns", v.raw, "11.6f"), ("RAWadj_ps", v.raw_adj, "+9.2f"),
                           ("PairN", v.n, "7d"), ("HourN", r.pairs, "8d"), ("span", r.span, "4d")])
        if args.environment:
            fields.extend(environmental_fields(part))
        if date != r.stamp.date() or i % 35 == 0 or mark:
            date = r.stamp.date()
            print(f"{date}  {r.profile} rev {r.rev}")
            print(f"{'Pacific':9} {'SEC':>6} {'U/N':>7} " + line(fields, heading=True))
        count = f"{v.used}/{len(part)}"
        mix = "*" if r.hrev == "MIXED" else " "
        print(f"{r.stamp:%H:%M:%S}{mix} {r.sec:6} {count:>7} " + line(fields))
    print("Max |saved LAP - (RL+wF*D+b)| over admitted seconds",
          fmt(worst, ".6f"), "ps")
    extrema(rows, start)


def clock_report(args, meta, rows, duplicates):
    start = meta.get("start_ppb") or {}
    a, b = start.get("ocxo1"), start.get("ocxo2")
    print(f"\nTEMPEST  {args.campaign}  {len(rows)} rows  {duplicates} duplicates"
          f"  independent timestamps  1-hour PPB minus each OCXO's own START")
    print("Pacific              SEC  ALT     START1       LIVE1         d1"
          "      START2       LIVE2         d2")
    for i, r in enumerate(rows):
        if i and i != len(rows)-1 and r.sec % args.every:
            continue
        print(f"{r.stamp:%m-%d %H:%M:%S} {r.sec:8} {fmt(r.alt,'4.0f')}"
              f" {fmt(a,'+11.6f')} {fmt(r.one,'+11.6f')} {fmt(diff(r.one,a),'+10.6f')}"
              f" {fmt(b,'+11.6f')} {fmt(r.two,'+11.6f')} {fmt(diff(r.two,b),'+10.6f')}")


def main(argv=None):
    parser = argparse.ArgumentParser(prog="zt lantern_reversal", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("campaign")
    parser.add_argument("--every", type=int, default=300, metavar="N",
                        help="seconds per block (1..1800, default 300)")
    parser.add_argument("--from", dest="start", type=clock, metavar="HH:MM:SS",
                        help="inclusive Pacific time of day")
    parser.add_argument("--to", dest="stop", type=clock, metavar="HH:MM:SS",
                        help="inclusive Pacific time of day, may cross midnight")
    parser.add_argument("--detail", action="store_true", help="also show RAW, its signed adjustment and pair counts")
    parser.add_argument("--environment", action="store_true",
                        help="append block-matched temperatures, pressures, lag, signal swing and DAC bounds")
    parser.add_argument("--clocks", action="store_true", help="append independent TEMPEST PPB table")
    args = parser.parse_args(argv)
    if not 1 <= args.every <= 1800:
        parser.error("--every must be 1..1800")
    from zpnet.shared.db import open_db

    try:
        with open_db(row_dict=True) as db:
            db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
            db.execute("SET LOCAL TIME ZONE 'UTC'")
            light = read(db, args, "LANTERN")
            clocks = None
            if args.clocks:
                try:
                    clocks = read(db, args, "TEMPEST")
                except ValueError as exc:
                    print(exc, file=sys.stderr)
        report(args, *light)
        if clocks:
            clock_report(args, *clocks)
        elif args.clocks:
            return 1
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
