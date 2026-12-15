"""Read-only, matched-minute comparison on stationary Q355 and H10T archives.

zt photons_nor_h10t H10Q-1 --fast
zt photons_nor_h10t H10Q-1 --train-minutes 23 --minutes --fast
zt photons_nor_h10t H10Q-1 --validate H10T-1 --fast
zt photons_nor_h10t H10T-1 --fast
"""
import argparse
import json
import math
import sys
from collections import Counter, deque
from datetime import datetime
from typing import NamedTuple
from pathlib import Path
from statistics import fmean, stdev

sys.path.insert(0, str(Path(__file__).resolve().parent))
from photons_nor_h_timescale import (
    K, REF, PROJECTION, add_read_arguments, validate_read_arguments, campaign_rows, point,
)
from zpnet.shared.photons_voltage import (
    H10T_MODEL, H10T_TERMS, Q355_MODEL, check_h10t_cut, q355_adjustment, nor_h_label,
)

TEMP_SLOPE = H10T_TERMS["slope_ns_per_c"]
TEMP_REF = H10T_TERMS["reference_temperature_c"]

LIVE_SQL = PROJECTION.replace("'norm', photons", """
    'rtd', measurement #> '{thermal,sensors,rtd}',
    'core', photons -> 'core',
    'fragment_elapsed_ms', photons -> 'fragment_elapsed_ms',
    'science', jsonb_build_object('exclusion_reasons', photons #> '{science,exclusion_reasons}'),
    'norm', photons""")


class Recorded(NamedTuple):
    seq: int
    raw: float
    published: float | None  # H10T only. Q355 rows replay H10T from PD context.
    q: float
    high: float
    pd: float | None
    rtd: float | None
    alt: float | None

    @property
    def linear(self):
        return self.raw + K*(self.high-REF)


def fresh_mean(values):
    good = [v for v in values if v is not None and math.isfinite(v)]
    return fmean(good) if len(good) >= 48 else None


def rms(values):
    return math.sqrt(fmean(x*x for x in values)) if values else None


def low1(adc):
    n = adc.get("low_sample_count")
    if not n or adc.get("low1_mv") is None:
        return None
    total = adc["low_sum_counts"]
    if type(n) is not int or n < 1 or type(total) is not int or not 0 <= total <= 4095*n:
        raise ValueError("invalid LOW1 ADC moments")
    mv = total * 3300 / (4095*n)
    if not math.isclose(mv, adc["low1_mv"], abs_tol=1e-6, rel_tol=0):
        raise ValueError("LOW1 differs from ADC mean")
    return mv


def recorded_minutes(rows):
    """Keep the deployed result. Reconstruct Q355 per second, never on minute means."""
    model = None
    spans, current, chunk = [], None, []
    history = deque(maxlen=10)
    last = None
    counts = Counter()
    for row in rows:
        p = row["p"]
        if isinstance(p, str):
            p = json.loads(p)
        w = p["norm"] or {}
        if not p["snapshot_ok"] or w.get("model_id") not in (Q355_MODEL, H10T_MODEL):
            counts["bad_or_other"] += 1
            last = None
            continue
        if model is not None and model != w["model_id"]:
            raise ValueError("mixed normalization epochs; score one campaign per model")
        model = w["model_id"]
        live = model == H10T_MODEL
        x = point(p)
        held = check_h10t_cut(dict(p, voltage_normalization=w), p["sequence"])
        core = p["core"]
        if core["sequence"] != p["sequence"] or core["retained_count"] != w["raw_flight_ns"]["n"]+held:
            raise ValueError("core population mismatch")
        if x is None or x.dac is None:
            counts["empty_or_no_dac"] += 1
            last = None
            continue
        projected = core["retained_mean_cycles"] * 1e9 / core["dwt_cycles_per_second"]
        if not math.isclose(projected, x.raw, rel_tol=0, abs_tol=1e-6):
            raise ValueError("RAW differs from retained DWT cycles")
        low = low1(p["pd_out"]) if live else w["low1_mv"]
        if low is None:
            counts["missing_low"] += 1
            last = None
            continue
        stamp = datetime.fromisoformat(p["time"]).timestamp()
        if last is None or last[:3] != (p["reset"], x.dac, x.seq-1) or stamp < last[3]:
            history.clear()
            chunk.clear()
            current = None
        last = p["reset"], x.dac, x.seq, stamp
        history.append((x.high, low))
        if (live and len(history) < 10) or w["high10_seconds"] != 10:
            counts["warmup"] += 1
            chunk.clear()
            current = None
            continue
        high = w["high10_mv"]
        if len(history) == 10 and not math.isclose(high, fmean(h for h, _ in history), rel_tol=0, abs_tol=1e-6):
            raise ValueError("HIGH10 differs from contiguous ADC means")
        if live:
            q = x.raw + q355_adjustment(high, fmean(l for _, l in history))
            published, pd = p["race"]["mean"], w["temperature_c"]
        else:
            q = p["race"]["mean"]
            published, pd = None, x.temp
        sensor = p["rtd"] or {}
        age = sensor.get("age_ms")
        rtd = None
        if sensor.get("status") == "OK" and not sensor.get("stale") and age is not None and 0 <= age <= 3000:
            rtd = sensor.get("raw_temperature_c")
        chunk.append(Recorded(x.seq, x.raw, published, q, high, pd, rtd, x.alt))
        counts["paired_seconds"] += 1
        if len(chunk) == 60:
            seq, raw, pub, hybrid, high10, pd, rtds, alts = zip(*chunk)
            chunk.clear()
            temp, connector = fresh_mean(pd), fresh_mean(rtds)
            if temp is None or connector is None:
                counts["excluded_probe_minutes"] += 1
                current = None
                continue
            if current is None:
                current = []
                spans.append(current)
            current.append(Recorded(seq[0], fmean(raw), fmean(pub) if live else None,
                                    fmean(hybrid), fmean(high10), temp, connector, fresh_mean(alts)))
    ms = max(spans, key=len, default=[])
    print("Scan:", dict(counts), "selected longest span", len(ms), "of", sum(map(len, spans)), "min")
    if not ms:
        raise ValueError("No complete matched minutes. Check campaign, LOW1 and probe coverage.")
    print(f"{nor_h_label(model)} sequence {ms[0].seq}..{ms[-1].seq+59}")
    if model == H10T_MODEL:
        print("Published H10T with applied BME PD; reconstructed Q355.")
    else:
        print("Published Q355; H10T uses same-minute PD, not a replay of firmware sampling or latency.")
    alt = [m.alt for m in ms if m.alt is not None]
    if not alt or max(alt)-min(alt) > 30:
        print("WARNING: check stationarity before interpreting this fit.")
    return ms


def load_recorded(campaign, args):
    print("Campaign:", campaign)
    return recorded_minutes(campaign_rows(campaign, LIVE_SQL, args, include_gnss=True, include_laser_dac=True))


def h10t(m, a=K, b=TEMP_SLOPE, probe="pd"):
    # Affine correction of the original measurement, never of published Q355.
    return m.raw + a*(m.high-REF) - b*(getattr(m, probe)-TEMP_REF)


def coefficients(train, probe, joint=False, base="linear"):
    """Least squares with a free intercept. Only slopes transfer to test data."""
    def centered(field):
        values = [getattr(m, field) for m in train]
        avg = fmean(values)
        return [v-avg for v in values]

    def dot(x, y):
        return math.fsum(a*b for a, b in zip(x, y))

    t = centered(probe)
    y = centered("raw" if joint else base)
    tt, ty = dot(t, t), dot(t, y)
    if tt < 1e-10:
        return None
    if not joint:
        return K, ty/tt
    h = centered("high")
    hh, ht, hy = dot(h, h), dot(h, t), dot(h, y)
    det = hh*tt - ht*ht
    if hh < 1e-10 or det <= 1e-6*hh*tt:
        return None
    # Subtract the predicted RAW drift: add A*dHIGH, subtract B*dT.
    return (ht*ty-tt*hy)/det, (hh*ty-ht*hy)/det


def score(train, ms, start, detail=False):
    print(f"Train {len(train)} min. Test {start+1}..{len(ms)}; reference = minute 1 of scored campaign.")
    print("Test minutes outside training range:")
    for field in ("high", "pd", "rtd"):
        x = [getattr(m, field) for m in train]
        lo, hi = min(x), max(x)
        count = sum(not lo <= getattr(m, field) <= hi for m in ms[start:])
        print(f"  {field} {lo:.4f}..{hi:.4f}: {count}/{len(ms)-start}")
    print(f"H10T = RAW + {K}*(HIGH10-{REF}) - {TEMP_SLOPE}*(BME_PD-{TEMP_REF}) ns; fixed, not refitted.")
    print("H-fit: fit B on H10. Joint: fit A and B on RAW. Q-fit: fit B on Q355.")
    print("ps: test delta from reference, SD of minute means, RMS changes wholly within test.")
    print("model            end     RMS  maxAbs      SD      1m      5m     10m    +A ns/mV   -B ns/C")
    output = {}

    def show(label, values, a=None, b=None):
        deltas = [1000*(x-values[0]) for x in values]
        output[label] = deltas
        v = deltas[start:]
        stats = [v[-1], rms(v), max(map(abs, v)), stdev(v)]
        for lag in (1, 5, 10):
            stats.append(rms([y-x for x,y in zip(v, v[lag:])]))
        print(f"{label:12}" + "".join(f"{s:8.1f}" if s is not None else "      --" for s in stats)
              + (f"{a:12.6f}" if a is not None else "          --")
              + (f"{b:10.5f}" if b is not None else "        --"))

    show("RAW", [m.raw for m in ms])
    show("H10", [m.linear for m in ms], K)
    show("Q355", [m.q for m in ms])
    show("H10T", [m.published if m.published is not None else h10t(m) for m in ms], K, TEMP_SLOPE)
    for probe in ("pd", "rtd"):
        for label in ("H-fit", "Joint", "Q-fit"):
            name = f"{label}-{probe.upper()}"
            coef = coefficients(train, probe, label == "Joint", "q" if label == "Q-fit" else "linear")
            if coef is None:
                print(name, "skipped: insufficient independent variation")
                continue
            a, b = coef
            if label == "Q-fit":
                show(name, [m.q-b*(getattr(m, probe)-TEMP_REF) for m in ms], b=b)
            else:
                show(name, [h10t(m, a, b, probe) for m in ms], a, b)
    if detail:
        print("minute seq phase PD RTD HIGH10", *output, "(delta ps)")
        for i, m in enumerate(ms):
            print(i+1, m.seq, "TEST" if i >= start else "EARLY",
                  f"{m.pd:.4f} {m.rtd:.4f} {m.high:.4f}", *(f"{x[i]:.1f}" for x in output.values()))
    return output


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign")
    parser.add_argument("--validate", help="score a separate stationary campaign with frozen training slopes")
    parser.add_argument("--train-minutes", type=int, help="default: first half, or all with --validate")
    parser.add_argument("--limit-minutes", type=int, help="restrict source to first N complete minutes")
    parser.add_argument("--minutes", action="store_true", help="include each minute's delta in ps")
    add_read_arguments(parser)
    args = parser.parse_args(argv[1:])
    validate_read_arguments(parser, args)
    if args.validate == args.campaign:
        parser.error("validation requires a different campaign")
    print("READ ONLY | stationary replay; matched full minutes, >=48 fresh readings/probe.")
    print("No sub-minute jitter test. H10Q-1 informed the fixed coefficient; validate on a new campaign.")
    data = load_recorded(args.campaign, args)
    if args.limit_minutes is not None:
        if not 1 <= args.limit_minutes <= len(data):
            parser.error("requested minute count unavailable")
        data = data[:args.limit_minutes]
    n = args.train_minutes
    if n is None:
        n = len(data) if args.validate else len(data)//2
    if not 10 <= n <= len(data):
        parser.error("need at least ten available training minutes")
    ms, start = (load_recorded(args.validate, args), 0) if args.validate else (data, n)
    if len(ms)-start < 2:
        parser.error("need at least two test minutes")
    score(data[:n], ms, start, args.minutes)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
