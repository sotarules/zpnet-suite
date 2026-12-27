"""Read-only test of one thermal lag term on a frozen NOR14-HIGH1 profile.

    zt photons_nor14_lag Peninsula3 --freeze 2593 --through 6056

Use two ordinary training revisions from the same reference epoch. The second
revision only bounds the scan. Neither the learner nor any pin is changed.
"""
import argparse
from collections import Counter, defaultdict
from contextlib import nullcontext
from math import sqrt
import os
from pathlib import Path
from statistics import fmean, stdev
import sys
from typing import NamedTuple

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import nor14_calibration as cal, nor14_history
from zpnet.shared.nor14_grid import Surface

# Only for matching high and low thermal lag. Scoring includes quiet minutes.
LAG_C = .02


class Second(NamedTuple):
    session: str
    segment: int
    seq: int
    mv: float
    rise: float
    fall: float
    lag: float | None
    auto: float


class Minute(NamedTuple):
    run: int
    seq: int
    mv: float
    lag: float
    error: float
    auto: float


class Contrast(NamedTuple):
    mv: int
    positive: int
    negative: int
    diff_mv: float
    auto: float
    lag: float
    error: float


def snapshot(db, profile, freeze, through):
    db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
    if not os.environ.get("ZPNET_PG_STATEMENT_TIMEOUT_MS", "").strip():
        db.execute("SET LOCAL statement_timeout = '3min'")
    store = cal.Store(lambda: nullcontext(db))
    m = store.load(profile, freeze)
    end = store.load(profile, through)
    if (m["sensor"] != "high1" or not m["reference"] or
            any(m[k] != end[k] for k in ("sensor", "settings", "reference"))):
        raise ValueError("Choose two HIGH1 revisions with the same reference and acquisition.")
    # Operator resets, conversions and backfills have source_detail_id=0.
    first, last, actions = db.execute("""
        SELECT min(source_detail_id) FILTER (WHERE revision=%s),
               max(source_detail_id) FILTER (WHERE revision=%s),
               count(*) FILTER (WHERE source_detail_id=0)
        FROM photons_nor14_calibration WHERE profile=%s AND revision BETWEEN %s AND %s
        """, (freeze, through, cal.profile_key(profile), freeze, through)).fetchone()
    if actions or first >= last:
        raise ValueError("Select increasing training revisions without intervening operator actions.")
    return m, first, last


def archive(db, profile, freeze, through, first, last):
    """Bound source rows before decoding JSON, even across long inactive spans."""
    while first < last:
        high = db.execute("""
            SELECT max(id) FROM (SELECT id FROM campaign_detail
                WHERE id > %s AND id <= %s ORDER BY id LIMIT %s) page
            """, (first, last, nor14_history.ARCHIVE_PAGE_ROWS)).fetchone()[0]
        if high is None:
            break
        # t is always the learner. A campaign's pinned LAP never enters AUTO.
        # The learner revision check also skips the holdback and writer delay.
        rows = db.execute("""
            SELECT t->>'session', (t->>'segment')::bigint, d.sequence,
                   (c#>>'{high1,high1_mv}')::float8, (a->>'rise_ns')::float8,
                   (a->>'fall_ns')::float8,
                   (x.measurement#>>'{thermal,values,pd.lag_120_c}')::float8,
                   (t#>>'{high1,lap_ns}')::float8
            FROM campaign_detail d
            CROSS JOIN LATERAL jsonb_to_record(d.payload)
                AS x(nor14_calibration jsonb, nor14_alpha jsonb, measurement jsonb, nor12r jsonb)
            CROSS JOIN LATERAL (SELECT x.nor14_calibration, x.nor14_alpha) AS z(c,a)
            CROSS JOIN LATERAL (SELECT CASE WHEN d.campaign IS NULL THEN c
                WHEN c->>'mode'='FROZEN' THEN c->'background' END) AS learner(t)
            WHERE d.id > %s AND d.id <= %s AND d.campaign_type='LANTERN' AND d.viable
              AND t->>'profile' IN (%s,%s) AND t->>'mode'='AUTO' AND t->>'sensor'='high1'
              AND (t->>'revision')::bigint BETWEEN %s AND %s
              AND c#>>'{gate,reason}'='LEARNING' AND a->>'status'='OK'
              AND t->>'session' IS NOT NULL AND t->>'segment' IS NOT NULL
              AND x.nor12r->>'raw_ns' IS NOT NULL AND c#>>'{high1,high1_mv}' IS NOT NULL
              AND t#>>'{high1,lap_ns}' IS NOT NULL ORDER BY d.id
            """, (first, high, profile, cal.profile_key(profile), freeze, through))
        for row in rows:
            yield Second(*row)
        first = high


def minutes(rows, model, counts):
    """Predict per second, then average disjoint, uninterrupted minutes."""
    surface = Surface.stored(model["high1"], model["seed"])
    target = model["reference"]["lap_ns"]
    run, previous, block = 0, None, []
    for s in rows:
        counts["AUTO s"] += 1
        if previous is None or s[:2] != previous[:2] or s.seq != previous.seq + 1:
            run += 1
            block.clear()
        previous = s
        w, _, grade = surface.at(s.mv)
        d = s.fall - s.rise
        cause = None
        if s.lag is None:
            cause = "no lag"
        elif abs(d) < cal.MIN_SEPARATION_NS:
            cause = "crossover"
        elif grade not in ("SINGLE", "REPEATED"):
            cause = grade
        if cause:
            counts[cause] += 1
            previous = None
            continue
        # Outside crossover the production offset is exactly zero.
        error = 1000 * (s.rise + w*d - target)
        block.append((s.mv, s.lag, error, 1000*(s.auto - target)))
        if len(block) == cal.SECONDS:
            yield Minute(run, s.seq, *map(fmean, zip(*block)))
            block.clear()


def contrasts(data):
    """One contrast per shared mV level. Static cell offsets cancel."""
    cells = defaultdict(lambda: ([], []))
    for m in data:
        if abs(m.lag) >= LAG_C:
            cells[round(m.mv)][m.lag > 0].append(m)
    for mv, (cool, warm) in sorted(cells.items()):
        if warm and cool:
            dv, da, dx, dy = (fmean(getattr(m, key) for m in warm) - fmean(getattr(m, key) for m in cool)
                              for key in ("mv", "auto", "lag", "error"))
            yield Contrast(mv, len(warm), len(cool), dv, da, dx, dy)


def fit(pairs):
    # A single slope through the origin across all paired levels, in ps/C.
    if len(pairs) < 2:
        return None
    return sum(p.lag*p.error for p in pairs) / sum(p.lag**2 for p in pairs)


def blocks(data, size):
    group = []
    for m in data:
        if group and (m.run != group[-1].run or m.seq != group[-1].seq + cal.SECONDS):
            group.clear()
        group.append(m)
        if len(group) == size:
            yield tuple(map(fmean, zip(*(v[3:] for v in group))))
            group.clear()


def rms(values):
    return sqrt(fmean(x*x for x in values))


def metrics(values):
    sd = f"{stdev(values):8.1f}" if len(values) > 1 else "     n/a"
    return f"{fmean(values):+8.1f} {sd} {rms(values):8.1f}"


def show(label, data, k, detail):
    pairs = list(contrasts(data))
    warm = sum(m.lag >= LAG_C for m in data)
    cool = sum(m.lag <= -LAG_C for m in data)
    print(f"\n{label}  {len(data)} min  positive {warm}  negative {cool}  "
          f"quiet {len(data)-warm-cool}  paired mV levels {len(pairs)}")
    if pairs:
        original = [p.auto for p in pairs]
        gaps = [p.error for p in pairs]
        print(f"  Matched gap (mean / RMS ps)   AUTO {fmean(original):+.1f} / {rms(original):.1f}"
              f"   frozen {fmean(gaps):+.1f} / {rms(gaps):.1f}", end="")
        if k is not None:
            after = [p.error - k*p.lag for p in pairs]
            print(f"   with K {fmean(after):+.1f} / {rms(after):.1f} ps", end="")
        print()
        if detail:
            print("   mV    +N    -N   diff mV   diff C  AUTO gap    frozen   with K")
            for mv, a, b, dv, da, x, y in pairs:
                after = f"{y-k*x:8.1f}" if k is not None else "     n/a"
                print(f"  {mv:3} {a:5} {b:5} {dv:+9.3f} {x:8.4f} {da:9.1f} {y:9.1f} {after}")
    else:
        print("  No shared mV level with both lag signs. Directional gap unavailable.")
    print(" " * 15 + "   ".join(f"{name:^26}" for name in ("Archived AUTO", "Frozen", "Frozen with K")))
    print("           N   " + "   ".join(["    Bias       SD      RMS"] * 3) + "      dRMS")
    for size in (1, 10):
        rows = list(blocks(data, size))
        print(f"  {size*60:3}s {len(rows):5}", end="")
        if not rows:
            print("  n/a")
            continue
        lag, frozen, auto = zip(*rows)
        print(f"   {metrics(auto)}   {metrics(frozen)}", end="")
        if k is None:
            print("   n/a")
        else:
            corrected = [y-k*x for x, y in zip(lag, frozen)]
            print(f"   {metrics(corrected)}  {rms(corrected)-rms(frozen):+8.1f}")


def report(data, detail=False):
    # Chronological split. Leave ten complete minutes between fit and test.
    mid = len(data)//2
    training = data[:max(0, mid-10)]
    test = data[mid:]
    k = fit(list(contrasts(training)))
    print("Lag = BME PD minus its causal EMA120 (C). Match positive and negative lag")
    print("at the same rounded minute HIGH1, |lag| >= 0.02 C. Gap = positive minus negative.")
    print(f"Fit {len(training)} min, omit {mid-len(training)} min, test {len(test)} min in time order. No refitting.")
    if k is None:
        print("K unavailable. Need both lag signs at two or more training levels.")
    else:
        print(f"Candidate only   K = {k:+.3f} ps/C   LAP_ps = frozen_ps - K * lag_C")
    print("Disjoint block means vs baseline in ps. All scores include quiet minutes.")
    show("Fit", training, k, detail)
    show("Test", test, k, detail)
    show("Test early", test[:len(test)//2], k, False)
    show("Test late", test[len(test)//2:], k, False)
    show("Test subset 344-347 mV", [m for m in test if 344 <= m.mv <= 347], k, False)
    print("\ndRMS = with K minus frozen. Negative favors K. Test subsets overlap Test.")
    print("Levels can share a thermal pass. Check repeatability on another night.")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("profile")
    parser.add_argument("--freeze", type=int, required=True)
    parser.add_argument("--through", type=int, required=True)
    parser.add_argument("--detail", action="store_true", help="show per-level temperature and residual contrasts")
    args = parser.parse_args(argv)
    if not 0 < args.freeze < args.through:
        parser.error("expected 0 < freeze < through")
    from zpnet.shared.db import open_db
    counts = Counter()
    profile = cal.profile_name(args.profile)
    with open_db() as db:
        try:
            model, first, last = snapshot(db, profile, args.freeze, args.through)
        except ValueError as exc:
            parser.error(str(exc))
        print(f"Read-only {profile}  HIGH1 freeze {args.freeze}  through {args.through}"
              f"  baseline {model['reference']['lap_ns']:.9f} ns  scanning details {first+1}..{last}",
              flush=True)
        rows = archive(db, profile, args.freeze, args.through, first, last)
        all_minutes = list(minutes(rows, model, counts))
    data = [m for m in all_minutes if 330 <= m.mv <= 350]
    print("AUTO including campaign background. Counts by second", dict(counts))
    print(f"With mature lag, measured weights and |FL-RL| >= 1 ns throughout  {len(all_minutes)} min"
          f"   mean HIGH1 330-350 mV  {len(data)} min")
    if not data:
        print("No complete minutes in range.")
        return
    report(data, args.detail)


if __name__ == "__main__":
    main()
