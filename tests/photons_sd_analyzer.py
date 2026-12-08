"""Find repeatable associations with LANTERN's recorded 60-second LAP SD.

    zt photons_sd_analyzer                     # all SD<number> campaigns
    zt photons_sd_analyzer SD1 SD2 SD3
    zt photons_sd_analyzer SD1 SD2 --fast      # higher database load
    zt photons_sd_analyzer --self-test         # no database or hardware

Read-only, standard library, no normalization or actuator commands. A sample is
one complete, nonoverlapping 60-second population of published 1-second LAP
means. Each target is read from PHOTONS, independently checked against its
recorded LAP means, and paired with context over exactly those same seconds.
Campaigns, acquisition epochs, gaps and normalization changes are not bridged.
Report is descriptive, not causal; held-out chronological prediction is a check
against overfitting, not proof of a physical mechanism. Comparator settings are
not recorded by PHOTONS. Keep a separate record of physical changes.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import math
import statistics as st
import sys
import time


SCHEMA = 'PI_PHOTONS_LAP_SCATTER_V1'
POPULATION = 'PUBLISHED_ONE_SECOND_LAP_MEANS'
WINDOW = 60
MIN_FIT = 24
MIN_TEST = 8
RIDGE = 1.0

# Page first, then extract JSON; do not transfer the large canonical payloads.
PROJECTION = """
WITH page AS MATERIALIZED (
    SELECT id, ts, campaign, sequence, payload
      FROM campaign_detail
     WHERE campaign_type = 'LANTERN' AND campaign = %s
       AND id > %s AND id <= %s
     ORDER BY id LIMIT %s
), unpacked AS MATERIALIZED (
    SELECT page.id, page.ts, page.campaign AS name, page.sequence, doc.*
      FROM page CROSS JOIN LATERAL jsonb_to_record(page.payload) AS doc(
        schema jsonb, campaign jsonb, photons jsonb, lap_scatter jsonb,
        published_at_utc jsonb,
        rtd jsonb, environment jsonb, laser_dac jsonb, gnss jsonb)
)
SELECT id, ts, name, sequence, schema #>> '{}' AS report_schema,
       published_at_utc #>> '{}' AS observed_utc,
       campaign->>'campaign_id' AS campaign_id,
       photons #>> '{stats,update_count}' AS update_count,
       photons #>> '{stats,reset_count}' AS reset_count,
       photons #>> '{stats,acquisition_id}' AS acquisition_id,
       photons #>> '{voltage_normalization,model_id}' AS model_id,
       photons->>'fragment_period_ns' AS period_ns,
       photons->>'snapshot_ok' AS snapshot_ok,
       photons #>> '{race,flight_ns,n}' AS races,
       photons #>> '{race,flight_ns,mean}' AS lap_ns,
       photons #>> '{race,flight_ns,stddev}' AS race_sd_ns,
       photons #>> '{race,attempts_this_fragment}' AS attempts,
       photons #>> '{pd_out,high1_mv}' AS high1_mv,
       photons #>> '{pd_out,sample_count}' AS high1_n,
       laser_dac->>'commanded_dac_v' AS dac_v,
       laser_dac->>'mode' AS dac_mode,
       gnss->>'altitude_m' AS altitude_m,
       CASE WHEN rtd->>'status' = 'OK' THEN rtd->>'temperature_c' END AS rtd_c,
       CASE WHEN environment #>> '{pd,status}' = 'OK'
            THEN environment #>> '{pd,temperature_c}' END AS pd_c,
       CASE WHEN environment #>> '{pi,status}' = 'OK'
            THEN environment #>> '{pi,temperature_c}' END AS pi_c,
       CASE WHEN environment #>> '{out,status}' = 'OK'
            THEN environment #>> '{out,temperature_c}' END AS out_c,
       lap_scatter->>'schema' AS scatter_schema,
       lap_scatter->>'population' AS scatter_population,
       lap_scatter #> '{windows,60_sec}' AS scatter
  FROM unpacked ORDER BY id
"""


def num(value):
    if value is None:
        return None
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f'nonfinite recorded number: {value!r}')
    return v


def mean(xs):
    return st.fmean(xs) if xs else None


def quantile(xs, q):
    a = sorted(xs)
    p = (len(a) - 1) * q
    i = int(p)
    return a[i] + (a[min(i + 1, len(a) - 1)] - a[i]) * (p - i)


@dataclass
class Block:
    campaign: str
    epoch: tuple
    end_id: int
    end_time: str
    end_update: int
    sd_ps: float
    features: dict
    mode: str


def decode(row):
    if (row['report_schema'] != 'PHOTONS_V1' or row['scatter_schema'] != SCHEMA
            or row['scatter_population'] != POPULATION):
        return None, 'pre_update_or_other_schema'
    if str(row['snapshot_ok']).lower() != 'true' or int(row['period_ns']) != 1_000_000_000:
        return None, 'not_complete_cadence'
    if any(row[k] is None for k in ('campaign_id', 'sequence', 'update_count', 'reset_count',
                                    'acquisition_id', 'model_id')):
        raise ValueError(f"missing canonical identity at id {row['id']}")
    if int(row['races']) == 0:
        return None, 'no_laps'
    if row['lap_ns'] is None:
        raise ValueError(f"populated LAP missing mean at id {row['id']}")
    return row, None


def identity(row):
    return (row['name'], row['campaign_id'], row['reset_count'],
            row['acquisition_id'], row['model_id'])


def contiguous(a, b):
    return (identity(a) == identity(b) and int(b['sequence']) == int(a['sequence']) + 1
            and int(b['update_count']) == int(a['update_count']) + 1)


SENSORS = ('rtd_c', 'pd_c', 'pi_c', 'out_c')
GROUPS = {
    'thermal_level': SENSORS,
    'thermal_gradient': ('rtd_minus_pd_c', 'pd_minus_out_c', 'pi_minus_pd_c'),
    'thermal_dynamics': ('rtd_change_c', 'pd_change_c', 'rtd_range_c', 'pd_range_c'),
    'laser_drive': ('dac_v', 'dac_range_v'),
    'optical_amplitude': ('high1_mv', 'high1_sd_mv'),
    'altitude': ('altitude_m', 'altitude_range_m'),
}
DIAGNOSTICS = ('race_sd_ps', 'acceptance_pct', 'races_per_sec', 'lap_mean_ns')


def make_block(rows):
    """Use persisted target only, with an independent exact-population audit."""
    last = rows[-1]
    w = last['scatter']
    end = int(last['update_count'])
    if (w['n'] != WINDOW or w['span_seconds'] != WINDOW
            or w['end_update_count'] != end or w['start_after_update_count'] != end - WINDOW
            or int(rows[0]['update_count']) != end - WINDOW + 1):
        return None, 'window_not_exact'
    sd = num(w['sd_ps'])
    if sd is None or sd < 0:
        raise ValueError(f"invalid populated SD at id {last['id']}")
    # Producer quantizes each mean to femtoseconds before calculating moments.
    # Repeat with integer arithmetic, not an unstable subtraction of floats.
    values = [round(num(r['lap_ns']) * 1_000_000) for r in rows]
    n = len(values)
    total = sum(values)
    squares = sum(v*v for v in values)
    audited = math.sqrt((n*squares - total*total)/(n*(n-1))) / 1000
    if not math.isclose(sd, audited, abs_tol=0.002, rel_tol=1e-8):
        raise ValueError(f"SD population mismatch at id {last['id']}: stored={sd} recomputed={audited}")
    if not math.isclose(num(w['se_ps']), sd/math.sqrt(n), abs_tol=0.002, rel_tol=1e-8):
        raise ValueError(f"SE population mismatch at id {last['id']}")
    if not math.isclose(num(w['mean_ns']), total/(n*1_000_000), abs_tol=0.000002, rel_tol=0):
        raise ValueError(f"LAP population mean mismatch at id {last['id']}")

    def series(key):
        vals = [num(r[key]) for r in rows]
        return vals if all(v is not None for v in vals) else []

    f = {}
    for key in SENSORS + ('dac_v', 'altitude_m', 'high1_mv'):
        xs = series(key)
        if key == 'high1_mv' and any(int(r['high1_n'] or 0) == 0 for r in rows):
            xs = []
        f[key] = mean(xs)
        if key in ('rtd_c', 'pd_c'):
            f[key[:-2] + '_change_c'] = xs[-1] - xs[0] if xs else None
            f[key[:-2] + '_range_c'] = max(xs) - min(xs) if xs else None
        if key == 'dac_v':
            f['dac_range_v'] = max(xs) - min(xs) if xs else None
        if key == 'altitude_m':
            f['altitude_range_m'] = max(xs) - min(xs) if xs else None
        if key == 'high1_mv':
            f['high1_sd_mv'] = st.stdev(xs) if xs else None
    for label, a, b in (('rtd_minus_pd_c', 'rtd_c', 'pd_c'),
                        ('pd_minus_out_c', 'pd_c', 'out_c'),
                        ('pi_minus_pd_c', 'pi_c', 'pd_c')):
        f[label] = f[a] - f[b] if f[a] is not None and f[b] is not None else None
    race_n = sum(int(r['races']) for r in rows)
    attempts = [r['attempts'] for r in rows]
    total_attempts = sum(int(a) for a in attempts) if all(a is not None for a in attempts) else 0
    race_sd = series('race_sd_ns')
    f['race_sd_ps'] = 1000 * mean(race_sd) if race_sd else None
    f['acceptance_pct'] = 100 * race_n / total_attempts if total_attempts else None
    f['races_per_sec'] = race_n / WINDOW
    f['lap_mean_ns'] = total / (n*1_000_000)
    modes = {str(r['dac_mode']) for r in rows}
    mode = next(iter(modes)) if len(modes) == 1 else 'MIXED'
    return Block(last['name'], identity(last), int(last['id']), str(last.get('observed_utc') or last['ts']), end, sd, f, mode), None


def blocks_from(rows):
    blocks, losses = [], Counter()
    pending = []
    for row in rows:
        row, reason = decode(row)
        if row is None:
            losses[reason] += 1
            losses['discarded_partial_seconds'] += len(pending)
            pending = []
            continue
        if pending and not contiguous(pending[-1], row):
            losses['chronology_breaks'] += 1
            losses['discarded_partial_seconds'] += len(pending)
            pending = []
        pending.append(row)
        if len(pending) == WINDOW:
            block, reason = make_block(pending)
            if block is None:
                losses[reason] += 1
                # Keep shifting until the persisted window is available, e.g.
                # immediately after a deployment or a restored history gap.
                pending.pop(0)
            else:
                blocks.append(block)
                pending = []
    losses['discarded_partial_seconds'] += len(pending)
    return blocks, losses


def scan(names, args, *, projection=PROJECTION):
    from zpnet.shared.db import DatabaseWorkerSession
    from zpnet.shared.report_db import _read
    # Same read-only short transactions, pacing and bounded work as the existing
    # reports. A single ceiling freezes the append-only report population.
    with DatabaseWorkerSession(row_dict=True) as session:
        def read(sql, params=()):
            return _read(sql, params, session=session, fast=args.fast)
        if not names:
            names = [r['campaign'] for r in read("""
                SELECT DISTINCT campaign FROM campaign_master
                 WHERE campaign_type = 'LANTERN' AND campaign ~ '^SD[0-9]+$'
            """)]
            names.sort(key=lambda s: (int(s[2:]), s))
        if not names:
            raise ValueError('No SD<number> campaigns found; supply campaign names explicitly')
        # Freeze each campaign's ceiling before scanning any campaign.
        ceilings = {}
        for name in names:
            result = read("""SELECT id FROM campaign_detail WHERE campaign_type = 'LANTERN'
                               AND campaign = %s ORDER BY id DESC LIMIT 1""", (name,))
            ceilings[name] = int(result[0]['id']) if result else 0
        for name, ceiling in ceilings.items():
            print(f'[read] {name}: through id {ceiling}, {"FAST" if args.fast else "PACED"}',
                  file=sys.stderr, flush=True)
            after = 0
            count = 0
            delay = args.batch_pause
            progress = time.monotonic()
            while after < ceiling:
                if delay:
                    time.sleep(min(delay, 30))
                started = time.monotonic()
                batch = read(projection, (name, after, ceiling, args.batch_size))
                delay = max(args.batch_pause, args.read_backoff*(time.monotonic()-started))
                if not batch:
                    break
                after = int(batch[-1]['id'])
                count += len(batch)
                yield from batch
                if time.monotonic()-progress >= 15:
                    print(f'[read] {name}: {count:,} rows', file=sys.stderr, flush=True)
                    progress = time.monotonic()
            print(f'[read] {name}: {count:,} rows complete', file=sys.stderr, flush=True)


def ranks(xs):
    order = sorted(range(len(xs)), key=xs.__getitem__)
    out = [0.0] * len(xs)
    i = 0
    while i < len(xs):
        j = i + 1
        while j < len(xs) and xs[order[j]] == xs[order[i]]:
            j += 1
        for k in order[i:j]:
            out[k] = (i+j-1)/2
        i = j
    return out


def corr(x, y):
    if len(x) < 3 or min(x) == max(x) or min(y) == max(y):
        return None
    return st.correlation(x, y)


def spearman(x, y):
    return corr(ranks(x), ranks(y))


def within_corr(blocks, key):
    # Rank and center within each physical campaign/epoch. Fixed settings
    # contribute no spurious between-campaign correlation.
    grouped = defaultdict(list)
    for b in blocks:
        if b.features[key] is not None:
            grouped[b.epoch].append(b)
    xx, yy = [], []
    for group in grouped.values():
        x = [b.features[key] for b in group]
        y = [b.sd_ps for b in group]
        if len(x) < 4 or min(x) == max(x) or min(y) == max(y):
            continue
        a, c = ranks(x), ranks(y)
        sx, sy = st.pstdev(a), st.pstdev(c)
        ax, cy = mean(a), mean(c)
        xx.extend((v-ax)/sx for v in a)
        yy.extend((v-cy)/sy for v in c)
    return corr(xx, yy), len(xx)


def describe(blocks, key):
    pairs = [(b.features[key], b.sd_ps) for b in blocks if b.features[key] is not None]
    if not pairs:
        return None
    x, y = zip(*pairs)
    within, wn = within_corr(blocks, key)
    return len(x), min(x), max(x), spearman(x, y), within, wn


def fmt(x, digits=3):
    return '---' if x is None else f'{x:.{digits}f}'


def describe_bins(blocks, key):
    pairs = sorted((b.features[key], b.sd_ps) for b in blocks if b.features[key] is not None)
    if len(pairs) < 8 or pairs[0][0] == pairs[-1][0]:
        return
    # Quantile cuts never split identical predictor settings across bins.
    cuts = sorted(set(quantile([x for x, _ in pairs], i/4) for i in (1,2,3)))
    groups = defaultdict(list)
    for x,y in pairs:
        groups[sum(x > c for c in cuts)].append((x,y))
    print(f'  {key}:')
    for group in groups.values():
        x,y = zip(*group)
        print(f'    {min(x):10.5f} .. {max(x):10.5f}  n={len(y):5d}  '
              f'median={st.median(y):9.2f} ps  p90={quantile(y,.9):9.2f} ps  '
              f'SD<100={100*sum(v<100 for v in y)/len(y):5.1f}%')


def joint_ranges(blocks):
    """Descriptive joint thermal/drive map; fixed-width physical bins."""
    groups = defaultdict(list)
    for b in blocks:
        t, v = b.features['rtd_c'], b.features['dac_v']
        if t is not None and v is not None:
            # 0.25 C x 20 mV cells; units make the map repeatable across runs.
            groups[(math.floor(t*4), math.floor(v*50+1e-9))].append(b.sd_ps)
    eligible = [(k,y) for k,y in groups.items() if len(y)>=3]
    if not eligible:
        print('  Joint RTD/DAC map: fewer than three windows in every cell.')
        return
    print('  Joint RTD/DAC map: 0.25 C x 20 mV cells, at least 3 windows; best 12 by median SD:')
    for (t,v), y in sorted(eligible,key=lambda item: st.median(item[1]))[:12]:
        print(f'    RTD [{t/4:.2f},{(t+1)/4:.2f}) C  DAC [{v/50:.3f},{(v+1)/50:.3f}) V '
              f'n={len(y):5d} median={st.median(y):9.2f} ps  p90={quantile(y,.9):9.2f} ps  '
              f'SD<100={100*sum(x<100 for x in y)/len(y):5.1f}%')
    print(f'  {len(eligible)} populated cells; {len(groups)-len(eligible)} sparse cells omitted.')


def solve(a, b):
    """Small ridge normal system, partial pivoting; intercept not penalized."""
    m = [list(row)+[v] for row,v in zip(a,b)]
    n = len(b)
    for i in range(n):
        p = max(range(i,n), key=lambda j: abs(m[j][i]))
        m[i],m[p] = m[p],m[i]
        pivot = m[i][i]
        if abs(pivot) < 1e-12:
            raise ArithmeticError('singular model')
        m[i] = [v/pivot for v in m[i]]
        for j in range(n):
            if j != i:
                f = m[j][i]
                m[j] = [x-f*y for x,y in zip(m[j],m[i])]
    return [row[-1] for row in m]


def target(b):
    return math.log1p(b.sd_ps)


def predictions(train, test, keys, nonlinear=False):
    # No test-set information enters feature scaling, model or intercept.
    scaling = {}
    for k in keys:
        x = [b.features[k] for b in train]
        sd = st.pstdev(x)
        if sd > 1e-12:
            scaling[k] = (mean(x), sd)
    def basis(b):
        z = {k: (b.features[k]-mu)/sd for k,(mu,sd) in scaling.items()}
        row = [1.0, *z.values()]
        if nonlinear:
            row.extend(v*v for v in z.values())
            for a,c in (('rtd_c','dac_v'), ('pd_c','dac_v'), ('rtd_c','high1_mv'),
                        ('dac_v','high1_mv')):
                if a in z and c in z:
                    row.append(z[a]*z[c])
        return row
    x = [basis(b) for b in train]
    y = [target(b) for b in train]
    p = len(x[0])
    a = [[sum(r[i]*r[j] for r in x) + (RIDGE if i==j and i else 0.0)
          for j in range(p)] for i in range(p)]
    coef = solve(a, [sum(r[i]*v for r,v in zip(x,y)) for i in range(p)])
    return [max(0.0, sum(c*v for c,v in zip(coef,basis(b)))) for b in test]


def chronological_folds(blocks):
    # Use earlier campaigns to predict later ones when possible. Otherwise use
    # expanding chronological blocks; no overlap or randomized shuffling.
    ordered = sorted(blocks, key=lambda b:b.end_id)
    campaigns = []
    for b in ordered:
        # Separate physical runs even if an operator reuses a campaign name.
        key = b.epoch[:2]
        if not campaigns or campaigns[-1][0] != key:
            campaigns.append((key, []))
        campaigns[-1][1].append(b)
    folds = []
    previous = []
    for key, group in campaigns:
        if len(previous) >= MIN_FIT and len(group) >= MIN_TEST:
            folds.append((previous[:], group, '/'.join(map(str,key))))
        previous.extend(group)
    if folds:
        return folds, 'forward by campaign (entire later campaign held out)'
    for start_frac, end_frac in ((.5,.7),(.7,1.0)):
        start, end = int(len(ordered)*start_frac), int(len(ordered)*end_frac)
        if start >= MIN_FIT and end-start >= MIN_TEST:
            folds.append((ordered[:start], ordered[start:end], f'blocks {start+1}..{end}'))
    return folds, 'expanding chronological split within available campaigns'


def model_report(blocks):
    allkeys = tuple(k for group in GROUPS.values() for k in group)
    # Exclude unavailable, constant or nearly absent predictors explicitly. All
    # compared models then use identical complete blocks and identical folds.
    keys = []
    excluded = []
    for k in allkeys:
        x = [b.features[k] for b in blocks if b.features[k] is not None]
        if len(x) < .9*len(blocks) or len(x)<2 or min(x)==max(x):
            excluded.append(k)
        else:
            keys.append(k)
    common = [b for b in blocks if all(b.features[k] is not None for k in keys)]
    print('\nFORWARD PREDICTION OF log(1 + SD_PS) — COMMON POPULATION')
    print(f'  {len(common):,}/{len(blocks):,} complete blocks; excluded (constant/missing): '
          + (', '.join(excluded) or 'none'))
    if not keys:
        print('  No varying, sufficiently observed predictors. Vary a setting in a controlled future campaign.')
        return
    folds, policy = chronological_folds(common)
    print('  Validation:', policy)
    if not folds:
        print(f'  Insufficient data: need at least {MIN_FIT} training and {MIN_TEST} later blocks.')
        return
    for train,test,label in folds:
        print(f'    {label}: train={len(train):,} test={len(test):,}')
    models = [('intercept only', (), False)]
    models += [(g, tuple(k for k in v if k in keys), True) for g,v in GROUPS.items()
               if any(k in keys for k in v)]
    models += [('all linear', tuple(keys), False), ('all nonlinear', tuple(keys), True)]
    # Ablation: does removing a predictor family hurt prediction of new data?
    models += [('without '+g, tuple(k for k in keys if k not in v), True)
               for g,v in GROUPS.items() if any(k in keys for k in v)]
    results = []
    for name,ks,nonlinear in models:
        errors = []
        per_fold = []
        for train,test,label in folds:
            pred = predictions(train,test,ks,nonlinear)
            err = [(p-target(b))**2 for p,b in zip(pred,test)]
            errors.extend(err)
            per_fold.append(math.sqrt(mean(err)))
        results.append((name,math.sqrt(mean(errors)),per_fold))
    baseline = results[0][1]
    full = next(v for name,v,_ in results if name=='all nonlinear')
    print(f'  {"MODEL":28} {"RMSE(log)":>11} {"vs BASE":>10} {"FOLD RMSE":>22}')
    for name,value,per_fold in results:
        improve = 100*(1-value/baseline) if baseline else None
        print(f'  {name:28} {value:11.4f} {fmt(improve,1):>9}%  '+', '.join(fmt(v,3) for v in per_fold))
    print('  Ablation: positive means removing that family worsened held-out prediction.')
    for name,value,_ in results:
        if name.startswith('without '):
            print(f'    {name[8:]:22} {value-full:+.4f} log-RMSE')
    print('  Ridge penalty fixed in advance; no tuning on held-out outcomes.')
    print('  Coverage/constant screening uses predictor availability across the report.')
    print('  Correlated predictors and extrapolation can obscure individual effects.')


def report(blocks, losses):
    print('LANTERN SD FACTOR ANALYZER — READ ONLY')
    print('Target: persisted 60-SEC SD (ps), nonoverlapping complete populations')
    print('Excluded:', ', '.join(f'{k}={v:,}' for k,v in sorted(losses.items()) if v) or 'none')
    if not blocks:
        print('No complete post-update 60-second populations. Collect more data.')
        return
    # Never pool distinct acquisition/normalization regimes.
    regimes = defaultdict(list)
    for b in blocks:
        regimes[b.epoch[-2:]].append(b)
    for regime, data in regimes.items():
        print(f'\nACQUISITION/MODEL {regime}: {len(data):,} independent-in-time windows (not necessarily statistically independent)')
        campaigns = defaultdict(list)
        for b in data:
            campaigns[b.epoch[:2]].append(b)
        print(f'  {"CAMPAIGN":18} {"N":>7} {"MEDIAN PS":>11} {"P90 PS":>11} {"<100 PS":>9} {"<300 PS":>9} {"RTD RANGE C":>20} {"DAC RANGE V":>20}')
        for (name,cid), group in campaigns.items():
            y = [b.sd_ps for b in group]
            def rng(key):
                x=[b.features[key] for b in group if b.features[key] is not None]
                return f'{min(x):.3f}..{max(x):.3f}' if x else '---'
            print(f'  {name+"#"+str(cid):18} {len(y):7,d} {st.median(y):11.2f} {quantile(y,.9):11.2f} '
                  f'{100*sum(v<100 for v in y)/len(y):8.1f}% {100*sum(v<300 for v in y)/len(y):8.1f}% '
                  f'{rng("rtd_c"):>20} {rng("dac_v"):>20}')
        print('  DAC modes:', dict(Counter(b.mode for b in data)))
        print('\nRANK CORRELATIONS WITH SD — sign: positive means more dispersion')
        print(f'  {"FACTOR":23} {"N":>7} {"MIN":>12} {"MAX":>12} {"POOLED":>9} {"WITHIN":>9} {"WITHIN N":>9}')
        for key in tuple(k for g in GROUPS.values() for k in g)+DIAGNOSTICS:
            d=describe(data,key)
            if d is None:
                print(f'  {key:23} no complete context')
                continue
            n,lo,hi,pooled,within,wn=d
            print(f'  {key:23} {n:7,d} {lo:12.5f} {hi:12.5f} {fmt(pooled):>9} {fmt(within):>9} {wn:9,d}')
        print('  race_sd_ps, acceptance_pct, races_per_sec, lap_mean_ns are diagnostic associations, not independent causes.')
        print('\nOPERATING RANGES — descriptive quartile bins, including nonlinear behavior')
        for key in ('rtd_c','pd_c','out_c','rtd_minus_pd_c','rtd_range_c','dac_v','high1_mv','high1_sd_mv'):
            describe_bins(data,key)
        joint_ranges(data)
        model_report(data)
        print('\nBEST AND WORST OBSERVED COMPLETE WINDOWS (not inferred optima)')
        for label, ordered in (('BEST', sorted(data,key=lambda b:b.sd_ps)[:3]),
                               ('WORST', sorted(data,key=lambda b:b.sd_ps,reverse=True)[:3])):
            for b in ordered:
                f=b.features
                print(f'  {label:5} {b.campaign:12} id={b.end_id} {b.end_time} SD={b.sd_ps:.2f} ps '
                      f'RTD={fmt(f["rtd_c"])} PD={fmt(f["pd_c"])} DAC={fmt(f["dac_v"],6)} '
                      f'HIGH1={fmt(f["high1_mv"])} acceptance={fmt(f["acceptance_pct"],2)}%')
    print('\nInterpretation: low SD is repeatability, not absolute timing accuracy. Comparator threshold, '
          'heater commands, unmeasured component temperatures and other physical changes may confound these results.')


def self_test():
    import random
    rng = random.Random(42)
    def fixture(i, cid, sd, temp):
        # Exact producer-style moments for one nonoverlapping window.
        values=[round((5140 + rng.gauss(0,sd/1000))*1e6) for _ in range(60)]
        n=len(values); total=sum(values); squares=sum(v*v for v in values)
        s=math.sqrt((n*squares-total*total)/(n*(n-1)))/1000
        w={'n':n,'span_seconds':n,'end_update_count':i+60,'start_after_update_count':i,
           'mean_ns':total/(n*1e6),'sd_ps':s,'se_ps':s/math.sqrt(n)}
        return [dict(id=i+j+1, ts='synthetic', name=f'SD{cid}',sequence=i+j+1,
                     report_schema='PHOTONS_V1',campaign_id=cid,update_count=i+j+1,
                     reset_count=0,acquisition_id=1,model_id=11,period_ns=1_000_000_000,
                     snapshot_ok='true',races=844,lap_ns=v/1e6,race_sd_ns=1.5,attempts=844,
                     high1_mv=440+rng.gauss(0,.1),high1_n=844,dac_v=1.78,dac_mode='MANUAL',
                     altitude_m=3,rtd_c=temp,pd_c=temp-.3,pi_c=28,out_c=23,
                     scatter_schema=SCHEMA,scatter_population=POPULATION,
                     scatter=w if j==59 else None) for j,v in enumerate(values)]
    rows=[]
    for i in range(80):
        temp=24+rng.random()*4
        rows.extend(fixture(i*60,1+i//40,40+150*(temp-24),temp))
    blocks, losses=blocks_from(rows)
    assert len(blocks)==80 and not any(losses.values())
    assert spearman([b.features['rtd_c'] for b in blocks],[b.sd_ps for b in blocks])>.9
    folds,policy=chronological_folds(blocks)
    assert len(folds)==1 and len(folds[0][0])==len(folds[0][1])==40
    train,test,_=folds[0]
    base=mean([(p-target(b))**2 for p,b in zip(predictions(train,test,()),test)])
    thermal=mean([(p-target(b))**2 for p,b in zip(predictions(train,test,('rtd_c',),True),test)])
    assert thermal<base*.35
    # Chronology breaks cannot be bridged; a pre-update row cannot be used.
    partial=rows[:20]+[dict(rows[20],scatter_schema=None)]+rows[21:60]
    assert not blocks_from(partial)[0]
    # Wrong recorded SD is a system integrity failure, not an exclusion.
    damaged=rows[:60].copy(); damaged[-1]=dict(damaged[-1],scatter=dict(damaged[-1]['scatter'],sd_ps=0))
    try:
        blocks_from(damaged)
    except ValueError as exc:
        assert 'SD population mismatch' in str(exc)
    else:
        raise AssertionError('bad SD was accepted')
    assert within_corr(blocks,'dac_v')==(None,0)
    assert ranks([3,1,1,4])==[2,0.5,0.5,3]
    import contextlib
    import io
    output = io.StringIO()
    with contextlib.redirect_stdout(output):
        report(blocks, losses)
    assert 'without thermal_level' in output.getvalue()
    assert 'Joint RTD/DAC map' in output.getvalue()
    print('PHOTONS SD ANALYZER: persisted population, gaps, schema, correlation, holdout, fixed factors, report PASS')


def main(argv):
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('campaigns',nargs='*',help='exact campaign names; default SD<number>')
    parser.add_argument('--self-test',action='store_true')
    # Keep self-test usable outside ZPNet. Use the shared pacing options for live scans.
    if '--self-test' in argv[1:]:
        parser.parse_args(argv[1:])
        self_test()
        return 0
    from zpnet.shared.report_db import add_read_arguments,validate_read_arguments
    add_read_arguments(parser)
    args=parser.parse_args(argv[1:])
    validate_read_arguments(parser,args)
    if len(set(args.campaigns))!=len(args.campaigns):
        parser.error('duplicate campaign names')
    blocks,losses=blocks_from(scan(args.campaigns,args))
    report(blocks,losses)
    return 0


if __name__=='__main__':
    raise SystemExit(main(sys.argv))
