"""Read-only, multi-campaign HIGH1 calibration.

    zt photons_multi_fit TempTarget1 300MV-1 [--block-seconds 300]
Fits linear, quadratic, and cubic raw-LAP response using only the recorded
one-second HIGH1 measurement. Older fragments without that measurement are
excluded. Historical LAP corrections are checked against their original inputs.

One campaign: fit the first 70% of usable blocks and compare frozen candidates
on the final 30%.
Multiple campaigns: select by leave-one-campaign-out validation. Degree zero
is the no-correction baseline. Validation selects the degree; it is not an
independent final test. A new campaign is needed to confirm the chosen formula.
"""
import argparse
import json
import math
import statistics as st
import sys
from collections import defaultdict

from zpnet.shared.report_db import add_read_arguments, validate_read_arguments, campaign_rows

from zpnet.shared.photons_voltage import (
    HIGH1_VOLTAGE_SOURCE, NOR11_MODEL, RAW500_ACQUISITION_ID, QFI4_ACQUISITION_ID, VOLTAGE_MODELS,
    fragment_high1, voltage_adjustment,
)

REF = 475.725600719


def get_rows(name, args):
    projection = """
        SELECT id, schema #>> '{}' AS report_schema, jsonb_build_object(
      'time',published_at_utc, 'sequence',sequence,
      'photons',jsonb_build_object(
        'snapshot_ok',photons #> '{snapshot_ok}',
        'fragment_elapsed_ms',photons #> '{fragment_elapsed_ms}',
        'stats',jsonb_build_object('reset_count',photons #> '{stats,reset_count}',
                                  'acquisition_id',photons #> '{stats,acquisition_id}'),
        'pd_out',jsonb_strip_nulls(jsonb_build_object(
            'published_high_sample',photons #> '{pd_out,published_high_sample}',
            'sample_count',photons #> '{pd_out,sample_count}',
            'high_sum_counts',photons #> '{pd_out,high_sum_counts}',
            'high_sum_squares_counts',photons #> '{pd_out,high_sum_squares_counts}',
            'high1_mv',photons #> '{pd_out,high1_mv}')),
        'normalization',photons #> '{voltage_normalization}',
        'flight',photons #> '{race,flight_ns}'),
        'measurement',measurement) AS p
    """
    for row in campaign_rows(name, projection, args):
        yield row['id'], json.loads(row['p']) if isinstance(row['p'], str) else row['p']


def observation(ident, p):
    f = p['photons']
    norm = f['normalization']
    if f['snapshot_ok'] is not True:
        return None
    pd = f['pd_out']
    source = norm.get('voltage_source') if norm is not None else None
    if norm is not None:
        model = norm['model_id']
        if model not in VOLTAGE_MODELS:
            raise ValueError(f'{ident}: unknown voltage model {model}')
        # R500 and QFI4 preserve the firmware RAW witness alongside the Pi LAP.
        acquisition = int(f['stats']['acquisition_id'])
        if acquisition != VOLTAGE_MODELS[model][0] and not (
                model == NOR11_MODEL and acquisition in (RAW500_ACQUISITION_ID, QFI4_ACQUISITION_ID)):
            raise ValueError(f'{ident}: voltage model/acquisition identity mismatch')
    if source == HIGH1_VOLTAGE_SOURCE:
        high1 = fragment_high1(norm, pd)
        if high1 is None:
            return None
    else:
        # Some archived acquisitions also published the first-sample mean.
        # A correction input by itself never establishes a HIGH1 measurement.
        if pd.get('published_high_sample') != 1 or pd.get('high1_mv') is None:
            return None
        if not pd['sample_count']:
            raise ValueError(f'{ident}: HIGH1 without first-sample observations')
        high1 = float(pd['high1_mv'])
        expected = pd['high_sum_counts'] * (3300 / 4095) / pd['sample_count']
        if not math.isclose(high1, expected, rel_tol=0, abs_tol=1e-6):
            raise ValueError(f'{ident}: HIGH1 disagrees with first-sample moments')
    pub = f['flight']
    if norm is not None:
        expected = voltage_adjustment(norm, norm['high_mv'])
        if not math.isclose(float(norm['adjustment_ns']), expected, rel_tol=0.0, abs_tol=1e-6):
            raise ValueError(f'{ident}: voltage formula closure failure')
        raw = norm['raw_flight_ns']
        n = int(raw['n'])
        if n == 0:
            return None
        if int(pub['n']) != n or abs(float(raw['mean'])+float(norm['adjustment_ns'])-float(pub['mean'])) > 1e-6:
            raise ValueError(f'{ident}: LAP closure failure')
        raw_mean = float(raw['mean'])
    else:
        measurement = p['measurement']
        if not measurement or measurement['raw_flight_ns'] is None:
            return None
        raw = measurement['raw_flight_ns']
        n = int(raw['n'])
        if n == 0:
            return None
        raw_mean = float(raw['mean'])
        if int(pub['n']) != n:
            raise ValueError(f'{ident}: raw/published count mismatch')
    from datetime import datetime
    timestamp = datetime.fromisoformat(p['time'].replace('Z','+00:00')).timestamp()
    return (int(p['sequence']),int(f['stats']['reset_count']),timestamp,
            high1,raw_mean,float(pub['mean']),n,int(f['fragment_elapsed_ms'])/1000,
            int(f['stats']['acquisition_id']))


def blocks(name, seconds, args):
    output, group, previous = [], [], None
    seen, skipped, omitted = 0, 0, 0
    def flush():
        nonlocal group, omitted
        if group:
            duration = sum(x[7] for x in group)
            if duration >= .9*seconds:
                n = sum(x[6] for x in group)
                output.append((name, sum(x[3]*x[6] for x in group)/n,
                               sum(x[4]*x[6] for x in group)/n,
                               sum(x[5]*x[6] for x in group)/n,
                               tuple(sum((x[3]-args.reference_mv)**power*x[6] for x in group)/n
                                     for power in (1, 2, 3))))
            else:
                omitted += len(group)
            group = []
    for ident,p in get_rows(name, args):
        seen += 1
        r = observation(ident,p)
        if r is None:
            skipped += 1
            flush()
            previous = None
            continue
        if previous and (r[0] != previous[0]+1 or r[1] != previous[1]
                         or r[8] != previous[8]
                         or not 0 < r[2]-previous[2] < 3):
            flush()
        group.append(r)
        if sum(x[7] for x in group) >= seconds:
            flush()
        previous = r
    flush()
    print(f'  {name}: rows={seen} skipped={skipped} complete_blocks={len(output)} omitted_partial_fragments={omitted}')
    return output


def linear_solve(matrix, rhs):
    a = [list(row)+[y] for row,y in zip(matrix,rhs)]
    n = len(a)
    for j in range(n):
        pivot = max(range(j,n),key=lambda i:abs(a[i][j]))
        a[j],a[pivot] = a[pivot],a[j]
        if abs(a[j][j]) < 1e-11:
            raise ValueError('insufficient independent voltage variation')
        for i in range(j+1,n):
            t = a[i][j]/a[j][j]
            for k in range(j,n+1):
                a[i][k] -= t*a[j][k]
    result = [0.0]*n
    for i in range(n-1,-1,-1):
        result[i] = (a[i][-1]-sum(a[i][j]*result[j] for j in range(i+1,n)))/a[i][i]
    return result


def fit(rows, degree, reference):
    scale = max(max(r[1] for r in rows)-min(r[1] for r in rows),1.0)
    groups = defaultdict(list)
    for campaign,v,y,_,moments in rows:
        # E[x^2] is not E[x]^2: pool per-fragment polynomial features exactly.
        groups[campaign].append(([moments[k-1]/scale**k for k in range(1,degree+1)],y))
    matrix = [[0.0]*degree for _ in range(degree)]
    rhs = [0.0]*degree
    for group in groups.values():
        xm = [st.fmean(r[0][i] for r in group) for i in range(degree)]
        ym = st.fmean(r[1] for r in group)
        for x,y in group:
            dx = [x[i]-xm[i] for i in range(degree)]
            for i in range(degree):
                rhs[i] += dx[i]*(y-ym)
                for j in range(degree):
                    matrix[i][j] += dx[i]*dx[j]
    return [c/scale**(i+1) for i,c in enumerate(linear_solve(matrix,rhs))]


def correction(v, coeff, ref):
    x = v-ref
    return -sum(c*x**(i+1) for i,c in enumerate(coeff))


def evaluate(rows, coeff, ref):
    groups = defaultdict(list)
    for name,v,raw,pub,moments in rows:
        adjustment = -sum(c*moments[i] for i,c in enumerate(coeff))
        groups[name].append((v,raw,pub,raw+adjustment))
    results = {}
    for name,group in groups.items():
        candidate = [r[3] for r in group]
        # fit() removes one campaign intercept. Score the same centered
        # residuals, not distance from an arbitrary first block. The latter
        # adds the first block's squared deviation to the variance and can
        # incorrectly rank a nested quadratic worse on its own training data.
        mean = st.fmean(candidate)
        errors = [x-mean for x in candidate]
        span = lambda values: max(values)-min(values)
        results[name] = (math.sqrt(st.fmean(e*e for e in errors)),
                         span([r[1] for r in group]),span([r[2] for r in group]),
                         span(candidate),candidate[-1]-candidate[0],
                         min(r[0] for r in group),max(r[0] for r in group))
    return results


def pooled_rms(rows, results):
    # fit() gives every block equal weight, even across unequal campaign
    # lengths. Use that same objective when aggregating campaign scores.
    counts = defaultdict(int)
    for row in rows:
        counts[row[0]] += 1
    return math.sqrt(math.fsum(counts[name] * result[0]**2
                              for name, result in results.items()) / len(rows))


def formula(coeff):
    return (' '.join(f'{-c:+.12g}*x^{i+1}' for i,c in enumerate(coeff))
            if coeff else '0')


def print_results(title, rows, coeff, ref):
    print('\n' + title)
    baseline = evaluate(rows, [], ref)
    for name, result in evaluate(rows, coeff, ref).items():
        rms, raw, pub, corrected, delta, vmin, vmax = result
        raw_rms = baseline[name][0]
        change = (f'{100*(1-rms/raw_rms):+.2f}%' if raw_rms else 'n/a')
        print(f'{name}: HIGH1={vmin:.3f}..{vmax:.3f}mV; raw span={raw:.6f}ns; '
              f'deployed span={pub:.6f}ns; candidate span={corrected:.6f}ns; '
              f'candidate end-start={delta:+.6f}ns; '
              f'raw centered RMS={raw_rms:.6f}ns; candidate centered RMS={rms:.6f}ns; '
              f'RMS reduction={change}')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaigns',nargs='+')
    parser.add_argument('--block-seconds',type=int,default=300)
    parser.add_argument('--max-degree',type=int,choices=(1,2,3),default=3)
    parser.add_argument('--reference-mv',type=float,default=REF)
    parser.add_argument('--simplicity-pct', type=float, default=5.0,
                        help='prefer the lowest degree within this percent of best validation RMS (default 5)')
    add_read_arguments(parser)
    a = parser.parse_args(argv[1:])
    validate_read_arguments(parser, a)
    if len(set(a.campaigns)) != len(a.campaigns) or a.block_seconds < 10 or not math.isfinite(a.reference_mv):
        parser.error('invalid campaign names, block duration, or reference')
    if not math.isfinite(a.simplicity_pct) or not 0 <= a.simplicity_pct <= 100:
        parser.error('--simplicity-pct must be finite and in 0..100')
    print('PHOTONS MULTI-CAMPAIGN HIGH1 REGRESSION')
    print(f'READ ONLY  block={a.block_seconds}s reference={a.reference_mv:.9f}mV')
    print('Archived fragments without recorded first-sample HIGH1 are excluded.')
    rows = [r for name in a.campaigns for r in blocks(name,a.block_seconds,a)]
    print('Polynomial features use HIGH1 from each fragment before pooling.')
    counts = {name: sum(r[0] == name for r in rows) for name in a.campaigns}
    if any(n < 2 for n in counts.values()):
        raise ValueError('each campaign needs at least two complete blocks of recorded HIGH1 and LAP data ' + str(counts) + '. Use --block-seconds 60 for shorter campaigns, or collect longer runs.')
    print('Score: population RMS about each evaluated campaign mean; equal weight per block.')
    print('The score measures within-campaign scatter, not absolute timing agreement between campaigns.')
    single = len(a.campaigns) == 1
    if single:
        split = int(.7 * len(rows))
        training, validation = rows[:split], rows[split:]
        if len(training) < max(10, a.max_degree + 2) or len(validation) < 4:
            raise ValueError('not enough blocks for chronological validation; collect longer or use --block-seconds 60')
        print(f'Chronological split  training={len(training)} early blocks  '
              f'validation={len(validation)} later blocks.')
        print('Coefficients are frozen from training; validation rows are never used for fitting.')
    else:
        training, validation = rows, rows
        print('Validation: each campaign held out in turn; reported formula is refitted on all campaigns.')
    candidates = {}
    for degree in range(0,a.max_degree+1):
        try:
            coeff = fit(training,degree,a.reference_mv) if degree else []
            train = evaluate(training,coeff,a.reference_mv)
            if single:
                validated = evaluate(validation,coeff,a.reference_mv)
            else:
                validated = {}
                for holdout in a.campaigns:
                    c = fit([r for r in rows if r[0]!=holdout],degree,a.reference_mv) if degree else []
                    validated.update(evaluate([r for r in rows if r[0]==holdout],c,a.reference_mv))
            train_rms = pooled_rms(training,train)
            cv_rms = pooled_rms(validation,validated)
            candidates[degree] = (coeff,train,train_rms,cv_rms)
            print(f'degree={degree}: train centered RMS={train_rms:.6f} ns; '
                  f'validation centered RMS={cv_rms:.6f} ns; A(V)={formula(coeff)} ns')
            for name, result in validated.items():
                print(f'  validation {name}: RMS={result[0]:.6f}ns; '
                      f'span={result[3]:.6f}ns; end-start={result[4]:+.6f}ns')
        except ValueError as exc:
            print(f'degree={degree}: unidentifiable ({exc})')
    minimum = min(value[3] for value in candidates.values())
    best = min(degree for degree, value in candidates.items()
               if value[3] <= minimum * (1 + a.simplicity_pct / 100))
    coeff,train,_,_ = candidates[best]
    print(f'\nSELECTED degree={best} (selection={"chronological validation" if single else "leave-one-campaign-out"}; '
          f'simplicity={a.simplicity_pct:g}%)')
    print(f'x = HIGH1_MV - {a.reference_mv:.9f}')
    print('CORRECTION A(V) = '+formula(coeff)+' ns')
    print('A(V) is relative to reference; any constant shift leaves drift unchanged.')
    print_results('TRAINING / REFIT', training, coeff, a.reference_mv)
    if single:
        print_results('LATER VALIDATION (same frozen coefficients)', validation, coeff, a.reference_mv)
        # Centering each split is appropriate for scatter but hides a shift of
        # its mean. Expose that separately; a quiet later interval can still
        # sit at a different timing level than the training interval.
        mean = lambda rr, cc: st.fmean(r[2] - sum(c*r[4][i] for i,c in enumerate(cc)) for r in rr)
        print(f'Mean shift validation-minus-training: '
              f'raw={mean(validation,[])-mean(training,[]):+.6f}ns; '
              f'candidate={mean(validation,coeff)-mean(training,coeff):+.6f}ns')
    print('Cautions: campaign-specific offsets removed; only within-campaign drift assessed.')
    print('Degree zero means no voltage correction. Validation selects the model, not an independent final confirmation.')
    print('RMS describes pooled block means, not individual-race SD. The old first-block-anchored RMS is retired.')
    print('Only rows with recorded voltage and raw-LAP witnesses used. Test the frozen formula on new campaigns.')
    print('No data, model coefficients, or producer state modified.')


if __name__ == '__main__':
    main(sys.argv)

