"""Read-only NOR14-HIGH1, NOR14-QFI and historical NOR14-Q campaign reports.

    zt photons_nor14 --self-test
    zt photons_nor14 --live 10
    zt photons_nor14 NOR14Heat1 --fast
    zt photons_nor14 NOR14Heat1 --compare --seq-end 22229 --fast
    zt photons_nor14 NOR14Heat1 --compare --seq-start 22230 --fast
    zt photons_nor14 NOR14Heat1 --noise --fast
    zt photons_nor14 NOR14Heat1 --noise --seconds 600 --fast
    zt photons_nor14 NOR14Heat1 --sensor pd --csv
    zt photons_nor14 NOR14Cal1 --q --seq-start 104159 --fast
    zt photons_nor14
    zt photons_nor14 --status
    zt photons_nor14 --readiness
    zt photons_nor14 --readiness --mv-min 320 --mv-max 400
    zt photons_nor14 --readiness --q-min 0.250 --q-max 0.550 --revision 128
    zt photons_nor14 --coefficients
    zt photons_nor14 --coefficients ClosedQH1FI
    zt photons_nor14 --coefficients ClosedQH1

For live operation, declare the measured PD200T setting between campaigns
with pc photons set_comparator threshold_mv=375 (example in mV).
After a fresh fragment, pc photons set_calibration accepts sensor=q for
NOR14-QFI or sensor=high1 for NOR14-HIGH1. New profiles default to HIGH1.
Use separate profiles for different thresholds, drive modes and primaries.
The --q option below is for offline replay only.

Campaign reports show recorded LAP sources before thermal exclusions.
Keep the same threshold and optical path. SERVO segments use the HIGH1 target.
The Pi stores photons.nor14 in campaign_detail alongside both thermal sensors.
R and F are paired edge intervals relative to their respective MOD writes.
They have different electronic delays. Compare movement, not absolute offsets.
Only --q (alias --high1) fits curves, entirely in memory. No hardware commands, DB writes
or changes to the published LAP.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from contextlib import closing, contextmanager
import csv
from itertools import groupby, islice
import json
import math
from pathlib import Path
import socket
import statistics as st
import sys
import time
from typing import NamedTuple

if __package__:
    from . import photons_sd_analyzer as sd
else:
    import photons_sd_analyzer as sd
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.shared.display_format import nor14_baseline
from zpnet.shared.nor14_grid import Surface, rating
from zpnet.processes.photons import nor12r, nor14_alpha as alpha
from zpnet.shared.photons_voltage import RAW500_ACQUISITION_ID, QFI4_ACQUISITION_ID, NOR15_MODEL, SERVO_THRESHOLD_MV

CAPTURES = {
    schema: (acq, pulse, nor12r.PAIRED_MODELS if acq == QFI4_ACQUISITION_ID else (nor12r.LEGACY_Q_MODEL,), losses)
    for acq, (schema, pulse, losses) in alpha.PROTOCOLS.items()
}
PREDICTIONS = ('APPLIED', 'INTERPOLATED', 'CLAMPED', 'PROVISIONAL')
MODELS = {'RAW': 'raw_ns', 'NOR14-A': 'nor14_a_ns',
          'NOR14-B': 'nor14_b_ns', 'NOR14-C': 'nor14_c_ns'}


def projection(start, end, *, high1=False):
    # sd.scan binds the campaign, ID bounds and page size. Only decimal integers
    # go into the extra predicates. Select before LIMIT and JSON expansion.
    bounds = ''
    if start is not None:
        bounds += f' AND sequence >= {start:d}'
    if end is not None:
        bounds += f' AND sequence <= {end:d}'
    return f"""
WITH page AS MATERIALIZED (
    SELECT id, ts, campaign, sequence, payload FROM campaign_detail
     WHERE campaign_type='LANTERN' AND campaign=%s AND id>%s AND id<=%s{bounds}
     ORDER BY id LIMIT %s
)""" + (REPLAY if high1 else UNPACK)


# Keep the wire moments as JSON integers so covariance survives subtraction.
DETAIL = """, unpacked AS MATERIALIZED (
    SELECT page.id, page.ts, page.campaign AS name, page.sequence, d.*
    FROM page CROSS JOIN LATERAL jsonb_to_record(page.payload) AS d(
        schema jsonb, campaign jsonb, photons jsonb, nor12r jsonb, nor14_calibration jsonb, laser_dac jsonb,
        rtd jsonb, environment jsonb, context_timing jsonb, gnss jsonb)
)
"""

# Rebuild only the learner's inputs. Never import a published calibration or
# its already adjusted alpha into a run started from a fresh reference.
REPLAY = DETAIL + """
SELECT id, name, sequence, schema #>> '{}' AS schema, campaign, nor12r - 'lap_buckets' AS nor12r, laser_dac,
       jsonb_build_object(
         'stats', photons->'stats', 'recovery', photons->'recovery',
         'snapshot_ok', photons->'snapshot_ok', 'fragment_period_ns', photons->'fragment_period_ns',
         'nor14', photons->'nor14', 'race', photons->'race',
         'core', jsonb_build_object('input_count', photons #> '{core,input_count}',
                                    'dwt_cycles_per_second', photons #> '{core,dwt_cycles_per_second}'),
         'science', jsonb_build_object('excluded', photons #> '{science,excluded}'),
         'voltage_normalization', photons->'voltage_normalization', 'pd_out', photons->'pd_out'
       ) AS photons
FROM unpacked ORDER BY id
"""


UNPACK = DETAIL + """
SELECT id, ts, name, sequence, schema #>> '{}' AS report_schema,
       campaign->>'campaign_id' AS campaign_id, campaign->>'public_count' AS public_count,
       photons->'nor14' AS edge, photons->>'fragment_period_ns' AS period,
       photons->>'snapshot_ok' AS snapshot, photons->>'fragment_elapsed_ms' AS elapsed_ms,
       photons #>> '{stats,update_count}' AS upd, photons #>> '{stats,reset_count}' AS reset,
       photons #>> '{stats,acquisition_id}' AS acq,
       photons #>> '{core,input_count}' AS inp, photons #>> '{core,dwt_cycles_per_second}' AS cps,
       photons #>> '{core,input_mean_ns}' AS input_mean,
       photons #>> '{race,pulse_ns}' AS pulse, photons #>> '{race,pulse_changes_this_fragment}' AS changes,
       photons #>> '{race,applied_laps_per_second}' AS cadence,
       photons #>> '{race,flight_ns,n}' AS raw_n, photons #>> '{race,flight_ns,mean}' AS raw,
       photons #>> '{voltage_normalization,model_id}' AS model,
       photons #>> '{voltage_normalization,adjustment_ns}' AS adjustment,
       nor12r->>'model' AS pi_model, nor12r->>'adjustment_ns' AS pi_adjustment,
       nor12r->>'source' AS lap_source, nor12r->>'reason' AS lap_reason,
       nor12r->>'revision' AS lap_revision, nor12r->>'fall_weight' AS lap_wf,
       nor12r->>'n' AS lap_n, nor12r->>'lap_ns' AS lap_ns,
       nor14_calibration->>'q' AS q,
       CASE WHEN nor14_calibration->>'sensor' = 'q' THEN nor14_calibration->>'status'
            ELSE nor14_calibration #>> '{q_prediction,status}' END AS q_status,
       CASE WHEN nor14_calibration->>'sensor' = 'q' THEN nor14_calibration->>'lap_ns'
            ELSE nor14_calibration #>> '{q_prediction,lap_ns}' END AS q_lap_ns,
       nor14_calibration #>> '{high1,status}' AS high1_status,
       nor14_calibration #>> '{high1,lap_ns}' AS high1_lap_ns,
       laser_dac->>'threshold_mv' AS threshold_mv,
       laser_dac->>'state' AS dac_state, laser_dac->>'commanded_code' AS dac,
       laser_dac->>'servo_target_q' AS target_q,
       laser_dac->>'servo_target_mv' AS servo_target, laser_dac->>'readback_input_code' AS readback,
       laser_dac->>'write_count' AS writes, laser_dac->>'mode' AS dac_mode,
       photons #>> '{pd_out,high_delay_target_ns}' AS target,
       photons #>> '{pd_out,high1_mv}' AS high, photons #>> '{pd_out,low1_mv}' AS low,
       photons #>> '{pd_out,sample_count}' AS high_n, photons #>> '{pd_out,low_sample_count}' AS low_n,
       context_timing AS timing, rtd, environment->'pd' AS pd,
       environment #>> '{out,temperature_c}' AS outside, gnss->>'altitude_m' AS altitude
FROM unpacked ORDER BY id
"""


def fmt(v, digits=3):
    return 'n/a' if v is None else f'{v:.{digits}f}'


def moments(b):
    """Exact centered integer numerators. F2 uses half cycles, M uses quarter cycles."""
    n, cps = b['n'], b['cps']
    if n <= 0 or cps <= 0 or b['schema'] not in CAPTURES:
        raise ValueError('invalid NOR14 count, capture or DWT rate')
    k = 1e9 / cps
    r, f, tx = b['r'], b['f2'], b['tx']
    rx = f - 2*r + 2*tx
    vr = n*b['rr'] - r*r
    vf = n*b['ff4'] - f*f
    cov = n*b['rf2'] - r*f
    vt, vw = n*b['tx_sq'] - tx*tx, n*b['rx2_sq'] - rx*rx
    if (min(vr, vf, vt, vw) < 0 or cov*cov > vr*vf or
            not b['rx2_min']*n <= rx <= b['rx2_max']*n):
        raise ValueError('inconsistent NOR14 joint moments')

    def sigma(numerator, units=1):
        return k / units * math.sqrt(numerator / (n*(n-1))) if n > 1 else None

    stats = dict(rise_ns=k*r/n, fall_ns=k*f/(2*n), mid_ns=k*(2*r+f)/(4*n),
                 diff_ns=k*(f-2*r)/(2*n), tx_ns=k*tx/n, rx_ns=k*rx/(2*n),
                 rise_sd_ns=sigma(vr), fall_sd_ns=sigma(vf, 2),
                 mid_sd_ns=sigma(4*vr+vf+4*cov, 4), diff_sd_ns=sigma(4*vr+vf-4*cov, 2),
                 tx_sd_ns=sigma(vt), rx_sd_ns=sigma(vw, 2),
                 corr_rf=cov/math.sqrt(vr*vf) if vr and vf else None,
                 rx_min_ns=k*b['rx2_min']/2, rx_max_ns=k*b['rx2_max']/2)
    if b['schema'] == alpha.QFI_SCHEMA:
        # QFI retains the half-cycle wire units, with integer-cycle timestamps.
        if (f % 2 or b['ff4'] % 4 or b['rf2'] % 2 or b['rx2_sq'] % 4
                or b['rx2_min'] % 2 or b['rx2_max'] % 2
                or not 2400*n <= tx <= 2464*n or not 3600 <= b['rx2_min'] <= b['rx2_max'] <= 6000):
            raise ValueError('inconsistent QFI4 interrupt timestamps or pulse widths')
        return stats
    a = b['short_n']
    if not 0 <= a <= n:
        raise ValueError('invalid polling phase count')
    short_diff = b['short_rx2'] - 2*b['short_tx']
    # Two interleaved polling schedules. Watch for a *changing* difference.
    phase = None
    if 0 < a < n:
        phase = k/2 * (short_diff/a - (f-2*r-short_diff)/(n-a))
    return dict(stats, bracket_ns=k*b['span']/n, max_bracket_ns=k*b['span_max'],
                short_n=a, phase_gap_ns=phase)


def live(count):
    """Observe the ordinary tap only. No RPC or per-race traffic."""
    total = Counter()
    prior = None
    schema = None
    diff_min, diff_max = math.inf, -math.inf
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(8)
        sock.connect('/tmp/zpnet_pubsub_tap.sock')
        sock.sendall(b'{"type":"set_topics","topics":["PHOTONS_FRAGMENT"]}\n')
        with sock.makefile('rb') as stream:
            deadline = time.monotonic()+8
            while count:
                if time.monotonic() > deadline:
                    raise TimeoutError('waiting for a PHOTONS_FRAGMENT')
                line = stream.readline()
                if not line:
                    raise ConnectionError('PUBSUB tap disconnected')
                msg = json.loads(line)
                if msg.get('type') != 'publish' or msg['topic'] != 'PHOTONS_FRAGMENT':
                    continue
                f = msg['payload']
                ph, seq = f['photons'], f['sequence']
                b = ph.get('nor14')
                if not b or b.get('schema') not in CAPTURES or not b['enabled']:
                    raise ValueError('NOR14 absent or off. Check firmware and tc photons nor14')
                acq, pulse, models, losses = CAPTURES[b['schema']]
                if (ph['stats']['acquisition_id'] != acq or ph['race']['pulse_ns'] != pulse
                        or ph['race']['pulse_changes_this_fragment'] or b['population'] != alpha.POPULATION):
                    raise ValueError(f'expected {b["schema"]} acquisition with a fixed {pulse} ns pulse')
                if schema is None:
                    schema = b['schema']
                    extra = 'diff_ns' if schema == alpha.QFI_SCHEMA else 'bracket_ns'
                    label = 'F-R ns' if schema == alpha.QFI_SCHEMA else 'bracket ns'
                    capture = ' or '.join(models)
                    print(f'{capture}  {schema}  MOD {pulse} ns  TX and RX are software intervals.')
                    print(f'    seq pairs/input      R ns      F ns      M ns     TX ns     RX ns {label:>10}' +
                          ''.join(f' {key:>8}' for key in losses))
                elif b['schema'] != schema:
                    raise ValueError('NOR14 acquisition changed during observation')
                if prior is not None and seq != prior+1:
                    raise ValueError(f'fragment gap {prior} to {seq}')
                prior = seq
                if b['changes']:
                    print(f'{seq} transition skipped')
                    continue
                deadline = time.monotonic()+8
                if (b['n'] + sum(b[k] for k in losses) > b['input']
                        or b['input'] != ph['core']['input_count'] or b['cps'] != ph['core']['dwt_cycles_per_second']):
                    raise ValueError(f'inconsistent counts in fragment {seq}')
                stats = moments(b) if b['n'] else {}
                if stats:
                    diff_min = min(diff_min, stats['diff_ns'])
                    diff_max = max(diff_max, stats['diff_ns'])
                print(f"{seq:7} {b['n']:5}/{b['input']:<5}" +
                      ''.join(f'{fmt(stats.get(x)):>10}' for x in
                              ('rise_ns','fall_ns','mid_ns','tx_ns','rx_ns')) +
                      f' {fmt(stats.get(extra)):>10}' +
                      ''.join(f' {b[x]:{max(8,len(x))}}' for x in losses), flush=True)
                total.update({key:b[key] for key in ('n','input',*losses)})
                count -= 1
    print(f"Paired {total['n']:,}/{total['input']:,} pre-CORE returns.",
          *(f'{key}={total[key]:,}' for key in losses))
    if total['n'] and schema == alpha.QFI_SCHEMA:
        from zpnet.processes.photons.nor14_calibration import MIN_SEPARATION_NS
        print(f"One-second F-R means {diff_min:+.3f} .. {diff_max:+.3f} ns. "
              f"Precision weights require |F-R| >= {MIN_SEPARATION_NS:g} ns. "
              "HIGH1 fits crossover offsets inside this interval.")
    if total['n'] < total['input']:
        print(f"Pair yield {100*total['n']/total['input']:.3f}%. Inspect missing pairs before a long run.")
    return 0 if total['n'] else 1


def temperature(row, key):
    item, timing = row.get(key), row.get('timing')
    if not item or item.get('status') != 'OK' or not timing:
        return None
    if key == 'pd' and item.get('source') != 'PI.I2C1.BME280.0x77':
        return None
    age, trip, lag = item.get('age_ms'), timing.get('round_trip_ms'), timing.get('context_after_ingress_ms')
    if (None in (age, trip, lag) or not 0 <= trip <= 500 or not 0 <= lag <= 1500
            or not 0 <= age <= 3000-trip):
        return None
    return sd.num(item.get('raw_temperature_c'))


def prediction_counts(counts):
    high = counts.get('high1', {})
    q = counts.get('q', counts)
    return '  '.join(f"{source} q {q.get(source, 0)}  HIGH1 {high.get(source, 0)}"
                     for source in PREDICTIONS)


def replay_q(source, seed=.33):
    """One chronological pass with the precision q and HIGH1 learner."""
    from zpnet.processes.photons import nor14_calibration as cal

    class MemoryOnly:
        @staticmethod
        def record(*args):
            pass

    run = previous = None
    gaps = 0
    for row in source:
        seq, ph = row['sequence'], row['photons']
        identity = cal.campaign_key(row)
        if row['schema'] != 'PHOTONS_V1' or None in identity or identity[0] != row['name']:
            raise ValueError(f'incomplete PHOTONS campaign at sequence {seq}')
        if row['campaign'].get('final'):
            continue
        if row['nor12r']['model'] in nor12r.Q_MODELS:
            acq = ph['stats']['acquisition_id']
            expected = (QFI4_ACQUISITION_ID if row['nor12r']['model'] in nor12r.PAIRED_MODELS
                        else RAW500_ACQUISITION_ID)
            if acq != expected:
                raise ValueError(f'Pi LAP and acquisition disagree at sequence {seq}')
            # A fresh replay begins at the original firmware observation.
            # The recorded weight source does not train the replay.
            raw = ph['race']['flight_ns']
            if row['nor12r']['model'] == NOR15_MODEL and 'threshold_mv' not in row['laser_dac']:
                # Fixed NOR15 was pinned at 349 mV before the DAC receipt included it.
                row = dict(row, laser_dac=dict(row['laser_dac'], threshold_mv=SERVO_THRESHOLD_MV))
            row = dict(row, nor12r=nor12r.raw_result(dict(sequence=seq, measurement=dict(raw_flight_ns=raw))))
        if run is None:
            model = cal.initial('q', row, seed, pooled=ph['stats']['acquisition_id'] == QFI4_ACQUISITION_ID)
            run = cal.Run('LEARN', 'Replay', model, row)
            first = seq
        if (run.campaign != identity or run.epoch != cal.epoch(row)
                or model['settings'] != cal.configuration(row)):
            raise ValueError(f'campaign, reset or settings changed at {seq}. Select a single sequence range.')
        update = ph['stats']['update_count']
        if previous:
            if seq <= previous[0] or update <= previous[1]:
                raise ValueError(f'out-of-order sequence or update at {seq}')
            gaps += (seq, update) != (previous[0]+1, previous[1]+1)
        previous = seq, update
        row['nor14_alpha'] = alpha.preview(ph, seed)
        run.decorate(row)
        batch = run.collect(row)
        if batch:
            run.process(MemoryOnly, *batch, row['id'])
            if run.error:
                raise ValueError(run.error)
    if not run:
        raise ValueError('no campaign seconds to replay')
    info = run.info()
    print(f"Stationary replay  {run.campaign[0]} #{run.campaign[1]}  seq {first}..{previous[0]}  "
          f"gaps {gaps}  seed {seed}  revision {info['revision']}")
    print(f"{model['settings']['edge_schema']}  MOD {model['settings']['pulse_ns']} ns")
    print('Precision baseline only. Replay uses complete minutes without provisional discovery.')
    print('Exploratory estimates before each update. No held-out validation or saved changes.')
    print(f"q = ({model['q_settings']['threshold_mv']:g} mV - LOW1) / (HIGH1 - LOW1). " +
          ('All visits pooled.' if model['schema'] == cal.POOLED_SCHEMA else 'ASC and DESC follow each index independently.'))
    counts = info['received_seconds']
    print(f"Prediction seconds  {prediction_counts(counts)}  Blocks {info['blocks']}")
    print(f"Excluded seconds  q ADC {counts.get('ADC', 0)}  q THRESHOLD {counts.get('THRESHOLD', 0)}  "
          f"HIGH1 ADC {counts['high1'].get('ADC', 0)}  "
          f"Health {counts.get('HEALTH', 0)}  Pairs {counts.get('PAIRS', 0)}")
    print_coefficients(info['model'])
    print_replay_scores(info)
    return info


def load_coefficients(profile, revision=None):
    """Read one immutable snapshot without consulting the live learner."""
    import psycopg
    from zpnet.processes.photons import nor14_calibration as cal
    from zpnet.shared.db import open_db

    @contextmanager
    def read_only():
        with open_db() as db:
            db.execute('SET TRANSACTION READ ONLY')
            yield db

    try:
        from zpnet.processes.photons.nor14_auto import DEFAULT_SEED
        model = cal.Store(read_only).load(profile, revision, report_seed=DEFAULT_SEED)
    except (ValueError, psycopg.Error) as exc:
        raise ValueError(f'Cannot read profile {profile!r}: {exc}') from exc
    if model['schema'] not in cal.Q_SCHEMAS:
        raise ValueError(f'{profile!r} is a temperature profile. Choose a q/HIGH1 profile.')
    return model


def saved_coefficients(profile):
    from zpnet.processes.photons import nor14_calibration as cal

    model = load_coefficients(profile or None)
    profile = cal.profile_name(profile or model["profile"])
    print(f"Saved NOR14 coefficients  {profile}  revision {model['revision']}  seed {model['seed']}")
    print(nor14_baseline(model))
    if model.get('q_settings'):
        print(f"PROFILE THRESHOLD {model['q_settings']['threshold_mv']:g} mV")
    if not model['revision']:
        print("Waiting for the first calibration revision.")
        return
    print("Latest saved revision. Use --status to check the revision pinned for a science campaign.")
    print_coefficients(cal.describe(model))


def q_text(value):
    return f'{value:.4f}' if value == round(value, 4) else str(value)


class QRange(NamedTuple):
    source: str
    low: float
    high: float
    include_low: bool
    include_high: bool

    def label(self, name='q'):
        if self.low == self.high:
            return f'{name} = {q_text(self.low)}'
        left = '<=' if self.include_low else '<'
        right = '<=' if self.include_high else '<'
        return f'{q_text(self.low)} {left} {name} {right} {q_text(self.high)}'


def q_coverage(model, low, high, *, continuous=False):
    from zpnet.processes.photons import nor14_calibration as cal
    return axis_coverage(model, low, high, cal.Q, continuous=continuous)


def axis_coverage(model, low, high, axis, *, continuous):
    """Partition a pooled lookup domain, preserving isolated points."""
    from zpnet.processes.photons import nor14_calibration as cal

    if model['schema'] != cal.POOLED_SCHEMA:
        raise ValueError('Readiness requires pooled learning. Directional revisions depend on prior observations.')
    part = model["high1"] if axis == cal.HIGH1 else model
    lookup = cal.Lookup(axis)
    surface = Surface.stored(part, model["seed"]) if continuous else None

    def source(x):
        if surface:
            return surface.at(x * axis.scale)[2]
        status, _ = lookup.select(part, {}, x)
        return 'FIXED' if status == 'NO_COVERAGE' else status

    # The pooled decision uses floor, ceil and nearest grid index. Its
    # source is constant between half steps. Probe the boundaries separately
    # so the live lookup decides exact nodes, clamp limits and rounding ties.
    scale = axis.scale
    start, stop = math.floor(low * scale), math.ceil(high * scale)
    grid = [i / scale for i in range(start, stop + 1) if low <= i / scale <= high]
    half_steps = (i / (2 * scale) for i in range(2 * start, 2 * stop + 1))
    cuts = [low, *(x for x in half_steps if low < x < high), high]

    def pieces():
        yield QRange(source(low), low, low, True, True)
        for a, b in zip(cuts, cuts[1:]):
            yield QRange(source((a + b) / 2), a, b, False, False)
            yield QRange(source(b), b, b, True, True)

    ranges = []
    for label, group in groupby(pieces(), key=lambda r: r.source):
        run = list(group)
        ranges.append(QRange(label, run[0].low, run[-1].high, run[0].include_low, run[-1].include_high))
    return ranges, Counter(map(source, grid))


def campaign_readiness(low, high, revision, mv_min=None, mv_max=None):
    from zpnet.processes.photons import nor14_calibration as cal
    from zpnet.processes.photons.nor14_auto import DEFAULT_SEED

    if revision == 0:
        profile = "Untrained"
        # An empty pin is never written to the calibration table.
        model = dict(schema=cal.POOLED_SCHEMA, revision=0, seed=DEFAULT_SEED, sensor="high1",
                     curves={cal.POOLED: {}}, high1=dict(curves={cal.POOLED: {}}))
    else:
        model = load_coefficients(None, revision)
        profile = model["profile"]
    primary = model.get("sensor", "q")
    mv = mv_min is not None or (low is None and primary == "high1")
    if mv:
        low, high = (320., 400.) if mv_min is None else (mv_min, mv_max)
    elif low is None:
        low, high = .200, .600
    axis, label = (cal.HIGH1, "HIGH1 mV") if mv else (cal.Q, "q")
    ranges, counts = axis_coverage(model, low, high, axis, continuous=True)
    part = model["high1"] if mv else model
    repeat = sum(node['weight']['n'] >= 2 for k, node in part['curves'][cal.POOLED].items()
                 if low <= int(k) / axis.scale <= high)
    origin = 'latest saved' if revision is None else 'requested revision'
    if not model['revision']:
        origin = 'empty profile, startup seed only'
    print(f"NOR14 CAMPAIGN READINESS  {profile}  revision {model['revision']}  ({origin})")
    print(nor14_baseline(model))
    if model.get('q_settings'):
        print(f"PROFILE THRESHOLD {model['q_settings']['threshold_mv']:g} mV")
    print(f"{label} {q_text(low)} through {q_text(high)}   step {1 / axis.scale:g}   {sum(counts.values())} grid levels")
    print(f"Precision visits at {counts['SINGLE'] + counts['REPEATED']} levels   Repeat visits at {repeat} levels")
    if mv == (primary == "high1"):
        print("New campaign policy   APPLIED throughout. No FIXED fallback for uncovered cells.")
    else:
        print(f"Diagnostic coverage only. This revision uses {primary} for LAP.")
    print(f"Quality         Grid levels    Share of {label} span")
    for name in ("REPEATED", "SINGLE", "DIRECT", "WEAK", "LEGACY", "BRIDGE", "ENDPOINT", "PRIOR"):
        span = math.fsum(r.high - r.low for r in ranges if r.source == name)
        print(f"{name:14} {counts[name]:12d} {100 * span / (high - low):17.2f}%")
    print("Span includes the spaces between grid levels. It does not predict time spent there.")
    print("Quality ranges   PRIOR means an entirely empty axis using the startup seed.")
    for r in ranges:
        print(f"  {r.source:13} {r.label(label)}")
    print(f"\nAssumes usable pairs and a measured {label}.")
    if revision is None:
        print("For a running campaign, check --status and pass its pinned --revision N.")


def sum_squares(d):
    """Recover sum of squared errors from sample SD and the running mean."""
    return d['n'] * d['mean']**2 + (d['n']-1) * (d['sd'] or 0.)**2


def score_fields(d):
    rms = math.sqrt(sum_squares(d)/d['n']) if d['n'] else None
    return d['mean'], d['sd'], rms


def coefficient_axes(model):
    from zpnet.processes.photons import nor14_calibration as cal

    axes = [('q', model, cal.Q, 3), ('HIGH1 mV', model['high1'], cal.HIGH1, 1)]
    return axes[::-1] if model.get('sensor') == 'high1' else axes


def print_quality(model):
    from zpnet.processes.photons import nor14_calibration as cal

    pooled = cal.POOLED in model['curves']
    if model.get('sensor') == 'high1':
        print(f'Primary HIGH1 mV   q diagnostic   Crossover |FL-RL| < {cal.MIN_SEPARATION_NS:g} ns')
    if pooled and model.get('pooled_from_revision') is not None:
        print(f"Pooled from directional revision {model['pooled_from_revision']}; prior visit error scores start fresh.")
    print('Pooled coefficient history. Repeat counts cells with two or more visits.' if pooled else
          'Coefficient history by direction. Repeat counts cells with two or more visits.')
    if pooled:
        print(f"PROVISIONAL levels  q {len(model.get('provisional', ()))}  HIGH1 {len(model['high1'].get('provisional', ()))}"
              "  Excluded from learned cells, visits and SD.")
        print('Continuous lookup blends adjacent observations. New pins taper halfway to the median at four steps.')
        if "offsets_ns" in model["high1"] and model.get('sensor') == 'high1':
            print(f"HIGH1 crossover offsets   {model['offset_seconds']} released seconds   "
                  f"b tapers from full at FL=RL to zero at {cal.MIN_SEPARATION_NS:g} ns separation")
        elif "offsets_ns" in model:
            print(f"Filled crossover offsets active   {model['offset_seconds']} released seconds")
        print('Only AUTO learns. Older pins retain their original lookup.')
    else:
        print(f'INTERPOLATED spans up to {cal.MAX_MISSING} missing levels between learned weights. Holes remain until visited.')
        print(f'CLAMPED holds the nearest endpoint for up to {cal.MAX_CLAMP_STEPS} steps outside the trained range' + ('' if pooled else ' for that direction') +
              f' (q {cal.MAX_CLAMP_STEPS/cal.Q.scale:.3f}, HIGH1 {cal.MAX_CLAMP_STEPS/cal.HIGH1.scale:g} mV).')
    print('SD and SE are medians for repeat cells. Visit RMS scores the mean in force before each recorded revisit.')
    direction_heading = "" if pooled else f" {'Dir':5}"
    print(f"{'Index':8}{direction_heading} {'Min':>8} {'Max':>8} {'Holes':>6} {'Cells':>6} {'Repeat':>7}"
          f" {'Visits':>8} {'wF SD':>10} {'wF SE':>10}"
          f" {'Scored':>8} {'Visit RMS ps':>13}")
    for label, item, axis, _ in coefficient_axes(model):
        for leg, nodes in item['curves'].items():
            positions = [n[axis.coordinate] for n in nodes]
            lo, hi = min(positions, default=None), max(positions, default=None)
            holes = round((hi-lo)*axis.scale)+1-len(nodes) if nodes else 0
            repeated = [n['weight'] for n in nodes if n['weight']['n'] > 1]
            visits = sum(n['weight']['n'] for n in nodes)
            errors = [n['mean_error_ps'] for n in nodes if (n.get('mean_error_ps') or {}).get('n')]
            count = sum(d['n'] for d in errors)
            rms = math.sqrt(sum(map(sum_squares, errors))/count) if count else None
            medians = [st.median(w[k] for w in repeated) if repeated else None for k in ('sd','se')]
            direction = "" if pooled else f" {leg:5}"
            print(f"{label:8}{direction} {fmt(lo):>8} {fmt(hi):>8} {holes:6} {len(nodes):6} {len(repeated):7} {visits:8}"
                  f" {fmt(medians[0],6):>10} {fmt(medians[1],6):>10} {count:8} {fmt(rms,2):>13}")


def print_coefficients(model):
    from zpnet.processes.photons import nor14_calibration as cal

    def cells(node):
        if node is None:
            return f"{'---':>10} {0:6} {'---':>8} {'---':>8} {'---':>8}"
        w = node['weight']
        last = fmt(node['last_wf'], 6) if node.get('last_wf') is not None else '---'
        return (f"  {w['mean']:8.6f} {w['n']:6} {last:>8} "
                f"{fmt(w['sd'], 6):>8} {fmt(w['se'], 6):>8}")

    print_quality(model)
    pooled = cal.POOLED in model['curves']
    print('\nPooled wF is the Welford mean of all visits. Last shows the latest individual visit.' if pooled else
          '\nASC and DESC wF are Welford means. Last shows the latest individual visit for comparison.')
    print('Sample SD uses all visits. SE = SD/sqrt(visits) assumes independent visits and applies to the mean.')
    print('n/a = insufficient visits.  --- = unknown last visit after pooling.' if pooled else
          'n/a = insufficient visits.  --- = missing direction, unrecorded last visit or unavailable difference.')
    for name, part, axis, digits in coefficient_axes(model):
        curves = part['curves']
        if "offsets_ns" in part:
            title = "b at FL=RL" if axis == cal.HIGH1 and model.get("sensor") == "high1" else "Filled b"
            print(f"{name}   {title} (ps)   All other grid nodes use zero")
            for key, b in sorted(part["offsets_ns"].items(), key=lambda pair: int(pair[0])):
                print(f"{int(key)/axis.scale:9.{digits}f}  {1000*b:+10.2f}")
        by_index = defaultdict(dict)
        for leg, entries in curves.items():
            for node in entries:
                by_index[node[axis.coordinate]][leg] = node
        print(f'{name:>9}   Mean wF visits     Last       SD       SE' if pooled else
              f'{name:>9}' + ''.join(f'  {leg:>5} wF visits     Last       SD       SE' for leg in axis.legs)
              + '  ASC-DESC mean  ASC-DESC last')
        if not by_index:
            print('  No learned nodes yet.')
        for value, nodes in sorted(by_index.items()):
            if pooled:
                print(f'{value:9.{digits}f}{cells(nodes[cal.POOLED])}')
                continue
            asc, desc = nodes.get('ASC'), nodes.get('DESC')
            last_gap = mean_gap = '---'
            if asc and desc:
                mean_gap = f"{asc['weight']['mean'] - desc['weight']['mean']:+.6f}"
                if asc.get('last_wf') is not None and desc.get('last_wf') is not None:
                    last_gap = f"{asc['last_wf'] - desc['last_wf']:+.6f}"
            print(f'{value:9.{digits}f}{cells(asc)}{cells(desc)}{mean_gap:>15}{last_gap:>15}')

        # Keep lookup estimates out of the measured rows, including holes on both legs.
        provisional = {round(n[axis.coordinate] * axis.scale): n for n in part.get('provisional', ())}
        for k, node in sorted(provisional.items()):
            print(f"  PROVISIONAL {name} {k/axis.scale:.{digits}f}  wF {node['current_wf']:.6f}"
                  f"  visits 0  SD n/a  SE n/a  seq {node['last_sequence']}"
                  f"  {rating(node)}  fast seconds {node.get('seconds', 0)}")
        if axis == cal.HIGH1 and model.get("high1_residual_ps"):
            print("  AUTO residuals    HIGH1 mV   seconds    mean ps      SD ps")
            for k, cell in sorted(model["high1_residual_ps"].items(), key=lambda kv: int(kv[0])):
                print(f"                    {int(k)/axis.scale:8.1f}  {cell['n']:8d}"
                      f"  {cell['mean']:+9.2f}  {fmt(cell['sd'],2):>9}")
        if pooled:
            surface = Surface({round(n[axis.coordinate]*axis.scale): n for n in curves[cal.POOLED]},
                              provisional, model.get("seed"))
            if surface.keys:
                a, b = surface.keys[0], surface.keys[-1]
                print(f"  {name} endpoints {a/axis.scale:.{digits}f} and {b/axis.scale:.{digits}f}")
                for k in range(a+1, b):
                    if k not in surface.nodes:
                        print(f"  BRIDGE {name} {k/axis.scale:.{digits}f}  wF {surface.at(k)[0]:.6f}")
            continue
        for leg, entries in curves.items():
            direction = '' if pooled else ' ' + leg
            curve = {str(round(n[axis.coordinate] * axis.scale)): n for n in entries}
            keys = sorted(map(int, curve))
            if not keys:
                continue
            for k, side, step in ((keys[0], 'below', -1), (keys[-1], 'above', 1)):
                limit = (k + step * cal.MAX_CLAMP_STEPS) / axis.scale
                wf = cal.current_weight(curve[str(k)])
                print(f'  CLAMPED {name}{direction} {side} {k/axis.scale:.{digits}f}'
                      f' through {limit:.{digits}f}  wF {wf:.6f}')
            for a, b in zip(keys, keys[1:]):
                if 1 < b - a <= cal.MAX_MISSING + 1:
                    for k in range(a + 1, b):
                        if k in provisional:
                            continue
                        x = k / axis.scale
                        wf = cal.interpolate(curve, x, axis.scale)
                        print(f'  INTERPOLATED {name}{direction} {x:.{digits}f}  wF {wf:.6f}'
                              f'  between {a/axis.scale:.{digits}f} and {b/axis.scale:.{digits}f}')


def print_replay_scores(info):
    scores, seconds = info['comparison'], info['comparison_seconds']
    print('Matches require a prediction from both models. Eligible sources are ' + ', '.join(PREDICTIONS) + '.')
    print(f"Matched complete minutes {scores['n']}   Matched seconds {seconds['n']} in complete blocks   "
          "Errors against initial references in ps")
    print(f"{'model':12} {'1s bias':>10} {'1s SD':>10} {'1s RMS':>10} {'1s ps/hr':>11}"
          f" {'60s bias':>10} {'60s SD':>10} {'60s RMS':>10} {'60s ps/hr':>11}")
    for name in ('raw_ps', 'fixed_ps', 'q_ps', 'high1_ps'):
        line = f"{name:12}"
        for sample in (seconds[name], scores[name]):
            line += ''.join(f'{fmt(v,2):>11}' for v in score_fields(sample))
            line += f" {fmt(sample.get('slope_ps_hr'),2):>11}"
        print(line)
    if seconds.get('span_h') is not None:
        print(f"Matched span  1s {fmt(seconds['span_h'],2)} hours  60s {fmt(scores.get('span_h'),2)} hours.")
        print("Drift fits elapsed time across gaps. Check span and coverage before interpreting slopes.")
    if scores['n'] < 2:
        print('Need at least two complete minutes with both predictors available to compare scatter.')


def live_status():
    """One read-only Pi command. No campaign scan or calibration changes."""
    from zpnet.processes.processes import send_command
    try:
        reply = send_command(machine='PI', subsystem='PHOTONS', command='NOR14_CAL_INFO',
                             retries=1, timeout_s=5)
    except RuntimeError as exc:
        raise ValueError(str(exc)) from exc
    if not reply.get('success'):
        raise ValueError((reply.get('payload') or {}).get('error') or reply.get('message'))
    info = reply['payload']
    gate = info.get('gate') or {}
    frozen = info.get('mode') == 'FROZEN'
    campaign = (info.get('campaign') or [None])[0]
    label = campaign or ('Unknown campaign' if frozen else 'No named campaign')
    print(f"NOR14  {info.get('profile','---')}  revision {info.get('revision','---')}  "
          f"{label}  {info.get('mode','---')}  "
          f"{info.get('policy','---')}  seed {fmt(info.get('seed'),6)}")
    if info.get('model'):
        print(nor14_baseline(info['model']))
    if info.get('error'):
        print(f"ERROR  {info['error']}")
    if info.get('site_error'):
        print(f"Training location lookup error  {info['site_error']}")
    background = info.get('background')
    if frozen and background:
        print(f"Background AUTO  {background['profile']}  revision {fmt(background['revision'],0)}")
        if background['error']:
            print(f"AUTO error  {background['error']}")
    if gate:
        print(f"Learning gate  {gate['reason']}  {gate['site']}  distance {fmt(gate.get('distance_m'),1)} m  "
              f"speed {fmt(gate.get('speed_mph'),2)} mph  dwell {gate['dwell_s']}/{gate['required_s']} s  "
              f"minute pending {'yes' if gate['pending'] else 'no'}")
    lap = info.get('lap') or {}
    if lap.get('model') in nor12r.Q_MODELS:
        fixed = 'FIXED 0.00' if lap.get('policy') == nor12r.RISE_ONLY else 'FIXED 0.33'
        reason = '' if lap['source'] in PREDICTIONS else f" ({lap['reason']})"
        print(f"{lap['model']}  seq {lap['sequence']}  revision {lap['revision']}  {lap.get('application',lap['source'])}{reason}"
              f"  wF {fmt(lap['fall_weight'],6)}  LAP {fmt(lap['lap_ns'],6)} ns  RAW {fmt(lap['raw_ns'],6)} ns")
        hour = lap.get('lap_buckets', {}).get('60_min')
        if hour:
            print(f"Instrument 1 h  APPLIED {hour['applied_seconds']} s  INTERPOLATED {hour.get('interpolated_seconds',0)} s"
                  f"  CLAMPED {hour.get('clamped_seconds',0)} s  PROVISIONAL {hour.get('provisional_seconds',0)} s"
                  f"  {fixed} {hour['fixed_seconds']} s"
                  f"  unavailable {hour['unavailable_seconds']} s  missing {hour['missing_seconds']} s"
                  f"\n  all {fmt(hour['mean_lap_ns'],6)} ns  APPLIED only {fmt(hour['applied_mean_lap_ns'],6)} ns"
                  f"  applied revision {hour['applied_revision'] if hour.get('applied_revision') is not None else 'n/a'}")
    latest = info.get('latest')
    primary = 'HIGH1' if info.get("sensor", (latest or {}).get("sensor")) == "high1" else "q"
    if latest:
        print(f"Latest predictions at revision {latest['revision']}   Primary {primary}")
        if latest.get('threshold_mv') is not None:
            print(f"THRESHOLD {latest['threshold_mv']:g} mV")
        if primary == 'HIGH1':
            if latest.get("delta_ns") is not None:
                print(f"FL-RL {latest['delta_ns']:+.6f} ns   Crossover {'YES' if latest['crossover'] else 'NO'}")
            predictions = [('HIGH1 mV', latest, 'high1_mv', 3)]
            if latest.get("q_prediction"):
                predictions.append(('q', latest['q_prediction'], 'q', 6))
        else:
            predictions = [('q', latest, 'q', 6), ('HIGH1 mV', latest['high1'], 'high1_mv', 3)]
        for label, item, key, digits in predictions:
            direction = "" if item.get("direction") == "ALL" else f"  {item['direction']:6}"
            status = item.get('application', item['status'])
            print(f"{label:8} {fmt(item.get(key), digits):>9}{direction}  {status:14}"
                  f"  wF {fmt(item.get('fall_weight'),6):>8}  LAP {fmt(item.get('lap_ns'),6):>12} ns"
                  + (f"   b {1000*item['b_ns']:+.2f} ps" if "b_ns" in item else "")
                  + (f"   Quality {item['quality']}" if item.get('quality') else ""))
    if info.get('model'):
        print()
        print_quality(info['model'])
    if frozen and not info.get('error'):
        print("\nScience campaign. Predictions use the pinned revision.")
    if not frozen and info.get('session'):
        print(f"\nSession {info['session']}  precision through seq {info.get('through_sequence','---')}"
              f"  rejected {info.get('rejected',0)}")
        if 'discovery_sequence' in info:
            print(f"Last PROVISIONAL update at seq {info['discovery_sequence']}")
    if info.get('received_seconds'):
        counts = info['received_seconds']
        q, high = counts.get('q', counts), counts.get('high1', {})
        total = sum(v for k, v in counts.items() if k not in ('q', 'high1'))
        if total:
            population = 'campaign since attach' if frozen else 'training'
            print(f"Received seconds {total} ({population})  {prediction_counts(counts)}"
                  f"  no coverage q {q.get('NO_COVERAGE',0)}  HIGH1 {high.get('NO_COVERAGE',0)}")
    if info.get('comparison') and info.get('comparison_seconds') and info.get('blocks'):
        matched = info['comparison']['n']
        print(f"Complete blocks {info['blocks']}  {primary} scored {info['scored']}"
              f"  matched {matched} ({matched/info['blocks']:.1%})")
        if info.get('scores') and info['scored']:
            bias, sd, rms = score_fields(info['scores']['alpha_ps'])
            print(f"All scored {primary} minutes  bias {fmt(bias,2)} ps  SD {fmt(sd,2)} ps  RMS {fmt(rms,2)} ps")
        print_replay_scores(info)
    return 1 if info.get('error') or info.get('site_error') else 0


def exclusion(row):
    b = row['edge']
    if row['report_schema'] != 'PHOTONS_V1' or not b:
        return 'no_nor14'
    if b['schema'] not in CAPTURES or b['population'] != alpha.POPULATION:
        return 'other_population'
    acq, pulse, models, losses = CAPTURES[b['schema']]
    if not b['enabled'] or b['changes']:
        return 'mode_transition_or_off'
    if (row['snapshot'] != 'true' or int(row['period']) != 1_000_000_000 or
            any(row[k] is None for k in ('campaign_id','sequence','upd','reset','acq'))):
        return 'incomplete_identity_or_cadence'
    if (int(row['acq']) != acq or row['model'] != 'RAW_FLIGHT_V1'
            or row['pi_model'] not in ('RAW', *models)
            or sd.num(row['adjustment']) != 0
            or (row['pi_model'] == 'RAW' and sd.num(row['pi_adjustment']) != 0)):
        return 'acquisition_or_model_mismatch'
    if int(row['pulse']) != pulse or int(row['changes']):
        return 'pulse_change'
    if row['dac_mode'] in ('SERVO', 'SERVO_Q'):
        target = 'target_q' if row['dac_mode'] == 'SERVO_Q' else 'servo_target'
        if (row['dac_state'] != 'CONFIGURED' or row.get(target) is None
                or row['dac'] is None or row['dac'] != row.get('readback')):
            return 'servo_drive'
    elif row['dac_state'] != 'CONFIGURED' or row['dac'] != '45875':
        return 'not_fixed_drive'
    if (b['input'] != int(row['inp']) or b['cps'] != int(row['cps']) or
            b['n'] + sum(b[x] for x in losses) > b['input']):
        raise ValueError(f"inconsistent NOR14 counts or DWT scale at id {row['id']}")
    if not b['n']:
        return 'no_pairs'
    return None


def decode(row, weight):
    b = row['edge']
    p = moments(b)
    high, low = sd.num(row['high']), sd.num(row['low'])
    raw = sd.num(row['raw'])
    input_mean = sd.num(row['input_mean'])
    losses = CAPTURES[b['schema']][3]
    result = dict(id=row['id'], db_ts=str(row['ts']), campaign=row['name'],
                  capture=b['schema'], pulse_ns=int(row['pulse']),
                  campaign_id=row['campaign_id'], sequence=int(row['sequence']), update=int(row['upd']),
                  reset=row['reset'], cadence=row['cadence'], high_delay_ns=row['target'],
                  dac_code=row['dac'], dac_mode=row['dac_mode'], dac_writes=row['writes'],
                  servo_target_q=sd.num(row.get('target_q')),
                  servo_target_mv=sd.num(row.get('servo_target')),
                  threshold_mv=sd.num(row.get('threshold_mv')),
                  elapsed_ms=row['elapsed_ms'], cps=b['cps'], pairs=b['n'], inputs=b['input'],
                  yield_pct=100*b['n']/b['input'],
                  raw_n=int(row['raw_n']) if row['raw_n'] is not None else None, raw_ns=raw,
                  lap_model=row['pi_model'], lap_ns=sd.num(row.get('lap_ns')),
                  lap_source=row.get('lap_source'), lap_reason=row.get('lap_reason'),
                  lap_wf=sd.num(row.get('lap_wf')), lap_revision=row.get('lap_revision'),
                  q=sd.num(row.get('q')), q_status=row.get('q_status'), q_lap_ns=sd.num(row.get('q_lap_ns')),
                  high1_status=row.get('high1_status'),
                  high1_lap_ns=sd.num(row.get('high1_lap_ns')),
                  pairing_shift_ns=p['rise_ns']-input_mean if input_mean is not None else None,
                  paired_minus_raw_ns=p['rise_ns']-raw if raw is not None else None,
                  **{x:b[x] for x in losses}, **p,
                  rtd_c=temperature(row,'rtd'), pd_c=temperature(row,'pd'),
                  outside_c=sd.num(row['outside']), altitude_m=sd.num(row['altitude']),
                  high_n=row['high_n'], low_n=row['low_n'], high_mv=high, low_mv=low,
                  swing_mv=high-low if None not in (high,low) else None)
    if weight is not None:
        result.update(fall_weight=weight, candidate_ns=p['rise_ns'] + weight*p['diff_ns'])
    return result


def comparison_exclusion(row, x, sensor):
    if x['raw_ns'] is None or x['raw_n'] is None or x['raw_n'] <= 0:
        return 'no_published_raw'
    if x['rtd_c'] is None or row['rtd'].get('source') != 'TEENSY.SPI1.MAX31865':
        return 'no_fresh_max31865'
    if sensor == 'pd' and x['pd_c'] is None:
        return 'no_fresh_pd'
    return None


def add_models(x, args):
    # The reporting axis can be PD. The signed correction always uses the
    # same raw MAX31865 temperature and reference, even on a new segment.
    b = x['candidate_ns']
    adjustment = -args.rtd_ps_per_c * (x['rtd_c'] - args.rtd_ref_c)
    x.update(nor14_a_ns=x['mid_ns'], nor14_b_ns=b, nor14_c_ns=b+adjustment/1000,
             rtd_ps_per_c=args.rtd_ps_per_c, rtd_ref_c=args.rtd_ref_c,
             rtd_adjustment_ps=adjustment)


def regime(x):
    drive = {'SERVO': ('servo_target_mv',), 'SERVO_Q': ('servo_target_q',)}.get(
        x['dac_mode'], ('dac_code', 'dac_writes'))
    return tuple(x[k] for k in ('campaign','campaign_id','capture','lap_model','lap_revision','reset','cadence',
                                 'high_delay_ns','dac_mode','threshold_mv', *drive))


def slope(xs, ys):
    if len(xs) < 3 or min(xs) == max(xs):
        return None
    x0, y0 = st.fmean(xs), st.fmean(ys)
    return (sum((x-x0)*(y-y0) for x,y in zip(xs,ys)) /
            sum((x-x0)**2 for x in xs))


def column(rows, key):
    return [r[key] for r in rows if r[key] is not None]


def block(rows, sensor, deadband, metrics):
    # Equal seconds. Within each second both edges share the exact same shots.
    xs = column(rows, sensor)
    change = slope(range(len(rows)), xs) * 60
    direction = 'warming' if change > deadband else 'cooling' if change < -deadband else 'steady'
    out = dict(temp=st.fmean(xs), direction=direction, first=rows[0]['sequence'], last=rows[-1]['sequence'],
               first_update=rows[0]['update'], last_update=rows[-1]['update'])
    for key in metrics:
        ys = column(rows, key)
        complete = len(ys) == len(rows)
        out[key] = st.fmean(ys) if complete else None
        out[key+'_sd'] = st.stdev(ys) if complete else None
    return out


def make_blocks(rows, sensor, seconds, deadband, metrics, losses):
    buf = []
    for r in rows:
        if r[sensor] is None:
            losses['no_fresh_'+sensor] += 1
            losses['partial_seconds'] += len(buf)
            buf.clear()
            continue
        if buf and (r['sequence'] != buf[-1]['sequence']+1 or r['update'] != buf[-1]['update']+1):
            losses['partial_seconds'] += len(buf)
            buf.clear()
        buf.append(r)
        if len(buf) == seconds:
            yield block(buf, sensor, deadband, metrics)
            buf.clear()
    losses['partial_seconds'] += len(buf)


def matched(blocks, key):
    # Interpolate both legs to identical temperatures. A common-bin mean
    # would report a false gap even for linear, perfectly reversible drift.
    # Only use adjacent, complete blocks of the same leg, at most 1 C apart.
    grid = defaultdict(lambda: defaultdict(list))
    for a,b in zip(blocks, blocks[1:]):
        leg = a['direction']
        if (leg == 'steady' or leg != b['direction'] or a['last']+1 != b['first']
                or a['last_update']+1 != b['first_update'] or a[key] is None or b[key] is None):
            continue
        lo, hi = sorted((a,b), key=lambda item:item['temp'])
        delta = hi['temp'] - lo['temp']
        if not 0 < delta <= 1.000000001:
            continue
        for i in range(math.ceil(lo['temp']*4), math.floor(hi['temp']*4)+1):
            u = (i/4-lo['temp'])/delta
            grid[i][leg].append(lo[key]+u*(hi[key]-lo[key]))
    diffs = [abs(st.fmean(point['warming']) - st.fmean(point['cooling']))
             for point in grid.values() if point['warming'] and point['cooling']]
    return len(diffs), st.fmean(diffs) if diffs else None


def fit(blocks, key, direction, axis='temp'):
    group = [b for b in blocks if b['direction'] == direction
             and b[key] is not None and b[axis] is not None]
    return slope(column(group, axis), column(group, key))


def comparison_table(blocks):
    """Compare movement on exactly the same complete blocks, in time order."""
    quiet = [b for b in blocks if b['direction'] == 'steady']
    print(f"\n{len(blocks)} common blocks, seq {blocks[0]['first']}..{blocks[-1]['last']}."
          " Change is last minus first. Absolute offsets differ by model.")
    print(f"{'Metric':22}" + ''.join(f'{name:>14}' for name in MODELS))

    def line(label, values, digits=2):
        print(f'{label:22}' + ''.join(f'{fmt(v,digits):>14}' for v in values))

    series = [column(blocks, key) for key in MODELS.values()]
    line('Mean (ns)', (st.fmean(v) for v in series), 6)
    line('First block (ns)', (v[0] for v in series), 6)
    line('Last block (ns)', (v[-1] for v in series), 6)
    line('Change (ps)', (1000*(v[-1]-v[0]) if len(v)>1 else None for v in series))
    line('Range (ps)', (1000*(max(v)-min(v)) if len(v)>1 else None for v in series))
    line('Block SD (ps)', (1000*st.stdev(v) if len(v)>1 else None for v in series))
    line('Quiet SD (ps)', (1000*st.median(column(quiet, k+'_sd')) if quiet else None
                           for k in MODELS.values()))
    for leg in ('warming', 'cooling'):
        slopes = [fit(blocks, k, leg) for k in MODELS.values()]
        line(leg.capitalize()+' (ps/C)', (1000*s if s is not None else None for s in slopes))
    gaps = [matched(blocks, k) for k in MODELS.values()]
    line('Matched gap (ps)', (1000*g if g is not None else None for _,g in gaps))
    if len(quiet) >= 2:
        line('Steady change (ps)', (1000*(quiet[-1][k]-quiet[0][k]) for k in MODELS.values()))
    print(f'Block SD includes drift. Matched temperatures: {gaps[0][0]}.\n')


def summary(rows, args):
    first, last = rows[0], rows[-1]
    total = sum(column(rows,'inputs'))
    n = sum(column(rows,'pairs'))
    gaps = sum(a['sequence']+1 != b['sequence'] or a['update']+1 != b['update']
               for a,b in zip(rows,rows[1:]))
    if first['dac_mode'] == 'SERVO_Q':
        codes = [int(r['dac_code']) for r in rows]
        drive = f"SERVO Q {first['servo_target_q']:.5f}  DAC {min(codes)}..{max(codes)}"
    elif first['dac_mode'] == 'SERVO':
        codes = [int(r['dac_code']) for r in rows]
        drive = f"SERVO HIGH1 {first['servo_target_mv']:g} mV  DAC {min(codes)}..{max(codes)}"
    else:
        drive = f"DAC {first['dac_code']} ({first['dac_mode']}, writes={first['dac_writes']})"
    if first['threshold_mv'] is not None:
        drive += f"  THRESHOLD {first['threshold_mv']:g} mV"
    print(f"\n{first['campaign']} #{first['campaign_id']}  seq {first['sequence']}..{last['sequence']}"
          f"  reset {first['reset']}  cadence {first['cadence']}/s  HIGH_DELAY {first['high_delay_ns']} ns  {drive}")
    print(f'{len(rows):,} seconds, {gaps} gaps, {n:,}/{total:,} pairs ({100*n/total:.3f}%)')
    print(f"{first['capture']}  MOD {first['pulse_ns']} ns")
    losses = CAPTURES[first['capture']][3]
    dropped = {key:sum(column(rows,key)) for key in losses}
    print('Unpaired:', *[f'{k}={v:,}' for k,v in dropped.items()],
          f'other/seed={total-n-sum(dropped.values()):,}')
    polling = ('bracket_ns', 'phase_gap_ns') if first['capture'] == alpha.BRACKET_SCHEMA else ()
    for key in ('rtd_c','pd_c','high_mv','low_mv','swing_mv','yield_pct',
                'tx_ns','rx_ns',*polling,'pairing_shift_ns','paired_minus_raw_ns'):
        vals = column(rows,key)
        if vals:
            print(f'{key:22} mean {st.fmean(vals):10.4f}  range {min(vals):10.4f} .. {max(vals):10.4f}'
                  f'  seconds={len(vals)}')
        else:
            print(f'{key:22} unavailable')
    if polling:
        print(f"Max bracket including wide rejects {max(column(rows,'max_bracket_ns')):.3f} ns.")
    else:
        print(f"RX interrupt widths {min(column(rows,'rx_min_ns')):.3f} .. {max(column(rows,'rx_max_ns')):.3f} ns.")
    print(f"Minimum pairs/second {min(column(rows,'pairs')):,}.")
    print('Median within-second SD (ns):', *[
        f"{k}={fmt(st.median(v))}" for k in ('rise','fall','mid','diff')
        if (v := column(rows,k+'_sd_ns'))])
    metrics = ['rise_ns','fall_ns','mid_ns','diff_ns','raw_ns','pairing_shift_ns','paired_minus_raw_ns',
               'tx_ns','rx_ns',*polling]
    if not args.compare and args.fall_weight is not None:
        print(f'Fixed offline comparison: F weight {args.fall_weight:g}, R weight {1-args.fall_weight:g}')
        metrics.insert(3, 'candidate_ns')
    lost = Counter()
    optical = ['yield_pct','high_mv','low_mv','swing_mv']
    keys = metrics + optical
    if args.compare:
        keys.extend(k for k in MODELS.values() if k not in metrics)
    blocks = list(make_blocks(rows, args.sensor+'_c', args.block, args.deadband, keys, lost))
    print(f"Complete {args.block} s blocks by {args.sensor.upper()} (deadband ±{args.deadband:g} C/min):",
          dict(Counter(b['direction'] for b in blocks)), 'omitted seconds:', dict(+lost))
    if not blocks:
        print('Insufficient contiguous data for thermal comparison.')
        return 0
    for direction in ('warming', 'cooling', 'steady'):
        ts = [b['temp'] for b in blocks if b['direction'] == direction]
        if ts:
            print(f'{direction:8} {len(ts):4} blocks  {min(ts):.3f} .. {max(ts):.3f} C')
    print('Times in ps. Slopes use block means. Quiet SD is the median within steady blocks.')
    print('Gap is mean |warming - cooling| on a shared 0.25 C grid, interpolated within legs.')
    print('Range uses all complete blocks. Grid points are not independent observations.')
    if args.compare:
        comparison_table(blocks)
        print('Edge and acquisition diagnostics (ps)')
    print('                             ps/C      ps/C         ps          ps       ps')
    print('                       warming    cooling    quiet SD       range      gap   pts')
    for key in metrics:
        v = column(blocks, key)
        quiet = [b[key+'_sd'] for b in blocks if b['direction']=='steady' and b[key] is not None]
        count, diff = matched(blocks, key)
        values = (fit(blocks,key,'warming'), fit(blocks,key,'cooling'),
                  st.median(quiet) if quiet else None, max(v)-min(v) if v else None, diff)
        print(f"{key.removesuffix('_ns'):19}" +
              ''.join(f'{fmt(None if x is None else x*1000,2):>11}' for x in values) + f'{count:6}')
    print('Quality and optical witnesses: slope per C, warming and cooling.')
    for key in optical:
        print(f"{key:19} {fmt(fit(blocks,key,'warming')):>10} {fmt(fit(blocks,key,'cooling')):>10}")
    print('Timing vs HIGH1 minus LOW1 (ps/mV) by leg. The ADC witnesses are one-second means.')
    for key in ('rise_ns','fall_ns','mid_ns','diff_ns'):
        gains = [fit(blocks,key,d,'swing_mv') for d in ('warming','cooling')]
        print(f"{key.removesuffix('_ns'):19}" +
              ''.join(f'{fmt(None if x is None else 1000*x):>11}' for x in gains))
    quiet = [b for b in blocks if b['direction']=='steady']
    if len(quiet) >= 2:
        start, end = quiet[0], quiet[-1]
        print(f"First to last steady block {start['temp']:.3f} to {end['temp']:.3f} C,"
              f" seq {start['first']} to {end['last']}. Changes in ps:",
              *[f"{k}={1000*(end[k+'_ns']-start[k+'_ns']):.2f}" for k in ('rise','fall','mid')])
    complete = all(fit(blocks,'mid_ns',d) is not None for d in ('warming','cooling'))
    if not complete:
        print('Insufficient two-way coverage: need at least three blocks at varying temperature per leg.')
    if len(quiet) < 2:
        print('No quiet comparison. Include settled holds at both ends.')
    return len(blocks)


def noise_rows(source, seconds):
    """Anchor at campaign second one. Never replace lost seconds with later data."""
    rows = []
    for i, row in enumerate(islice(source, seconds), 1):
        reason = exclusion(row)
        if reason:
            raise ValueError(f'campaign second {i} excluded ({reason})')
        if row['public_count'] is None or int(row['public_count']) != i:
            raise ValueError(f"expected campaign second {i}, got {row['public_count']}")
        x = decode(row, None)
        if rows:
            previous = rows[-1]
            if regime(x) != regime(previous):
                raise ValueError(f'campaign, reset or settings changed at second {i}')
            if x['sequence'] != previous['sequence']+1 or x['update'] != previous['update']+1:
                raise ValueError(f'sequence or update gap at campaign second {i}')
        rows.append(x)
    if len(rows) < seconds:
        raise ValueError(f'only {len(rows)} of {seconds} campaign seconds available')
    return rows


def noise_scatter(rows, key, width):
    """Sample SD in ps across complete, disjoint means. Each second gets one vote."""
    blocks = len(rows) // width
    if blocks < 2:
        return None
    values = [r[key] for r in rows[:blocks*width]]
    if None in values:
        return None
    means = (st.fmean(values[i:i+width]) for i in range(0, len(values), width))
    return 1000 * st.stdev(means)


def noise_report(rows):
    first, last = rows[0], rows[-1]
    print(f"NOR14 noise  {first['campaign']} #{first['campaign_id']}  first {len(rows)} s"
          f"  seq {first['sequence']}..{last['sequence']}"
          f"  {sum(column(rows,'pairs')):,}/{sum(column(rows,'inputs')):,} pairs")
    if first.get('threshold_mv') is not None:
        print(f"THRESHOLD {first['threshold_mv']:g} mV")
    print('SD of nonoverlapping block means in ps, including drift. Complete blocks only.')
    qfi = first['capture'] == alpha.QFI_SCHEMA
    print(f"{first['capture']}  MOD {first['pulse_ns']} ns. iid_mid_ps assumes independent seconds.")
    if not qfi:
        print('Phase gap requires both polling groups.')
    print('sec blocks   rise_ps   fall_ps    mid_ps  iid_mid_ps' +
          ('         F-R_ps' if qfi else '   phase_gap_ps'))
    base = noise_scatter(rows, 'mid_ns', 1)
    for width in (1, 2, 5, 10, 30, 60, 120):
        r, f, m, gap = (noise_scatter(rows, k, width) for k in
                       ('rise_ns', 'fall_ns', 'mid_ns', 'diff_ns' if qfi else 'phase_gap_ns'))
        print(f'{width:3} {len(rows)//width:6} {fmt(r,2):>9} {fmt(f,2):>9} {fmt(m,2):>9}'
              f' {base/math.sqrt(width):11.2f} {fmt(gap,2):>14}')


class PublishedLaps:
    """Keep recorded populations independent of diagnostic and thermal cuts."""
    def __init__(self):
        self.sources = Counter()
        self.reasons = Counter()
        self.seconds = Counter()
        self.samples = Counter()
        self.total_fs = Counter()

    def add(self, key, n, lap):
        if n and lap is not None:
            self.seconds[key] += 1
            self.samples[key] += n
            self.total_fs[key] += n * round(lap * 1_000_000)

    def observe(self, row):
        source = row['lap_source']
        self.sources[source] += 1
        if source not in PREDICTIONS:
            self.reasons[(source, row['lap_reason'])] += 1
        n, lap = int(row['lap_n']), sd.num(row['lap_ns'])
        raw_n, raw = int(row['raw_n'] or 0), sd.num(row['raw'])
        high_source = row['high1_status']
        high = sd.num(row['high1_lap_ns']) if high_source in PREDICTIONS else None
        self.add('LAP', n, lap)
        self.add('RAW', raw_n, raw)
        if high is not None:
            self.add('HIGH1 ' + high_source, (row['edge'] or {}).get('n'), high)
        if source in PREDICTIONS:
            self.add(source, n, lap)
            if row['pi_model'] == nor12r.HIGH1_MODEL:
                q_source, q_lap = row.get('q_status'), sd.num(row.get('q_lap_ns'))
            else:
                q_source, q_lap = source, lap
            if q_source in PREDICTIONS and q_lap is not None and high is not None and raw_n and raw is not None:
                # Count a mixed pair under its last source in PREDICTIONS.
                group = max(q_source, high_source, key=PREDICTIONS.index)
                self.add((group, 'q'), n, q_lap)
                self.add((group, 'HIGH1'), n, high)
                self.add((group, 'RAW'), raw_n, raw)

    def means(self, key):
        n = self.samples[key]
        return fmt(self.total_fs[key] / (n * 1_000_000) if n else None, 6)

    def report(self, model, campaign, revision, out, threshold=None):
        setting = f"  THRESHOLD {threshold:g} mV" if threshold is not None else ""
        print(f"Recorded {model}  #{campaign}  revision {revision}{setting}  before diagnostic cuts", file=out)
        print('Seconds  ' + '  '.join(f"{s} {self.sources[s]}" for s in PREDICTIONS)
              + f"  FIXED 0.33 {self.sources['FIXED']}"
              f"  UNAVAILABLE {self.sources['UNAVAILABLE']}", file=out)
        print('HIGH1 seconds  ' + '  '.join(f"{s} {self.seconds['HIGH1 ' + s]}" for s in PREDICTIONS), file=out)
        if self.reasons:
            print('  '.join(f"{src}/{why} {n}" for (src, why), n in self.reasons.items()), file=out)
        print(f"Pair-weighted ns  LAP including FIXED {self.means('LAP')}  "
              + '  '.join(f"{s} only {self.means(s)}" for s in PREDICTIONS)
              + f"  race-weighted RAW {self.means('RAW')}", file=out)
        print('HIGH1 ns  ' + '  '.join(f"{s} {self.means('HIGH1 ' + s)}" for s in PREDICTIONS), file=out)
        print('Mixed pairs count once, in priority order ' + ', '.join(reversed(PREDICTIONS)) + '.', file=out)
        for group in PREDICTIONS:
            label = group if group == 'APPLIED' else f'either {group}'
            print(f"Matched {label} {self.seconds[group, 'q']} s  q {self.means((group, 'q'))} ns"
                  f"  HIGH1 {self.means((group, 'HIGH1'))} ns  RAW {self.means((group, 'RAW'))} ns", file=out)


def analyze(source, args):
    groups, excluded, all_counts = [], Counter(), defaultdict(Counter)
    published = defaultdict(PublishedLaps)
    previous = None
    out = sys.stderr if args.csv else sys.stdout
    if args.seq_start is not None or args.seq_end is not None:
        lo = args.seq_start if args.seq_start is not None else 'first'
        hi = args.seq_end if args.seq_end is not None else 'latest'
        print(f'Requested sequence {lo}..{hi} inclusive. Counts cover this selection only.', file=out)
    for row in source:
        if row['pi_model'] in nor12r.Q_MODELS:
            key = row['pi_model'], row['campaign_id'], row['lap_revision'], sd.num(row.get('threshold_mv'))
            published[key].observe(row)
        b = row['edge']
        if b and b.get('schema') in CAPTURES:
            losses = CAPTURES[b['schema']][3]
            all_counts[b['schema']].update({k:b[k] for k in ('input','n',*losses)})
        reason = exclusion(row)
        if reason:
            excluded[reason] += 1
            # Excluded rows never complete a time block. A setting change
            # starts a new comparison even if the previous setting returns.
            if reason != 'no_pairs':
                previous = None
            continue
        x = decode(row, args.fall_weight)
        if (previous is None or regime(x) != regime(previous)
                or x['sequence'] <= previous['sequence'] or x['update'] <= previous['update']):
            groups.append([])
        previous = x
        # Observe settings even on an omitted second. A missing sensor breaks
        # the current block but does not start a new instrument regime.
        if args.compare:
            reason = comparison_exclusion(row, x, args.sensor)
            if reason:
                excluded[reason] += 1
                continue
            add_models(x, args)
        groups[-1].append(x)

    groups = [g for g in groups if g]
    for (model, campaign, revision, threshold), laps in published.items():
        laps.report(model, campaign, revision, out, threshold)
    for schema, totals in all_counts.items():
        print(f'{schema} including transitions:', dict(totals), file=out)
    print('Excluded rows:', dict(excluded), file=out)
    if not groups:
        print('No usable rows in this selection. Check the campaign, sequence bounds and exclusions.', file=sys.stderr)
        return 1
    if args.csv:
        fields = dict.fromkeys(k for group in groups for k in group[0])
        writer = csv.DictWriter(sys.stdout, fieldnames=['segment', *fields])
        writer.writeheader()
        for i,group in enumerate(groups,1):
            writer.writerows(dict(segment=i, **row) for row in group)
        return 0
    print('R and F are relative to their respective MOD writes. M=(R+F)/2. Diff=F-R=RX-TX.')
    print('POST_SEED_PRE_CORE pairs only. RAW is the separate published leading population.')
    print('Different capture paths can add offsets. Compare yield, F-R and timing drift within each capture.')
    print('Pairing shift compares R to all pre-CORE inputs. Paired minus RAW includes any CORE cut.')
    print('No edge weight fitted. A common thermal delay in both edges survives averaging.')
    if args.compare:
        print(f'Offline only. RAW = firmware leading LAP. NOR14-A = M. NOR14-B = R + {args.fall_weight}*(F-R).')
        print(f'NOR14-C = B minus {args.rtd_ps_per_c} ps/C * (MAX31865 - {args.rtd_ref_c} C).'
              f' Fixed coefficients. Thermal axis = {args.sensor.upper()}.')
    count = sum(summary(group, args) for group in groups)
    if args.compare and not count:
        print(f'No complete {args.block} s comparison blocks in this selection.', file=sys.stderr)
        return 1
    return 0


def comparison_test(row):
    from contextlib import redirect_stderr, redirect_stdout
    from io import StringIO

    assert 'sequence >=' not in projection(None, 907)
    assert 'sequence <=' not in projection(901, None)
    assert 'sequence >= 901 AND sequence <= 907' in projection(901, 907).split('LIMIT')[0]
    args = argparse.Namespace(compare=True, csv=False, seq_start=901, seq_end=907,
                              block=3, deadband=.003, sensor='pd', fall_weight=.42,
                              rtd_ps_per_c=260.14, rtd_ref_c=31.)
    # The PD axis cools while the RTD warms. Drop a stale RTD in the middle.
    data = [dict(row, sequence=901+i, upd=str(10+i),
                 pd=dict(status='OK', source='PI.I2C1.BME280.0x77',
                         age_ms=15, raw_temperature_c=33-i/4),
                 rtd=dict(status='OK', source='TEENSY.SPI1.MAX31865',
                          age_ms=3000 if i==3 else 100, raw_temperature_c=30+i/4))
            for i in range(7)]
    x = decode(data[0], args.fall_weight)
    assert comparison_exclusion(data[0], x, 'pd') is None
    assert comparison_exclusion(data[0], dict(x, raw_n=0), 'pd') == 'no_published_raw'
    assert comparison_exclusion(data[0], dict(x, pd_c=None), 'pd') == 'no_fresh_pd'
    assert comparison_exclusion(dict(data[0], rtd=data[0]['pd']), x, 'pd') == 'no_fresh_max31865'
    add_models(x, args)
    assert x['raw_ns'] == 5083 and x['nor14_a_ns'] == 5000
    assert math.isclose(x['nor14_b_ns'], .58*x['rise_ns']+.42*x['fall_ns'])
    assert math.isclose(x['nor14_c_ns']-x['nor14_b_ns'], .26014)
    with redirect_stdout(StringIO()) as report:
        assert analyze(data, args) == 0
    output = report.getvalue()
    assert '2 common blocks, seq 901..907' in output and "'no_fresh_max31865': 1" in output
    delta = next(s.split()[2:] for s in output.splitlines() if s.startswith('Change (ps)'))
    assert [float(v) for v in delta] == [0,0,0,-260.14]
    with redirect_stdout(StringIO()) as report, redirect_stderr(StringIO()):
        args.csv = True
        assert analyze(data, args) == 0
    rows = list(csv.DictReader(StringIO(report.getvalue())))
    assert [int(r['sequence']) for r in rows] == [901,902,903,905,906,907]
    assert float(rows[-1]['rtd_adjustment_ps']) == -130.07
    assert all(r['segment'] == '1' for r in rows)
    # Never interpolate across an update gap, even with adjacent sequence IDs.
    points = [dict(first=i, last=i, first_update=i, last_update=i,
                   direction=leg, temp=t, v=t)
              for i,(leg,t) in enumerate([('warming',30),('warming',31),
                                         ('cooling',31),('cooling',30)])]
    assert matched(points, 'v') == (5, 0)
    points[3]['first_update'] += 1
    assert matched(points, 'v') == (0, None)


def self_test():
    # Two returns with opposite motion and one-cycle TX variation.
    b = dict(schema=alpha.BRACKET_SCHEMA, population='POST_SEED_PRE_CORE', enabled=1, changes=0,
             input=2, n=2, cps=600000000, low_first=0, timeout=0, wide=0, tx_outlier=0,
             r=6100, f2=11800, rr=3000**2+3100**2, ff4=6000**2+5800**2,
             rf2=3000*6000+3100*5800, tx=601, tx_sq=300**2+301**2,
             rx2_sq=600**2+202**2, rx2_min=202, rx2_max=600,
             span=24, span_max=12, short_n=1, short_rx2=600, short_tx=300)
    p = moments(b)
    assert p['corr_rf'] == -1 and p['mid_sd_ns']==0 and p['mid_ns']==5000
    assert math.isclose(p['rx_ns']-p['tx_ns'], p['diff_ns'])
    assert math.isclose(p['phase_gap_ns'], 200*5/3)
    try:
        moments(dict(b, rf2=b['rf2']+100000))
    except ValueError:
        pass
    else:
        raise AssertionError('impossible covariance admitted')

    row = dict(id=1, ts='test', name='A', sequence=1, campaign_id='1', reset='1',
               report_schema='PHOTONS_V1', snapshot='true', period='1000000000',
               upd='1', acq=str(0x52353030), model='RAW_FLIGHT_V1', adjustment='0',
               pi_model='RAW', pi_adjustment='0', pulse='500', changes='0',
               dac_state='CONFIGURED', dac='45875', dac_mode='NOR12', writes='0',
               cadence='1000', target='4700', raw='5083', raw_n='2', high=None, low=None,
               low_n='0', high_n='0', outside=None, altitude=None, elapsed_ms='1000',
               timing=dict(round_trip_ms=10, context_after_ingress_ms=5),
               rtd=dict(status='OK',age_ms=100,raw_temperature_c=31), edge=b,
               cps='600000000', inp='2', input_mean='5083.333333333')
    assert exclusion(row) is None and decode(row, None)['high_mv'] is None
    assert exclusion(dict(row,edge=None)) and exclusion(dict(row,edge=dict(b,changes=1)))
    assert exclusion(dict(row,changes='1')) and exclusion(dict(row,dac='45874'))
    servo = dict(row, dac_mode='SERVO', servo_target='410', readback='45875')
    assert exclusion(servo) is None and exclusion(dict(servo, readback='45876')) == 'servo_drive'
    decoded = decode(servo, None)
    assert regime(decoded) == regime(dict(decoded, dac_code='45876', dac_writes='1'))
    assert regime(decoded) != regime(dict(decoded, servo_target_mv=411))
    tagged = decode(dict(servo, threshold_mv='375.25'), None)
    assert decoded['threshold_mv'] is None and tagged['threshold_mv'] == 375.25
    assert regime(decoded) != regime(tagged) != regime(dict(tagged, threshold_mv=375))
    assert exclusion(dict(row,pi_adjustment='0.01')) and exclusion(dict(row,edge=dict(b,n=0)))
    assert temperature(dict(row,rtd=dict(row['rtd'],age_ms=2991)), 'rtd') is None
    assert regime(decode(row,None)) != regime(decode(dict(row,target='4800'),None))
    assert regime(decode(row,None)) != regime(decode(dict(row,reset='2'),None))
    assert decode(row,.25)['candidate_ns'] == p['rise_ns']+.25*p['diff_ns']
    comparison_test(row)
    for gain in (1, .5):
        series = []
        for j in range(8):
            for i in range(10):
                t = 25 + (j+i/10 if j<4 else 7-j+(9-i)/10)
                r, f = 5140 + t, 5100 - gain*t
                series.append(dict(rtd_c=t, sequence=len(series), update=len(series),
                                   rise_ns=r, fall_ns=f, mid_ns=(r+f)/2))
        keys = ['rise_ns','fall_ns','mid_ns']
        blocks = list(make_blocks(series,'rtd_c',10,.03,keys,Counter()))
        for d in ('warming','cooling'):
            assert math.isclose(fit(blocks,'mid_ns',d),(1-gain)/2,abs_tol=1e-10)
            analog = [dict(q,swing_mv=200-2*q['temp']) for q in blocks]
            assert math.isclose(fit(analog,'rise_ns',d,'swing_mv'),-.5,abs_tol=1e-10)
        points, gap = matched(blocks,'mid_ns')
        assert points == 12 and gap < 1e-10
        offset = [dict(b,mid_ns=b['mid_ns']+0.31) if b['direction']=='cooling' else b
                  for b in blocks]
        assert math.isclose(matched(offset,'mid_ns')[1], .31)
        del series[5]
        series[40]['rtd_c'] = None
        assert len(list(make_blocks(series,'rtd_c',10,.03,keys,Counter()))) == 6
    from contextlib import redirect_stdout
    from io import BytesIO, StringIO
    from unittest.mock import patch

    # The baseline is independent of campaign number and absolute sequence.
    sample = [dict(row, public_count=str(i+1), sequence=901+i, upd=str(70+i))
              for i in range(5)]
    rows = noise_rows(sample + [dict(row, edge=None)], 5)
    for x, value in zip(rows, [1, 3, 5, 7, 9999]):
        x['mid_ns'] = value
    assert math.isclose(noise_scatter(rows, 'mid_ns', 2), 1000*st.stdev([2, 6]))
    assert noise_scatter(rows, 'mid_ns', 3) is None
    rows[1]['phase_gap_ns'] = None
    assert noise_scatter(rows, 'phase_gap_ns', 2) is None
    with redirect_stdout(StringIO()) as report:
        noise_report(rows[:4])
    table = [line.split() for line in report.getvalue().splitlines() if line.strip()[0].isdigit()]
    assert [int(line[0]) for line in table] == [1, 2, 5, 10, 30, 60, 120]
    assert table[1][4:7] == ['2828.43', '1825.74', 'n/a']
    for changes in (dict(public_count='4'), dict(sequence=905), dict(upd='90'),
                    dict(campaign_id='2'), dict(reset='2'), dict(target='4800'),
                    dict(writes='1'), dict(edge=None), dict(edge=dict(b,n=0))):
        try:
            noise_rows([sample[0], dict(sample[1], **changes)], 2)
        except ValueError:
            continue
        raise AssertionError(f'noise analysis accepted {changes}')
    try:
        noise_rows(sample, 6)
    except ValueError as ex:
        assert '5 of 6' in str(ex)
    else:
        raise AssertionError('short noise baseline accepted')

    def message(seq, **changes):
        ph = dict(race=dict(pulse_ns=500,pulse_changes_this_fragment=0), nor14=dict(b,**changes),
                  stats=dict(acquisition_id=RAW500_ACQUISITION_ID))
        ph['core'] = dict(input_count=ph['nor14']['input'], dwt_cycles_per_second=b['cps'])
        payload = dict(sequence=seq, photons=ph)
        return (json.dumps(dict(type='publish',topic='PHOTONS_FRAGMENT',payload=payload))+'\n').encode()

    with patch.object(socket,'socket') as fake, redirect_stdout(StringIO()) as output:
        tap = fake.return_value.__enter__.return_value
        tap.makefile.side_effect = [
            BytesIO(b'{"type":"hello"}\n'+message(3,changes=1)+message(4,input=3,timeout=1)+message(5)),
            BytesIO(message(6)+message(8)),
            BytesIO(message(9,n=0,timeout=2))]
        assert live(2) == 0 and 'Paired 4/5' in output.getvalue()
        try:
            live(2)
        except ValueError as ex:
            assert 'fragment gap' in str(ex)
        else:
            raise AssertionError('live fragment gap admitted')
        assert live(1) == 1
    print('PASS: NOR14 paired moments, covariance, settings, gaps, sensor age, thermal legs, '
          'RAW/A/B/C, RTD correction, sequence bounds, CSV, noise and live tap')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('campaign',nargs='?',help='exact LANTERN campaign name')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live',type=int,metavar='N',help='observe N fragments on the Pi tap')
    mode.add_argument('--self-test',action='store_true')
    mode.add_argument('--coefficients', nargs='?', const='', metavar='PROFILE',
                      help='show saved means, visits, SD, SE and provisional estimates (default selected profile)')
    mode.add_argument('--status', action='store_true',
                      help='explain automatic learning, live predictions and matched errors')
    mode.add_argument('--readiness', action='store_true',
                      help='show coverage for the selected profile and its primary axis by default')
    parser.add_argument('--mv-min', type=float, help='lower HIGH1 bound in mV for --readiness (default 320)')
    parser.add_argument('--mv-max', type=float, help='upper HIGH1 bound in mV for --readiness (default 400)')
    parser.add_argument('--q-min', type=float, help='lower q bound for --readiness (default 0.200)')
    parser.add_argument('--q-max', type=float, help='upper q bound for --readiness (default 0.600)')
    parser.add_argument('--revision', type=int, metavar='N',
                        help='use revision N for --readiness (default latest saved)')
    mode.add_argument('--csv',action='store_true',help='emit unblocked one-second rows to stdout')
    mode.add_argument('--q', '--high1', action='store_true',
                      help='replay precision-only q and HIGH1 learning in memory (default seed 0.33)')
    mode.add_argument('--noise',action='store_true',help='print a seven-row timing noise table to stdout')
    parser.add_argument('--seconds',type=int,metavar='N',help='first N campaign seconds for --noise (default 1800)')
    parser.add_argument('--block',type=int,metavar='SECONDS')
    parser.add_argument('--sensor',choices=('rtd','pd'))
    parser.add_argument('--deadband',type=float,help='direction deadband in C/min')
    parser.add_argument('--fall-weight',type=float,help='offline fixed F weight or initial seed for --q')
    parser.add_argument('--compare', action='store_true',
                        help='compare RAW and NOR14-A/B/C on common seconds (defaults: 300 s, 0.003 C/min, F=0.42)')
    parser.add_argument('--rtd-ps-per-c', type=float, metavar='K',
                        help='signed MAX31865 slope to subtract in --compare (default 260.14 ps/C)')
    parser.add_argument('--rtd-ref-c', type=float, metavar='C',
                        help='fixed MAX31865 reference in --compare (default 31.0 C)')
    parser.add_argument('--seq-start', type=int, metavar='N', help='first included PHOTONS sequence')
    parser.add_argument('--seq-end', type=int, metavar='N', help='last included PHOTONS sequence')
    if '--self-test' not in argv[1:]:
        from zpnet.shared.report_db import add_read_arguments, validate_read_arguments
        add_read_arguments(parser)
    args = parser.parse_args(argv[1:] or ['--status'])
    start, end = args.seq_start, args.seq_end
    if args.readiness:
        if args.q_min is not None or args.q_max is not None:
            args.q_min = .200 if args.q_min is None else args.q_min
            args.q_max = .600 if args.q_max is None else args.q_max
            if not 0 <= args.q_min < args.q_max <= 1:
                parser.error('require 0 <= --q-min < --q-max <= 1')
        if args.mv_min is not None or args.mv_max is not None:
            args.mv_min = 320. if args.mv_min is None else args.mv_min
            args.mv_max = 400. if args.mv_max is None else args.mv_max
            if args.q_min is not None or not 0 <= args.mv_min < args.mv_max <= 3300:
                parser.error('use only 0 <= --mv-min < --mv-max <= 3300 for HIGH1 coverage')
        if args.revision is not None and args.revision < 0:
            parser.error('--revision must be nonnegative')
    elif any(v is not None for v in (args.q_min, args.q_max, args.mv_min, args.mv_max, args.revision)):
        parser.error('axis bounds and --revision require --readiness')
    if args.coefficients is not None or args.status or args.readiness:
        options = (args.campaign, start, end, args.seconds, args.block, args.sensor, args.deadband,
                   args.fall_weight, args.rtd_ps_per_c, args.rtd_ref_c, args.batch_size,
                   args.batch_pause, args.read_backoff)
        if args.compare or args.fast or any(v is not None for v in options):
            parser.error('use --status, --readiness or --coefficients [PROFILE] without campaign or scan options')
    if args.compare or start is not None or end is not None:
        if args.noise or args.live is not None or args.self_test:
            parser.error('use comparison and sequence bounds with a campaign report or --csv')
    if any(n is not None and n < 0 for n in (start, end)):
        parser.error('sequence bounds must be nonnegative')
    if start is not None and end is not None and start > end:
        parser.error('--seq-start must be less than or equal to --seq-end')
    if args.compare:
        if args.fall_weight is None:
            args.fall_weight = .42
        if args.rtd_ps_per_c is None:
            args.rtd_ps_per_c = 260.14
        if args.rtd_ref_c is None:
            args.rtd_ref_c = 31.0
        if not (math.isfinite(args.rtd_ps_per_c) and math.isfinite(args.rtd_ref_c)):
            parser.error('RTD slope and reference must be finite')
    elif args.rtd_ps_per_c is not None or args.rtd_ref_c is not None:
        parser.error('--rtd-ps-per-c and --rtd-ref-c require --compare')
    if args.seconds is not None and (not args.noise or args.seconds < 2):
        parser.error('use --seconds N with --noise and N >= 2')
    if args.self_test:
        self_test()
        return 0
    if args.noise and any(x is not None for x in (args.block, args.sensor, args.deadband, args.fall_weight)):
        parser.error('--noise uses fixed intervals and equal weights, omit thermal and weight options')
    if args.q:
        if args.compare or any(x is not None for x in (args.sensor, args.block, args.deadband)):
            parser.error('Use --q without --sensor, --compare, --block or --deadband to replay q and HIGH1.')
        if args.fall_weight is None:
            args.fall_weight = .33
    if args.block is None:
        args.block = 300 if args.compare else 60
    if args.sensor is None:
        args.sensor = 'rtd'
    if args.deadband is None:
        args.deadband = .003 if args.compare else .03
    if args.block < 3 or not math.isfinite(args.deadband) or args.deadband < 0:
        parser.error('use blocks of at least three seconds and a nonnegative finite deadband')
    if args.fall_weight is not None and not 0 <= args.fall_weight <= 1:
        parser.error('--fall-weight must be in [0,1]')
    if args.live is not None and (args.live < 1 or args.campaign or args.csv):
        parser.error('use --live N alone with a positive count')
    try:
        if args.status:
            return live_status()
        if args.readiness:
            campaign_readiness(args.q_min, args.q_max, args.revision, args.mv_min, args.mv_max)
            return 0
        if args.coefficients is not None:
            saved_coefficients(args.coefficients)
            return 0
        if args.live is not None:
            return live(args.live)
        if not args.campaign:
            parser.error('supply a campaign name or use --status, --readiness, --coefficients or --live N')
        validate_read_arguments(parser,args)
        with closing(sd.scan([args.campaign],args,projection=projection(start,end,high1=args.q))) as source:
            if args.q:
                replay_q(source, args.fall_weight)
                return 0
            if args.noise:
                noise_report(noise_rows(source, args.seconds or 1800))
                return 0
            return analyze(source, args)
    except (ValueError, OSError, KeyError) as e:
        print(f'ERROR: {e}',file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
