"""Read-only database witness for Teensy PHOTONS voltage LAP normalization.

    zt photons_voltage_witness
    zt photons_voltage_witness --rows 300 --show 30
    zt photons_voltage_witness --campaign HeatCool2 --rows 600
    zt photons_voltage_witness --rows 120 --jsonl
    zt photons_voltage_witness --rows 120 --show 12 --fast --require-nor13b
    zt photons_voltage_witness --rows 120 --show 12 --fast --require-raw
    zt photons_voltage_witness --rows 120 --show 12 --fast --require-nor14q
    zt photons_voltage_witness --rows 120 --show 12 --fast --require-nor14qfi
    zt photons_voltage_witness --rows 120 --show 12 --fast --require-nor14high1

Reads latest persisted LANTERN/PHOTONS_V1 campaign_detail rows, including
campaign-less observations. Does not listen to PUBSUB, invoke firmware RPC,
change database records, or change the model. NOR2–NOR4 use persisted HIGH60; NOR5/NOR6/NOR7 use the exact Teensy HIGH5 predictor
persisted at photons.pd_out.high5_window.high_mean_mv.
NOR8 uses the recorded synthetic temperature. NOR9 and NOR9.1 also use the RTD
mean. NOR9 caps the RTD term. NOR9.1 extends the same slope above the knee
without an upper limit. Earlier NOR9 records may carry a HIGH5 diagnostic.
NOR10 records its lagged synthetic input and the fraction of warming correction applied.
NOR11 publishes the measured LAP and records HIGH1 as telemetry.
NOR12 records a Pi DAC decision beside that same unchanged RAW witness.
SERVO records HIGH1 target, signed error and DAC movement independently of the LAP model.
NOR12R and NOR13-B record their Pi corrections separately from RAW timing.
R500 and QFI4 preserve RAW. NOR14-Q, NOR14-QFI and NOR14-HIGH1 combine measured
pairs using the recorded coefficient and applied offset. INTERPOLATED bridges
missing levels. CLAMPED identifies endpoint use. PROVISIONAL marks a fast QFI
estimate pending a precision visit. FIXED marks the 0.33 fallback or a tagged rise-only trial.
NOR-H adds a linear adjustment from the same fragment's HIGH1 mean.
NOR-H10T adds a second term from the BME PD sample recorded by the producer.
NOR11 and NOR-H variants verify raw LAP from the retained cycle mean and fragment DWT rate.
NOR1 historical fragment-HIGH witnesses remain readable as a distinct epoch.

Reconstructs the linear-model correction from the persisted firmware identity,
reference and slope; corroborates raw, correction and published Welford
populations against both the Teensy and Pi witnesses. Reports descriptive
between-fragment variation and within-fragment ADC sample SE as separate
quantities. ADC samples and accepted races are not assumed to be paired.

main(argv) includes the program name, as required by the zt runner.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from dataclasses import dataclass
from datetime import datetime, timezone

from zpnet.processes.photons import nor14_alpha as alpha
from zpnet.processes.photons.nor12r import PAIRED_MODELS, Q_SCHEMA, RISE_ONLY
from zpnet.processes.photons.nor14_calibration import BRACKET_PROFILE, MIN_SEPARATION_NS
from zpnet.shared.report_db import add_read_arguments, validate_read_arguments, campaign_rows

VERSION = '2026-12-21.1'
NOR12R_SCHEMA = 'PI_PHOTONS_NOR12R_V1'
NOR13B_SCHEMA = 'PI_PHOTONS_NOR13B_V1'
RAW_SCHEMA = 'PI_PHOTONS_RAW_V1'
Q_PREDICTIONS = ('APPLIED', 'INTERPOLATED', 'CLAMPED', 'PROVISIONAL')
Q_SOURCES = (*Q_PREDICTIONS, 'FIXED', 'UNAVAILABLE')
SCHEMA = 'PHOTONS_V1'
FIRMWARE_SCHEMA = 'PHOTONS_VOLTAGE_NORMALIZATION_V1'
from zpnet.shared.photons_voltage import (
    H10T_MODEL, h10t_terms, check_h10t_cut, RAW500_ACQUISITION_ID, QFI4_ACQUISITION_ID,
    Q_MODEL, LEGACY_Q_MODEL, HIGH1_MODEL, Q_MODELS, NOR15_MODEL, SERVO_THRESHOLD_MV,
    NONE_MODEL, THERMAL_MODEL, THERMAL_MODELS, NOR9_MODEL, NOR9_1_MODEL, NOR10_MODEL, NOR11_MODEL,
    Q355_MODEL, NOR_H_WINDOWS, ROLLING_H, nor_h_label, NOR_H_COEFFICIENTS, RTD_MODELS, HIGH1_VOLTAGE_SOURCE, VOLTAGE_MODELS, VOLTAGE_WINDOWS,
    fragment_high1, pd_low_statistics, voltage_adjustment, voltage_application, voltage_local_slope,
    voltage_coefficient_fields, voltage_window,
)

ADC_SCALE_MV = 3300.0 / 4095.0
# Overnight HeatCool1 development fit domain; observation outside it is an
# extrapolation, not a violation of the firmware normalization contract.
V1_FIT_LOW_MV = 428.284913
V1_FIT_HIGH_MV = 494.716587
# V2 endpoints are the reported (rounded) HighLow1 60-second block-mean range.
# These are diagnostic extrapolation markers, never admission limits/clamps.
MODEL_FIT_RANGES_MV = {
    'PD200T_HIGH_LINEAR_V1': (V1_FIT_LOW_MV, V1_FIT_HIGH_MV),
    'PD200T_HIGH60_LINEAR_V1': (V1_FIT_LOW_MV, V1_FIT_HIGH_MV),
    'PD200T_HIGH60_LINEAR_V2': (455.031, 461.469),
    'PD200T_HIGH60_QUADRATIC_V1': (438.3795, 465.7743),
    'PD200T_HIGH5_QUADRATIC_V1': (439.1703, 459.3281),
    # The expected 439..441 mV servo band is NOT an empirical fit range.
    'PD200T_HIGH5_SERVO_BASELINE_V1': None,
    # Rounded training block-mean range; diagnostic only, not ADC limits.
    'PD200T_HIGH5_SERVO_LINEAR_V1': (437.819, 442.462),
    NONE_MODEL: None,
    THERMAL_MODEL: None,
    NOR9_MODEL: None,
    NOR9_1_MODEL: None,
    NOR10_MODEL: None,
    NOR11_MODEL: None,
    # PhoChumash2 #104, 239 nonoverlapping 60-second HIGH1 means.
    **{model: (358.171, 400.444) for model in NOR_H_WINDOWS},
    Q355_MODEL: None,
    H10T_MODEL: None,
}
# The Teensy carries sixteen significant decimal digits; these tolerances
# cover representation rounding, not unmodeled physical measurement noise.
CLOSURE_NS = 1e-6
CLOSURE_MV = 1e-6


@dataclass(frozen=True)
class Observation:
    id: int
    sequence: int
    reset: int
    campaign: str | None
    model: str
    voltage_mv: float | None
    voltage_source: str
    window_n: int
    window_elapsed_ms: int
    window_complete: bool
    slope_ns_per_mv: float
    raw_ns: float
    adjustment_ns: float
    published_ns: float
    adc_n: int
    races: int
    adc_sd_mv: float | None
    adc_se_mv: float | None
    seconds: float
    stamp: str
    applied_temperature_c: float | None
    applied_rtd_temperature_c: float | None
    lagged_temperature_c: float | None
    warm_weight_permille: int | None
    temperature_age_ms: int | None = None
    temperature_sequence: int | None = None
    voltage_term_ns: float | None = None
    thermal_term_ns: float | None = None
    nor12: dict | None = None
    servo: dict | None = None
    nor12r: dict | None = None
    raw_60s_ns: float | None = None
    acquisition_id: int | None = None
    threshold_mv: float | None = None

    @property
    def pi_model(self):
        if self.nor12r is not None:
            if self.nor12r['schema'] == Q_SCHEMA:
                return self.nor12r['model']
            return {RAW_SCHEMA: 'RAW', NOR13B_SCHEMA: 'NOR13-B',
                    NOR12R_SCHEMA: 'NOR12R'}[self.nor12r['schema']]

    @property
    def servo_mode(self):
        if self.servo:
            if self.servo.get("target_q") is not None:
                return f"Q {self.servo['target_q']}" if self.servo["enabled"] else "OFF Q"
            return f"HIGH1 {self.servo['target_mv']} mV" if self.servo['enabled'] else 'OFF'
        # Paused/manual or waiting rows are RAW but not under feedback.
        if self.nor12 and self.nor12.get("enabled") is False:
            return self.nor12["status"].lower()
        # Every NOR12 decision before the rolling release was fixed-setting.
        return self.nor12.get("mode", "settled") if self.nor12 else None


def arguments(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--rows', type=int, default=120,
                   help='latest database observations to inspect, including non-normalized rows (default 120)')
    p.add_argument('--show', type=int, default=25,
                   help='number of most recent normalized rows to print (default 25)')
    p.add_argument('--campaign', type=str,
                   help='select exact persisted campaign name; default includes campaign-less observations')
    p.add_argument('--jsonl', action='store_true',
                   help='print structured row and summary results as JSON lines')
    required = p.add_mutually_exclusive_group()
    required.add_argument('--require-nor12r', action='store_true',
                          help='require Pi NOR12R evidence on every selected PHOTONS row, even off the rail')
    required.add_argument('--require-nor13b', action='store_true',
                          help='require NOR13-B evidence on every row and at least one normalized LAP')
    required.add_argument('--require-raw', action='store_true',
                          help='require unchanged Pi RAW and an unmixed 500 ns pulse setting on every row')
    required.add_argument('--require-nor14q', action='store_true',
                          help='require NOR14-Q on every row and at least one paired LAP')
    required.add_argument('--require-nor14qfi', action='store_true',
                          help='require QFI4, 4000 ns, falling IRQ and a QFI calibration on every row and at least one paired LAP')
    required.add_argument('--require-nor14high1', action='store_true',
                          help='require QFI4 and NOR14-HIGH1 on every row and at least one paired LAP')
    add_read_arguments(p)
    args = p.parse_args(argv[1:])
    validate_read_arguments(p, args)
    if args.rows < 1 or args.show < 0:
        p.error('--rows must be positive and --show must be nonnegative')
    return args


def database_rows(args):
    projection = """
        SELECT id, schema #>> '{}' AS report_schema, campaign,
               jsonb_build_object(
                   'schema', schema,
                   'sequence', sequence,
                   'published_at_utc', published_at_utc,
                   'normalization', normalization,
                   'nor12', nor12,
                   'servo', servo,
                   'drive', laser_dac -> 'mode',
                   'threshold_mv', laser_dac -> 'threshold_mv',
                   'nor12r', nor12r,
                   'code', laser_dac -> 'commanded_code',
                   'readback', laser_dac -> 'readback_input_code',
                   'measurement', measurement,
                   'photons', jsonb_build_object(
                       'fragment_elapsed_ms', photons #> '{fragment_elapsed_ms}',
                       'core', photons #> '{core}',
                       'nor14', photons #> '{nor14}',
                       'science', jsonb_build_object(
                           'exclusion_reasons', photons #> '{science,exclusion_reasons}'),
                       'pd_out', photons #> '{pd_out}',
                       'voltage_normalization', photons #> '{voltage_normalization}',
                       'race', jsonb_build_object(
                           'pulse_ns', photons #> '{race,pulse_ns}',
                           'pulse_changes_this_fragment', photons #> '{race,pulse_changes_this_fragment}',
                           'flight_ns', photons #> '{race,flight_ns}'
                       ),
                       'stats', jsonb_build_object(
                           'acquisition_id', photons #> '{stats,acquisition_id}',
                           'reset_count', photons #> '{stats,reset_count}',
                           'lap_buckets', photons #> '{stats,lap_buckets}'
                       )
                   )
               ) AS witness
    """
    for row in campaign_rows(args.campaign, projection, args, descending=True, limit=args.rows,
                             include_nor12=True, include_laser_dac=True):
        value = row['witness']
        payload = json.loads(value) if isinstance(value, str) else value
        yield int(row['id']), row['campaign'], payload


def finite(value, label):
    f = float(value)
    if not math.isfinite(f):
        raise ValueError(f'{label} must be finite: {value!r}')
    return f


def expect_close(observed, expected, label, tolerance=CLOSURE_NS):
    if abs(finite(observed, label) - finite(expected, label + ' expected')) > tolerance:
        raise ValueError(f'{label}: observed={observed} expected={expected} tolerance={tolerance:g}')


def check_welford(raw, published, delta):
    n = int(raw['n'])
    if n <= 0 or int(published['n']) != n:
        raise ValueError('raw/published accepted-race N does not close')
    for key in ('mean', 'min', 'max'):
        expect_close(published[key], finite(raw[key], 'raw.' + key) + delta,
                     'Welford ' + key)
    expect_close(published['m2'], raw['m2'], 'Welford M2')
    # A uniform offset preserves the within-fragment SD/SE.
    for key in ('stddev', 'stderr'):
        expect_close(published[key], raw[key], 'Welford ' + key)
    return n


def check_nor13b(payload, raw, result, d):
    """Reconstruct the correction from the crossing fraction, not from ERR5."""
    if result['model'] != 'NOR13-B' or result['scale_ns'] != 39.89854:
        raise ValueError('unexpected NOR13-B policy')
    if raw['n']:
        expect_close(result['raw_ns'], raw['mean'], 'NOR13-B RAW mean')
    elif result['raw_ns'] is not None:
        raise ValueError('NOR13-B assigned RAW to empty fragment')
    if raw['n'] and d['status'] == 'FIXED':
        code = payload.get('code', (payload.get('laser_dac') or {}).get('commanded_code'))
        lo, hi = finite(d['low5_mv'], 'LOW5'), finite(d['high5_mv'], 'HIGH5')
        if not (d['enabled'] and d['mode'] == 'rolling' and d['samples'] == 5
                and d['threshold_mv'] == 270 and 0 <= lo < 270 < hi <= 3300
                and d['step_in_window'] is False and d['delta_v'] == 0
                and code == d['next_code'] == 45875):
            raise ValueError('NOR13-B FIXED decision or DAC receipt mismatch')
        mid = (lo + hi) / 2
        expect_close(d['midpoint_mv'], mid, 'NOR13-B MID5', CLOSURE_MV)
        expect_close(d['error_mv'], 270 - mid, 'NOR13-B ERR5', CLOSURE_MV)
        adjustment = 39.89854 * (.5 - (270 - lo) / (hi - lo))
        expect_close(result['adjustment_ns'], adjustment, 'NOR13-B signed adjustment', 1e-9)
        expect_close(result['lap_ns'], raw['mean'] + adjustment, 'NOR13-B corrected LAP', 1e-9)
        check_welford(raw, result['normalized_flight_ns'], adjustment)
    elif any(result[k] is not None for k in ('adjustment_ns', 'lap_ns', 'normalized_flight_ns')):
        raise ValueError('NOR13-B assigned a correction without a FIXED crossing')

    # Only admitted races are counted. Prior RAW history is not a substitute.
    buckets = payload['photons']['stats']['lap_buckets']
    corrected = result['lap_buckets']
    if not isinstance(corrected, dict) or corrected.keys() != buckets.keys():
        raise ValueError('missing NOR13-B rolling buckets')
    for key, bucket in corrected.items():
        if bucket is None:
            if raw['n'] and result['lap_ns'] is not None and buckets[key]:
                raise ValueError(f'missing NOR13-B {key} population')
            continue
        count = bucket['sample_count']
        if type(count) is not int or not 0 < count <= buckets[key]['sample_count']:
            raise ValueError(f'bad NOR13-B {key} race population')
        finite(bucket['mean_lap_ns'], 'NOR13-B ' + key)


def recorded_threshold(payload):
    return payload.get('threshold_mv', (payload.get('laser_dac') or {}).get('threshold_mv'))


def check_nor14q(photons, raw, result, threshold=270):
    """Reconstruct LAP with the recorded weight without refitting history."""
    qfi = photons['stats']['acquisition_id'] == QFI4_ACQUISITION_ID
    model = result['model']
    expected = PAIRED_MODELS if qfi else (LEGACY_Q_MODEL,)
    if model not in expected or result['raw_ns'] != (raw['mean'] if raw['n'] else None):
        raise ValueError(f'{model} model or independent RAW mismatch')
    if not result['profile'] or qfi != (result['profile'] != BRACKET_PROFILE):
        raise ValueError(f'{model} profile mismatch')
    source = result['source']
    if source == 'UNAVAILABLE':
        if result['n'] or any(result[k] is not None
                              for k in ('lap_ns', 'fall_weight', 'adjustment_ns', 'normalized_flight_ns')):
            raise ValueError(f'unavailable {model} carries a LAP')
        return
    if qfi:
        check_qfi_capture(photons)
    w = finite(result['fall_weight'], f'{model} wF')
    trial = result.get('policy') == RISE_ONLY
    if trial:
        if (not qfi or model == NOR15_MODEL or source != 'FIXED' or result['reason'] != 'RISE_ONLY'
                or w != 0 or result.get('b_ns') != 0):
            raise ValueError('Invalid rise-only LAP')
    elif source == 'FIXED':
        if w != .33 or result['reason'] not in ('WARMUP', 'NO_DIRECTION', 'NO_COVERAGE', 'ADC', 'THRESHOLD'):
            raise ValueError(f'{model} fixed fallback must use 0.33 with a recorded reason')
    elif (source not in Q_PREDICTIONS or (source == 'PROVISIONAL' and not qfi)
          or result['reason'] != source or not 0 <= w <= 1):
        raise ValueError(f'unexpected {model} source or weight')
    pd = photons['pd_out']
    if model in (HIGH1_MODEL, NOR15_MODEL):
        if source != 'FIXED':
            if not pd['sample_count'] or pd.get('busy_edges'):
                raise ValueError('HIGH1 applied without a current amplitude')
            expect_close(result['high1_mv'], pd['high1_mv'], f'{model} HIGH1 mV', 1e-9)
        if model == NOR15_MODEL:
            # Pre-promotion Coyote records retain their original source.
            sources = ('APPLIED', 'PROVISIONAL') if result['revision'] == 3 else ('PROVISIONAL',)
            if (source not in sources or result['q'] is not None or not pd_low_statistics(pd)['count']
                    or not pd['low1_mv'] < threshold < pd['high1_mv']):
                raise ValueError('NOR15 crossing or source mismatch')
            inputs = photons['nor14']['input']
            if result['revision'] in (3, 4):
                policy = 'FIXED_PAIR_V2' if result['revision'] == 3 else 'SERVO_Q_PAIR_V1'
                if (threshold != 375 or result['policy'] != policy
                        or w != 0.698693 or result.get('b_ns') != 10.629809
                        or result['delta_ns'] > -1 or 100 * result['n'] < 99 * inputs):
                    raise ValueError('NOR15 Coyote coefficient mismatch')
            elif (result['revision'] not in (1, 2) or threshold != SERVO_THRESHOLD_MV
                  or result['n'] != inputs or result['delta_ns'] < 1 or result.get('b_ns', 0.)):
                raise ValueError('Legacy NOR15 mismatch')
    elif result['reason'] not in ('ADC', 'THRESHOLD') and not (trial and result['q'] is None):
        low, high = pd['low1_mv'], pd['high1_mv']
        if not (pd_low_statistics(pd)['count'] and low < threshold < high):
            raise ValueError(f'{model} requires an observed threshold crossing')
        expect_close(result['q'], (threshold - low) / (high - low), f'{model} threshold fraction', 1e-9)
    edge = photons['nor14']
    n = edge['n']
    if (not raw['n'] or not n or result['n'] != n or edge['cps'] != photons['core']['dwt_cycles_per_second']
            or edge['population'] != 'POST_SEED_PRE_CORE' or result['normalized_flight_ns']['n'] != n):
        raise ValueError(f'{model} pair population disagrees with firmware')
    lap = ((1 - w) * edge['r'] + w * edge['f2'] / 2) * 1e9 / (n * edge['cps'])
    if model in (HIGH1_MODEL, NOR15_MODEL):
        delta = (edge['f2'] / 2 - edge['r']) * 1e9 / (n * edge['cps'])
        expect_close(result['delta_ns'], delta, 'HIGH1 FL-RL', 1e-9)
        if result['crossover'] != (abs(result['delta_ns']) < MIN_SEPARATION_NS):
            raise ValueError('HIGH1 crossover differs from recorded FL-RL')
        if model == HIGH1_MODEL and not result['crossover'] and result.get('b_ns', 0.):
            raise ValueError('HIGH1 offset outside crossover')
    if qfi and source != 'FIXED':
        lap += finite(result.get('b_ns', 0.), f'{model} b')
    expect_close(result['lap_ns'], lap, f'{model} paired LAP', 1e-9)
    expect_close(result['normalized_flight_ns']['mean'], lap, f'{model} paired mean', 1e-9)
    expect_close(result['adjustment_ns'], lap - raw['mean'], f'{model} offset from RAW', 1e-9)


def check_qfi_capture(photons):
    edge = photons.get('nor14')
    race = photons['race']
    if (not edge or edge['schema'] != alpha.QFI_SCHEMA or edge['population'] != alpha.POPULATION
            or edge['enabled'] != 1 or edge['changes'] or race['pulse_ns'] != alpha.QFI_PULSE_NS
            or race['pulse_changes_this_fragment']):
        raise ValueError('NOR14-QFI pulse or capture mismatch')
    losses = [edge[key] for key in alpha.QFI_LOSSES]
    if (edge['f2'] % 2 or min(losses) < 0 or edge['n'] + sum(losses) > edge['input']
            or edge['input'] != photons['core']['input_count']):
        raise ValueError('NOR14-QFI interrupt pair or loss accounting mismatch')


def check_servo(d, pd):
    q_mode = d.get('target_q') is not None
    target = finite(d['target_q' if q_mode else 'target_mv'], 'SERVO target')
    high, step = d['high1_mv'], d['step_codes']
    if (d['schema'] != 'PI_PHOTONS_SERVO_V1' or type(d['enabled']) is not bool
            or not isinstance(d['status'], str) or type(step) is not int
            or (step and (not d['enabled'] or d['action'] != ('UP' if step > 0 else 'DOWN')))
            or high != pd.get('high1_mv') or d['low1_mv'] != pd.get('low1_mv')):
        raise ValueError('SERVO decision mismatch')
    if q_mode:
        low, threshold = d['low1_mv'], d['threshold_mv']
        if not 0 < target < 1 or abs(step) > 80:
            raise ValueError('SERVO-Q target or step mismatch')
        if None not in (low, high, threshold) and 0 < low < threshold < high:
            q = (threshold - low) / (high - low)
            expect_close(d['q1'], q, 'SERVO-Q crossing', 1e-9)
            expect_close(d['error_q'], target - q, 'SERVO-Q error', 1e-9)
        elif d['q1'] is not None or step:
            raise ValueError('SERVO-Q missing crossing')
        if step:
            code = d['next_code']
            allowed = ((threshold == 375 and 46531 <= code <= 48496)
                       or (threshold == 341 and .380 <= target <= .460 and 41943 <= code <= 48496))
            if not allowed or step * (d['mean_q'] - target) <= 0:
                raise ValueError('SERVO-Q movement mismatch')
    elif high is not None:
        expect_close(d['error_mv'], target - high, 'SERVO target minus HIGH1', CLOSURE_MV)
    elif d['error_mv'] is not None or step:
        raise ValueError('SERVO action or error without HIGH1')
    expect_close(d['delta_v'], step * 2.5 / 65536, 'SERVO DAC step', 1e-9)
    if step:
        expect_close(d['next_dac_v'], d['dac_v'] + d['delta_v'], 'SERVO next DAC', 1e-9)


def check_nor12r(payload, raw):
    """Independent per-second reconstruction. Never substitute a corrected LAP for RAW."""
    result = payload['nor12r']
    d = payload.get('nor12')
    servo = payload.get('servo')
    if (not isinstance(result, dict) or result['schema'] not in (NOR12R_SCHEMA, NOR13B_SCHEMA, RAW_SCHEMA, Q_SCHEMA)
            or result['sequence'] != payload['sequence']
            or payload['measurement']['normalization_id'] != NOR11_MODEL
            or (servo is not None and result['schema'] not in (RAW_SCHEMA, Q_SCHEMA))):
        raise ValueError('Pi result or controller decision identity mismatch')
    if servo is None and (not isinstance(d, dict) or d['schema'] != 'PI_PHOTONS_NOR12_V1'
                          or type(d['enabled']) is not bool or not isinstance(d['status'], str)):
        raise ValueError('Pi result or controller decision identity mismatch')
    stats = payload['photons']['stats']
    if (result['schema'] in (RAW_SCHEMA, Q_SCHEMA)) != (stats['acquisition_id'] in alpha.PROTOCOLS):
        raise ValueError('Pi policy and acquisition epoch disagree')
    if result['schema'] == Q_SCHEMA:
        threshold = recorded_threshold(payload)
        if (result['model'] == NOR15_MODEL and result['revision'] == 4
                and result['source'] != 'UNAVAILABLE'):
            dac = payload.get('laser_dac') or {}
            code = payload.get('code', dac.get('commanded_code'))
            if (payload.get('drive', dac.get('mode')) != 'SERVO_Q'
                    or code != payload.get('readback', dac.get('readback_input_code'))
                    or code is None or not 46531 <= code <= 48496):
                raise ValueError('NOR15 revision 4 drive mismatch')
        if (result['model'] == NOR15_MODEL and result['revision'] == 3
                and result['source'] != 'UNAVAILABLE'):
            dac = payload.get('laser_dac') or {}
            if (payload.get('drive', dac.get('mode')) != 'MANUAL'
                    or payload.get('code', dac.get('commanded_code')) != 48496
                    or payload.get('readback', dac.get('readback_input_code')) != 48496):
                raise ValueError('NOR15 revision 3 drive mismatch')
        if threshold is None:
            # Historical manual q used 270 even when a paused SERVO receipt said 349.
            drive = payload.get('drive', (payload.get('laser_dac') or {}).get('mode'))
            threshold = SERVO_THRESHOLD_MV if drive == 'SERVO' or result['model'] == NOR15_MODEL else 270
        return check_nor14q(payload['photons'], raw, result, threshold)
    if result['schema'] == RAW_SCHEMA:
        mean = raw['mean'] if raw['n'] else None
        if (result['model'] != 'RAW' or result['adjustment_ns'] != 0
                or result['raw_ns'] != mean or result['lap_ns'] != mean
                or result['normalized_flight_ns'] != (raw if raw['n'] else None)
                or result['lap_buckets'] != stats['lap_buckets']):
            raise ValueError('Pi RAW result differs from firmware timing')
        return
    if result['schema'] == NOR13B_SCHEMA:
        return check_nor13b(payload, raw, result, d)
    if result['k_ns_per_mv'] != 1.0:
        raise ValueError('unexpected NOR12R coefficient')
    # The upstream RAW and NOR12 decision sequence/producer checks also apply.
    weight = adjustment = 0.0
    if (raw['n'] and d['enabled'] and d['status'] == 'LIMIT LOW'
            and d['samples'] == 5 and d['threshold_mv'] == 270):
        mid = (finite(d['low5_mv'], 'LOW5') + finite(d['high5_mv'], 'HIGH5')) / 2
        expect_close(d['midpoint_mv'], mid, 'NOR12R MID5', CLOSURE_MV)
        err = finite(d['error_mv'], 'ERR5')
        expect_close(err, 270 - mid, 'NOR12R ERR5', CLOSURE_MV)
        weight = min(1., max(0., (-err - .25) / .75))
        adjustment = -err * weight
    if not weight and (result['weight'] != 0 or result['adjustment_ns'] != 0):
        raise ValueError('NOR12R must be exactly zero outside the residual ramp')
    expect_close(result['weight'], weight, 'NOR12R weight', 1e-9)
    expect_close(result['adjustment_ns'], adjustment, 'NOR12R signed adjustment', 1e-9)
    if raw['n']:
        expect_close(result['raw_ns'], raw['mean'], 'NOR12R RAW mean')
        expect_close(result['lap_ns'], raw['mean'] + adjustment, 'NOR12R corrected LAP')
        check_welford(raw, result['normalized_flight_ns'], adjustment)
    elif (result['raw_ns'] is not None or result['lap_ns'] is not None
          or result['normalized_flight_ns'] is not None
          or payload['measurement']['normalized_flight_ns'] is not None
          or payload['measurement']['correction_ns'] is not None):
        raise ValueError('NOR12R assigned a LAP to an empty fragment')

    buckets = payload['photons']['stats']['lap_buckets']
    corrected = result['lap_buckets']
    if not isinstance(buckets, dict) or not isinstance(corrected, dict):
        raise ValueError('missing RAW or NOR12R rolling buckets')
    for key in buckets.keys() | corrected.keys():
        # Firmware omits unpopulated windows; a JSON null means the same thing.
        bucket, new = buckets.get(key), corrected.get(key)
        if bucket is None and new is None:
            continue
        if (not isinstance(bucket, dict) or not isinstance(new, dict)
                or type(bucket['sample_count']) is not int or bucket['sample_count'] <= 0
                or new['sample_count'] != bucket['sample_count']):
            raise ValueError(f'NOR12R {key} race population differs from RAW')
        finite(bucket['mean_lap_ns'], 'RAW ' + key)
        finite(new['mean_lap_ns'], 'NOR12R ' + key)


def parse_row(row_id, campaign, payload):
    photons = payload['photons']
    fw = photons['voltage_normalization']
    if fw is None:
        if payload.get('nor12r') is not None:
            raise ValueError('Pi correction without RAW firmware witness')
        return None
    if fw['schema'] != FIRMWARE_SCHEMA or fw['model_id'] not in VOLTAGE_MODELS:
        raise ValueError('unexpected Teensy normalization model identity')
    acquisition_id, source = VOLTAGE_MODELS[fw['model_id']]
    if fw['model_id'] == NOR9_MODEL and fw.get('voltage_source') == 'PD_OUT_HIGH5_MV':
        source = 'PD_OUT_HIGH5_MV'  # Archived NOR9 witness before the HIGH1 transition.
    if source != 'FRAGMENT_HIGH_MV' and fw.get('voltage_source') != source:
        raise ValueError('window firmware source identity mismatch')
    if fw['application'] != voltage_application(fw['model_id']):
        raise ValueError('unexpected Teensy normalization application policy')
    stats = photons['stats']
    measurement = payload['measurement']
    policy = payload['normalization']
    paired_epoch = fw['model_id'] == NOR11_MODEL and stats['acquisition_id'] in alpha.PROTOCOLS
    if paired_epoch:
        acquisition_id = stats['acquisition_id']
    if int(stats['acquisition_id']) != acquisition_id or int(measurement['acquisition_id']) != acquisition_id:
        raise ValueError('Teensy/Pi acquisition epoch mismatch')
    if measurement['authority'] != 'TEENSY.PHOTONS':
        raise ValueError('Pi did not preserve Teensy normalization authority')
    raw_mode = fw['model_id'] in (NONE_MODEL, NOR11_MODEL)
    expected_status = 'FIRMWARE_RAW' if raw_mode else 'FIRMWARE_CORRECTED'
    if measurement['status'] not in (expected_status, 'NO_ACCEPTED_RACES'):
        raise ValueError('unexpected Pi normalized-measurement status')
    if policy['schema'] != FIRMWARE_SCHEMA or policy['normalization_id'] != fw['model_id']:
        raise ValueError('Pi normalization policy identity mismatch')
    for key in ('application', *voltage_coefficient_fields(fw['model_id'])):
        if str(policy[key]) != str(fw[key]):
            raise ValueError('Pi/Teensy normalization policy disagrees: ' + key)
    if source != 'FRAGMENT_HIGH_MV' and policy.get('voltage_source') != source:
        raise ValueError('Pi/Teensy window source policy disagrees')

    pd = photons['pd_out']
    adc_n = int(pd['sample_count'])
    if adc_n != int(fw['adc_sample_count']):
        raise ValueError('voltage witness ADC N differs from PD OUT sample N')
    ref = finite(fw['reference_mv'], 'reference_mv')
    voltage = None if paired_epoch and not adc_n else finite(fw['high_mv'], 'high_mv')
    slope = voltage_local_slope(fw, ref if voltage is None else voltage)
    adjustment = finite(fw['adjustment_ns'], 'adjustment_ns')
    # The current-fragment ADC population stays an independent acquisition
    # witness. It is NOT the NOR2/NOR3/NOR4/NOR5 voltage predictor.
    if adc_n:
        frag_sum = int(pd['high_sum_counts'])
        frag_squares = int(pd['high_sum_squares_counts'])
        if (frag_sum < 0 or frag_sum > 4095 * adc_n or frag_squares < 0
                or adc_n * frag_squares < frag_sum * frag_sum):
            raise ValueError('ADC current-fragment integer moments are inconsistent')
    elif int(pd['high_sum_counts']) != 0 or int(pd['high_sum_squares_counts']) != 0:
        raise ValueError('empty fragment ADC population has nonzero moments')

    if source in VOLTAGE_WINDOWS:
        window = voltage_window(fw, pd)
        window_n = int(window['sample_count'])
        window_elapsed_ms = int(window['elapsed_ms'])
        complete = window_elapsed_ms >= int(window['target_ms'])
        total, squares = int(window['high_sum_counts']), int(window['high_sum_squares_counts'])
    else:
        if source == HIGH1_VOLTAGE_SOURCE:
            fragment_high1(fw, pd)
        window_n, window_elapsed_ms, complete = adc_n, int(photons['fragment_elapsed_ms']), True
        total, squares = frag_sum if adc_n else 0, frag_squares if adc_n else 0

    if window_n:
        if source == 'FRAGMENT_HIGH_MV':
            expect_close(voltage, total * ADC_SCALE_MV / window_n,
                         'legacy fragment HIGH mean voltage', CLOSURE_MV)
        adc_sd = (math.sqrt((window_n * squares - total * total) /
                            (window_n * (window_n - 1))) * ADC_SCALE_MV
                  if window_n > 1 else 0.0)
        adc_se = adc_sd / math.sqrt(window_n) if window_n > 1 else 0.0
    else:
        if voltage not in (0, None) or adjustment != 0:
            raise ValueError('zero predictor population published nonzero correction')
        adc_sd = adc_se = None
        complete = False
    thermal = fw['model_id'] == H10T_MODEL
    if window_n or thermal:
        expect_close(adjustment, voltage_adjustment(fw, voltage), 'normalization adjustment')

    raw = fw['raw_flight_ns']
    published = fw['published_flight_ns']
    race = photons['race']['flight_ns']
    if published != race:
        raise ValueError('Teensy published flight differs from canonical race flight')
    if raw != measurement['raw_flight_ns']:
        raise ValueError('Pi raw witness differs from Teensy raw flight')

    if raw_mode and (adjustment != 0.0 or raw != published):
        raise ValueError('raw acquisition must preserve the measured flight distribution exactly')
    decision = payload.get('nor12')
    servo = payload.get('servo')
    threshold = recorded_threshold(payload)
    if servo is not None:
        if (decision is not None or acquisition_id != QFI4_ACQUISITION_ID
                or servo['sequence'] != payload['sequence']):
            raise ValueError('SERVO requires a matching QFI4 fragment and exclusive control')
        check_servo(servo, pd)
        if threshold is not None and servo['threshold_mv'] != threshold:
            raise ValueError('SERVO threshold differs from DAC receipt')
    if decision is not None and (fw['model_id'] != NOR11_MODEL
                                 or decision['sequence'] != payload['sequence']):
        raise ValueError('NOR12 requires a matching RAW fragment')
    n = int(raw['n'])
    residual = payload.get('nor12r')
    if residual is not None:
        check_nor12r(payload, raw)
    if fw['model_id'] in (NOR11_MODEL, *NOR_H_WINDOWS):
        core = photons['core']
        held = check_h10t_cut(photons, payload['sequence'])
        if core['sequence'] != payload['sequence'] or core['retained_count'] != n + held:
            raise ValueError('core sequence or retained count differs from the flight population')
        if n:
            # Use the retained cycle evidence independently of both serialized LAP populations.
            projected_ns = float(core['retained_mean_cycles']) * 1_000_000_000 / core['dwt_cycles_per_second']
            expect_close(raw['mean'], projected_ns, 'raw LAP from retained cycles')
    if n == 0:
        if int(published['n']) != 0 or int(race['n']) != 0:
            raise ValueError('empty accepted flight population mismatch')
        if measurement['status'] != 'NO_ACCEPTED_RACES':
            raise ValueError('zero-race row should not claim corrected science')
        if fw['model_id'] in NOR_H_WINDOWS and (
                adjustment != 0.0 or measurement['correction_ns'] is not None
                or measurement['normalized_flight_ns'] is not None):
            raise ValueError('empty NOR-H fragment carries a correction or normalized measurement')
        return None
    if adc_n == 0 and not paired_epoch:
        raise ValueError('accepted race population has no ADC voltage evidence')
    if measurement['status'] != expected_status:
        raise ValueError('accepted flight population status disagrees with its strategy')
    check_welford(raw, published, adjustment)
    if published != measurement['normalized_flight_ns']:
        raise ValueError('Pi normalized witness differs from Teensy published flight')
    expect_close(measurement['correction_ns'], -adjustment, 'Pi inverse-correction sign')
    if measurement['normalization_id'] != fw['model_id']:
        raise ValueError('Pi normalized model ID mismatch')

    if fw['model_id'] in ROLLING_H:
        width = ROLLING_H[fw['model_id']]
        voltage = float(fw[f'high{width}_mv'])
        window_n = fw[f'high{width}_seconds']
        complete = window_n == width
    terms = h10t_terms(voltage, fw['temperature_c']) if thermal else (None, None)
    return Observation(
        id=row_id, sequence=int(payload['sequence']), reset=int(stats['reset_count']),
        acquisition_id=acquisition_id, campaign=campaign, model=str(fw['model_id']), voltage_mv=voltage,
        applied_temperature_c=(float(fw['temperature_c']) if thermal or fw['model_id'] in THERMAL_MODELS else None),
        temperature_age_ms=fw['temperature_age_ms'] if thermal else None,
        temperature_sequence=fw['temperature_sequence'] if thermal else None,
        voltage_term_ns=terms[0], thermal_term_ns=terms[1], nor12=decision, servo=servo, nor12r=residual,
        threshold_mv=threshold,
        raw_60s_ns=((stats['lap_buckets'].get('60_sec') or {}).get('mean_lap_ns') if residual else None),
        applied_rtd_temperature_c=(float(fw['rtd_temperature_c']) if fw['model_id'] in RTD_MODELS else None),
        lagged_temperature_c=(float(fw['lagged_temperature_c']) if fw['model_id'] == NOR10_MODEL else None),
        warm_weight_permille=fw.get('warm_weight_permille'),
        voltage_source=source, window_n=window_n,
        window_elapsed_ms=window_elapsed_ms, window_complete=complete,
        slope_ns_per_mv=slope,
        raw_ns=finite(raw['mean'], 'raw mean'), adjustment_ns=adjustment,
        published_ns=finite(published['mean'], 'published mean'), adc_n=adc_n,
        races=n, adc_sd_mv=adc_sd, adc_se_mv=adc_se,
        seconds=int(photons['fragment_elapsed_ms']) / 1000.0,
        stamp=str(payload['published_at_utc']),
    )


def sd(values):
    return statistics.stdev(values) if len(values) > 1 else 0.0


def pearson(x, y):
    if len(x) < 3:
        return None
    mx, my = statistics.fmean(x), statistics.fmean(y)
    xx = sum((v - mx) ** 2 for v in x)
    yy = sum((v - my) ** 2 for v in y)
    return sum((a - mx) * (b - my) for a, b in zip(x, y)) / math.sqrt(xx * yy) if xx > 0 and yy > 0 else None


def summary(rows):
    # Missing telemetry never trims the LAP population or invents a zero volt sample.
    paired = [r for r in rows if r.voltage_mv is not None]
    volts = [r.voltage_mv for r in paired]
    raw = [r.raw_ns for r in rows]
    published = [r.published_ns for r in rows]
    adj = [r.adjustment_ns for r in rows]
    raw_sd, pub_sd = sd(raw), sd(published)
    fit_range = MODEL_FIT_RANGES_MV[rows[0].model]
    info = {
        'first_id': rows[0].id, 'last_id': rows[-1].id,
        'first_sequence': rows[0].sequence, 'last_sequence': rows[-1].sequence,
        'fragments': len(rows), 'accepted_races': sum(r.races for r in rows),
        'adc_samples': sum(r.adc_n for r in rows),
        'voltage_source': rows[0].voltage_source,
        'threshold_mv': rows[0].threshold_mv,
        'window_full_rows': sum(r.window_complete for r in rows),
        'window_n_range': [min(r.window_n for r in rows), max(r.window_n for r in rows)],
        'high_range_mv': [min(volts), max(volts)] if volts else None,
        'outside_original_fit': sum(not V1_FIT_LOW_MV <= v <= V1_FIT_HIGH_MV for v in volts),
        'model_fit_range_mv': list(fit_range) if fit_range is not None else None,
        'outside_model_fit': (sum(not fit_range[0] <= v <= fit_range[1]
                                  for v in volts) if fit_range is not None else None),
        'raw_range_ns': [min(raw), max(raw)],
        'adjustment_range_ns': [min(adj), max(adj)],
        'published_range_ns': [min(published), max(published)],
        'raw_between_fragment_sd_ps': raw_sd * 1000,
        'published_between_fragment_sd_ps': pub_sd * 1000,
        'between_fragment_sd_change_pct': ((1 - pub_sd / raw_sd) * 100 if raw_sd else None),
        'high_raw_correlation': pearson(volts, [r.raw_ns for r in paired]),
        'high_published_correlation': pearson(volts, [r.published_ns for r in paired]),
        'predictor_sample_se_mv_median': None if not paired or rows[0].model in ROLLING_H else statistics.median(
            r.adc_se_mv for r in paired),
        'adjustment_predictor_sample_se_ps_median': None if not paired or rows[0].model in ROLLING_H else statistics.median(
            abs(r.slope_ns_per_mv) * r.adc_se_mv * 1000 for r in paired),
    }
    if rows[0].nor12r is not None:
        admitted = [r.nor12r for r in rows if r.nor12r['lap_ns'] is not None]
        additions = [r['adjustment_ns'] for r in admitted]
        laps = [r['lap_ns'] for r in admitted]
        info['nor12r'] = {
            'model': rows[0].pi_model, 'admitted': len(admitted),
            'limit_low': sum((r.nor12 or r.servo)['status'] == 'LIMIT LOW' for r in rows),
            'adjusted': sum(v != 0 for v in additions),
            'adjustment_range_ns': [min(additions), max(additions)] if laps else None,
            'lap_range_ns': [min(laps), max(laps)] if laps else None,
            'between_fragment_sd_ps': sd(laps) * 1000 if laps else None,
        }
        if rows[0].pi_model in Q_MODELS:
            info['nor12r']['seconds'] = {
                source: sum(r.nor12r['source'] == source for r in rows)
                for source in Q_SOURCES}
    return info


def split_epochs(rows):
    groups = []
    for row in rows:
        if (not groups or row.sequence != groups[-1][-1].sequence + 1
                or row.reset != groups[-1][-1].reset
                or row.acquisition_id != groups[-1][-1].acquisition_id
                or row.servo_mode != groups[-1][-1].servo_mode
                or row.threshold_mv != groups[-1][-1].threshold_mv
                or row.pi_model != groups[-1][-1].pi_model
                or row.model != groups[-1][-1].model
                or row.voltage_source != groups[-1][-1].voltage_source):
            groups.append([])
        groups[-1].append(row)
    return groups


def check_q_minute(minute, bucket):
    """Recompute both pair-weighted populations from observed single seconds."""
    model = minute[0].pi_model
    if bucket['span_seconds'] != 60 or bucket['missing_seconds']:
        raise ValueError(f'{model} 60-SEC time span mismatch')
    for source in Q_SOURCES:
        label = source.lower()
        key = label + '_seconds'
        count = bucket.get(key, 0) if source in ('INTERPOLATED', 'CLAMPED', 'PROVISIONAL') else bucket[key]
        if count != sum(r.nor12r['source'] == source for r in minute):
            raise ValueError(f'{model} 60-SEC {label} count mismatch')
    for prefix in ('', 'applied_'):
        laps = [r.nor12r for r in minute
                if r.nor12r['n'] and (not prefix or r.nor12r['source'] == 'APPLIED')]
        n = sum(p['n'] for p in laps)
        total = sum(p['n'] * round(p['lap_ns'] * 1_000_000) for p in laps)
        mean = bucket[prefix + 'mean_lap_ns']
        if bucket[prefix + 'sample_count'] != n or (not n and mean is not None):
            raise ValueError(f'{model} 60-SEC {prefix}pair count mismatch')
        if n:
            expect_close(mean, total / (n * 1_000_000), f'{model} 60-SEC ' + prefix + 'paired LAP', 1e-9)


def check_nor12r_windows(rows, failures):
    """Independently sum complete observed minutes, not producer prefix rings."""
    checked = dict.fromkeys(('NOR12R', 'NOR13-B', 'RAW', *Q_MODELS), 0)
    for group in split_epochs(rows):
        model = group[0].pi_model
        if not model:
            continue
        for end in range(60, len(group) + 1):
            minute = group[end-60:end]
            last = minute[-1]
            bucket = last.nor12r['lap_buckets'].get('60_sec')
            if model in Q_MODELS:
                try:
                    check_q_minute(minute, bucket)
                except (KeyError, TypeError, ValueError) as exc:
                    failures.append((last.id, f'{model} 60-SEC bucket error: {exc}'))
                else:
                    checked[model] += 1
                continue
            admitted = [r for r in minute if r.nor12r['lap_ns'] is not None]
            n = sum(r.races for r in admitted)
            if not n and bucket is None:
                continue
            if not n or not bucket or bucket['sample_count'] != n:
                failures.append((last.id, f'{model} 60-SEC admitted race count mismatch'))
                continue
            tolerance = CLOSURE_NS
            if model == 'RAW':
                # Firmware rounds each fragment total to the nearest ns before
                # adding it to the endpoint. Allow half a ns per fragment, not
                # per race, even where serialized means straddle a rounding tie.
                expected = math.fsum(r.races * r.raw_ns for r in admitted) / n
                tolerance += .5 * len(admitted) / n
            elif model == 'NOR13-B':
                expected = math.fsum(r.races * r.nor12r['lap_ns'] for r in admitted) / n
            else:
                expected = last.raw_60s_ns + math.fsum(r.races * r.nor12r['adjustment_ns'] for r in minute) / n
            if abs(bucket['mean_lap_ns'] - expected) > tolerance:
                failures.append((last.id, f'{model} 60-SEC race-weighted LAP mismatch'))
                continue
            checked[model] += 1
    return checked


def print_report(args, rows, older, failures, no_pd=0, checked_windows=None):
    print(f'PHOTONS VOLTAGE NORMALIZATION WITNESS {VERSION}')
    print(f'Generated UTC: {datetime.now(timezone.utc).isoformat(timespec="seconds")}')
    print(f'Source: read-only campaign_detail; latest {args.rows} LANTERN rows; campaign={args.campaign or "ALL (including STOPPED)"}')
    print('Models: NOR1=fragment HIGH; NOR2=HeatCool1 HIGH60; NOR3=HighLow1 linear; NOR4=HighLow2 quadratic HIGH60; NOR5=HighLow3 quadratic HIGH5; NOR6=unfitted zero baseline at 440 mV; NOR7=NOR6-1 linear residual; NONE=raw timing; NOR8=synthetic temperature; NOR9=NOR8 plus bounded RTD; NOR9.1=NOR8 plus uncapped RTD; NOR10=directional prototype; NOR11=raw timing with HIGH1 telemetry')
    print('R500 (NOR14-Q) and QFI4 (NOR14-QFI or NOR14-HIGH1) preserve firmware RAW and use paired edges. INTERPOLATED bridges missing levels. '
          'CLAMPED identifies endpoint use. '
          'PROVISIONAL uses a fast QFI estimate pending a precision visit. FIXED uses 0.33 or 0 for RISE_ONLY.')
    print('Historical NOR13-B: Pi LAP = RAW + 39.89854 * (MID - 270) / (HIGH5 - LOW5) at fixed drive.')
    print('RAW, ADJUSTMENT and PUBLISHED below are firmware values, before any Pi correction.')
    print('NOR10 and NOR11 record the completed fragment HIGH1 mean for voltage diagnostics. Archived rows use their recorded source.')
    print(f'NOR-H adds {NOR_H_COEFFICIENTS["slope_ns_per_mv"]:g} * (HIGH1_mV - '
          f'{NOR_H_COEFFICIENTS["reference_mv"]:g}) ns to the raw LAP of the same fragment.')
    print('NOR-Hn uses the same coefficients on the trailing mean of up to n HIGH1 seconds.')
    print('NOR-H10T = H10 - 0.860*(applied BME PD C - 30) ns; no Q355 or LOW term.')
    print('The NOR-H fit range describes 60-second HIGH1 means from PhoChumash2. The firmware applies no clamp.')
    print('Fit ranges are model-specific block-mean ranges; NOR4/NOR5 use development data only (approximate); NOR6, NONE, and the thermal models have no fitted voltage range.')
    print(f'Rows: checked={len(rows)}; older/unmodeled/empty={older}; H10T NO_FRESH_PD={no_pd}; closure_errors={len(failures)}')
    if getattr(args, 'require_raw', False) and rows and not failures:
        print('R500: unchanged 500 ns MOD setting verified (not a measured optical width).')
    if (getattr(args, 'require_nor14qfi', False) or getattr(args, 'require_nor14high1', False)) and rows and not failures:
        print('QFI4 verified. 4000 ns MOD setting, falling interrupt source and', rows[0].pi_model)
    for ident, why in failures[:20]:
        print(f'  FAIL id={ident}: {why}')
    if len(failures) > 20:
        print(f'  ... plus {len(failures) - 20} additional closure failures')
    if not rows:
        print('No usable voltage and LAP observations in the selected database tail.')
        return
    epochs = split_epochs(rows)
    print(f'Continuous segments: {len(epochs)} (split on model/controller/threshold/Pi policy/reset/sequence discontinuity)')
    for i, group in enumerate(epochs, 1):
        info = summary(group)
        print(f'\nSEGMENT {i}: rows={info["fragments"]} ids={info["first_id"]}..{info["last_id"]} '
              f'sequence={info["first_sequence"]}..{info["last_sequence"]} '
              f'accepted={info["accepted_races"]:,} ADC={info["adc_samples"]:,}')
        print(f'  Voltage source:   {info["voltage_source"]}  model={group[0].model}')
        if group[0].threshold_mv is not None:
            print(f'  THRESHOLD: {group[0].threshold_mv:g} mV')
        if group[0].servo:
            moves = sum(bool(r.servo['step_codes']) for r in group)
            q_mode = group[0].servo.get('target_q') is not None
            key = 'error_q' if q_mode else 'error_mv'
            errors = [r.servo[key] for r in group if r.servo[key] is not None]
            print(f'  SERVO: {group[0].servo_mode} writes={moves}')
            if errors:
                rms = math.sqrt(statistics.fmean(e * e for e in errors))
                label = 'Q1' if q_mode else 'HIGH1 mV'
                print(f'  TARGET - {label}: mean={statistics.fmean(errors):+.4f} RMS={rms:.4f}')
        elif group[0].nor12:
            states = [r.nor12['status'] for r in group]
            moves = sum(bool(r.nor12['delta_v']) for r in group)
            print(f'  NOR12 (RAW) servo: mode={group[0].servo_mode} writes={moves} ' + ' '.join(
                f'{s}={states.count(s)}' for s in sorted(set(states))))
            errors = [r.nor12['error_mv'] for r in group if r.nor12['error_mv'] is not None]
            if errors:
                rms = math.sqrt(statistics.fmean(e * e for e in errors))
                print(f'  MID error mV: mean={statistics.fmean(errors):+.4f} RMS={rms:.4f} '
                      f'over {len(errors)} complete windows (may overlap)')
        if 'nor12r' in info:
            r = info['nor12r']
            tested = '' if r['adjusted'] else ' (nonzero correction not exercised)'
            if r['model'] == 'RAW':
                print(f'  Pi RAW: unchanged={r["admitted"]}/{len(group)}; no HIGH1 correction to LAP')
            elif r['model'] in Q_MODELS:
                print(f"  Pi {r['model']} seconds  " + ' '.join(f'{k}={v}' for k, v in r['seconds'].items()))
            elif r['model'] == 'NOR13-B':
                print(f'  Pi NOR13-B: admitted={r["admitted"]}/{len(group)} adjusted={r["adjusted"]}{tested}')
            else:
                print(f'  Pi NOR12R: LIMIT LOW={r["limit_low"]} adjusted={r["adjusted"]}/{len(group)}{tested}')
            if r['admitted']:
                print(f'  Pi LAP minus RAW ns: {r["adjustment_range_ns"][0]:+.6f} .. {r["adjustment_range_ns"][1]:+.6f} '
                      f'LAP ns: {r["lap_range_ns"][0]:.6f} .. {r["lap_range_ns"][1]:.6f} '
                      f'SD={r["between_fragment_sd_ps"]:.2f} ps')
        if group[0].model in ROLLING_H:
            print(f'  {nor_h_label(group[0].model)} maturity:  {info["window_full_rows"]}/{info["fragments"]} full; '
                  'HIGH = applied mean, N_WINDOW = seconds, N_ADC = current ADC count')
        if info['voltage_source'] in VOLTAGE_WINDOWS:
            label = info['voltage_source'].removeprefix('PD_OUT_').removesuffix('_MV')
            print(f'  {label} maturity:  {info["window_full_rows"]}/{info["fragments"]} complete-window rows; '
                  f'window ADC n={info["window_n_range"][0]:,}..{info["window_n_range"][1]:,}')
        if group[0].model in THERMAL_MODELS:
            temperatures = [r.applied_temperature_c for r in group]
            print(f'  Applied synthetic: {min(temperatures):.6f} .. {max(temperatures):.6f} C')
            if group[0].model in RTD_MODELS:
                rtds = [r.applied_rtd_temperature_c for r in group]
                print(f'  Applied RTD:       {min(rtds):.6f} .. {max(rtds):.6f} C')
            if group[0].model == NOR10_MODEL:
                lagged = [r.lagged_temperature_c for r in group]
                weights = [r.warm_weight_permille for r in group]
                print(f'  Lagged synthetic: {min(lagged):.6f} .. {max(lagged):.6f} C')
                print(f'  Warm weight:      {min(weights) / 10:g} .. {max(weights) / 10:g}%')
            print('  Thermal uncertainty is not estimated by the ADC voltage SE below.')
        fit_range = info['model_fit_range_mv']
        if group[0].model == H10T_MODEL:
            temperatures = [r.applied_temperature_c for r in group]
            print(f'  Applied BME PD:   {min(temperatures):.6f} .. {max(temperatures):.6f} C; '
                  f'max age bound {max(r.temperature_age_ms for r in group)} ms')
            fit_note = '  H10T provisional; see live advisory'
        elif fit_range is None:
            print("  Q355: H10-1 quadratic below 355 mV; DELTA tapers 350..355; linear above. See live advisory."
                  if group[0].model == Q355_MODEL else
                  '  Fit range mV:     NOT APPLICABLE; temperature correction'
                  if group[0].model in THERMAL_MODELS else
                  '  Fit range mV:     UNFITTED; zero-correction baseline')
            fit_note = '  outside_model_fit=n/a'
        else:
            print(f'  Fit range mV:     {fit_range[0]:.3f} .. {fit_range[1]:.3f}')
            fit_note = f'  outside_model_fit={info["outside_model_fit"]}/{info["fragments"]}'
        high = info["high_range_mv"]
        print('  HIGH mV:          ' + (f'{high[0]:.6f} .. {high[1]:.6f}' + fit_note if high else '---'))
        print(f'  RAW LAP ns:       {info["raw_range_ns"][0]:.6f} .. {info["raw_range_ns"][1]:.6f}')
        print(f'  ADJUSTMENT ns:    {info["adjustment_range_ns"][0]:+.6f} .. {info["adjustment_range_ns"][1]:+.6f}')
        print(f'  PUBLISHED ns:     {info["published_range_ns"][0]:.6f} .. {info["published_range_ns"][1]:.6f}')
        sd_change = info['between_fragment_sd_change_pct']
        change_text = 'n/a' if sd_change is None else f'{sd_change:+.1f}%'
        raw_corr = info['high_raw_correlation']
        pub_corr = info['high_published_correlation']
        raw_corr_text = 'n/a' if raw_corr is None else f'{raw_corr:+.4f}'
        pub_corr_text = 'n/a' if pub_corr is None else f'{pub_corr:+.4f}'
        print(f'  Between-second SD: raw={info["raw_between_fragment_sd_ps"]:.2f} ps '
              f'published={info["published_between_fragment_sd_ps"]:.2f} ps '
              f'change={change_text}')
        print(f'  Corr(HIGH,raw/published): {raw_corr_text} / {pub_corr_text}')
        if not high:
            continue
        if group[0].model in ROLLING_H:
            print('  Predictor SE not estimated from a single fragment of the trailing window.')
            continue
        print(f'  Median predictor-sample SE: {info["predictor_sample_se_mv_median"]:.4f} mV; '
              f'voltage-derived correction SE: {info["adjustment_predictor_sample_se_ps_median"]:.1f} ps*')
    print('\nMOST RECENT PER-FRAGMENT WITNESSES')
    print(' ID       SEQ    HIGH_mV    RAW_ns    ADJUST_ns   PUB_ns  N_RACE N_ADC N_WINDOW WINDOW  FIT')
    for r in rows[-args.show:] if args.show else []:
        fit_range = MODEL_FIT_RANGES_MV[r.model]
        if r.nor12 or r.servo:
            d = r.nor12 or r.servo
            if r.servo:
                target = f"Q={d['target_q']:g}" if d.get('target_q') is not None else f"{d['target_mv']:g}mV"
                fit_label = f"SERVO {d['action']} {d['reason']}".rstrip() + f" TARGET={target}"
                if d['error_mv'] is not None:
                    fit_label += f" ERR={d['error_mv']:+.3f}mV"
            else:
                fit_label = f"NOR12 {d['status']} {d['reason']}".rstrip()
            if r.nor12 and d['midpoint_mv'] is not None:
                fit_label += f" MID={d['midpoint_mv']:.3f} ERR={d['error_mv']:+.3f}mV"
            if d['next_dac_v'] is not None:
                fit_label += f" dDAC={d['delta_v']:+.6f} NEXT={d['next_dac_v']:.6f}V"
            if d.get('step_in_window'):
                fit_label += " STEP IN WINDOW"
            if r.nor12r is not None:
                fit_label += f' {r.pi_model}'
                if r.pi_model == 'NOR12R':
                    fit_label += f' w={r.nor12r["weight"]:.4f}'
                if r.pi_model in Q_MODELS:
                    fit_label += ' ' + r.nor12r['source']
                    if r.nor12r['source'] != r.nor12r['reason']:
                        fit_label += ' ' + r.nor12r['reason']
                    if r.nor12r['lap_ns'] is not None:
                        fit_label += f' wF={r.nor12r["fall_weight"]:.6f}'
                if r.nor12r['lap_ns'] is None:
                    fit_label += ' NO LAP'
                else:
                    fit_label += f' ADJ={r.nor12r["adjustment_ns"]:+.6f} LAP={r.nor12r["lap_ns"]:.6f}ns'
        elif r.model == H10T_MODEL:
            fit_label = (f'H10T PD={r.applied_temperature_c:.6f}C age<={r.temperature_age_ms}ms '
                         f'seq={r.temperature_sequence} V={r.voltage_term_ns:+.6f}ns T={r.thermal_term_ns:+.6f}ns')
        else:
            fit_label = ("Q" if r.voltage_mv < 355 else "LIN") if r.model == Q355_MODEL else ("UNFIT" if fit_range is None else
                         "IN" if fit_range[0] <= r.voltage_mv <= fit_range[1] else "OUT")
        high = f'{r.voltage_mv:.4f}' if r.voltage_mv is not None else '---'
        print(f'{r.id:8d} {r.sequence:7d} {high:>10} {r.raw_ns:10.4f} '
              f'{r.adjustment_ns:+11.4f} {r.published_ns:10.4f} {r.races:7d} '
              f'{r.adc_n:5d} {r.window_n:8d} '
              f'{"FULL" if r.window_complete else "----" if r.voltage_mv is None else "WARM"}  '
              f'{fit_label}')
    print('\nCLOSURE (checked rows): firmware raw + adjustment = published; N/M2/SD/SE preserved.')
    if any(r.pi_model == 'RAW' for r in rows):
        print(f'  Pi RAW: zero adjustment, unchanged LAP and buckets; '
              f'complete 60-SEC windows verified={(checked_windows or {}).get("RAW", 0)}.')
    for model in Q_MODELS:
        if any(r.pi_model == model for r in rows):
            print(f'  Pi {model} paired windows verified (all and applied-only) '
                  f'{(checked_windows or {}).get(model, 0)}.')
    for model in ('NOR12R', 'NOR13-B'):
        if any(r.pi_model == model for r in rows):
            print(f'  Pi {model}: checked gating and RAW + signed addition = LAP per admitted row; '
                  f'complete 60-SEC weighted windows verified={(checked_windows or {}).get(model, 0)}.')
    if any(r.model in (NOR11_MODEL, *NOR_H_WINDOWS) for r in rows):
        print('  NOR11/NOR-H family raw LAP matched the retained DWT cycle mean projected at each fragment rate.')
    print('* Predictor-sample SE assumes independent ADC samples; overlapping voltage windows are correlated.')
    print('  Between-fragment SD is descriptive. NOR-Hn (n > 1) and historical HIGH5/HIGH60 use overlapping windows.')
    print('  Correction SE uses the local derivative (first-order propagation for NOR4/NOR5).')
    print('  Within-fragment firmware SD describes the original race population.')
    print('  No database records, producer state, or normalization coefficients were modified.')


def main(argv):
    args = arguments(argv)
    required_q = (HIGH1_MODEL if args.require_nor14high1 else Q_MODEL if args.require_nor14qfi
                  else LEGACY_Q_MODEL if args.require_nor14q else None)
    records = []
    failures = []
    older = 0
    no_pd = 0
    try:
        for row_id, campaign, payload in database_rows(args):
            try:
                pi = payload.get('nor12r') or {}
                if args.require_nor12r and pi.get('schema') != NOR12R_SCHEMA:
                    raise ValueError('missing required NOR12R result')
                if args.require_nor13b and pi.get('schema') != NOR13B_SCHEMA:
                    raise ValueError('missing required NOR13-B result')
                if required_q and (pi.get('schema') != Q_SCHEMA or pi.get('model') != required_q):
                    raise ValueError(f'missing required {required_q} result')
                if required_q in PAIRED_MODELS and pi['source'] == 'UNAVAILABLE':
                    # The ordinary historical report also permits OFF seconds.
                    check_qfi_capture(payload['photons'])
                if args.require_raw:
                    race = payload['photons']['race']
                    if (pi.get('schema') != RAW_SCHEMA or race['pulse_ns'] != 500
                            or payload['photons']['stats']['acquisition_id'] != RAW500_ACQUISITION_ID
                            or race['pulse_changes_this_fragment'] != 0):
                        raise ValueError('expected Pi RAW with unchanged 500 ns setting')
                observed = parse_row(row_id, campaign, payload)
            except (ValueError, KeyError, TypeError, ZeroDivisionError) as error:
                failures.append((row_id, str(error)))
            else:
                if observed is None:
                    fw = payload['photons']['voltage_normalization'] or {}
                    if fw.get('model_id') == H10T_MODEL and fw['temperature_status'] == 'NO_FRESH_PD':
                        no_pd += 1
                    else:
                        older += 1
                else:
                    records.append(observed)
    except Exception as error:
        print(f'PHOTONS VOLTAGE WITNESS DATABASE ERROR: {error}', file=sys.stderr)
        return 2

    # Parse newest-first without retaining JSON; report chronologically as before.
    records.reverse()
    failures.reverse()
    if args.require_nor13b and records and not any(r.nor12r['lap_ns'] is not None for r in records):
        failures.append((records[-1].id, 'no admitted NOR13-B LAP'))
    if required_q and records and not any(r.nor12r['lap_ns'] is not None for r in records):
        failures.append((records[-1].id, f'no admitted {required_q} LAP'))
    checked_windows = check_nor12r_windows(records, failures)
    if args.jsonl:
        for r in records:
            print(json.dumps({'kind': 'row', **r.__dict__}, separators=(',', ':')))
        for i, segment in enumerate(split_epochs(records), 1):
            print(json.dumps({'kind': 'segment_summary', 'segment': i, **summary(segment)}, separators=(',', ':')))
        print(json.dumps({'kind': 'summary', 'checked': len(records), 'older': older, 'h10t_no_pd': no_pd,
                          'nor12r_60s_checked': checked_windows['NOR12R'],
                          'nor13b_60s_checked': checked_windows['NOR13-B'],
                          'nor14q_60s_checked': checked_windows[LEGACY_Q_MODEL],
                          'nor14qfi_60s_checked': checked_windows[Q_MODEL],
                          'nor14high1_60s_checked': checked_windows[HIGH1_MODEL],
                          'nor15_60s_checked': checked_windows[NOR15_MODEL],
                          'raw_60s_checked': checked_windows['RAW'],
                          'errors': [{'id': rid, 'reason': reason} for rid, reason in failures]}, separators=(',', ':')))
    else:
        print_report(args, records, older, failures, no_pd, checked_windows)
    return 2 if failures or not records else 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))

