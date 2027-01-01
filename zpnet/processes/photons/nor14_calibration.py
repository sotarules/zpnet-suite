"""Pooled calibration for NOR14-HIGH1 and NOR14-QFI.

The live path reads one immutable snapshot. The persistence owner offers
committed seconds to the learner. Only the calibration worker writes models.
"""
import copy
import json
import logging
import math
import uuid
from collections import deque
from contextlib import nullcontext
from statistics import fmean
from typing import NamedTuple

from zpnet.processes.photons import nor14_alpha, nor14_offsets
from zpnet.shared import nor14_grid
from zpnet.shared.photons_voltage import (
    QFI4_ACQUISITION_ID, NOR11_MODEL, fragment_high1, photons_race_health,
    NOR12_THRESHOLD_MV as THRESHOLD_MV, SERVO_THRESHOLD_MV, pd_low_statistics,
)


SCHEMA = "PI_PHOTONS_NOR14_CAL_V1"
DUAL_SCHEMA = "PI_PHOTONS_NOR14_CAL_V2"
Q_MEAN_SCHEMA = "PI_PHOTONS_NOR14_CAL_V3"
Q_LAST_SCHEMA = "PI_PHOTONS_NOR14_CAL_V4"
Q_SCHEMA = "PI_PHOTONS_NOR14_CAL_V5"
POOLED_SCHEMA = "PI_PHOTONS_NOR14_CAL_V6"
Q_SCHEMAS = (Q_MEAN_SCHEMA, Q_LAST_SCHEMA, Q_SCHEMA, POOLED_SCHEMA)
POOLED = "ALL"
BRACKET_PROFILE = "ClosedQH1"
DEFAULT_PROFILE = "Peninsula1"
LEGACY_PROFILE = "ClosedQH1FI"
POLICY = "WELFORD_MEAN"
FIRST_PAIRED = "FIRST_PAIRED"
SECONDS = 60
DISCOVERY_SECONDS = 10
GRID = 10                    # V1/V2 archival temperature grid
REVERSAL_C = .05
MAX_STEP_C = .25             # do not interpolate rapid thermal jumps
MAX_MISSING = 4              # lookup only, independent of training step limits
MAX_CLAMP_STEPS = 4          # distance outside the learned range on one leg
MIN_SEPARATION_NS = nor14_offsets.MIN_SEPARATION_NS
DIRECTIONS = ("WARM", "COOL")
HIGH1_GRID = 1               # one node per mV


class Axis(NamedTuple):
    scale: int
    reversal: float
    max_step: float
    legs: tuple
    coordinate: str
    fraction: str


TEMPERATURE = Axis(GRID, REVERSAL_C, MAX_STEP_C, DIRECTIONS, "temperature_c", "warm_fraction")
# q is dimensionless. 0.005 is about 0.73 mV of translation at 146 mV swing.
Q = Axis(200, .0025, .0125, ("ASC", "DESC"), "q", "asc_fraction")
HIGH1 = Axis(HIGH1_GRID, .5, 2.5, ("ASC", "DESC"), "high1_mv", "asc_fraction")


def moments():
    return dict(n=0, mean=0., m2=0.)


def add(m, x):
    m["n"] += 1
    d = x - m["mean"]
    m["mean"] += d / m["n"]
    m["m2"] += d * (x - m["mean"])


def merge_moments(a, b):
    """Parallel Welford merge, including the between-population variance."""
    if not a["n"]:
        return b.copy()
    if not b["n"]:
        return a.copy()
    n = a["n"] + b["n"]
    delta = b["mean"] - a["mean"]
    return dict(n=n, mean=a["mean"] + delta * b["n"] / n,
                m2=a["m2"] + b["m2"] + delta**2 * a["n"] * b["n"] / n)


def pool_model(model):
    """Create a successor revision. Never reinterpret a pinned directional model."""
    if model["schema"] != Q_SCHEMA:
        raise ValueError("expected a V5 calibration to pool")
    result = copy.deepcopy(model)
    result.update(schema=POOLED_SCHEMA, revision=model["revision"] + 1,
                  pooled_from_revision=model["revision"])
    for part in (result, result["high1"]):
        asc, desc = (part["curves"][d] for d in Q.legs)
        nodes = {}
        for key in asc.keys() | desc.keys():
            a, b = asc.get(key), desc.get(key)
            node = copy.deepcopy(a or b)
            if a and b:
                node["weight"] = merge_moments(a["weight"], b["weight"])
                # Sequences can restart. The chronology of these two last
                # visits cannot be recovered from the moments alone.
                node.update(last_wf=None, last_sequence=None, last_campaign=None)
            # Directional prediction errors are not errors of the pooled
            # estimator. The preceding immutable revision retains them.
            node.update(error_ps=moments(), mean_error_ps=moments())
            nodes[key] = node
        part["curves"] = {POOLED: nodes}
    return result


def sd(m):
    return math.sqrt(max(0., m["m2"]) / (m["n"] - 1)) if m["n"] > 1 else None


def stats(m):
    return dict(n=m["n"], mean=m["mean"] if m["n"] else None, sd=sd(m))


def weight_stats(m):
    """SE describes the visit mean under the independent-visits assumption."""
    result = stats(m)
    result["se"] = result["sd"] / math.sqrt(m["n"]) if m["n"] > 1 else None
    return result


def current_weight(node):
    """Interpolate the visit means, including untouched V3 and V4 nodes."""
    return node["weight"]["mean"]


def configuration(row):
    """Bind each reference and both curves to one physical capture path."""
    ph, dac = row["photons"], row["laser_dac"]
    acquisition = ph["stats"]["acquisition_id"]
    protocol = nor14_alpha.PROTOCOLS.get(acquisition)
    edge = ph.get("nor14")  # Absent when disabled, preview reports OFF.
    if (not protocol or ph["race"]["pulse_ns"] != protocol[1]
            or (edge is not None and edge["schema"] != protocol[0])
            or ph["voltage_normalization"]["model_id"] != NOR11_MODEL
            or row["nor12r"]["model"] != "RAW" or row["nor12r"]["adjustment_ns"] != 0
            or dac["state"] != "CONFIGURED" or dac["commanded_code"] is None):
        raise ValueError("expected matching NOR14 acquisition, pulse, RAW and configured DAC")
    # SERVO changes the code by design. Its HIGH1 curve belongs to its own
    # drive mode, never to a fixed-code profile that happens to match today.
    servo = dac["mode"] in ("SERVO", "SERVO_Q")
    if servo and dac["readback_input_code"] != dac["commanded_code"]:
        raise ValueError("SERVO DAC readback mismatch")
    settings = dict(acquisition_id=acquisition, edge_schema=protocol[0], pulse_ns=protocol[1],
                    cadence=ph["race"]["applied_laps_per_second"],
                    delay_ns=ph["pd_out"]["high_delay_target_ns"],
                    dac=None if servo else dac["commanded_code"], drive=dac["mode"])
    if dac["mode"] == "SERVO_Q":
        settings["target_q"] = dac["servo_target_q"]
    if "threshold_mv" in dac:
        if dac["threshold_mv"] is None:
            raise ValueError("Missing comparator setting. Use SET_COMPARATOR.")
        settings["threshold_mv"] = dac["threshold_mv"]
    return settings


def threshold_mv(settings):
    # Only pre-command receipts lack the operator's declaration. Preserve
    # the exact fraction computed at the time, including old manual runs.
    legacy = SERVO_THRESHOLD_MV if settings.get("drive") == "SERVO" else THRESHOLD_MV
    return settings.get("threshold_mv", legacy)


def compatible(settings, model):
    saved = model["settings"]
    # Compare the effective thresholds without rewriting archived settings.
    return (dict(settings, threshold_mv=threshold_mv(settings)) ==
            dict(saved, threshold_mv=model["q_settings"]["threshold_mv"]))


def require_rise_capture(row, settings):
    from zpnet.processes.photons.servo import rise_drive_ok
    if (not rise_drive_ok(row["laser_dac"])
            or (settings["pulse_ns"], settings["cadence"], settings["delay_ns"]) != (4000, 1000, 4700)):
        raise ValueError("Expected 341 mV, 4000 ns, 1000 Hz, 4700 ns delay and verified 1.400..1.850 V")


def profile_name(profile):
    return DEFAULT_PROFILE if profile == LEGACY_PROFILE else profile


def profile_key(profile):
    # Keep the original revision chain and all existing campaign pins intact.
    return LEGACY_PROFILE if profile == DEFAULT_PROFILE else profile


def _check_capture(profile, model, *, live=False):
    if not live and profile_name(profile) != DEFAULT_PROFILE:
        return
    # Even a renamed copy of a bracket model must never seed the FI reference.
    s = model["settings"]
    if (model["schema"] not in (Q_SCHEMA, POOLED_SCHEMA)
            or (s.get("acquisition_id"), s.get("edge_schema"), s.get("pulse_ns")) != (
                QFI4_ACQUISITION_ID, nor14_alpha.QFI_SCHEMA, nor14_alpha.QFI_PULSE_NS)):
        raise ValueError(f"{profile} requires QFI4 falling interrupts and a 4000 ns pulse")


def campaign_key(row):
    c = row.get("campaign") or {}
    return [c.get(k) for k in ("campaign", "campaign_id", "started_at")]


def _voltage_settings():
    return dict(step_mv=1 / HIGH1.scale, reversal_mv=HIGH1.reversal, max_step_mv=HIGH1.max_step)


def _q_settings(settings):
    return dict(threshold_mv=threshold_mv(settings), step_q=1 / Q.scale, reversal_q=Q.reversal,
                max_step_q=Q.max_step, window_seconds=SECONDS)


def initial(sensor, row, seed, *, pooled=False):
    if sensor != "q" and not (sensor == "high1" and pooled):
        raise ValueError("HIGH1 requires a pooled calibration")
    legs = (POOLED,) if pooled else Q.legs
    settings = configuration(row)
    model = dict(schema=POOLED_SCHEMA if pooled else Q_SCHEMA, sensor=sensor, q_settings=_q_settings(settings),
                settings=settings, seed=seed, revision=0, reference=None,
                trained_on=[], curves={d: {} for d in legs},
                high1=dict(_voltage_settings(), curves={d: {} for d in legs}))
    if sensor == "high1":
        _edge_offsets(model)
    return model


def _edge_offsets(model):
    # Old evidence integrates a q window. Its moments cannot be inverted
    # to recover the separation of the two edges on each individual shot.
    model.pop("offsets_ns", None)
    model["b_evidence"] = nor14_offsets.empty()
    nor14_offsets.refresh(model, MAX_MISSING)


def to_high1(model):
    """Promote the independently fitted mV grid in a new immutable revision."""
    if model["sensor"] != "q" or model["schema"] not in (Q_SCHEMA, POOLED_SCHEMA):
        raise ValueError("Expected a q calibration with HIGH1 evidence")
    _check_capture(model.get("profile", DEFAULT_PROFILE), model, live=True)
    if any(model["high1"][k] != v for k, v in _voltage_settings().items()):
        raise ValueError("Incompatible HIGH1 grid settings")
    new = pool_model(model) if model["schema"] == Q_SCHEMA else copy.deepcopy(model)
    new.update(sensor="high1", revision=model["revision"] + 1,
               high1_from_revision=model["revision"])
    _edge_offsets(new)
    return new


class Direction:
    """Remember the last confirmed leg through small reversals or holds."""

    def __init__(self, axis=Q):
        self.axis = axis
        self.low = math.inf
        self.high = -math.inf
        self.leg = "STEADY"

    def observe(self, t):
        self.low, self.high = min(self.low, t), max(self.high, t)
        up, down = self.axis.legs
        # Treat an exact half-step as a reversal in either direction.
        if round(t - self.low, 12) >= self.axis.reversal and self.leg != up:
            self.leg, self.high = up, t
        elif round(self.high - t, 12) >= self.axis.reversal and self.leg != down:
            self.leg, self.low = down, t
        return self.leg


def _estimate(curve, coordinate, scale):
    """Use learned means on this leg. Only its outer endpoints can clamp."""
    x = round(coordinate * scale, 10)
    a, b = math.floor(x), math.ceil(x)
    # Four missing marks span five intervals. Never chain estimates.
    while b - a <= MAX_MISSING + 1:
        if str(a) not in curve:
            a -= 1
        elif str(b) not in curve:
            b += 1
        else:
            lo = current_weight(curve[str(a)])
            if a == b:
                return "APPLIED", lo
            hi = current_weight(curve[str(b)])
            source = "APPLIED" if b == a + 1 else "INTERPOLATED"
            return source, lo + (x - a) / (b - a) * (hi - lo)
    # A failed bracket can also be a wide internal hole. Check the actual
    # numeric extremes before holding a weight beyond the trained range.
    if curve and scale in (Q.scale, HIGH1.scale):
        first = min(curve, key=int)
        if 0 < int(first) - x <= MAX_CLAMP_STEPS:
            return "CLAMPED", current_weight(curve[first])
        last = max(curve, key=int)
        if 0 < x - int(last) <= MAX_CLAMP_STEPS:
            return "CLAMPED", current_weight(curve[last])
    return "NO_COVERAGE", None


def interpolate(curve, coordinate, scale=Q.scale):
    return _estimate(curve, coordinate, scale)[1]


class Traversal:
    """A physical visit is a directed crossing between contiguous block means."""

    def __init__(self, axis=Q):
        self.axis = axis
        self.trend = Direction(axis)
        self.previous = None
        self.seen = set()
        self.pending = {}

    def crossings(self, block):
        old, self.previous = self.previous, block
        t = block[0]
        scale = self.axis.scale
        # Match interpolate() on exact node boundaries, including descending
        # crossings such as 0.280 * 200 == 56.00000000000001.
        x = round(t * scale, 10)
        prev = round(old[0] * scale, 10) if old else x
        if round(abs(x - prev), 10) > self.axis.max_step * scale:
            self.__init__(self.axis)
            self.previous, old = block, None
        prior = self.trend.leg
        leg = self.trend.observe(t)
        if old is None or x == prev:
            return
        travel = self.axis.legs[0 if x > prev else 1]
        # Preserve a node crossed during the initial deadband of a new leg.
        # Release it only when the excursion confirms that direction.
        if leg != prior:
            self.seen.clear()
        for key, (d, _, _) in list(self.pending.items()):
            if d != travel and (int(key) - x) * (x - prev) <= 0:
                del self.pending[key]
        lo, hi = sorted((prev, x))
        for i in range(math.ceil(lo), math.floor(hi) + 1):
            if i == prev:
                continue
            f = (i - prev) / (x - prev)
            rise, fall = (a + f * (b - a) for a, b in zip(old[1:], block[1:]))
            self.pending[str(i)] = (travel, rise, fall)
        if travel == leg:
            for key, (d, r, f) in list(self.pending.items()):
                if d == leg:
                    del self.pending[key]
                    if key not in self.seen:
                        self.seen.add(key)
                        yield leg, key, r, f


class PooledTraversal:
    """One visit per passage through a level, independent of travel direction.

    Use exact crossings of contiguous minute means. Also admit a minute
    measured within one tenth of a grid step of its centre, once per
    occupancy. A half-step departure rearms the node; a hold does not.
    """
    def __init__(self, axis):
        self.axis = axis
        self.previous = None
        self.seen = set()

    def candidates(self, block, radius):
        """Bounded crossings plus a near-centre observation on this grid."""
        old, self.previous = self.previous, block
        x = round(block[0] * self.axis.scale, 10)
        prev = round(old[0] * self.axis.scale, 10) if old else x
        visits = {}
        if old and 0 < round(abs(x - prev), 10) <= self.axis.max_step * self.axis.scale:
            lo, hi = sorted((prev, x))
            for k in range(math.ceil(lo), math.floor(hi) + 1):
                if k != prev:
                    fraction = (k - prev) / (x - prev)
                    visits[k] = tuple(a + fraction * (b - a)
                                      for a, b in zip(old[1:], block[1:]))
        nearest = round(x)
        if abs(x - nearest) <= radius and (self.axis != Q or 0 < nearest < Q.scale):
            visits.setdefault(nearest, block[1:])
        return visits

    def crossings(self, block):
        if self.previous:
            prev = round(self.previous[0] * self.axis.scale, 10)
            self.seen = {k for k in self.seen if abs(k - prev) < .5}
        for key, (rise, fall) in self.candidates(block, .1).items():
            if key not in self.seen:
                self.seen.add(key)
                yield POOLED, str(key), rise, fall


def _weight(target, rise, fall):
    if abs(fall - rise) >= MIN_SEPARATION_NS:
        wf = (target - rise) / (fall - rise)
        if 0 <= wf <= 1:
            return wf


def _fit(part, traversal, block, campaign, sequence, target):
    """Score the prior mean before admitting this visit to either statistic."""
    changed, rejected = False, 0
    for leg, key, r, f in traversal.crossings(block):
        wf = _weight(target, r, f)
        if wf is None:
            rejected += 1
            continue
        # The first precision visit replaces the estimate. It never inherits
        # a pseudo-visit, residual, or variance from the short-block fit.
        part.get("provisional", {}).pop(key, None)
        node = part["curves"][leg].setdefault(key, dict(weight=moments(), error_ps=moments()))
        w = node["weight"]
        if w["n"]:
            residual = 1000 * (r + current_weight(node) * (f - r) - target)
            add(node["error_ps"], residual)
            # V4 historical residuals evaluated the latest visit. Keep a
            # separate series so that mean-policy diagnostics start clean.
            add(node.setdefault("mean_error_ps", moments()), residual)
        add(w, wf)
        node.update(last_wf=wf, last_sequence=sequence, last_campaign=campaign[0])
        changed = True
    return changed, rejected


def learn(model, traversal, block, campaign, sequence, voltage=None):
    """Both axes use the same stationary reference and commit as one revision."""
    reference = model["reference"]
    changed, rejected = False, 0
    if reference is None:
        if model["sensor"] == "high1":
            if not voltage:
                return False, 0
            _, r, f = voltage[1]
            q = block[0] if block is not None else None
        else:
            if block is None:
                return False, 0
            q, r, f = block
        if abs(r - f) < MIN_SEPARATION_NS:
            return False, 1
        # FIRST_PAIRED and legacy untargeted profiles anchor both curves to
        # the same held minute. The published rise has no role in this seed.
        target = model["target_ns"] if "target_ns" in model else r + model["seed"] * (f - r)
        if model.get("reference_policy") == FIRST_PAIRED:
            model["target_ns"] = target
        reference = model["reference"] = dict(q=q, sequence=sequence,
            rise_ns=r, fall_ns=f, lap_ns=target)
        if voltage:
            reference["high1_mv"] = voltage[1][0]
        changed = True
    if block is not None:
        fitted, rejected = _fit(model, traversal, block, campaign, sequence,
                                reference["lap_ns"])
        changed |= fitted
    if voltage:
        fitted, skipped = _fit(model["high1"], *voltage, campaign, sequence,
                               reference["lap_ns"])
        changed |= fitted
        rejected += skipped
    if changed:
        # Only a new committed revision changes schema. Pinned V3 stays intact.
        if model["schema"] != POOLED_SCHEMA:
            model["schema"] = Q_SCHEMA
        if campaign not in model["trained_on"]:
            model["trained_on"].append(campaign)
        model["revision"] += 1
    return changed, rejected


def score_residuals(model, samples):
    """Keep errors for the predictions actually made on this AUTO session."""
    target = model["reference"]["lap_ns"]
    for q, _, _, _, _, predicted, mv, high in samples:
        if model.get("sensor") == "high1" and high is not None:
            cells = model.setdefault("high1_residual_ps", {})
            add(cells.setdefault(str(round(mv * HIGH1.scale)), moments()), 1000 * (high - target))
        if q is None or predicted is None:
            continue
        k = min(Q.scale - 1, max(1, round(q * Q.scale)))
        cells = model.setdefault("q_residual_ps", {})
        add(cells.setdefault(str(k), moments()), 1000 * (predicted - target))


class Continuous:
    """Each released second contributes once per axis. Persist in existing batches."""

    def observe(self, model, here, batch):
        changed = False
        target = model["reference"]["lap_ns"]
        for sequence, row in enumerate(batch, here[1] - len(batch) + 1):
            q, rise, fall, _, _, _, high, _ = row
            for axis, part, value in ((Q, model, q), (HIGH1, model["high1"], high)):
                if value is None:
                    continue
                if (axis == HIGH1 and model.get("sensor") == "high1"
                        and abs(fall - rise) < MIN_SEPARATION_NS):
                    # At crossover b learns the residual instead of driving wF to a rail.
                    continue
                k = round(value * axis.scale)
                if axis == Q:
                    k = min(axis.scale - 1, max(1, k))
                changed |= nor14_grid.observe(part, str(k), model["seed"], target, rise, fall, sequence)
        return changed


class Discovery:
    """Seed empty cells from released sub-blocks. No writes to precision moments."""

    def __init__(self):
        self.last = None

    def observe(self, model, here, batch):
        segment, end = here
        if self.last != (segment, end - len(batch)):
            # Discovery admits the nearest cell, including the first one
            # on a sweep. Precision still requires a crossing or 0.1 step.
            self.axes = {axis: PooledTraversal(axis) for axis in (Q, HIGH1)}
        self.last = here
        target = model["reference"]["lap_ns"]
        changed = False
        for start in range(0, len(batch), DISCOVERY_SECONDS):
            stop = start + DISCOVERY_SECONDS
            q, r, f, _, _, _, high, _ = zip(*batch[start:stop])
            edges = fmean(r), fmean(f)
            for part, axis, values in ((model, Q, q), (model["high1"], HIGH1, high)):
                if None in values:
                    self.axes[axis] = PooledTraversal(axis)
                    continue
                block = (fmean(values), *edges)
                for k, (rise, fall) in self.axes[axis].candidates(block, .5).items():
                    key = str(k)
                    if key in part["curves"][POOLED] or key in part.get("provisional", {}):
                        continue
                    wf = _weight(target, rise, fall)
                    if wf is not None:
                        part.setdefault("provisional", {})[key] = dict(
                            current_wf=wf, last_sequence=end - len(batch) + stop)
                        changed = True
        return changed


def _describe(axis, curves):
    return {d: [{axis.coordinate: int(k) / axis.scale, "current_wf": current_weight(v),
                 "weight": weight_stats(v["weight"]), "last_wf": v.get("last_wf"),
                 "mean_error_ps": stats(v.get("mean_error_ps", moments())),
                 "prior_error_ps": stats(v["error_ps"]), "last_campaign": v["last_campaign"],
                 "last_sequence": v["last_sequence"]}
                for k, v in sorted(curve.items(), key=lambda p: int(p[0]))]
            for d, curve in curves.items()}


def describe(model):
    axis = Q if model["schema"] in Q_SCHEMAS else TEMPERATURE
    result = dict(model, curves=_describe(axis, model["curves"]))
    for key in ("q_residual_ps", "high1_residual_ps"):
        if key in model:
            result[key] = {k: stats(m) for k, m in model[key].items()}
    if "b_evidence" in result:
        result["offset_seconds"] = result.pop("b_evidence")["seconds"]
    if "high1" in model:
        h = model["high1"]
        result["high1"] = dict(h, curves=_describe(HIGH1, h["curves"]))
    for part, grid in ((result, axis), (result.get("high1", {}), HIGH1)):
        if "provisional" in part:
            part["provisional"] = [{grid.coordinate: int(k) / grid.scale, **v}
                                   for k, v in sorted(part["provisional"].items(), key=lambda p: int(p[0]))]
    return result


# Append-only snapshots. Startup owns DDL, independently of the RAW writer.
DDL = """CREATE TABLE IF NOT EXISTS photons_nor14_calibration (
    profile text NOT NULL, revision bigint NOT NULL CHECK (revision > 0),
    recorded_at timestamptz NOT NULL DEFAULT CURRENT_TIMESTAMP,
    session_id text NOT NULL, campaign_id bigint NOT NULL, source_detail_id bigint NOT NULL,
    model jsonb NOT NULL, PRIMARY KEY (profile, revision))"""
AUDIT = """CREATE TABLE IF NOT EXISTS photons_nor14_runs (
    session_id text PRIMARY KEY, profile text NOT NULL, mode text NOT NULL,
    campaign_id bigint NOT NULL, started_at timestamptz NOT NULL DEFAULT CURRENT_TIMESTAMP,
    report jsonb NOT NULL)"""


class Store:
    def __init__(self, database):
        self.database = database

    @staticmethod
    def selection(conn):
        return conn.execute("SELECT settings FROM photons_nor14_selection WHERE id=1").fetchone()[0]

    def load(self, profile=None, revision=None, create=False, *, report_seed=None):
        selected = profile is None
        with self.database() as conn:
            if selected:
                profile = self.selection(conn)["profile"]
            key = profile_key(profile)
            if create:
                conn.execute(DDL)
                conn.execute(AUDIT)
            if revision is None:
                row = conn.execute("""SELECT model FROM photons_nor14_calibration
                    WHERE profile=%s ORDER BY revision DESC LIMIT 1""", (key,)).fetchone()
            else:
                row = conn.execute("""SELECT model FROM photons_nor14_calibration
                    WHERE profile=%s AND revision=%s""", (key, revision)).fetchone()
            if (row is None and report_seed is not None and revision is None and profile != BRACKET_PROFILE
                    and (selected or profile_name(profile) in self.selection(conn)["sites"])):
                # A registered profile may still be waiting for its first held minute.
                return dict(profile=profile_name(profile), schema=POOLED_SCHEMA, revision=0, sensor="high1",
                            seed=report_seed, reference=None, curves={POOLED: {}}, high1=dict(curves={POOLED: {}}))
        if row is None:
            if create:
                return None
            raise ValueError("unknown profile or revision")
        model = row[0]
        _check_capture(profile, model)
        if model["schema"] in Q_SCHEMAS:
            sensors = ("q", "high1") if model["schema"] == POOLED_SCHEMA else ("q",)
            if (model["sensor"] not in sensors or "high1" not in model
                    or model.get("q_settings") != _q_settings(model["settings"])):
                raise ValueError("incompatible q threshold or grid settings")
        elif (model["sensor"] not in ("pd", "rtd") or
              model["schema"] != (DUAL_SCHEMA if "high1" in model else SCHEMA)):
            raise ValueError("incompatible calibration schema")
        if model["schema"] == POOLED_SCHEMA and any(set(part["curves"]) != {POOLED}
                                                       for part in (model, model["high1"])):
            raise ValueError("incompatible pooled calibration curves")
        if "high1" in model and any(model["high1"][k] != v for k, v in _voltage_settings().items()):
            raise ValueError("incompatible HIGH1 grid settings")
        return dict(model, profile=profile) if selected else model

    def report(self, token):
        with self.database() as conn:
            row = conn.execute("SELECT report FROM photons_nor14_runs WHERE session_id=%s",
                               (token,)).fetchone()
        if row is None:
            raise ValueError("unknown learning or validation session")
        return row[0]

    def record(self, run, model, report, detail=None, changed=False, *, conn=None):
        if run.profile == BRACKET_PROFILE:
            raise ValueError(f"{BRACKET_PROFILE} is read-only")
        _check_capture(run.profile, model)
        # A stale concurrent writer conflicts on the immutable next revision.
        with (self.database() if conn is None else nullcontext(conn)) as conn:
            if changed:
                conn.execute("""INSERT INTO photons_nor14_calibration
                    (profile, revision, session_id, campaign_id, source_detail_id, model)
                    VALUES (%s,%s,%s,%s,%s,%s)""",
                    (profile_key(run.profile), model["revision"], run.token, run.campaign[1], detail,
                     json.dumps(model, allow_nan=False)))
            conn.execute("""INSERT INTO photons_nor14_runs
                (session_id,profile,mode,campaign_id,report) VALUES (%s,%s,%s,%s,%s)
                ON CONFLICT (session_id) DO UPDATE SET report=EXCLUDED.report""",
                (run.token, profile_key(run.profile), run.mode, run.campaign[1], json.dumps(report, allow_nan=False)))


def epoch(row):
    stats = row["photons"]["stats"]
    dac = row["laser_dac"]
    generation = (row["photons"].get("recovery") or {}).get("generation")
    # A target change cuts training and lookup history. Ordinary corrections
    # must not restart the parked dwell clock every second.
    if dac["mode"] == "SERVO_Q":
        identity = (stats["reset_count"], "SERVO_Q", generation, dac["servo_target_q"])
    elif dac["mode"] == "SERVO":
        identity = (stats["reset_count"], "SERVO", generation, dac["servo_target_mv"])
    else:
        identity = (stats["reset_count"], dac["write_count"], generation)
    return identity + (dac["threshold_mv"],) if "threshold_mv" in dac else identity


def _local_estimate(curve, provisional, x):
    """Only immediate neighbours may use a rough weight, never a wider bridge or clamp."""
    a, b = math.floor(x), math.ceil(x)
    if a != b:
        def at(k):
            key = str(k)
            if key in curve:
                return current_weight(curve[key])
            if key in provisional:
                return provisional[key]["current_wf"]

        lo, hi = at(a), at(b)
        if lo is not None and hi is not None:
            return lo + (x - a) * (hi - lo)
    nearest = provisional.get(str(round(x)))
    if nearest:
        return nearest["current_wf"]


class Lookup:
    """Causal lookup and direction state private to one predictor."""

    def __init__(self, axis):
        self.axis = axis
        self.values = deque(maxlen=SECONDS)
        self.trend = Direction(axis)
        self.mix = None

    def checkpoint(self):
        """The input window alone cannot recover a held leg or a partial reversal."""
        image = dict(values=list(self.values))
        if len(self.values) == SECONDS:
            # Only a full window has observed finite extrema.
            image.update(low=self.trend.low, high=self.trend.high,
                         leg=self.trend.leg, mix=self.mix)
        return image

    def restore(self, image):
        self.values = deque(image["values"], maxlen=SECONDS)
        self.trend = Direction(self.axis)
        self.mix = None
        if len(self.values) == SECONDS:
            self.trend.low, self.trend.high = image["low"], image["high"]
            self.trend.leg, self.mix = image["leg"], image["mix"]

    def select(self, model, c, value):
        if POOLED in model["curves"]:
            c[self.axis.coordinate] = value
            c["direction"] = POOLED  # compatibility witness, not a selector
            curve = model["curves"][POOLED]
            status, weight = _estimate(curve, value, self.axis.scale)
            if status == "APPLIED":
                node = curve[str(round(value * self.axis.scale))]
                spread = weight_stats(node["weight"])
                c.update(weight_sd=spread["sd"], weight_se=spread["se"])
            elif model.get("provisional"):
                rough = _local_estimate(curve, model["provisional"], round(value * self.axis.scale, 10))
                if rough is not None:
                    return "PROVISIONAL", rough
            return status, weight
        self.values.append(value)
        up, down = self.axis.legs
        # Index the current second. Only the direction uses a trailing mean.
        t = c[self.axis.coordinate] = value
        if len(self.values) < SECONDS:
            return "WARMUP", None
        leg = c["direction"] = self.trend.observe(fmean(self.values))
        if leg == "STEADY":
            return "NO_DIRECTION", None
        curves = model["curves"]
        target = float(leg == up)
        # Crossfade over a minute after reversal. Hold the last direction in
        # the deadband. Each contributing branch must cover the reading.
        if self.mix is None:
            self.mix = target
        if abs(target - self.mix) <= 1 / SECONDS + 1e-12:
            self.mix = target
        else:
            self.mix += math.copysign(1 / SECONDS, target - self.mix)
        c[self.axis.fraction] = self.mix
        status, w = "APPLIED", 0.
        for d, share in ((up, self.mix), (down, 1 - self.mix)):
            if share > 0:
                source, value = _estimate(curves[d], t, self.axis.scale)
                if value is None:
                    return "NO_COVERAGE", None
                if source == "CLAMPED" or (source == "INTERPOLATED" and status == "APPLIED"):
                    status = source
                w += share * value
        if status == "APPLIED":
            node = curves[leg][str(round(t * self.axis.scale))]
            weight = weight_stats(node["weight"])
            c.update(weight_sd=weight["sd"], weight_se=weight["se"])
        return status, w


def _counts(model):
    nodes = [n for curve in model["curves"].values() for n in curve.values()]
    return dict(nodes=len(nodes), provisional_nodes=len(model.get("provisional", {})),
                visits=sum(n["weight"]["n"] for n in nodes))


def _high1(ph):
    pd = ph["pd_out"]
    if pd.get("busy_edges"):
        return None
    try:
        mv = fragment_high1(ph["voltage_normalization"], pd)
    except (KeyError, TypeError, ValueError, OverflowError):
        # Missing HIGH1 withholds both predictors while RAW continues.
        return None
    return mv if mv is not None and 0 < mv < 3300 else None


def _low1(pd):
    try:
        low = pd_low_statistics(pd)
        if low and low["count"]:
            mv = float(pd["low1_mv"])
            if 0 < mv < 3300:
                return mv
    except (KeyError, TypeError, ValueError, OverflowError):
        # Missing LOW1 only withholds q. The HIGH1 comparison is independent.
        return None


def threshold_fraction(high_mv, low_mv, threshold_mv=THRESHOLD_MV):
    """Fraction of this fragment's measured swing below the comparator."""
    if low_mv < threshold_mv < high_mv:
        return (threshold_mv - low_mv) / (high_mv - low_mv)


class Comparison:
    """Same returns and same anchors for all four estimates."""

    def __init__(self):
        self.errors = {k: moments() for k in ("q_ps", "high1_ps", "fixed_ps", "raw_ps")}
        self.time = moments()
        self.cross = dict.fromkeys(self.errors, 0.)
        self.first = self.last = None

    def score(self, ref, q_lap, high1, fixed, raw, sequence):
        # Use elapsed instrument seconds. Missing matches leave gaps in time.
        if self.first is None:
            self.first = sequence
        self.last = sequence
        t = (sequence - self.first) / 3600
        dt = t - self.time["mean"]
        add(self.time, t)
        for name, lap in (("q_ps", q_lap), ("high1_ps", high1),
                          ("fixed_ps", fixed), ("raw_ps", raw)):
            anchor = ref["raw_ns"] if name == "raw_ps" else ref["lap_ns"]
            error = 1000 * (lap - anchor)
            add(self.errors[name], error)
            self.cross[name] += dt * (error - self.errors[name]["mean"])

    def summary(self):
        span = (self.last - self.first) / 3600 if self.first is not None else None
        result = dict(n=self.time["n"], span_h=span)
        for key, errors in self.errors.items():
            slope = self.cross[key] / self.time["m2"] if self.time["m2"] > 0 else None
            result[key] = dict(stats(errors), slope_ps_hr=slope)
        return result


class Run:
    def __init__(self, mode, profile, model, row):
        _check_capture(profile, model, live=mode == "AUTO" or "nor14_pin" in (row.get("campaign") or {}))
        self.mode, self.profile = mode, profile
        self.campaign, self.epoch = campaign_key(row), epoch(row)
        pin = (row.get("campaign") or {}).get("nor14_pin") or {}
        pinned = mode == "FROZEN" and pin.get("lookup") == nor14_grid.POLICY
        self.continuous = model["schema"] == POOLED_SCHEMA and (
            mode == "AUTO" or pinned or model["sensor"] == "high1")
        self.endpoint_medians = pin.get("endpoint_medians", {})
        # While awaiting activation, retain only this session's released
        # moments. The archive scan excludes this session in its entirety.
        self.offset_shadow = nor14_offsets.empty()
        self.discovery = None
        if mode == "AUTO":
            # One AUTO session can span multiple campaign boundaries.
            # Each release retains its own source detail in the archive.
            self.campaign = [None, 0, None]
            if model["schema"] == POOLED_SCHEMA:
                self.discovery = Continuous()
        # FROZEN reads the entire pinned revision through the same q and HIGH1
        # lookups as AUTO. Only AUTO runs discovery on the live stream.
        self.token = uuid.uuid4().hex
        self.last = self.latest = self.error = None
        self.reset_live()
        self.traversal_type = PooledTraversal if model["schema"] == POOLED_SCHEMA else Traversal
        self.traversal = self.traversal_type(Q)
        self.voltage_traversal = self.traversal_type(HIGH1)
        self.voltage_coverage = {}
        self.q_coverage = {}
        self.common = Comparison()
        self.common_seconds = Comparison()
        self.block = []
        self.committed_seq = None
        self.scores = {k: moments() for k in ("alpha_ps", "fixed_ps", "raw_ps")}
        self.coverage = {}
        report = dict(session=self.token, mode=mode, profile=profile,
                      seed=model["seed"], policy=POLICY,
                      campaign=self.campaign, revision=model["revision"], sensor=model["sensor"],
                      initial_revision=model["revision"], blocks=0, rejected=0,
                      scored=0, bias_ps=None, sd_ps=None)
        report.update(comparison=self.common.summary(), high1_blocks=0, q_blocks=0,
                      comparison_seconds=self.common_seconds.summary())
        self.snapshot = model, report

    def reset_live(self):
        self.primary = Lookup(Q)
        self.voltage = Lookup(HIGH1)
        self.segment = getattr(self, "segment", 0) + 1

    def predict(self, lookup, part, item, value):
        if not self.continuous:
            return lookup.select(part, item, value)
        item[lookup.axis.coordinate] = value
        item["direction"] = POOLED
        x = round(value * lookup.axis.scale, 10)
        surface = nor14_grid.Surface.stored(part, item["seed"])
        center = (surface.center() if self.mode == "AUTO"
                  else self.endpoint_medians.get(lookup.axis.coordinate))
        if center is not None:
            item["endpoint_median"] = center
        w, source, grade = surface.at(x, endpoint_median=center)
        item["quality"] = grade
        if "offsets_ns" in part:
            item["b_ns"] = nor14_offsets.lookup(part, x)
        if source == "APPLIED":
            spread = weight_stats(part["curves"][POOLED][str(round(x))]["weight"])
            item.update(weight_sd=spread["sd"], weight_se=spread["se"])
        item["application"] = "APPLIED"
        return source, w

    def decorate(self, row, *, rise341=False):
        model, report = self.snapshot
        p = row["nor14_alpha"]
        c = {k: report[k] for k in ("mode", "profile", "session", "revision",
                                   "scored", "blocks", "bias_ps", "sd_ps")}
        pooled = model["schema"] == POOLED_SCHEMA
        c.update(schema=POOLED_SCHEMA if pooled else Q_SCHEMA, source_schema=model["schema"],
                 sensor=model["sensor"], direction=POOLED if pooled else "STEADY",
                 q=None, threshold_mv=model["q_settings"]["threshold_mv"], low1_mv=None,
                 weight_sd=None, weight_se=None,
                 segment=self.segment, fall_weight=None, lap_ns=None, policy=POLICY,
                 status="FAULT", fixed_ns=p["lap_ns"], seed=model["seed"], **_counts(model))
        # Record the target of this revision independently of the live DAC.
        if model["settings"].get("drive") == "SERVO_Q":
            c["target_q"] = model["settings"]["target_q"]
        c["comparison"] = report["comparison"]
        c["matched_seconds"] = report["comparison_seconds"]["n"]
        h = c["high1"] = dict(status="FAULT", raw_mv=None, high1_mv=None, direction=POOLED if pooled else "STEADY",
                              fall_weight=None, lap_ns=None, weight_sd=None, weight_se=None,
                              **_counts(model["high1"]))
        # The root decision owns the published LAP. Keep the other estimate
        # separate so an unavailable LOW1 cannot admit or veto a HIGH1 row.
        use_high = model["sensor"] == "high1"
        q_item = c
        if use_high:
            q_item = c["q_prediction"] = dict(
                status="FAULT", seed=model["seed"], q=None, direction=POOLED,
                fall_weight=None, lap_ns=None, weight_sd=None, weight_se=None, **_counts(model))
            c.update(high1_mv=None, delta_ns=None, crossover=None, **_counts(model["high1"]))
        if self.continuous:
            q_item.update(lookup=nor14_grid.POLICY)
            h.update(lookup=nor14_grid.POLICY, seed=model["seed"])
            c.update(lookup=nor14_grid.POLICY)
        row["nor14_calibration"] = c
        # A failed persistence worker pauses updates. The last committed
        # snapshot remains available for prediction.
        settings = configuration(row)
        if rise341:
            # No trained curve is used. Keep all non-drive acquisition constraints.
            require_rise_capture(row, settings)
            def capture(s):
                return {k: v for k, v in s.items() if k not in ("drive", "dac", "target_q")}
            if c["threshold_mv"] != 341 or capture(settings) != capture(model["settings"]):
                raise ValueError("Expected matching 341 mV RISE_ONLY capture")
        elif settings.get("threshold_mv") == 341 and settings["drive"] == "SERVO_Q":
            # This runs for both the published lookup and the independent
            # learner behind a frozen campaign or a rise-only observation.
            require_rise_capture(row, settings)
            if model.get("core_algorithm") != row["photons"]["core"].get("algorithm"):
                raise ValueError("DRACONIAN algorithm differs from the 341 mV calibration")
        if epoch(row) != self.epoch or (not rise341 and not compatible(settings, model)):
            raise ValueError("acquisition, reset or drive changed")
        # The rise-only pass reads the signal. Only the prediction pass
        # advances AUTO's sequence, once per fragment, even outside campaigns.
        if not rise341:
            pair = row["sequence"], row["photons"]["stats"]["update_count"]
            if self.last and pair != (self.last[0] + 1, self.last[1] + 1):
                self.reset_live()
            self.last = pair
        ph = row["photons"]
        race = ph["race"]
        health = photons_race_health(dict(n=race["flight_ns"]["n"],
            missed=race["missed_this_fragment"], spurious=race.get("spurious_this_fragment"),
            excluded=ph["science"]["excluded"]["count_this_fragment"]), race)
        pair_loss = p["status"] != "OK" or p["n"] < .99 * p["input"]
        if pair_loss or health != "NOMINAL":
            c["status"] = "PAIRS" if pair_loss else "HEALTH"
            h["status"] = q_item["status"] = c["status"]
            self.reset_live()
            return
        c["segment"] = self.segment
        mv = h["raw_mv"] = _high1(ph)
        low = c["low1_mv"] = _low1(ph["pd_out"])
        if use_high:
            delta = c["delta_ns"] = p["fall_ns"] - p["rise_ns"]
            c["crossover"] = abs(delta) < MIN_SEPARATION_NS
        if rise341:
            # Publish the paired rise directly. Keep optical readings diagnostic.
            if None not in (mv, low):
                c["q"] = threshold_fraction(mv, low, 341)
            h.update(status="ADC" if mv is None else "RISE_ONLY", high1_mv=mv)
            if use_high:
                c["high1_mv"] = mv
                q_item.update(status="RISE_ONLY", q=c["q"])
            c.update(status="RISE_ONLY", fall_weight=0., lap_ns=p["rise_ns"], b_ns=0.)
            return
        if mv is None:
            self.voltage = Lookup(HIGH1)
            h["status"] = "ADC"
        else:
            h["status"], w = self.predict(self.voltage, model["high1"], h, mv)
            if w is not None:
                if use_high:
                    h["b_ns"] *= nor14_offsets.edge_factor(delta)
                edge = nor14_alpha.preview(ph, w)
                h.update(fall_weight=w, lap_ns=edge["lap_ns"] + h.get("b_ns", 0.))
                if use_high:
                    row["nor14_alpha"] = edge
        if use_high:
            c.update(h)

        if mv is None or low is None:
            q_item["status"] = "ADC"
        elif (q := threshold_fraction(mv, low, c["threshold_mv"])) is None:
            q_item["status"] = "THRESHOLD"
        else:
            c["q"] = q
            q_item["status"], w = self.predict(self.primary, model, q_item, q)
            if w is not None:
                edge = nor14_alpha.preview(ph, w)
                q_item.update(fall_weight=w, lap_ns=edge["lap_ns"] + q_item.get("b_ns", 0.))
                if not use_high:
                    row["nor14_alpha"] = edge
            return
        self.primary = Lookup(Q)

    def note_coverage(self, c):
        """Count each predictor independently, without labelling motion as drift."""
        self.coverage[c["status"]] = self.coverage.get(c["status"], 0) + 1
        status = c.get("q_prediction", c)["status"]
        self.q_coverage[status] = self.q_coverage.get(status, 0) + 1
        status = c["high1"]["status"]
        self.voltage_coverage[status] = self.voltage_coverage.get(status, 0) + 1

    def collect(self, row, prediction=None):
        """Retain one aligned block from committed fragments only."""
        c, p = row["nor14_calibration"], row["nor14_alpha"]
        if prediction is None:
            prediction = c
        raw = row["nor12r"]["raw_ns"]
        mv = c["high1"]["high1_mv"]
        self.note_coverage(prediction)
        here = (prediction["segment"], row["sequence"])
        if self.committed_seq != (here[0], here[1] - 1):
            self.block.clear()
        if raw is None or mv is None:
            self.block.clear()
            self.committed_seq = None
            return
        self.committed_seq = here
        self.block.append((c["q"], p["rise_ns"], p["fall_ns"], raw,
                           prediction.get("fixed_ns", c["fixed_ns"]),
                           prediction.get("q_prediction", prediction)["lap_ns"],
                           mv, prediction["high1"]["lap_ns"]))
        if len(self.block) == SECONDS:
            batch, self.block = self.block, []
            return here, batch, self._coverage()

    def _release(self, model, here, samples):
        # Score the actual live LAP (including b) once at release. Use the
        # existing offset commits so metrics never trigger a new revision.
        if "b_evidence" in model:
            score_residuals(model, samples)
        changed = self.discovery.observe(model, here, samples)
        if "b_evidence" in model:
            nor14_offsets.accumulate(model["b_evidence"], model, samples, Q.scale)
            nor14_offsets.refresh(model, MAX_MISSING)
            return True
        # Publish a complete immutable snapshot for asynchronous previews.
        shadow = copy.deepcopy(self.offset_shadow)
        nor14_offsets.accumulate(shadow, model, samples, Q.scale)
        self.offset_shadow = shadow
        return changed

    def discover(self, store, here, batch, detail):
        """Same serial writer as process(). No precision blocks or scores advance."""
        if self.error:
            return
        try:
            current, old = self.snapshot
            model = copy.deepcopy(current)
            if self._release(model, here, batch):
                model["revision"] += 1
                report = dict(old, revision=model["revision"], discovery_sequence=here[1],
                              discovery_detail_id=detail)
                store.record(self, model, report, detail, True)
                self.snapshot = model, report
        except Exception as exc:
            self.error = str(exc)
            logging.exception("[photons/nor14] calibration paused during discovery")

    def process(self, store, here, batch, coverage, detail):
        """Single writer. Expose a new model only after PostgreSQL commit."""
        if self.error:
            return
        try:
            current, old = self.snapshot
            model = copy.deepcopy(current)
            report = dict(old, blocks=old["blocks"] + 1, through_sequence=here[1],
                          source_detail_id=detail, seconds=coverage)
            q, r, f, raw, fixed, q_lap, mv, high1 = zip(*batch)
            applied = high1 if model["sensor"] == "high1" else q_lap
            report["high1_blocks"] += 1
            if None not in q:
                report["q_blocks"] += 1
            ref = current["reference"]
            if self.mode != "FROZEN" and ref and None not in applied:
                for name, values, anchor in (("alpha_ps", applied, ref["lap_ns"]),
                                             ("fixed_ps", fixed, ref["lap_ns"]),
                                             ("raw_ps", raw, ref["raw_ns"])):
                    add(self.scores[name], 1000 * (fmean(values) - anchor))
            if self.mode != "FROZEN" and ref:
                # Isolated holes can leave many matched seconds but no
                # complete minute. Keep the two populations explicit.
                for i, (a, h, b, x) in enumerate(zip(q_lap, high1, fixed, raw)):
                    if a is not None and h is not None:
                        self.common_seconds.score(ref, a, h, b, x, here[1] - SECONDS + 1 + i)
                if None not in q_lap and None not in high1:
                    self.common.score(ref, fmean(q_lap), fmean(high1), fmean(fixed), fmean(raw), here[1])
                report.update(comparison=self.common.summary(),
                              comparison_seconds=self.common_seconds.summary())
            changed = False
            if self.mode in ("AUTO", "LEARN"):
                gap = (old.get("through_sequence") != here[1] - SECONDS or
                       old.get("segment") != here[0])
                if gap or None in q:
                    self.traversal = self.traversal_type(Q)
                if gap:
                    self.voltage_traversal = self.traversal_type(HIGH1)
                rise, fall = fmean(r), fmean(f)
                # Mean of per-second ratios, never a ratio of rolling means.
                block = (fmean(q), rise, fall) if None not in q else None
                voltage = self.voltage_traversal, (fmean(mv), rise, fall)
                changed, rejected = learn(model, self.traversal, block, self.campaign, here[1], voltage)
                if changed and not ref:
                    model["reference"]["raw_ns"] = fmean(raw)
                report["rejected"] += rejected
                if self.discovery and model["reference"]:
                    # A fresh profile needs a full, held reference first. On
                    # that first release replay all six short blocks. Later
                    # only the last one shares the minute's atomic commit.
                    samples = batch[-DISCOVERY_SECONDS:] if ref else batch
                    if self._release(model, here, samples):
                        if not changed:
                            model["revision"] += 1
                        changed = True
                        report.update(discovery_sequence=here[1], discovery_detail_id=detail)
            scores = {k: stats(m) for k, m in self.scores.items()}
            a = scores["alpha_ps"]
            report.update(revision=model["revision"], segment=here[0], scores=scores,
                          scored=a["n"], bias_ps=a["mean"], sd_ps=a["sd"])
            store.record(self, model, report, detail, changed)
            self.snapshot = model, report
        except Exception as exc:
            self.error = str(exc)
            logging.exception("[photons/nor14] calibration paused after storage or fitting failure")

    def _coverage(self):
        coverage = dict(self.coverage, high1=self.voltage_coverage.copy())
        if self.snapshot[0]["sensor"] == "high1":
            coverage["q"] = self.q_coverage.copy()
        return coverage

    def info(self):
        model, report = self.snapshot
        return dict(report, error=self.error, latest=self.latest, model=describe(model),
                    received_seconds=self._coverage())
