"""Stationary, directional NOR14-alpha calibration. No authority over RAW.

The live path reads one immutable snapshot. The persistence owner offers
committed seconds to the learner. Only the calibration worker writes models.
"""
import copy
import json
import logging
import math
import re
import threading
import uuid
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from statistics import fmean
from typing import NamedTuple

from zpnet.processes.photons import nor14_alpha
from zpnet.shared.photons_voltage import (
    RAW500_ACQUISITION_ID, NOR11_MODEL, fragment_high1, photons_race_health,
    NOR12_THRESHOLD_MV as THRESHOLD_MV, pd_low_statistics,
)


SCHEMA = "PI_PHOTONS_NOR14_CAL_V1"
DUAL_SCHEMA = "PI_PHOTONS_NOR14_CAL_V2"
Q_MEAN_SCHEMA = "PI_PHOTONS_NOR14_CAL_V3"
Q_SCHEMA = "PI_PHOTONS_NOR14_CAL_V4"
Q_SCHEMAS = (Q_MEAN_SCHEMA, Q_SCHEMA)
SECONDS = 60
GRID = 10                    # V1/V2 archival temperature grid
REVERSAL_C = .05
MAX_STEP_C = .25             # do not interpolate rapid thermal jumps
MIN_SEPARATION_NS = 1.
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
    """An inherited V3 node keeps its mean until its first new crossing."""
    return node.get("last_wf", node["weight"]["mean"])


def configuration(row):
    ph, dac = row["photons"], row["laser_dac"]
    if (ph["stats"]["acquisition_id"] != RAW500_ACQUISITION_ID
            or ph["voltage_normalization"]["model_id"] != NOR11_MODEL
            or row["nor12r"]["model"] != "RAW" or row["nor12r"]["adjustment_ns"] != 0
            or dac["state"] != "CONFIGURED" or dac["commanded_code"] is None):
        raise ValueError("expected RAW500 and configured DAC")
    return dict(cadence=ph["race"]["applied_laps_per_second"],
                delay_ns=ph["pd_out"]["high_delay_target_ns"],
                dac=dac["commanded_code"], drive=dac["mode"])


def campaign_key(row):
    c = row.get("campaign") or {}
    return [c.get(k) for k in ("campaign", "campaign_id", "started_at")]


def _voltage_settings():
    return dict(step_mv=1 / HIGH1.scale, reversal_mv=HIGH1.reversal, max_step_mv=HIGH1.max_step)


def _q_settings():
    return dict(threshold_mv=THRESHOLD_MV, step_q=1 / Q.scale, reversal_q=Q.reversal,
                max_step_q=Q.max_step, window_seconds=SECONDS)


def initial(sensor, row, seed):
    if sensor != "q":
        raise ValueError("NOR14 calibration requires sensor=q")
    return dict(schema=Q_SCHEMA, sensor=sensor, q_settings=_q_settings(),
                settings=configuration(row), seed=seed, revision=0, reference=None,
                trained_on=[], curves={d: {} for d in Q.legs},
                high1=dict(_voltage_settings(), curves={d: {} for d in HIGH1.legs}))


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


def interpolate(curve, coordinate, scale=Q.scale):
    """Use adjacent observed nodes only. Never bridge holes or extrapolate."""
    x = round(coordinate * scale, 10)
    a, b = math.floor(x), math.ceil(x)
    if str(a) not in curve or str(b) not in curve:
        return None
    lo, hi = (current_weight(curve[str(i)]) for i in (a, b))
    return lo + (x - a) * (hi - lo)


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


def _fit(curves, traversal, block, campaign, sequence, target):
    """Score the prior weight, then keep the newest fit and all visit moments."""
    changed, rejected = False, 0
    for leg, key, r, f in traversal.crossings(block):
        if abs(f - r) < MIN_SEPARATION_NS or not 0 <= (wf := (target - r) / (f - r)) <= 1:
            rejected += 1
            continue
        node = curves[leg].setdefault(key, dict(weight=moments(), error_ps=moments()))
        w = node["weight"]
        if w["n"]:
            add(node["error_ps"], 1000 * (r + current_weight(node) * (f - r) - target))
        add(w, wf)
        node.update(last_wf=wf, last_sequence=sequence, last_campaign=campaign[0])
        changed = True
    return changed, rejected


def learn(model, traversal, block, campaign, sequence, voltage=None):
    """Both axes use the same stationary reference and commit as one revision."""
    reference = model["reference"]
    changed, rejected = False, 0
    if reference is None:
        if block is None:
            return False, 0
        q, r, f = block
        if abs(r - f) < MIN_SEPARATION_NS:
            return False, 1
        reference = model["reference"] = dict(q=q, sequence=sequence,
            rise_ns=r, fall_ns=f, lap_ns=r + model["seed"] * (f - r))
        if voltage:
            reference["high1_mv"] = voltage[1][0]
        changed = True
    if block is not None:
        fitted, rejected = _fit(model["curves"], traversal, block, campaign, sequence,
                                reference["lap_ns"])
        changed |= fitted
    if voltage:
        fitted, skipped = _fit(model["high1"]["curves"], *voltage, campaign, sequence,
                               reference["lap_ns"])
        changed |= fitted
        rejected += skipped
    if changed:
        # Only a new committed revision changes schema. Pinned V3 stays intact.
        model["schema"] = Q_SCHEMA
        if campaign not in model["trained_on"]:
            model["trained_on"].append(campaign)
        model["revision"] += 1
    return changed, rejected


def _describe(axis, curves):
    return {d: [{axis.coordinate: int(k) / axis.scale, "current_wf": current_weight(v),
                 "weight": weight_stats(v["weight"]),
                 "prior_error_ps": stats(v["error_ps"]), "last_campaign": v["last_campaign"],
                 "last_sequence": v["last_sequence"]}
                for k, v in sorted(curve.items(), key=lambda p: int(p[0]))]
            for d, curve in curves.items()}


def describe(model):
    axis = Q if model["schema"] in Q_SCHEMAS else TEMPERATURE
    result = dict(model, curves=_describe(axis, model["curves"]))
    if "high1" in model:
        h = model["high1"]
        result["high1"] = dict(h, curves=_describe(HIGH1, h["curves"]))
    return result


# Separate append-only snapshots. No DDL at boot or on the RAW writer.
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

    def load(self, profile, revision=None, create=False):
        with self.database() as conn:
            if create:
                conn.execute(DDL)
                conn.execute(AUDIT)
            if revision is None:
                row = conn.execute("""SELECT model FROM photons_nor14_calibration
                    WHERE profile=%s ORDER BY revision DESC LIMIT 1""", (profile,)).fetchone()
            else:
                row = conn.execute("""SELECT model FROM photons_nor14_calibration
                    WHERE profile=%s AND revision=%s""", (profile, revision)).fetchone()
        if row is None:
            if create:
                return None
            raise ValueError("unknown profile or revision")
        model = row[0]
        if model["schema"] in Q_SCHEMAS:
            if (model["sensor"] != "q" or "high1" not in model
                    or model.get("q_settings") != _q_settings()):
                raise ValueError("incompatible q threshold or grid settings")
        elif (model["sensor"] not in ("pd", "rtd") or
              model["schema"] != (DUAL_SCHEMA if "high1" in model else SCHEMA)):
            raise ValueError("incompatible calibration schema")
        if "high1" in model and any(model["high1"][k] != v for k, v in _voltage_settings().items()):
            raise ValueError("incompatible HIGH1 grid settings")
        return model

    def report(self, token):
        with self.database() as conn:
            row = conn.execute("SELECT report FROM photons_nor14_runs WHERE session_id=%s",
                               (token,)).fetchone()
        if row is None:
            raise ValueError("unknown learning or validation session")
        return row[0]

    def record(self, run, model, report, detail=None, changed=False):
        # A stale concurrent writer conflicts on the immutable next revision.
        with self.database() as conn:
            if changed:
                conn.execute("""INSERT INTO photons_nor14_calibration
                    (profile, revision, session_id, campaign_id, source_detail_id, model)
                    VALUES (%s,%s,%s,%s,%s,%s)""",
                    (run.profile, model["revision"], run.token, run.campaign[1], detail,
                     json.dumps(model, allow_nan=False)))
            conn.execute("""INSERT INTO photons_nor14_runs
                (session_id,profile,mode,campaign_id,report) VALUES (%s,%s,%s,%s,%s)
                ON CONFLICT (session_id) DO UPDATE SET report=EXCLUDED.report""",
                (run.token, run.profile, run.mode, run.campaign[1], json.dumps(report, allow_nan=False)))


def epoch(row):
    stats = row["photons"]["stats"]
    return (stats["reset_count"], row["laser_dac"]["write_count"],
            (row["photons"].get("recovery") or {}).get("generation"))


class Lookup:
    """Causal lookup and direction state private to one predictor."""

    def __init__(self, axis):
        self.axis = axis
        self.values = deque(maxlen=SECONDS)
        self.trend = Direction(axis)
        self.mix = None

    def select(self, model, c, value):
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
        # the deadband. Neither branch is extended beyond its measured range.
        if self.mix is None:
            self.mix = target
        if abs(target - self.mix) <= 1 / SECONDS + 1e-12:
            self.mix = target
        else:
            self.mix += math.copysign(1 / SECONDS, target - self.mix)
        c[self.axis.fraction] = self.mix
        node = curves[leg].get(str(round(t * self.axis.scale)))
        if node:
            weight = weight_stats(node["weight"])
            c.update(weight_sd=weight["sd"], weight_se=weight["se"])
        w = 0.
        for d, share in ((up, self.mix), (down, 1 - self.mix)):
            if share > 0:
                value = interpolate(curves[d], t, self.axis.scale)
                if value is None:
                    return "NO_COVERAGE", None
                w += share * value
        return "APPLIED", w


def _counts(model):
    nodes = [n for curve in model["curves"].values() for n in curve.values()]
    return dict(nodes=len(nodes), visits=sum(n["weight"]["n"] for n in nodes))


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


def threshold_fraction(high_mv, low_mv):
    """Fraction of this fragment's measured swing below the comparator."""
    if low_mv < THRESHOLD_MV < high_mv:
        return (THRESHOLD_MV - low_mv) / (high_mv - low_mv)


class Comparison:
    """Same returns and same anchors for all four estimates."""

    def __init__(self):
        self.errors = {k: moments() for k in ("q_ps", "high1_ps", "fixed_ps", "raw_ps")}

    def score(self, ref, q_lap, high1, fixed, raw):
        for name, lap in (("q_ps", q_lap), ("high1_ps", high1),
                          ("fixed_ps", fixed), ("raw_ps", raw)):
            anchor = ref["raw_ns"] if name == "raw_ps" else ref["lap_ns"]
            add(self.errors[name], 1000 * (lap - anchor))

    def summary(self):
        return dict(n=self.errors["high1_ps"]["n"], **{k: stats(m) for k, m in self.errors.items()})


class Run:
    def __init__(self, mode, profile, model, row):
        self.mode, self.profile = mode, profile
        self.campaign, self.epoch = campaign_key(row), epoch(row)
        self.token = uuid.uuid4().hex
        self.last = self.latest = self.error = None
        self.reset_live()
        self.traversal = Traversal(Q)
        self.voltage_traversal = Traversal(HIGH1)
        self.voltage_coverage = {}
        self.common = Comparison()
        self.common_seconds = Comparison()
        self.block = []
        self.committed_seq = None
        self.scores = {k: moments() for k in ("alpha_ps", "fixed_ps", "raw_ps")}
        self.coverage = {}
        report = dict(session=self.token, mode=mode, profile=profile,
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

    def decorate(self, row):
        model, report = self.snapshot
        p = row["nor14_alpha"]
        c = {k: report[k] for k in ("mode", "profile", "session", "revision",
                                   "scored", "blocks", "bias_ps", "sd_ps")}
        c.update(schema=model["schema"], sensor=model["sensor"], direction="STEADY",
                 q=None, threshold_mv=THRESHOLD_MV, low1_mv=None, weight_sd=None, weight_se=None,
                 segment=self.segment,
                 status="FAULT", fixed_ns=p["lap_ns"], seed=model["seed"], **_counts(model))
        c["comparison"] = report["comparison"]
        c["matched_seconds"] = report["comparison_seconds"]["n"]
        h = c["high1"] = dict(status="FAULT", raw_mv=None, high1_mv=None, direction="STEADY",
                              fall_weight=None, lap_ns=None, weight_sd=None, weight_se=None,
                              **_counts(model["high1"]))
        row["nor14_calibration"] = c
        if self.error:
            return
        if epoch(row) != self.epoch or configuration(row) != model["settings"]:
            raise ValueError("acquisition, reset or drive changed; stop calibration")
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
            h["status"] = c["status"]
            self.reset_live()
            return
        c["segment"] = self.segment
        mv = h["raw_mv"] = _high1(ph)
        low = c["low1_mv"] = _low1(ph["pd_out"])
        if mv is None:
            self.voltage = Lookup(HIGH1)
            h["status"] = "ADC"
        else:
            h["status"], w = self.voltage.select(model["high1"], h, mv)
            if w is not None:
                h.update(fall_weight=w, lap_ns=nor14_alpha.preview(ph, w)["lap_ns"])

        if mv is None or low is None:
            c["status"] = "ADC"
        elif (q := threshold_fraction(mv, low)) is None:
            c["status"] = "THRESHOLD"
        else:
            c["status"], w = self.primary.select(model, c, q)
            if w is not None:
                row["nor14_alpha"] = nor14_alpha.preview(ph, w)
            return
        self.primary = Lookup(Q)

    def collect(self, row):
        """Retain one aligned block from committed fragments only."""
        c, p = row["nor14_calibration"], row["nor14_alpha"]
        raw = row["nor12r"]["raw_ns"]
        self.coverage[c["status"]] = self.coverage.get(c["status"], 0) + 1
        h = c["high1"]
        status = h["status"]
        self.voltage_coverage[status] = self.voltage_coverage.get(status, 0) + 1
        here = (c["segment"], row["sequence"])
        if self.committed_seq != (here[0], here[1] - 1):
            self.block.clear()
        if raw is None or h["high1_mv"] is None:
            self.block.clear()
            self.committed_seq = None
            return
        self.committed_seq = here
        self.block.append((c["q"], p["rise_ns"], p["fall_ns"], raw,
                           c["fixed_ns"], p["lap_ns"] if c["status"] == "APPLIED" else None,
                           h["high1_mv"], h["lap_ns"]))
        if len(self.block) == SECONDS:
            batch, self.block = self.block, []
            return here, batch, self._coverage()

    def process(self, store, here, batch, coverage, detail):
        """Single writer. Expose a new model only after PostgreSQL commit."""
        if self.error:
            return
        try:
            current, old = self.snapshot
            model = copy.deepcopy(current)
            report = dict(old, blocks=old["blocks"] + 1, through_sequence=here[1],
                          source_detail_id=detail, seconds=coverage)
            q, r, f, raw, fixed, applied, mv, high1 = zip(*batch)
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
                for a, h, b, x in zip(applied, high1, fixed, raw):
                    if a is not None and h is not None:
                        self.common_seconds.score(ref, a, h, b, x)
                if None not in applied and None not in high1:
                    self.common.score(ref, fmean(applied), fmean(high1), fmean(fixed), fmean(raw))
                report.update(comparison=self.common.summary(),
                              comparison_seconds=self.common_seconds.summary())
            changed = False
            if self.mode == "LEARN":
                gap = (old.get("through_sequence") != here[1] - SECONDS or
                       old.get("segment") != here[0])
                if gap or None in q:
                    self.traversal = Traversal(Q)
                if gap:
                    self.voltage_traversal = Traversal(HIGH1)
                rise, fall = fmean(r), fmean(f)
                # Mean of per-second ratios, never a ratio of rolling means.
                block = (fmean(q), rise, fall) if None not in q else None
                voltage = self.voltage_traversal, (fmean(mv), rise, fall)
                changed, rejected = learn(model, self.traversal, block, self.campaign, here[1], voltage)
                if changed and not ref:
                    model["reference"]["raw_ns"] = fmean(raw)
                report["rejected"] += rejected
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
        return dict(self.coverage, high1=self.voltage_coverage.copy())

    def info(self):
        model, report = self.snapshot
        return dict(report, error=self.error, latest=self.latest, model=describe(model),
                    received_seconds=self._coverage())


class Calibration:
    """Session switches are explicit. No learning is rearmed on process startup."""

    def __init__(self, database):
        self.store = Store(database)
        self.commands = threading.RLock()
        self.dispatch = threading.Lock()
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="nor14")
        self.pending = self.active = None

    @property
    def token(self):
        run = self.active
        return run.token if run else None

    def start(self, args, row, weight):
        args = dict(args or {})
        mode = str(args.pop("mode", "")).upper()
        name = args.pop("campaign", None)
        profile = args.pop("profile", "")
        sensor = args.pop("sensor", "q")
        if sensor != "q":
            raise ValueError("use sensor=q and a new profile for q vs HIGH1")
        high1 = args.pop("high1", None)
        if high1 is not None and high1 is not True and str(high1) != "1":
            raise ValueError("HIGH1 comparison is always enabled; omit high1 or use high1=1")
        revision = args.pop("revision", None)
        stationary = args.pop("stationary", None)
        if (args or mode not in ("LEARN", "VALIDATE", "FROZEN") or
                not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_-]{0,23}", profile)):
            raise ValueError("expected mode=learn|validate|frozen campaign=NAME profile=NAME")
        if mode != "FROZEN" and stationary is not True and str(stationary) != "1":
            raise ValueError("stationary=1 confirmation required")
        if (not name or campaign_key(row)[0] != name or None in campaign_key(row)
                or row["campaign"].get("final") or row["nor14_alpha"]["status"] != "OK"):
            raise ValueError("wait for a live paired row of the named campaign")
        if mode == "LEARN":
            if revision is not None:
                raise ValueError("learn uses the latest revision")
        elif not re.fullmatch("[1-9][0-9]*", str(revision)):
            raise ValueError("specify the frozen revision number")
        with self.commands:
            if self.active:
                raise ValueError("stop the current calibration session first")
            model = self.store.load(profile, int(revision) if revision else None, mode == "LEARN")
            if model is None:
                model = initial(sensor, row, weight)
            if model["schema"] not in Q_SCHEMAS:
                raise ValueError("temperature profiles are read-only; use a new profile for q vs HIGH1")
            if configuration(row) != model["settings"] or weight != model["seed"]:
                raise ValueError("profile settings or manual seed weight mismatch")
            if mode != "LEARN":
                for predictor in (model, model["high1"]):
                    if not any(str(int(k) + 1) in curve
                               for curve in predictor["curves"].values() for k in curve):
                        raise ValueError("each predictor needs two adjacent nodes on one leg")
            if mode == "VALIDATE" and campaign_key(row) in model["trained_on"]:
                raise ValueError("validation needs a campaign outside the training set")
            run = Run(mode, profile, model, row)
            if mode != "FROZEN":
                self.store.record(run, *run.snapshot)
            self.active = run
            return run.snapshot[1]

    def stop(self):
        with self.commands:
            with self.dispatch:
                run, self.active = self.active, None
            if self.pending:
                self.pending.result()
            return dict(mode="OFF", previous=run.info() if run else None)

    def info(self, args):
        if args:
            if set(args) == {"session"}:
                return self.store.report(args["session"])
            if set(args) - {"profile", "revision"} or "profile" not in args:
                raise ValueError("expected profile=NAME [revision=N]")
            rev = int(args["revision"]) if "revision" in args else None
            return describe(self.store.load(args["profile"], rev))
        run = self.active
        return run.info() if run else dict(mode="OFF")

    def apply(self, token, row):
        run = self.active
        if run is None or token != run.token:
            return
        if campaign_key(row) != run.campaign or row["campaign"].get("final"):
            run.error = "campaign ended; stop and explicitly rearm"
            return
        try:
            run.decorate(row)
            run.latest = row["nor14_calibration"]
        except Exception as exc:
            run.error = str(exc)
            run.latest = row.get("nor14_calibration")
            logging.exception("[photons/nor14] calibration paused; RAW unaffected")

    def committed(self, row, detail):
        c = row.get("nor14_calibration")
        if not c:
            return
        with self.dispatch:
            run = self.active
            if not run or run.token != c["session"] or run.error or run.mode == "FROZEN":
                return
            try:
                result = run.collect(row)
                if result:
                    if self.pending and not self.pending.done():
                        raise RuntimeError("calibration database worker fell behind")
                    self.pending = self.writer.submit(run.process, self.store, *result, detail)
            except Exception as exc:
                run.error = str(exc)
                logging.exception("[photons/nor14] calibration paused after detail commit")
