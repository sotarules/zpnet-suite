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

from zpnet.processes.photons import nor14_alpha
from zpnet.shared.photons_voltage import RAW500_ACQUISITION_ID, NOR11_MODEL, photons_race_health


SCHEMA = "PI_PHOTONS_NOR14_CAL_V1"
SECONDS = 60
GRID = 10                    # integer tenths of one degree Celsius
REVERSAL_C = .05
MAX_STEP_C = .25             # do not interpolate rapid thermal jumps
MIN_SEPARATION_NS = 1.
DIRECTIONS = ("WARM", "COOL")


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


def initial(sensor, row, seed):
    return dict(schema=SCHEMA, sensor=sensor, settings=configuration(row),
                seed=seed, revision=0, reference=None, trained_on=[],
                curves={d: {} for d in DIRECTIONS})


class Direction:
    """Remember the last confirmed leg through small reversals or holds."""

    def __init__(self):
        self.low = math.inf
        self.high = -math.inf
        self.leg = "STEADY"

    def observe(self, t):
        self.low, self.high = min(self.low, t), max(self.high, t)
        if t - self.low >= REVERSAL_C and self.leg != "WARM":
            self.leg, self.high = "WARM", t
        elif self.high - t >= REVERSAL_C and self.leg != "COOL":
            self.leg, self.low = "COOL", t
        return self.leg


def interpolate(curve, temperature):
    """Use adjacent observed nodes only. Never bridge holes or extrapolate."""
    x = round(temperature * GRID, 10)
    a, b = math.floor(x), math.ceil(x)
    if str(a) not in curve or str(b) not in curve:
        return None
    lo, hi = (curve[str(i)]["weight"]["mean"] for i in (a, b))
    return lo + (x - a) * (hi - lo)


class Traversal:
    """A physical visit is a directed crossing between contiguous block means."""

    def __init__(self):
        self.trend = Direction()
        self.previous = None
        self.seen = set()
        self.pending = {}

    def crossings(self, block):
        old, self.previous = self.previous, block
        t = block[0]
        if old and abs(t - old[0]) > MAX_STEP_C:
            self.__init__()
            self.previous, old = block, None
        prior = self.trend.leg
        leg = self.trend.observe(t)
        if old is None or t == old[0]:
            return
        travel = "WARM" if t > old[0] else "COOL"
        # Preserve a node crossed during the first 0.05 C of a new leg.
        # Release it only when the excursion confirms that direction.
        if leg != prior:
            self.seen.clear()
        for key, (d, _, _) in list(self.pending.items()):
            if d != travel and (int(key) / GRID - t) * (t - old[0]) <= 0:
                del self.pending[key]
        lo, hi = sorted((old[0], t))
        for i in range(math.ceil(lo * GRID), math.floor(hi * GRID) + 1):
            if i / GRID == old[0]:
                continue
            f = (i / GRID - old[0]) / (t - old[0])
            rise, fall = (a + f * (b - a) for a, b in zip(old[1:], block[1:]))
            self.pending[str(i)] = (travel, rise, fall)
        if travel == leg:
            for key, (d, r, f) in list(self.pending.items()):
                if d == leg:
                    del self.pending[key]
                    if key not in self.seen:
                        self.seen.add(key)
                        yield leg, key, r, f


def learn(model, traversal, block, campaign, sequence):
    """Fit a common reference, never instantaneous per-pulse corrections.

    Each visit gets one vote. Score the PREVIOUS estimate before Welford
    updates. A change common to R and F passes through a frozen curve 1:1.
    """
    reference = model["reference"]
    changed, rejected = False, 0
    if reference is None:
        t, r, f = block
        if abs(r - f) < MIN_SEPARATION_NS:
            return False, 1
        reference = model["reference"] = dict(temperature_c=t, sequence=sequence,
            rise_ns=r, fall_ns=f, lap_ns=r + model["seed"] * (f - r))
        changed = True
    for leg, key, r, f in traversal.crossings(block):
        target = reference["lap_ns"]
        if abs(f - r) < MIN_SEPARATION_NS or not 0 <= (target - r) / (f - r) <= 1:
            rejected += 1
            continue
        node = model["curves"][leg].setdefault(key, dict(weight=moments(), error_ps=moments()))
        w = node["weight"]
        if w["n"]:
            add(node["error_ps"], 1000 * (r + w["mean"] * (f - r) - target))
        add(w, (target - r) / (f - r))
        node.update(last_sequence=sequence, last_campaign=campaign[0])
        changed = True
    if changed:
        if campaign not in model["trained_on"]:
            model["trained_on"].append(campaign)
        model["revision"] += 1
    return changed, rejected


def describe(model):
    return {**model, "curves": {
        d: [dict(temperature_c=int(k) / GRID, weight=stats(v["weight"]),
                 prior_error_ps=stats(v["error_ps"]), last_campaign=v["last_campaign"],
                 last_sequence=v["last_sequence"])
            for k, v in sorted(curve.items(), key=lambda p: int(p[0]))]
        for d, curve in model["curves"].items()}}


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
        if model["schema"] != SCHEMA:
            raise ValueError("incompatible calibration schema")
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


class Run:
    def __init__(self, mode, profile, model, row):
        self.mode, self.profile = mode, profile
        self.campaign, self.epoch = campaign_key(row), epoch(row)
        self.token = uuid.uuid4().hex
        self.last = self.latest = self.error = None
        self.reset_live()
        self.traversal = Traversal()
        self.block = []
        self.committed_seq = None
        self.scores = {k: moments() for k in ("alpha_ps", "fixed_ps", "raw_ps")}
        self.coverage = {}
        self.snapshot = model, dict(session=self.token, mode=mode, profile=profile,
            campaign=self.campaign, revision=model["revision"], sensor=model["sensor"],
            initial_revision=model["revision"], blocks=0, rejected=0,
            scored=0, bias_ps=None, sd_ps=None)

    def reset_live(self):
        self.temperatures = deque(maxlen=SECONDS)
        self.trend = Direction()
        self.mix = None
        self.segment = getattr(self, "segment", 0) + 1

    def select(self, model, c, t):
        self.temperatures.append(t)
        # Apply and fit with the very same causal sensor filter. Use the
        # longer window only to detect direction.
        t = c["temperature_c"] = fmean(list(self.temperatures)[-15:])
        if len(self.temperatures) < SECONDS:
            return "WARMUP", None
        leg = c["direction"] = self.trend.observe(fmean(self.temperatures))
        if leg == "STEADY":
            return "NO_DIRECTION", None
        curves = model["curves"]
        target = float(leg == "WARM")
        # Crossfade over a minute after reversal. Hold the last direction in
        # the deadband. Neither branch is extended beyond its measured range.
        if self.mix is None:
            self.mix = target
        if abs(target - self.mix) <= 1 / SECONDS + 1e-12:
            self.mix = target
        else:
            self.mix += math.copysign(1 / SECONDS, target - self.mix)
        c["warm_fraction"] = self.mix
        node = curves[leg].get(str(round(t * GRID)))
        if node:
            c["weight_sd"] = sd(node["weight"])
        w = 0.
        for d, share in (("WARM", self.mix), ("COOL", 1 - self.mix)):
            if share > 0:
                value = interpolate(curves[d], t)
                if value is None:
                    return "NO_COVERAGE", None
                w += share * value
        return "APPLIED", w

    def decorate(self, row, read_temperature):
        model, report = self.snapshot
        p = row["nor14_alpha"]
        c = {k: report[k] for k in ("mode", "profile", "session", "revision",
                                   "scored", "blocks", "bias_ps", "sd_ps")}
        nodes = [n for curve in model["curves"].values() for n in curve.values()]
        c.update(schema=SCHEMA, sensor=model["sensor"], direction="STEADY",
                 temperature_c=None, raw_c=None, weight_sd=None, segment=self.segment,
                 nodes=len(nodes), visits=sum(n["weight"]["n"] for n in nodes),
                 status="FAULT", fixed_ns=p["lap_ns"], seed=model["seed"])
        row["nor14_calibration"] = c
        if self.error:
            return
        if epoch(row) != self.epoch or configuration(row) != model["settings"]:
            raise ValueError("acquisition, reset or drive changed; stop calibration")
        pair = row["sequence"], row["photons"]["stats"]["update_count"]
        if self.last and pair != (self.last[0] + 1, self.last[1] + 1):
            self.reset_live()
        self.last = pair
        t = read_temperature(row, model["sensor"])
        ph = row["photons"]
        race = ph["race"]
        health = photons_race_health(dict(n=race["flight_ns"]["n"],
            missed=race["missed_this_fragment"], spurious=race.get("spurious_this_fragment"),
            excluded=ph["science"]["excluded"]["count_this_fragment"]), race)
        if p["status"] != "OK" or p["n"] < .99 * p["input"]:
            c["status"] = "PAIRS"
            self.reset_live()
        elif health != "NOMINAL":
            c["status"] = "HEALTH"
            self.reset_live()
        elif t is None or not math.isfinite(t):
            c["status"] = "SENSOR"
            self.reset_live()
        else:
            c.update(raw_c=t, temperature_c=t, segment=self.segment)
            c["status"], w = self.select(model, c, t)
            if w is not None:
                row["nor14_alpha"] = nor14_alpha.preview(row["photons"], w)

    def collect(self, row):
        """Called in durable detail order. Retain just six numbers per second."""
        c, p = row["nor14_calibration"], row["nor14_alpha"]
        raw = row["nor12r"]["raw_ns"]
        self.coverage[c["status"]] = self.coverage.get(c["status"], 0) + 1
        here = (c["segment"], row["sequence"])
        if self.committed_seq != (here[0], here[1] - 1):
            self.block.clear()
        if c["raw_c"] is None or raw is None:
            self.block.clear()
            self.committed_seq = None
            return
        self.committed_seq = here
        self.block.append((c["temperature_c"], p["rise_ns"], p["fall_ns"], raw,
                           c["fixed_ns"], p["lap_ns"] if c["status"] == "APPLIED" else None))
        if len(self.block) == SECONDS:
            batch, self.block = self.block, []
            return here, batch, self.coverage.copy()

    def process(self, store, here, batch, coverage, detail):
        """Single writer. Expose a new model only after PostgreSQL commit."""
        if self.error:
            return
        try:
            current, old = self.snapshot
            model = copy.deepcopy(current)
            report = dict(old, blocks=old["blocks"] + 1, through_sequence=here[1],
                          source_detail_id=detail, seconds=coverage)
            t, r, f, raw, fixed, applied = zip(*batch)
            ref = current["reference"]
            if self.mode != "FROZEN" and ref and None not in applied:
                for name, values, anchor in (("alpha_ps", applied, ref["lap_ns"]),
                                             ("fixed_ps", fixed, ref["lap_ns"]),
                                             ("raw_ps", raw, ref["raw_ns"])):
                    add(self.scores[name], 1000 * (fmean(values) - anchor))
            changed = False
            if self.mode == "LEARN":
                if (old.get("through_sequence") != here[1] - SECONDS or
                        old.get("segment") != here[0]):
                    self.traversal = Traversal()
                block = fmean(t), fmean(r), fmean(f)
                changed, rejected = learn(model, self.traversal, block, self.campaign, here[1])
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

    def info(self):
        model, report = self.snapshot
        return dict(report, error=self.error, latest=self.latest, model=describe(model),
                    received_seconds=self.coverage.copy())


class Calibration:
    """Session switches are explicit. No learning is rearmed on process startup."""

    def __init__(self, database, read_temperature):
        self.store, self.read_temperature = Store(database), read_temperature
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
        sensor = args.pop("sensor", None)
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
            if sensor not in ("pd", "rtd") or revision is not None:
                raise ValueError("learn requires sensor=pd|rtd and uses the latest revision")
        elif not re.fullmatch("[1-9][0-9]*", str(revision)):
            raise ValueError("specify the frozen revision number")
        with self.commands:
            if self.active:
                raise ValueError("stop the current calibration session first")
            model = self.store.load(profile, int(revision) if revision else None, mode == "LEARN")
            if model is None:
                model = initial(sensor, row, weight)
            if ((sensor is not None and sensor != model["sensor"])
                    or configuration(row) != model["settings"] or weight != model["seed"]):
                raise ValueError("profile sensor, settings or manual seed weight mismatch")
            if mode != "LEARN" and not any(str(int(k) + 1) in curve
                    for curve in model["curves"].values() for k in curve):
                raise ValueError("revision needs at least two adjacent nodes on one leg")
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
            run.decorate(row, self.read_temperature)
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
