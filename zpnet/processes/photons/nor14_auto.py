"""PHOTONS policy. Only committed observations at the selected site can teach.

Live predictions never wait for PostgreSQL. A campaign owns a reference to
an immutable revision, even across a restart or a hot campaign change.
"""
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import math
import re
import threading
from types import SimpleNamespace
import uuid

from zpnet.processes.photons import nor12r, nor14_calibration as cal, nor14_history
from zpnet.processes.photons.nor14_site import MAX_CONTEXT_MS, MAX_MPH, RADIUS_M, evidence
from zpnet.processes.photons.servo import RISE_Q_MIN, RISE_Q_MAX


SITE = "Peninsula"
DWELL_SECONDS = 300
RESTART_SECONDS = 60
DEFAULT_SEED = .33


def _pin_key(pin, sites):
    # Revision numbers (including zero) are local to the acquisition profile.
    if (not pin or cal.profile_name(pin["profile"]) not in sites
            or (pin["seed"], pin["policy"]) != (DEFAULT_SEED, cal.POLICY)):
        raise ValueError("missing or incompatible NOR14 campaign pin")
    if pin.get("error"):
        raise ValueError(pin["error"])
    revision = pin["revision"]
    if type(revision) is not int or revision < 0:
        raise ValueError("invalid NOR14 campaign revision")
    return cal.profile_name(pin["profile"]), revision


def _drive_startup(row):
    # Ownership may have changed after this fragment entered the Pi.
    drive = row.get("servo") or row.get("nor12") or {}
    return (row["laser_dac"]["mode"] == "MANUAL"
            and (drive.get("enabled") or drive.get("status") in ("WAITING", "WARMUP", "SETTLING")))


def _lookup_owner(row, offset=0):
    return dict(campaign=cal.campaign_key(row), pin=dict(row["campaign"]["nor14_pin"]),
                acquisition_id=row["photons"]["stats"]["acquisition_id"],
                epoch=list(cal.epoch(row)), sequence=row["sequence"] + offset,
                update=row["photons"]["stats"]["update_count"] + offset)


def _training(row):
    """Only a live AUTO prediction can own dwell or enter the writer."""
    c = row.get("nor14_calibration") or {}
    if c.get("mode") == "RISE_ONLY" or (
            row.get("campaign") is not None and c.get("mode") == "FROZEN"):
        c = c.get("background") or {}
    elif row.get("campaign") is not None:
        return {}
    return c if c.get("mode") == "AUTO" else {}


def _matches_profile(row, model):
    # The acquisition ID alone does not distinguish DRACONIAN revisions.
    return (cal.compatible(cal.configuration(row), model)
            and ("core_algorithm" not in model
                 or model["core_algorithm"] == row["photons"]["core"].get("algorithm")))


def require_learned_341(model):
    """The publication axis must have its own measured evidence. Q still owns the drive."""
    if (not model or model["schema"] != cal.POOLED_SCHEMA or model["sensor"] not in nor12r.NOR14_MODELS
            or model.get("reference_policy") != cal.FIRST_PAIRED or not model.get("core_algorithm")
            or model["q_settings"]["threshold_mv"] != 341
            or model["settings"]["drive"] != "SERVO_Q"):
        raise ValueError("Select a 341 mV FIRST_PAIRED NOR14 profile trained with SERVO-Q")
    target = model["settings"].get("target_q")
    if target is None or not RISE_Q_MIN <= target <= RISE_Q_MAX:
        raise ValueError(f"Expected a profile target_q in {RISE_Q_MIN:.3f}..{RISE_Q_MAX:.3f}")
    sensor = model["sensor"]
    curve = model["high1"] if sensor == "high1" else model
    if not model["reference"] or not (curve["curves"][cal.POOLED] or curve.get("provisional")):
        raise ValueError(f"Wait for a paired reference and a learned {nor12r.NOR14_MODELS[sensor]} "
                         "coefficient in RISE_ONLY")
    return target


class Parking:
    """Count verified stationary seconds, with one bounded handoff at restart."""

    def __init__(self, name=SITE):
        self.name = name
        self.reset()

    def reset(self):
        self.first = self.previous = None
        self.repeated = False
        self.count = 0
        self.restart = None

    @staticmethod
    def _producer(row):
        # The Pi-local DAC write count starts over on a service restart.
        ph = row["photons"]
        return (ph["stats"]["acquisition_id"], ph["stats"]["reset_count"],
                (ph.get("recovery") or {}).get("generation"),
                row["laser_dac"].get("servo_target_q") or row["laser_dac"].get("servo_target_mv"),
                row["laser_dac"].get("threshold_mv"))

    def restore(self, row, site, model, profile):
        """Stage earned dwell from the last committed AUTO observation only."""
        self.reset()
        if not row:
            return
        c = _training(row)
        gate = (row.get("nor14_calibration") or {}).get("gate") or {}
        seconds = gate.get("dwell_s")
        if (cal.profile_name(c.get("profile")) != profile or gate.get("site") != self.name
                or gate.get("required_s") != DWELL_SECONDS
                or type(seconds) is not int or not 0 < seconds <= DWELL_SECONDS
                or gate.get("reason") not in ("DWELL", "LEARNING", "HEALTH", "PAIRS", "ADC")):
            return
        # A normal fit can commit after the observation. A newer empty
        # revision means the operator reset calibration before restarting.
        revision = model["revision"] if model else 0
        previous = c.get("revision")
        if (type(previous) is not int or not 0 <= previous <= revision
                or (previous < revision and not model["reference"])):
            return
        old = evidence(row, site)
        if old["reason"] == "PARKED" and old["fix_second"] == gate.get("fix_second"):
            self.restart = (self._producer(row), row["sequence"], row["photons"]["stats"]["update_count"],
                            old["fix_second"], seconds)

    def check(self, row, site, hold=None):
        g = evidence(row, site)
        # Optical interruptions and NOR12 adoption inhibit training. Still
        # examine every fix for evidence of movement.
        optical = hold in ("HEALTH", "PAIRS", "ADC")
        adopting = hold == "STARTUP" and g["reason"] == "PARKED"
        reason = g["reason"] if optical or adopting else (hold or g["reason"])
        fix = g["fix_second"]
        if self.restart and hold == "STARTUP" and g["reason"] == "STALE_FIX":
            # Queued pre-adoption fragments may be too old to pair with
            # SYSTEM. They cannot confirm parking or advance the clock.
            timing = row.get("context_timing")
            delay = timing.get("context_after_ingress_ms") if isinstance(timing, dict) else None
            if (isinstance(delay, (int, float)) and delay > MAX_CONTEXT_MS
                    and g["speed_mph"] < MAX_MPH and g["distance_m"] <= RADIUS_M):
                return dict(g, site=self.name, reason=hold, dwell_s=0, required_s=DWELL_SECONDS, pending=False)
        if reason == "PARKED":
            seq = row["sequence"]
            update = row["photons"]["stats"]["update_count"]
            if self.restart:
                producer, last, prev, old_fix, seconds = self.restart
                self.restart = None
                if (producer == self._producer(row) and 0 < fix - old_fix <= RESTART_SECONDS
                        and 0 < seq - last == update - prev <= RESTART_SECONDS):
                    # Rebase both clocks. No part of the unseen gap earns credit.
                    self.first, self.count = fix - seconds, seconds
            if self.previous:
                last, prev, old_fix, epoch = self.previous
                if (seq != last + 1 or update != prev + 1 or cal.epoch(row) != epoch):
                    self.reset()
                elif not 0 <= fix - old_fix <= 2 or (fix == old_fix and self.repeated):
                    reason = "STALE_FIX"
                else:
                    self.repeated = fix == old_fix
            if reason == "PARKED":
                if self.first is None:
                    self.first = fix
                self.previous = seq, update, fix, cal.epoch(row)
                self.count += 1
        if reason != "PARKED":
            self.reset()
        elapsed = min(self.count - 1, fix - self.first) if self.count else 0
        if reason == "PARKED":
            reason = hold or ("LEARNING" if elapsed >= DWELL_SECONDS else "DWELL")
        return dict(g, site=self.name, reason=reason, dwell_s=min(elapsed, DWELL_SECONDS),
                    required_s=DWELL_SECONDS, pending=False)


class Automatic:
    def __init__(self, database):
        self.store = cal.Store(database)
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="nor14")
        self.reader = ThreadPoolExecutor(max_workers=1, thread_name_prefix="nor14_history")
        self.backfill_job = None
        self.lock = threading.RLock()
        self.profile = cal.DEFAULT_PROFILE
        self.sites = {self.profile: SITE}
        self.parking = Parking()
        self.loaded = self.site = self.ambient = self.active = self.fault = None
        self.pins = {}
        self.error = "Awaiting startup"
        self.site_error = None
        self.gate = self.parking.check({}, None, "STARTUP")
        self.held = self.pending = self.last_detail = None
        self.cuts = []
        self.lookup_image = None
        self.closed = False

    def _site(self, name):
        with self.store.database() as conn:
            rows = conn.execute("SELECT payload FROM locations WHERE lower(location)=lower(%s)",
                                (name,)).fetchall()
        if len(rows) > 1:
            raise ValueError(f"Ambiguous {name} location")
        if rows:
            value = rows[0][0]
            return json.loads(value) if isinstance(value, str) else value

    def _load(self, profile, *, new=False):
        model = self.store.load(profile, create=True)
        if new and model:
            raise ValueError(f"{profile} already belongs to an archived calibration")
        if model and model["seed"] != DEFAULT_SEED:
            raise ValueError(f"{profile} requires seed 0.33")
        if model and model["schema"] == cal.Q_SCHEMA:
            pooled = cal.pool_model(model)
            run = SimpleNamespace(profile=profile, token=uuid.uuid4().hex,
                                  mode="MIGRATION", campaign=[None, 0, None])
            self.store.record(run, pooled, dict(session=run.token, profile=profile,
                mode=run.mode, revision=pooled["revision"], pooled_from_revision=model["revision"]),
                detail=0, changed=True)
            model = pooled
        return model

    def startup(self):
        """Load once after SYSTEM is ready and before campaign recovery."""
        try:
            with self.store.database() as conn:
                conn.execute("""CREATE TABLE IF NOT EXISTS photons_nor14_selection (
                    id integer PRIMARY KEY CHECK (id=1), settings jsonb NOT NULL)""")
                conn.execute("""INSERT INTO photons_nor14_selection VALUES (1,%s)
                    ON CONFLICT (id) DO NOTHING""",
                    (json.dumps(dict(profile=self.profile, sites=self.sites)),))
                settings = self.store.selection(conn)
            self.profile, self.sites = settings["profile"], settings["sites"]
            self.parking = Parking(self.sites[self.profile])
            self.loaded, self.error = self._load(self.profile), None
        except Exception as exc:
            self.error = str(exc)
            logging.exception("[photons/nor14] cannot load %s", self.profile)
        try:
            self.site = self._site(self.parking.name)
        except Exception as exc:
            self.site_error = str(exc)
            logging.exception("[photons/nor14] cannot look up %s", self.parking.name)
        self.gate = self.parking.check({}, self.site, "WAITING_FOR_PHOTONS")

    def require_nor14_341(self, row=None):
        """Check the committed selection without resetting either learner."""
        with self.lock:
            if self.error:
                raise ValueError(self.error)
            model = self.ambient.snapshot[0] if self.ambient else self.loaded
            target = require_learned_341(model)
            if row is not None:
                self._boundary(row)
                c = row["nor14_calibration"]
                if c["q"] is None:
                    raise ValueError("Wait for a measured Q before switching to 341 mV NOR14")
                if model["sensor"] == "high1" and c["high1"]["high1_mv"] is None:
                    raise ValueError("Wait for a measured HIGH1 before switching to NOR14-HIGH1")
                cal.require_rise_capture(row, cal.configuration(row))
                if not _matches_profile(row, model):
                    raise ValueError(f"Current acquisition, algorithm or drive differs from {self.profile}")
            return target

    def pin(self):
        """Command boundary. Capture a *committed* version, never a pending fit."""
        with self.lock:
            model = self.ambient.snapshot[0] if self.ambient else self.loaded
            revision = model["revision"] if model else 0
            if revision:
                # At most one closing and one opening campaign can coexist.
                # Already selected runs also own their immutable snapshots.
                self.pins[self.profile, revision] = model
                while len(self.pins) > 2:
                    del self.pins[next(iter(self.pins))]
            pin = dict(profile=self.profile, revision=revision, seed=DEFAULT_SEED,
                       policy=cal.POLICY, lookup=cal.nor14_grid.POLICY)
            # Old pins omit the q axis. New pins identify it even at revision zero.
            pin["sensor"] = model["sensor"] if model else "high1"
            if model:
                pin["threshold_mv"] = model["q_settings"]["threshold_mv"]
            if revision and model["schema"] == cal.POOLED_SCHEMA:
                # Store both centers in the existing durable campaign pin.
                pin["endpoint_medians"] = {
                    axis.coordinate: cal.nor14_grid.Surface.stored(part, model["seed"]).center()
                    for axis, part in ((cal.Q, model), (cal.HIGH1, model["high1"]))}
            if not revision:
                # A zero pin has no stored schema. Mark newly created ones
                # so old zero pins still recover their original behavior.
                pin["calibration_schema"] = cal.POOLED_SCHEMA
            if self.error:
                pin["error"] = self.error
            return pin

    def restore_pin(self, pin):
        """Recovery may read an earlier revision. Never replace it with latest."""
        try:
            profile, revision = _pin_key(pin, self.sites)
            if revision and (profile, revision) not in self.pins:
                model = self.store.load(profile, revision)
                if model["revision"] != revision or model["seed"] != DEFAULT_SEED:
                    raise ValueError("incompatible pinned revision")
                self.pins[profile, revision] = model
        except Exception:
            # _select reports a missing pin on every affected observation.
            logging.exception("[photons/nor14] unavailable campaign revision %r", pin)

    def save_lookup(self, row, scatter):
        """Keep directional history in the private checkpoint of this exact second."""
        with self.lock:
            run = self.active
            if run and run.mode == "FROZEN" and not row["campaign"].get("final"):
                if run.latest is not row["nor14_calibration"]:
                    raise ValueError("NOR14 checkpoint is not the last applied observation")
                scatter["nor14_lookup"] = dict(owner=_lookup_owner(row), segment=run.segment,
                                              q=run.primary.checkpoint(), high1=run.voltage.checkpoint())

    def restore_lookup(self, row, scatter):
        """Recover a frozen lookup or parked time. Training always starts fresh."""
        with self.lock:
            self.parking.restore(row, self.site, self.loaded, self.profile)
            self._discard()
            self.active = None
            image = (scatter or {}).get("nor14_lookup")
            if image and image["owner"] != _lookup_owner(row):
                raise ValueError("NOR14 lookup checkpoint owner mismatch")
            self.lookup_image = image

    def _learner(self, row):
        if self.error:
            raise ValueError(self.error)
        if self.ambient is None:
            model = self.loaded or self._blank(self.profile, row)
            self.ambient = cal.Run("AUTO", self.profile, model, row)
        return self.ambient

    def _select(self, row, *, rise341=False):
        previous = self.active
        campaign = row.get("campaign")
        if campaign is not None:
            profile, revision = _pin_key(campaign.get("nor14_pin"), self.sites)
            pin = campaign["nor14_pin"]
            expected = nor12r.HIGH1_MODEL if pin.get("sensor") == "high1" else nor12r.Q_MODEL
            if campaign.get("lap_model") in nor12r.PAIRED_MODELS and campaign["lap_model"] != expected:
                raise ValueError("NOR14 campaign model differs from its pin")
            if not (self.active and self.active.mode == "FROZEN"
                    and self.active.profile == profile and self.active.campaign == cal.campaign_key(row)
                    and self.active.snapshot[0]["revision"] == revision):
                model = self.pins.get((profile, revision))
                if revision and not model:
                    raise ValueError(f"unavailable pinned NOR14 revision {revision}")
                model = model or cal.initial(pin.get("sensor", "q"), row, DEFAULT_SEED,
                    pooled=pin.get("calibration_schema") == cal.POOLED_SCHEMA)
                if pin.get("sensor", "q") != model["sensor"]:
                    raise ValueError("Pinned NOR14 axis differs from its revision")
                self.active = cal.Run("FROZEN", profile, model, row)
        else:
            self.active = self._learner(row)
        run = self.active
        model = run.snapshot[0]
        settings = cal.configuration(row)
        threshold = cal.threshold_mv(settings)
        if campaign is not None and "threshold_mv" in pin and pin["threshold_mv"] != threshold:
            raise ValueError("Comparator threshold differs from NOR14 campaign pin")
        if rise341:
            if campaign is not None and (pin["rise_drive"], pin["rise_target_q"]) != (
                    settings["drive"], settings.get("target_q")):
                raise ValueError("Drive differs from pinned RISE_ONLY campaign")
        elif not cal.compatible(settings, model):
            saved = model["q_settings"]["threshold_mv"]
            if saved != threshold:
                raise ValueError(f"{run.profile} uses {saved:g} mV. Select a profile for {threshold:g} mV.")
            raise ValueError(
                f"acquisition or DAC differs from {run.profile}: "
                f"expected={model['settings']!r}, observed={settings!r}"
            )
        elif threshold == 341 and settings["drive"] == "SERVO_Q":
            # Validate the actual publication revision, including restored pins.
            require_learned_341(model)
        if cal.epoch(row) != run.epoch:
            run.reset_live()
            run.epoch = cal.epoch(row)
        # A live START, STOP or flash cut can change the table, but the two
        # trailing input windows still describe the same physical signal.
        # Transfer only the directional observations. Look up both weights
        # afresh in the selected model. Training stays private to AUTO.
        if (previous is not None and previous is not run and previous.profile == run.profile
                and previous.epoch == run.epoch
                and previous.snapshot[0]["settings"] == model["settings"]
                and previous.last == (row["sequence"] - 1, row["photons"]["stats"]["update_count"] - 1)):
            run.primary.restore(previous.primary.checkpoint())
            run.voltage.restore(previous.voltage.checkpoint())
        return run

    @staticmethod
    def _progress(run, observation=None):
        # The writer can finish during a lookup. The row owns the revision
        # it actually used, while a status request sees the latest commit.
        model, report = run.snapshot
        source = report if observation is None else observation
        progress = dict(mode=run.mode, profile=run.profile, session=run.token,
                        revision=source["revision"], blocks=source["blocks"],
                        segment=run.segment if observation is None else observation["segment"],
                        error=run.error, sensor=model["sensor"])
        if observation is None:
            progress.update(q_blocks=report["q_blocks"], high1_blocks=report["high1_blocks"],
                            reference=model["reference"])
        return progress

    def _background(self, row, fixed, gate):
        # decorate replaces only the two top-level prediction fields. Start
        # from the original seed preview, even when publishing only the rise.
        work = dict(row, campaign=None, nor14_alpha=fixed)
        try:
            run = self._learner(work)
            if cal.epoch(work) != run.epoch:
                run.reset_live()
                run.epoch = cal.epoch(work)
            # Keep the same segment and optical continuity as ordinary AUTO,
            # even while a gate prevents collection.
            run.decorate(work)
            c = work["nor14_calibration"]
            result = self._progress(run, c)
            result["fixed_ns"] = c["fixed_ns"]
            for axis, part in (("q", c.get("q_prediction", c)), ("high1", c["high1"])):
                result[axis + "_nodes"] = part["nodes"]
                result[axis + "_provisional"] = part["provisional_nodes"]
            if gate["reason"] == "LEARNING" and not result["error"]:
                if "q_prediction" in c:
                    result["q_prediction"] = {k: c["q_prediction"][k] for k in ("status", "lap_ns")}
                result.update(status=c["status"], lap_ns=c["lap_ns"],
                              high1={k: c["high1"][k] for k in ("status", "lap_ns")})
            return result
        except Exception as exc:
            # A broken learner cannot take the pinned or rise-only LAP offline.
            return dict(mode="AUTO", profile=self.profile, session=None,
                        revision=None, segment=None, error=str(exc))

    def apply(self, row, *, rise341=False):
        """Called only in the admitted live path, after campaign decoration."""
        fixed = row["nor14_alpha"]
        science = row.get("campaign") is not None
        with self.lock:
            image, self.lookup_image = self.lookup_image, None
            drive_startup = _drive_startup(row)
            try:
                if drive_startup:
                    raise RuntimeError("Awaiting automatic DAC ownership at fragment ingress")
                run = self._select(row, rise341=rise341)
                if image and science and image["owner"] == _lookup_owner(row, -1):
                    run.primary.restore(image["q"])
                    run.voltage.restore(image["high1"])
                    run.segment = image["segment"]
                run.decorate(row, rise341=rise341)
                c = row["nor14_calibration"]
                hold = None
                if run.error:
                    hold = "STORAGE_ERROR"
                elif c["status"] in ("HEALTH", "PAIRS", "FAULT"):
                    hold = c["status"]
                elif c["high1"]["status"] == "ADC":
                    hold = "ADC"
                background = science
                if rise341:
                    # Publishing rise tolerates changing the drive. Training
                    # belongs exclusively to the selected SERVO-Q profile.
                    model = self.ambient.snapshot[0] if self.ambient else self.loaded
                    background = False
                    if row["laser_dac"]["mode"] != "SERVO_Q":
                        hold = "RISE_ONLY"
                    elif (not model or model.get("reference_policy") != cal.FIRST_PAIRED
                          or not _matches_profile(row, model)):
                        hold = "PROFILE_MISMATCH"
                    else:
                        background = True
                self.gate = self.parking.check(row, self.site, hold)
                if science and not rise341:
                    run.note_coverage(c)
                if background:
                    c["background"] = self._background(row, fixed, self.gate)
                    if c["background"]["error"]:
                        self.gate["reason"] = "STORAGE_ERROR"
                self.gate["pending"] = self.held is not None and self.gate["reason"] == "LEARNING"
                c["gate"] = self.gate
                run.latest = c
                self.fault = None
            except Exception as exc:
                # Incompatible settings and unavailable pins have no authority
                # over RAW or the seed preview. Never switch to a newer model.
                self.active = None
                status = "STARTUP" if drive_startup else "FAULT"
                hold = "STARTUP" if drive_startup else ("SCIENCE" if science else "HOLD")
                self.gate = self.parking.check(row, self.site, hold)
                self.gate["error"] = str(exc)
                row["nor14_alpha"] = fixed
                pin = (row.get("campaign") or {}).get("nor14_pin") or {}
                sensor = self.loaded["sensor"] if self.loaded else "high1"
                if science:
                    name = row["campaign"].get("lap_model")
                    sensor = {nor12r.Q_MODEL: "q", nor12r.HIGH1_MODEL: "high1"}.get(name, pin.get("sensor", "q"))
                self.fault = row["nor14_calibration"] = dict(
                    session=None, campaign=cal.campaign_key(row),
                    mode="FROZEN" if science else "AUTO", profile=cal.profile_name(pin.get("profile", self.profile)),
                    schema=cal.POOLED_SCHEMA, policy=cal.POLICY, seed=DEFAULT_SEED, revision=None,
                    gate=self.gate, status=status, direction=cal.POOLED, sensor=sensor,
                    threshold_mv=row["laser_dac"].get("threshold_mv"),
                    error=str(exc), fixed_ns=fixed.get("lap_ns"), q=None, lap_ns=None,
                    fall_weight=None, high1=dict(status=status, direction=cal.POOLED,
                    high1_mv=None, lap_ns=None, fall_weight=None))

    def _discard(self):
        self.held = None
        self.cuts.clear()
        if self.ambient:
            self.ambient.block.clear()
            self.ambient.committed_seq = None

    def _submit(self, work, *args):
        if self.pending and not self.pending.done():
            raise RuntimeError("NOR14 calibration writer fell behind")
        self.pending = self.writer.submit(work, self.store, *args)

    def committed(self, row, detail):
        """Release each 10 s slice and 60 s block after 60 more clean seconds."""
        with self.lock:
            run = self.ambient
            c = _training(row)
            if (self.closed or not run or run.error or c.get("session") != run.token
                    or row["nor14_calibration"]["gate"]["reason"] != "LEARNING"):
                self._discard()
                return
            try:
                if self.last_detail is not None and detail <= self.last_detail:
                    self._discard()
                    return
                self.last_detail = detail
                if run.committed_seq != (c["segment"], row["sequence"] - 1):
                    self._discard()
                result = run.collect(row, c)
                if run.committed_seq is None:
                    self._discard()
                    return
                # The previous minute contains all six short windows. As the
                # next minute fills, release the matching prefix one slice at
                # a time, retaining the actual source detail id of each cut.
                end = len(run.block)
                step = cal.DISCOVERY_SECONDS
                if result:
                    previous, self.held = self.held, (*result, detail, self.cuts)
                    self.cuts = []
                    if previous:
                        self._submit(run.process, *previous[:4])
                elif end % step == 0:
                    self.cuts.append(detail)
                    if self.held and run.discovery and run.snapshot[0]["reference"]:
                        (segment, last), batch, _, _, cuts = self.held
                        here = (segment, last - cal.SECONDS + end)
                        self._submit(run.discover, here, batch[end-step:end], cuts[end//step - 1])
            except Exception as exc:
                run.error = str(exc)
                self._discard()
                logging.exception("[photons/nor14] calibration paused after detail commit")

    @staticmethod
    def _blank(profile, row, sensor="high1"):
        return cal.initial(sensor, row, DEFAULT_SEED, pooled=True)

    def _boundary(self, row):
        if self.closed or row.get("campaign") is not None:
            raise ValueError("NOR14 changes require campaign-free live PHOTONS")
        if self.pending and not self.pending.done():
            raise ValueError("NOR14 calibration write in progress; retry shortly")
        if (_drive_startup(row) or row["nor14_alpha"]["status"] != "OK"
                or row["nor12r"]["raw_ns"] is None):
            raise ValueError("Wait for stable DAC ownership and usable paired RAW LAPs")

    def _install(self, run):
        # Only after commit. Older queued rows have different session tokens.
        self._discard()
        self.pending = self.last_detail = self.lookup_image = self.backfill_job = None
        self.loaded = run.snapshot[0]
        self.ambient = self.active = run
        self.error = self.fault = None

    def _requested_lap(self, value):
        """Resolve a named target once, without migrating or fitting its source."""
        if isinstance(value, str):
            source = next((k for k in self.sites if k.lower() == value.lower()), None)
            if source:
                model = self.store.load(source, report_seed=DEFAULT_SEED)
                lap = cal.nor14_grid.baseline_ns(model)
                if lap is None:
                    raise ValueError(f"{source} has no baseline LAP")
                return lap
        try:
            lap = float(str(value))
        except ValueError:
            raise ValueError("Expected lap=PROFILE or lap=NS") from None
        if not math.isfinite(lap) or lap <= 0:
            raise ValueError("LAP must be finite and positive in ns")
        return lap

    def select(self, row, args):
        """Switch both learners together. Each profile owns one training site."""
        with self.lock:
            self._boundary(row)
            if self.error:
                raise ValueError(self.error)
            name = cal.profile_name(args.get("profile"))
            if ("lap" not in args or set(args) - {"profile", "site", "lap", "sensor"} or not isinstance(name, str)
                    or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,31}", name)
                    or name.lower() in (cal.BRACKET_PROFILE.lower(), cal.LEGACY_PROFILE.lower())):
                raise ValueError("Expected profile=NAME lap=PROFILE|NS|FIRST_PAIRED [site=LOCATION] [sensor=q|high1]")
            sensor = str(args["sensor"]).lower() if "sensor" in args else None
            if sensor is not None and sensor not in ("q", "high1"):
                raise ValueError("Expected sensor=q for NOR14-QFI or sensor=high1 for NOR14-HIGH1")
            name = next((k for k in self.sites if k.lower() == name.lower()), name)
            location = self.sites.get(name, args.get("site", SITE))
            if not isinstance(location, str) or not location:
                raise ValueError("Expected a named training location")
            if location.lower() != str(args.get("site", location)).lower():
                raise ValueError(f"{name} is bound to {location}")
            paired = str(args["lap"]).upper() == cal.FIRST_PAIRED
            if paired:
                # The outgoing profile can be incompatible. Bind to the
                # measured capture and drive, independent of its predictions.
                if (row["laser_dac"]["mode"] != "SERVO_Q"
                        or (row.get("nor14_calibration") or {}).get("mode") != "RISE_ONLY"):
                    raise ValueError("FIRST_PAIRED requires 341 mV RISE_ONLY with SERVO-Q")
                cal.require_rise_capture(row, cal.configuration(row))
            created = name not in self.sites
            if name == self.profile:
                model = self.ambient.snapshot[0] if self.ambient else self.loaded
            elif paired and not created:
                # Never migrate a different legacy profile on a rejected request.
                model = self.store.load(name, create=True)
            else:
                model = self._load(name, new=created)
            baseline = cal.nor14_grid.baseline_ns(model) if model else None
            local = model is not None and model.get("reference_policy") == cal.FIRST_PAIRED
            if paired and not created and not local:
                raise ValueError(f"{name} already exists. Use a new profile for FIRST_PAIRED.")
            if local and not paired and baseline is None:
                raise ValueError(f"{name} is awaiting its first paired minute. Use lap=FIRST_PAIRED.")
            lap = baseline if paired else self._requested_lap(args["lap"])
            if baseline is not None and lap != baseline:
                raise ValueError(f"{name} has baseline LAP {baseline!r} ns. Use lap={name} or a new profile.")
            # Each primary has its own crossover evidence. Switching profiles
            # selects the primary without reinterpreting a single learned cell.
            if model and sensor and model["sensor"] != sensor:
                raise ValueError(f"{name} uses sensor={model['sensor']}. Select a matching or new profile.")
            if model and not _matches_profile(row, model):
                raise ValueError(f"Acquisition, comparator or DAC differs from {name}. Select a matching or new profile.")
            initialize = baseline is None and not local
            if name != self.profile or initialize:
                site = self._site(location)
                if evidence({}, site)["reason"] == "NO_SITE":
                    raise ValueError(f"Unknown or invalid training location {location}")
                model = model or self._blank(name, row, sensor or "high1")
                if initialize:
                    model = dict(model, revision=model["revision"] + 1)
                    if paired:
                        model["reference_policy"] = cal.FIRST_PAIRED
                        model["core_algorithm"] = row["photons"]["core"]["algorithm"]
                    else:
                        model["target_ns"] = lap
                run = cal.Run("AUTO", name, model, row)
                sites = {**self.sites, name: location}
                with self.store.database() as conn:
                    # Save the target or reference policy with the selection, before any fit.
                    if initialize:
                        self.store.record(run, model, run.snapshot[1], detail=0, changed=True, conn=conn)
                    settings = json.dumps(dict(profile=name, sites=sites))
                    old = json.dumps(dict(profile=self.profile, sites=self.sites))
                    if conn.execute("UPDATE photons_nor14_selection SET settings=%s WHERE id=1 AND settings=%s",
                                    (settings, old)).rowcount != 1:
                        raise ValueError("Calibration selection changed. Restart PHOTONS.")
                self._install(run)
                if ((paired and initialize) or self.parking.name.lower() != location.lower()
                        or self.site != site):
                    self.parking = Parking(location)
                    self.gate = self.parking.check({}, site, "WAITING_FOR_PHOTONS")
                else:
                    self.gate = dict(self.gate, site=location, pending=False)
                    self.parking.name = location
                self.profile, self.sites, self.site, self.site_error = name, sites, site, None
            return dict(profile=name, site=location, created=created, lap_ns=lap,
                        sensor=model["sensor"], threshold_mv=model["q_settings"]["threshold_mv"],
                        model=nor12r.Q_MODEL if model["sensor"] == "q" else nor12r.HIGH1_MODEL,
                        revision=model["revision"], reference=model["reference"])

    def reset(self, row):
        """Append an empty revision only to the selected profile."""
        with self.lock:
            self._boundary(row)

            # Rebind to the actual acquisition/DAC witness at the command
            # boundary. Do not copy the old reference, curves or Welford sums.
            old = self.store.load(self.profile, create=True)
            model = self._blank(self.profile, row, old["sensor"] if old else "high1")
            if old and old.get("reference_policy") == cal.FIRST_PAIRED:
                if not _matches_profile(row, old):
                    raise ValueError("Drive or acquisition changed. Use a new FIRST_PAIRED profile.")
                model["reference_policy"] = cal.FIRST_PAIRED
                model["core_algorithm"] = old["core_algorithm"]
            elif old and "target_ns" in old:
                model["target_ns"] = old["target_ns"]
            previous = old["revision"] if old else 0
            model["revision"] = previous + 1
            run = cal.Run("AUTO", self.profile, model, row)
            report = run.snapshot[1]
            report.update(reset_from_revision=previous, reset_observed_sequence=row["sequence"])
            # This revision is an operator action, not a fit from a detail row.
            # Zero is reserved for that provenance in the calibration table.
            self.store.record(run, model, report, detail=0, changed=True)

            self._install(run)
            self.gate = self.parking.check({}, self.site, "WAITING_FOR_PHOTONS")
            return dict(profile=run.profile, previous_revision=previous,
                        revision=model["revision"], session=run.token,
                        reference=None, seed=model["seed"], gate=self.gate.copy())

    def backfill(self, args):
        """Command boundary under the campaign lock. Only a preview token can write."""
        with self.lock:
            run = self.ambient
            if (self.closed or self.error or not run or run.error or self.active is not run
                    or run.mode != "AUTO" or not run.snapshot[0]["reference"]):
                raise ValueError("Backfill requires live AUTO with an established reference")
            current = run.snapshot[0]
            job = self.backfill_job
            if not args or args in ({"offsets": "1"}, {"offsets": 1}):
                if args and "b_evidence" in current:
                    raise ValueError("Filled offsets already active and refining automatically")
                if args and self.pending and not self.pending.done():
                    raise ValueError("Calibration write in progress. Retry shortly.")
                if job and not job.future.done():
                    raise ValueError("A NOR14 history scan is already running")
                token = uuid.uuid4().hex
                # Keep the serial live writer and the command socket free during the scan.
                current = dict(run.snapshot[0], profile=run.profile)
                if args:
                    future = self.reader.submit(nor14_history.preview_offsets, self.store.database,
                                                current, token, run.token, run.offset_shadow)
                else:
                    future = self.reader.submit(nor14_history.preview, self.store.database, current, token)
                self.backfill_job = SimpleNamespace(token=token, session=run.token, base=current,
                                                    future=future, receipt=None)
                return dict(state="SCANNING", token=token)
            if set(args) not in ({"status"}, {"apply"}):
                raise ValueError("Expected no arguments, offsets=1, status=TOKEN or apply=TOKEN")
            token = args.get("apply", args.get("status"))
            if (not job or token != job.token or job.session != run.token
                    or job.base["reference"] != current["reference"]
                    or job.base["settings"] != current["settings"]):
                raise ValueError("Unknown or stale NOR14 preview. Generate a new preview.")
            if job.receipt:
                return job.receipt
            if not job.future.done():
                if "apply" in args:
                    raise ValueError("Wait for the NOR14 preview to finish")
                return dict(state="SCANNING", token=job.token)
            plan = job.future.result()
            if "status" in args:
                return {k: v for k, v in plan.items() if k != "history"}
            if self.pending and not self.pending.done():
                raise ValueError("NOR14 calibration write in progress. Retry this token shortly.")
            if run.error:
                raise ValueError(run.error)

            # The writer publishes without taking this lock. Read its latest
            # snapshot only after the pending write has completed. No further
            # submission can occur inside this command boundary.
            current, report = run.snapshot
            model, receipt = nor14_history.merge(current, plan, run.offset_shadow)
            if receipt["state"] == "SAVED":
                # A maintenance revision has its own audit record and no
                # precision source detail. Do not restart the live session.
                audit = SimpleNamespace(profile=run.profile, token=job.token, mode="BACKFILL",
                                        campaign=run.campaign)
                self.store.record(audit, model, dict(receipt, mode=audit.mode, session=job.token),
                                  detail=0, changed=True)
                run.snapshot = model, dict(report, revision=model["revision"])
                self.loaded = model
            job.receipt = receipt
            return receipt

    def info(self, args=None):
        if args:
            if args in ({"profiles": "1"}, {"profiles": 1}):
                with self.lock:
                    return dict(profile=self.profile, sites=self.sites.copy())
            if set(args) == {"session"}:
                return self.store.report(args["session"])
            if set(args) - {"profile", "revision"} or "profile" not in args:
                raise ValueError("expected profile=NAME [revision=N] or session=ID")
            revision = int(args["revision"]) if "revision" in args else None
            return cal.describe(self.store.load(args["profile"], revision))
        with self.lock:
            if self.active:
                result = self.active.info()
                bg = (result["latest"] or {}).get("background")
                if bg:
                    result["background"] = self._progress(self.ambient) if bg["session"] else bg
            else:
                result = dict(mode=self.fault["mode"] if self.fault else "AUTO",
                              profile=self.profile, policy=cal.POLICY, seed=DEFAULT_SEED,
                              error=self.gate.get("error") or self.error)
                if self.fault:
                    result.update(latest=self.fault, campaign=self.fault["campaign"], profile=self.fault["profile"])
                if self.loaded and not result["error"]:
                    result.update(model=cal.describe(self.loaded), revision=self.loaded["revision"])
            result["gate"] = dict(self.gate, pending=self.held is not None
                                  and self.gate["reason"] == "LEARNING")
            if self.site_error:
                result["site_error"] = self.site_error
            return result

    def close(self):
        with self.lock:
            self.closed = True
            self._discard()
        self.writer.shutdown(wait=True)
        self.reader.shutdown(wait=True)
