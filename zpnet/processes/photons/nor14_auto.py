"""PHOTONS policy. Only committed, parked, campaign-free minutes can teach.

Live predictions never wait for PostgreSQL. A campaign owns a reference to
an immutable revision, even across a restart or a hot campaign change.
"""
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import threading
from types import SimpleNamespace
import uuid

from zpnet.processes.photons import nor14_calibration as cal, nor14_history
from zpnet.processes.photons.nor14_site import MAX_CONTEXT_MS, MAX_MPH, RADIUS_M, evidence


SITE = "Peninsula"
DWELL_SECONDS = 300
RESTART_SECONDS = 60
DEFAULT_SEED = .33


def _pinned_revision(pin):
    # Revision numbers (including zero) are local to the acquisition profile.
    if not pin or (pin["profile"], pin["seed"], pin["policy"]) != (
            cal.DEFAULT_PROFILE, DEFAULT_SEED, cal.POLICY):
        raise ValueError("missing or incompatible NOR14 campaign pin")
    if pin.get("error"):
        raise ValueError(pin["error"])
    revision = pin["revision"]
    if type(revision) is not int or revision < 0:
        raise ValueError("invalid NOR14 campaign revision")
    return revision


def _drive_startup(row):
    # NOR12 runs before calibration, but laser_dac is the ingress witness.
    return (row["laser_dac"]["mode"] == "MANUAL"
            and (row.get("nor12") or {}).get("status") in ("WAITING", "WARMUP", "SETTLING"))


def _lookup_owner(row, offset=0):
    return dict(campaign=cal.campaign_key(row), pin=dict(row["campaign"]["nor14_pin"]),
                acquisition_id=row["photons"]["stats"]["acquisition_id"],
                epoch=list(cal.epoch(row)), sequence=row["sequence"] + offset,
                update=row["photons"]["stats"]["update_count"] + offset)


class Parking:
    """Count verified stationary seconds, with one bounded handoff at restart."""

    def __init__(self):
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
                (ph.get("recovery") or {}).get("generation"))

    def restore(self, row, site, model):
        """Stage earned dwell from the last committed AUTO observation only."""
        self.reset()
        c = (row or {}).get("nor14_calibration") or {}
        gate = c.get("gate") or {}
        seconds = gate.get("dwell_s")
        if (c.get("mode") != "AUTO" or row.get("campaign") is not None
                or c.get("profile") != cal.DEFAULT_PROFILE or gate.get("site") != SITE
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
                return dict(g, site=SITE, reason=hold, dwell_s=0, required_s=DWELL_SECONDS, pending=False)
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
        return dict(g, site=SITE, reason=reason, dwell_s=min(elapsed, DWELL_SECONDS),
                    required_s=DWELL_SECONDS, pending=False)


class Automatic:
    def __init__(self, database):
        self.store = cal.Store(database)
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="nor14")
        self.reader = ThreadPoolExecutor(max_workers=1, thread_name_prefix="nor14_history")
        self.backfill_job = None
        self.lock = threading.RLock()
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

    def startup(self):
        """Load once after SYSTEM is ready and before campaign recovery."""
        try:
            model = self.store.load(cal.DEFAULT_PROFILE, create=True)
            if model and model["seed"] != DEFAULT_SEED:
                raise ValueError(f"{cal.DEFAULT_PROFILE} requires seed 0.33")
            if model and model["schema"] == cal.Q_SCHEMA:
                pooled = cal.pool_model(model)
                run = SimpleNamespace(profile=cal.DEFAULT_PROFILE, token=uuid.uuid4().hex,
                                      mode="MIGRATION", campaign=[None, 0, None])
                self.store.record(run, pooled, dict(session=run.token, profile=run.profile,
                    mode=run.mode, revision=pooled["revision"], pooled_from_revision=model["revision"]),
                    detail=0, changed=True)
                model = pooled
            self.loaded, self.error = model, None
        except Exception as exc:
            self.error = str(exc)
            logging.exception("[photons/nor14] cannot load %s", cal.DEFAULT_PROFILE)
        try:
            with self.store.database() as conn:
                rows = conn.execute("SELECT payload FROM locations WHERE lower(location)=lower(%s)",
                                    (SITE,)).fetchall()
            if len(rows) == 1:
                value = rows[0][0]
                self.site = json.loads(value) if isinstance(value, str) else value
            elif rows:
                self.site_error = "Ambiguous Peninsula location"
        except Exception as exc:
            self.site_error = str(exc)
            logging.exception("[photons/nor14] cannot look up Peninsula")
        self.gate = self.parking.check({}, self.site, "WAITING_FOR_PHOTONS")

    def pin(self):
        """Command boundary. Capture a *committed* version, never a pending fit."""
        with self.lock:
            model = self.ambient.snapshot[0] if self.ambient else self.loaded
            revision = model["revision"] if model else 0
            if revision:
                # At most one closing and one opening campaign can coexist.
                # Already selected runs also own their immutable snapshots.
                self.pins[revision] = model
                while len(self.pins) > 2:
                    del self.pins[next(iter(self.pins))]
            pin = dict(profile=cal.DEFAULT_PROFILE, revision=revision, seed=DEFAULT_SEED,
                       policy=cal.POLICY, lookup=cal.nor14_grid.POLICY)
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
            revision = _pinned_revision(pin)
            if revision and revision not in self.pins:
                model = self.store.load(cal.DEFAULT_PROFILE, revision)
                if model["revision"] != revision or model["seed"] != DEFAULT_SEED:
                    raise ValueError("incompatible pinned revision")
                self.pins[revision] = model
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
            self.parking.restore(row, self.site, self.loaded)
            self._discard()
            self.active = None
            image = (scatter or {}).get("nor14_lookup")
            if image and image["owner"] != _lookup_owner(row):
                raise ValueError("NOR14 lookup checkpoint owner mismatch")
            self.lookup_image = image

    def _select(self, row):
        previous = self.active
        campaign = row.get("campaign")
        if campaign is not None:
            revision = _pinned_revision(campaign.get("nor14_pin"))
            model = self.pins.get(revision)
            if revision and not model:
                raise ValueError(f"unavailable pinned NOR14 revision {revision}")
            if not (self.active and self.active.mode == "FROZEN"
                    and self.active.campaign == cal.campaign_key(row)
                    and self.active.snapshot[0]["revision"] == revision):
                model = model or cal.initial("q", row, DEFAULT_SEED,
                    pooled=campaign["nor14_pin"].get("calibration_schema") == cal.POOLED_SCHEMA)
                self.active = cal.Run("FROZEN", cal.DEFAULT_PROFILE, model, row)
        else:
            if self.error:
                raise ValueError(self.error)
            if self.ambient is None:
                model = self.loaded or cal.initial("q", row, DEFAULT_SEED, pooled=True)
                self.ambient = cal.Run("AUTO", cal.DEFAULT_PROFILE, model, row)
            if self.active is not self.ambient:
                self.active = self.ambient
                self.active.reset_live()
                self.active.last = None
        run = self.active
        model = run.snapshot[0]
        settings = cal.configuration(row)
        if settings != model["settings"]:
            raise ValueError(
                f"acquisition or DAC differs from {cal.DEFAULT_PROFILE}: "
                f"expected={model['settings']!r}, observed={settings!r}"
            )
        if cal.epoch(row) != run.epoch:
            run.reset_live()
            run.epoch = cal.epoch(row)
        # A live START, STOP or flash cut can change the table, but the two
        # trailing input windows still describe the same physical signal.
        # Transfer only the directional observations. Look up both weights
        # afresh in the selected model. Training stays private to AUTO.
        if (previous is not None and previous is not run and previous.epoch == run.epoch
                and previous.snapshot[0]["settings"] == model["settings"]
                and previous.last == (row["sequence"] - 1, row["photons"]["stats"]["update_count"] - 1)):
            run.primary.restore(previous.primary.checkpoint())
            run.voltage.restore(previous.voltage.checkpoint())
        return run

    def apply(self, row):
        """Called only in the admitted live path, after campaign decoration."""
        fixed = row["nor14_alpha"]
        science = row.get("campaign") is not None
        with self.lock:
            image, self.lookup_image = self.lookup_image, None
            drive_startup = _drive_startup(row)
            try:
                if drive_startup:
                    raise RuntimeError("Awaiting NOR12 DAC ownership at fragment ingress")
                run = self._select(row)
                if image and science and image["owner"] == _lookup_owner(row, -1):
                    run.primary.restore(image["q"])
                    run.voltage.restore(image["high1"])
                    run.segment = image["segment"]
                run.decorate(row)
                c = row["nor14_calibration"]
                hold = None
                if science:
                    # Coverage is observable in the field. A change of LAP
                    # there is not a stationary calibration error.
                    run.note_coverage(c)
                    hold = "SCIENCE"
                elif run.error:
                    hold = "STORAGE_ERROR"
                elif c["status"] in ("HEALTH", "PAIRS", "FAULT") or c["high1"]["status"] == "ADC":
                    hold = c["status"]
                self.gate = self.parking.check(row, self.site, hold)
                self.gate["pending"] = self.held is not None and self.gate["reason"] == "LEARNING"
                c["gate"] = self.gate
                run.latest = c
                self.fault = None
            except Exception as exc:
                # Incompatible settings and unavailable pins have no authority
                # over RAW or the seed preview. Never switch to a newer model.
                self.active = None
                status = "STARTUP" if drive_startup else "FAULT"
                hold = "SCIENCE" if science else ("STARTUP" if drive_startup else "HOLD")
                self.gate = self.parking.check(row, self.site, hold)
                self.gate["error"] = str(exc)
                row["nor14_alpha"] = fixed
                self.fault = row["nor14_calibration"] = dict(
                    session=None, campaign=cal.campaign_key(row),
                    mode="FROZEN" if science else "AUTO", profile=cal.DEFAULT_PROFILE,
                    schema=cal.POOLED_SCHEMA, policy=cal.POLICY, seed=DEFAULT_SEED, revision=None,
                    gate=self.gate, status=status, direction=cal.POOLED, sensor="q",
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
            c = row.get("nor14_calibration") or {}
            if (self.closed or not run or run.error or row.get("campaign") is not None
                    or c.get("session") != run.token or c["gate"]["reason"] != "LEARNING"):
                self._discard()
                return
            try:
                if self.last_detail is not None and detail <= self.last_detail:
                    self._discard()
                    return
                self.last_detail = detail
                if run.committed_seq != (c["segment"], row["sequence"] - 1):
                    self._discard()
                result = run.collect(row)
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

    def reset(self, row):
        """Operator boundary: append an empty revision, retain every prior model.

        Unlike normal live prediction, this explicit maintenance command holds
        the calibration lock through its durable commit. No learner can be
        submitted or campaign pin captured during the cut.
        """
        with self.lock:
            if self.closed or row.get("campaign") is not None:
                raise ValueError("NOR14 reset requires campaign-free live PHOTONS")
            if self.pending and not self.pending.done():
                raise ValueError("NOR14 calibration write in progress; retry shortly")
            if (_drive_startup(row) or row["nor14_alpha"]["status"] != "OK"
                    or row["nor12r"]["raw_ns"] is None):
                raise ValueError("Wait for stable DAC ownership and usable paired RAW LAPs")

            # Rebind to the actual acquisition/DAC witness at the command
            # boundary. Do not copy the old reference, curves or Welford sums.
            model = cal.initial("q", row, DEFAULT_SEED, pooled=True)
            old = self.store.load(cal.DEFAULT_PROFILE, create=True)
            previous = old["revision"] if old else 0
            model["revision"] = previous + 1
            run = cal.Run("AUTO", cal.DEFAULT_PROFILE, model, row)
            report = run.snapshot[1]
            report.update(reset_from_revision=previous, reset_observed_sequence=row["sequence"])
            # This revision is an operator action, not a fit from a detail row.
            # Zero is reserved for that provenance in the calibration table.
            self.store.record(run, model, report, detail=0, changed=True)

            # Only after durable commit. Queued pre-reset rows have different
            # session tokens and cannot enter the fresh learner.
            self._discard()
            self.pending = self.last_detail = self.lookup_image = None
            self.loaded = model
            self.ambient = self.active = run
            self.backfill_job = None
            self.error = self.fault = None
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
                if args:
                    current = run.snapshot[0]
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
            if set(args) == {"session"}:
                return self.store.report(args["session"])
            if set(args) - {"profile", "revision"} or "profile" not in args:
                raise ValueError("expected profile=NAME [revision=N] or session=ID")
            revision = int(args["revision"]) if "revision" in args else None
            return cal.describe(self.store.load(args["profile"], revision))
        with self.lock:
            if self.active:
                result = self.active.info()
            else:
                result = dict(mode="FROZEN" if self.gate["reason"] == "SCIENCE" else "AUTO",
                              profile=cal.DEFAULT_PROFILE, policy=cal.POLICY, seed=DEFAULT_SEED,
                              error=self.gate.get("error") or self.error)
                if self.fault:
                    result.update(latest=self.fault, campaign=self.fault["campaign"])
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
