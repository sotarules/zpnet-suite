"""Pi-owned scatter of published one-second LAP means, not individual races.

Prefix integer moments retain exact expiration arithmetic at femtosecond
resolution. Short windows use second endpoints; long windows use the same
minute grid (1, 61, 121, ...) as the firmware LAP mean buckets.
"""
import math
from typing import NamedTuple

from zpnet.processes.photons.nor14_calibration import DEFAULT_PROFILE, LEGACY_PROFILE
from zpnet.processes.photons.nor12r import B_SCHEMA, HIGH1_MODEL, NOR15_MODEL, Q_SCHEMA, RAW_SCHEMA, RISE_ONLY, race_adjustment_fs


WINDOWS = (("1_sec", 1), ("60_sec", 60), ("10_min", 600),
           ("60_min", 3600), ("8_hour", 28800), ("24_hour", 86400))
SECOND_RING_SPAN = 600
MINUTE_RING_SPAN = 86400
SCHEMA = "PI_PHOTONS_LAP_SCATTER_V1"
LEGACY_CHECKPOINT = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V1"
CHECKPOINT_SCHEMA = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V2"
B_CHECKPOINT = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V3"
Q_CHECKPOINT_V4 = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V4"
Q_CHECKPOINT_V5 = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V5"
Q_CHECKPOINT_V6 = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V6"
Q_CHECKPOINT = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V7"
# Counters appended to the prefix rings since each earlier Q checkpoint.
_Q_ADDITIONS = {Q_CHECKPOINT_V4: ("interpolated_seconds", "clamped_seconds", "provisional_seconds"),
                Q_CHECKPOINT_V5: ("clamped_seconds", "provisional_seconds"),
                Q_CHECKPOINT_V6: ("provisional_seconds",)}
# Equal-second N/sum/squares, then a *race-weighted* additive correction.
ZERO = (0, 0, 0, 0)
# B replaces the additive correction with normalized race sum and count.
B_ZERO = (0, 0, 0, 0, 0)


class _QPrefix(NamedTuple):
    """One shared expiration cut for both the live and calibrated-only means."""
    n: int = 0
    total: int = 0
    squares: int = 0
    weighted: int = 0
    pairs: int = 0
    applied_seconds: int = 0
    applied_weighted: int = 0
    applied_pairs: int = 0
    unavailable_seconds: int = 0
    raw_n: int = 0
    raw_total: int = 0
    raw_squares: int = 0
    revision: int | str | None = None
    before_revision: int = 0
    interpolated_seconds: int = 0
    clamped_seconds: int = 0
    provisional_seconds: int = 0

    def advance(self, lap):
        # RAW may be present even when there are no usable edge pairs.
        raw = lap["raw_ns"]
        r = round(raw * 1_000_000) if raw is not None else 0
        applied = lap["source"] == "APPLIED"
        unavailable = lap["source"] == "UNAVAILABLE"
        value = 0 if unavailable else round(lap["lap_ns"] * 1_000_000)
        pairs = lap["n"]
        weighted = value * pairs
        # Bookends can predate a campaign pin. Remember how many calibrated
        # seconds preceded the most recent run of one revision. A window
        # containing any earlier applied second spans multiple revisions.
        revision = lap.get("revision") if applied else self.revision
        # Keep old checkpoint identities numeric for the original profile.
        if applied and lap.get("profile") not in (None, DEFAULT_PROFILE, LEGACY_PROFILE):
            revision = f"{lap['profile']}:{revision}"
        before_revision = self.applied_seconds if revision != self.revision else self.before_revision
        return _QPrefix(
            self.n + (not unavailable), self.total + value, self.squares + value * value,
            self.weighted + weighted, self.pairs + pairs,
            self.applied_seconds + applied, self.applied_weighted + (weighted if applied else 0),
            self.applied_pairs + (pairs if applied else 0), self.unavailable_seconds + unavailable,
            self.raw_n + (raw is not None), self.raw_total + r, self.raw_squares + r * r,
            revision, before_revision, self.interpolated_seconds + (lap["source"] == "INTERPOLATED"),
            self.clamped_seconds + (lap["source"] == "CLAMPED"),
            self.provisional_seconds + (lap["source"] == "PROVISIONAL"))

    def coverage(self, before, span):
        count = self.n - before.n
        applied = self.applied_seconds - before.applied_seconds
        unavailable = self.unavailable_seconds - before.unavailable_seconds
        pairs = self.applied_pairs - before.applied_pairs
        total = self.applied_weighted - before.applied_weighted
        revision = self.revision if applied else None
        if before.applied_seconds < self.before_revision:
            revision = "MIXED"
        elif isinstance(revision, str):
            revision = int(revision.rsplit(":", 1)[1])
        interpolated = self.interpolated_seconds - before.interpolated_seconds
        clamped = self.clamped_seconds - before.clamped_seconds
        provisional = self.provisional_seconds - before.provisional_seconds
        return dict(applied_seconds=applied, interpolated_seconds=interpolated, clamped_seconds=clamped,
                    provisional_seconds=provisional,
                    fixed_seconds=count - applied - interpolated - clamped - provisional,
                    applied_revision=revision,
                    unavailable_seconds=unavailable, missing_seconds=span - count - unavailable,
                    applied_sample_count=pairs,
                    applied_mean_lap_ns=total / (1_000_000 * pairs) if pairs else None)


Q_ZERO = _QPrefix()
_ZEROS = {None: ZERO, B_SCHEMA: B_ZERO, Q_SCHEMA: Q_ZERO}
_CHECKPOINTS = {None: CHECKPOINT_SCHEMA, B_SCHEMA: B_CHECKPOINT, Q_SCHEMA: Q_CHECKPOINT}


def _minute_at_or_after(update):
    return update + (1 - update) % 60


def lap_scatter_identity(canonical):
    instrument = canonical["photons"]
    stats = instrument["stats"]
    identity = {"sequence": canonical["sequence"], "update_count": stats["update_count"],
                "reset_count": stats["reset_count"], "acquisition_id": stats["acquisition_id"],
                "model_id": instrument["voltage_normalization"]["model_id"]}
    schema = canonical.get("nor12r", {}).get("schema")
    if schema in (B_SCHEMA, Q_SCHEMA):
        identity["pi_model"] = schema
        if canonical["nor12r"].get("model") == HIGH1_MODEL:
            identity["axis"] = "high1"
        elif canonical["nor12r"].get("model") == NOR15_MODEL:
            identity["axis"] = f"nor15-{canonical['nor12r']['revision']}"
        if canonical["nor12r"].get("policy") == RISE_ONLY:
            identity["axis"] = f"{identity.get('axis', 'q')}/rise-only"
        dac = canonical.get("laser_dac") or {}
        if "threshold_mv" in dac:
            identity["threshold_mv"] = dac["threshold_mv"]
        if dac.get("mode") == "SERVO_Q":
            identity["axis"] = f"{identity.get('axis', 'q')}/servo-q/{float(dac['servo_target_q'])!r}"
        elif dac.get("mode") == "SERVO":
            # Refill at a new setpoint, never on the individual DAC corrections.
            identity["axis"] = f"{identity.get('axis', 'q')}/servo/{float(dac['servo_target_mv'])!r}"
    return identity


class LapScatter:
    """One state owner. Campaign boundaries never reset the instrument windows."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.identity = None
        self.origin = None
        self.current = ZERO
        self.seconds = {}
        self.minutes = {}

    def rollback_image(self):
        # Each update replaces identity and current. Gap filling and expiry
        # change the maps, whose prefix values are immutable integer tuples.
        return dict(vars(self), seconds=self.seconds.copy(), minutes=self.minutes.copy())

    @property
    def is_b(self):
        return self.identity is not None and self.identity.get("pi_model") == B_SCHEMA

    @property
    def is_q(self):
        return self.identity is not None and self.identity.get("pi_model") == Q_SCHEMA

    @staticmethod
    def _expire(endpoints, oldest):
        while endpoints and next(iter(endpoints)) < oldest:
            del endpoints[next(iter(endpoints))]

    def _advance_gap(self, first_missing, update):
        # A surviving producer can advance while the Pi restarts. A missing
        # second ages the windows but contributes no sample to N, sum or
        # sum of squares. Keep the unchanged prefix at each expiration cut,
        # bounded by the two rings even after a multi-day outage.
        for cut in range(max(first_missing, update - SECOND_RING_SPAN), update):
            self.seconds[cut] = self.current
        first = _minute_at_or_after(max(first_missing, update - MINUTE_RING_SPAN))
        for cut in range(first, update, 60):
            self.minutes[cut] = self.current

    def ingest(self, canonical):
        identity = lap_scatter_identity(canonical)
        update = identity["update_count"]
        previous = self.identity
        if (previous is None or update <= previous["update_count"]
                or identity.get("pi_model") != previous.get("pi_model")
                or identity.get("axis") != previous.get("axis")
                or identity.get("threshold_mv") != previous.get("threshold_mv")
                or identity["sequence"] - previous["sequence"] != update - previous["update_count"]
                or any(identity[key] != previous[key]
                       for key in ("reset_count", "acquisition_id", "model_id"))):
            # Only the same statistics epoch with matching forward counters
            # can continue the published population.
            self.reset()
            self.origin = update - 1
            self.current = self.seconds[self.origin] = _ZEROS[identity.get("pi_model")]
        elif update > previous["update_count"] + 1:
            self._advance_gap(previous["update_count"] + 1, update)
        self.identity = identity
        flight = canonical["photons"]["race"]["flight_ns"]
        if self.is_q:
            self.current = self.current.advance(canonical["nor12r"])
        elif flight["n"] and (not self.is_b or canonical["nor12r"]["lap_ns"] is not None):
            mean = canonical["nor12r"]["lap_ns"] if "nor12r" in canonical else flight["mean"]
            value = round(mean * 1_000_000)
            n, total, squares = self.current[:3]
            if self.is_b:
                weighted, races = self.current[3:]
                tail = (weighted + value * flight["n"], races + flight["n"])
            else:
                tail = (self.current[3] + race_adjustment_fs(canonical),)
            self.current = (n + 1, total + value, squares + value * value, *tail)
        self.seconds[update] = self.current
        if update % 60 == 1:
            self.minutes[update] = self.current
        self._expire(self.seconds, update - SECOND_RING_SPAN)
        self._expire(self.minutes, update - MINUTE_RING_SPAN)
        return self._surface()

    def _window(self, span, raw=False):
        update = self.identity["update_count"]
        target = update - span
        # A Pi-only model can begin in the middle of a producer minute.
        # Align the OLD edge before clipping it to this model's origin.
        if span > SECOND_RING_SPAN and target > (0 if self.is_b or self.is_q else self.origin):
            target = _minute_at_or_after(target)
        start = max(self.origin, target)
        before = self._prefix(start)
        if raw:
            n = self.current.raw_n - before.raw_n
            total = self.current.raw_total - before.raw_total
            squares = self.current.raw_squares - before.raw_squares
        else:
            n, total, squares = (a - b for a, b in zip(self.current[:3], before))
        sd = math.sqrt((n * squares - total * total) / (n * (n - 1))) / 1000 if n > 1 else None
        result = {"n": n, "start_after_update_count": start, "end_update_count": update,
                  "span_seconds": update - start,
                  "mean_ns": total / (n * 1_000_000) if n else None,
                  "sd_ps": sd, "se_ps": sd / math.sqrt(n) if n > 1 else None}
        if self.is_q and not raw:
            result.update(self.current.coverage(before, update - start))
        return result

    def _surface(self):
        result = {"schema": SCHEMA, "population": "PUBLISHED_ONE_SECOND_LAP_MEANS",
                  "windows": {key: self._window(span) for key, span in WINDOWS}}
        if self.is_q:
            result["raw_windows"] = {key: self._window(span, raw=True) for key, span in WINDOWS}
        return result

    def _prefix(self, cut):
        if cut <= self.origin:
            return _ZEROS[self.identity.get("pi_model")]
        if cut >= self.identity["update_count"]:
            return self.current
        # An hour's old edge is a minute anchor beyond the 601 second cuts.
        ring = self.seconds if cut in self.seconds else self.minutes
        return ring[cut]

    def correction_between(self, start, end):
        """Legacy race-weighted correction at a missed START, before ingest."""
        return self._prefix(end)[3] - self._prefix(start)[3]

    def _b_bucket(self, start, end):
        before, after = self._prefix(start), self._prefix(end)
        races = after[4] - before[4]
        if not races:
            return None
        return {"sample_count": races, "mean_lap_ns": (after[3] - before[3]) / (1_000_000 * races)}

    def b_mean_between(self, start, end):
        """Use only the actual B races at the missed campaign boundary."""
        bucket = self._b_bucket(start, end)
        return bucket["mean_lap_ns"] if bucket else None

    def q_bucket_between(self, start, end):
        """Pair-weighted population after start through end, including any gaps."""
        before, after = self._prefix(start), self._prefix(end)
        pairs = after.pairs - before.pairs
        span = max(0, end - max(self.origin, start))
        return dict(sample_count=pairs, span_seconds=span,
                    mean_lap_ns=(after.weighted - before.weighted) / (1_000_000 * pairs) if pairs else None,
                    **after.coverage(before, span))

    def corrected_buckets(self, canonical):
        """Use the producer's exact anchors, not scatter N.

        B uses its own race count. Q uses the measured paired population.
        Only legacy NOR12R included unseen races at their RAW values.
        """
        stats = canonical["photons"]["stats"]
        if canonical.get("nor12r", {}).get("schema") == RAW_SCHEMA:
            # Do not reconstruct or re-round firmware means after a Pi gap.
            return {k: v.copy() if v else v for k, v in stats["lap_buckets"].items()}
        result = {}
        for key, bucket in stats["lap_buckets"].items():
            if not bucket:
                result[key] = bucket
                continue
            anchor = 0 if key == "total" else stats["rolling_ppb_checkpoint"][key]["anchor"]["sequence"]
            if self.is_q:
                result[key] = self.q_bucket_between(anchor, self.identity["update_count"])
                continue
            if self.is_b:
                result[key] = self._b_bucket(anchor, self.identity["update_count"])
                continue
            delta = self.current[3] - self._prefix(anchor)[3]
            result[key] = {**bucket, "mean_lap_ns": bucket["mean_lap_ns"] +
                           delta / (1_000_000 * bucket["sample_count"])}
        return result

    def checkpoint(self):
        # Only the recovery singleton gets the bounded prefix rings. Every
        # campaign_detail row gets the six small statistical surfaces instead.
        schema = _CHECKPOINTS[self.identity.get("pi_model")]
        return {"schema": schema, "identity": dict(self.identity),
                "origin": self.origin, "current": list(self.current),
                "seconds": [[i, *moments] for i, moments in self.seconds.items()],
                "minutes": [[i, *moments] for i, moments in self.minutes.items()]}

    def restore(self, canonical, image):
        self.reset()
        if canonical is None or "lap_scatter" not in canonical:
            if image is not None:
                raise ValueError("LAP scatter checkpoint has no owning publication")
            return  # Earlier software has no observed scatter history to restore.
        legacy = image is not None and image["schema"] == LEGACY_CHECKPOINT and "nor12r" not in canonical
        identity = lap_scatter_identity(canonical)
        schema = _CHECKPOINTS[identity.get("pi_model")]
        additions = _Q_ADDITIONS.get(image["schema"], ()) if schema == Q_CHECKPOINT and image else ()
        if (image is None or not (legacy or additions or image["schema"] == schema)
                or image["identity"] != identity):
            raise ValueError("LAP scatter recovery identity mismatch")
        self.identity = dict(image["identity"])
        self.origin = image["origin"]
        suffix = (0,) if legacy else (0,) * len(additions)

        def unpack(values):
            values = tuple(values) + suffix
            return _QPrefix._make(values) if schema == Q_CHECKPOINT else values

        self.current = unpack(image["current"])
        self.seconds = {row[0]: unpack(row[1:]) for row in image["seconds"]}
        self.minutes = {row[0]: unpack(row[1:]) for row in image["minutes"]}
        surface = self._surface()
        buckets = self.corrected_buckets(canonical) if "nor12r" in canonical else None
        if additions:
            # Compare against the original publication without rewriting history.
            for item in (*surface["windows"].values(), *buckets.values()):
                if item:
                    for key in additions:
                        del item[key]
        if surface != canonical["lap_scatter"]:
            raise ValueError("LAP scatter recovery population mismatch")
        if "nor12r" in canonical and buckets != canonical["nor12r"]["lap_buckets"]:
            raise ValueError("Pi rolling LAP recovery mismatch")
