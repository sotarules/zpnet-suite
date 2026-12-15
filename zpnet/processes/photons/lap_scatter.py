"""Pi-owned scatter of published one-second LAP means, not individual races.

Prefix integer moments retain exact expiration arithmetic at femtosecond
resolution. Short windows use second endpoints; long windows use the same
minute grid (1, 61, 121, ...) as the firmware LAP mean buckets.
"""
import math


WINDOWS = (("1_sec", 1), ("60_sec", 60), ("10_min", 600),
           ("60_min", 3600), ("8_hour", 28800), ("24_hour", 86400))
SECOND_RING_SPAN = 600
MINUTE_RING_SPAN = 86400
SCHEMA = "PI_PHOTONS_LAP_SCATTER_V1"
CHECKPOINT_SCHEMA = "PI_PHOTONS_LAP_SCATTER_CHECKPOINT_V1"
ZERO = (0, 0, 0)


def _minute_at_or_after(update):
    return update + (1 - update) % 60


def lap_scatter_identity(canonical):
    instrument = canonical["photons"]
    stats = instrument["stats"]
    return {"sequence": canonical["sequence"], "update_count": stats["update_count"],
            "reset_count": stats["reset_count"], "acquisition_id": stats["acquisition_id"],
            "model_id": instrument["voltage_normalization"]["model_id"]}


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
                or identity["sequence"] - previous["sequence"] != update - previous["update_count"]
                or any(identity[key] != previous[key]
                       for key in ("reset_count", "acquisition_id", "model_id"))):
            # Only the same statistics epoch with matching forward counters
            # can continue the published population.
            self.reset()
            self.origin = update - 1
            self.seconds[self.origin] = ZERO
        elif update > previous["update_count"] + 1:
            self._advance_gap(previous["update_count"] + 1, update)
        self.identity = identity
        flight = canonical["photons"]["race"]["flight_ns"]
        if flight["n"]:
            value = round(flight["mean"] * 1_000_000)
            n, total, squares = self.current
            self.current = (n + 1, total + value, squares + value * value)
        self.seconds[update] = self.current
        if update % 60 == 1:
            self.minutes[update] = self.current
        self._expire(self.seconds, update - SECOND_RING_SPAN)
        self._expire(self.minutes, update - MINUTE_RING_SPAN)
        return self._surface()

    def _window(self, span):
        update = self.identity["update_count"]
        target = update - span
        if target <= self.origin:
            start, before = self.origin, ZERO
        elif span <= SECOND_RING_SPAN:
            start = target
            before = self.seconds[start]
        else:
            # Firmware keeps the first endpoint of each producer minute and
            # selects the first endpoint at or after its requested start.
            start = _minute_at_or_after(target)
            before = self.minutes[start]
        n, total, squares = (a - b for a, b in zip(self.current, before))
        sd = math.sqrt((n * squares - total * total) / (n * (n - 1))) / 1000 if n > 1 else None
        return {"n": n, "start_after_update_count": start, "end_update_count": update,
                "span_seconds": update - start,
                "mean_ns": total / (n * 1_000_000) if n else None,
                "sd_ps": sd, "se_ps": sd / math.sqrt(n) if n > 1 else None}

    def _surface(self):
        return {"schema": SCHEMA, "population": "PUBLISHED_ONE_SECOND_LAP_MEANS",
                "windows": {key: self._window(span) for key, span in WINDOWS}}

    def checkpoint(self):
        # Only the recovery singleton gets the bounded prefix rings. Every
        # campaign_detail row gets the six small statistical surfaces instead.
        return {"schema": CHECKPOINT_SCHEMA, "identity": dict(self.identity),
                "origin": self.origin, "current": list(self.current),
                "seconds": [[i, *moments] for i, moments in self.seconds.items()],
                "minutes": [[i, *moments] for i, moments in self.minutes.items()]}

    def restore(self, canonical, image):
        self.reset()
        if canonical is None or "lap_scatter" not in canonical:
            if image is not None:
                raise ValueError("LAP scatter checkpoint has no owning publication")
            return  # Earlier software has no observed scatter history to restore.
        if (image is None or image["schema"] != CHECKPOINT_SCHEMA
                or image["identity"] != lap_scatter_identity(canonical)):
            raise ValueError("LAP scatter recovery identity mismatch")
        self.identity = dict(image["identity"])
        self.origin = image["origin"]
        self.current = tuple(image["current"])
        self.seconds = {row[0]: tuple(row[1:]) for row in image["seconds"]}
        self.minutes = {row[0]: tuple(row[1:]) for row in image["minutes"]}
        if self._surface() != canonical["lap_scatter"]:
            raise ValueError("LAP scatter recovery population mismatch")
