"""NOR14-alpha display history, owned only by the live Metrics subscriber.

Use the published Pi preview without fitting a weight or replaying stored data.
Match LAP's two populations: paired returns for the mean, usable seconds for
N, sample SD and SE. Prefix moments in integer femtoseconds keep the variance
stable when two nearby readings expire from a long window.
"""
import math

from zpnet.processes.photons.lap_scatter import WINDOWS, SECOND_RING_SPAN, MINUTE_RING_SPAN


def sample(payload):
    """Isolate the optional preview from RAW and from optical health."""
    data = payload.get("nor14_alpha")
    if data is None:
        return {"status": "ABSENT"}
    if (not isinstance(data, dict) or data.get("schema") != "PI_PHOTONS_NOR14_ALPHA_V1"
            or data.get("population") != "POST_SEED_PRE_CORE"):
        return {"status": "UNSUPPORTED"}

    w = data.get("fall_weight")
    if type(w) not in (float, int) or not 0 <= w <= 1:
        return {"status": "INCONSISTENT"}
    status = data.get("status")
    if status in ("OFF", "TRANSITION", "UNSUPPORTED", "INCONSISTENT"):
        return {"status": status, "fall_weight": w}
    n, inputs = data.get("n"), data.get("input")
    if type(n) is int and type(inputs) is int and 0 <= n <= inputs:
        if status == "NO_PAIRS" and n == 0:
            return dict(status=status, fall_weight=w, n=n, input=inputs)
        times = [data.get(key) for key in ("rise_ns", "fall_ns", "mid_ns", "lap_ns")]
        if status == "OK" and n and all(type(t) in (float, int) and 0 < t < math.inf for t in times):
            return data
    return {"status": "INCONSISTENT", "fall_weight": w}


# Seconds, sum, sum of squares, paired returns, pair-weighted sum.
_ZERO = (0, 0, 0, 0, 0)


def _window(now, before):
    n, total, squares, pairs, weighted = (a - b for a, b in zip(now, before))
    sd = math.sqrt((n * squares - total * total) / (n * (n - 1))) / 1000 if n > 1 else None
    return dict(mean_ns=weighted / (pairs * 1_000_000) if pairs else None,
                n=n, sd_ps=sd, se_ps=sd / math.sqrt(n) if n > 1 else None)


class AlphaWindows:
    """One bounded history per tap. Advance on receipt, never on repaint."""

    def __init__(self):
        self._reset()

    def _reset(self):
        self.epoch = None
        self.last = None
        self.seconds = {}
        self.minutes = {}
        self.current = _ZERO

    def ingest(self, payload):
        """Return a snapshot for this row, or None for a duplicate delivery."""
        # Legacy publications can lack some or all of the alpha epoch fields.
        point = sample(payload)
        inst = payload.get("photons") or {}
        stats = inst.get("stats") or {}
        seq, update = payload.get("sequence"), stats.get("update_count")
        identity = (seq, update, stats.get("reset_count"), stats.get("acquisition_id"))
        if "fall_weight" not in point or None in identity:
            self._reset()
            return {}
        if self.last == identity:
            return None

        # Campaigns decorate a continuous instrument. Only the acquisition
        # epoch, the preview setting and the two producer counters matter.
        epoch = (identity[2:], inst["voltage_normalization"]["model_id"], point["fall_weight"])
        if (epoch != self.epoch or update <= self.last[1]
                or seq - self.last[0] != update - self.last[1]):
            self.seconds.clear()
            self.minutes.clear()
            self.current = _ZERO
            self.origin = update - 1
            self.epoch = epoch
        elif update > self.last[1] + 1:
            # A skipped publication ages every window without adding a LAP.
            first = self.last[1] + 1
            for cut in range(max(first, update - SECOND_RING_SPAN), update):
                self.seconds[cut] = self.current
            first = max(first, update - MINUTE_RING_SPAN)
            for cut in range(first + (1 - first) % 60, update, 60):
                self.minutes[cut] = self.current
        self.last = identity

        if point["status"] == "OK":
            lap_fs, count = point["lap_ns"] * 1_000_000, point["n"]
            value = round(lap_fs)
            n, total, squares, pairs, weighted = self.current
            self.current = (n + 1, total + value, squares + value * value,
                            pairs + count, weighted + round(count * lap_fs))
        self.seconds[update] = self.current
        if update % 60 == 1:
            self.minutes[update] = self.current
        for ring, span in ((self.seconds, SECOND_RING_SPAN), (self.minutes, MINUTE_RING_SPAN)):
            while ring and next(iter(ring)) < update - span:
                del ring[next(iter(ring))]

        windows = {}
        for key, span in WINDOWS:
            cut = update - span
            ring = self.seconds
            if span > SECOND_RING_SPAN and cut > 0:
                # Same 1, 61, 121, ... minute anchors as PHOTONS LapScatter.
                cut += (1 - cut) % 60
                ring = self.minutes
            windows[key] = _window(self.current, _ZERO if cut <= self.origin else ring[cut])
        return windows


def table(rows, width):
    """Pair counts belong to one second, independently of RAW race selection."""
    labels = ("RAW LAP", "RISE", "FALL", "MID", "NOR14-ALPHA")
    gap = "  "
    heading = "SEC".ljust(8) + " " + gap.join(label.rjust(width) for label in labels)
    yield heading + gap + gap.join(("wF".rjust(7), "PAIRS/IN".rjust(9), "PREVIEW".ljust(12), "HEALTH"))
    for row in rows:
        point = row["alpha"]
        times = [row["raw_mean"], *(point.get(k) for k in ("rise_ns", "fall_ns", "mid_ns", "lap_ns"))]
        cells = [f"{t:>{width},.6f}" if t is not None else "---".rjust(width) for t in times]
        pairs = f"{point['n']}/{point['input']}" if "n" in point else "---"
        weight = f"{point['fall_weight']:.5g}" if "fall_weight" in point else "---"
        yield f"{row['second']:<8} " + gap.join([
            *cells, weight.rjust(7), pairs.rjust(9), point["status"].ljust(12), row["health"]])
