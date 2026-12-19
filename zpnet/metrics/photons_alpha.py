"""NOR14-alpha display history, owned only by the live Metrics subscriber.

Use the published Pi preview without fitting a weight or replaying stored data.
Match LAP's two populations: paired returns for the mean, usable seconds for
N, sample SD and SE. Prefix moments in integer femtoseconds keep the variance
stable when two nearby readings expire from a long window.
"""
import logging
import math
import threading
import time

from zpnet.processes.photons import nor14_calibration as calibration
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

        # Interpolated weights and learned revisions vary within one session.
        # Keep adaptive history separate from the manual fixed-weight series.
        cal = payload.get("nor14_calibration")
        setting = ("adaptive", cal["session"]) if cal else ("fixed", point["fall_weight"])
        epoch = (identity[2:], inst["voltage_normalization"]["model_id"], setting)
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

        # Fixed fallback seconds age the windows without contributing a LAP.
        if point["status"] == "OK" and (not cal or cal["status"] == "APPLIED"):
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


class CurveCache:
    """One immutable revision. Only the display thread requests new reads."""

    def __init__(self, database):
        self.store = calibration.Store(database)
        self.worker = None
        self.entry = (None, None, 0.)

    def _load(self, key):
        profile, revision, sensor = key
        try:
            model = self.store.load(profile, revision)
            if (model["revision"], model["sensor"]) != (revision, sensor):
                raise ValueError("NOR14 calibration revision or sensor mismatch")
            # q and HIGH1 both have ASC/DESC legs. Keep their node maps
            # separate and publish them together under the same revision.
            curves = model["curves"]
            if "high1" in model:
                curves = dict(curves, high1=model["high1"]["curves"])
            self.entry = (key, curves, 0.)
        except Exception:
            logging.exception("[metrics] cannot read NOR14 %s v%s", profile, revision)
            self.entry = (key, None, time.monotonic() + 10.)

    def get(self, cal):
        if not cal["nodes"] and not cal.get("high1", {}).get("nodes"):
            axis = calibration.Q if cal["sensor"] == "q" else calibration.TEMPERATURE
            curves = {leg: {} for leg in axis.legs}
            curves["high1"] = {leg: {} for leg in calibration.HIGH1.legs}
            return curves, None
        key = cal["profile"], cal["revision"], cal["sensor"]
        saved, curves, retry = self.entry
        if saved == key:
            if curves is not None:
                return curves, None
            if time.monotonic() < retry:
                return None, "UNAVAILABLE"
        if self.worker is None or not self.worker.is_alive():
            self.worker = threading.Thread(target=self._load, args=(key,),
                                           name="metrics-nor14", daemon=True)
            self.worker.start()
        return None, "LOADING"


class WeightRow(str):
    """Center headings and values on the same eight-character slots."""

    def __new__(cls, label, cells, selected=()):
        width, gap = 8, "   "
        fields = [label.ljust(width), *(v.center(width) for v in cells)]
        line = super().__new__(cls, gap.join(fields))
        pitch = width + len(gap)
        line.spans = [((i + 1) * pitch, width) for i in selected]
        return line


def _grid(title, reading, cal, axis, curves, state, point):
    # Match the producer's exact-node rule, including floating point roundoff.
    t, scale = cal[axis.coordinate], axis.scale
    x = round(t * scale, 10)
    center = math.floor(x + .5)
    if axis == calibration.Q:
        center = min(max(center, 5), scale - 5)  # Keep all eleven labels within [0, 1].
    grid = range(center - 5, center + 6)
    keys = range(math.floor(x), math.ceil(x) + 1)
    digits = {calibration.Q: 3, calibration.HIGH1: 0, calibration.TEMPERATURE: 1}[axis]
    labels = {i: f"{i/scale:.{digits}f}" for i in grid}
    lines = [WeightRow(title, [f"[{labels[i]}]" if i in keys else labels[i] for i in grid])]
    if state:
        return [*lines, f" ASC      {state}", f" DESC     {state}", reading]

    detail = [reading, "VISITS " + "/".join(labels[i] for i in keys)]
    mix = cal.get(axis.fraction)
    for leg, label in zip(axis.legs, ("ASC", "DESC")):
        curve = curves[leg]
        active = mix is not None and (mix > 0 if label == "ASC" else mix < 1)
        used = active and cal["status"] == "APPLIED"
        cells = [f"{calibration.current_weight(curve[str(i)]):.6f}" if str(i) in curve else "---"
                 for i in grid]
        lines.append(WeightRow((">" if active else " ") + label, cells,
                               [i - grid.start for i in keys] if used else []))
        counts = [str(curve[str(i)]["weight"]["n"]) if str(i) in curve else "0" for i in keys]
        detail.append(label + "=" + "/".join(counts))

    # Counterfactual on the same pair of edge means. Never replace the Pi's wF.
    asc, desc = (calibration.interpolate(curves[leg], t, scale) for leg in axis.legs)
    gap = "---"
    if asc is not None and desc is not None and point["status"] == "OK":
        gap = f"{1000 * (asc - desc) * (point['fall_ns'] - point['rise_ns']):+.1f}"
    detail.append(f"ASC-DESC={gap} ps")
    if mix is not None and 0 < mix < 1:
        detail.append(f"BLEND ASC={mix:.1%}")
    return [*lines, "   ".join(detail)]


def _value(number, spec=".6f"):
    return "---" if number is None else format(number, spec)


def node_statistics(reading):
    """Scatter across visits and standard error of the nearest node's mean."""
    text = f"NODE wF SD={_value(reading['weight_sd'])}"
    if "weight_se" in reading:
        text += f"  MEAN SE={_value(reading['weight_se'])}"
    return text


def coefficient_lines(payload, cache, stale):
    """Show each published predictor against its own independent direction."""
    cal = payload["nor14_calibration"]
    if cal["sensor"] == "q":
        axis, title, sensor, primary_key = calibration.Q, "q GRID", "q", "q_ps"
        caption = title
    else:
        axis, title, primary_key = calibration.TEMPERATURE, "wF GRID", "temperature_ps"
        sensor = "MAX31865" if cal["sensor"] == "rtd" else "BME PD"
        caption = f"{title}   {sensor}"
    high = cal.get("high1")
    if stale:
        return [f"{caption}   STALE"] + (["", "HIGH1 mV   STALE"] if high else [])
    curves, state = cache.get(cal)
    point = sample(payload)
    t = cal[axis.coordinate]
    if t is None:
        lines = [f"{caption}   {cal['status']}"]
    else:
        reading = f"q={t:.6f}" if axis == calibration.Q else f"{sensor}={t:.3f}C"
        lines = _grid(title, reading, cal, axis, curves, state, point)
    if not high:
        return lines

    lines.append("")
    mv = high["high1_mv"]
    if mv is None:
        lines.append("HIGH1 mV   ---")
    else:
        lines.extend(_grid("HIGH1 mV", f"HIGH1={mv:.3f}mV", high, calibration.HIGH1,
                           curves["high1"] if curves else None, state, point))
    lines.append(f"HIGH1  {high['direction']}  {high['status']}  wF={_value(high['fall_weight'])}  "
                 f"LAP={_value(high['lap_ns'], ',.6f')} ns  NODES={high['nodes']}  "
                 f"VISITS={high['visits']}  {node_statistics(high)}")
    matched = cal.get("comparison")
    if matched:
        parts = [f"MATCHED {cal['matched_seconds']} SEC / {matched['n']} FULL MIN    MINUTE ERRORS"]
        for name, key in ((sensor, primary_key), ("HIGH1", "high1_ps")):
            record = matched[key]
            parts.append(f"{name} BIAS={_value(record['mean'], '+.1f')} SD={_value(record['sd'], '.1f')} ps")
        lines.append("    ".join(parts))
    return lines


def table(rows, width):
    """Pair counts belong to one second, independently of RAW race selection."""
    labels = ("RAW LAP", "RISE", "FALL", "MID", "NOR14-ALPHA")
    gap = "  "
    heading = "SEC".ljust(8) + " " + gap.join(label.rjust(width) for label in labels)
    cal = (rows[-1].get("calibration") or {}) if rows else {}
    dual = "high1" in cal
    label = "q wF" if cal.get("sensor") == "q" else ("TEMP wF" if dual else "wF")
    health_width = 16 if dual else 0
    heading += gap + gap.join((label.center(8), "PAIRS/IN".rjust(9), "PREVIEW".ljust(12),
                               "HEALTH".ljust(health_width)))
    if dual:
        heading += gap + "HIGH1 wF" + gap + "HIGH1 LAP".rjust(width)
    yield heading
    for row in rows:
        point = row["alpha"]
        times = [row["raw_mean"], *(point.get(k) for k in ("rise_ns", "fall_ns", "mid_ns", "lap_ns"))]
        cells = [f"{t:>{width},.6f}" if t is not None else "---".rjust(width) for t in times]
        pairs = f"{point['n']}/{point['input']}" if "n" in point else "---"
        weight = f"{point['fall_weight']:.6f}" if point["status"] == "OK" else "---"
        status = point["status"]
        if status == "OK" and row.get("calibration"):
            status = "APPLIED" if row["calibration"]["status"] == "APPLIED" else "FIXED"
        line = f"{row['second']:<8} " + gap.join([
            *cells, weight.center(8), pairs.rjust(9), status.ljust(12), row["health"].ljust(health_width)])
        if dual:
            high = (row.get("calibration") or {}).get("high1", {})
            line += gap + _value(high.get("fall_weight")).center(8)
            line += gap + _value(high.get("lap_ns"), ",.6f").rjust(width)
        yield line
