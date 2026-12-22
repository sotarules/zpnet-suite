"""Display NOR14-QFI, NOR14-Q and earlier preview publications."""
import math

from zpnet.shared.photons_voltage import Q_MODELS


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


def publication_key(payload):
    """Identify repeat deliveries of the same PHOTONS observation."""
    if (payload.get("nor12r") or {}).get("model") not in Q_MODELS and "fall_weight" not in sample(payload):
        return None
    stats = (payload.get("photons") or {}).get("stats") or {}
    key = (payload.get("sequence"), stats.get("update_count"),
           stats.get("reset_count"), stats.get("acquisition_id"))
    return None if None in key else key


def _value(number, spec=".6f"):
    return "---" if number is None else format(number, spec)


def table(rows, width):
    """Pair counts belong to one second, independently of RAW race selection."""
    if rows and "canonical_q" in rows[-1]:
        yield from _q_table(rows, width)
        return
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
        heading += gap + "HIGH1 wF" + gap + "HIGH1 LAP".rjust(width) + gap + "HIGH1 SOURCE"
    yield heading
    for row in rows:
        point = row["alpha"]
        times = [row["raw_mean"], *(point.get(k) for k in ("rise_ns", "fall_ns", "mid_ns", "lap_ns"))]
        cells = [f"{t:>{width},.6f}" if t is not None else "---".rjust(width) for t in times]
        pairs = f"{point['n']}/{point['input']}" if "n" in point else "---"
        weight = f"{point['fall_weight']:.6f}" if point["status"] == "OK" else "---"
        status = point["status"]
        if status == "OK" and row.get("calibration"):
            status = row["calibration"].get("application") or row["calibration"]["status"]
            if status not in ("APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL"):
                status = "FIXED"
        line = f"{row['second']:<8} " + gap.join([
            *cells, weight.center(8), pairs.rjust(9), status.ljust(12), row["health"].ljust(health_width)])
        if dual:
            high = (row.get("calibration") or {}).get("high1", {})
            line += gap + _value(high.get("fall_weight")).center(8)
            line += gap + _value(high.get("lap_ns"), ",.6f").rjust(width)
            line += gap + (high.get("application") or high.get("status", "---")).ljust(12)
        yield line


def _q_table(rows, width):
    """Always take LAP, weight and source from the same canonical publication."""
    layout = (("SEC", -8), (rows[-1]["canonical_q"]["model"], width), ("RAW LAP", width), ("q wF", 8),
              ("SOURCE", -29), ("PAIRS/IN", 9), ("HEALTH", -16), ("HIGH1 wF", 8),
              ("HIGH1 LAP", width), ("HIGH1 SOURCE", -12),
              ("RISE", width), ("FALL", width), ("MID", width))

    def line(values):
        return "  ".join(v.ljust(-w) if w < 0 else v.rjust(w) for v, (_, w) in zip(values, layout))

    yield line(label for label, _ in layout)
    for row in rows:
        lap = row["canonical_q"]
        point = row["alpha"]
        high = (row.get("calibration") or {}).get("high1", {})
        pairs = f"{point['n']}/{point['input']}" if "n" in point else "---"
        source = lap.get("application", lap["source"])
        if source not in ("APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL"):
            source += " " + lap["reason"]
        yield line((str(row["second"]), _value(lap["lap_ns"], ",.6f"), _value(row["raw_mean"], ",.6f"),
                    _value(lap["fall_weight"]), source, pairs, row["health"],
                    _value(high.get("fall_weight")), _value(high.get("lap_ns"), ",.6f"),
                    high.get("application") or high.get("status", "---"),
                    *(_value(point.get(k), ",.6f") for k in ("rise_ns", "fall_ns", "mid_ns"))))
