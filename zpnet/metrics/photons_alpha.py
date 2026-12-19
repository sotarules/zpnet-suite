"""Format the Pi's published NOR14 preview alongside each RAW race."""
import math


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
    if "fall_weight" not in sample(payload):
        return None
    stats = (payload.get("photons") or {}).get("stats") or {}
    key = (payload.get("sequence"), stats.get("update_count"),
           stats.get("reset_count"), stats.get("acquisition_id"))
    return None if None in key else key


def _value(number, spec=".6f"):
    return "---" if number is None else format(number, spec)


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
