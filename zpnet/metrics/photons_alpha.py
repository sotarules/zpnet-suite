"""Display NOR14-HIGH1, NOR14-QFI, NOR14-Q and earlier preview publications."""
import math

from zpnet.shared.photons_voltage import HIGH1_MODEL, Q_MODELS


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
    """Show each second's original decision, with all time terms in ns."""
    high = rows[-1]["canonical_q"]["model"] in (HIGH1_MODEL, "NOR15")
    layout = (("LAP", width), ("RL (ns)", 12), ("FL (ns)", 12), ("D=FL-RL", 10),
              ("HIGH1 mV" if high else "q", 8), ("wF", 11), ("wF*D", 10), ("b (ns)", 9),
              ("ADJ=wF*D+b", 10), ("PAIRS/IN", 9), ("RAW LAP", width))

    def line(second, *values):
        return f"{second:<8} " + "  ".join(v.rjust(w) for v, (_, w) in zip(values, layout))

    yield line("SEC", *(label for label, _ in layout))
    for row in rows:
        lap = row["canonical_q"]
        point = row["alpha"]
        rise, fall = point.get("rise_ns"), point.get("fall_ns")
        delta = fall - rise if point["status"] == "OK" else None
        weight = lap["fall_weight"]
        offset = lap.get("b_ns", 0.) if lap["lap_ns"] is not None else None
        weighted = delta * weight if delta is not None and weight is not None else None
        # The published adjustment_ns is relative to RAW, which can differ from RL.
        adjustment = weighted + offset if weighted is not None else None
        pairs = f"{point['n']}/{point['input']}" if "n" in point else "---"
        signal = _value(lap.get("high1_mv"), ".3f") if high else _value(lap["q"])
        yield line(row["second"], _value(lap["lap_ns"], ",.6f"), _value(rise, ",.6f"),
                   _value(fall, ",.6f"), _value(delta, "+.6f"), signal, _value(weight, ".9f"),
                   _value(weighted, "+.6f"), _value(offset, "+.6f"), _value(adjustment, "+.6f"),
                   pairs, _value(row["raw_mean"], ",.6f"))
