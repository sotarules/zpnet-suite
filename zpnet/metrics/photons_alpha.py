"""Display NOR14-HIGH1, NOR14-QFI, NOR14-Q and earlier preview publications."""
import math

from zpnet.shared.photons_voltage import HIGH1_MODEL, Q_MODEL, Q_MODELS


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


def _weight_terms(edge, weight):
    """Return FL-RL and its weighted contribution in ns, before any additive offset."""
    if edge.get("status") != "OK":
        return None, None
    delta = edge["fall_ns"] - edge["rise_ns"]
    weighted = None if weight is None else weight * delta
    return delta, 0. if weighted == 0 else weighted  # Never display -0 for rise only.


def table(rows, width):
    """Pair counts belong to one second, independently of RAW race selection."""
    if rows and (rows[-1].get("servo") or {}).get("enabled"):
        yield from _servo_table(rows, width)
        return
    if rows and "canonical_q" in rows[-1]:
        if rows[-1]["canonical_q"]["model"] == "NOR15":
            yield from _nor15_table(rows, width)
        else:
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


def _servo_action(s):
    """HIGH1 relative to target, one mV per cell. The center mark is zero."""
    action = s["action"]
    if action == "HOLD" and s["reason"]:
        return "HOLD " + s["reason"]
    if s.get("target_q") is not None:
        if s["mean_q"] is None:
            return action
        delta = (s["mean_q"] - s["target_q"]) / .0025
    elif s["high1_mv"] is None:
        return action
    else:
        delta = s["high1_mv"] - s["target_mv"]
    scale = list("     |     ")
    scale[5 + round(max(-5, min(5, delta)))] = "<" if delta < -5 else ">" if delta > 5 else "●"
    return "".join(scale) + "  " + action.rjust(10)


def _servo_table(rows, width):
    """Display the decision made on each cut, including its original setpoint."""
    qfi = rows[-1].get("canonical_q", {}).get("model") == Q_MODEL
    servo_q = rows[-1]["servo"].get("target_q") is not None
    # Preserve the LAP alignment with 1-SEC. Size RAW for the observed tail.
    raw_width = max(12, *(len(_value(r["raw_mean"], ",.6f")) for r in rows))
    if servo_q:
        layout = (("LAP (ns)", width), ("TARGET Q", 8), ("Q1", 7), ("Q30", 7),
                  ("ERR Q30", 8), ("LOW  | HIGH       SERVO", 23), ("N", 2),
                  ("CODES", 5), ("DAC V", 8), ("NEXT V", 8), ("HIGH1 mV", 8))
    else:
        layout = (("LAP (ns)", width), ("TARGET mV", 9), ("HIGH1 mV", 9),
                  ("LOW  | HIGH       SERVO", 23), ("ERR mV", 8), ("AVG5 mV", 7),
                  ("CODES", 5), ("DAC V", 8), ("NEXT V", 8))
    layout += (("LOW1 mV", 8), ("MARGIN mV", 9), ("D=FL-RL ns", 10), ("PAIRS/IN", 9),
               ("RAW LAP", raw_width), ("wF", 8), ("wF*D ns", 10))
    if qfi and not servo_q:
        layout += (("Q", 8),)

    def line(second, *values):
        return f"{second:<8} " + " ".join(v.rjust(w) for v, (_, w) in zip(values, layout))

    yield line("SEC", *(label for label, _ in layout))
    for row in rows:
        s, edge = row["servo"], row.get("alpha", {})
        high, low, threshold = s["high1_mv"], s["low1_mv"], s["threshold_mv"]
        margin = min(high - threshold, threshold - low) if None not in (high, low) else None
        pairs = f"{edge['n']}/{edge['input']}" if "n" in edge else "---"
        lap = row.get("canonical_q", {})
        weight = lap.get("fall_weight")
        delta, weighted = _weight_terms(edge, weight)
        tail = (_value(low, ".3f"), _value(margin, "+.3f"), _value(delta, "+.6f"), pairs,
                _value(row["raw_mean"], ",.6f"), _value(weight), _value(weighted, "+.6f"))
        if servo_q:
            yield line(row["second"], _value(row["normalized_mean"], ",.6f"),
                       _value(s["target_q"], ".5f"), _value(s["q1"], ".5f"),
                       _value(s["mean_q"], ".5f"), _value(s["control_error_q"], "+.5f"),
                       _servo_action(s), str(s["samples"]), _value(s["step_codes"], "+d"),
                       _value(s["dac_v"]), _value(s["next_dac_v"]), _value(high, ".3f"), *tail)
            continue
        position = (_value(lap.get("q")),) if qfi else ()
        yield line(row["second"], _value(row["normalized_mean"], ",.6f"),
                   _value(s["target_mv"], ".3f"), _value(high, ".3f"), _servo_action(s),
                   _value(s["error_mv"], "+.3f"), _value(s["mean_mv"], ".3f"), _value(s["step_codes"], "+d"),
                   _value(s["dac_v"]), _value(s["next_dac_v"]), *tail, *position)


def _nor15_table(rows, width):
    """Each comparison uses only telemetry published with that second."""
    layout = (("LAP (ns)", width), ("LAP-10M ps", 10), ("RL (ns)", 12),
              ("FL (ns)", 12), ("FL-RL ns", 10), ("PAIRS/IN", 9),
              ("HIGH1 mV", 8), ("LOW1 mV", 8), ("SPAN mV", 8), ("MARGIN mV", 9),
              ("PD C", 7), ("RTD C", 7), ("PD-RTD C", 8))

    def line(second, values, state):
        cells = "  ".join(v.rjust(w) for v, (_, w) in zip(values, layout))
        return f"{second:<8} {cells}  {state}"

    yield line("SEC", (label for label, _ in layout), "SCIENCE")
    for row in rows:
        lap, edge = row["canonical_q"], row["alpha"]
        cal = row.get("calibration") or {}
        ready = row.get("science_ready") or {}
        window = row.get("ten_min") or {}
        ns, mean = lap["lap_ns"], window.get("mean_ns")
        residual = None
        if ns is not None and mean is not None and window.get("n") == window.get("span_seconds") == 600:
            residual = (ns - mean) * 1000
        high, low, threshold = (cal.get(k) for k in ("high1_mv", "low1_mv", "threshold_mv"))
        span = high - low if None not in (high, low) else None
        margin = min(high - threshold, threshold - low) if None not in (span, threshold) else None
        pd, rtd = cal.get("pd_c"), cal.get("rtd_c")
        gradient = pd - rtd if None not in (pd, rtd) else None
        pairs = f"{edge['n']}/{edge['input']}" if "n" in edge else "---"
        if ns is None:
            state = "HOLD " + lap["reason"]
        elif ready.get("status") == "NOMINAL":
            state = "READY"
        elif ready.get("blockers"):
            key = ready["blockers"][0]
            state = "HOLD " + ready.get("checks", {}).get(key, {}).get("label", key)
        else:
            state = "---"
        yield line(row["second"], (
            _value(ns, ",.6f"), _value(residual, "+.1f"),
            _value(edge.get("rise_ns"), ",.6f"), _value(edge.get("fall_ns"), ",.6f"),
            _value(lap.get("delta_ns"), "+.6f"), pairs,
            _value(high, ".3f"), _value(low, ".3f"), _value(span, ".3f"),
            _value(margin, "+.3f"), _value(pd, ".4f"), _value(rtd, ".4f"),
            _value(gradient, "+.4f")), state)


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
        weight = lap["fall_weight"]
        delta, weighted = _weight_terms(point, weight)
        offset = lap.get("b_ns", 0.) if lap["lap_ns"] is not None else None
        # The published adjustment_ns is relative to RAW, which can differ from RL.
        adjustment = weighted + offset if weighted is not None else None
        pairs = f"{point['n']}/{point['input']}" if "n" in point else "---"
        signal = _value(lap.get("high1_mv"), ".3f") if high else _value(lap["q"])
        yield line(row["second"], _value(lap["lap_ns"], ",.6f"), _value(rise, ",.6f"),
                   _value(fall, ",.6f"), _value(delta, "+.6f"), signal, _value(weight, ".9f"),
                   _value(weighted, "+.6f"), _value(offset, "+.6f"), _value(adjustment, "+.6f"),
                   pairs, _value(row["raw_mean"], ",.6f"))
