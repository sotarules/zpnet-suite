"""Pi-only LAP translations. The existing nor12r JSON slot is versioned by schema.

The receiver and CORE keep their RAW witness. NOR14-HIGH1 owns the Pi LAP on
QFI4. Preserve the earlier models for archived data and open campaigns.
"""
import math

from zpnet.shared.photons_voltage import (
    HIGH1_MODEL, NOR15_MODEL, LEGACY_Q_MODEL, NOR12_SECONDS, NOR12_THRESHOLD_MV, Q_MODEL, Q_MODELS,
)

RAW_SCHEMA = "PI_PHOTONS_RAW_V1"
RAW_MODEL = "RAW"
Q_SCHEMA = "PI_PHOTONS_NOR14Q_V1"
# Both axes use the existing paired population and checkpoint format.
NOR14_MODELS = {"q": Q_MODEL, "high1": HIGH1_MODEL}
PAIRED_MODELS = (Q_MODEL, HIGH1_MODEL, NOR15_MODEL)


def raw_result(row):
    """No optical admission, correction or carry. No races still means no LAP."""
    raw = row["measurement"]["raw_flight_ns"]
    mean = raw["mean"] if raw["n"] else None
    return {"schema": RAW_SCHEMA, "sequence": row["sequence"], "model": RAW_MODEL,
            "raw_ns": mean, "adjustment_ns": 0.0, "lap_ns": mean,
            "normalized_flight_ns": raw.copy() if raw["n"] else None}


# A missing optical index can still leave a sound pair of edges. A failed
# acquisition, lost pin or model mismatch cannot be repaired by changing wF.
_FIXED_REASONS = {"WARMUP", "NO_DIRECTION", "NO_COVERAGE", "ADC", "THRESHOLD"}
_PREDICTIONS = ("APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL")
RISE_ONLY = "RISE_ONLY_V1"


def select_rise_only(row, *, rise341=False):
    """Publish the paired rise. Only the 341 mV path owns a separate learning gate."""
    auto = row["nor14_calibration"]
    edge = row["nor14_alpha"]
    rise = edge["rise_ns"]
    row["nor14_alpha"] = dict(edge, fall_weight=0., lap_ns=rise)
    trial = row["nor14_calibration"] = dict(
        auto, mode="RISE_ONLY", policy=RISE_ONLY, auto_status=auto["status"],
        seed=0., fixed_ns=rise, weight_sd=None, weight_se=None)
    if not rise341:
        trial["gate"] = dict(auto["gate"], reason="RISE_ONLY", pending=False)
    for key in ("application", "quality", "lookup", "b_ns"):
        trial.pop(key, None)
    if auto["status"] in _PREDICTIONS + ("RISE_ONLY",) or auto["status"] in _FIXED_REASONS:
        trial.update(status="RISE_ONLY", fall_weight=0., b_ns=0., lap_ns=rise)


def q_result(row, *, model=None):
    """Publish exactly the pair mean selected at this fragment's live boundary.

    The calibrated weight can itself equal the seed. Classify by the lookup
    decision, never by comparing a rounded weight with 0.33. No previous LAP
    or HIGH1 estimate is eligible to fill a hole in the paired population.
    """
    edge, cal = row["nor14_alpha"], row["nor14_calibration"]
    high = cal.get("sensor") == "high1"
    if model is None:
        model = HIGH1_MODEL if high else Q_MODEL
    raw = row["nor12r"]["raw_ns"]
    reason = cal["status"]
    source = "UNAVAILABLE"
    if edge["status"] != "OK":
        reason = edge["status"]
    elif raw is None:
        reason = "NO_ACCEPTED_RACES"
    elif reason in _PREDICTIONS:
        source = reason
    elif reason in _FIXED_REASONS or reason == "RISE_ONLY":
        source = "FIXED"
    lap = weight = flight = None
    n = 0
    if source != "UNAVAILABLE":
        weight = cal["seed"] if source == "FIXED" else cal["fall_weight"]
        lap = cal["fixed_ns"] if source == "FIXED" else cal["lap_ns"]
        if (lap is None or weight != edge["fall_weight"] or lap != edge["lap_ns"] + cal.get("b_ns", 0.)):
            raise ValueError(f"{model} LAP and paired-edge decision disagree")
        n = edge["n"]
        # The retained-CORE extrema and scatter do not describe these pairs.
        flight = dict(n=n, mean=lap)
    return dict(schema=Q_SCHEMA, sequence=row["sequence"], model=model,
                source=source, reason=reason,
                **({k: cal.get(k) for k in ("high1_mv", "delta_ns", "crossover")} if high or model == NOR15_MODEL else {}),
                **({k: cal[k] for k in ("application", "quality", "lookup")}
                   if lap is not None and cal.get("application") else {}),
                profile=cal["profile"], revision=cal["revision"],
                policy=cal["policy"], q=cal["q"], direction=cal["direction"],
                **({"b_ns": cal["b_ns"]} if lap is not None and "b_ns" in cal else {}),
                fall_weight=weight, population=edge["population"], n=n,
                raw_ns=raw, lap_ns=lap, adjustment_ns=lap - raw if lap is not None else None,
                normalized_flight_ns=flight)


B_SCHEMA = "PI_PHOTONS_NOR13B_V1"
B_MODEL = "NOR13-B"
B_SCALE_NS = 39.89854
B_CODE = 45875  # Frozen 1.75 V calibration, not an actuator command.


def _translated(raw, adjustment):
    if adjustment is None or not raw["n"]:
        return None
    flight = raw.copy()
    for key in ("mean", "min", "max"):
        flight[key] += adjustment
    return flight


def fixed_result(row):
    """One observation, once per second. An absent crossing is not a zero correction."""
    raw = row["measurement"]["raw_flight_ns"]
    d = row.get("nor12")
    adjustment = None
    if (raw["n"] and d and d["status"] == "FIXED" and d["enabled"]
            and d["sequence"] == row["sequence"] and d["samples"] == NOR12_SECONDS
            and d["mode"] == "rolling" and d["threshold_mv"] == NOR12_THRESHOLD_MV
            and d["step_in_window"] is False and d["delta_v"] == 0
            and row["laser_dac"]["commanded_code"] == d["next_code"] == B_CODE):
        lo, hi = d["low5_mv"], d["high5_mv"]
        if 0 <= lo < NOR12_THRESHOLD_MV < hi <= 3300:
            # Positive when the threshold is below the midpoint. No deadband.
            adjustment = B_SCALE_NS * ((lo + hi) / 2 - NOR12_THRESHOLD_MV) / (hi - lo)
    flight = _translated(raw, adjustment)
    return {"schema": B_SCHEMA, "sequence": row["sequence"], "model": B_MODEL,
            "scale_ns": B_SCALE_NS, "raw_ns": raw.get("mean") if raw["n"] else None,
            "adjustment_ns": adjustment, "lap_ns": flight["mean"] if flight else None,
            "normalized_flight_ns": flight}


SCHEMA = "PI_PHOTONS_NOR12R_V1"
K_NS_PER_MV = 1.0  # Provisional stationary NOR12-1 replay, not a hardware gain.
RAMP_START_MV = 0.25
RAMP_FULL_MV = 1.0


def result(row):
    """One additive translation per accepted fragment; no history or carry."""
    raw = row["measurement"]["raw_flight_ns"]
    d = row.get("nor12")
    weight = adjustment = 0.0
    if (raw["n"] and d and d["enabled"] and d["status"] == "LIMIT LOW"
            and d["sequence"] == row["sequence"] and d["samples"] == NOR12_SECONDS
            and d["threshold_mv"] == NOR12_THRESHOLD_MV):
        error = d["error_mv"]
        if error is not None and math.isfinite(error) and error < -RAMP_START_MV:
            weight = min(1.0, (-error - RAMP_START_MV) / (RAMP_FULL_MV - RAMP_START_MV))
            adjustment = -K_NS_PER_MV * error * weight
    flight = _translated(raw, adjustment)
    return {"schema": SCHEMA, "sequence": row["sequence"], "k_ns_per_mv": K_NS_PER_MV,
            "weight": weight, "adjustment_ns": adjustment, "raw_ns": raw.get("mean") if raw["n"] else None,
            "lap_ns": flight["mean"] if flight else None, "normalized_flight_ns": flight}


def race_adjustment_fs(row):
    """Race-weighted offset for producer means; zero for pre-NOR12R history."""
    if "nor12r" not in row:
        return 0
    return round(row["nor12r"]["adjustment_ns"] * 1_000_000) * row["photons"]["race"]["flight_ns"]["n"]
