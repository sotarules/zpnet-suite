"""Pi-only LAP translations. The existing nor12r JSON slot is versioned by schema.

R500 passes through measured LAPs. NOR13-B and NOR12R/D are historical;
neither is a fallback when a voltage sample is missing.
"""
import math

from zpnet.shared.photons_voltage import NOR12_SECONDS, NOR12_THRESHOLD_MV

RAW_SCHEMA = "PI_PHOTONS_RAW_V1"
RAW_MODEL = "RAW"


def raw_result(row):
    """No optical admission, correction or carry. No races still means no LAP."""
    raw = row["measurement"]["raw_flight_ns"]
    mean = raw["mean"] if raw["n"] else None
    return {"schema": RAW_SCHEMA, "sequence": row["sequence"], "model": RAW_MODEL,
            "raw_ns": mean, "adjustment_ns": 0.0, "lap_ns": mean,
            "normalized_flight_ns": raw.copy() if raw["n"] else None}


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
