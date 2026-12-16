"""NOR12R/D: Pi-only residual for a saturated LOW servo. Never drive the DAC.

The producer's NOR11 measurement, race and cumulative proofs stay RAW. ERR5
is the signed error at receipt, in mV, not a predicted error after a write.
"""
import math

from zpnet.shared.photons_voltage import NOR12_SECONDS, NOR12_THRESHOLD_MV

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
    flight = None
    if raw["n"]:
        flight = raw.copy()
        for key in ("mean", "min", "max"):
            flight[key] += adjustment
    return {"schema": SCHEMA, "sequence": row["sequence"], "k_ns_per_mv": K_NS_PER_MV,
            "weight": weight, "adjustment_ns": adjustment, "raw_ns": raw.get("mean") if raw["n"] else None,
            "lap_ns": flight["mean"] if flight else None, "normalized_flight_ns": flight}


def race_adjustment_fs(row):
    """Race-weighted offset for producer means; zero for pre-NOR12R history."""
    if "nor12r" not in row:
        return 0
    return round(row["nor12r"]["adjustment_ns"] * 1_000_000) * row["photons"]["race"]["flight_ns"]["n"]
