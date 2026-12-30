"""Live display only. Never gates acquisition, normalization or recovery."""
import json
import math

from zpnet.shared.photons_voltage import (
    H10T_MODEL, NOR11_MODEL, NOR15_MODEL, Q355_MODEL, Q_MODELS, photons_race_health as _photons_race_health,
)

CLOCKS_RECOVERY_CONFIG_KEY = "CLOCKS_RECOVERY"
PHOTONS_RECOVERY_CONFIG_KEY = "PHOTONS_RECOVERY"


def _to_bool(v):
    if isinstance(v, bool):
        return v
    if v is None:
        return None
    s = str(v).strip().lower()
    if s in ("true", "1", "yes", "on"):
        return True
    if s in ("false", "0", "no", "off"):
        return False
    return None


def recovery_status(config_key: str, open_db) -> str:
    """Return durable instrument resurrection readiness."""
    expected_schemas = {
        CLOCKS_RECOVERY_CONFIG_KEY: "PI_CLOCKS_PPB_RESTORE_CHECKPOINT_V1",
        PHOTONS_RECOVERY_CONFIG_KEY: "PI_PHOTONS_PPB_RESTORE_CHECKPOINT_V1",
    }
    if config_key not in expected_schemas:
        raise ValueError(f"unsupported recovery config key {config_key!r}")

    with open_db(row_dict=True) as conn:
        with conn.cursor() as cur:
            cur.execute(
                # Metrics needs three readiness fields, never the potentially
                # large resurrection checkpoint attached to this config row.
                "SELECT jsonb_build_object('schema', payload -> 'schema', "
                "'valid', payload -> 'valid', 'recoverable', payload -> 'recoverable') "
                "AS payload FROM config WHERE config_key = %s",
                (config_key,),
            )
            rows = cur.fetchall()

    if not rows:
        return "UNAVAILABLE"
    if len(rows) != 1:
        raise RuntimeError(
            f"config.{config_key} is not a singleton: rows={len(rows)}"
        )

    checkpoint = rows[0]["payload"]
    if isinstance(checkpoint, str):
        checkpoint = json.loads(checkpoint)
    if not isinstance(checkpoint, dict):
        raise RuntimeError(f"config.{config_key} payload is not an object")
    if checkpoint.get("schema") != expected_schemas[config_key]:
        raise RuntimeError(
            f"config.{config_key} has unexpected schema "
            f"{checkpoint.get('schema')!r}"
        )
    if _to_bool(checkpoint.get("valid")) is not True:
        raise RuntimeError(f"config.{config_key} checkpoint is not valid")

    recoverable = _to_bool(checkpoint.get("recoverable"))
    if recoverable is None:
        raise RuntimeError(
            f"config.{config_key} lacks boolean recoverable testimony"
        )
    return "NOMINAL" if recoverable else "HOLD"

# ---------------------------------------------------------------------
# DAC presentation helpers
# ---------------------------------------------------------------------

DAC_VOLTAGE_DECIMALS = 9
DAC_VOLTAGE_EXTRA_DECIMALS = DAC_VOLTAGE_DECIMALS - 6


# Manual comparator setting; Q355 retains its original 300 mV profile.
H10T_THRESHOLD_MV = 270.0
# Provisional operating bands, not a recalibration of the LAP model.
H10T_HIGH10_MV = (335.0, 390.0)
H10T_LOW1_WARN_MARGIN_MV = 30.0
H10T_PD_C = (29.69, 32.75)


def nor12_control(payload):
    """RAW with a controller decision, including explicit stops and faults."""
    decision = (payload or {}).get("nor12")
    if decision and (decision["enabled"] or decision["status"] in ("WAITING", "PAUSED", "FAULT")):
        if payload["photons"]["voltage_normalization"]["model_id"] == NOR11_MODEL:
            return decision
    return None


def q_revision_note(pin, *applied_revisions):
    """A rolling window can include older coefficients even with zero FIXED seconds."""
    revisions = set(applied_revisions) - {None}
    if "MIXED" in revisions or len(revisions) > 1:
        return "MIXED REV"
    if revisions and pin is not None and pin not in revisions:
        return "REV != PIN"
    return None


NOR15_SERVO_Q_REVISION = 4


def nor15_nominal(revision, source):
    """SERVO-Q uses a fixed weight. Keep its trial designation in recorded data."""
    return source == "APPLIED" or (revision == NOR15_SERVO_Q_REVISION and source == "PROVISIONAL")


def advisory(payload):
    """Return a severity and operator label for this exact publication."""
    data = (payload or {}).get("photons") or {}
    w = data.get("voltage_normalization") or {}
    if not w:
        return "idle", "NO DATA"
    # Do not mask a disarming NOT RAW fault behind the other model's light.
    decision = payload.get("nor12") or {}
    if decision.get("status") == "FAULT":
        return "red", f"FAULT: {decision['reason']}" if decision["reason"] else "FAULT"
    # The controller's FIXED describes laser drive. Only the Pi LAP
    # publication identifies the weight source.
    result = payload.get("nor12r") or {}
    if result.get("model") == NOR15_MODEL and nor15_nominal(result.get("revision"), result["source"]):
        return "green", "NOMINAL"
    if result.get("model") in Q_MODELS:
        source = result.get("application", result["source"])
        if source == "APPLIED":
            tone, label = "green", "APPLIED"
        elif source in ("INTERPOLATED", "CLAMPED", "PROVISIONAL"):
            tone, label = "amber", source
        elif source == "FIXED":
            tone, label = "amber", f"FIXED {result['fall_weight']:.2f} {result['reason']}"
        else:
            tone, label = "red", f"UNAVAILABLE {result['reason']}"
        if decision.get("status") in ("PAUSED", "WAITING"):
            label += " / " + (decision.get("reason") or decision["status"])
            if tone == "green":
                tone = "amber"
        return tone, label
    servo = nor12_control(payload)
    if servo:
        status = servo["status"]
        if result.get("model") == "RAW" and (
                status in ("FIXED", "WARMUP", "SETTLING") or
                (status == "HOLD" and servo["reason"] in ("NO PAIR", "NO CROSS", "LOW HEADROOM"))):
            # ADC availability is independent of timing. Keep real DAC,
            # race-health, stale-feed and manual messages visible.
            return ("green", "RAW") if result["lap_ns"] is not None else ("amber", "NO LAP")
        if result.get("model") == "NOR13-B":
            # LOW HEADROOM is diagnostic at fixed drive. Only a published
            # LAP (including an exact zero correction) earns the green lamp.
            if status == "FIXED":
                return ("green", "NOMINAL") if result["lap_ns"] is not None else ("amber", "NO LAP")
        elif (status in ("WARMUP", "SETTLING", "LOCKED", "TRACKING", "LIMIT LOW", "LIMIT HIGH")
              or (status == "HOLD" and servo["reason"] == "LOW HEADROOM")):
            return "green", "NOMINAL"
        if status == "PAUSED" and servo["reason"] == "MANUAL":
            return "amber", "MANUAL"
        if status == "HOLD" and servo["reason"]:
            return "amber", f"HOLD: {servo['reason']}"
        return "amber", status
    thermal = w.get("model_id") == H10T_MODEL
    if not thermal and w.get("model_id") != Q355_MODEL:
        return "idle", "N/A"
    if thermal and w.get("temperature_status") != "OK":
        return "red", "NO FRESH PD"
    race = data.get("race") or {}
    n = (race.get("flight_ns") or {}).get("n")
    if n is None:
        return "idle", "NO DATA"
    if not n:
        return "red", "NO LAPS"
    h = w.get("high10_mv")
    low = (data.get("pd_out") or {}).get("low1_mv") if thermal else w.get("low10_mv")
    high = w.get("high_mv") if thermal else h
    if not all(isinstance(v, (float, int)) and math.isfinite(v) for v in (h, high, low)):
        return "idle", "NO DATA"
    threshold = H10T_THRESHOLD_MV if thermal else 300.0
    high_margin = min(h, high) - threshold
    low_margin = threshold - low
    margin = min(high_margin, low_margin) if thermal else high_margin
    if margin <= 0 or low >= threshold:
        return "red", "THRESHOLD"
    if margin < 25:
        return "red", "CRITICAL HEADROOM"
    excluded = ((data.get("science") or {}).get("excluded") or {}).get("count_this_fragment")
    missed = race.get("missed_this_fragment")
    if excluded is None or missed is None:
        return "idle", "NO DATA"
    reason = _photons_race_health(dict(n=n, excluded=excluded, missed=missed,
                                       spurious=race.get("spurious_this_fragment")), race)
    if reason != "NOMINAL":
        return "red", reason
    if w.get("high10_seconds") != 10:
        return "idle", "WARMUP"
    # Provisional operating bands, not uncertainty bounds. No span term above join.
    if high_margin < 35 or (thermal and low_margin < H10T_LOW1_WARN_MARGIN_MV):
        return "amber", "LOW HEADROOM"
    if thermal:
        if not (H10T_HIGH10_MV[0] <= h <= H10T_HIGH10_MV[1]
                and H10T_PD_C[0] <= w["temperature_c"] <= H10T_PD_C[1]):
            return "amber", "OUTSIDE BAND"
        return "green", "NOMINAL"
    if h < 355 and not 133.315 <= h - low <= 137.002:
        return "amber", "SPAN OUT"
    if h < 350:
        return "green", "NOMINAL"
    if h < 355:
        return "amber", "TRANSITION"
    if h < 358.171:
        return "amber", "FIT GAP"
    if h > 400.444:
        return "amber", "OUTSIDE FIT"
    return "green", "NOMINAL"
