"""STATS v1: the Pi owns the readout. Clients lay out text, not telemetry."""

import re

from zpnet.shared.photons_advisory import nor15_nominal
from zpnet.shared.photons_voltage import HIGH1_MODEL, Q_MODELS


# Local and public viewers share one projection. Campaign names are visible,
# but publish only known diagnostic codes, never exception text.
PUBLIC_NOTES = (
    "NOMINAL", "RAW", "NO DATA", "N/A", "NO FRESH PD", "NO LAP", "NO LAPS",
    "MANUAL", "WARMUP", "SETTLING", "WAITING", "PAUSED", "HOLD", "FAULT",
    "THRESHOLD", "CRITICAL HEADROOM", "LOW HEADROOM", "OUTSIDE BAND",
    "SPAN OUT", "TRANSITION", "FIT GAP", "OUTSIDE FIT",
    "QUEUE LOSS", "INVALID ENDPOINT", "NO ACCEPTED LAPS", "MISSED RETURNS",
    "LAPS EXCLUDED", "SPURIOUS EDGES", "APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL",
    "TRACKING", "LOCKED", "LIMIT LOW", "LIMIT HIGH", "FIXED",
)
DEFAULT_NOTE = {"green": "NOMINAL", "amber": "HOLD", "red": "FAULT", "idle": "NO DATA"}
MEASUREMENT = re.compile(r"[+-]?[0-9,]+(?:\.[0-9]+| \([+-]?[0-9,]+\))?|[0-9]{2}:[0-9]{2}:[0-9]{2}")

# These are producer decisions, not thresholds for STATS to evaluate again.
TRAINING_HOLDS = {
    "MOVING": "MOVING", "AWAY": "OFF SITE", "NO_SITE": "NO TRAINING SITE",
    "NO_FIX": "NO GNSS FIX", "STALE_FIX": "STALE GNSS FIX",
    "GNSS_QUALITY": "GNSS QUALITY", "NOT_NAV": "GNSS NOT NAVIGATING",
    "ADC": "VOLTAGE MISSING", "PAIRS": "PAIR LOSS", "HEALTH": "RACE HEALTH",
    "STARTUP": "STARTUP", "WAITING_FOR_PHOTONS": "WAITING FOR PHOTONS",
    "STORAGE_ERROR": "STORAGE ERROR",
}
LAP_HOLDS = {
    "NO_PAIRS": "NO PAIRS", "PAIRS": "PAIR LOSS", "HEALTH": "RACE HEALTH",
    "NO_ACCEPTED_RACES": "NO ACCEPTED LAPS", "TRANSITION": "TRANSITION",
    "OFF": "NOR14 OFF", "UNSUPPORTED": "UNSUPPORTED", "INCONSISTENT": "INCONSISTENT",
    "FAULT": "CALIBRATION FAULT",
}
FIXED_NOTES = {f"FIXED 0.33 {reason}" for reason in
               ("WARMUP", "NO_DIRECTION", "NO_COVERAGE", "ADC", "THRESHOLD")}
FIXED_NOTES.add("FIXED 0.00 RISE_ONLY")
UNAVAILABLE_NOTES = {"UNAVAILABLE " + reason for reason in LAP_HOLDS}
CONTROL_REASONS = (
    "STARTUP", "HARD FAILURE", "RECOVERY", "STATS RESET", "REPAIR", "SHUTDOWN",
    "PAUSED", "WAITING", "OPERATOR", "MANUAL", "CONTROL", "NOT RAW", "DAC",
    "DAC RANGE", "STORAGE", "STALE", "DAC CHANGED", "NO PAIR", "NO CROSS",
)


def _norm_note(note, tone):
    # The v1 relay accepts one colon in the whole NORM badge.
    base, _, suffix = note.partition(" / ")
    if base.startswith(("FAULT: ", "HOLD: ")):
        kind, reason = base.split(": ", 1)
        return f"{kind} · {reason}" if reason in CONTROL_REASONS + PUBLIC_NOTES else kind
    if base not in PUBLIC_NOTES and base not in FIXED_NOTES and base not in UNAVAILABLE_NOTES:
        return DEFAULT_NOTE[tone]
    return f"{base} / {suffix}" if suffix in CONTROL_REASONS else base


def photons_section(frame):
    """Report training eligibility or campaign measurement on this second."""
    nominal = frame.get("lap_model") == "NOR15" and nor15_nominal(
        frame.get("lap_revision"), frame.get("lap_source"))

    def panel(badge, tone, label, value=None, unit=""):
        row = {"label": label, "value": str(value) if type(value) is int else "---"}
        if unit:
            row["unit"] = unit
        rows = [row]
        if frame.get("photons_live") and frame.get("lap_model") in Q_MODELS:
            # Public values are numeric. Only known evidence labels may leave the Pi.
            def reading(key):
                text = frame.get(key)
                return text if isinstance(text, str) and MEASUREMENT.fullmatch(text) else "---"

            grade = frame.get("lap_quality")
            if grade not in ("PRIOR", "ENDPOINT", "BRIDGE", "WEAK", "LEGACY",
                              "DIRECT", "SINGLE", "REPEATED"):
                grade = "---"
            if nominal or frame.get("lap_reason") == "RISE_ONLY":
                grade = "FIXED"
            high = frame["lap_model"] in (HIGH1_MODEL, "NOR15")
            axis = "HIGH1" if high else "q"
            signal = {"label": axis if unit else axis + " · " + label,
                      "value": reading("lap_high1_mv" if high else "lap_q")}
            if high:
                signal["unit"] = "mV"
                if label.startswith(HIGH1_MODEL):
                    signal["label"] = label
            if unit:  # Keep the parking countdown during dwell.
                rows.append(signal)
            else:
                row.update(signal)
            rows.append({"label": "wF · " + grade, "value": reading("lap_weight")})
            if frame.get("lap_b_ps") is not None:
                offset = "b · CROSSOVER" if high and frame.get("lap_crossover") else "b"
                rows.append({"label": offset, "value": reading("lap_b_ps"), "unit": "ps"})
            rows.append({"label": "RAW LAP ADJ", "value": reading("lap_adj_1s"), "unit": "ns"})
        return {"title": "PHOTONS", "badge": "● " + badge, "tone": tone, "rows": rows}

    if not frame.get("photons_live"):
        return panel("NO FEED", "idle", "MODE")

    mode = frame.get("photons_mode")
    gate = frame.get("photons_gate")
    status = frame.get("photons_cal_status")
    revision = frame.get("lap_revision")
    rev = f" · REV {revision}" if type(revision) is int else ""
    if mode == "RISE_ONLY":
        if frame.get("lap_source") == "FIXED":
            return panel("RISE ONLY", "amber", "PAIRS", frame.get("photons_pairs"), "pairs")
        return panel("RISE ONLY · HOLD", "red", LAP_HOLDS.get(frame.get("lap_reason"), "NO LAP"))
    if mode == "NOR15":
        ready = frame.get("science_ready") == "NOMINAL"
        source = frame.get("lap_source")
        timed = source in ("APPLIED", "PROVISIONAL")
        label = "NOR15 NOMINAL" if nominal else "NOR15 PROVISIONAL"
        badge = "SCIENCE READY" if ready and timed else "SCIENCE READY · HOLD"
        return panel(badge, "green" if ready and timed else "amber" if timed else "red",
                     label if timed else frame.get("lap_reason") or "NO LAP")
    if mode not in ("AUTO", "FROZEN"):
        return panel("MODE UNKNOWN", "idle", "NOR14")

    training = mode == "AUTO"
    # Older campaigns emitted SCIENCE and suspended all training.
    campaign = "NON-TRAINING" if gate == "SCIENCE" else "CAMPAIGN"
    if status == "FAULT":
        prefix = "TRAINING" if training else campaign
        return panel(prefix + " · FAULT", "red", "CALIBRATION FAULT")
    if training:
        if gate == "DWELL":
            required = frame.get("photons_required_s")
            unit = f"of {required} s" if type(required) is int else "s"
            return panel("TRAINING · WAIT", "amber", "PARKED DWELL", frame.get("photons_dwell_s"), unit)
        if gate != "LEARNING":
            tone = "red" if gate in ("STORAGE_ERROR", "NO_SITE", "PAIRS", "HEALTH") else "amber"
            return panel("TRAINING · HOLD", tone, TRAINING_HOLDS.get(gate, "GATE CLOSED"))
        if frame.get("lap_reason") == "NO_ACCEPTED_RACES":
            return panel("TRAINING · HOLD", "red", "NO ACCEPTED LAPS")
        # Only legacy q runs could lose LOW1 while continuing to train HIGH1.
        if status in ("ADC", "THRESHOLD"):
            if frame.get("lap_model") in (HIGH1_MODEL, "NOR15"):
                return panel("TRAINING · HOLD", "amber", "VOLTAGE MISSING")
            return panel("TRAINING · PARTIAL", "amber", "HIGH1 ONLY")
        model = frame.get("lap_model")
        label = model if model in Q_MODELS else "NOR14"
        return panel("TRAINING · ACTIVE", "green", label + rev)

    # The learning gate can change while the campaign revision stays pinned.
    # Only the canonical LAP determines whether this second was timed.
    if frame.get("lap_source") == "UNAVAILABLE" or frame.get("lap_1s") is None:
        reason = LAP_HOLDS.get(frame.get("lap_reason"), "NO LAP")
        return panel(campaign + " · HOLD", "red", reason)
    return panel(campaign + " · LIVE", "green", "FROZEN" + rev)


def display_model(frame):
    """Project snapshot(cache) into ordered sections; never copy a raw subtree."""
    def row(label, value, unit="", *, emphasis=False, gap=False):
        text = "---" if value is None else str(value)
        if not MEASUREMENT.fullmatch(text):
            text = "---"
        item = {"label": label, "value": text}
        if unit:
            item["unit"] = unit
        if emphasis:
            item["emphasis"] = True
        if gap:
            item["gap"] = True
        return item

    def campaign_label(label, run, window_key=None):
        if run.get("active") is False:
            label = "LAST " + label
        if window_key:
            window = run.get(window_key)
            if window in ("60-SEC", "10-MIN", "1-HOUR", "---"):
                label += " · " + window
        elif run.get("name"):
            # STATS v1 titles are printable, 96 characters, with no markup
            # or middle dot. Apply the same title rules on the Pi.
            name = "".join(c if c.isprintable() and c not in "<>&·" else "-" for c in run["name"])
            label = f"{label} - {name}"[:96]
        return label

    facts = {"title": "", "rows": [
        row("SYSTEM TIME", frame.get("system_time"), "UTC"),
        row("ALT", frame.get("altitude")),
        row("BME PD", frame.get("bme_pd"), "°C"),
        row("MAX31865", frame.get("max31865"), "°C"),
        row("BME OUT", frame.get("bme_out"), "°C"),
    ]}

    tone = frame.get("norm_tone", "idle")
    if tone not in DEFAULT_NOTE:
        tone = "idle"
    note = _norm_note(frame.get("norm_advisory") or "NO DATA", tone)

    run = frame.get("lantern") or {}
    lantern = {
        "title": campaign_label("LANTERN", run), "badge": "NORM: ● " + note, "tone": tone,
        "rows": [
            row("PHOTON LAP · 1-SEC", frame.get("lap_1s"), emphasis=True),
            row("60-SEC", frame.get("lap_60s")),
            row("10-MIN", frame.get("lap")),
            row("1-HOUR", frame.get("lap_1h"), emphasis=True),
            row("SD · 60-SEC", frame.get("lap_sd_60s_ps"), "ps"),
            row(campaign_label("LAP DELTA", run, "lap_window"), run.get("delta"), emphasis=True),
            row("ALT DELTA", run.get("delta_alt"), gap=True),
        ],
    }

    run = frame.get("tempest") or {}
    ppb = frame.get("ocxo_ppb") or {}
    rows = []
    for lane in ("ocxo1", "ocxo2"):
        rows.extend([
            row(lane.upper() + " · 1-HOUR PPB", ppb.get("60_min", {}).get(lane),
                emphasis=True, gap=lane == "ocxo2"),
            row("8-HOUR", ppb.get("8_hour", {}).get(lane)),
            row("24-HOUR", ppb.get("24_hour", {}).get(lane)),
            row(campaign_label("Δ PPB", run, "ppb_window"),
                run.get(lane, {}).get("bookend_delta_ppb"), emphasis=True),
        ])
    rows.append(row("ALT DELTA", run.get("delta_alt"), gap=True))
    tempest = {"title": campaign_label("TEMPEST", run), "rows": rows}

    missing = [name for name in ("CLOCKS", "PHOTONS") if not frame.get(name.lower() + "_live")]
    return {
        "version": 1,
        "sections": [facts, photons_section(frame), lantern, tempest],
        "status": " + ".join(missing) + " FEED UNAVAILABLE" if missing else "",
    }
