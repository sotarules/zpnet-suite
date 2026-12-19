"""STATS v1: the Pi owns the readout. Clients lay out text, not telemetry."""

import re


# Only rendered measurements, fixed labels and this vocabulary may leave the Pi.
# In particular, campaign names and free-form fault reasons can identify a run.
PUBLIC_NOTES = (
    "NOMINAL", "RAW", "NO DATA", "N/A", "NO FRESH PD", "NO LAP", "NO LAPS",
    "MANUAL", "WARMUP", "SETTLING", "WAITING", "PAUSED", "HOLD", "FAULT",
    "THRESHOLD", "CRITICAL HEADROOM", "LOW HEADROOM", "OUTSIDE BAND",
    "SPAN OUT", "TRANSITION", "FIT GAP", "OUTSIDE FIT",
    "QUEUE LOSS", "INVALID ENDPOINT", "NO ACCEPTED LAPS", "MISSED RETURNS",
    "LAPS EXCLUDED", "SPURIOUS EDGES",
)
DEFAULT_NOTE = {"green": "NOMINAL", "amber": "HOLD", "red": "FAULT", "idle": "NO DATA"}
MEASUREMENT = re.compile(r"[+-]?[0-9,]+(?:\.[0-9]+| \([+-]?[0-9,]+\))?|[0-9]{2}:[0-9]{2}:[0-9]{2}")


def display_model(frame, *, public=False):
    """Project snapshot(cache) into ordered sections; never copy a raw subtree."""
    def row(label, value, unit="", *, emphasis=False, gap=False):
        text = "---" if value is None else str(value)
        if public and not MEASUREMENT.fullmatch(text):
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
        elif not public and run.get("name"):
            label += " · " + run["name"]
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
    note = frame.get("norm_advisory") or "NO DATA"
    if public and note not in PUBLIC_NOTES:
        note = DEFAULT_NOTE[tone]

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
        "sections": [facts, lantern, tempest],
        "status": " + ".join(missing) + " FEED UNAVAILABLE" if missing else "",
    }
