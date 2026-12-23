"""Formatting shared by the ZPNet operator displays."""

from fractions import Fraction
from zpnet.shared.nor14_grid import baseline_ns
from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE

from zpnet.shared.photons_voltage import NOR9_1_MODEL, NOR10_MODEL, NOR11_MODEL, NOR_H_WINDOWS, nor_h_label, VOLTAGE_MODELS


def nor14_baseline(model):
    """The fixed training target shared by q and HIGH1 in this revision."""
    lap = baseline_ns(model)
    return "Baseline LAP unset" if lap is None else f"Baseline LAP {lap:.9f} ns"


def photons_model_label(model_id):
    """Most older acquisition IDs spell their display label in four ASCII bytes."""
    if model_id is None:
        return None
    if model_id in NOR_H_WINDOWS:
        return nor_h_label(model_id)
    names = {NOR11_MODEL: "NOR11", NOR10_MODEL: "NOR10", NOR9_1_MODEL: "NOR9.1"}
    if model_id in names:
        return names[model_id]
    return VOLTAGE_MODELS[model_id][0].to_bytes(4, "big").decode("ascii")


def fixed_fraction_cell(value: Fraction | None, decimals: int, width: int, *, signed=False) -> str:
    """Round once, ties-to-even, using integer arithmetic through rendering."""
    if value is None:
        return f"{'---':>{width}}"
    scale = 10 ** decimals
    scaled = round(value * scale)
    whole, fraction = divmod(abs(scaled), scale)
    # A rounded zero has no negative sign, even after a small negative delta.
    sign = "-" if scaled < 0 else "+" if signed else ""
    text = f"{sign}{whole}.{fraction:0{decimals}d}"
    return f"{text:>{width}}"


def ocxo_tau(ratio, lane):
    """Return the 15-place TAU recorded alongside the exact physical counts."""
    reference = ratio["gnss_ns"]
    if not reference:
        return None
    return fixed_fraction_cell(Fraction(ratio[lane + "_ns"], reference), 15, 0)


def window_label(window):
    return {"60_sec": "60-SEC", "10_min": "10-MIN", "60_min": "1-HOUR"}.get(window, "---")


def optical_summary(photons, fallback_rtd=None, *, fallback_pd=None):
    """Display the PHOTONS reference and reading, or just the raw sensor."""
    photons = photons or {}
    monitor = photons.get("temperature_monitor")
    if monitor is not None:
        # Archived monitors had an implicit RTD source.
        label = "BME PD" if monitor.get("source") == OPTICAL_TEMPERATURE_SOURCE else "MAX31865"
        return {"current_c": monitor["current_c"], "target_c": monitor["target_c"], "sensor_label": label}

    pd = (photons.get("environment") or {}).get("pd") or fallback_pd or {}
    rtd = photons.get("rtd") or fallback_rtd or {}
    legacy = not pd and bool(rtd) and rtd.get("status") != "RETIRED"
    sensor = rtd if legacy else pd
    current = sensor.get("raw_temperature_c") if sensor.get("status") == "OK" else None
    return {"current_c": current, "target_c": None, "sensor_label": "MAX31865" if legacy else "BME PD"}


def altitude_text(altitude_m, *, signed=False) -> str:
    """Render GNSS or barometric altitude as integer meters (feet)."""
    if altitude_m is None:
        return "---"
    meters = float(altitude_m)
    spec = "+,d" if signed else ",d"
    return f"{round(meters):{spec}} ({round(meters / 0.3048):{spec}})"


def ocxo_mean_text(mean):
    """Format the full-span clock mean and its signed offset from one GNSS second."""
    if mean is None:
        return "---"
    return f"{mean:,.3f} ({mean - 1_000_000_000:+.3f})"


def ocxo_window_text(current, last, lane, *, format_mean=ocxo_mean_text):
    if current and lane in current:
        return format_mean(current[lane])
    if last and lane in last:
        return format_mean(last[lane]) + " LAST"
    return "---"


def ocxo_ratio_text(ratio, lane):
    """Format the campaign's raw count ratio and completed PPS intervals."""
    if ratio is None:
        return "---"
    value = ratio[lane + "_ppb"]
    reading = "---" if value is None else f"{value:+.6f} ppb"
    return f"{reading} (n={ratio['n']:,})"
