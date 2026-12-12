"""Formatting shared by the ZPNet operator displays."""

from fractions import Fraction

from zpnet.shared.photons_voltage import NOR9_1_MODEL, NOR10_MODEL, NOR11_MODEL, NOR_H_MODEL, VOLTAGE_MODELS


def photons_model_label(model_id):
    """Most older acquisition IDs spell their display label in four ASCII bytes."""
    if model_id is None:
        return None
    names = {NOR_H_MODEL: "NOR-H", NOR11_MODEL: "NOR11", NOR10_MODEL: "NOR10", NOR9_1_MODEL: "NOR9.1"}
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


def optical_heater_text(heater):
    """Show the relay command and applied setpoint, including legacy recordings."""
    if not heater:
        return "UNAVAILABLE"
    command = {True: "ON", False: "OFF", None: "UNKNOWN"}[heater["relay_on"]]
    text = f"{heater['status']} / CMD {command}"
    target = heater.get("target_c")
    return text if target is None else f"{text} / SET {target:.3f} C"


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
