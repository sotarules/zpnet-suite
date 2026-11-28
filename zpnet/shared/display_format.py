"""Formatting shared by the ZPNet operator displays."""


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


def ocxo_window_text(current, last, lane):
    if current and lane in current:
        return ocxo_mean_text(current[lane])
    if last and lane in last:
        return ocxo_mean_text(last[lane]) + " LAST"
    return "---"
