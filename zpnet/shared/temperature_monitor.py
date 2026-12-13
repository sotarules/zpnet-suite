"""Instrument temperature relative to an operator target and a campaign's START."""
import json
import math
import threading

from zpnet.shared.db import open_db
from zpnet.shared.temperature import OPTICAL_TEMPERATURE_DEFAULT_C


DEFAULTS = {
    "PHOTONS": {"target_c": OPTICAL_TEMPERATURE_DEFAULT_C, "tolerance_c": 0.5},    # BME280 PD
    "CLOCKS": {"target_c": 30.00, "tolerance_c": 0.10},   # BME280 PI
}


def _settings(target_c, tolerance_c):
    values = {}
    for key, value in (("target_c", target_c), ("tolerance_c", tolerance_c)):
        if isinstance(value, bool):
            raise ValueError(f"{key} must be a finite number")
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"{key} must be a finite number") from exc
        if not math.isfinite(value):
            raise ValueError(f"{key} must be a finite number")
        values[key] = value
    if values["tolerance_c"] <= 0:
        raise ValueError("tolerance_c must be positive")
    return values


class TemperatureTarget:
    """The Pi process owns its config row. Acquisition reads immutable snapshots."""

    def __init__(self, instrument):
        self.key = ("PHOTONS_PD_TEMPERATURE_TARGET" if instrument == "PHOTONS"
                    else instrument + "_TEMPERATURE_TARGET")
        self._defaults = DEFAULTS[instrument]
        self._settings = self._defaults.copy()
        self._writer = threading.Lock()

    def settings(self):
        return self._settings.copy()

    def _read(self, conn):
        rows = conn.execute("SELECT payload FROM config WHERE config_key = %s",
                            (self.key,)).fetchall()
        if len(rows) > 1:
            raise RuntimeError(f"multiple config rows for {self.key}")
        return _settings(**rows[0]["payload"]) if rows else self._defaults.copy()

    def load(self):
        with self._writer, open_db(row_dict=True) as conn:
            self._settings = self._read(conn)
        return self.settings()

    def configure(self, args):
        """Queries and partial updates also work before the acquisition worker starts."""
        if args.keys() - {"target_c", "tolerance_c"}:
            raise ValueError("expected target_c and/or tolerance_c")
        with self._writer:
            with open_db(row_dict=True) as conn:
                settings = self._read(conn)
                if args:
                    settings = _settings(**{**settings, **args})
                    encoded = json.dumps(settings)
                    cursor = conn.execute("UPDATE config SET payload = %s::jsonb WHERE config_key = %s",
                                          (encoded, self.key))
                    if cursor.rowcount == 0:
                        conn.execute("INSERT INTO config (config_key, payload) VALUES (%s, %s::jsonb)",
                                     (self.key, encoded))
                    elif cursor.rowcount != 1:
                        raise RuntimeError(f"multiple config rows for {self.key}")
            self._settings = settings
            return self.settings()


def live_temperature(value_c, settings):
    target = settings["target_c"]
    band = settings["tolerance_c"]
    error = None
    status = "NO_DATA"
    if value_c is not None:
        if not math.isfinite(value_c):
            raise ValueError("temperature observation must be finite")
        error = value_c - target
        # Compare the inclusive endpoints directly. Subtraction first can move
        # an exact boundary (e.g. 29.51 with target 29.50) outside a 0.01 band.
        if value_c > target + band:
            status = "HIGH"
        elif value_c < target - band:
            status = "LOW"
        else:
            status = "IN_BAND"
    return {"current_c": value_c, "target_c": target, "tolerance_c": band,
            "error_c": error, "status": status,
            **({"source": settings["source"]} if "source" in settings else {})}


def new_campaign_temperature(start_c, settings):
    """Freeze the reference and band. The START witness is outside the population."""
    return {**live_temperature(None, settings), "start_c": start_c, "delta_start_c": None,
            "n": 0, "in_band_n": 0, "in_band_pct": None,
            "mean_error_c": None, "min_error_c": None, "max_error_c": None,
            "m2_c2": 0.0, "sd_c": None, "se_c": None, "rms_error_c": None}


def campaign_temperature_view(previous, value_c):
    """Update the endpoint display without counting a second."""
    row = {**previous, **live_temperature(value_c, previous)}
    start = row["start_c"]
    row["delta_start_c"] = value_c - start if start is not None and value_c is not None else None
    return row


def next_campaign_temperature(previous, value_c):
    """One temperature per accepted instrument second. The returned row can resume the run."""
    row = campaign_temperature_view(previous, value_c)
    if value_c is None:
        return row

    error = row["error_c"]
    n = previous["n"] + 1
    old_mean = previous["mean_error_c"] if previous["n"] else error
    delta = error - old_mean
    mean = old_mean + delta / n
    m2 = previous["m2_c2"] + delta * (error - mean)
    # Sample SD; SE is the nominal independent-sample SE, not a thermal accuracy bound.
    sd = math.sqrt(m2 / (n - 1)) if n > 1 else None
    in_band_n = previous["in_band_n"] + (row["status"] == "IN_BAND")
    row.update(n=n, mean_error_c=mean, m2_c2=m2,
               min_error_c=min(previous["min_error_c"], error) if previous["n"] else error,
               max_error_c=max(previous["max_error_c"], error) if previous["n"] else error,
               sd_c=sd, se_c=sd / math.sqrt(n) if sd is not None else None,
               rms_error_c=math.hypot(mean, math.sqrt(m2 / n)),
               in_band_n=in_band_n, in_band_pct=100 * in_band_n / n)
    return row
