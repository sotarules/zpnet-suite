"""Teensy-owned PT1000 observations mirrored into Pi SYSTEM context.

Independent of the slow platform poller; REPORT performs no hardware I/O.
Fresh conversions enter SYSTEM's temperature mean once each. The direct Teensy
RTD_REPORT remains instantaneous, preserving the firmware's forensic evidence.
"""

import copy
import math
import time

from zpnet.processes.system.temperature import accept_temperature, build_sensor_status, feature_status
from zpnet.shared.temperature import TEMPERATURE_POLICY

_POLICY = TEMPERATURE_POLICY["sources"]["rtd"]
POLL_SECONDS = _POLICY["sample_period_ms"] / 1000
AFTER_CONVERSION_S = 0.10
MIN_POLL_INTERVAL_S = 0.25


def _accept_reading(reading: dict, request_started: float) -> None:
    """Store a complete response; never merge old temperature into new faults."""
    if not isinstance(reading, dict) or reading.get("schema") != "PT1000_MAX31865_V1":
        raise ValueError("missing PT1000_MAX31865_V1 response")
    item = copy.deepcopy(reading)
    if item.get("status") == "OK":
        for key in ("temperature_c", "resistance_ohms", "age_ms"):
            value = item.get(key)
            if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
                raise ValueError(f"invalid RTD {key}")
        if item["age_ms"] < 0:
            raise ValueError("negative RTD sample age")
    else:
        item.pop("temperature_c", None)
        item.pop("resistance_ohms", None)
    key = (item["sample_sequence"], item["sampled_at_ms32"]) if item["status"] == "OK" else ()
    accept_temperature("rtd", item, key, request_started)


def _unavailable(reason: str) -> None:
    accept_temperature("rtd", {
        "source": _POLICY["source"],
        "schema": _POLICY["schema"],
        "status": "UNAVAILABLE",
        "error": reason,
    }, (), time.monotonic())


def build_rtd_status() -> dict:
    return build_sensor_status("rtd")



def rtd_feature_status() -> str:
    """Derive readiness from the same aging cache used by SYSTEM.REPORT."""
    return feature_status(build_rtd_status()["status"])


def rtd_monitor() -> None:
    from zpnet.processes.processes import send_command

    adjusted_key = None
    while True:
        started = time.monotonic()
        interval = POLL_SECONDS
        try:
            response = send_command(
                machine="TEENSY", subsystem="SYSTEM", command="RTD_REPORT",
                retries=1, retry_delay_s=0.0,
            )
            if not isinstance(response, dict) or not response.get("success"):
                raise RuntimeError("Teensy SYSTEM.RTD_REPORT unavailable")
            reading = response.get("payload")
            _accept_reading(reading, started)
            # Two independent 1 Hz loops can stay just out of phase. Aim for
            # shortly after the next conversion. Advance at most one poll per
            # conversion, even if the Teensy keeps returning the same sample.
            # Only adjust scheduling. Preserve age and the request start above.
            if reading["status"] == "OK":
                key = reading["sample_sequence"], reading["sampled_at_ms32"]
                age = reading["age_ms"] / 1000
                if key != adjusted_key and AFTER_CONVERSION_S < age < _POLICY["maximum_age_ms"] / 1000:
                    interval = max(MIN_POLL_INTERVAL_S, POLL_SECONDS - age + AFTER_CONVERSION_S)
                    adjusted_key = key
        except Exception as exc:
            _unavailable(str(exc))
        time.sleep(max(0.05, interval - (time.monotonic() - started)))
