"""Single-observation eligibility for stationary NOR14 training.

PHOTONS receives SYSTEM's GNSS announcement with each live fragment. Never
select a named SYSTEM location here: doing so commands time-only operation.
The caller owns dwell, fix progression, campaign boundaries and persistence.
"""
from datetime import datetime
import math


RADIUS_M = 100.
MAX_MPH = .5
MIN_SATELLITES = 12
MAX_HDOP = 1.5
MAX_AGE_S = 3.           # Oldest receiver input through SYSTEM receipt
MAX_CONTEXT_MS = 1000.  # Never pair a backlog with the current parking site


def _point(latitude, longitude):
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
        raise ValueError("invalid coordinates")
    return math.radians(latitude), math.radians(longitude)


def _distance(point, center):
    lat, lon = point
    a, b = center
    h = math.sin((a-lat)/2)**2 + math.cos(a)*math.cos(lat)*math.sin((b-lon)/2)**2
    return 12_742_000 * math.asin(math.sqrt(min(1., h)))


def _utc(value):
    stamp = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if stamp.tzinfo is None:
        raise ValueError("GNSS time must identify UTC")
    return stamp.timestamp()


def evidence(row, site):
    """Report why one fragment can or cannot contribute to parked dwell."""
    result = dict(reason="NO_SITE", distance_m=None, speed_mph=None, fix=None, fix_second=None)
    try:
        center = _point(site["latitude"], site["longitude"])
        result["reason"] = "NO_FIX"
        g = row["gnss"]
        nav = g["navigation"]
        point = _point(nav["latitude_deg"], nav["longitude_deg"])
        mph = nav["speed_knots"] * (1852 / 1609.344)
        if not math.isfinite(mph) or mph < 0:
            return result
        fix = _utc(nav["fix_utc"])
        distance = _distance(point, center)
        result.update(fix=nav["fix_utc"], fix_second=int(fix),
                      distance_m=round(distance, 2), speed_mph=round(mph, 4))

        # The announcement is for the upcoming PPS. Its freshness alone
        # doesn't prove the receiver was still emitting navigation data.
        result["reason"] = "STALE_FIX"
        a = g["announcement"]
        timing = row["context_timing"]
        target = _utc(g["next_utc"])
        age, delay = nav["oldest_age_s"], a["source_age_s"]
        if not (a["source_fresh"] is True and a["matched_target_utc"] is True
                and 0 <= timing["context_after_ingress_ms"] <= MAX_CONTEXT_MS
                and 0 <= timing["round_trip_ms"] <= MAX_CONTEXT_MS
                and 0 <= age and 0 <= delay and age + delay <= MAX_AGE_S
                and 0 <= target - fix <= 2
                and -0.5 <= _utc(timing["context_at_utc"]) - target <= 1.5):
            return result

        result["reason"] = "GNSS_QUALITY"
        if (g["integrity"]["pos_mode"] != "NAV"
                or (row.get("location") or {}).get("requested_mode") == "TO"
                or (g.get("survey_mode") or {}).get("commanded_mode") == "TO"):
            return dict(result, reason="NOT_NAV")
        if not (g["time_valid"] is True and g["pps_valid"] is True
                and g["integrity"]["traim"] == "OK"
                and g["discipline"]["freq_mode_name"] == "FINE_LOCK"
                and g["discipline"]["alarm"] == 0
                and nav["satellites"] >= MIN_SATELLITES and 0 < nav["hdop"] <= MAX_HDOP):
            return result
        if mph >= MAX_MPH:
            return dict(result, reason="MOVING")
        return dict(result, reason="PARKED" if distance <= RADIUS_M else "AWAY")
    except (KeyError, TypeError, ValueError, OverflowError, AttributeError):
        # Optional navigation context has no authority to interrupt RAW.
        return result
