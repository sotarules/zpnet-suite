"""PHOTONS owns the checks. SYSTEM exposes scalar feature leaves to all consumers."""

LABELS = {
    "LASER_DRIVE": "LASER DRIVE",
    "OPTICAL_SIGNAL": "OPTICAL SIGNAL",
    "EDGE_SEPARATION": "EDGE SEPARATION",
    "THERMAL_ENVELOPE": "THERMAL ENVELOPE",
    "PAIR_ACQUISITION": "PAIR ACQUISITION",
    "THERMAL_STABILITY": "THERMAL STABILITY",
    "POPULATION": "POPULATION",
    "SCIENCE_READY": "SCIENCE READY",
}
MAX_AGE_S = 4.0


def system_features(cache):
    """One complete publication per snapshot. Never retain green on a lost feed."""
    age = cache.age_s("PHOTONS")
    if age is None:
        return dict.fromkeys(LABELS, "INITIALIZING")
    if age > MAX_AGE_S:
        return dict.fromkeys(LABELS, "HOLD")
    row = cache.get("PHOTONS") or {}
    checks = row.get("science_ready", {}).get("checks", {})
    return {key: checks.get(key, {}).get("status", "HOLD") for key in LABELS}
