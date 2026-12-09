"""Operator mode names and the corresponding CLOCKS_FRAGMENT PPB populations."""

# Display name -> (firmware ppb_buckets key, nominal window in seconds).
SERVO_WINDOWS = {
    "60-SEC": ("60_sec", 60),
    "10-MIN": ("10_min", 600),
    "1-HOUR": ("60_min", 3600),
    "8-HOUR": ("8_hour", 28800),
    "24-HOUR": ("24_hour", 86400),
}
SERVO_MODES = ("OFF", "1-SEC", *SERVO_WINDOWS, "TOTAL")
# Historical observations may also carry the retired campaign controller.
RECORDED_ACTIVE_SERVO_MODES = frozenset(SERVO_MODES[1:]) | {"CAMP"}
