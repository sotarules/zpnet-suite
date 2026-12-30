"""NOR15 paired LAP. The fixed weight never operates the drive."""
from zpnet.processes.photons import nor14_alpha, nor14_calibration as cal
from zpnet.processes.photons.servo import MIN_CODE, Q_MIN_CODE, Q_WINDOW
from zpnet.shared.photons_voltage import (
    NOR15_MODEL, QFI4_ACQUISITION_ID, NOR11_MODEL, photons_race_health, SERVO_THRESHOLD_MV,
)

# Prior 1.85 V step 1 only. Threshold is an operator-confirmed physical setting.
CODE = 48496
WF = 0.43821969510601977
THRESHOLD = SERVO_THRESHOLD_MV
PIN = dict(profile=NOR15_MODEL, revision=1, policy="FIXED_PAIR_V1", sensor="paired",
           fall_weight=WF, threshold_mv=THRESHOLD, dac_code=CODE,
           rtd_range_c=[28., 31.5], min_delta_ns=1.,
           high_delay_ns=4700, cadence_hz=1000)


# Keep the original campaign pin immutable. Applying its weight across
# multiple drive codes is a separate provisional experiment.
SERVO_PIN = dict(PIN, revision=2, policy="SERVO_PAIR_V1", dac_code=None)


# Coyote375, sequences 710724..711323. Two constants, no live refit.
COYOTE = dict(PIN, revision=3, policy="FIXED_PAIR_V2", threshold_mv=375,
              fall_weight=0.698693, b_ns=10.629809, edge_sign=-1, min_pair_pct=99,
              rtd_range_c=[32., 34.5])


def pin(dac):
    if dac.get("threshold_mv") == COYOTE["threshold_mv"]:
        if dac.get("mode") == "SERVO_Q":
            return dict(COYOTE, revision=4, policy="SERVO_Q_PAIR_V1", dac_code=None,
                        target_q=dac["servo_target_q"])
        return dict(COYOTE)
    return dict(SERVO_PIN if dac.get("mode") == "SERVO" else PIN)


def drive_ok(dac):
    code = dac.get("commanded_code")
    return (dac.get("state") == "CONFIGURED" and code is not None
            and code == dac.get("readback_input_code")
            and ((dac.get("mode") == "MANUAL" and code == CODE)
                 or (dac.get("mode") == "SERVO_Q" and dac.get("threshold_mv") == 375
                     and 0 < (dac.get("servo_target_q") or 0) < 1 and Q_MIN_CODE <= code <= CODE)
                 or (dac.get("mode") == "SERVO" and dac.get("threshold_mv") == THRESHOLD
                     and dac.get("servo_target_mv") is not None
                     and MIN_CODE <= code <= CODE)))


def temperature(sensor):
    if sensor and sensor.get("status") == "OK" and sensor.get("age_ms") is not None and 0 <= sensor["age_ms"] <= 3000:
        return sensor.get("raw_temperature_c")


def race_health(ph):
    race = ph["race"]
    return photons_race_health(dict(n=race["flight_ns"]["n"],
        missed=race["missed_this_fragment"], spurious=race.get("spurious_this_fragment"),
        excluded=ph["science"]["excluded"]["count_this_fragment"]), race)


def separated(cfg, delta):
    return delta is not None and cfg.get("edge_sign", 1) * delta >= cfg["min_delta_ns"]


def reason(row, edge, high, low, delta, cfg):
    dac = row.get("laser_dac") or {}
    campaign = row.get("campaign")
    if campaign is not None:
        saved = dict(campaign.get("nor14_pin") or {})
        saved.pop("pd_range_c", None)  # Retired advisory field on older campaigns.
        if saved != cfg:
            return "PIN_MISMATCH"
    if dac.get("threshold_mv") != cfg["threshold_mv"]:
        return "CONFIGURATION"
    if not drive_ok(dac):
        return "DRIVE"
    ph = row["photons"]
    race = ph["race"]
    if (ph["stats"]["acquisition_id"] != QFI4_ACQUISITION_ID
            or ph["voltage_normalization"]["model_id"] != NOR11_MODEL
            or ph["pd_out"].get("high_delay_target_ns") != cfg["high_delay_ns"]
            or race.get("applied_laps_per_second") != cfg["cadence_hz"]):
        return "CONFIGURATION"
    if edge["status"] != "OK" or 100 * edge["n"] < cfg.get("min_pair_pct", 100) * edge["input"]:
        return "PAIRS"
    if race_health(ph) != "NOMINAL":
        return "HEALTH"
    if not separated(cfg, delta):
        return "CROSSOVER" if abs(delta) < 1 else "OTHER_SIDE"
    if high is None or low is None or not low < cfg["threshold_mv"] < high:
        return "SIGNAL"
    # Science readiness is independent of applying the fixed calibration.
    return "APPLIED" if cfg["revision"] == COYOTE["revision"] else "PROVISIONAL"


def apply(row):
    ph = row["photons"]
    cfg = pin(row.get("laser_dac") or {})
    edge = row["nor14_alpha"] = nor14_alpha.preview(ph, cfg["fall_weight"])
    delta = edge["fall_ns"] - edge["rise_ns"] if edge["status"] == "OK" else None
    high, low = cal._high1(ph), cal._low1(ph["pd_out"])
    pd = temperature((row.get("environment") or {}).get("pd"))
    rtd = temperature(row.get("rtd"))
    status = reason(row, edge, high, low, delta, cfg)
    b = cfg.get("b_ns", 0.)
    lap = edge["lap_ns"] + b if status in ("APPLIED", "PROVISIONAL") else None
    row["nor14_calibration"] = dict(cfg, schema="PI_PHOTONS_NOR15_V1", mode=NOR15_MODEL,
        q=None, direction="ALL", status=status, gate=dict(reason=status),
        high1_mv=high, low1_mv=low, delta_ns=delta, pd_c=pd, rtd_c=rtd,
        crossover=abs(delta) < 1 if delta is not None else None,
        b_ns=b, lap_ns=lap, high1=dict(high1_mv=high, status="DIAGNOSTIC"))


# Operational advisory only. This never admits/rejects a LAP or changes the pin.
STABILITY_LIMIT_C = 0.20
SCIENCE_Q_TOLERANCE = .0050  # Operational trial, independent of the actuator deadband.


def readiness(row):
    c, lap, edge = row["nor14_calibration"], row["nor12r"], row["nor14_alpha"]
    checks = {}

    def lamp(key, ok, good, bad, detail="", waiting=False):
        checks[key] = dict(status="NOMINAL" if ok else "INITIALIZING" if waiting else "HOLD",
                           label=good if ok else bad, detail=detail)

    dac = row.get("laser_dac") or {}
    servo = row.get("servo") or {}
    active = dac.get("mode") in ("SERVO", "SERVO_Q")
    status = servo.get("status", "HOLD")
    matched = (servo.get("enabled") and servo.get("target_mv") == dac.get("servo_target_mv")
               and servo.get("target_q") == dac.get("servo_target_q"))
    label = status if active else "FIXED"
    ready = not servo.get("enabled")
    if not drive_ok(dac) or (active and not matched) or (not active and not ready):
        ready, label = False, "CHECK DAC"
    elif dac.get("mode") == "SERVO_Q":
        # WAIT, UP and DOWN can all be healthy tracking. Rails, warmup and
        # faults remain holds even when the last error was small.
        ready = False
        if status in ("LOCKED", "TRACKING"):
            mean = servo.get("mean_q")
            if servo.get("samples") != Q_WINDOW or mean is None:
                label = "NO Q30"
            elif abs(mean - dac["servo_target_q"]) <= SCIENCE_Q_TOLERANCE + 1e-12:
                ready = True
            else:
                label = "OUT OF BAND"
    elif active:
        ready = status == "LOCKED"
    lamp("LASER_DRIVE", ready, label, label,
         f"{dac['commanded_dac_v']:.3f} V" if dac.get("commanded_dac_v") is not None else "")
    high, low, d = c["high1_mv"], c["low1_mv"], c["delta_ns"]
    measured = None not in (high, low)
    threshold = dac.get("threshold_mv")
    lamp("OPTICAL_SIGNAL", measured and threshold == c["threshold_mv"] and low < threshold < high, "NOMINAL",
         "THRESHOLD" if measured else "NO SIGNAL",
         f"{low:.1f} / {threshold:g} / {high:.1f} mV" if measured and threshold is not None else "")
    lamp("EDGE_SEPARATION", separated(c, d), "NOMINAL",
         "NO EDGES" if d is None else "CROSSOVER" if abs(d) < 1 else "OTHER SIDE",
         f"{d:+.3f} ns" if d is not None else "")
    rtd = c["rtd_c"]
    lo, hi = c["rtd_range_c"]
    inside = rtd is not None and lo <= rtd <= hi
    if rtd is None:
        reading, side = "---", ""
    else:
        reading = f"{rtd:.4f}"
        side = "IN" if inside else "<" if rtd < lo else ">"
    lamp("THERMAL_ENVELOPE", inside, "NOMINAL", "RTD HOLD",
         f"RTD {reading:>7} {side:>2} [{lo:g},{hi:g}] C")
    pairs = edge["status"] == "OK" and edge["n"] == edge["input"]
    health = race_health(row["photons"])
    fault = lap["reason"] in ("PIN_MISMATCH", "CONFIGURATION", "NO_ACCEPTED_RACES")
    lamp("PAIR_ACQUISITION", pairs and not fault and health == "NOMINAL", "COMPLETE",
         lap["reason"] if fault else "PAIR LOSS" if not pairs else health,
         f"{edge.get('n') or 0}/{edge.get('input') or 0}")

    windows = row["temperature_stats"]["windows"]
    diffs = {}
    for key in ("pd", "rtd"):
        a, b = (windows.get(span, {}).get(key, {}) for span in ("60", "600"))
        if a.get("complete") and b.get("complete"):
            diffs[key] = a["mean_c"] - b["mean_c"]
    warm = len(diffs) != 2
    stable = not warm and all(abs(x) <= STABILITY_LIMIT_C + 1e-9 for x in diffs.values())
    lamp("THERMAL_STABILITY", stable, "STABLE", "WARMUP" if warm else "DRIFT",
         "  ".join(f"{k.upper()} {v:+.3f} C" for k,v in diffs.items()), warm)
    window = row["lap_scatter"]["windows"]["10_min"]
    n = window["n"]
    mature = n == window["span_seconds"] == 600
    lamp("POPULATION", mature, "MATURE", "FILLING" if window["span_seconds"] < 600 else "GAPS",
         f"{n}/600 s", window["span_seconds"] < 600)

    # Keep the stability diagnostic available to SYSTEM without gating science.
    blocked = [k for k, value in checks.items()
               if k != "THERMAL_STABILITY" and value["status"] != "NOMINAL"]
    if lap["lap_ns"] is None and not blocked:
        blocked.append(lap["reason"])
    lamp("SCIENCE_READY", not blocked, "READY", "HOLD")
    return dict(status=checks["SCIENCE_READY"]["status"], checks=checks,
                blockers=blocked, science_q_tolerance=SCIENCE_Q_TOLERANCE,
                stability_limit_c=STABILITY_LIMIT_C,
                mean_60_minus_600_c=diffs)
