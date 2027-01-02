"""NOR15 paired LAP. The fixed weight never operates the drive."""
from zpnet.processes.photons import nor12r, nor14_alpha, nor14_calibration as cal
from zpnet.processes.photons.servo import MIN_CODE, Q_MIN_CODE, Q_WINDOW, rise_drive_ok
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
    if not nor14_alpha.meets_pair_yield(edge, cfg.get("min_pair_pct", 100)):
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
SCIENCE_Q_TOLERANCE = .0050
RISE_Q_TOLERANCE = .0150
RISE_RTD_RANGE_C = (31.5, 34.5)


class RtdGrace:
    """Live PHOTONS worker only. Age the conversion, never the failure."""
    LIMIT_MS = 10_000

    def __init__(self):
        self.generation = self.key = self.value = self.sample_ms = None

    def observe(self, row, context_ms, now_ms):
        generation = row["photons"]["recovery"]["generation"]
        if generation != self.generation:
            self.generation = generation
            self.key = self.value = self.sample_ms = None

        sensor = row.get("rtd") or {}
        # An older OK conversion can still be retained, never refreshed.
        value = sensor.get("raw_temperature_c")
        if (sensor.get("status") == "OK" and value is not None
                and sensor.get("age_ms") is not None and sensor["age_ms"] >= 0):
            key = (sensor["sample_sequence"], sensor["sampled_at_ms32"])
            stamp = context_ms - sensor["age_ms"]
            if key == self.key:
                # Repeated SYSTEM reports cannot extend the same conversion.
                self.sample_ms = min(self.sample_ms, stamp)
            else:
                # A new out-of-range conversion must supersede the old one too.
                self.key, self.sample_ms, self.value = key, stamp, value

        if self.sample_ms is None:
            return None, None
        age = now_ms - self.sample_ms
        if not 0 <= age <= self.LIMIT_MS:
            return None, None
        retained = temperature(sensor) is None or age > 3000
        return self.value, age if retained else None


def readiness(row, *, rtd_witness=None):
    lap = row["nor12r"]
    edge = row.get("nor14_alpha") or {}
    c = row.get("nor14_calibration") or {}
    pinned = lap.get("model") == NOR15_MODEL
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
    drive = drive_ok(dac)
    # Both NOR14 axes use the same SERVO-Q envelope as paired rise.
    auto341 = (not pinned and c.get("mode") in ("AUTO", "FROZEN")
               and c.get("threshold_mv") == dac.get("threshold_mv") == 341
               and dac.get("mode") == "SERVO_Q"
               # Older applied rows predate the profile target witness and required 0.380.
               and dac.get("servo_target_q") == c.get("target_q", .380))
    paired341 = auto341 or (not pinned and c.get("mode") == "RISE_ONLY" and dac.get("threshold_mv") == 341)
    tolerance = RISE_Q_TOLERANCE if paired341 else SCIENCE_Q_TOLERANCE
    if paired341:
        drive = rise_drive_ok(dac)
        if not active:
            label = "MANUAL"
    elif not pinned and dac.get("mode") == "MANUAL":
        # Outside NOR15 there is no fixed-code pin. Check actual readback.
        code = dac.get("commanded_code")
        drive = (dac.get("state") == "CONFIGURED" and code is not None
                 and code == dac.get("readback_input_code")
                 and 0 < code <= dac.get("max_code", CODE) and not dac.get("last_error"))
        label = "MANUAL"
    if not drive or (active and not matched) or (not active and not ready):
        ready, label = False, "CHECK DAC"
    elif dac.get("mode") == "SERVO_Q":
        # WAIT, UP and DOWN can all be healthy tracking. Rails, warmup and
        # faults remain holds even when the last error was small.
        ready = False
        if status in ("LOCKED", "TRACKING"):
            mean = servo.get("mean_q")
            if servo.get("samples") != Q_WINDOW or mean is None:
                label = "NO Q30"
            elif abs(mean - dac["servo_target_q"]) <= tolerance + 1e-12:
                ready = True
            else:
                label = "OUT OF BAND"
    elif active:
        ready = status == "LOCKED"
    lamp("LASER_DRIVE", ready, label, label,
         f"{dac['commanded_dac_v']:.3f} V" if dac.get("commanded_dac_v") is not None else "")
    threshold = dac.get("threshold_mv")
    if pinned:
        high, low, d = c["high1_mv"], c["low1_mv"], c["delta_ns"]
        expected = c["threshold_mv"]
        edge_ok = separated(c, d)
        rtd = c["rtd_c"]
        lo, hi = c["rtd_range_c"]
    else:
        # Read the physical witnesses even when the LAP uses no correction.
        ph = row["photons"]
        high, low = cal._high1(ph), cal._low1(ph["pd_out"])
        expected = c.get("threshold_mv", threshold)
        d = (edge["fall_ns"] - edge["rise_ns"]
             if edge.get("status") == "OK" else None)
        edge_ok = d is not None and abs(d) >= 1.
        rtd = temperature(row.get("rtd"))
        lo, hi = (RISE_RTD_RANGE_C if paired341 else
                  COYOTE["rtd_range_c"] if threshold in (341, 375)
                  else PIN["rtd_range_c"] if threshold == THRESHOLD else (None, None))
    measured = None not in (high, low)
    lamp("OPTICAL_SIGNAL", measured and threshold is not None and threshold == expected
         and low < threshold < high, "NOMINAL",
         "THRESHOLD" if measured else "NO SIGNAL",
         f"{low:.1f} / {threshold:g} / {high:.1f} mV" if measured and threshold is not None else "")
    lamp("EDGE_SEPARATION", edge_ok, "NOMINAL",
         "NO EDGES" if d is None else "CROSSOVER" if abs(d) < 1 else "OTHER SIDE",
         f"{d:+.3f} ns" if d is not None else "")
    # Only this advisory uses a retained value. Leave row, calibration,
    # statistics and the LAP decision untouched.
    retained_ms = None
    if rtd_witness is not None:
        rtd, retained_ms = rtd_witness
    inside = lo is not None and rtd is not None and lo <= rtd <= hi
    if rtd is None:
        reading, side = "---", ""
    else:
        reading = f"{rtd:.4f}"
        side = "IN" if inside else "" if lo is None else "<" if rtd < lo else ">"
    if lo is None:
        lamp("THERMAL_ENVELOPE", False, "NOMINAL", "NO RANGE", f"RTD {reading} C")
    else:
        label = "RETAINED" if retained_ms is not None else "NOMINAL"
        bad_rtd = "NO RTD" if rtd is None and (not pinned or rtd_witness is not None) else "RTD HOLD"
        detail = f"RTD {reading:>7} {side:>2} [{lo:g},{hi:g}] C"
        if retained_ms is not None:
            detail += f"  AGE {retained_ms / 1000:.1f} s"
        lamp("THERMAL_ENVELOPE", inside, label, bad_rtd, detail)
    # Keep the original NOR15 pins at 100%. Coyote carries its own minimum.
    min_pair_pct = c.get("min_pair_pct", 100) if pinned else nor14_alpha.MIN_PAIR_PCT
    pairs = nor14_alpha.meets_pair_yield(edge, min_pair_pct)
    pair_label = "COMPLETE" if edge.get("n") == edge.get("input") else "ACCEPTED"
    health = race_health(row["photons"])
    fault = lap.get("reason") in ("PIN_MISMATCH", "CONFIGURATION", "NO_ACCEPTED_RACES")
    lamp("PAIR_ACQUISITION", pairs and not fault and health == "NOMINAL", pair_label,
         lap["reason"] if fault else "PAIR LOSS" if not pairs else health,
         f"{edge.get('n') or 0}/{edge.get('input') or 0}")

    windows = (row.get("temperature_stats") or {}).get("windows", {})
    diffs = {}
    for key in ("pd", "rtd"):
        a, b = (windows.get(span, {}).get(key, {}) for span in ("60", "600"))
        if a.get("complete") and b.get("complete"):
            diffs[key] = a["mean_c"] - b["mean_c"]
    warm = len(diffs) != 2
    stable = not warm and all(abs(x) <= STABILITY_LIMIT_C + 1e-9 for x in diffs.values())
    lamp("THERMAL_STABILITY", stable, "STABLE", "WARMUP" if warm else "DRIFT",
         "  ".join(f"{k.upper()} {v:+.3f} C" for k,v in diffs.items()), warm)
    window = (row.get("lap_scatter") or {}).get("windows", {}).get("10_min", {})
    n, span = window.get("n", 0), window.get("span_seconds", 0)
    mature = n == span == 600
    lamp("POPULATION", mature, "MATURE", "FILLING" if span < 600 else "GAPS",
         f"{n}/600 s", span < 600)

    # Keep the stability diagnostic available to SYSTEM without gating science.
    blocked = [k for k, value in checks.items()
               if k != "THERMAL_STABILITY" and value["status"] != "NOMINAL"]
    if lap.get("lap_ns") is None and not blocked:
        blocked.append(lap.get("reason") or "NO_LAP")
    # The source can be PROVISIONAL even when a learned weight was applied.
    if auto341 and lap.get("lap_ns") is not None:
        model = nor12r.NOR14_MODELS.get(c.get("sensor"))
        if not model or lap.get("model") != model:
            blocked.append("NOR14_AXIS_MISMATCH")
        elif lap.get("application") != "APPLIED":
            blocked.append(model.removeprefix("NOR14-") + "_NOT_APPLIED")
        elif lap.get("quality") == "PRIOR":
            blocked.append(model.removeprefix("NOR14-") + "_PRIOR_ONLY")
    filling = (paired341 and blocked == ["POPULATION"] and 0 < n == span < 600
               and lap.get("lap_ns") is not None)
    lamp("SCIENCE_READY", not blocked, "READY", "WARMUP" if filling else "HOLD",
         "FILLING 10-MIN WINDOW" if filling else "", waiting=filling)
    return dict(status=checks["SCIENCE_READY"]["status"], checks=checks,
                blockers=blocked, science_q_tolerance=tolerance,
                stability_limit_c=STABILITY_LIMIT_C,
                mean_60_minus_600_c=diffs)
