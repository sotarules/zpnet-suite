"""NOR15 revision 1. Fixed-drive paired LAP, no feedback and no learning."""
from zpnet.processes.photons import nor14_alpha, nor14_calibration as cal
from zpnet.shared.photons_voltage import (
    NOR15_MODEL, QFI4_ACQUISITION_ID, NOR11_MODEL, photons_race_health,
)

# Prior 1.85 V step 1 only. Threshold is an operator-confirmed physical setting.
CODE = 48496
WF = 0.43821969510601977
THRESHOLD = 349
PIN = dict(profile=NOR15_MODEL, revision=1, policy="FIXED_PAIR_V1", sensor="paired",
           fall_weight=WF, threshold_mv=THRESHOLD, dac_code=CODE,
           pd_range_c=[28., 32.], rtd_range_c=[28., 31.5], min_delta_ns=1.,
           high_delay_ns=4700, cadence_hz=1000)


def drive_ok(dac):
    return (dac.get("mode") == "MANUAL" and dac.get("state") == "CONFIGURED"
            and dac.get("commanded_code") == dac.get("readback_input_code") == CODE)


def temperature(sensor):
    if sensor and sensor.get("status") == "OK" and sensor.get("age_ms") is not None and 0 <= sensor["age_ms"] <= 3000:
        return sensor.get("raw_temperature_c")


def race_health(ph):
    race = ph["race"]
    return photons_race_health(dict(n=race["flight_ns"]["n"],
        missed=race["missed_this_fragment"], spurious=race.get("spurious_this_fragment"),
        excluded=ph["science"]["excluded"]["count_this_fragment"]), race)


def reason(row, edge, high, low, delta, pd, rtd):
    campaign = row.get("campaign")
    if campaign is not None and campaign.get("nor14_pin") != PIN:
        return "PIN_MISMATCH"
    if not drive_ok(row.get("laser_dac") or {}):
        return "DRIVE"
    ph = row["photons"]
    race = ph["race"]
    if (ph["stats"]["acquisition_id"] != QFI4_ACQUISITION_ID
            or ph["voltage_normalization"]["model_id"] != NOR11_MODEL
            or ph["pd_out"].get("high_delay_target_ns") != PIN["high_delay_ns"]
            or race.get("applied_laps_per_second") != PIN["cadence_hz"]):
        return "CONFIGURATION"
    if edge["status"] != "OK" or edge["n"] != edge["input"]:
        return "PAIRS"
    if race_health(ph) != "NOMINAL":
        return "HEALTH"
    if delta < PIN["min_delta_ns"]:
        return "CROSSOVER" if abs(delta) < 1 else "OTHER_SIDE"
    if high is None or low is None or not low < THRESHOLD < high:
        return "SIGNAL"
    for key, value in (("pd", pd), ("rtd", rtd)):
        lo, hi = PIN[key+"_range_c"]
        if value is None or not lo <= value <= hi:
            return key.upper()+"_TEMP"
    return "PROVISIONAL"


def apply(row):
    ph = row["photons"]
    edge = row["nor14_alpha"] = nor14_alpha.preview(ph, WF)
    delta = edge["fall_ns"] - edge["rise_ns"] if edge["status"] == "OK" else None
    high, low = cal._high1(ph), cal._low1(ph["pd_out"])
    pd = temperature((row.get("environment") or {}).get("pd"))
    rtd = temperature(row.get("rtd"))
    status = reason(row, edge, high, low, delta, pd, rtd)
    lap = edge["lap_ns"] if status == "PROVISIONAL" else None
    row["nor14_calibration"] = dict(PIN, schema="PI_PHOTONS_NOR15_V1", mode=NOR15_MODEL,
        q=None, direction="ALL", status=status, gate=dict(reason=status),
        high1_mv=high, low1_mv=low, delta_ns=delta, pd_c=pd, rtd_c=rtd,
        crossover=abs(delta) < 1 if delta is not None else None,
        b_ns=0., lap_ns=lap, high1=dict(high1_mv=high, status="DIAGNOSTIC"))


# Operational advisory only. This never admits/rejects a LAP or changes the pin.
STABILITY_LIMIT_C = 0.20


def readiness(row):
    c, lap, edge = row["nor14_calibration"], row["nor12r"], row["nor14_alpha"]
    checks = {}

    def lamp(key, ok, good, bad, detail="", waiting=False):
        checks[key] = dict(status="NOMINAL" if ok else "INITIALIZING" if waiting else "HOLD",
                           label=good if ok else bad, detail=detail)

    dac = row.get("laser_dac") or {}
    lamp("LASER_DRIVE", drive_ok(dac), "FIXED", "CHECK DAC",
         f"{dac['commanded_dac_v']:.3f} V" if dac.get("commanded_dac_v") is not None else "")
    high, low, d = c["high1_mv"], c["low1_mv"], c["delta_ns"]
    measured = None not in (high, low)
    lamp("OPTICAL_SIGNAL", measured and low < THRESHOLD < high, "NOMINAL",
         "THRESHOLD" if measured else "NO SIGNAL",
         f"{low:.1f} / {THRESHOLD} / {high:.1f} mV" if measured else "")
    lamp("EDGE_SEPARATION", d is not None and d >= PIN["min_delta_ns"], "NOMINAL",
         "NO EDGES" if d is None else "CROSSOVER" if abs(d) < 1 else "OTHER SIDE",
         f"{d:+.3f} ns" if d is not None else "")
    sensors = (("pd", c["pd_c"]), ("rtd", c["rtd_c"]))
    outside = []
    for key, value in sensors:
        lo, hi = PIN[key+"_range_c"]
        if value is None or not lo <= value <= hi:
            outside.append(key.upper())
    lamp("THERMAL_ENVELOPE", not outside, "NOMINAL", "/".join(outside)+" HOLD",
         "  ".join(k.upper()+" "+(f"{v:.2f} C" if v is not None else "---") for k,v in sensors))
    pairs = edge["status"] == "OK" and edge["n"] == edge["input"]
    health = race_health(row["photons"])
    fault = lap["reason"] in ("PIN_MISMATCH", "CONFIGURATION", "NO_ACCEPTED_RACES")
    lamp("PAIR_ACQUISITION", pairs and not fault and health == "NOMINAL", "COMPLETE",
         lap["reason"] if fault else "PAIR LOSS" if not pairs else health,
         f"{edge.get('n') or 0}/{edge.get('input') or 0}")

    windows = row["temperature_stats"]["windows"]
    diffs = {}
    for key, _ in sensors:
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

    blocked = [k for k, value in checks.items() if value["status"] != "NOMINAL"]
    if lap["lap_ns"] is None and not blocked:
        blocked.append(lap["reason"])
    lamp("SCIENCE_READY", not blocked, "READY", "HOLD")
    return dict(status=checks["SCIENCE_READY"]["status"], checks=checks,
                blockers=blocked, stability_limit_c=STABILITY_LIMIT_C,
                mean_60_minus_600_c=diffs)
