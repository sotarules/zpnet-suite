"""Recorded Teensy voltage models; validation only, never a second correction.

NOR4 retains the HighLow2 HIGH60 fit; NOR5 uses the HighLow3 HIGH5 fit.
Their offsets preserve NOR3 at 455 mV; historical model identities never change.
NOR6 starts a separate servo-era, zero-correction baseline at 440 mV.
NOR7 adds a frozen linear residual correction fitted on NOR6-1.
NONE publishes raw GNSS-projected flight times with no voltage correction.
NOR9.1 records the fragment HIGH1 mean. Historical witnesses retain their
recorded amplitude source.
NOR8 uses the recorded synthetic temperature with a frozen linear correction.
NOR9 retains NOR8 and adds a bounded residual correction on the recorded RTD mean.
NOR9.1 continues the same RTD slope above 33.26 C. NOR10 blends its provisional
NOR9.1 cooling branch with a warming fit on lagged synthetic temperature.
NOR11 publishes the raw flight population and records HIGH1 as a diagnostic.
NOR-H translates each accepted fragment using its own HIGH1 mean.
NOR-Hn averages the last n accepted HIGH1 seconds, not the legacy NOR5 ADC pool.
NOR-H10T uses the BME PD value consumed at drain, not a later SYSTEM report.
"""
import math

QUADRATIC_MODEL = "PD200T_HIGH60_QUADRATIC_V1"  # historical NOR4
HIGH5_MODEL = "PD200T_HIGH5_QUADRATIC_V1"  # historical NOR5
SERVO_MODEL = "PD200T_HIGH5_SERVO_BASELINE_V1"  # NOR6, not a fitted calibration
SERVO_LINEAR_MODEL = "PD200T_HIGH5_SERVO_LINEAR_V1"  # NOR7, provisional NOR6-1 fit
NONE_MODEL = "NONE"
THERMAL_MODEL = "SYNTHETIC_TEMPERATURE_LINEAR_V1"  # historical NOR8
NOR9_MODEL = "SYNTHETIC_TEMPERATURE_RTD_BOUNDED_V1"
NOR9_1_MODEL = "SYNTHETIC_TEMPERATURE_RTD_UNCAPPED_V1"
NOR10_MODEL = "SYNTHETIC_TEMPERATURE_DIRECTIONAL_V1"
NOR11_MODEL = "RAW_FLIGHT_V1"
# Shared by the hypothetical calculator and the physical RAW controller.
NOR12_SECONDS = 5
NOR12_THRESHOLD_MV = 270.0
SERVO_THRESHOLD_MV = 349  # Default PD200T declaration and original SERVO / NOR15 calibration.
NOR12_GAIN_MV_PER_V = 87.35  # (347.55 - 330.08) mV / (1.80 - 1.60) V, provisional
NOR_H_MODEL = "PD200T_HIGH1_LINEAR_V1"
NOR_H5_MODEL = "PD200T_HIGH1_MEAN5_LINEAR_V1"
HIGH1_VOLTAGE_SOURCE = "PD_OUT_HIGH1_MV"
NOR9_ACQUISITION_ID = 0x4E4F5239
NOR9_1_ACQUISITION_ID = 0x4E392E31  # ASCII N9.1
NOR10_ACQUISITION_ID = 0x4E4F3130  # ASCII NO10
NOR11_ACQUISITION_ID = 0x4E4F3131  # ASCII NO11
RAW500_ACQUISITION_ID = 0x52353030  # R500: same RAW timing contract, new physical epoch
QFI4_ACQUISITION_ID = 0x51464934  # QFI4: 4 us MOD, independent rising and falling interrupts
LEGACY_Q_MODEL = "NOR14-Q"
Q_MODEL = "NOR14-QFI"
HIGH1_MODEL = "NOR14-HIGH1"
NOR15_MODEL = "NOR15"
Q_MODELS = (LEGACY_Q_MODEL, Q_MODEL, HIGH1_MODEL, NOR15_MODEL)
NOR_H_ACQUISITION_ID = 0x4E4F5248  # ASCII NORH
NOR_H5_ACQUISITION_ID = 0x4E4F4835  # ASCII NOH5
# Historical interpretation must never depend on the current build selection.
NOR_H_MODELS = {1: NOR_H_MODEL, **{
    n: f"PD200T_HIGH1_MEAN{n}_LINEAR_V1" for n in range(2, 31)
}}
NOR_H_WINDOWS = {model: n for n, model in NOR_H_MODELS.items()}
Q355_MODEL = "PD200T_H10Q355_V1"
NOR_H_WINDOWS[Q355_MODEL] = 10
H10T_MODEL = "PD200T_H10T_V1"
H10T_SOURCE = "PI.I2C1.BME280.0x77"
NOR_H_WINDOWS[H10T_MODEL] = 10
ROLLING_H = {model: n for model, n in NOR_H_WINDOWS.items() if n > 1}


def nor_h_label(model):
    if model == H10T_MODEL:
        return "NOR-H10T"
    if model == Q355_MODEL:
        return "NOR-H10Q@355"
    n = NOR_H_WINDOWS[model]
    return "NOR-H" if n == 1 else f"NOR-H{n}"


RTD_MODELS = (NOR9_MODEL, NOR9_1_MODEL, NOR10_MODEL)
THERMAL_MODELS = (THERMAL_MODEL, *RTD_MODELS)
THERMAL_TEMPERATURE_MODEL_ID = 1697807025
THERMAL_REFERENCE_C = 31.532819436
THERMAL_SLOPE_NS_PER_C = 0.848958168665
NOR9_RTD_REFERENCE_C = 32.8
NOR9_RTD_SPAN_C = 0.46
NOR9_RTD_SLOPE_NS_PER_C = 4.9
NOR9_RTD_WINDOW_SAMPLES = 30
# Overnight1 before the HIGH1-only flash, 2026-11-29. Estimate the slope
# within four warming periods (34 five-minute bins), then round to 4.11.
# The offset aligns the median warm correction with NOR9.1 on those bins.
# Seven later warming bins were held out. Cooling uses the NOR9.1 law.
NOR10_THERMAL_LAG_S = 180
NOR10_WARM_REFERENCE_C = 32.7
NOR10_WARM_SLOPE_NS_PER_C = 4.11
NOR10_WARM_OFFSET_NS = -2.176
QUADRATIC_MODELS = (QUADRATIC_MODEL, HIGH5_MODEL, SERVO_MODEL, SERVO_LINEAR_MODEL, NONE_MODEL, NOR11_MODEL, *NOR_H_WINDOWS, *THERMAL_MODELS)
VOLTAGE_MODELS = {
    "PD200T_HIGH_LINEAR_V1": (0x4E4F5231, "FRAGMENT_HIGH_MV"),
    "PD200T_HIGH60_LINEAR_V1": (0x4E4F5232, "PD_OUT_HIGH60_MV"),
    "PD200T_HIGH60_LINEAR_V2": (0x4E4F5233, "PD_OUT_HIGH60_MV"),
    QUADRATIC_MODEL: (0x4E4F5234, "PD_OUT_HIGH60_MV"),
    HIGH5_MODEL: (0x4E4F5235, "PD_OUT_HIGH5_MV"),
    SERVO_MODEL: (0x4E4F5236, "PD_OUT_HIGH5_MV"),
    SERVO_LINEAR_MODEL: (0x4E4F5237, "PD_OUT_HIGH5_MV"),
    THERMAL_MODEL: (0x4E4F5238, "PD_OUT_HIGH5_MV"),  # HIGH5 diagnostic only
    NOR9_MODEL: (NOR9_ACQUISITION_ID, HIGH1_VOLTAGE_SOURCE),
    NOR9_1_MODEL: (NOR9_1_ACQUISITION_ID, HIGH1_VOLTAGE_SOURCE),
    NOR10_MODEL: (NOR10_ACQUISITION_ID, HIGH1_VOLTAGE_SOURCE),
    NOR11_MODEL: (NOR11_ACQUISITION_ID, HIGH1_VOLTAGE_SOURCE),
    NOR_H_MODEL: (NOR_H_ACQUISITION_ID, HIGH1_VOLTAGE_SOURCE),
    **{model: (NOR_H5_ACQUISITION_ID if n == 5 else int.from_bytes(f"NH{n:02d}".encode(), "big"),
               HIGH1_VOLTAGE_SOURCE) for model, n in ROLLING_H.items()},
    Q355_MODEL: (0x48513335, HIGH1_VOLTAGE_SOURCE),
    H10T_MODEL: (0x48313054, HIGH1_VOLTAGE_SOURCE),
    NONE_MODEL: (0x4E4F4E45, "PD_OUT_HIGH5_MV"),  # ASCII NONE; distinct raw epoch
}
QUADRATIC_COEFFICIENTS = {
    "reference_mv": 455.0,
    "offset_ns": -7.091998360876317,
    "slope_ns_per_mv": 0.36537694032628687,
    "quadratic_ns_per_mv2": -0.004691243835679416,
}

HIGH5_COEFFICIENTS = {
    "reference_mv": 455.0,
    "offset_ns": -7.091998360876317,
    "slope_ns_per_mv": 0.38806607923641423,
    "quadratic_ns_per_mv2": -0.004808419702287202,
}
# The servo's nominal operating point is not a fitted timing coefficient.
# Keep it fixed even if an operator changes the servo target during a sweep.
# Do not inherit NOR5's intercept/curvature or regress timing on the DAC:
# equal HIGH5 does not establish equal edge shape, and a changing DAC is an
# actuator witness, not a calibrated flight-time correction. Initially RAW
# equals published LAP. Fit residual response on a development subset of the
# new hardware data, then check a held-out thermal interval before deployment.
# Any later coefficient revision needs a new model identity/acquisition epoch;
# never reinterpret recorded NOR6 baseline rows using newly fitted numbers.
SERVO_COEFFICIENTS = {
    "reference_mv": 440.0,
    "offset_ns": 0.0,
    "slope_ns_per_mv": 0.0,
    "quadratic_ns_per_mv2": 0.0,
}
# NOR6-1, 2026-11-09: 60-second blocks, first 646 for fitting,
# two-block embargo, last 276 for model selection. Validation centered RMS
# 0.436678 -> 0.337821 ns; quadratic worsened it to 0.557308 ns.
# Frozen candidate, not an independent confirmation or absolute timing fit.
# The remaining between-period mean drift is not removed by this slope.
# Reference stays fixed when the servo target changes; no DAC/time feedback.
SERVO_LINEAR_COEFFICIENTS = {
    "reference_mv": 440.0,
    "offset_ns": 0.0,
    "slope_ns_per_mv": 0.258677287479,
    "quadratic_ns_per_mv2": 0.0,
}
# Keep the existing telemetry fields so old NOR reports remain readable.
# NONE never converts HIGH5, temperature, or DAC voltage into a timing offset.
NONE_COEFFICIENTS = {
    "reference_mv": 440.0,
    "offset_ns": 0.0,
    "slope_ns_per_mv": 0.0,
    "quadratic_ns_per_mv2": 0.0,
}
# PhoChumash2 #104, 239 non-overlapping 60 s blocks at manual DAC 1.780014 V.
# Raw LAP slope -0.19714 ns/mV across HIGH1 block means 358.171..400.444 mV.
# Use the opposite sign for the additive correction. This provisional fit
# needs independent validation at one second. A refit needs a new epoch.
NOR_H_COEFFICIENTS = {
    "reference_mv": 380.0,
    "offset_ns": 0.0,
    "slope_ns_per_mv": 0.19714,
    "quadratic_ns_per_mv2": 0.0,
}
Q355_TERMS = {"q_linear_ns": 3.034, "q_curve_ns": 0.215974,
              "q_span_ns_per_mv": 0.118344, "q_anchor_mv": 135.17928}
H10T_TERMS = {"reference_temperature_c": 30.0, "slope_ns_per_c": 0.860}
FROZEN_QUADRATICS = {QUADRATIC_MODEL: QUADRATIC_COEFFICIENTS,
                     HIGH5_MODEL: HIGH5_COEFFICIENTS,
                     SERVO_MODEL: SERVO_COEFFICIENTS,
                     SERVO_LINEAR_MODEL: SERVO_LINEAR_COEFFICIENTS,
                     NONE_MODEL: NONE_COEFFICIENTS,
                     THERMAL_MODEL: NONE_COEFFICIENTS,
                     NOR9_MODEL: NONE_COEFFICIENTS,
                     NOR9_1_MODEL: NONE_COEFFICIENTS,
                     NOR10_MODEL: NONE_COEFFICIENTS,
                     NOR11_MODEL: NONE_COEFFICIENTS,
                     **{model: NOR_H_COEFFICIENTS for model in NOR_H_WINDOWS},
                     H10T_MODEL: {**NOR_H_COEFFICIENTS, **H10T_TERMS},
                     Q355_MODEL: {**NOR_H_COEFFICIENTS, **Q355_TERMS}}
VOLTAGE_WINDOWS = {
    "PD_OUT_HIGH60_MV": ("high_window", "high60", 60000),
    "PD_OUT_HIGH5_MV": ("high5_window", "high5", 5000),
}


def photons_race_health(stats: dict, race: dict) -> str:
    """Race quality for the readout and NOR12; never use lifetime counters."""
    if race.get("enqueue_failure_this_fragment"):
        return "QUEUE LOSS"
    if race.get("invalid_endpoint_this_fragment"):
        return "INVALID ENDPOINT"
    if not stats["n"]:
        return "NO ACCEPTED LAPS"
    # Warn at 5% of this second's outcomes. Spurious edges are not flights.
    outcomes = stats["n"] + stats["excluded"] + stats["missed"]
    if 20 * stats["missed"] >= outcomes:
        return "MISSED RETURNS"
    # Keep the original denominator. Intentional selection is counted in
    # exclusions for custody, but is not an acquisition failure.
    selected_out = race.get("draconian_excluded_this_fragment", 0)
    if not 0 <= selected_out <= stats["excluded"]:
        raise ValueError("DRACONIAN exclusions exceed total exclusions")
    if 20 * (stats["excluded"] - selected_out) >= outcomes:
        return "LAPS EXCLUDED"
    if 20 * (stats["spurious"] or 0) >= outcomes:
        return "SPURIOUS EDGES"
    return "NOMINAL"


def pd_sample_moments(n, total, squares, scale):
    """Sample SD and nominal IID SE from exact ADC/DWT integer moments."""
    if any(type(value) is not int for value in (n, total, squares)):
        raise ValueError("PD OUT moments must be integers")
    if n < 0 or squares < 0 or (n == 0 and (total != 0 or squares != 0)):
        raise ValueError("PD OUT moment population is inconsistent")
    centered = n * squares - total * total
    if centered < 0:
        raise ValueError("PD OUT exact second moment is inconsistent")
    sd = math.sqrt(centered / (n * (n - 1))) * scale if n >= 2 else None
    return {"count": n, "mean": total * scale / n if n else None,
            "sd": sd, "se": sd / math.sqrt(n) if sd is not None else None}


def pd_low_statistics(pd):
    """Decode the independent median-of-three baseline witness; old rows have none."""
    keys = {"low_acquisition", "low_sample_count", "low_sum_counts", "low_sum_squares_counts"}
    if not (keys | {"low1_mv"}).intersection(pd):
        return None
    if not keys.issubset(pd) or pd["low_acquisition"] != "PRELAUNCH_MEDIAN3_V1":
        raise ValueError("PHOTONS LOW1 acquisition contract mismatch")
    n, total, squares = (pd[key] for key in ("low_sample_count", "low_sum_counts", "low_sum_squares_counts"))
    if (any(type(v) is not int or v < 0 for v in (n, total, squares))
            or total > 4095 * n or squares > 4095 * total):
        raise ValueError("PHOTONS LOW1 ADC moments/custody mismatch")
    moments = pd_sample_moments(n, total, squares, 3300.0 / 4095.0)
    if n:
        if not math.isclose(float(pd["low1_mv"]), moments["mean"], rel_tol=0, abs_tol=1e-6):
            raise ValueError("PHOTONS LOW1 witness differs from its exact ADC mean")
    elif "low1_mv" in pd:
        raise ValueError("PHOTONS empty LOW1 fragment carries voltage")
    return moments


def fragment_high1(witness, pd_out):
    """Return the recorded one-second mean after checking its exact ADC moments."""
    if (witness["voltage_source"] != HIGH1_VOLTAGE_SOURCE
            or VOLTAGE_MODELS[witness["model_id"]][1] != HIGH1_VOLTAGE_SOURCE):
        raise ValueError("PHOTONS fragment amplitude requires a HIGH1 witness")
    n = pd_out["sample_count"]
    total = pd_out["high_sum_counts"]
    squares = pd_out["high_sum_squares_counts"]
    if (any(type(v) is not int or v < 0 for v in (n, total, squares))
            or witness["adc_sample_count"] != n or total > 4095 * n
            or squares > 4095 * total or n * squares < total * total):
        raise ValueError("PHOTONS HIGH1 ADC moments/custody mismatch")
    if not n:
        # R500 omits both voltage fields when no conversion completed.
        # The RAW flight population is independent of the ADC population.
        if (witness["model_id"] == NOR11_MODEL and "high_mv" not in witness
                and "high1_mv" not in pd_out and witness["adjustment_ns"] == 0):
            return None
        if ("high1_mv" in pd_out or witness["raw_flight_ns"]["n"]
                or float(witness["high_mv"]) != 0.0 or float(witness["adjustment_ns"]) != 0.0):
            raise ValueError("PHOTONS empty HIGH1 fragment carries a voltage or correction")
        return None
    if witness["model_id"] == Q355_MODEL and witness["raw_flight_ns"]["n"]:
        low = pd_out["low_sum_counts"] / pd_out["low_sample_count"] * 3300 / 4095
        if (not math.isclose(low, witness["low1_mv"], abs_tol=1e-9, rel_tol=0)
                or not math.isclose(low, pd_out["low1_mv"], abs_tol=1e-6, rel_tol=0)):
            raise ValueError("Q355 LOW1 witness disagrees with prelaunch ADC mean")
    high = float(pd_out["high1_mv"])
    expected = total / n * 3300 / 4095
    if not all(math.isclose(value, expected, rel_tol=0.0, abs_tol=1e-6)
               for value in (high, float(witness["high_mv"]))):
        raise ValueError("PHOTONS HIGH1 witness differs from its exact ADC mean")
    return high


def _recorded_source_matches(model, source):
    return (source == VOLTAGE_MODELS[model][1]
            or (model == NOR9_MODEL and source == "PD_OUT_HIGH5_MV"))


def voltage_window(witness, pd_out):
    """Read a historical rolling witness in its recorded physical population."""
    source = witness["voltage_source"]
    if not _recorded_source_matches(witness["model_id"], source) or source not in VOLTAGE_WINDOWS:
        raise ValueError("PHOTONS archival voltage window identity mismatch")
    key, prefix, target_ms = VOLTAGE_WINDOWS[source]
    window = pd_out[key]
    if window["target_ms"] != target_ms or window["reference_mv"] != 3300:
        raise ValueError("PHOTONS voltage window target/reference mismatch")
    names = ("sample_count", "elapsed_ms", "fragments", "high_sum_counts", "high_sum_squares_counts")
    if any(type(window[name]) is not int or window[name] < 0 for name in names):
        raise ValueError("PHOTONS voltage window requires nonnegative integer moments")
    n = window["sample_count"]
    total, squares = window["high_sum_counts"], window["high_sum_squares_counts"]
    if (n < pd_out["sample_count"] or (n and not window["fragments"])
            or total > 4095 * n or squares > 4095 * total or n * squares < total * total):
        raise ValueError("PHOTONS voltage window moments/custody mismatch")
    if (any(witness[prefix + "_" + name] != window[name]
            for name in ("sample_count", "elapsed_ms", "fragments"))
            or witness[prefix + "_complete"] != (window["elapsed_ms"] >= target_ms)):
        raise ValueError("PHOTONS normalization window population mismatch")
    if n:
        exact_mv = total * (3300 / 4095) / n
        for value in (window["high_mean_mv"], witness["high_mv"]):
            if not math.isclose(float(value), exact_mv, rel_tol=0.0, abs_tol=1e-6):
                raise ValueError("PHOTONS predictor differs from exact ADC window mean")
    elif (witness["raw_flight_ns"]["n"] or float(witness["high_mv"]) != 0.0
          or float(witness["adjustment_ns"]) != 0.0):
        raise ValueError("empty voltage window cannot support a correction")
    return window


def voltage_coefficient_fields(model_id):
    if model_id not in VOLTAGE_MODELS:
        raise ValueError("unknown PHOTONS voltage model: " + str(model_id))
    fields = ("reference_mv", "slope_ns_per_mv")
    if model_id == H10T_MODEL:
        return fields + ("offset_ns", "quadratic_ns_per_mv2", *H10T_TERMS)
    if model_id == Q355_MODEL:
        return fields + ("offset_ns", "quadratic_ns_per_mv2", *Q355_TERMS)
    if model_id in THERMAL_MODELS:
        fields += ("offset_ns", "quadratic_ns_per_mv2",
                   "temperature_model_id", "reference_temperature_c", "slope_ns_per_c")
        if model_id in RTD_MODELS:
            fields += ("rtd_reference_temperature_c",)
            if model_id == NOR9_MODEL:
                fields += ("rtd_span_c",)
            fields += ("rtd_slope_ns_per_c", "rtd_window_samples")
        if model_id == NOR10_MODEL:
            fields += ("warm_reference_temperature_c", "warm_slope_ns_per_c",
                       "warm_offset_ns", "thermal_lag_s")
        return fields
    return fields + (("offset_ns", "quadratic_ns_per_mv2")
                     if model_id in QUADRATIC_MODELS else ())


def voltage_application(model):
    return "RAW_PASSTHROUGH" if model == NOR11_MODEL else "UNIFORM_OFFSET_AT_FRAGMENT_DRAIN"


def voltage_coefficients(witness):
    model = witness["model_id"]
    fields = voltage_coefficient_fields(model)
    if (witness["schema"] != "PHOTONS_VOLTAGE_NORMALIZATION_V1"
            or witness["application"] != voltage_application(model)):
        raise ValueError("unsupported PHOTONS voltage contract")
    if model != "PD200T_HIGH_LINEAR_V1" and not _recorded_source_matches(model, witness["voltage_source"]):
        raise ValueError("PHOTONS voltage predictor identity mismatch")
    if model in THERMAL_MODELS:
        if (witness["temperature_model_id"] != THERMAL_TEMPERATURE_MODEL_ID
                or float(witness["reference_temperature_c"]) != THERMAL_REFERENCE_C
                or float(witness["slope_ns_per_c"]) != THERMAL_SLOPE_NS_PER_C):
            raise ValueError("synthetic temperature policy mismatch")
    if model in RTD_MODELS:
        if (float(witness["rtd_reference_temperature_c"]) != NOR9_RTD_REFERENCE_C
                or float(witness["rtd_slope_ns_per_c"]) != NOR9_RTD_SLOPE_NS_PER_C
                or witness["rtd_window_samples"] != NOR9_RTD_WINDOW_SAMPLES):
            raise ValueError("RTD temperature policy mismatch")
        if model == NOR9_MODEL:
            if float(witness["rtd_span_c"]) != NOR9_RTD_SPAN_C:
                raise ValueError("NOR9 RTD temperature span mismatch")
        elif "rtd_span_c" in witness:
            raise ValueError("uncapped RTD model carries a correction ceiling")
    if model == NOR10_MODEL:
        if (witness["thermal_lag_s"] != NOR10_THERMAL_LAG_S
                or float(witness["warm_reference_temperature_c"]) != NOR10_WARM_REFERENCE_C
                or float(witness["warm_slope_ns_per_c"]) != NOR10_WARM_SLOPE_NS_PER_C
                or float(witness["warm_offset_ns"]) != NOR10_WARM_OFFSET_NS):
            raise ValueError("NOR10 warming calibration mismatch")
    values = {key: float(witness[key]) for key in fields}
    if not all(math.isfinite(value) for value in values.values()):
        raise ValueError("PHOTONS voltage coefficients must be finite")
    if model in QUADRATIC_MODELS:
        for key, expected in FROZEN_QUADRATICS[model].items():
            # Firmware Double has 16 significant decimal digits.
            if not math.isclose(values[key], expected, rel_tol=1e-14, abs_tol=0.0):
                raise ValueError(model + " coefficient disagrees with frozen model: " + key)
        return (values["reference_mv"], values["offset_ns"],
                values["slope_ns_per_mv"], values["quadratic_ns_per_mv2"])
    if "offset_ns" in witness or "quadratic_ns_per_mv2" in witness:
        raise ValueError("linear identity cannot carry polynomial terms")
    # These are the mathematical zero coefficients of the historical linear models.
    return values["reference_mv"], 0.0, values["slope_ns_per_mv"], 0.0


def _nor_h_predictor(witness, current_mv):
    """Verify the frozen history even when the Pi missed a publication."""
    window = ROLLING_H[witness["model_id"]]
    seconds = witness[f"high{window}_seconds"]
    populated = bool(witness["raw_flight_ns"]["n"])
    if type(seconds) is not int or not 0 <= seconds <= window or bool(seconds) != populated:
        raise ValueError("NOR-H history length disagrees with flight population")
    keys = [f"high1_lag{lag}_mv" for lag in range(1, seconds)]
    if set(keys) != {key for key in witness if key.startswith("high1_lag")}:
        raise ValueError("NOR-H history is not contiguous")
    values = [float(current_mv), *(float(witness[key]) for key in keys)] if populated else []
    if not all(0 <= mv <= 3300 for mv in values):
        raise ValueError("NOR-H input outside ADC range")
    expected = math.fsum(values) / seconds if seconds else 0.0
    if not math.isclose(float(witness[f"high{window}_mv"]), expected, rel_tol=0, abs_tol=1e-9):
        raise ValueError("NOR-H predictor disagrees with HIGH1 history")
    return expected


def q355_adjustment(high, low):
    """Frozen H10-1 QuadDelta, anchored to original H10 above the join."""
    if high >= 355:
        return 0.19714 * (high - 380)
    x = (high - 345) / 10
    w = min(1., (355 - high) / 5)
    q = Q355_TERMS
    return (-4.9285 + q["q_linear_ns"] * (x - 1) - q["q_curve_ns"] * (x*x - 1)
            - q["q_span_ns_per_mv"] * w * (high - low - q["q_anchor_mv"]))


def _low10(witness):
    n = witness["high10_seconds"]
    keys = [f"low1_lag{i}_mv" for i in range(1, n)]
    if set(keys) != {key for key in witness if key.startswith("low1_lag")}:
        raise ValueError("Q355 LOW history is not contiguous")
    levels = [witness["low1_mv"], *(witness[k] for k in keys)]
    if not all(0 <= v <= 3300 for v in levels) or (not n and levels[0]):
        raise ValueError("Q355 LOW history outside ADC contract")
    low = math.fsum(levels) / n if n else 0.
    if not math.isclose(low, witness["low10_mv"], abs_tol=1e-9, rel_tol=0):
        raise ValueError("Q355 LOW10 disagrees with history")
    return low


def h10t_terms(high10_mv, temperature_c):
    """Two additive contributions, in ns. Temperature slope is subtracted."""
    return (NOR_H_COEFFICIENTS["slope_ns_per_mv"] * (high10_mv - NOR_H_COEFFICIENTS["reference_mv"]),
            -H10T_TERMS["slope_ns_per_c"] * (temperature_c - H10T_TERMS["reference_temperature_c"]))


def check_h10t_cut(photons, sequence):
    """Bind the applied sample or the complete projection hold to this publication."""
    w = photons["voltage_normalization"]
    if w["model_id"] != H10T_MODEL:
        return 0
    held = photons["science"]["exclusion_reasons"]["projection_invalid_this_fragment"]
    if type(held) is not int or held < 0:
        raise ValueError("H10T invalid projection exclusion count")
    if w["temperature_status"] == "OK":
        if held or w["temperature_sequence"] != sequence - 1:
            raise ValueError("H10T temperature does not reference the preceding cut")
        if w["temperature_age_ms"] < photons["fragment_elapsed_ms"]:
            raise ValueError("H10T age does not include the cut interval")
    elif w["temperature_status"] != "NO_FRESH_PD" or w["raw_flight_ns"]["n"]:
        raise ValueError("H10T missing temperature must hold the entire cut")
    return held


def _h10t_adjustment(w, high10_mv):
    cut = w["pd_cut_ms"]
    if w["temperature_source"] != H10T_SOURCE or type(cut) is not int or not 0 <= cut <= 0xffffffff:
        raise ValueError("H10T BME PD source or cut mismatch")
    status = w["temperature_status"]
    n = w["raw_flight_ns"]["n"]
    if status == "NO_FRESH_PD":
        if n or any(k in w for k in ("temperature_c", "temperature_age_ms", "temperature_sequence")):
            raise ValueError("H10T missing BME PD cannot carry a sample or accepted laps")
        return 0.0
    t, age, seq = w["temperature_c"], w["temperature_age_ms"], w["temperature_sequence"]
    if (status != "OK" or type(t) not in (int, float) or not -40 <= t <= 85
            or not math.isclose(t, round(t, 6), abs_tol=1e-12, rel_tol=0)
            or type(age) is not int or not 0 <= age <= 3000
            or type(seq) is not int or not 1 <= seq <= 0xffffffff):
        raise ValueError("H10T requires a fresh BME PD sample")
    return sum(h10t_terms(high10_mv, t)) if n else 0.0


def voltage_adjustment(witness, voltage_mv):
    reference, offset, slope, quadratic = voltage_coefficients(witness)
    model = witness["model_id"]
    if model in ROLLING_H:
        voltage_mv = _nor_h_predictor(witness, voltage_mv)
        if model == H10T_MODEL:
            return _h10t_adjustment(witness, voltage_mv)
        if model == Q355_MODEL:
            low = _low10(witness)
            return q355_adjustment(voltage_mv, low) if witness["high10_seconds"] else 0.0
    if model == NOR11_MODEL or (model in NOR_H_WINDOWS and not witness["raw_flight_ns"]["n"]):
        return 0.0
    if model in THERMAL_MODELS:
        if witness["temperature_sequence"] == 0:
            if witness["raw_flight_ns"]["n"]:
                raise ValueError("thermal science requires recorded temperatures")
            return 0.0
        temperature = float(witness["temperature_c"])
        if (not math.isfinite(temperature) or not -100 <= temperature <= 150
                or not 0 <= witness["temperature_age_ms"] <= 3000):
            raise ValueError("temperature witness is outside its acquisition contract")
        adjustment = -THERMAL_SLOPE_NS_PER_C * (temperature - THERMAL_REFERENCE_C)
        if model in RTD_MODELS:
            rtd = float(witness["rtd_temperature_c"])
            if not math.isfinite(rtd) or not -100 <= rtd <= 150:
                raise ValueError("RTD witness is outside its acquisition contract")
            excess = max(rtd - NOR9_RTD_REFERENCE_C, 0.0)
            if model == NOR9_MODEL:
                excess = min(excess, NOR9_RTD_SPAN_C)
            adjustment -= NOR9_RTD_SLOPE_NS_PER_C * excess
        if model == NOR10_MODEL:
            lagged = float(witness["lagged_temperature_c"])
            weight = witness["warm_weight_permille"]
            if not -100 <= lagged <= 150 or type(weight) is not int or not 0 <= weight <= 1000:
                raise ValueError("NOR10 recorded thermal direction inputs are outside their contract")
            warm = NOR10_WARM_OFFSET_NS - NOR10_WARM_SLOPE_NS_PER_C * (lagged - NOR10_WARM_REFERENCE_C)
            adjustment += (warm - adjustment) * weight / 1000
        return adjustment
    x = float(voltage_mv) - reference
    result = offset + x * (slope + quadratic * x)
    if not math.isfinite(result):
        raise ValueError("PHOTONS polynomial requires finite voltage and adjustment")
    return result


def voltage_local_slope(witness, voltage_mv):
    reference, _, slope, quadratic = voltage_coefficients(witness)
    if witness["model_id"] == Q355_MODEL and witness["high10_mv"] < 355:
        # Partial derivative with LOW10 held fixed; not a joint uncertainty.
        h = witness["high10_mv"]
        w = min(1., (355 - h) / 5)
        dw = -0.2 if h > 350 else 0.
        return (0.3034 - 0.00431948 * (h - 345)
                - 0.118344 * (w + dw * (h - witness["low10_mv"] - 135.17928)))
    result = slope + 2.0 * quadratic * (float(voltage_mv) - reference)
    if not math.isfinite(result):
        raise ValueError("PHOTONS polynomial derivative is not finite")
    return result
