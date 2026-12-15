"""Exercise per-fragment readings, temperature recovery and RAW/NOR-H cutovers."""
import json
import math
from pathlib import Path
import sys
from unittest import TestCase
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_voltage_witness import parse_row
from zpnet.processes.photons import core
from zpnet.shared.photons_voltage import (
    H10T_MODEL, H10T_SOURCE, Q355_MODEL, q355_adjustment, FROZEN_QUADRATICS, NOR11_ACQUISITION_ID, NOR11_MODEL, NOR_H_ACQUISITION_ID,
    NOR_H_MODELS, NOR_H_WINDOWS, ROLLING_H, NOR_H_MODEL, NOR_H5_MODEL, NOR_H5_ACQUISITION_ID, VOLTAGE_MODELS, voltage_adjustment, voltage_application,
)


PREVIOUS_ID = NOR_H_ACQUISITION_ID if core.ACTIVE_LAP_MODEL == NOR_H5_MODEL else NOR_H5_ACQUISITION_ID


def current_row(sequence, count, adc_code=475, race_cycles=3086, cps=600_000_000, prior=(), temperature=30.0):
    model = core.ACTIVE_LAP_MODEL
    mean_mv = adc_code * 3300 / 4095 if count else 0.
    pd = {"sample_count": count, "high_sum_counts": adc_code * count,
          "high_sum_squares_counts": adc_code**2 * count}
    if count:
        pd["high1_mv"] = round(mean_mv, 6)
    retained = {"sequence": sequence, "retained_count": count,
                "dwt_cycles_per_second": cps if count else 0}
    if count:
        retained["retained_mean_cycles"] = race_cycles
    held = count if model == H10T_MODEL and sequence == 1 else 0
    count -= held  # The first drain has raw core evidence but no preceding PD.
    lap_ns = race_cycles * 1_000_000_000 / cps
    flight = {"n": count, "mean": lap_ns, "min": lap_ns, "max": lap_ns,
              "m2": 0.0, "stddev": 0.0, "stderr": 0.0} if count else {"n": 0}
    stamp = f"2026-11-30T00:{sequence // 60:02d}:{sequence % 60:02d}Z"
    predictor = (mean_mv + sum(prior)) / (1 + len(prior)) if count else 0.
    adjustment = 0.19714 * (predictor - 380.0) if count and model in NOR_H_WINDOWS else 0.0
    if model == H10T_MODEL and count:
        adjustment -= .860 * (temperature - 30.)
    if model == Q355_MODEL:
        low = 350 * 3300 / 4095 if count else 0.
        if count:
            pd.update(low_sample_count=count, low_sum_counts=count*350, low1_mv=round(low, 6),
                      low_acquisition="PRELAUNCH_MEDIAN3_V1", low_sum_squares_counts=count*350**2)
            adjustment = q355_adjustment(predictor, low)
    published = flight.copy()
    if count:
        for field in ("min", "mean", "max"):
            published[field] += adjustment
    witness = {
        "schema": "PHOTONS_VOLTAGE_NORMALIZATION_V1", "model_id": model,
        "application": voltage_application(model), "voltage_source": "PD_OUT_HIGH1_MV",
        "adc_sample_count": pd["sample_count"], "high_mv": mean_mv,
        **FROZEN_QUADRATICS[model], "adjustment_ns": adjustment,
        "raw_flight_ns": flight.copy(), "published_flight_ns": published.copy(),
    }
    if model == H10T_MODEL:
        witness.update(temperature_source=H10T_SOURCE, pd_cut_ms=sequence * 1000)
        if sequence == 1:
            witness.update(temperature_status="NO_FRESH_PD")
        else:
            witness.update(temperature_status="OK", temperature_sequence=sequence - 1,
                           temperature_c=temperature, temperature_age_ms=1500)
    if model == Q355_MODEL:
        witness.update(low1_mv=low, low10_mv=low)
        for i in range(1, len(prior)+1):
            witness[f"low1_lag{i}_mv"] = low
    if model in ROLLING_H:
        n = ROLLING_H[model]
        witness[f"high{n}_seconds"] = 1 + len(prior) if count else 0
        witness[f"high{n}_mv"] = predictor
        for lag, mv in enumerate(prior, 1):
            witness[f"high1_lag{lag}_mv"] = mv
    return {
        "sequence": sequence, "campaign": {"campaign_id": 12, "campaign": "Field", "public_count": sequence},
        "published_at_utc": stamp, "context_timing": {
            "context_at_utc": stamp, "fragment_received_at_utc": stamp,
            "context_after_ingress_ms": 0, "round_trip_ms": 0},
        "normalization": {**witness, "normalization_id": model},
        "photons": {"stats": {"acquisition_id": VOLTAGE_MODELS[model][0], "reset_count": 7, "update_count": sequence},
                    "fragment_elapsed_ms": 1000, "core": retained, "race": {"flight_ns": published.copy()},
                    "science": {"exclusion_reasons": {"projection_invalid_this_fragment": held}},
                    "pd_out": pd, "voltage_normalization": witness},
    }


def test_matching_builds():
    fw = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy/process_photons.h"
    seconds = core.PHOTONS_NOR_H_SECONDS
    assert f"#define PHOTONS_NOR_H_SECONDS {seconds}" in fw.read_text().splitlines()
    assert f"#define PHOTONS_USE_Q355 {core.PHOTONS_USE_Q355}" in fw.read_text().splitlines()
    assert f"#define PHOTONS_USE_H10T {core.PHOTONS_USE_H10T}" in fw.read_text().splitlines()
    assert not (core.PHOTONS_USE_H10T and core.PHOTONS_USE_Q355)
    assert core.ACTIVE_LAP_MODEL == (H10T_MODEL if core.PHOTONS_USE_H10T else Q355_MODEL if core.PHOTONS_USE_Q355
                                     else NOR_H_MODELS[seconds] if seconds else NOR11_MODEL)
    assert core.ACQUISITION_ID == VOLTAGE_MODELS[core.ACTIVE_LAP_MODEL][0]
    assert core.ADJUSTMENT_SOURCE.endswith("." + core.ACTIVE_LAP_MODEL)


@patch.object(core, "ACQUISITION_ID", NOR11_ACQUISITION_ID)
@patch.object(core, "ACTIVE_LAP_MODEL", NOR11_MODEL)
def test_raw_flight():
    for seq, (code, count) in enumerate(((0, 800), (490, 800), (4095, 1), (0, 0)), 1):
        row = current_row(seq, count, code)
        row["measurement"] = m = core.Normalizer().measure(row)
        replay = parse_row(seq, "Field", row)
        if not count:
            assert replay is None and m["status"] == "NO_ACCEPTED_RACES"
            assert m["normalized_flight_ns"] is None and m["correction_ns"] is None
            continue
        assert m["status"] == "FIRMWARE_RAW" and m["normalization_id"] == NOR11_MODEL
        assert m["raw_flight_ns"] == m["normalized_flight_ns"] == row["photons"]["race"]["flight_ns"]
        assert replay.raw_ns == replay.published_ns and replay.adjustment_ns == m["correction_ns"] == 0

    for key, value in (("adjustment_ns", 1e-12), ("slope_ns_per_mv", 0.19714),
                       ("model_id", NOR_H_MODEL), ("application", "UNIFORM_OFFSET_AT_FRAGMENT_DRAIN")):
        row = current_row(1, 800)
        row["photons"]["voltage_normalization"][key] = value
        with TestCase().assertRaises(ValueError):
            core.Normalizer().measure(row)
    row = current_row(1, 800)
    ph = row["photons"]
    for image in (ph["voltage_normalization"]["published_flight_ns"], ph["race"]["flight_ns"]):
        image["mean"] += 1e-10
    with TestCase().assertRaisesRegex(ValueError, "RAW acquisition"):
        core.Normalizer().measure(row)


@patch.object(core, "ACQUISITION_ID", NOR_H_ACQUISITION_ID)
@patch.object(core, "ACTIVE_LAP_MODEL", NOR_H_MODEL)
def test_nor_h_flight():
    normalizer = core.Normalizer()
    witness = current_row(1, 800)["photons"]["voltage_normalization"]
    for mv, adj in ((370, -1.9714), (380, 0), (390, 1.9714), (400, 3.9428)):
        assert math.isclose(voltage_adjustment(witness, mv), adj)
    for seq, (code, temp) in enumerate(((450, None), (490, 22.0), (490, 40.0)), 1):
        row = current_row(seq, 800, code, cps=599_981_237)
        if temp is not None:
            row["photons"]["recovery"] = {"generation": 1}
            row["rtd"] = {"status": "OK", "age_ms": 0, "sample_sequence": seq,
                          "raw_temperature_c": temp, "sampled_at_ms32": seq * 1000}
        measurement = normalizer.measure(row)
        expected = (code * 3300 / 4095 - 380) * 0.19714
        assert measurement["status"] == "FIRMWARE_CORRECTED"
        assert measurement["correction_ns"] == -expected
        assert measurement["normalized_flight_ns"] == row["photons"]["race"]["flight_ns"]
        row["measurement"] = measurement
        replay = parse_row(seq, "Field", row)
        assert replay.published_ns == replay.raw_ns + expected
        assert replay.adjustment_ns == expected

    # An ADC sample may survive even when every race was rejected.
    for adc_count in (0, 800):
        row = current_row(4, 0)
        if adc_count:
            source = current_row(4, adc_count)["photons"]
            row["photons"]["pd_out"] = source["pd_out"]
            row["photons"]["voltage_normalization"].update(
                adc_sample_count=adc_count, high_mv=source["voltage_normalization"]["high_mv"])
        row["measurement"] = empty = normalizer.measure(row)
        assert empty["status"] == "NO_ACCEPTED_RACES"
        assert empty["normalized_flight_ns"] is None and empty["correction_ns"] is None
        assert parse_row(4, "Field", row) is None

    for key, value in (("adjustment_ns", 0), ("offset_ns", 1e-12), ("reference_mv", 390),
                       ("slope_ns_per_mv", -0.19714), ("model_id", NOR11_MODEL),
                       ("application", "RAW_PASSTHROUGH")):
        row = current_row(1, 800)
        row["photons"]["voltage_normalization"][key] = value
        with TestCase().assertRaises(ValueError):
            normalizer.measure(row)
    for field in ("n", "mean", "min", "max", "m2", "stddev", "stderr"):
        row = current_row(1, 800)
        ph = row["photons"]
        ph["race"]["flight_ns"][field] += 1
        with TestCase().assertRaises(ValueError):
            normalizer.measure(row)
        ph["voltage_normalization"]["published_flight_ns"][field] += 1
        with TestCase().assertRaises(ValueError):
            normalizer.measure(row)


@patch.object(core, "ACQUISITION_ID", NOR_H5_ACQUISITION_ID)
@patch.object(core, "ACTIVE_LAP_MODEL", NOR_H5_MODEL)
def test_nor_h5_flight():
    from zpnet.shared.display_format import photons_model_label
    assert photons_model_label(NOR_H5_MODEL) == "NOR-H5"
    for n in range(5):
        row = current_row(5, 800, prior=(360., 370., 390., 400.)[:n])
        row["measurement"] = core.Normalizer().measure(row)
        replay = parse_row(5, "Field", row)
        w = row["photons"]["voltage_normalization"]
        assert replay.voltage_mv == w["high5_mv"]
        assert replay.window_complete == (n == 4)
    for key, bad in (("high5_seconds", 4), ("high5_mv", 380), ("high1_lag2_mv", 0),
                     ("high1_lag3_mv", math.nan), ("adjustment_ns", 0.0)):
        with patch.dict(w, {key: bad}), TestCase().assertRaises(ValueError):
            core.Normalizer().measure(row)
    row = current_row(6, 0)
    assert core.Normalizer().measure(row)["status"] == "NO_ACCEPTED_RACES"


def test_rolling_windows():
    from zpnet.shared.display_format import photons_model_label
    assert len(set(v[0] for v in VOLTAGE_MODELS.values())) == len(VOLTAGE_MODELS)
    for model, n in ROLLING_H.items():
        assert photons_model_label(model) == {Q355_MODEL: "NOR-H10Q@355", H10T_MODEL: "NOR-H10T"}.get(model, f"NOR-H{n}")
        with patch.object(core, "ACTIVE_LAP_MODEL", model), patch.object(
                core, "ACQUISITION_ID", VOLTAGE_MODELS[model][0]):
            row = current_row(50, 858, prior=tuple(360 + i / 10 for i in range(n - 1)), temperature=30.25)
            row["measurement"] = core.Normalizer().measure(row)
            evidence = parse_row(50, "Field", row)
            assert evidence.window_complete and evidence.window_n == n
            w = row["photons"]["voltage_normalization"]
            for key, value in ((f"high{n}_seconds", n+1), (f"high{n}_mv", 0),
                               (f"high1_lag{n}_mv", 360), (f"high1_lag{n-1}_mv", 0)):
                with patch.dict(w, {key: value}), TestCase().assertRaises(ValueError):
                    core.Normalizer().measure(row)


@patch.object(core, "ACQUISITION_ID", VOLTAGE_MODELS[H10T_MODEL][0])
@patch.object(core, "ACTIVE_LAP_MODEL", H10T_MODEL)
def test_h10t_handoff():
    row = current_row(1, 800)
    row["measurement"] = core.Normalizer().measure(row)
    assert row["measurement"]["status"] == "NO_ACCEPTED_RACES"
    assert parse_row(1, "Trial", row) is None
    reasons = row["photons"]["science"]["exclusion_reasons"]
    assert reasons["projection_invalid_this_fragment"] == 800
    reasons["projection_invalid_this_fragment"] -= 1
    with TestCase().assertRaises(ValueError):
        core.Normalizer().measure(row)
    row = current_row(2, 800, temperature=30.4)
    row["measurement"] = core.Normalizer().measure(row)
    evidence = parse_row(2, "Trial", row)
    assert math.isclose(evidence.thermal_term_ns, -.344)
    w = row["photons"]["voltage_normalization"]
    for key, bad in (("temperature_sequence", 2), ("temperature_age_ms", 999),
                     ("temperature_age_ms", 3001), ("temperature_c", 30.3)):
        with patch.dict(w, {key: bad}), TestCase().assertRaises(ValueError):
            core.Normalizer().measure(row)


def test_independent_cycle_witness():
    row = current_row(2, 800)
    instrument = row["photons"]
    witness = instrument["voltage_normalization"]
    row["measurement"] = core.Normalizer().measure(row)
    for population in (witness["raw_flight_ns"], witness["published_flight_ns"],
                       instrument["race"]["flight_ns"], row["measurement"]["raw_flight_ns"],
                       row["measurement"]["normalized_flight_ns"]):
        for field in ("min", "mean", "max"):
            population[field] += 1.25
    # All copies still agree on ADJ. Only the retained DWT cycles expose the shift.
    with TestCase().assertRaisesRegex(ValueError, "retained cycles"):
        core.Normalizer().measure(row)
    with TestCase().assertRaisesRegex(ValueError, "retained cycles"):
        parse_row(2, "Field", row)


def test_campaign_means_across_restart():
    normalizer = core.Normalizer()
    stats = core.StabilityAccumulator()
    for seq in range(1, 61):
        # Start the campaign after boot, once H10T has a preceding PD sample.
        row = (current_row(seq + 60, 800, 450, race_cycles=3090) if seq <= 30 else
               current_row(seq + 60, 400, 490, race_cycles=3084))
        row["campaign"]["public_count"] = seq
        row["measurement"] = normalizer.measure(row)
        row["stability"] = stats.ingest(row)
        if seq == 30:
            stats = core.StabilityAccumulator()
            stats.restore(row)
    minute = row["stability"]["windows"]["60"]
    # The first half has twice as many accepted races per second.
    expected_adj = ((2 * 450 + 490) / 3 * 3300 / 4095 - 380) * 0.19714 if core.PHOTONS_USE_NOR_H else 0
    assert abs(minute["raw"]["completed_mean_ns"] - (5150 - 10/3)) < 1e-9
    assert abs(minute["normalized"]["completed_mean_ns"] - (5150 - 10/3 + expected_adj)) < 1e-9


def sample_with_low(sequence, count=800, low_code=350):
    row = current_row(sequence, count)
    row["photons"]["pd_out"].update(
        low_acquisition="PRELAUNCH_MEDIAN3_V1", low_sample_count=800,
        low_sum_counts=800 * low_code, low_sum_squares_counts=800 * low_code**2,
        low1_mv=round(low_code * 3300 / 4095, 6))
    row["rtd"] = {"status": "OK", "temperature_c": 29.5 + sequence / 1000}
    return row


def test_rolling_high_and_low():
    acc = core.TemperatureAccumulator()
    for seq in range(1, 62):
        row = sample_with_low(seq)
        surface = acc.ingest(row)
    assert surface["observed"]["high1"] == row["photons"]["pd_out"]["high1_mv"]
    assert math.isclose(surface["observed"]["low1"], 350 * 3300 / 4095)
    assert core._pd_out_statistics(row["photons"])["low"]["sd"] == 0.0
    assert set(surface["windows"]) == {"60", "600", "3600", "28800", "86400"}
    for lanes in (surface["camp"], surface["total"]):
        assert set(lanes) == {"pi", "pd", "out", "rtd", "adjustment"}
    for span, lanes in surface["windows"].items():
        assert lanes["high1"]["mean_mv"] == surface["observed"]["high1"]
        assert lanes["high1"]["n"] == (60 if span == "60" else 61)
        assert lanes["low1"]["n"] == lanes["high1"]["n"]
        assert lanes["low1"]["mean_mv"] == row["photons"]["pd_out"]["low1_mv"]
    row["temperature_stats"] = surface
    image = acc.rolling_checkpoint()
    restored = core.TemperatureAccumulator()
    restored.restore(*json.loads(json.dumps([row, image])))
    assert restored.rolling_checkpoint() == image

    # The prelaunch LOW1 observation survives even without a returned pulse.
    last = sample_with_low(62, count=0, low_code=351)
    result = acc.ingest(last)
    assert restored.ingest(last) == result
    minute = result["windows"]["60"]
    assert minute["low1"]["complete"] and minute["high1"]["n"] == 59
    expected = (59 * row["photons"]["pd_out"]["low1_mv"] + last["photons"]["pd_out"]["low1_mv"]) / 60
    assert math.isclose(minute["low1"]["mean_mv"], expected)
    observed = result["observed"]
    assert observed["high1"] is None
    assert math.isclose(observed["low1"], 351 * 3300 / 4095)
    bad = sample_with_low(63)
    bad["photons"]["pd_out"]["low1_mv"] += 1
    with TestCase().assertRaisesRegex(ValueError, "LOW1 witness"):
        acc.ingest(bad)
    assert acc.state["sequence"] == 62

    missing = sample_with_low(63, count=0 if core.ACTIVE_LAP_MODEL == Q355_MODEL else 800)
    pd = missing["photons"]["pd_out"]
    pd.update(low_sample_count=0, low_sum_counts=0, low_sum_squares_counts=0)
    del pd["low1_mv"]
    result = acc.ingest(missing)
    assert result["observed"]["low1"] is None
    assert result["windows"]["600"]["low1"]["n"] == 62
    assert not result["windows"]["60"]["low1"]["complete"]

    # Upgrade a HIGH1-only checkpoint without inventing any LOW1 history.
    for minute in image["minutes"]:
        for key in ("digest", "detail", "sealed_at"):
            del minute[key]
    del image["sensor_sources"]["low1"], image["short_population"]["low1"]
    for second in image["seconds"]:
        del second["low1_mv"]
    for minute in (*image["minutes"], image["open_minute"]):
        del minute["sensors"]["low1"]
    restored.restore(row, image)
    after = restored.ingest(last)["windows"]
    assert after["60"]["high1"]["n"] == 59
    assert after["60"]["low1"]["n"] == 1 and not after["60"]["low1"]["complete"]
    assert after["600"]["low1"]["mean_mv"] == last["photons"]["pd_out"]["low1_mv"]
    assert after["3600"]["low1"]["mean_mv"] == last["photons"]["pd_out"]["low1_mv"]


def test_retire_checkpoint_voltage_populations():
    acc = core.TemperatureAccumulator()
    for seq in range(1, 66):
        row = sample_with_low(seq)
        row["temperature_stats"] = acc.ingest(row)
    rolling = acc.rolling_checkpoint()
    state = row["temperature_stats"]["checkpoint"]
    # Recreate a pre-upgrade checkpoint with a full and a partial minute.
    for name, source in (("high1", "TEENSY.PHOTONS.PD_OUT.HIGH1"),
                         ("low1", "TEENSY.PHOTONS.PD_OUT.LOW1.PRELAUNCH_MEDIAN3_V1")):
        state["sensor_sources"][name] = rolling["sensor_sources"][name] = source
        state["sensor_label_history"][source] = [name]
        mv = round(row["temperature_stats"]["observed"][name], 6)
        for population in (state["total"], state["camp"], rolling["short_population"]):
            population[name] = {"n": seq, "mean": mv, "m2": 0.0}
        for second in rolling["seconds"]:
            second[name + "_mv"] = mv
        for minute in (*rolling["minutes"], rolling["open_minute"]):
            n = minute["slots"]
            minute["sensors"][name] = {"n": n, "sum_nanovolt": n * round(mv * 1e6)}

    resumed = core.TemperatureAccumulator()
    resumed.restore(*json.loads(json.dumps([row, rolling])))
    assert resumed.rolling_checkpoint() == acc.rolling_checkpoint()
    assert resumed.state == acc.state
    next_row = sample_with_low(66)
    assert resumed.ingest(next_row) == acc.ingest(next_row)
    assert resumed.state["camp"]["rtd"]["n"] == 66


def test_readout_history():
    def sample(seq):
        # Different ADC counts: average the observed seconds, not all pulses.
        row = current_row(seq, 0 if seq == 10 else (800 if seq % 2 else 1),
                          adc_code=4095 if seq % 2 else 0)
        row["environment"] = {
            key: {"status": "STALE" if key == "pd" and seq == 11 else "OK",
                  "temperature_c": 33, "pressure_hpa": 1000 + offset + seq / 100}
            for offset, key in enumerate(("pi", "pd", "out"))
        }
        return row

    acc = core.TemperatureAccumulator()
    for seq in range(1, 66):
        row = sample(seq)
        row["temperature_stats"] = acc.ingest(row)
    windows = row["temperature_stats"]["windows"]
    for span, start, end in (("60", 6, 65), ("600", 1, 65), ("3600", 1, 65),
                             ("28800", 1, 65), ("86400", 1, 65)):
        seconds = range(start, end + 1)
        high = windows[span]["high1"]
        assert not high["complete"] and high["n"] == len(seconds) - 1
        assert math.isclose(high["mean_mv"], 3300 * sum(i % 2 for i in seconds) / high["n"])
        for offset, key in enumerate(("pi", "pd", "out")):
            lane = windows[span]["pressure_" + key]
            values = [1000 + offset + i / 100 for i in seconds if key != "pd" or i != 11]
            assert lane["n"] == len(values)
            assert math.isclose(lane["mean_hpa"], sum(values) / len(values))
    assert windows["60"]["pressure_pi"]["complete"]
    assert not windows["60"]["pressure_pd"]["complete"]

    image = acc.rolling_checkpoint()
    restored = core.TemperatureAccumulator()
    restored.restore(*json.loads(json.dumps([row, image])))
    assert restored.rolling_checkpoint() == image
    for seq in range(66, 122):
        assert restored.ingest(sample(seq)) == acc.ingest(sample(seq))

    # Before these readouts existed, no old second or minute can supply them.
    for minute in image["minutes"]:
        for key in ("digest", "detail", "sealed_at"):
            del minute[key]
    for lane in core.READOUT_SOURCES:
        del image["sensor_sources"][lane], image["short_population"][lane]
        for minute in (*image["minutes"], image["open_minute"]):
            del minute["sensors"][lane]
    for second in image["seconds"]:
        del second["high1_mv"], second["low1_mv"], second["pressure_hpa"]
    restored.restore(row, image)
    after = restored.ingest(sample(66))["windows"]
    assert after["60"]["high1"]["n"] == 1 and after["60"]["high1"]["mean_mv"] == 0
    assert after["3600"]["high1"]["n"] == 1 and after["3600"]["pressure_pi"]["n"] == 1
    assert after["600"]["pressure_out"]["n"] == 1 and after["600"]["out"]["n"] == 66


def test_rolling_temperature_minute():
    def sample(second):
        row = current_row(second, 800)
        row["environment"] = {"pd": {"status": "OK", "temperature_c": second - 40.0}}
        if second != 20:
            row["rtd"] = {"status": "OK", "temperature_c": 32.0}
        return row

    acc = core.TemperatureAccumulator()
    for second in range(1, 66):
        row = sample(second)
        row["temperature_stats"] = acc.ingest(row)
    windows = row["temperature_stats"]["windows"]
    pd = windows["60"]["pd"]
    assert pd["complete"] and pd["n"] == 60 and pd["mean_c"] == -4.5
    assert abs(pd["sd_c"] - (60 * 61 / 12) ** 0.5) < 1e-10
    assert windows["60"]["rtd"]["n"] == 59 and not windows["60"]["rtd"]["complete"]
    assert windows["60"]["out"]["mean_c"] is None
    assert windows["600"]["pd"]["n"] == 65 and windows["600"]["pd"]["mean_c"] == -7
    for span in ("3600", "28800", "86400"):
        assert windows[span]["pd"]["n"] == 65 and windows[span]["pd"]["mean_c"] == -7

    # Older canonical rows already retain the exact second samples in the
    # rolling checkpoint, even though their published surface omits 60-SEC.
    del windows["60"]
    restored = core.TemperatureAccumulator()
    restored.restore(row, acc.rolling_checkpoint())
    resumed = sample(66)
    result = restored.ingest(resumed)
    assert result == acc.ingest(resumed)
    assert result["windows"]["60"]["pd"]["mean_c"] == -3.5

    # A gap longer than the window ages all pre-gap readings out.
    after_gap = acc.ingest(sample(129))["windows"]["60"]["pd"]
    assert after_gap["n"] == 1 and after_gap["mean_c"] == 89 and not after_gap["complete"]


def test_sensor_sliding_edges():
    acc = core.TemperatureAccumulator()
    values = dict.fromkeys(core.ROLLING_SENSORS, None)
    # Sparse points force a partial oldest minute in all three long windows.
    times = [1, 2, 60, 57601, 57602, 82801, 82802, 86399, 86400, 86401]
    for u in times:
        values.update(pd=u % 100, low1=200 + u % 7, high1=350 + u % 9)
        acc._append_rolling(u, u, 1, values)
        for span in (3600, 28800, 86400):
            lanes = acc._minute_surface(span)
            included = [t for t in times if u - span < t <= u]
            assert lanes["pd"]["n"] == len(included)
            assert lanes["pd"]["mean_c"] == sum(t % 100 for t in included) / len(included)
            assert lanes["low1"]["mean_mv"] == sum(200 + t % 7 for t in included) / len(included)
            assert lanes["high1"]["mean_mv"] == sum(350 + t % 9 for t in included) / len(included)
            assert lanes["out"]["mean_c"] is None and not lanes["pd"]["complete"]
    assert acc.short.summarize()["pd"]["n"] == 3
    # Before this upgrade there was no second detail for the outgoing minute.
    # Do not substitute 59/60 of that minute or count its expired first sample.
    del acc.minutes[0]["detail"]
    assert acc._minute_surface(86400)["pd"]["n"] == len(times) - 3


def test_sensor_minute_storage():
    acc = core.TemperatureAccumulator()
    for u in range(1, 62):
        row = sample_with_low(u)
        row["temperature_stats"] = acc.ingest(row)
        if u == 60:
            sealed = acc.rolling_checkpoint()
    later = acc.rolling_checkpoint()
    with patch.object(core, "open_db") as db:
        cur = db.return_value.__enter__.return_value.cursor.return_value
        cur.rowcount = 0
        core._store_minute_edges(cur, sealed)
        assert cur.execute.call_count == 2
        key, encoded = cur.execute.call_args.args[1]
        assert key == core._minute_key(0) == core._minute_key(1440)
        core._store_minute_edges(cur, later)
        assert cur.execute.call_count == 2 and "detail" not in later["minutes"][0]
        cur.fetchall.return_value = [{"config_key": key, "payload": json.loads(encoded)}]
        resumed = core.TemperatureAccumulator()
        resumed.restore(row, later)
        assert resumed.rolling_checkpoint() == acc.rolling_checkpoint()
        cur.fetchall.return_value = [{"config_key": key, "payload": []}]
        with TestCase().assertRaisesRegex(ValueError, "does not match checkpoint"):
            resumed.restore(row, later)


def test_pi_first_cutover():
    held = {"enabled": True, "acquisition_id": core.ACQUISITION_ID}
    with (patch.object(core, "_fetch_teensy_recovery_report",
                       side_effect=[core._AcquisitionRestartRequired(), held]),
          patch.object(core, "_wait_for_acquisition_restart") as wait,
          patch.object(core, "_wait_for_startup_infrastructure") as ready):
        assert core._startup_lifecycle_report() == held
        wait.assert_called_once_with()
        ready.assert_called_once_with()

    # Even an empty heartbeat must never relabel an aggregate from the previous model.
    row = current_row(1, 0)
    row["photons"]["stats"]["acquisition_id"] = PREVIOUS_ID
    with TestCase().assertRaisesRegex(ValueError, "acquisition identity"):
        core.prepare_source({"payload": row}, None)


def test_cutover_old_campaign():
    old = {"canonical": {"photons": {"stats": {"acquisition_id": PREVIOUS_ID}}}}
    master = {"campaign": "Overnight1"}
    migration = {"from_acquisition_id": PREVIOUS_ID,
                 "acquisition_id": core.ACQUISITION_ID, "historical_detail_rows_preserved": 12}
    held = {"publication_started": False, "staging_active": False}
    with (patch.object(core, "_read_photons_recovery_config", return_value=old),
          patch.object(core, "_load_active_lantern_master", return_value=master),
          patch.object(core, "_acquisition_epoch_migration", return_value=migration),
          patch.object(core, "_fetch_teensy_recovery_report", side_effect=[
              dict(held, acquisition_id=PREVIOUS_ID), dict(held, acquisition_id=core.ACQUISITION_ID)]),
          patch.object(core, "_fetch_teensy_bringup_report", return_value={}),
          patch.object(core, "_startup_activate_detector_for_heartbeat"),
          patch.object(core, "_close_lantern_for_acquisition") as close,
          patch.object(core, "_startup_cold_start") as cold):
        try:
            core._perform_phase5_recovery()
        except core._AcquisitionRestartRequired:
            pass
        else:
            raise AssertionError("old firmware must not authorize an acquisition cutover")
        close.assert_not_called()
        cold.assert_not_called()
        core._perform_phase5_recovery()
        close.assert_called_once_with(master, migration)
        cold.assert_called_once_with(active_master=None, rows_seen=12, source_epoch_migration=migration)


def main(_argv):
    test_matching_builds()
    test_raw_flight()
    test_nor_h_flight()
    test_nor_h5_flight()
    test_rolling_windows()
    test_h10t_handoff()
    test_independent_cycle_witness()
    test_campaign_means_across_restart()
    test_rolling_high_and_low()
    test_retire_checkpoint_voltage_populations()
    test_readout_history()
    test_rolling_temperature_minute()
    test_sensor_sliding_edges()
    test_sensor_minute_storage()
    test_pi_first_cutover()
    test_cutover_old_campaign()
    print("PHOTONS rolling sensors, recovery and RAW/NOR-H acquisition cutover PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
