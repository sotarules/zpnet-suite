"""Exercise per-fragment readings, temperature recovery and the NOR11 cutover."""
import json
import math
import sys
from unittest import TestCase
from unittest.mock import patch

from tests.photons_voltage_witness import parse_row
from zpnet.processes.photons import core
from zpnet.shared.photons_voltage import NOR10_ACQUISITION_ID, NOR11_MODEL


def current_row(sequence, count, adc_code=550, race_cycles=3086, cps=600_000_000):
    mean_mv = adc_code * 3300 / 4095 if count else 0.
    pd = {"sample_count": count, "high_sum_counts": adc_code * count,
          "high_sum_squares_counts": adc_code**2 * count}
    if count:
        pd["high1_mv"] = round(mean_mv, 6)
    retained = {"sequence": sequence, "retained_count": count,
                "dwt_cycles_per_second": cps if count else 0}
    if count:
        retained["retained_mean_cycles"] = race_cycles
    lap_ns = race_cycles * 1_000_000_000 / cps
    flight = {"n": count, "mean": lap_ns, "min": lap_ns, "max": lap_ns,
              "m2": 0.0, "stddev": 0.0, "stderr": 0.0} if count else {"n": 0}
    stamp = f"2026-11-30T00:{sequence // 60:02d}:{sequence % 60:02d}Z"
    witness = {
        "schema": "PHOTONS_VOLTAGE_NORMALIZATION_V1", "model_id": NOR11_MODEL,
        "application": "RAW_PASSTHROUGH", "voltage_source": "PD_OUT_HIGH1_MV",
        "adc_sample_count": count, "high_mv": mean_mv, "reference_mv": 440.0,
        "offset_ns": 0, "slope_ns_per_mv": 0, "quadratic_ns_per_mv2": 0, "adjustment_ns": 0,
        "raw_flight_ns": flight.copy(), "published_flight_ns": flight.copy(),
    }
    return {
        "sequence": sequence, "campaign": {"campaign_id": 12, "campaign": "Field", "public_count": sequence},
        "published_at_utc": stamp, "context_timing": {
            "context_at_utc": stamp, "fragment_received_at_utc": stamp,
            "context_after_ingress_ms": 0, "round_trip_ms": 0},
        "normalization": {**witness, "normalization_id": NOR11_MODEL},
        "photons": {"stats": {"acquisition_id": core.ACQUISITION_ID, "reset_count": 7, "update_count": sequence},
                    "fragment_elapsed_ms": 1000, "core": retained, "race": {"flight_ns": flight.copy()},
                    "pd_out": pd, "voltage_normalization": witness},
    }


def test_raw_flight():
    normalizer = core.Normalizer()
    for seq, (code, temp) in enumerate(((0, None), (550, 22.0), (4095, 40.0)), 1):
        row = current_row(seq, 800, code, cps=599_981_237)
        if temp is not None:
            row["environment"] = {"pd": {"status": "OK", "age_ms": 0,
                "raw_temperature_c": temp, "sampled_at_utc": row["published_at_utc"]}}
        measurement = normalizer.measure(row)
        assert measurement["status"] == "FIRMWARE_RAW"
        assert measurement["correction_ns"] == 0
        assert measurement["normalized_flight_ns"] == measurement["raw_flight_ns"]
        assert measurement["raw_flight_ns"] == row["photons"]["race"]["flight_ns"]
        row["measurement"] = measurement
        replay = parse_row(seq, "Field", row)
        assert replay.published_ns == replay.raw_ns and replay.adjustment_ns == 0.0

    empty = normalizer.measure(current_row(4, 0))
    assert empty["status"] == "NO_ACCEPTED_RACES" and empty["normalized_flight_ns"] is None

    for key, value in (("adjustment_ns", 1e-12), ("offset_ns", 1e-12),
                       ("model_id", "NONE"), ("application", "UNIFORM_OFFSET_AT_FRAGMENT_DRAIN")):
        row = current_row(1, 800)
        row["photons"]["voltage_normalization"][key] = value
        with TestCase().assertRaises(ValueError):
            normalizer.measure(row)
    for count in (0, 800):
        row = current_row(1, count)
        row["photons"]["voltage_normalization"]["published_flight_ns"]["m2"] = 2
        with TestCase().assertRaises(ValueError):
            normalizer.measure(row)


def test_independent_cycle_witness():
    row = current_row(1, 800)
    instrument = row["photons"]
    witness = instrument["voltage_normalization"]
    row["measurement"] = core.Normalizer().measure(row)
    for population in (witness["raw_flight_ns"], witness["published_flight_ns"],
                       instrument["race"]["flight_ns"], row["measurement"]["raw_flight_ns"],
                       row["measurement"]["normalized_flight_ns"]):
        for field in ("min", "mean", "max"):
            population[field] += 1.25
    # Every copy agrees and ADJ is zero. Only the measured DWT cycles expose the shift.
    with TestCase().assertRaisesRegex(ValueError, "retained cycles"):
        parse_row(1, "Field", row)


def test_raw_campaign_mean_across_restart():
    normalizer = core.Normalizer()
    stats = core.StabilityAccumulator()
    for seq in range(1, 61):
        row = current_row(seq, 800, race_cycles=3090 if seq <= 30 else 3084)
        row["measurement"] = normalizer.measure(row)
        row["stability"] = stats.ingest(row)
        if seq == 30:
            stats = core.StabilityAccumulator()
            stats.restore(row)
    minute = row["stability"]["windows"]["60"]
    assert minute["normalized"] == minute["raw"]
    assert abs(minute["raw"]["completed_mean_ns"] - 5145.0) < 1e-9


def sample_with_low(sequence, count=800, low_code=350):
    row = current_row(sequence, count)
    row["photons"]["pd_out"].update(
        low_acquisition="PRELAUNCH_MEDIAN3_V1", low_sample_count=800,
        low_sum_counts=800 * low_code, low_sum_squares_counts=800 * low_code**2,
        low1_mv=round(low_code * 3300 / 4095, 6))
    row["rtd"] = {"status": "OK", "temperature_c": 29.5 + sequence / 1000}
    return row


def test_fragment_only_voltages():
    acc = core.TemperatureAccumulator()
    for seq in range(1, 62):
        row = sample_with_low(seq)
        surface = acc.ingest(row)
    assert surface["observed"]["high1"] == row["photons"]["pd_out"]["high1_mv"]
    assert math.isclose(surface["observed"]["low1"], 350 * 3300 / 4095)
    assert core._pd_out_statistics(row["photons"])["low"]["sd"] == 0.0
    assert set(surface["windows"]) == {"60", "600", "3600", "28800", "86400"}
    for lanes in (*surface["windows"].values(), surface["camp"], surface["total"]):
        assert set(lanes) == {"pi", "pd", "out", "rtd", "adjustment"}
    for image in (surface["checkpoint"], acc.rolling_checkpoint()):
        data = json.dumps(image).lower()
        assert "high1" not in data and "low1" not in data

    # The prelaunch LOW1 observation survives even without a returned pulse.
    last = sample_with_low(62, count=0, low_code=351)
    observed = acc.ingest(last)["observed"]
    assert observed["high1"] is None
    assert math.isclose(observed["low1"], 351 * 3300 / 4095)
    bad = sample_with_low(63)
    bad["photons"]["pd_out"]["low1_mv"] += 1
    with TestCase().assertRaisesRegex(ValueError, "LOW1 witness"):
        acc.ingest(bad)
    assert acc.state["sequence"] == 62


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
        mv = row["temperature_stats"]["observed"][name]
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
        assert windows[span]["pd"]["n"] == 60 and windows[span]["pd"]["mean_c"] == -9.5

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


def test_cutover_old_campaign():
    old = {"canonical": {"photons": {"stats": {"acquisition_id": NOR10_ACQUISITION_ID}}}}
    master = {"campaign": "Overnight1"}
    migration = {"from_acquisition_id": NOR10_ACQUISITION_ID,
                 "acquisition_id": core.ACQUISITION_ID, "historical_detail_rows_preserved": 12}
    held = {"publication_started": False, "staging_active": False}
    with (patch.object(core, "_read_photons_recovery_config", return_value=old),
          patch.object(core, "_load_active_lantern_master", return_value=master),
          patch.object(core, "_acquisition_epoch_migration", return_value=migration),
          patch.object(core, "_fetch_teensy_recovery_report", side_effect=[
              dict(held, acquisition_id=NOR10_ACQUISITION_ID), dict(held, acquisition_id=core.ACQUISITION_ID)]),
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
    test_raw_flight()
    test_independent_cycle_witness()
    test_raw_campaign_mean_across_restart()
    test_fragment_only_voltages()
    test_retire_checkpoint_voltage_populations()
    test_rolling_temperature_minute()
    test_cutover_old_campaign()
    print("PHOTONS one-second voltages, temperature recovery and NOR11 acquisition cutover PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
