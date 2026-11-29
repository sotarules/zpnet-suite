"""Exercise HIGH1 checkpoint recovery and the NOR9.1-to-NOR10 acquisition cutover."""
import sys
from unittest.mock import patch

from zpnet.processes.photons import core
from zpnet.shared.photons_voltage import NOR9_1_ACQUISITION_ID


def current_row(sequence, count):
    mean_mv = 550 * 3300 / 4095 if count else 0.
    pd = {"sample_count": count, "high_sum_counts": 550 * count,
          "high_sum_squares_counts": 550**2 * count}
    if count:
        pd["high1_mv"] = round(mean_mv, 6)
    return {
        "sequence": sequence, "campaign": {"campaign_id": 12, "campaign": "Field", "public_count": sequence},
        "photons": {"stats": {"acquisition_id": core.ACQUISITION_ID, "reset_count": 7, "update_count": sequence},
                    "pd_out": pd, "voltage_normalization": {
                        "model_id": core.NOR10_MODEL, "voltage_source": "PD_OUT_HIGH1_MV",
                        "adc_sample_count": count, "high_mv": mean_mv, "raw_flight_ns": {"n": count},
                        "adjustment_ns": -1.25 if count else 0.}},
    }


def test_continue_high1():
    acc = core.TemperatureAccumulator()
    for sequence in range(1, 62):
        row = current_row(sequence, 800)
        row["temperature_stats"] = acc.ingest(row)
    empty = current_row(62, 0)
    empty["temperature_stats"] = acc.ingest(empty)
    restored = core.TemperatureAccumulator()
    restored.restore(empty, acc.rolling_checkpoint())
    assert restored.rolling_checkpoint() == acc.rolling_checkpoint()
    row = current_row(63, 800)
    result = restored.ingest(row)
    assert acc.ingest(row) == result
    assert result["camp"]["high1"]["n"] == result["camp"]["adjustment"]["n"] == 62
    assert result["camp"]["high1"]["mean_mv"] == row["photons"]["pd_out"]["high1_mv"]
    assert result["gap_count"] == 0 and restored.state["public_count"] == 63


def test_cutover_old_campaign():
    old = {"canonical": {"photons": {"stats": {"acquisition_id": NOR9_1_ACQUISITION_ID}}}}
    master = {"campaign": "Overnight1"}
    migration = {"from_acquisition_id": NOR9_1_ACQUISITION_ID,
                 "acquisition_id": core.ACQUISITION_ID, "historical_detail_rows_preserved": 12}
    held = {"publication_started": False, "staging_active": False}
    with (patch.object(core, "_read_photons_recovery_config", return_value=old),
          patch.object(core, "_load_active_lantern_master", return_value=master),
          patch.object(core, "_acquisition_epoch_migration", return_value=migration),
          patch.object(core, "_fetch_teensy_recovery_report", side_effect=[
              dict(held, acquisition_id=NOR9_1_ACQUISITION_ID), dict(held, acquisition_id=core.ACQUISITION_ID)]),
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
    test_continue_high1()
    test_cutover_old_campaign()
    print("PHOTONS HIGH1 checkpoint recovery and NOR10 acquisition cutover PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
