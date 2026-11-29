"""Exercise the old NOR9 temperature checkpoint at a live LANTERN boundary."""
import sys

from zpnet.processes.photons import core


def legacy_checkpoint():
    probes = {"pi": 27., "pd": 30., "out": 22., "rtd": 32.8}
    values = {**probes, "high5": 445., "high60": 452., "adjustment": -1.25}
    sources = {name: source for name, (_, source) in core.THERMAL_SENSOR_PATHS.items()}
    sources.update(high5="TEENSY.PHOTONS.PD_OUT.HIGH5", high60="TEENSY.PHOTONS.PD_OUT.HIGH60",
                   adjustment=core.ADJUSTMENT_SOURCE)
    pops = {name: {"n": 61, "mean": value, "m2": 0.} for name, value in values.items()}

    def minute(index, slots):
        sensors = {}
        for name, value in values.items():
            unit = ("sum_microdegree_c" if name in probes else
                    "sum_femtosecond" if name == "adjustment" else "sum_nanovolt")
            sensors[name] = {"n": slots, unit: slots * round(value * 1_000_000)}
        return {"index": index, "slots": slots, "gaps": 0, "sensors": sensors}

    state = {
        "schema": core.TEMPERATURE_STATS_SCHEMA, "sensor_sources": sources,
        "sequence": 61, "reset_count": 7, "campaign_id": 12, "campaign": "Field",
        "public_count": 61, "total_complete": True, "campaign_complete": True,
        "gap_count": 0, "total_seconds": 61, "camp_seconds": 61, "total": pops, "camp": pops,
    }
    rolling = {
        "sequence": 61, "reset_count": 7, "update_count": 61, "sensor_sources": sources,
        "seconds": [{"sequence": i, "update_count": i, "gap": False, "temperature_c": probes,
                     "high60_mv": 452., "high5_mv": 445., "adjustment_ns": -1.25}
                    for i in range(1, 62)],
        "minutes": [minute(0, 60)], "open_minute": minute(1, 1),
        "short_population": pops, "short_gaps": 0,
    }
    canonical = {
        "sequence": 61, "photons": {"stats": {"acquisition_id": core.ACQUISITION_ID},
                                    "voltage_normalization": {"voltage_source": "PD_OUT_HIGH5_MV"}},
        "temperature_stats": {"checkpoint": state},
    }
    return canonical, rolling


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
                        "model_id": core.NOR9_MODEL, "voltage_source": "PD_OUT_HIGH1_MV",
                        "adc_sample_count": count, "high_mv": mean_mv, "raw_flight_ns": {"n": count},
                        "adjustment_ns": -1.25 if count else 0.}},
    }


def test_migrate_high1():
    canonical, rolling = legacy_checkpoint()
    acc = core.TemperatureAccumulator()
    acc.restore(canonical, rolling)
    migrated = acc.rolling_checkpoint()
    assert all(row["high1_mv"] is None for row in migrated["seconds"])
    assert migrated["short_population"]["high1"]["n"] == 0
    assert migrated["minutes"][0]["sensors"]["high1"] == {"n": 0, "sum_nanovolt": 0}
    assert migrated["open_minute"]["sensors"]["adjustment"] == rolling["open_minute"]["sensors"]["adjustment"]
    for lane in (*core.THERMAL_SENSOR_PATHS, "adjustment"):
        assert acc.state["camp"][lane] == rolling["short_population"][lane]
        assert migrated["minutes"][0]["sensors"][lane] == rolling["minutes"][0]["sensors"][lane]
    assert set(acc.state["total"]) == {*core.THERMAL_SENSOR_PATHS, "high1", "adjustment"}

    empty = current_row(62, 0)
    empty["temperature_stats"] = acc.ingest(empty)
    restored = core.TemperatureAccumulator()
    restored.restore(empty, acc.rolling_checkpoint())
    row = current_row(63, 800)
    result = restored.ingest(row)
    assert acc.ingest(row) == result
    assert result["camp"]["high1"]["n"] == 1
    assert result["camp"]["high1"]["mean_mv"] == row["photons"]["pd_out"]["high1_mv"]
    assert result["camp"]["adjustment"]["n"] == 62
    assert result["gap_count"] == 0 and restored.state["public_count"] == 63


def main(_argv):
    test_migrate_high1()
    print("PHOTONS HIGH1 checkpoint migration and campaign continuation PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
