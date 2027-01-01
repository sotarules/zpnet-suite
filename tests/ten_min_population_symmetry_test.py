"""Regression checks for rolling campaign boundaries and whole-campaign means.

Run with: zt ten_min_population_symmetry_test [--nor12]
Only reads local source files; no database writes, network RPCs or hardware I/O.
Prints one concise result directly to STDOUT.
"""
from __future__ import annotations

import ast
import copy
from collections import deque
from threading import RLock
from types import SimpleNamespace
import math
import re
import sys
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from zpnet.shared import display_format as display, photons_voltage as voltage
from zpnet.shared.photons_advisory import _photons_race_health, advisory, nor12_control
from zpnet.stats.display import display_model
from zpnet.processes.photons import nor12r

def source(name):
    return (ROOT / name).read_text()


def function(tree, name):
    return next(n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name == name)


def isolate(tree, names, namespace):
    namespace["Q_MODELS"] = voltage.Q_MODELS
    namespace["HIGH1_MODEL"] = voltage.HIGH1_MODEL
    nodes = [function(tree, name) for name in names]
    future = ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0)
    module = ast.fix_missing_locations(ast.Module(body=[future, *nodes], type_ignores=[]))
    exec(compile(module, "<ten-minute-test>", "exec"), namespace)
    return namespace


def test_photons_bookends():
    tree = ast.parse(source("zpnet/processes/photons/core.py"))
    ns = isolate(tree, ["_lap_value_from_endpoints", "_lap_bookend", "_ppb_minute_key", "_uses_rise_only",
                        "_missed_hour_anchor", "_missed_start_lap",
                        "_campaign_public_decoration", "_campaign_decoration_from_firmware",
                        "_master_campaign_mean_lap"], {
        "copy": copy, "nor12r": nor12r, "_campaign_lock": RLock(), "_state_lock": RLock(),
        "_closing_campaigns": [],
        "PHOTONS_RECOVERY_60_SEC_SECONDS": 60,
        "PHOTONS_RECOVERY_10_MIN_SECONDS": 600,
        "PHOTONS_RECOVERY_60_MIN_SECONDS": 3600,
        "LANTERN_CAMPAIGN_SCHEMA": "LANTERN_CAMPAIGN_V1",
        "CAMPAIGN_TYPE_LANTERN": "LANTERN",
    })
    row = {"photons": {"stats": {"lap_buckets": {
        "60_sec": {"mean_lap_ns": 5147.4},
        "10_min": {"mean_lap_ns": 5147.6},
        "60_min": {"mean_lap_ns": 5147.8},
    }}}}
    assert ns["_lap_bookend"](row, "10_min") == 5147.6
    assert ns["_lap_bookend"](row, "60_sec") == 5147.4
    assert ns["_lap_bookend"]({"lap_60s_ns": 5146.0}, "60_sec") == 5146.0
    # At sequence 700, the trailing 600-second mean contains 550 seconds
    # at 5100 ns and 50 seconds at 5200 ns; the 60-SEC result differs.
    endpoints = [{"sequence": s, "lap_count": s * 100,
                  "total_lap_gnss_ns": (min(s, 650) * 100 * 5100
                                          + max(0, s - 650) * 100 * 5200)}
                 for s in range(701)]
    checkpoint = {"second_history": endpoints[100:]}
    ten = ns["_missed_start_lap"](checkpoint, 700, "10_min")
    minute = ns["_missed_start_lap"](checkpoint, 700, "60_sec")
    assert abs(ten - (550 * 5100 + 50 * 5200) / 600) < 1e-9
    assert abs(minute - (10 * 5100 + 50 * 5200) / 60) < 1e-9
    assert ns["_missed_start_lap"]({"second_history": endpoints[200:]}, 700, "10_min") is None
    # Delayed START: use the producer minute grid even when the old edge
    # has long since expired from the second ring. Never bridge a missing key.
    def point(seq):
        return dict(sequence=seq, lap_count=seq, total_lap_gnss_ns=5100 * seq + 100 * min(seq, 121))

    history = [point(0)] + [point(s) for s in range(1, 3670, 60)]
    image = dict(minute_history=history, second_history=[point(s) for s in range(3069, 3670)])
    missed = ns["_missed_start_lap"]
    assert missed(image, 3661, "60_min") == (5100 * 3600 + 100 * 60) / 3600  # anchor 61
    assert missed(image, 3662, "60_min") == 5100  # anchor 121, not 62
    assert missed(image, 3600, "60_min") == point(3600)["total_lap_gnss_ns"] / 3600
    assert missed(dict(image, minute_history=history[1:]), 3600, "60_min") is None
    assert missed(dict(image, second_history=[]), 3662, "60_min") is None
    assert missed(dict(image, minute_history=history[:9] + history[10:]), 3662, "60_min") is None
    decoration = ns["_campaign_public_decoration"]({
        "campaign": "Sample", "campaign_id": 1, "started_at": "UTC",
        "lap_bookend_window": "10_min"})
    assert decoration["lap_bookend_window"] == "10_min"
    assert ns["_campaign_public_decoration"]({
        "campaign": "Historic", "campaign_id": 2, "started_at": "UTC"
    })["lap_bookend_window"] == "60_sec"
    # The boundary window belongs to the campaign. The independent mean belongs
    # to its accepted races, including unequal populations in successive seconds.
    ns["_latest_photons"] = dict(row, sequence=700, gnss={"altitude_m": 77})
    for window, expected_start in (("60_sec", 5147.4), ("10_min", 5147.6), ("60_min", 5147.8)):
        ns["_active_campaign"] = {"campaign": "Drive", "campaign_id": 1,
                                  "started_at": "UTC", "lap_bookend_window": window}
        fragment = {"campaign": "Drive", "schema": "LANTERN_FRAGMENT_V1",
                    "start_after_sequence": 700, "public_count": 1,
                    "final": False, "stats": {"lap_count": 0, "total_lap_gnss_ns": 0}}
        decorate = ns["_campaign_decoration_from_firmware"]
        current = dict(row, gnss={"altitude_m": 2500})
        first = decorate(fragment, checkpoint, current)
        assert (first["start_lap_ns"], first["start_altitude_m"]) == (expected_start, 77)
        assert first["mean_lap_ns"] is None and "end_lap_ns" not in first
        total = 3 * 5100 + 7 * 5200
        stats = {"lap_count": 10, "total_lap_gnss_ns": total, "mean_lap_ns": total / 10}
        fragment.update(public_count=3, final=True, stop_after_sequence=703, stats=stats)
        current["photons"] = {"stats": {"lap_buckets": {window: {"mean_lap_ns": 5150.5}}}}
        final = decorate(fragment, checkpoint, current)
        assert (final["start_lap_ns"], final["end_lap_ns"], final["end_altitude_m"]) == (expected_start, 5150.5, 2500)
        assert final["mean_lap_ns"] == 5170 and final["public_count_observation_gap"] == 1
    stored = {"report": {"campaign_stats": stats}}
    assert ns["_master_campaign_mean_lap"](stored) == 5170
    assert ns["_master_campaign_mean_lap"]({"report": {"instrument_stats": stats}}) is None

    code = source("zpnet/processes/photons/core.py")
    for required in ('LANTERN_LAP_BOOKEND_WINDOW = "10_min"',
                     '"lap_bookend_window": LANTERN_LAP_BOOKEND_WINDOW',
                     '"lap_bookend_window": master_payload.get("lap_bookend_window", "60_sec")',
                     '"latest_lap_ns": _lap_bookend(',
                     '"lap_bookend_window": payload.get("lap_bookend_window", "60_sec")'):
        assert required in code, required


def test_stats():
    tree = ast.parse(source("zpnet/stats/core.py"))
    class Last:
        def __init__(self, row): self.row = row
        def get(self): return self.row
    class Cache:
        def __init__(self, clocks, photons):
            self.data = {"CLOCKS": clocks, "PHOTONS": photons}
            self.ages = {key: 0 if value is not None else None for key, value in self.data.items()}
        def age_s(self, topic): return self.ages[topic]
        def get(self, topic): return self.data[topic]

    peninsula = {"campaign": "Peninsula", "ratio": {"n": 9000, "ocxo1_ppb": 1.25, "ocxo2_ppb": -2.0},
                 "start_altitude_m": 5, "end_altitude_m": 7, "ppb_bookend_window": "10_min",
                 "start_ppb": {"ocxo1": 0.0, "ocxo2": 0.75}, "end_ppb": {"ocxo1": 1.0, "ocxo2": 0.25}}
    last_lantern = {"campaign": "Previous", "start_lap_ns": 5100.0, "end_lap_ns": 5110.0,
                    "lap_bookend_window": "60_sec", "start_altitude_m": 9, "end_altitude_m": -1}
    ns = isolate(tree, ["field", "number", "temperature", "fresh", "difference", "ocxo_window_snapshot",
                        "campaign_alt_delta", "tempest_snapshot", "lap_buckets", "lantern_snapshot", "snapshot"], {
        "math": math, "FEED_MAX_AGE_S": 4.0, "altitude_text": display.altitude_text,
        "_RTD_DISPLAY": {k: display.RtdDisplay() for k in ("CLOCKS", "PHOTONS")},
        "advisory": advisory, "nor12_control": nor12_control,
        "_recovery": (1., "NOMINAL"), "time": SimpleNamespace(monotonic=lambda: 2.),
        "optical_summary": display.optical_summary,
        "photons_model_label": display.photons_model_label,
        "last_lantern": Last(last_lantern), "last_tempest": Last(peninsula), "window_label": display.window_label,
    })
    clocks = {
        "clocks": {"system_time_utc": "2026-11-29T20:00:00Z",
                   "stats": {"ocxo1": {"ppb_buckets": {"60_sec": 0.0, "10_min": 0.1712346,
                                                      "60_min": 0.125}},
                             "ocxo2": {"ppb_buckets": {"60_sec": -15.25, "10_min": -0.456789}}},
                   "ocxo_mean_ns": {"10_min": {"ocxo1": 1_000_000_010, "ocxo2": 999_999_995}},
                   "ocxo_last_measured": {"60_min": {"ocxo2": 1_000_000_001}}},
        "rtd": {"status": "OK", "temperature_c": 33.25},
        "environment": {"pd": {"status": "OK", "temperature_c": 32.5},
                        "out": {"status": "OK", "temperature_c": 19.75}},
        "gnss": {"altitude_m": 2531},
    }
    photons = {
        "photons": {"stats": {"lap_buckets": {"60_sec": {"mean_lap_ns": 5110.0},
                                             "10_min": {"mean_lap_ns": 5147.5}}},
                    "pd_out": {"sample_count": 800, "high1_mv": 440.0, "low1_mv": 288.75},
                    "race": {"flight_ns": {"n": 800, "mean": 5160.9534}},
                    "voltage_normalization": {"model_id": voltage.NOR_H_MODEL, "adjustment_ns": 11.8284,
                                              "raw_flight_ns": {"n": 800, "mean": 5149.125}}},
        "measurement": {"correction_ns": -11.8284},
        "laser_dac": {"commanded_dac_v": 1.649},
        "gnss": {"altitude_m": 2513.5},
        "campaign": {"campaign": "Ascent", "start_lap_ns": 5147.1, "lap_bookend_window": "10_min",
                     "start_altitude_m": 13.5},
    }
    cache = Cache(clocks, photons)
    drive = ns["snapshot"](cache)
    assert drive["system_time"] == "20:00:00" and drive["altitude"] == "2,531 (8,304)"
    assert (drive["max31865"], drive["bme_pd"], drive["bme_out"]) == ("33.25", "32.50", "19.75")
    assert drive["drv200_v"] == "1.649"
    voltage_keys = ("high1_mv", "low1_mv", "delta_mv")
    assert [drive[k] for k in voltage_keys] == ["440.000", "288.750", "151.250"]
    # Legacy observations retain the RTD reference. Old actuator readings
    # must never appear in the live frame, even during an upgrade.
    photons["rtd"] = {"heater": {"status": "HEATING", "relay_on": True, "target_c": 29.5}}
    photons["optical_fan"] = {"duty_percent": 20, "rpm": 311.8}
    photons["temperature_monitor"] = {"current_c": 29.481, "target_c": 29.5}
    legacy = ns["snapshot"](cache)
    assert "optical_heater" not in legacy and "optical_fan" not in legacy
    assert legacy["optical"] == {"current_c": 29.481, "target_c": 29.5, "sensor_label": "MAX31865"}
    legacy_photons = copy.deepcopy(photons)
    del photons["optical_fan"]
    photons["rtd"] = dict(clocks["rtd"])
    photons["environment"] = {"pd": {"status": "OK", "raw_temperature_c": 33.05}}
    photons["temperature_monitor"] = {"current_c": 33.05, "target_c": 33.0,
                                      "source": "PI.I2C1.BME280.0x77"}
    current = ns["snapshot"](cache)
    assert current["optical"] == {"current_c": 33.05, "target_c": 33.0, "sensor_label": "BME PD"}
    cache.ages["CLOCKS"] = 10
    assert ns["snapshot"](cache)["max31865"] == "33.25"
    photons["rtd"]["status"] = "RTD_FAULT"
    fault = ns["snapshot"](cache)
    assert fault["max31865"] is None and fault["optical"] == current["optical"]
    cache.ages["CLOCKS"] = 0
    photons.clear()
    photons.update(legacy_photons)
    cache.ages["PHOTONS"] = 10
    stale = ns["snapshot"](cache)
    assert "optical_heater" not in stale and "optical_fan" not in stale
    assert stale["optical"]["current_c"] is None and stale["optical"]["target_c"] is None
    assert all(stale[k] is None for k in voltage_keys)
    assert all(stale[k] is None for k in ("lap_model", "lap_1s", "lap_raw_1s", "lap_adj_1s"))
    cache.ages["PHOTONS"] = 0
    assert drive["lap"] == "5,147.500000" and drive["lantern"]["delta"] == "+0.400000"
    assert drive["lap_raw_1s"] == "5,149.125000" and drive["lap_60s"] == "5,110.000000"
    assert (drive["lap_model"], drive["lap_adj_1s"], drive["lap_1s"]) == ("NOR-H", "+11.828400", "5,160.953400")
    controlled = copy.deepcopy(photons)
    controlled["photons"]["voltage_normalization"].update(model_id=voltage.NOR11_MODEL, adjustment_ns=0)
    controlled["photons"]["race"]["flight_ns"] = controlled["photons"]["voltage_normalization"]["raw_flight_ns"]
    controlled["nor12"] = dict(schema="PI_PHOTONS_NOR12_V1", enabled=True, status="LOCKED")
    active = Cache(clocks, controlled)
    lock = ns["snapshot"](active)
    assert lock["lap_raw_1s"] == lock["lap_1s"] and lock["lap_adj_1s"] == "+0.000000"
    assert lock["lap_model"] == "NOR12 (RAW)"
    assert (lock["norm_advisory"], lock["norm_tone"]) == ("NOMINAL", "green")
    corrected = copy.deepcopy(controlled)
    corrected["nor12"].update(status="LIMIT LOW")
    corrected["nor12r"] = dict(schema="PI_PHOTONS_NOR12R_V1", raw_ns=5149.125,
                               adjustment_ns=1.125, lap_ns=5150.25, weight=1.0,
                               lap_buckets={"60_sec": {"mean_lap_ns": 5149.5},
                                            "10_min": {"mean_lap_ns": 5148.0}})
    result = ns["snapshot"](Cache(clocks, corrected))
    assert (result["lap_model"], result["lap_raw_1s"], result["lap_adj_1s"], result["lap_1s"]) == (
        "NOR12R", "5,149.125000", "+1.125000", "5,150.250000")
    assert (result["lap_60s"], result["lap"], result["lantern"]["delta"]) == (
        "5,149.500000", "5,148.000000", "+0.900000")
    assert (result["norm_advisory"], result["norm_tone"]) == ("NOMINAL", "green")
    corrected["campaign"].update(final=True, end_lap_ns=5147.25)
    assert ns["snapshot"](Cache(clocks, corrected))["lantern"]["delta"] == "+0.150000"
    corrected["photons"]["race"]["flight_ns"].update(n=0)
    corrected["nor12r"].update(raw_ns=None, lap_ns=None, adjustment_ns=0.0, weight=0.0)
    result = ns["snapshot"](Cache(clocks, corrected))
    assert all(result[k] is None for k in ("lap_1s", "lap_raw_1s", "lap_adj_1s"))
    assert result["lap_60s"] == "5,149.500000"

    fixed = copy.deepcopy(controlled)
    fixed["nor12"].update(status="FIXED", reason="NOR13")
    fixed["campaign"].update(lap_bookend_window="60_min")
    fixed["nor12r"] = dict(schema="PI_PHOTONS_NOR13B_V1", model="NOR13-B",
                           adjustment_ns=0., lap_ns=5149.125, lap_buckets={"60_min": {"mean_lap_ns": 5148.}})
    snapshot = ns["snapshot"](Cache(clocks, fixed))
    assert (snapshot["lap_model"], snapshot["norm_tone"], snapshot["lap_adj_1s"]) == ("NOR13-B", "green", "+0.000000")
    assert snapshot["lantern"]["delta"] == "+0.900000" and snapshot["lap_60s"] is None
    # Short-pulse RAW remains published even before the first ADC pair.
    raw = copy.deepcopy(fixed)
    raw["nor12r"].update(schema="PI_PHOTONS_RAW_V1", model="RAW")
    del raw["photons"]["pd_out"]["high1_mv"]
    for status, reason in (("WARMUP", ""), ("HOLD", "NO PAIR"), ("HOLD", "NO CROSS"), ("FIXED", "")):
        raw["nor12"].update(status=status, reason=reason)
        snapshot = ns["snapshot"](Cache(clocks, raw))
        assert (snapshot["lap_model"], snapshot["norm_tone"], snapshot["norm_advisory"]) == ("RAW", "green", "RAW")
        assert snapshot["lap_1s"] == snapshot["lap_raw_1s"] == "5,149.125000"
        assert snapshot["lap_adj_1s"] == "+0.000000" and snapshot["lantern"]["delta"] == "+0.900000"
        assert snapshot["high1_mv"] is None and snapshot["low1_mv"] == "288.750"
    raw["nor12"].update(status="FAULT", reason="DAC")
    assert advisory(raw) == ("red", "FAULT: DAC")
    fixed["nor12r"].update(adjustment_ns=None, lap_ns=None, lap_buckets={})
    for status, reason, label in (("WARMUP", "", "WARMUP"), ("HOLD", "NO CROSS", "HOLD: NO CROSS")):
        fixed["nor12"].update(status=status, reason=reason)
        snapshot = ns["snapshot"](Cache(clocks, fixed))
        assert (snapshot["norm_tone"], snapshot["norm_advisory"]) == ("amber", label)
        assert snapshot["lap_raw_1s"] == "5,149.125000" and snapshot["lantern"]["delta"] is None
        assert all(snapshot[k] is None for k in ("lap_1s", "lap_adj_1s", "lap_60s", "lap", "lap_1h"))

    for status in ("TRACKING", "LIMIT LOW", "LIMIT HIGH", "SETTLING", "WARMUP"):
        controlled["nor12"].update(status=status)
        frame = ns["snapshot"](active)
        assert (frame["norm_advisory"], frame["norm_tone"]) == ("NOMINAL", "green")
        assert controlled["nor12"]["status"] == status
    controlled["nor12"].update(status="HOLD", reason="NO CROSS")
    assert ns["snapshot"](active)["norm_advisory"] == "HOLD: NO CROSS"
    for status, reason, label in (("PAUSED", "MANUAL", "MANUAL"), ("PAUSED", "OPERATOR", "PAUSED"),
                                  ("WAITING", "RECOVERY", "WAITING")):
        controlled["nor12"].update(enabled=False, status=status, reason=reason)
        snapshot = ns["snapshot"](active)
        assert snapshot["lap_model"] == "NOR12 (RAW)"
        assert (snapshot["norm_tone"], snapshot["norm_advisory"]) == ("amber", label)
    controlled["nor12"].update(enabled=False, status="FAULT", reason="NOT RAW")
    controlled["photons"]["voltage_normalization"]["model_id"] = voltage.H10T_MODEL
    assert ns["snapshot"](active)["norm_advisory"] == "FAULT: NOT RAW"
    active.ages["PHOTONS"] = 10
    assert ns["snapshot"](active)["norm_tone"] == "idle"
    photons["photons"]["race"]["flight_ns"] = {"n": 0}
    photons["photons"]["voltage_normalization"].update(raw_flight_ns={"n": 0}, adjustment_ns=0)
    empty = ns["snapshot"](cache)
    assert all(empty[k] is None for k in ("lap_1s", "lap_raw_1s", "lap_adj_1s"))
    assert empty["high1_mv"] == "440.000" and empty["lap_60s"] == drive["lap_60s"]
    assert drive["lantern"]["active"] and drive["lantern"]["name"] == "Ascent"
    assert not drive["tempest"]["active"] and drive["tempest"]["name"] == "Peninsula"
    assert drive["tempest"]["n"] == "9,000" and drive["tempest"]["ppb_window"] == "10-MIN"
    assert drive["tempest"]["ocxo1"]["bookend_delta_ppb"] == "+1.000000"
    assert drive["tempest"]["ocxo2"]["bookend_delta_ppb"] == "-0.500000"
    assert drive["lantern"]["delta_alt"] == "+2,500 (+8,202)"
    assert drive["tempest"]["delta_alt"] == "+2 (+7)"
    expected_ppb = {"60_sec": {"ocxo1": "+0.000000", "ocxo2": "-15.250000"},
                    "10_min": {"ocxo1": "+0.171235", "ocxo2": "-0.456789"},
                    "60_min": {"ocxo1": "+0.125000", "ocxo2": None},
                    "8_hour": {"ocxo1": None, "ocxo2": None},
                    "24_hour": {"ocxo1": None, "ocxo2": None}}
    assert drive["ocxo_ppb"] == expected_ppb
    facts, mode, lantern, tempest = display_model(drive)["sections"]
    assert mode["title"] == "PHOTONS"
    assert [(r["label"], r["value"], r.get("unit", "")) for r in facts["rows"]] == [
        ("SYSTEM TIME", "20:00:00", "UTC"), ("ALT", "2,531 (8,304)", ""),
        ("BME PD", "32.50", "°C"), ("MAX31865", "33.25", "°C"), ("BME OUT", "19.75", "°C")]
    assert lantern["title"].startswith("LANTERN") and tempest["title"].startswith("LAST TEMPEST")
    assert [(r["label"], r["value"]) for r in lantern["rows"][-2:]] == [
        ("LAP DELTA · 10-MIN", "+0.400000"), ("ALT DELTA", "+2,500 (+8,202)")]
    assert [(r["label"], r["value"]) for r in tempest["rows"]] == [
        ("OCXO1 · 1-HOUR PPB", "+0.125000"), ("8-HOUR", "---"), ("24-HOUR", "---"),
        ("LAST Δ PPB · 10-MIN", "+1.000000"),
        ("OCXO2 · 1-HOUR PPB", "---"), ("8-HOUR", "---"), ("24-HOUR", "---"),
        ("LAST Δ PPB · 10-MIN", "-0.500000"), ("ALT DELTA", "+2 (+7)")]
    assert lantern["rows"][-1]["gap"] and tempest["rows"][-1]["gap"] and tempest["rows"][4]["gap"]
    ns["last_tempest"].row = None
    no_campaign = ns["snapshot"](cache)
    assert no_campaign["tempest"] is None and no_campaign["ocxo_ppb"] == expected_ppb

    campaign = {"state": "STARTED", "name": "Pinos", "start_altitude_m": 2530,
                "start_ratio_campaign": "Peninsula", "start_ratio_ppb": {"ocxo1": 1.25, "ocxo2": -2},
                "start_ppb": {"ocxo1": 10.0, "ocxo2": -5.0},
                "ratio": {"ocxo1_ppb": None, "ocxo2_ppb": None, "n": 0}}
    clocks["campaign"] = campaign
    initial = ns["snapshot"](cache)["tempest"]
    assert initial["name"] == "Pinos" and initial["active"] and initial["n"] == "0"
    assert initial["ppb_window"] == "60-SEC"
    assert initial["ocxo1"]["bookend_delta_ppb"] == "-10.000000"
    assert initial["ocxo2"]["bookend_delta_ppb"] == "-10.250000"

    campaign["ratio"] = {"n": 86400, "ocxo1_ppb": 1.251157407, "ocxo2_ppb": -2.001157407}
    summit = ns["snapshot"](cache)["tempest"]
    assert summit["n"] == "86,400" and summit["delta_alt"] == "+1 (+3)"
    assert summit["ocxo1"]["ppb"] == "+1.251157" and summit["ocxo1"]["bookend_delta_ppb"] == "-10.000000"
    assert summit["ocxo2"]["ppb"] == "-2.001157" and summit["ocxo2"]["bookend_delta_ppb"] == "-10.250000"
    campaign["ppb_bookend_window"] = "60_min"
    hourly = ns["snapshot"](cache)["tempest"]
    assert hourly["ppb_window"] == "1-HOUR" and hourly["ocxo1"]["bookend_delta_ppb"] == "-9.875000"
    campaign["ppb_bookend_window"] = "10_min"
    assert ns["snapshot"](cache)["tempest"]["ocxo1"]["bookend_delta_ppb"] == "-9.828765"
    photons["campaign"]["lap_bookend_window"] = "60_sec"
    assert ns["snapshot"](cache)["lantern"]["delta"] == "-37.100000"
    campaign.pop("start_ratio_ppb")
    unpaired = ns["snapshot"](cache)["tempest"]
    assert unpaired["ocxo1"]["ppb"] == "+1.251157" and unpaired["ocxo1"]["delta_ppb"] is None
    photons["campaign"].update(final=True, end_altitude_m=13.5)
    assert ns["snapshot"](cache)["lantern"]["delta_alt"] == "+0 (+0)"
    del photons["campaign"]["end_altitude_m"]
    assert ns["snapshot"](cache)["lantern"]["delta_alt"] == "---"
    cache.ages = {"CLOCKS": 5, "PHOTONS": 5}
    no_feed = ns["snapshot"](cache)
    assert no_feed["lap"] is None and no_feed["drv200_v"] is None
    assert not no_feed["clocks_live"] and not no_feed["photons_live"]
    assert all(value is None for lanes in no_feed["ocxo_ppb"].values() for value in lanes.values())
    assert no_feed["lantern"]["name"] == "Previous" and not no_feed["lantern"]["active"]
    assert no_feed["lantern"]["delta_alt"] == "-10 (-33)"


def test_metrics_html():
    metrics = source("zpnet/metrics/readout_blocks.py")
    tree = ast.parse(metrics)
    ns = isolate(tree, ["_photons_summary_header", "_photons_summary_line", "_fmt",
                        "_campaign_cells", "_clock_campaign_cells", "_campaign_mean_ppb",
                        "_clock_campaign_lines", "_campaign_table_lines", "_comma_int"], {
        "_window_label": display.window_label, "ocxo_tau": display.ocxo_tau,
        "PPB_BUCKET_KEYS": ("60_sec", "10_min", "60_min", "8_hour", "24_hour"),
        "PHOTONS_MEAN_WIDTH": 14,
        "_altitude_text": lambda value, signed=False: format(value, "+.0f" if signed else ".0f"),
        "_to_float": float,
    })
    assert ns["_photons_summary_header"]().split() == [
        "SEC", "1-SEC", "60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR"]
    assert all(token not in metrics for token in ("DELTA C", "CAMP TEMP", "TARGET ERROR"))
    assert "START WIN" in metrics and "END LAP 60-SEC" not in metrics
    campaign = {"start_ratio_ppb": {"ocxo1": 1.25}, "ratio": {"ocxo1_ppb": 1.251157407},
                "start_altitude_m": 2530, "start_ppb": {"ocxo1": 10.0}}
    assert ns["_clock_campaign_cells"](campaign, "ocxo1", 20.0, 2531) == (
        "+10.000000", "2530", "+20.000000", "2531", "+1.251157", "+10.000000", "+1")
    footer = ns["_clock_campaign_lines"]({
        "campaign": "Field", "start_ppb": {"ocxo1": 10., "ocxo2": 11.},
        "end_ppb": {"ocxo1": 20., "ocxo2": 21.},
        "start_altitude_m": 5, "end_altitude_m": 2530,
        "temperature_monitor": {"start_c": 31.125, "target_c": 37., "delta_start_c": 1.5},
    })
    assert len(footer) == 3 and "START C" in footer[0] and "DELTA ALT" in footer[0]
    assert all("31.1250" in line and "+2525" in line for line in footer[1:])


def test_platform_header():
    system = {"network": {"ssid": "A very long mobile hotspot name"},
              "pi": {"cpu_temp_c": 45.1}, "gnss": {"altitude_m": 2530},
              "power": {"i2c-1": {"rail": {"label": "Battery", "volts": 13.3}}}}
    tree = ast.parse(source("zpnet/metrics/readout_blocks.py"))
    render = isolate(tree, ["_header_temperature", "_to_float", "_path_get", "status_header"], {
        "math": math, "_altitude_text": display.altitude_text,
        "_HEADER_PI": SimpleNamespace(get=lambda: system),
        "_HEADER_TEENSY": SimpleNamespace(get=lambda: {"cpu_temp_c": 51.7}),
    })["status_header"]
    for width in (40, 60, 77, 120, 180, None):
        header = render(width)
        lines = header.splitlines()
        assert len(lines) <= 2 and all(not width or len(line) <= width for line in lines)
        assert "ALT: 2,530 (8,301)" in header and "BAT: 13.30V" in header
        assert "PI: 45.1°C" in header and "TEENSY: 51.7°C" in header
        assert "NET:" in header
        assert not any(key in header for key in ("HEAT", "FAN", "TARGET", "BME PD"))


def test_photons_detail_lap_source():
    # Import the preview renderer without starting the Metrics PUBSUB listeners.
    with patch("threading.Thread.start"):
        from zpnet.metrics import photons_alpha as alpha_panel

    tree = ast.parse(source("zpnet/metrics/readout_blocks.py"))
    buckets = dict.fromkeys(("60_sec", "10_min", "60_min", "8_hour", "24_hour"), 5148.5)

    def cadence(second, high, adjustment, n=1, model=voltage.NOR_H_MODEL):
        # 220 ADC readings let us construct each integer mV mean exactly.
        total = 273 * high
        code, extra = divmod(total, 220)
        pd_out = {"sample_count": 220, "high_sum_counts": total,
                  "high_sum_squares_counts": (220 - extra) * code**2 + extra * (code + 1)**2,
                  "high1_mv": high, "low1_mv": 226}
        raw = {"n": n, "mean": 5100.0 if n else 0.0, "m2": 0, "stddev": 0, "stderr": 0}
        flight = dict(raw, mean=raw["mean"] + adjustment)
        witness = {"schema": "PHOTONS_VOLTAGE_NORMALIZATION_V1", "model_id": model,
                   "voltage_source": voltage.HIGH1_VOLTAGE_SOURCE, "application": voltage.voltage_application(model),
                   "high_mv": high, "adc_sample_count": 220, **voltage.FROZEN_QUADRATICS[model],
                   "raw_flight_ns": raw, "published_flight_ns": flight, "adjustment_ns": adjustment}
        return {"sequence": second, "photons": {
                            "stats": {"update_count": second, "reset_count": 1, "acquisition_id": 2},
                            "pd_out": pd_out, "voltage_normalization": witness,
                            "race": {"accounting": "TIMEPOP_CADENCE_V1", "flight_ns": flight, "missed_this_fragment": 0},
                            "projected_laps_this_fragment": n, "science": {"accepted": {"count_this_fragment": n},
                                                                           "excluded": {"count_this_fragment": 0}}},
                "laser_dac": {"state": "CONFIGURED", "commanded_dac_v": 1.649, "max_output_v": 1.85}}

    tail = [cadence(18, 390, 0, model=voltage.NOR11_MODEL)]
    constants = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
                 if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
                 and n.targets[0].id == "PHOTONS_ROLLING_ROWS"}
    ns = isolate(tree, ["NormalizationLine", "photons_detail_readout", "_photons_summary_header", "_photons_summary_line",
                        "_photons_lap_scatter_lines", "_photons_delta_mv", "_to_float", "_fmt",
                        "_campaign_cells", "_campaign_mean_lap", "_campaign_table_lines",
                        "_nor12_observe", "_photons_rolling_rows", "_photons_fragment_stats", "_json_object", "_to_int", "_path_get"], {
        "NOR11_MODEL": voltage.NOR11_MODEL, "NOR10_MODEL": voltage.NOR10_MODEL,
        **constants, "deque": deque, "alpha_panel": alpha_panel,
        "NOR12_SECONDS": voltage.NOR12_SECONDS,
        "advisory": advisory, "nor12_control": nor12_control, "_photons_race_health": _photons_race_health,
        "math": math, "HIGH1_VOLTAGE_SOURCE": voltage.HIGH1_VOLTAGE_SOURCE,
        "fragment_high1": voltage.fragment_high1, "voltage_adjustment": voltage.voltage_adjustment,
        "PPB_BUCKET_KEYS": tuple(buckets), "PHOTONS_MEAN_WIDTH": 14,
        "_get_system_snapshot": dict, "_gnss_status_line": lambda _: "",
        "_get_photons_rolling_payloads": lambda: tail,
        "_photons_summary": lambda _: {"seconds": 20, "buckets": buckets},
        "_PHOTONS_READ_MODEL": SimpleNamespace(get=lambda: (None, None, "NOMINAL")),
        "last_lantern": SimpleNamespace(get=lambda: None),
        "_PHOTONS_LIVE_TAP": SimpleNamespace(stale=lambda: False, age_s=lambda: 0.),
        "_PHOTONS_RTD": display.RtdDisplay(),
        "photons_model_label": display.photons_model_label,
        "_seconds_to_hms": str, "_altitude_text": display.altitude_text, "_window_label": display.window_label,
        # Isolate the LAP columns. photons_readiness_test renders the lamps.
        "_science_lamps": lambda lines, live, stale: None,
        "photons_temperature_block": lambda _: [],
    })
    visible = isolate(ast.parse(source("zpnet/metrics/core.py")), ["_photons_visible_lines"], {})["_photons_visible_lines"]
    assert display.photons_model_label(voltage.NOR9_1_MODEL) == "NOR9.1"
    archive = ns["photons_detail_readout"]()
    assert "NOR11 (RAW)" in archive[0]
    assert archive[-1].split()[:3] == ["18", "5,100.000000", "+0.000000"]
    tail.append(cadence(19, 370, -1.9714))
    for n, adjustment, expected in ((1, 1.9714, "5,101.971400"), (0, 0.0, "---")):
        live = cadence(20, 390, adjustment, n)
        live["lap_scatter"] = {"windows": {"1_sec": {"n": n, "sd_ps": None, "se_ps": None},
                                           "60_sec": {"n": 60, "sd_ps": 100.0, "se_ps": 12.909944}}}
        tail[2:] = [live]
        lines = ns["photons_detail_readout"]()
        assert "NORMALIZATION: NOR-H" in lines[0]
        header = lines.index(ns["_photons_summary_header"]())
        assert header == 2 and lines[1] == ""
        assert lines[header + 1].split()[:3] == ["20", expected, "5,148.500000"]
        assert lines[header + 2] == ""
        assert lines[header + 3].split()[:4] == ["LAP", "N", str(n), "60"]
        assert lines[header + 4].split()[:4] == ["SD", "PS", "---", "100.000"]
        assert lines[header + 5].split()[:4] == ["SE", "PS", "---", "12.910"]
        assert lines[-4] == ""
        assert re.split(r" {4,}", lines[-3]) == [
            "SEC", "LAP", "ADJ (ns)", "RAW LAP", "LOW5", "HIGH5", "MID mV", "HEALTH"]
        assert lines[-2].split()[:4] == ["19", "5,098.028600", "-1.971400", "5,100.000000"]
        assert lines[-2].endswith("NOMINAL")
        label = "NOMINAL" if n else "NO ACCEPTED LAPS"
        assert lines[-1][lines[-3].index("HEALTH"):] == label
        assert lines[-1].split() == ["20", expected, "+1.971400" if n else "---",
                                     "5,100.000000" if n else "---", *(["---"] * 3), *label.split()]
        assert lines[header + 1][9:23] == lines[-1][9:23]
        assert visible(lines, len(lines) - 1)[-2:] == [lines[-3], lines[-1]]
        assert visible(lines + ["", "CAMP", "Trial"], len(lines) - 1)[-2:] == [lines[-3], lines[-1]]
        assert all("1-SEC RAW LAP" not in line for line in lines)

    health = ns["_photons_race_health"]
    stats = dict(n=95, missed=0, excluded=0, spurious=None)
    assert health(dict(stats, missed=4), {"missed_count_total": 500}) == "NOMINAL"
    assert health(dict(stats, missed=5), {}) == "MISSED RETURNS"
    assert health(dict(stats, excluded=5), {}) == "LAPS EXCLUDED"
    assert health(dict(stats, spurious=5), {}) == "SPURIOUS EDGES"
    assert health(stats, {"invalid_endpoint_this_fragment": 1}) == "INVALID ENDPOINT"
    assert health(stats, {"enqueue_failure_this_fragment": 1}) == "QUEUE LOSS"

    # Receiving thermal telemetry must not push the LAP summary down.
    live["rtd"] = {"status": "RTD_FAULT"}
    live["temperature_monitor"] = {"current_c": 29.4, "target_c": 29.5, "tolerance_c": .01,
                                   "error_c": -.1, "status": "LOW"}
    live["campaign"] = {"campaign": "Trial", "public_count": 20, "temperature_monitor": {"target_c": 29.5}}
    for stale, label in ((False, "LIVE"), (True, "LAST")):
        ns["_PHOTONS_LIVE_TAP"].stale = lambda: stale
        lines = ns["photons_detail_readout"]()
        assert lines[0].startswith("CAMPAIGN: Trial ")
        assert lines[1:3] == ["", ns["_photons_summary_header"]()]
        assert ("60-SEC" if not stale else "LAST LAP") in lines[-2]
        assert f"{label} ALT" in lines[-2] and "DELTA ALT" in lines[-2] and "START C" not in lines[-2]
        assert all("DELTA C" not in line and "TARGET ERROR" not in line and "CAMP TEMP" not in line for line in lines)

    del live["lap_scatter"]
    scatter = ns["_photons_lap_scatter_lines"](live)
    assert all(line.split()[2:] == ["---"] * 6 for line in scatter)

    # H10T's longer voltage history and applied BME correction stay in
    # the published summary alongside the five-second voltage readings.
    ns["_PHOTONS_LIVE_TAP"].stale = lambda: False
    tail.clear()
    for second in range(100, 105):
        history = [350] * (second - 99) + [360] * (109 - second)
        high10 = sum(history) / 10
        adjustment = sum(voltage.h10t_terms(high10, 31))
        frame = cadence(second, 350, adjustment, model=voltage.H10T_MODEL)
        w = frame["photons"]["voltage_normalization"]
        w.update(high10_seconds=10, high10_mv=high10, pd_cut_ms=4000, temperature_status="OK",
                 temperature_source=voltage.H10T_SOURCE, temperature_c=31, temperature_age_ms=1300,
                 temperature_sequence=second - 1)
        w.update({f"high1_lag{i}_mv": mv for i, mv in enumerate(history[1:], 1)})
        tail.append(frame)
    lines = ns["photons_detail_readout"]()
    assert "NORMALIZATION: NOR-H10T" in lines[0]
    assert lines[3].split()[1] == f"{5100+adjustment:,.6f}"
    assert lines[-1].split()[1] == lines[3].split()[1]
    assert lines[-1].split()[3:6] == ["5,100.000000", "226.000", "350.000"]

    # Five paired seconds, including enough predecessors for all 20 visible rows.
    tail[:] = [cadence(i, 308 + i % 5, 0, model=voltage.NOR11_MODEL) for i in range(25)]
    for i, frame in enumerate(tail):
        frame["photons"]["pd_out"]["low1_mv"] = 224 + i % 5
    original = copy.deepcopy(tail)
    lines = ns["photons_detail_readout"]()
    assert lines == ns["photons_detail_readout"]() and tail == original
    assert lines[-21].split()[0] == "SEC" and lines[-20].split()[0] == "5"
    for line in lines[-20:]:
        assert len(re.split(r" {4,}", line)) == 8
        assert line.index("NOMINAL") == lines[-21].index("HEALTH")
        assert line.split()[4:] == ["226.000", "310.000", "268.000", "NOMINAL"]
    rows = ns["_photons_rolling_rows"]
    assert "midpoint" not in rows(tail[:4])[-1]
    assert "midpoint" not in rows(tail[:4] + tail[5:6])[-1]
    frames = copy.deepcopy(tail[:5])
    frames[-1]["photons"]["stats"]["reset_count"] += 1
    assert "midpoint" not in rows(frames)[-1]
    frames[-1]["photons"]["stats"]["reset_count"] -= 1
    del frames[-1]["photons"]["pd_out"]["low1_mv"]
    assert "midpoint" not in rows(frames + tail[5:7])[-1]
    for frame in tail[5:]:
        frame["laser_dac"]["commanded_dac_v"] = 1.8
    # Skip the change itself and require five fresh pairs at the new drive.
    assert [r.get("midpoint") for r in rows(tail[:11])[-6:]] == [None] * 5 + [268.]
    tail[6]["laser_dac"]["commanded_dac_v"] = 1.7
    assert [r.get("midpoint") for r in rows(tail[:8])[-3:]] == [None] * 3
    for frame in tail[-6:]:
        frame["laser_dac"]["commanded_dac_v"] = 1.84
    assert rows(tail)[-1]["midpoint"] == 268.
    for frame in tail[-5:]:
        frame["photons"]["pd_out"]["low1_mv"] = 234
    assert rows(tail)[-1]["midpoint"] == 272.
    for frame in tail[-5:]:
        frame["photons"]["pd_out"]["low1_mv"] = 270
    assert rows(tail)[-1]["midpoint"] == 290.
    tail[-1]["laser_dac"]["state"] = "FAULT"
    assert "low5" not in rows(tail)[-1]

    # The producer had a complete paired window before Metrics joined.
    live = cadence(25, 355, 0, model=voltage.NOR11_MODEL)
    servo = live["nor12"] = dict(
        schema="PI_PHOTONS_NOR12_V1", enabled=True, status="TRACKING", reason="",
        samples=5, sequence=25, low5_mv=210, high5_mv=350, midpoint_mv=280,
        error_mv=-10, target_high5_mv=330, delta_v=-0.020, next_dac_v=1.629)
    tail.append(live)
    original = copy.deepcopy(tail)
    lines = ns["photons_detail_readout"]()
    assert tail == original
    assert "NORMALIZATION: NOR12 (RAW)" in lines[0] and lines[0].endswith("NOMINAL")
    assert lines[3].split()[1] == "5,100.000000"
    assert lines[-3] == "" and "MID mV" in lines[-2] and "DAC" not in lines[-2]
    assert lines[-1].split() == ["25", "5,100.000000", "+0.000000", "5,100.000000", "210.000", "350.000",
                                 "280.000", "NOMINAL"]
    assert lines[-1].index("NOMINAL") == lines[-2].index("HEALTH")
    for status in ("LOCKED", "SETTLING", "LIMIT LOW", "LIMIT HIGH", "TRACKING"):
        servo.update(status=status)
        assert advisory(live) == ("green", "NOMINAL")
        assert ns["photons_detail_readout"]()[0].endswith("NOMINAL")
        assert servo["status"] == status
    ns["_PHOTONS_LIVE_TAP"].stale = lambda: True
    assert ns["photons_detail_readout"]()[0].endswith("STALE")
    ns["_PHOTONS_LIVE_TAP"].stale = lambda: False
    servo.update(status="WARMUP", samples=1, low5_mv=None, high5_mv=None, midpoint_mv=None,
                 error_mv=None, target_high5_mv=None, delta_v=0, next_dac_v=1.649)
    assert advisory(live) == ("green", "NOMINAL")
    assert ns["photons_detail_readout"]()[-1].split()[4:7] == ["---"] * 3
    servo.update(status="HOLD", reason="LOW HEADROOM")
    assert advisory(live) == ("green", "NOMINAL")
    for reason in ("NO PAIR", "NO CROSS", "STALE", "DAC CHANGED", "MISSED RETURNS"):
        servo.update(reason=reason)
        assert advisory(live) == ("amber", f"HOLD: {reason}")
    servo.update(status="PAUSED", enabled=False, reason="MANUAL", delta_v=None, next_dac_v=None)
    lines = ns["photons_detail_readout"]()
    assert lines[0].endswith("MANUAL") and "DAC" not in lines[-2]
    servo.update(status="FAULT", enabled=False, reason="DAC", delta_v=None, next_dac_v=None)
    assert advisory(live) == ("red", "FAULT: DAC")
    assert ns["photons_detail_readout"]()[-1].split()[4:7] == ["---"] * 3
    tail.append(cadence(26, 355, 0, model=voltage.NOR11_MODEL))
    lines = ns["photons_detail_readout"]()
    assert "NORMALIZATION: NOR11 (RAW)" in lines[0] and lines[-3] == ""
    assert "DAC" not in lines[-2] and lines[-1].split()[4:7] == ["---"] * 3

    # The new Pi publication starts a fresh table, retaining the RAW witness
    # while the masthead and DELTA use published means.
    isolate(tree, ["_photons_producer_lap_buckets", "_photons_summary"], ns)
    frame = cadence(26, 317, 0, model=voltage.NOR11_MODEL)
    frame["photons"]["stats"].update(lap_semantics="MEAN_LAP_NS_V1",
        lap_buckets={"60_sec": {"sample_count": 60, "mean_lap_ns": 5100.0}})
    frame["nor12"] = dict(servo, status="LIMIT LOW", enabled=True, reason="", sequence=26,
                          samples=5, low5_mv=226, high5_mv=317, midpoint_mv=271.5,
                          error_mv=-1.5, target_high5_mv=314, delta_v=0, next_dac_v=1.05)
    frame["laser_dac"]["commanded_dac_v"] = 1.05
    frame["nor12r"] = dict(schema="PI_PHOTONS_NOR12R_V1", raw_ns=5100.0,
                           adjustment_ns=1.5, lap_ns=5101.5, weight=1.0,
                           lap_buckets={k: {"sample_count": 60, "mean_lap_ns": 5101.25} for k in buckets})
    frame["nor12r"]["lap_buckets"]["60_min"]["mean_lap_ns"] = 5101.75
    frame["campaign"] = dict(campaign="Trial", public_count=26, start_lap_ns=5101.0,
                             lap_bookend_window="60_min", mean_lap_ns=5101.125)
    tail[:] = [live, frame]
    lines = ns["photons_detail_readout"]()
    assert "NORMALIZATION: NOR12R" in lines[0] and lines[0].endswith("NOMINAL")
    assert lines[3].split() == ["26", "5,101.500000", "5,101.250000", "5,101.250000",
                               "5,101.750000", "5,101.250000", "5,101.250000"]
    assert re.split(r" {4,}", lines[-5])[:4] == ["SEC", "LAP", "ADJ (ns)", "RAW LAP"]
    assert lines[-4].split() == ["26", "5,101.500000", "+1.500000", "5,100.000000", "226.000",
                                 "317.000", "271.500", "NOMINAL"]
    assert lines[-4][9:23] == lines[3][9:23] and lines[-4].index("NOMINAL") == lines[-5].index("HEALTH")
    assert "1-HOUR" in lines[-2] and lines[-1].split()[3:5] == ["5,101.750000", "+0.750000"]
    assert "5,101.125000" in lines[-1]
    frame["campaign"].update(final=True, end_lap_ns=5100.75)
    lines = ns["photons_detail_readout"]()
    assert "END LAP 1-HOUR" in lines[-2] and lines[-1].split()[3:5] == ["5,100.750000", "-0.250000"]
    frame["nor12r"].update(weight=0.0, adjustment_ns=0.0, lap_ns=5100.0)
    frame["nor12"].update(status="FIXED", reason="NOR13")
    lines = ns["photons_detail_readout"]()
    assert lines[0].endswith("FIXED") and lines[-4].split()[1] == "5,100.000000"
    assert lines[-4].split()[3:7] == ["5,100.000000", "226.000", "317.000", "271.500"]
    # A new schema starts a fresh tail. B retains its published correction.
    fixed = copy.deepcopy(frame)
    fixed["nor12"].update(reason="LOW HEADROOM", low5_mv=241., high5_mv=381., midpoint_mv=311.)
    adj = 39.89854 * 41 / 140
    fixed["nor12r"] = dict(schema="PI_PHOTONS_NOR13B_V1", model="NOR13-B", raw_ns=5100.,
                           adjustment_ns=adj, lap_ns=5100+adj, lap_buckets={})
    tail.append(fixed)
    lines = ns["photons_detail_readout"]()
    assert "NORMALIZATION: NOR13-B" in lines[0] and lines[0].endswith("NOMINAL")
    assert lines[-6] == "" and "B ADJ (ns)" in lines[-5]
    assert lines[-4].split()[1:4] == [f"{5100+adj:,.6f}", f"{adj:+.6f}", "5,100.000000"]
    assert lines[-4].split()[4:7] == ["241.000", "381.000", "311.000"]
    assert lines[3].split()[1:3] == [f"{5100+adj:,.6f}", "---"]
    raw = copy.deepcopy(fixed)
    raw["nor12r"].update(schema="PI_PHOTONS_RAW_V1", model="RAW", adjustment_ns=0., lap_ns=5100.)
    raw["nor12"].update(status="WARMUP", reason="", low5_mv=None, high5_mv=None, midpoint_mv=None)
    raw["photons"]["pd_out"] = {"sample_count": 0, "low1_mv": 241.}
    raw["photons"]["voltage_normalization"].update(adc_sample_count=0, high_mv=None)
    tail.append(raw)
    lines = ns["photons_detail_readout"]()
    assert "NORMALIZATION: RAW" in lines[0] and lines[0].endswith("RAW")
    assert lines[-6] == "" and "B ADJ" not in lines[-5]
    assert lines[3].split()[1] == "5,100.000000"
    assert lines[-5].split() == [
        "SEC", "RAW", "LAP", "RISE", "FALL", "MID", "NOR14-ALPHA", "wF", "PAIRS/IN", "PREVIEW", "HEALTH"]
    assert lines[-4].split() == ["26", "5,100.000000", *(["---"] * 6), "ABSENT", "NOMINAL"]
    tail.pop()
    tail.pop()
    frame["nor12"].update(status="PAUSED", enabled=False, reason="MANUAL")
    lines = ns["photons_detail_readout"]()
    assert lines[0].endswith("MANUAL") and lines[-4].split()[2:4] == ["+0.000000", "5,100.000000"]


def test_photons_temperature_windows():
    tree = ast.parse(source("zpnet/metrics/readout_blocks.py"))
    ns = isolate(tree, ["photons_temperature_block", "_photons_delta_mv", "_to_float", "_path_get", "_photons_summary_header"], {
        "math": math, "PHOTONS_MEAN_WIDTH": 14,
        "_altitude_text": lambda value: "---",
    })
    probes = ("pi", "pd", "out", "rtd")
    windows = {
        span: {probe: {"mean_c": 10 * index + lane, "n": 1, "complete": False}
               for lane, probe in enumerate(probes)}
        for index, span in enumerate(("600", "3600", "28800", "86400", "60"))
    }
    windows["3600"]["out"] = {"mean_c": None, "n": 0, "complete": False}
    snapshot = {"temperature_stats": {"windows": windows},
                "environment": {"pi": {"status": "OK", "temperature_c": -2.5},
                                "out": {"status": "OK", "temperature_c": 8}},
                "rtd": {"status": "OK", "temperature_c": 34}}
    render = ns["photons_temperature_block"]
    rows = render(snapshot)
    assert rows[0].split() == ["TEMP", "1-SEC", "60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR"]
    lap_header = ns["_photons_summary_header"]()
    for label in ("1-SEC", "60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR"):
        assert rows[0].index(label) == lap_header.index(label)
    assert [row[8:].split() for row in rows[1:5]] == [
        ["-2.5000", "40.0000", "0.0000", "10.0000", "20.0000", "30.0000"],
        ["---", "41.0000", "1.0000", "11.0000", "21.0000", "31.0000"],
        ["8.0000", "42.0000", "2.0000", "---", "22.0000", "32.0000"],
        ["34.0000", "43.0000", "3.0000", "13.0000", "23.0000", "33.0000"],
    ]
    # Current cells come only from the current fragment, never stale means.
    for index, span in enumerate(("60", "600", "3600", "28800", "86400")):
        windows[span]["high1"] = {"mean_mv": 450 + index}
        windows[span]["low1"] = {"mean_mv": 210 + index}
        windows[span]["q"] = {"mean_q": .380 + index / 1000}
        for offset, key in enumerate(("pi", "pd", "out")):
            windows[span]["pressure_" + key] = {"mean_hpa": 1000 + offset + index / 10}
    assert render(snapshot)[7].split()[:3] == ["HIGH1", "---", "450.000"]
    assert render(snapshot)[8].split()[:3] == ["LOW1", "---", "210.000"]
    snapshot["photons"] = {"pd_out": {"high1_mv": 340.25, "low1_mv": 204.0}}
    snapshot["temperature_stats"]["observed"] = {"q": .37782}
    snapshot["environment"]["pi"]["pressure_hpa"] = 1001.25
    snapshot["environment"]["pd"] = {"status": "STALE", "pressure_hpa": 999}
    snapshot["environment"]["out"]["pressure_hpa"] = 1003
    rows = render(snapshot)
    assert rows[6] == "mV / Q  " + lap_header[8:]
    assert rows[11] == "BARO hPa" + lap_header[8:]
    assert rows[7].split() == ["HIGH1", "340.250", "450.000", "451.000", "452.000", "453.000", "454.000"]
    assert rows[8].split() == ["LOW1", "204.000", "210.000", "211.000", "212.000", "213.000", "214.000"]
    assert rows[9].split() == ["Q", "0.377820", "0.380000", "0.381000", "0.382000", "0.383000", "0.384000"]
    for offset, (label, live) in enumerate((("BME PI", "1001.250000"), ("BME PD", "---"), ("BME OUT", "1003.000000"))):
        line = rows[12 + offset]
        assert line[:8].rstrip() == label
        assert line[8:].split() == [live, *(f"{1000+offset+i/10:.6f}" for i in range(5))]
        assert len(line) == len(rows[7]) == len(lap_header)
    assert not any(term in " ".join(rows) for term in ("SENSOR", "RH(%)", "BARO_ALT", "DELTA"))
    # A small movement in a long mean must survive display rounding.
    windows["86400"]["pressure_pi"]["mean_hpa"] = 1000.400003
    assert render(snapshot)[12].split()[-1] == "1000.400003"
    clocks = render(snapshot, clocks=True)
    assert clocks[6].split() == ["mV", "HIGH1", "LOW1", "DELTA"]
    assert clocks[7].split() == ["1-SEC", "340.250", "204.000", "136.250"]
    assert clocks[9].split() == ["SENSOR", "RH(%)", "BARO(HPA)", "BARO_ALT"]
    assert rows[4] == clocks[4] and rows[4].startswith("MAX31865")
    snapshot["rtd"] = {"status": "STALE"}
    for is_clocks in (False, True):
        assert render(snapshot, clocks=is_clocks)[4].split()[:3] == ["MAX31865", "---", "43.0000"]
    snapshot["rtd"] = {"status": "RETIRED"}
    assert render(snapshot)[5].startswith("mV")
    del windows["60"]
    assert render(snapshot)[1][8:].split() == ["-2.5000", "---", "0.0000", "10.0000", "20.0000", "30.0000"]
    del snapshot["temperature_stats"]
    assert render(snapshot)[6].split() == ["HIGH1", "340.250", *(["---"] * 5)]
    assert render(snapshot)[7].split() == ["LOW1", "204.000", *(["---"] * 5)]
    assert render(snapshot)[8].split() == ["Q", *(["---"] * 6)]
    assert render(snapshot)[11].split() == ["BME", "PI", "1001.250000", *(["---"] * 5)]
    assert render(snapshot)[1][8:].split() == ["-2.5000", "---", "---", "---", "---", "---"]


def test_photons_campaign_metrics_decoder():
    """Exercise the actual producer decoder feeding live and campaign tables.

    The firmware publishes both populations, but a consumer with only 60_sec
    in PPB_BUCKET_KEYS silently discards 10_min and then the campaign table
    throws KeyError('10_min'). Verify the full read/display path instead of
    supplying synthetic summaries with both keys already populated.
    """
    metrics = source("zpnet/metrics/readout_blocks.py")
    tree = ast.parse(metrics)
    keys_assignment = next(
        node for node in tree.body if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "PPB_BUCKET_KEYS"
                for target in node.targets)
    )
    keys = ast.literal_eval(keys_assignment.value)
    assert keys == ("60_sec", "10_min", "60_min", "8_hour", "24_hour")

    live = {
        "sequence": 101,
        "photons": {"stats": {
            "update_count": 101,
            "lap_semantics": "MEAN_LAP_NS_V1",
            "lap_buckets": {
                "60_sec": {"sample_count": 4500, "mean_lap_ns": 5155.123456},
                "10_min": {"sample_count": 45000, "mean_lap_ns": 5147.456789},
                "60_min": {"sample_count": 270000, "mean_lap_ns": 5148.1},
                "8_hour": {"sample_count": 2160000, "mean_lap_ns": 5148.876543},
                "24_hour": {"sample_count": 6480000, "mean_lap_ns": 5149.2},
            },
        }},
        "campaign": {
            "campaign": "Drive", "campaign_id": 76,
            "start_lap_ns": 5147.4, "start_altitude_m": 5.2,
            "lap_bookend_window": "60_sec", "public_count": 12, "mean_lap_ns": 5150.2,
        },
        "gnss": {"altitude_m": 5.4},
    }
    rows = [
        {"id": 76, "campaign": "Drive", "active": True,
         "lap_bookend_window": "60_sec", "interrupted_at": None,
         "start_lap_ns": 5147.4, "start_altitude_m": 5.2,
         "end_lap_ns": 5151.0, "end_altitude_m": 5.3,
         "mean_lap_ns": 5150.1,
         "last_sequence": 100, "seconds": 11},
        {"id": 72, "campaign": "Previous60", "active": False,
         "lap_bookend_window": "60_sec", "interrupted_at": None,
         "start_lap_ns": 5146.5, "start_altitude_m": 5.0,
         "end_lap_ns": 5147.9, "end_altitude_m": 5.3,
         "mean_lap_ns": 5147.0, "last_sequence": 99, "seconds": 61},
    ]

    tail = [live]

    class ReadModel:
        def get(self, *, campaigns=False, campaign_key=None):
            assert campaigns
            return rows, None, None

    def fmt(value, spec, width):
        return "---".rjust(width) if value is None else format(value, spec)

    namespace = {
        "math": math,
        "PPB_BUCKET_KEYS": keys,
        "PHOTONS_MEAN_WIDTH": 14,
        "_json_object": lambda value: value or {},
        "_to_int": lambda value: int(value) if value is not None else None,
        "_to_float": lambda value: float(value) if value is not None else None,
        "_PHOTONS_READ_MODEL": ReadModel(),
        "_get_photons_rolling_payloads": lambda: tail,
        "_campaign_cell": lambda name, active, width: name.ljust(width),
        "_altitude_text": lambda value, signed=False: "---" if value is None else f"{value:.1f}",
        "_fmt": fmt,
    }
    namespace["_window_label"] = isolate(ast.parse(source("zpnet/shared/display_format.py")),
                                         ["window_label"], {})["window_label"]
    isolate(tree, ["_photons_producer_lap_buckets", "_photons_summary",
                   "_photons_summary_line", "photons_campaigns_readout", "_campaign_mean_lap",
                   "_campaign_cells", "_campaign_table_lines"], namespace)

    decoded = namespace["_photons_producer_lap_buckets"](live)
    assert decoded == {"60_sec": 5155.123456, "10_min": 5147.456789,
                       "60_min": 5148.1, "8_hour": 5148.876543, "24_hour": 5149.2}
    summary = namespace["_photons_summary"](live)
    assert namespace["_photons_summary_line"](summary, 5149.0).split() == [
        "12", "5,149.000000", "5,155.123456", "5,147.456789", "5,148.100000", "5,148.876543", "5,149.200000"]

    # Historic 60-SEC-only instrument images have no 10-MIN testimony. Keep
    # the missing window empty rather than inventing or copying measurements.
    historical = {"photons": {"stats": {
        "lap_semantics": "MEAN_LAP_NS_V1",
        "lap_buckets": {
            "60_sec": {"sample_count": 600, "mean_lap_ns": 5147.9},
        },
    }}}
    assert namespace["_photons_producer_lap_buckets"](
        historical, historical=True) == {
            "60_sec": 5147.9, "10_min": None, "60_min": None, "8_hour": None, "24_hour": None}

    def listed_rows():
        lines = namespace["photons_campaigns_readout"]()
        assert lines[1].split()[-2:] == ["CAMP", "LAP"]
        return [line.split() for line in lines if line.startswith(("Drive", "Previous60"))]

    active, closed = listed_rows()
    assert active == ["Drive", "12", "60-SEC", "5,147.400000", "5.2", "5,155.123456", "5.4",
                      "+7.723456", "0.2", "5,150.200000"], active
    assert closed == ["Previous60", "61", "60-SEC", "5,146.500000", "5.0", "5,147.900000",
                      "5.3", "+1.400000", "0.3", "5,147.000000"], closed
    live["nor12r"] = {"lap_buckets": {"60_sec": {"sample_count": 4500, "mean_lap_ns": 5155.25}}}
    assert listed_rows()[0][5:8] == ["5,155.250000", "5.4", "+7.850000"]
    assert namespace["_photons_summary"](live)["buckets"]["10_min"] is None
    for record in (rows[0], live["campaign"]):
        record["lap_bookend_window"] = "10_min"
    assert listed_rows()[0][5:8] == ["---", "5.4", "---"]
    live["nor12r"]["lap_buckets"]["10_min"] = {"sample_count": 600, "mean_lap_ns": 5147.75}
    assert listed_rows()[0][2:8] == ["10-MIN", "5,147.400000", "5.2", "5,147.750000", "5.4", "+0.350000"]
    for record in (rows[0], live["campaign"]):
        record["lap_bookend_window"] = "60_min"
    assert listed_rows()[0][5:8] == ["---", "5.4", "---"]
    live["nor12r"]["lap_buckets"]["60_min"] = {"sample_count": 8000, "mean_lap_ns": 5148.25}
    assert listed_rows()[0][2:8] == ["1-HOUR", "5,147.400000", "5.2", "5,148.250000", "5.4", "+0.850000"]
    live["campaign"].update(final=True, end_lap_ns=5147.15)
    assert listed_rows()[0][5:8] == ["5,147.150000", "5.4", "-0.250000"]
    del live["campaign"]["final"], live["campaign"]["end_lap_ns"]
    del live["nor12r"]
    assert listed_rows()[0][5:8] == ["5,148.100000", "5.4", "+0.700000"]
    for record in (rows[0], live["campaign"]):
        record["lap_bookend_window"] = "60_sec"

    expected_durable = ["Drive", "11", "60-SEC", "5,147.400000", "5.2", "5,151.000000",
                        "5.3", "+3.600000", "0.1", "5,150.100000"]
    live["campaign"]["public_count"] = 10
    assert listed_rows() == [expected_durable, closed]
    live["campaign"]["public_count"] = 12
    live["campaign"]["campaign_id"] = 77
    assert listed_rows() == [expected_durable, closed]

    # The private firmware sequence may restart during the campaign. The
    # campaign public count still orders observations inside this identity.
    live["sequence"] = 2
    live["campaign"].update(campaign_id=76, final=True, end_lap_ns=5155.123456, end_altitude_m=5.4)
    assert listed_rows()[0] == active
    tail.append({"sequence": 3})
    assert listed_rows()[0] == active
    rows[0].update(active=False, stop_pending=True, end_lap_ns=None, end_altitude_m=None)
    assert listed_rows()[0] == active

    rows[0].update(stop_pending=False, end_lap_ns=5148.5, end_altitude_m=7.2, seconds=13)
    stopped = listed_rows()[0]
    assert stopped == ["Drive", "13", "60-SEC", "5,147.400000", "5.2", "5,148.500000",
                       "7.2", "+1.100000", "2.0", "5,150.100000"], stopped

    # A stopped campaign keeps its own window and final LAP.
    rows[0]["lap_bookend_window"] = "10_min"
    assert listed_rows()[0][2:8] == ["10-MIN", "5,147.400000", "5.2", "5,148.500000", "7.2", "+1.100000"]
    assert listed_rows()[1] == closed


def main(argv):
    if argv[1:] == ["--nor12"]:
        test_photons_bookends()
        test_stats()
        test_metrics_html()
        test_photons_detail_lap_source()
        test_photons_temperature_windows()
        test_photons_campaign_metrics_decoder()
        print("PHOTONS: 10-MIN bookends, RAW, NOR12R, NOR13-B and NOR14-alpha Metrics/Stats PASS")
        return 0
    assert len(argv) == 1, "usage: zt ten_min_population_symmetry_test [--nor12]"
    test_photons_bookends()
    test_stats()
    test_metrics_html()
    test_platform_header()
    test_photons_detail_lap_source()
    test_photons_temperature_windows()
    test_photons_campaign_metrics_decoder()
    print("FIELD READOUTS: live mastheads, campaign boundaries and means, historical windows PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
