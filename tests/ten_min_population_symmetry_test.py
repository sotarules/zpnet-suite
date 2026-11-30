"""Regression checks for the 10-MIN comparison convention.

Run with: zt ten_min_population_symmetry_test
Only reads local source files; no database writes, network RPCs or hardware I/O.
Prints one concise result directly to STDOUT.
"""
from __future__ import annotations

import ast
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def source(name):
    return (ROOT / name).read_text()


def function(tree, name):
    return next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == name)


def isolate(tree, names, namespace):
    nodes = [function(tree, name) for name in names]
    future = ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0)
    module = ast.fix_missing_locations(ast.Module(body=[future, *nodes], type_ignores=[]))
    exec(compile(module, "<ten-minute-test>", "exec"), namespace)
    return namespace


def test_photons_bookends():
    tree = ast.parse(source("zpnet/processes/photons/core.py"))
    ns = isolate(tree, ["_lap_value_from_endpoints", "_lap_bookend", "_missed_start_lap",
                        "_campaign_public_decoration"], {
        "PHOTONS_RECOVERY_60_SEC_SECONDS": 60,
        "PHOTONS_RECOVERY_10_MIN_SECONDS": 600,
        "LANTERN_CAMPAIGN_SCHEMA": "LANTERN_CAMPAIGN_V1",
        "CAMPAIGN_TYPE_LANTERN": "LANTERN",
    })
    row = {"photons": {"stats": {"lap_buckets": {
        "60_sec": {"mean_lap_ns": 5147.4},
        "10_min": {"mean_lap_ns": 5147.6},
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
    decoration = ns["_campaign_public_decoration"]({
        "campaign": "Sample", "campaign_id": 1, "started_at": "UTC",
        "lap_bookend_window": "10_min"})
    assert decoration["lap_bookend_window"] == "10_min"
    assert ns["_campaign_public_decoration"]({
        "campaign": "Historic", "campaign_id": 2, "started_at": "UTC"
    })["lap_bookend_window"] == "60_sec"
    code = source("zpnet/processes/photons/core.py")
    for required in ('"lap_bookend_window": LANTERN_LAP_BOOKEND_WINDOW',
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
                 "start_altitude_m": 5, "end_altitude_m": 7}
    last_lantern = {"campaign": "Previous", "start_lap_ns": 5100.0, "end_lap_ns": 5110.0,
                    "lap_bookend_window": "60_sec", "start_altitude_m": 9, "end_altitude_m": -1}
    display = {}
    exec(compile(source("zpnet/shared/display_format.py"), "<display-format>", "exec"), display)
    ns = isolate(tree, ["field", "number", "temperature", "fresh", "difference", "ocxo_window_snapshot",
                        "campaign_alt_delta", "tempest_snapshot", "lantern_snapshot", "snapshot"], {
        "math": math, "FEED_MAX_AGE_S": 4.0, "altitude_text": display["altitude_text"],
        "last_lantern": Last(last_lantern), "last_tempest": Last(peninsula),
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
                    "pd_out": {"sample_count": 800, "high1_mv": 440.0}},
        "measurement": {"raw_flight_ns": {"n": 800, "mean": 5149.125}},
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
    assert drive["lap"] == "5,147.500000" and drive["lantern"]["delta"] == "+0.400000"
    assert drive["lap_raw_1s"] == "5,149.125000" and drive["lap_60s"] == "5,110.000000"
    assert drive["lantern"]["active"] and drive["lantern"]["name"] == "Ascent"
    assert not drive["tempest"]["active"] and drive["tempest"]["name"] == "Peninsula"
    assert drive["tempest"]["n"] == "9,000"
    assert drive["lantern"]["delta_alt"] == "+2,500 (+8,202)"
    assert drive["tempest"]["delta_alt"] == "+2 (+7)"
    expected_ppb = {"60_sec": {"ocxo1": "+0.000000", "ocxo2": "-15.250000"},
                    "10_min": {"ocxo1": "+0.171235", "ocxo2": "-0.456789"},
                    "60_min": {"ocxo1": "+0.125000", "ocxo2": None}}
    assert drive["ocxo_ppb"] == expected_ppb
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
    assert initial["ocxo1"]["ppb"] is None and initial["ocxo1"]["delta_ppb"] is None

    campaign["ratio"] = {"n": 86400, "ocxo1_ppb": 1.251157407, "ocxo2_ppb": -2.001157407}
    summit = ns["snapshot"](cache)["tempest"]
    assert summit["n"] == "86,400" and summit["delta_alt"] == "+1 (+3)"
    assert summit["ocxo1"] == {"ppb": "+1.251157", "delta_ppb": "+0.001157"}
    assert summit["ocxo2"] == {"ppb": "-2.001157", "delta_ppb": "-0.001157"}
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
                        "_campaign_bookend_values", "_ratio_bookends"], {
        "PPB_BUCKET_KEYS": ("60_sec", "10_min", "60_min", "8_hour", "24_hour"),
        "PHOTONS_MEAN_WIDTH": 14,
        "_altitude_text": lambda value, signed=False: format(value, "+d" if signed else "d"),
    })
    assert ns["_photons_summary_header"]().split() == [
        "SEC", "60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR"]
    line = ns["_photons_summary_line"]({"seconds": 20, "buckets": {
        "60_sec": 5148.1, "10_min": 5147.7, "60_min": None, "8_hour": None, "24_hour": 5149.2}})
    assert line.split() == ["20", "5,148.100000", "5,147.700000", "---", "---", "5,149.200000"]
    assert "LAP WIN" in metrics
    campaign = {"start_ratio_ppb": {"ocxo1": 1.25}, "ratio": {"ocxo1_ppb": 1.251157407},
                "start_ppb": {"ocxo1": 10.0}, "latest_ppb": {"ocxo1": 20.0}}
    assert ns["_ratio_bookends"](campaign, "ocxo1", 2530, 2531) == (
        "+1.250000", "2530", "+1.251157", "2531", "+0.001157", "+1")
    html = source("zpnet/stats/index.html")
    assert "PHOTON LAP · 1-SEC RAW" in html
    for name in ("system_time", "altitude", "max31865", "bme_pd", "bme_out", "drv200_v",
                 "lap_raw_1s", "lap_60s", "lap", "lantern_delta_alt", "tempest_delta_alt"):
        assert f'id="{name}"' in html
    for lane in ("ocxo1", "ocxo2"):
        for reading in ("ppb", "delta_ppb", "60_sec", "10_min", "60_min"):
            assert f'id="{lane}_{reading}"' in html
    assert '<th scope="col">N</th>' not in html




def test_photons_temperature_windows():
    tree = ast.parse(source("zpnet/metrics/readout_blocks.py"))
    ns = isolate(tree, ["photons_temperature_block", "_to_float", "_path_get"], {
        "math": math, "PHOTONS_MEAN_WIDTH": 14, "RtdTemperatureWarning": str,
        "_altitude_text": lambda value: "---",
    })
    probes = ("pi", "pd", "out", "rtd")
    windows = {
        span: {probe: {"mean_c": 10 * index + lane, "n": 1, "complete": False}
               for lane, probe in enumerate(probes)}
        for index, span in enumerate(("600", "3600", "28800", "86400"))
    }
    windows["3600"]["out"] = {"mean_c": None, "n": 0, "complete": False}
    snapshot = {"temperature_stats": {"windows": windows},
                "environment": {"pi": {"status": "OK", "temperature_c": -2.5},
                                "out": {"status": "OK", "temperature_c": 8}},
                "rtd": {"status": "OK", "temperature_c": 34}}
    render = ns["photons_temperature_block"]
    rows = render(snapshot)
    assert rows[0].split() == ["TEMP", "NOW", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR"]
    assert [row[8:].split() for row in rows[1:5]] == [
        ["-2.5000", "0.0000", "10.0000", "20.0000", "30.0000"],
        ["---", "1.0000", "11.0000", "21.0000", "31.0000"],
        ["8.0000", "2.0000", "---", "22.0000", "32.0000"],
        ["34.0000", "3.0000", "13.0000", "23.0000", "33.0000"],
    ]
    del snapshot["temperature_stats"]
    assert render(snapshot)[1][8:].split() == ["-2.5000", "---", "---", "---", "---"]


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
            "campaign": "Bookend10", "campaign_id": 76,
            "start_lap_ns": 5147.4, "start_altitude_m": 5.2,
            "lap_bookend_window": "10_min", "public_count": 12,
        },
        "gnss": {"altitude_m": 5.4},
    }
    rows = [
        {"id": 76, "campaign": "Bookend10", "active": True,
         "lap_bookend_window": "10_min", "interrupted_at": None,
         "start_lap_ns": 5147.4, "start_altitude_m": 5.2,
         "end_lap_ns": None, "end_altitude_m": None,
         "lap_buckets": {"10_min": 5147.456789},
         "last_sequence": 100, "seconds": 11},
        {"id": 72, "campaign": "Previous60", "active": False,
         "lap_bookend_window": "60_sec", "interrupted_at": None,
         "start_lap_ns": 5146.5, "start_altitude_m": 5.0,
         "end_lap_ns": 5147.9, "end_altitude_m": 5.3,
         "lap_buckets": {}, "last_sequence": 99, "seconds": 61},
    ]

    class ReadModel:
        def get(self, *, campaigns=False):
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
        "_get_photons_snapshot": lambda: live,
        "_campaign_cell": lambda name, active, width: name.ljust(width),
        "_campaign_bookend_cells": lambda start, end, *rest:
            f"{start:,.6f} {end:,.6f}" if start is not None and end is not None else "---",
        "_fmt": fmt,
    }
    isolate(tree, ["_photons_producer_lap_buckets", "_photons_summary",
                   "_photons_summary_line", "photons_campaigns_readout"], namespace)

    decoded = namespace["_photons_producer_lap_buckets"](live)
    assert decoded == {"60_sec": 5155.123456, "10_min": 5147.456789,
                       "60_min": 5148.1, "8_hour": 5148.876543, "24_hour": 5149.2}
    summary = namespace["_photons_summary"](live)
    assert namespace["_photons_summary_line"](summary).split() == [
        "12", "5,155.123456", "5,147.456789", "5,148.100000", "5,148.876543", "5,149.200000"]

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

    campaign_lines = namespace["photons_campaigns_readout"]()
    assert "10-MIN" in "\n".join(campaign_lines)
    assert "5,147.456789" in "\n".join(campaign_lines), campaign_lines
    assert "Previous60" in "\n".join(campaign_lines)
    assert "60-SEC" in "\n".join(campaign_lines)

def main(argv):
    assert len(argv) == 1, "usage: zt ten_min_population_symmetry_test"
    test_photons_bookends()
    test_stats()
    test_metrics_html()
    test_photons_temperature_windows()
    test_photons_campaign_metrics_decoder()
    print("FIELD READOUTS: 10-MIN LAP; campaign RATIO; "
          "LANTERN persistence; historical windows; Metrics; STATS PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
