"""Host-only STATS checks for producer-owned LAP SD and compact readout.

Run with: zt photons_stats_sd_test
"""
import ast
import math
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from zpnet.shared import display_format as display
from zpnet.shared.photons_advisory import advisory, nor12_control
from zpnet.shared.photons_voltage import Q_MODELS
from zpnet.stats.display import display_model


def main():
    tree = ast.parse((ROOT / "zpnet/stats/core.py").read_text())
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name != "main"]
    ns = {"math": math, "FEED_MAX_AGE_S": 4.0,
          "Q_MODELS": Q_MODELS, "advisory": advisory, "nor12_control": nor12_control,
          "_recovery": (1., "NOMINAL"), "time": SimpleNamespace(monotonic=lambda: 2.),
          "optical_summary": display.optical_summary, "optical_fan_text": display.optical_fan_text,
          "optical_heater_text": display.optical_heater_text, "photons_model_label": display.photons_model_label,
          "window_label": display.window_label,
          "altitude_text": lambda value, **kwargs: "---",
          "last_lantern": SimpleNamespace(get=lambda: None),
          "last_tempest": SimpleNamespace(get=lambda: None)}
    exec(compile(ast.Module(body=functions, type_ignores=[]), "<stats>", "exec"), ns)
    photons = {"laser_dac": {"commanded_dac_v": 1.78},
               "lap_scatter": {"windows": {"60_sec": {"n": 60, "sd_ps": 80.307},
                                           "10_min": {"n": 117, "sd_ps": 999.0}}}}
    ages = {"CLOCKS": None, "PHOTONS": 0.0}
    cache = SimpleNamespace(age_s=ages.get, get=lambda topic: photons if topic == "PHOTONS" else None)
    snapshot = ns["snapshot"]
    assert snapshot(cache)["lap_sd_60s_ps"] == "80.307"
    assert snapshot(cache)["drv200_v"] == "1.780"
    raw = {"mean": 5150., "n": 800}
    photons["photons"] = {"race": {"flight_ns": raw}, "voltage_normalization": {"raw_flight_ns": raw},
                          "stats": {"lap_buckets": {"60_min": {"mean_lap_ns": 5148.0}}}}
    photons["campaign"] = dict(campaign="Pinos", lap_bookend_window="60_min", start_lap_ns=5149.0)
    assert snapshot(cache)["lap_1h"] == "5,148.000000"
    buckets = {"60_sec": {"mean_lap_ns": 5150.125}, "10_min": {"mean_lap_ns": 5149.5}}
    photons["nor12r"] = dict(lap_ns=5150.3125, adjustment_ns=.3125, lap_buckets=buckets)
    # No substitution of the unadjusted or shorter means when the hour is absent.
    frame = snapshot(cache)
    assert frame["lap_1h"] is None and frame["lantern"]["delta"] is None
    buckets["60_min"] = {"mean_lap_ns": 5148.25}
    frame = snapshot(cache)
    assert (frame["lap_60s"], frame["lap"], frame["lap_1h"]) == (
        "5,150.125000", "5,149.500000", "5,148.250000")
    assert (frame["lantern"]["lap_window"], frame["lantern"]["delta"]) == ("1-HOUR", "-0.750000")
    photons["campaign"].update(final=True, end_lap_ns=5149.375)
    assert snapshot(cache)["lantern"]["delta"] == "+0.375000"
    assert frame["lap_model"] == "NOR12R" and frame["lap_sd_60s_ps"] == "80.307"
    assert (frame["lap_raw_1s"], frame["lap_adj_1s"], frame["lap_1s"]) == (
        "5,150.000000", "+0.312500", "5,150.312500")
    photons["lap_scatter"]["windows"]["60_sec"]["sd_ps"] = 0.0
    assert snapshot(cache)["lap_sd_60s_ps"] == "0.000"
    photons["lap_scatter"]["windows"]["60_sec"]["sd_ps"] = None
    assert snapshot(cache)["lap_sd_60s_ps"] is None
    del photons["lap_scatter"]
    assert snapshot(cache)["lap_sd_60s_ps"] is None
    photons["lap_scatter"] = {"windows": {"60_sec": {"sd_ps": 80.307}}}
    ages["PHOTONS"] = 5.0
    stale = snapshot(cache)
    assert all(stale[key] is None for key in ("lap_1h", "lap_sd_60s_ps", "drv200_v"))

    facts, mode, lantern, tempest = display_model(frame)["sections"]
    assert mode["title"] == "PHOTONS" and mode["badge"] == "● MODE UNKNOWN"
    assert all(row["label"] != "SD · 60-SEC" for row in facts["rows"])
    assert lantern["badge"] == "NORM: ● " + frame["norm_advisory"]
    rows = lantern["rows"]
    assert [(row["label"], row["value"]) for row in rows] == [
        ("PHOTON LAP · 1-SEC", "5,150.312500"), ("60-SEC", "5,150.125000"),
        ("10-MIN", "5,149.500000"), ("1-HOUR", "5,148.250000"),
        ("SD · 60-SEC", "80.307"), ("LAP DELTA · 1-HOUR", "-0.750000"), ("ALT DELTA", "---")]
    assert rows[4]["unit"] == "ps"
    assert [i for i, row in enumerate(rows) if row.get("emphasis")] == [0, 3, 5]
    assert [i for i, row in enumerate(tempest["rows"]) if row.get("emphasis")] == [0, 3, 4, 7]
    _, mode, lantern, _ = display_model(stale)["sections"]
    assert mode["badge"] == "● NO FEED"
    assert lantern["rows"][4]["value"] == "---"
    tone, note = advisory(dict(photons, nor12r=dict(model="NOR14-QFI", source="PROVISIONAL")))
    lantern = display_model(dict(frame, norm_tone=tone, norm_advisory=note))["sections"][2]
    assert (lantern["tone"], lantern["badge"]) == ("amber", "NORM: ● PROVISIONAL")
    html = (ROOT / "zpnet/stats/index.html").read_text()
    assert "/display.json" in html and ".textContent" in html and "/stats.json" not in html
    print("STATS: normalized LAP, 1-HOUR delta, 60-SEC SD, stale feed and layout PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
