"""Host-only STATS checks for producer-owned LAP SD and compact readout.

Run with: zt photons_stats_sd_test
"""
import ast
import math
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]


def main():
    tree = ast.parse((ROOT / "zpnet/stats/core.py").read_text())
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name != "main"]
    ns = {"math": math, "FEED_MAX_AGE_S": 4.0,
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
    photons["lap_scatter"]["windows"]["60_sec"]["sd_ps"] = 0.0
    assert snapshot(cache)["lap_sd_60s_ps"] == "0.000"
    photons["lap_scatter"]["windows"]["60_sec"]["sd_ps"] = None
    assert snapshot(cache)["lap_sd_60s_ps"] is None
    del photons["lap_scatter"]
    assert snapshot(cache)["lap_sd_60s_ps"] is None
    photons["lap_scatter"] = {"windows": {"60_sec": {"sd_ps": 80.307}}}
    ages["PHOTONS"] = 5.0
    stale = snapshot(cache)
    assert stale["lap_sd_60s_ps"] is None and stale["drv200_v"] is None

    html = (ROOT / "zpnet/stats/index.html").read_text()
    facts = html.split('<dl class="facts">', 1)[1].split('</dl>', 1)[0]
    lantern = html.split('<section aria-labelledby="lantern-title">', 1)[1].split('</section>', 1)[0]
    assert 'id="drv200_v"' not in facts
    assert 'id="lap_sd_60s_ps"' not in facts
    assert lantern.index('id="drv200_v"') < lantern.index('id="lap_sd_60s_ps"')
    for lane in ("ocxo1", "ocxo2"):
        assert f'class="masthead" id="{lane}_delta_ppb"' in html
    assert html.count('id="lap_sd_60s_ps"') == 1
    assert '"lap_sd_60s_ps"' in html.split('const fields = ', 1)[1].split(';', 1)[0]
    print("STATS: authoritative 60-SEC LAP SD, missing/stale feed, section placement and delta prominence PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
