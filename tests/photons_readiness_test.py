"""zt photons_readiness_test -v. Exercise the actual NOR15 and presentation paths."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_nor15_live_test import fragment
from zpnet.processes.photons import nor12r, nor15
from zpnet.processes.system import core as system
from zpnet.shared.photons_readiness import LABELS
from zpnet.metrics import readout_blocks as metrics
from zpnet.stats import core as stats
from zpnet.stats.display import photons_section


def sample():
    r = fragment()
    r["laser_dac"]["commanded_dac_v"] = 1.8499755859375
    r["lap_scatter"] = dict(windows={"10_min": dict(n=600, span_seconds=600)})
    r["temperature_stats"] = dict(windows={
        span: {k: dict(complete=True, mean_c=30.) for k in ("pd", "rtd")}
        for span in ("60","600")})
    return r


def score(row):
    nor15.apply(row)
    row["nor12r"] = nor12r.q_result(row, model="NOR15")
    row["nor12r"]["lap_buckets"] = {}
    row["science_ready"] = nor15.readiness(row)
    return row["science_ready"]


class Ready(unittest.TestCase):
    def test_all_seven_and_rollup(self):
        r = sample()
        a = score(r)
        self.assertEqual(tuple(a["checks"]), tuple(LABELS))
        self.assertEqual(a["status"], "NOMINAL")
        self.assertEqual(r["nor12r"]["source"], "PROVISIONAL")
        self.assertEqual(a["blockers"], [])

    def test_simultaneous_faults(self):
        r = sample()
        r["laser_dac"]["mode"] = "NOR12"
        r["photons"]["pd_out"]["busy_edges"] = 1
        r["photons"]["nor14"].update(n=799, missing_fall=1, f2=5140*960)
        r["rtd"]["age_ms"] = 3500
        r["temperature_stats"]["windows"]["600"]["rtd"]["complete"] = False
        r["lap_scatter"]["windows"]["10_min"]["n"] = 599
        a = score(r)
        self.assertEqual(a["blockers"], list(LABELS)[:-1])
        self.assertEqual(a["status"], "HOLD")
        self.assertEqual(a["checks"]["POPULATION"]["label"], "GAPS")

    def test_thermal_boundary_and_population_do_not_change_lap(self):
        r = sample()
        r["temperature_stats"]["windows"]["60"]["pd"]["mean_c"] = 30.2
        r["temperature_stats"]["windows"]["60"]["rtd"]["mean_c"] = 29.8
        self.assertEqual(score(r)["status"], "NOMINAL")
        lap = r["nor12r"].copy()
        r["temperature_stats"]["windows"]["60"]["rtd"]["mean_c"] = 29.799
        r["lap_scatter"]["windows"]["10_min"].update(n=599, span_seconds=599)
        self.assertEqual(nor15.readiness(r)["blockers"], ["THERMAL_STABILITY", "POPULATION"])
        self.assertEqual(r["nor12r"], lap)

    def test_system_snapshot_and_expiry(self):
        r = sample()
        score(r)
        cache = Mock()
        cache.get.return_value = r
        env = {name: dict(health_state="NOMINAL") for name in ("pi","pd","out")}
        ctx = dict(environment=dict(env, health_state="NOMINAL"),
                   rtd=dict(status="OK"), temperature=dict(status="OK"))
        with patch.multiple(system, _PI_FEATURES={"PI":{}}, _PHOTONS_TAP=cache,
                            _EXTERNAL_FEATURE_META={}, build_temperature_context=lambda:ctx,
                            temperature_feature_status=lambda x:"NOMINAL"):
            for age, state in ((None,"INITIALIZING"), (1,"NOMINAL"), (4.1,"HOLD")):
                cache.age_s.return_value = age
                result = system.cmd_get_feature(dict(name="PI.PHOTONS.SCIENCE_READY"))
                self.assertEqual(result["payload"]["status"], state)
                self.assertEqual(system.cmd_features({})["payload"]["PI"]["PHOTONS"],
                                 dict.fromkeys(LABELS, state))
            cache.age_s.return_value = 1
            cache.get.return_value = {}
            self.assertEqual(system.cmd_features({})["payload"]["PI"]["PHOTONS"]["SCIENCE_READY"], "HOLD")

    def test_metrics_and_stats(self):
        r = sample()
        score(r)
        lines = ["", "", metrics._photons_summary_header("N15 SEC"),
                 "LAP".ljust(98), *metrics._photons_lap_scatter_lines(r)]
        original = list(lines)
        metrics._science_lamps(lines, r, False)
        self.assertEqual(len(lines), len(original))
        for i, title in enumerate(LABELS.values(), 3):
            self.assertEqual(title, title.upper())
            self.assertTrue(lines[i].startswith(original[i]))
            self.assertEqual(lines[i].index(title), 103)
            self.assertTrue(lines[i].spans)
        self.assertIn("● READY", lines[-1])
        metrics._science_lamps(original, r, True)
        self.assertTrue(all("STALE" in line for line in original[3:]))
        cache = Mock()
        cache.age_s.side_effect = lambda topic: 1 if topic == "PHOTONS" else None
        cache.get.return_value = r
        with patch.object(stats.last_lantern,"get",return_value=None), patch.object(stats.last_tempest,"get",return_value=None):
            panel = photons_section(stats.snapshot(cache))
            self.assertEqual(panel["badge"], "● SCIENCE READY")
            self.assertIn("PROVISIONAL",panel["rows"][0]["label"])
            r["science_ready"]["status"] = "HOLD"
            held = photons_section(stats.snapshot(cache))
            self.assertEqual(held["tone"], "amber")
            self.assertEqual(held["badge"], "● SCIENCE READY · HOLD")
            cache.age_s.side_effect = lambda topic: 5
            self.assertEqual(photons_section(stats.snapshot(cache))["tone"], "idle")


if __name__ == "__main__":
    unittest.main()
