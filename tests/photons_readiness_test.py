"""zt photons_readiness_test -v. Exercise the actual NOR15 and presentation paths."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_nor14_calibration_test import set_high1, set_low1
from tests.photons_nor15_live_test import fragment
from tests.photons_metrics_alpha_test import publication
from zpnet.processes.photons import nor12r, nor14_alpha, nor14_calibration as cal, nor15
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


def paired341(mode, *, learned=True, sensor="q", target=.380, delayed=0):
    r = sample()
    if delayed:
        n = 800 - delayed
        r["photons"]["nor14"].update(n=n, delayed_fall=delayed, r=3084*n, f2=6174*n)
    set_high1(r, 427)
    set_low1(r, (341 - target * 427) / (1 - target))
    r["rtd"]["raw_temperature_c"] = 31.6
    r["laser_dac"].update(mode="SERVO_Q", threshold_mv=341, servo_target_q=target,
                          commanded_code=40347, readback_input_code=40347, commanded_dac_v=1.539)
    r["servo"] = dict(enabled=True, status="TRACKING", samples=30, target_q=target, mean_q=target - .010)
    r["nor12r"].update(model="RAW", adjustment_ns=0.)
    r["nor14_alpha"] = nor14_alpha.preview(r["photons"], .33)
    model = cal.initial(sensor, r, .33, pooled=True)
    model["revision"] = 3
    if learned:
        model["provisional"] = {str(round(target * cal.Q.scale)): dict(current_wf=.30, sum_dd=35.)}
        model["high1"]["provisional"] = {"427": dict(current_wf=.45, sum_dd=35.)}
    if mode == "FROZEN":
        r["campaign"] = dict(nor14_pin=dict(lookup=cal.nor14_grid.POLICY))
    cal.Run(mode, "Q341", model, r).decorate(r)
    r["nor12r"] = nor12r.q_result(r)
    return r


class Ready(unittest.TestCase):
    def test_all_modes_and_short_layout(self):
        for model in ("NOR14-QFI", "NOR14-HIGH1", "RAW", "NOR13-B"):
            with self.subTest(model=model):
                r = sample()
                r["laser_dac"]["threshold_mv"] = 341
                r["rtd"]["raw_temperature_c"] = 33.2
                r["nor14_alpha"] = dict(status="OK", n=800, input=800,
                                        rise_ns=5133., fall_ns=5127.)
                r["nor12r"] = dict(model=model, lap_ns=5133.)
                if model == "NOR14-QFI":
                    r["nor14_calibration"] = dict(mode="RISE_ONLY")
                a = r["science_ready"] = nor15.readiness(r)
                self.assertEqual(a["blockers"], [])
                self.assertEqual(a["checks"]["LASER_DRIVE"]["label"], "MANUAL")
                lines = [""] * 7
                metrics._science_lamps(lines, r, False)
                for i, title in enumerate(LABELS.values(), 3):
                    self.assertIn(title, lines[i])
                self.assertIn("READY", lines[-1])
                r["nor14_alpha"]["fall_ns"] = 5133.5
                r["rtd"]["age_ms"] = 4000
                r["laser_dac"]["readback_input_code"] = 0
                self.assertEqual(nor15.readiness(r)["blockers"],
                                 ["LASER_DRIVE", "EDGE_SEPARATION", "THERMAL_ENVELOPE"])
                self.assertEqual(r["nor12r"]["lap_ns"], 5133.)

    def test_rise341_annunciators(self):
        r = sample()
        r["nor12r"] = dict(model="NOR14-QFI", lap_ns=5130.65)
        r["nor14_calibration"] = dict(mode="RISE_ONLY")
        r["nor14_alpha"] = dict(status="OK", n=804, input=804, rise_ns=5130.65, fall_ns=5128.2)
        r["laser_dac"].update(mode="SERVO_Q", threshold_mv=341, servo_target_q=.380)
        r["servo"] = dict(enabled=True, status="TRACKING", samples=30, target_q=.380)
        for temp, mean, blockers in ((31.5, .365, []), (34.5, .395, []),
                                     (31.499, .380, ["THERMAL_ENVELOPE"]),
                                     (34.501, .380, ["THERMAL_ENVELOPE"]),
                                     (31.9316, .36499, ["LASER_DRIVE"]),
                                     (31.9316, .36893, [])):
            r["rtd"]["raw_temperature_c"] = temp
            r["servo"]["mean_q"] = mean
            self.assertEqual(nor15.readiness(r)["blockers"], blockers)
        window = r["lap_scatter"]["windows"]["10_min"]
        window.update(n=270, span_seconds=270)
        r["science_ready"] = nor15.readiness(r)
        lines = []
        metrics._science_lamps(lines, r, False)
        self.assertIn("● WARMUP", lines[-1])
        self.assertEqual(lines[-1].spans[-1][2], "warning")
        window["n"] -= 1
        self.assertEqual(nor15.readiness(r)["status"], "HOLD")

    def test_qfi341_applied_and_pinned(self):
        for mode in ("AUTO", "FROZEN"):
            with self.subTest(mode=mode):
                r = paired341(mode)
                lap = r["nor12r"]
                self.assertEqual((lap["model"], lap["application"], lap["source"]),
                                 ("NOR14-QFI", "APPLIED", "PROVISIONAL"))
                for temp, mean, blockers in ((31.5, .365, []), (34.5, .395, []),
                                             (31.499, .380, ["THERMAL_ENVELOPE"]),
                                             (31.6, .39501, ["LASER_DRIVE"])):
                    r["rtd"]["raw_temperature_c"] = temp
                    r["servo"]["mean_q"] = mean
                    self.assertEqual(nor15.readiness(r)["blockers"], blockers)
                r["servo"]["mean_q"] = .370
                window = r["lap_scatter"]["windows"]["10_min"]
                window.update(n=270, span_seconds=270)
                self.assertEqual(nor15.readiness(r)["status"], "INITIALIZING")
                window["n"] -= 1
                self.assertEqual(nor15.readiness(r)["status"], "HOLD")
                window.update(n=600, span_seconds=600)
                r["servo"].update(status="LOCKED", mean_q=.380)
                self.assertEqual(nor15.readiness(r)["status"], "NOMINAL")
                self.assertEqual(lap["fall_weight"], .30)

    def test_high1_341_applied_and_pinned(self):
        for mode in ("AUTO", "FROZEN"):
            with self.subTest(mode=mode):
                r = paired341(mode, sensor="high1")
                lap = r["nor12r"]
                self.assertEqual((lap["model"], lap["application"], lap["fall_weight"]),
                                 ("NOR14-HIGH1", "APPLIED", .45))
                self.assertEqual(nor15.readiness(r)["status"], "NOMINAL")
                r["servo"]["status"] = "LIMIT HIGH"
                self.assertEqual(nor15.readiness(r)["blockers"], ["LASER_DRIVE"])
                r["servo"]["status"] = "TRACKING"
                lap["model"] = "NOR14-QFI"
                self.assertEqual(nor15.readiness(r)["blockers"], ["NOR14_AXIS_MISMATCH"])
                r = paired341(mode, learned=False, sensor="high1")
                self.assertEqual(nor15.readiness(r)["blockers"], ["HIGH1_PRIOR_ONLY"])
                r["nor12r"].pop("application")
                self.assertEqual(nor15.readiness(r)["blockers"], ["HIGH1_NOT_APPLIED"])

    def test_341_readiness_tracks_the_published_profile_target(self):
        for mode in ("AUTO", "FROZEN"):
            r = paired341(mode, sensor="high1", target=.415)
            self.assertEqual(r["nor14_calibration"]["target_q"], .415)
            r["servo"]["mean_q"] = .430
            self.assertEqual(nor15.readiness(r)["status"], "NOMINAL")
            r["servo"]["mean_q"] = .43001
            self.assertIn("LASER_DRIVE", nor15.readiness(r)["blockers"])
            r["servo"].update(target_q=.380, mean_q=.380)
            r["laser_dac"]["servo_target_q"] = .380
            self.assertIn("LASER_DRIVE", nor15.readiness(r)["blockers"])
            legacy = paired341(mode, sensor="high1")
            legacy["nor14_calibration"].pop("target_q")
            self.assertEqual(nor15.readiness(legacy)["status"], "NOMINAL")

    def test_qfi341_holds(self):
        r = paired341("AUTO", learned=False)
        self.assertEqual(r["nor12r"]["quality"], "PRIOR")
        self.assertEqual(nor15.readiness(r)["blockers"], ["QFI_PRIOR_ONLY"])
        r["nor14_alpha"] = nor14_alpha.preview(r["photons"], .33)
        r["nor14_calibration"].pop("application")
        r["nor14_calibration"]["status"] = "NO_COVERAGE"
        r["nor12r"] = nor12r.q_result(r)
        self.assertEqual(nor15.readiness(r)["blockers"], ["QFI_NOT_APPLIED"])
        for changes in (dict(status="LIMIT LOW"), dict(status="FAULT"), dict(samples=29),
                        dict(target_q=.400), dict(enabled=False)):
            r = paired341("AUTO")
            r["servo"].update(changes)
            self.assertEqual(nor15.readiness(r)["blockers"], ["LASER_DRIVE"])
        for changes in (dict(readback_input_code=0), dict(last_error="DAC"),
                        dict(commanded_code=36699, readback_input_code=36699)):
            r = paired341("FROZEN")
            r["laser_dac"].update(changes)
            self.assertEqual(nor15.readiness(r)["blockers"], ["LASER_DRIVE"])
        r = paired341("AUTO")
        r["laser_dac"]["servo_target_q"] = .400
        r["servo"].update(target_q=.400, mean_q=.400)
        self.assertIn("LASER_DRIVE", nor15.readiness(r)["blockers"])
        r = paired341("FROZEN")
        r["nor14_calibration"].update(status="FAULT", revision=None)
        r["nor12r"] = nor12r.q_result(r)
        self.assertEqual(nor15.readiness(r)["status"], "HOLD")

    def test_rtd_grace(self):
        for model in ("NOR15", "NOR14-QFI"):
            with self.subTest(model=model):
                r = sample()
                score(r)
                r["nor12r"]["model"] = model
                if model != "NOR15":
                    r["laser_dac"]["threshold_mv"] = 341
                    r["nor14_calibration"] = dict(mode="RISE_ONLY")
                r["photons"]["recovery"] = dict(generation=1)
                good = 30. if model == "NOR15" else 33.
                cache = nor15.RtdGrace()

                def check(ms, expected, ready=True):
                    witness = cache.observe(r, ms, ms)
                    a = r["science_ready"] = nor15.readiness(r, rtd_witness=witness)
                    self.assertEqual(a["checks"]["THERMAL_ENVELOPE"]["label"], expected)
                    self.assertEqual(a["status"], "NOMINAL" if ready else "HOLD")

                failure = dict(status="SPI_ERROR", errors=1)
                r["rtd"] = failure
                check(0, "NO RTD", False)
                r["rtd"] = dict(status="OK", sample_sequence=1, sampled_at_ms32=100,
                                raw_temperature_c=good, age_ms=500)
                check(1500, "NOMINAL")
                check(2500, "NOMINAL")  # same sample cannot extend expiry
                r["rtd"] = failure
                check(3000, "RETAINED")
                check(11000, "RETAINED")
                lines = [""] * 7
                metrics._science_lamps(lines, r, False)
                thermal = next(line for line in lines if "THERMAL ENVELOPE" in line)
                self.assertIn("● NOMINAL", thermal)
                self.assertNotIn("AGE", thermal)
                self.assertEqual(thermal.spans[-1][2], "many")
                self.assertIn("AGE 10.0 s", r["science_ready"]["checks"]["THERMAL_ENVELOPE"]["detail"])
                self.assertEqual(r["rtd"], dict(status="SPI_ERROR", errors=1))
                check(11001, "NO RTD", False)
                r["rtd"] = dict(status="OK", sample_sequence=2, sampled_at_ms32=11100,
                                raw_temperature_c=good, age_ms=100)
                check(12000, "NOMINAL")
                r["rtd"].update(sample_sequence=3, raw_temperature_c=36.)
                check(13000, "RTD HOLD", False)
                r["rtd"] = failure
                check(14000, "RTD HOLD", False)
                r["photons"]["recovery"]["generation"] = 2
                check(15000, "NO RTD", False)
                r["rtd"] = dict(status="OK", sample_sequence=1, sampled_at_ms32=100,
                                raw_temperature_c=good, age_ms=4000)
                check(16000, "RETAINED")
                r["rtd"]["age_ms"] = 10001
                check(17000, "NO RTD", False)

    def test_rtd_display_gap(self):
        row = publication(1)
        row["rtd"] = dict(status="OK", sample_sequence=5, sampled_at_ms32=2500,
                          age_ms=500, temperature_c=32.125, raw_temperature_c=32.25)
        row["photons"]["recovery"] = dict(generation=1)
        cache = Mock()
        cache.age_s.return_value = .5
        cache.get.return_value = row
        tap = Mock()
        tap.stale.return_value = False
        tap.age_s.return_value = .5

        def check(temp, stats_temp):
            lines = metrics.photons_detail_readout()
            self.assertEqual(next(s for s in lines if s.startswith("MAX31865")).split()[1], temp)
            self.assertEqual(stats.snapshot(cache)["max31865"], stats_temp)

        with patch("zpnet.shared.display_format.time") as clock, \
             patch.object(metrics, "_get_photons_rolling_payloads", return_value=[row]), \
             patch.object(metrics, "_get_system_snapshot", return_value={}), \
             patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")), \
             patch.object(metrics, "_PHOTONS_LIVE_TAP", tap), \
             patch.object(metrics, "_PHOTONS_RTD", metrics.RtdDisplay()), \
             patch.object(stats, "_RTD_DISPLAY", {k: stats.RtdDisplay() for k in ("PHOTONS", "CLOCKS")}), \
             patch.object(stats.last_lantern, "get", return_value=None), \
             patch.object(stats.last_tempest, "get", return_value=None):
            clock.monotonic.return_value = 101.
            check("32.1250", "32.12")
            clock.monotonic.return_value = 103.
            check("32.1250", "32.12")  # repaint the same conversion
            clock.monotonic.return_value = 110.
            for state in ("SPI_ERROR", "STALE", "RTD_FAULT", "UNAVAILABLE"):
                row["rtd"] = dict(status=state)
                check("32.1250", "32.12")
                self.assertEqual(row["rtd"], dict(status=state))
            clock.monotonic.return_value = 110.001
            check("---", None)
            row["rtd"] = dict(status="OK", sample_sequence=6, sampled_at_ms32=12500,
                              age_ms=100, temperature_c=36., raw_temperature_c=36.)
            check("36.0000", "36.00")
            row["rtd"] = dict(status="SPI_ERROR")
            row["photons"]["recovery"]["generation"] = 2
            check("---", None)

    def test_rtd_display_preserves_real_holds(self):
        display = metrics.RtdDisplay()
        good = dict(rtd=dict(status="OK", temperature_c=32., sample_sequence=1,
                             sampled_at_ms32=1000, age_ms=0))
        gap = dict(rtd=dict(status="RTD_FAULT"))
        self.assertIs(display.project(gap, 0), gap)
        for stop in (None, dict(rtd=dict(status="RETIRED")), dict(rtd=dict(status="INITIALIZING")),
                     dict(gap, science_ready=dict(checks=dict(THERMAL_ENVELOPE=dict(label="NO RTD"))))):
            display.project(good, 0)
            self.assertIs(display.project(stop, 0), stop)
            self.assertIs(display.project(gap, 0), gap)

    def test_clocks_and_system_share_only_the_rtd_display_value(self):
        row = dict(rtd=dict(status="OK", temperature_c=32., raw_temperature_c=32.1,
                            sample_sequence=1, sampled_at_ms32=1000, age_ms=100))
        with patch.object(metrics, "_CLOCKS_RTD", metrics.RtdDisplay()), \
             patch.object(metrics, "_get_system_snapshot", return_value=row), \
             patch.object(metrics, "_get_pi_clocks_report", return_value=dict(campaign_state="STOPPED")), \
             patch.object(metrics, "_recoverable_status", return_value="NOMINAL"), \
             patch.object(metrics.last_tempest, "get", return_value=None), \
             patch.object(metrics._PHOTONS_LIVE_TAP, "latest", return_value={}), \
             patch.object(metrics._LIVE_CACHE, "age_s", return_value=.25), \
             patch.object(metrics._HEADER_TEENSY, "get", return_value={}):
            metrics.clocks_combined_readout()
            row.update(rtd=dict(status="UNAVAILABLE"),
                       features=dict(PI=dict(SYSTEM=dict(RTD="HOLD", BME280_PD="HOLD"))))
            panel = "\n".join(metrics.system_readout())
            self.assertRegex(panel, r"MAX31865\s+32.1000\s+32.0000")
            self.assertRegex(panel, r"RTD\s+NOMINAL")
            self.assertRegex(panel, r"BME PD\s+HOLD")
            self.assertEqual(row["features"]["PI"]["SYSTEM"]["RTD"], "HOLD")
            self.assertRegex("\n".join(metrics.clocks_combined_readout()), r"MAX31865\s+32.0000")

    def test_stability_uses_only_observed_temperatures(self):
        r = sample()
        score(r)
        windows = r["temperature_stats"]["windows"]
        for span in ("60", "600"):
            windows[span]["rtd"].update(n=int(span)-1, complete=False)

        def render(stale=False):
            r["science_ready"] = nor15.readiness(r)
            lines = []
            metrics._science_lamps(lines, r, stale)
            self.assertEqual(r["science_ready"]["checks"]["THERMAL_STABILITY"]["label"], "WARMUP")
            return next(line for line in lines if "THERMAL STABILITY" in line)

        self.assertIn("STABLE", render())
        self.assertIn("STALE", render(stale=True))
        windows["60"]["rtd"]["mean_c"] = 30.25
        self.assertIn("DRIFT", render())
        self.assertIn("RTD +0.250 C", render())
        windows["600"]["rtd"]["n"] = 589
        self.assertIn("WARMUP", render())
        windows["600"]["rtd"]["n"] = 599
        windows["600"]["pd"]["complete"] = False
        self.assertIn("WARMUP", render())

    def test_all_seven_and_rollup(self):
        r = sample()
        a = score(r)
        self.assertEqual(tuple(a["checks"]), tuple(LABELS))
        self.assertEqual(a["status"], "NOMINAL")
        self.assertEqual(r["nor12r"]["source"], "PROVISIONAL")
        self.assertEqual(a["blockers"], [])

    def test_341_high1_pair_boundary(self):
        for mode in ("AUTO", "FROZEN"):
            for lost, label in ((0, "COMPLETE"), (1, "ACCEPTED"), (8, "ACCEPTED"), (9, "PAIR LOSS")):
                with self.subTest(mode=mode, lost=lost):
                    r = paired341(mode, sensor="high1", target=.415, delayed=lost)
                    a = r["science_ready"] = nor15.readiness(r)
                    check = a["checks"]["PAIR_ACQUISITION"]
                    self.assertEqual((check["label"], check["detail"]), (label, f"{800-lost}/800"))
                    self.assertEqual(a["blockers"], ["PAIR_ACQUISITION"] if lost > 8 else [])
                    self.assertEqual(a["status"], "HOLD" if lost > 8 else "NOMINAL")
                    self.assertEqual(r["nor12r"]["n"], 0 if lost > 8 else 800-lost)
                    self.assertEqual(r["photons"]["nor14"]["delayed_fall"], lost)
                    lines = []
                    metrics._science_lamps(lines, r, False)
                    line = next(s for s in lines if "PAIR ACQUISITION" in s)
                    self.assertIn(label, line)
                    self.assertIn(check["detail"], line)

    def test_accepted_pairs_do_not_override_other_holds(self):
        r = paired341("AUTO", sensor="high1", target=.415, delayed=1)
        r["servo"]["samples"] = 29
        r["lap_scatter"]["windows"]["10_min"]["n"] = 599
        self.assertEqual(nor15.readiness(r)["blockers"], ["LASER_DRIVE", "POPULATION"])
        r["photons"]["race"]["missed_this_fragment"] = 100
        a = nor15.readiness(r)
        self.assertEqual(a["checks"]["PAIR_ACQUISITION"]["label"], "MISSED RETURNS")
        self.assertIn("PAIR_ACQUISITION", a["blockers"])

    def test_coyote_pair_boundary(self):
        r = sample()
        r["laser_dac"]["threshold_mv"] = 375
        r["environment"]["pd"]["raw_temperature_c"] = 30.7
        r["rtd"]["raw_temperature_c"] = 33.2
        edge = r["photons"]["nor14"]
        for lost in (0, 8, 9):
            n = 800 - lost
            edge.update(n=n, delayed_fall=lost, r=3090*n, f2=6150*n)
            self.assertEqual(score(r)["blockers"], ["PAIR_ACQUISITION"] if lost > 8 else [])
            self.assertEqual(r["nor12r"]["lap_ns"] is None, lost > 8)

    def test_simultaneous_faults(self):
        r = sample()
        r["laser_dac"]["mode"] = "NOR12"
        r["photons"]["pd_out"]["busy_edges"] = 1
        r["photons"]["nor14"].update(n=799, missing_fall=1, f2=5140*960)
        r["rtd"]["age_ms"] = 3500
        r["temperature_stats"]["windows"]["600"]["rtd"]["complete"] = False
        r["lap_scatter"]["windows"]["10_min"]["n"] = 599
        a = score(r)
        self.assertEqual(a["blockers"], [
            "LASER_DRIVE", "OPTICAL_SIGNAL", "EDGE_SEPARATION", "THERMAL_ENVELOPE",
            "PAIR_ACQUISITION", "POPULATION",
        ])
        self.assertEqual(a["status"], "HOLD")
        self.assertEqual(a["checks"]["POPULATION"]["label"], "GAPS")

    def test_thermal_boundary_and_population_do_not_change_lap(self):
        r = sample()
        r["temperature_stats"]["windows"]["60"]["pd"]["mean_c"] = 30.2
        r["temperature_stats"]["windows"]["60"]["rtd"]["mean_c"] = 29.8
        self.assertEqual(score(r)["status"], "NOMINAL")
        self.assertEqual(r["science_ready"]["checks"]["THERMAL_STABILITY"]["label"], "STABLE")
        lap = r["nor12r"].copy()
        r["temperature_stats"]["windows"]["60"]["rtd"]["mean_c"] = 29.799
        a = nor15.readiness(r)
        self.assertEqual(a["checks"]["THERMAL_STABILITY"]["label"], "DRIFT")
        self.assertEqual(a["status"], "NOMINAL")
        self.assertEqual(a["blockers"], [])
        r["lap_scatter"]["windows"]["10_min"].update(n=599, span_seconds=599)
        self.assertEqual(nor15.readiness(r)["blockers"], ["POPULATION"])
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

    def test_nor15_seconds(self):
        def observation(second):
            r = sample()
            ph = r["photons"]
            r["nor12"]["enabled"] = False
            ph["stats"]["update_count"] = second
            ph["race"]["accounting"] = "TIMEPOP_CADENCE_V1"
            flight = ph["race"]["flight_ns"]
            flight.update(m2=0, stddev=0, stderr=0)
            ph["science"]["accepted"] = dict(count_this_fragment=800)
            ph["projected_laps_this_fragment"] = 800
            ph["voltage_normalization"].update(raw_flight_ns=flight, published_flight_ns=flight,
                                               reference_mv=349, adjustment_ns=0)
            return r

        a, b, c = map(observation, (1, 2, 3))
        a["rtd"]["raw_temperature_c"] = 29.25
        score(a)
        a["lap_scatter"]["windows"]["10_min"]["mean_ns"] = a["nor12r"]["lap_ns"] - .125
        b["lap_scatter"]["windows"]["10_min"].update(n=599, mean_ns=5100)
        score(b)
        c["rtd"]["age_ms"] = 4000
        score(c)
        rows = metrics._photons_rolling_rows([a, b, c])
        header, first, gap, held = metrics.alpha_panel.table(rows, 14)
        self.assertIn("PAIRS/IN", header)
        self.assertNotIn("wF", header)
        self.assertLessEqual(max(map(len, (header, first, gap, held))), 190)
        self.assertEqual(first.split()[2], "+125.0")
        self.assertIn("165.201", first)
        self.assertIn("+50.832", first)
        self.assertTrue(first.endswith("+0.7500  READY"))
        self.assertEqual(gap.split()[2], "---")
        self.assertTrue(gap.endswith("HOLD GAPS"))
        # Missing temperature withholds readiness only. Keep the measured LAP.
        self.assertEqual(held.split()[1:3], [f"{c['nor12r']['lap_ns']:,.6f}", "---"])
        self.assertEqual(c["nor12r"]["source"], "PROVISIONAL")
        self.assertTrue(held.endswith("HOLD RTD HOLD"))
        rows[0]["canonical_q"]["model"] = nor12r.HIGH1_MODEL
        self.assertIn("wF*D", next(metrics.alpha_panel.table(rows[:1], 14)))

    def test_rtd_only_envelope(self):
        r = sample()
        r["laser_dac"]["threshold_mv"] = 375
        r["photons"]["nor14"].update(r=5154*480, f2=5124*960)
        r["rtd"]["raw_temperature_c"] = 32.
        pin = nor15.pin(r["laser_dac"])
        self.assertNotIn("pd_range_c", pin)
        saved = dict(pin, pd_range_c=[30., 33.])
        r["campaign"] = dict(nor14_pin=saved)
        for pd in (27., 36., None):
            r["environment"]["pd"]["raw_temperature_c"] = pd
            self.assertEqual(score(r)["blockers"], [])
            self.assertEqual(r["nor14_calibration"]["pd_c"], pd)
        self.assertIn("pd_range_c", saved)
        r["temperature_stats"]["windows"]["60"]["pd"]["mean_c"] = 30.3
        for complete, label in ((True, "DRIFT"), (False, "WARMUP")):
            r["temperature_stats"]["windows"]["600"]["pd"]["complete"] = complete
            a = score(r)
            self.assertEqual(a["status"], "NOMINAL")
            self.assertEqual(a["blockers"], [])
            lines = [""] * (3 + len(LABELS))
            metrics._science_lamps(lines, r, False)
            line = next(s for s in lines if "THERMAL STABILITY" in s)
            self.assertIn("● " + label, line)
            self.assertEqual(line.spans[-1][2], "many")
        saved["fall_weight"] = 0.5
        score(r)
        self.assertEqual(r["nor14_calibration"]["status"], "PIN_MISMATCH")

    def test_thermal_envelope_display(self):
        r = sample()

        def render(stale=False):
            score(r)
            lines = [" " * 98] * (3 + len(LABELS))
            metrics._science_lamps(lines, r, stale)
            line = next(s for s in lines if "THERMAL ENVELOPE" in s)
            self.assertLessEqual(len(line), 190)
            self.assertNotIn("PD", line)
            return line

        self.assertIn("RTD 30.0000 IN [28,31.5] C", render())
        r["laser_dac"]["threshold_mv"] = 375
        r["environment"]["pd"]["raw_temperature_c"] = 27.17
        r["rtd"]["raw_temperature_c"] = 34.5001
        self.assertIn("RTD 34.5001  > [32,34.5] C", render())
        r["rtd"]["raw_temperature_c"] = 34.5
        self.assertIn("RTD 34.5000 IN [32,34.5] C", render())
        r["rtd"]["age_ms"] = 4000
        self.assertIn("RTD     ---    [32,34.5] C", render())
        self.assertTrue(render(stale=True).rstrip().endswith("● STALE"))

    def test_servo_q_display_only(self):
        r = sample()
        r["laser_dac"].update(mode="SERVO_Q", threshold_mv=375, servo_target_q=.610)
        r["photons"]["nor14"].update(r=5154*480, f2=5124*960)
        r["rtd"]["raw_temperature_c"] = 33.
        r["servo"] = dict(enabled=True, target_q=.610, status="LOCKED", samples=30, mean_q=.610)
        score(r)
        r["lap_scatter"]["raw_windows"] = {"10_min": dict(n=600)}
        r["nor12r"]["lap_buckets"]["60_min"] = dict(applied_seconds=0, fixed_seconds=0,
            provisional_seconds=600, unavailable_seconds=0, missing_seconds=0)
        self.assertEqual(metrics.advisory(r), ("green", "NOMINAL"))
        lines = metrics._photons_lap_scatter_lines(r)
        self.assertEqual(len(lines), 7)
        self.assertIn("RAW N", lines[3])
        self.assertIn("600", lines[3])
        self.assertIn("SPAN S", lines[4])
        self.assertNotIn("PROV", str(lines + metrics.nor14.render(r, False, None)))
        cache = Mock()
        cache.age_s.side_effect = {"PHOTONS": 1, "CLOCKS": None}.get
        cache.get.return_value = r
        with patch.object(stats.last_lantern, "get", return_value=None), \
             patch.object(stats.last_tempest, "get", return_value=None):
            for status, tone in (("NOMINAL", "green"), ("HOLD", "amber")):
                r["science_ready"]["status"] = status
                frame = stats.snapshot(cache)
                _, panel, lantern, _ = stats.display_model(frame)["sections"]
                self.assertEqual(frame["lap_source"], "PROVISIONAL")
                self.assertEqual(panel["tone"], tone)
                self.assertIn("NOR15 NOMINAL", panel["rows"][0]["label"])
                self.assertEqual(panel["rows"][1]["label"], "wF · FIXED")
                self.assertEqual((lantern["tone"], lantern["badge"]), ("green", "NORM: ● NOMINAL"))
            r["photons"]["nor14"].update(f2=5154*960)
            score(r)
            self.assertEqual(metrics.advisory(r)[0], "red")
            self.assertEqual(photons_section(stats.snapshot(cache))["tone"], "red")

    def test_coyote_production_display(self):
        r = sample()
        r["laser_dac"]["threshold_mv"] = 375
        r["photons"]["nor14"].update(r=5154*480, f2=5124*960)
        r["rtd"]["raw_temperature_c"] = 33.
        cache = Mock()
        cache.age_s.side_effect = {"PHOTONS": 1, "CLOCKS": None}.get
        cache.get.return_value = r
        with patch.object(stats.last_lantern, "get", return_value=None), \
             patch.object(stats.last_tempest, "get", return_value=None):
            for n, tone in ((600, "green"), (599, "amber")):
                r["lap_scatter"]["windows"]["10_min"]["n"] = n
                score(r)
                frame = stats.snapshot(cache)
                _, panel, lantern, _ = stats.display_model(frame)["sections"]
                self.assertEqual(panel["tone"], tone)
                self.assertIn("NOR15 NOMINAL", panel["rows"][0]["label"])
                self.assertEqual(panel["rows"][1]["label"], "wF · FIXED")
                self.assertEqual((lantern["tone"], lantern["badge"]), ("green", "NORM: ● NOMINAL"))
            r["photons"]["nor14"].update(f2=5154*960)
            score(r)
            self.assertEqual(photons_section(stats.snapshot(cache))["tone"], "red")
            self.assertEqual(metrics.advisory(r)[0], "red")

    def test_science_hold_reason(self):
        r = sample()
        r["laser_dac"].update(mode="SERVO_Q", threshold_mv=375, servo_target_q=.610)
        r["rtd"]["raw_temperature_c"] = 33.
        r["photons"]["nor14"].update(r=3090*800, f2=6150*800)
        r["servo"] = dict(enabled=True, target_q=.610, status="TRACKING", samples=30, mean_q=.616)

        def render(stale=False):
            score(r)
            lines = [""] * (3 + len(LABELS))
            metrics._science_lamps(lines, r, stale)
            return lines[-1].rstrip()

        self.assertIn("SERVO-Q OUTSIDE SCIENCE BAND", render())
        servo = r["servo"]
        for mean in (.60499, .61501):
            servo["mean_q"] = mean
            self.assertIn("OUTSIDE SCIENCE BAND", render())
        for mean in (.605, .607, .61273, .61308, .61324, .615):
            servo["mean_q"] = mean
            self.assertTrue(render().endswith("READY"))
            drive = r["science_ready"]["checks"]["LASER_DRIVE"]
            self.assertEqual((drive["status"], drive["label"]), ("NOMINAL", "TRACKING"))
        servo["samples"] = 29
        self.assertIn("WAITING FOR FULL Q30", render())
        servo.update(samples=30, mean_q=.610)
        for status in ("FAULT", "WARMUP", "HOLD", "LIMIT LOW"):
            servo["status"] = status
            self.assertIn("● HOLD", render())
        servo.update(status="TRACKING", target_q=.640)
        self.assertIn("CHECK LASER DRIVE", render())
        servo["target_q"] = .610
        self.assertTrue(render(True).endswith("STALE"))
        r["servo"]["status"] = "LIMIT HIGH"
        self.assertIn("DAC AT UPPER LIMIT", render())
        r["servo"]["status"] = "LOCKED"
        self.assertTrue(render().endswith("READY"))
        r["lap_scatter"]["windows"]["10_min"].update(n=42, span_seconds=42)
        self.assertIn("FILLING 10-MIN WINDOW", render())
        r["rtd"]["raw_temperature_c"] = 31.
        self.assertIn("LASER TEMPERATURE OUT OF RANGE", render())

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
