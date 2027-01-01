"""zt photons_nor14_metrics_test — no instruments, database or live sockets."""
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

with patch("threading.Thread.start"):
    from zpnet.metrics import core, nor14, readout_blocks as metrics

from tests import photons_nor14_production_test as production
from tests.photons_nor14_calibration_test import row, set_high1
from zpnet.processes.photons import nor12r, nor14_calibration as cal


def snapshot():
    x = row(182347)
    del x["campaign"]
    run = cal.Run("AUTO", "ClosedQH1FI", cal.initial("q", x, .33), x)
    run.decorate(x)
    c = x["nor14_calibration"]
    c.update(status="NO_COVERAGE", q=.365406, direction="DESC", asc_fraction=0.,
             gate=dict(site="Peninsula", distance_m=62.1, speed_mph=0., reason="LEARNING",
                       pending=True, dwell_s=300, required_s=300))
    c["high1"].update(status="NO_COVERAGE", high1_mv=362.022, direction="ASC", asc_fraction=1.)
    x["nor12r"] = dict(model="NOR14-QFI", lap_ns=5128.966764, source="FIXED",
                      reason=c["status"], fall_weight=.33)
    return x, run.info()


def node(**level):
    return dict(level, weight=dict(n=2, mean=.31, sd=.014142, se=.01),
                last_wf=.32, last_sequence=120)


class TrainingPanel(unittest.TestCase):
    def setUp(self):
        self.row, self.info = snapshot()
        self.c = self.row["nor14_calibration"]
        self.cache = Mock()
        self.cache.get.return_value = self.info, None

    def screen(self, width=210):
        lines = nor14.render(self.row, False, self.cache, width)
        for line in lines:
            for start, end, _ in getattr(line, "spans", []):
                self.assertTrue(0 <= start < end <= len(line))
        return "\n".join(lines[1:])

    def test_photons_records_and_unchanged_raw(self):
        # Exercise the actual PHOTONS state owner and its command payload.
        rig = production.Production()
        rig.setUp()
        self.addCleanup(rig.doCleanups)
        rig.publish(60)
        self.row = rig.publish(30, 30.165)
        self.cache.get.return_value = rig.rig.svc.info(), None
        text = self.screen()
        self.assertIn("APPLIED  Weight 0.330000", text)
        self.assertIn("Weight 0.360000", text)
        self.assertIn("0.280000   0.380000   0.330000", text)
        self.assertIn("PARKED", text)
        self.assertNotIn("FIXED 0.33", text)
        rig.start()
        self.row = rig.publish(1, 30.165)
        self.cache.get.return_value = rig.rig.svc.info(), None
        text = self.screen()
        self.assertIn("Pinned rev 201", text)
        self.assertIn("FROZEN", text)
        self.assertIn("Field", text)
        self.assertNotIn("LEARNING", text)
        self.assertEqual(self.row["nor12r"]["raw_ns"], 5150.)
        weights = nor14.WeightPage().render(self.row, False, self.cache, 20)
        self.assertIn("Rev 201   FROZEN", weights[0])
        self.assertTrue(any(s.split()[-9:] == ["0.280", "0.330000", "2", "0.070711", "REPEATED", "0", "0", "-", "-"] for s in weights))

    def test_background_progress_leaves_campaign_weights_pinned(self):
        auto = dict(profile="Peninsula2", revision=405, session="auto", segment=2, error=None)
        self.c.update(mode="FROZEN", revision=201, background=auto, status="APPLIED", fall_weight=.31)
        self.row["nor12r"].update(source="APPLIED", fall_weight=.31)
        self.info.update(mode="FROZEN", revision=201)
        self.info["model"].update(revision=201, curves={"ALL": [node(q=.365)]})
        self.info["model"]["high1"].update(curves={"ALL": []})
        self.cache = nor14.ReportCache(Mock())
        self.cache.report = self.info
        page = nor14.WeightPage()
        text = self.screen(79)
        self.assertIn("Pinned rev 201", text)
        self.assertIn("Background AUTO  Peninsula2  Rev 405   LEARNING", text)
        self.assertNotIn("paused", text)
        original = page.render(self.row, False, self.cache, 10, width=79)
        self.assertIn("Rev 201   FROZEN", original[0])
        self.assertIn("wF 0.310000", original[1])
        self.assertEqual(len(original), 10)
        for reason, error, detail in (("DWELL", None, "Parked 35/300 s"),
                                      ("STORAGE_ERROR", "write failed", "write failed")):
            auto.update(revision=406, error=error)
            self.c["gate"].update(reason=reason, dwell_s=35, pending=False)
            lines = page.render(self.row, False, self.cache, 10, width=79)
            self.assertIn(f"Rev 406   {reason}   {detail}", lines[3])
            self.assertLessEqual(max(map(len, lines)), 79)
            self.assertEqual(lines[:3] + lines[4:], original[:3] + original[4:])
        self.cache.read.assert_not_called()

    def test_pooled_panel_has_one_curve_per_predictor(self):
        for part, entries in ((self.info["model"], [node(q=.365), node(q=.370)]),
                              (self.info["model"]["high1"], [node(high1_mv=362)])):
            part["curves"] = {cal.POOLED: entries}
        for c in (self.c, self.c["high1"]):
            c.update(direction=cal.POOLED, asc_fraction=None)
        for width in (80, 120, 210):
            text = self.screen(width)
            self.assertIn("All visits combined", text)
            self.assertIn("Mean wF", text)
            self.assertIn("0.310000", text)
            for label in ("Rising", "Falling", "Up - down", "active direction"):
                self.assertNotIn(label, text)
            self.assertEqual(text.count("Mean wF"), 2)

    def test_rise_only_shows_both_background_grids_and_pages_the_primary(self):
        q = dict(status="APPLIED", lap_ns=5127.6)
        high = dict(status="PROVISIONAL", lap_ns=5126.12)
        auto = dict(mode="AUTO", profile="DracV_341", session="learning", revision=24,
                    blocks=10, segment=1, error=None, fixed_ns=5126.8, high1=high,
                    q_nodes=1, q_provisional=1, high1_nodes=1, high1_provisional=1)
        self.row["campaign"] = dict(campaign="Field", nor14_pin=dict(profile=auto["profile"], revision=17))
        self.c.update(mode="RISE_ONLY", session="pinned", profile=auto["profile"], revision=17,
                      status="RISE_ONLY", seed=0., fall_weight=0., fixed_ns=5140., lap_ns=5140.,
                      threshold_mv=341, q=.380, background=auto)
        self.c["high1"].update(high1_mv=427., status="RISE_ONLY")
        self.row["nor12r"].update(reason="RISE_ONLY", lap_ns=5140., fall_weight=0., b_ns=0.)
        model = self.info["model"]
        voltage = node(high1_mv=426)
        voltage["weight"]["mean"] = .36
        model["q_settings"]["threshold_mv"] = 341
        model.update(schema=cal.POOLED_SCHEMA, revision=24, seed=.33, curves={"ALL": [node(q=.380)]},
                     provisional=[dict(q=.385, current_wf=.343, sum_dd=20., seconds=10)])
        model["high1"].update(curves={"ALL": [voltage]},
            provisional=[dict(high1_mv=427, current_wf=.347, sum_dd=20., seconds=10)])
        self.cache = nor14.ReportCache(Mock())
        levels = {"q": ("0.380 0.310000 2", "0.385 0.343000 0"),
                  "high1": ("426 0.360000 2", "427 0.347000 0")}
        for sensor, primary in levels.items():
            with self.subTest(sensor=sensor):
                auto.update(q if sensor == "q" else dict(high, q_prediction=q))
                self.c["sensor"] = auto["sensor"] = model["sensor"] = sensor
                self.cache.report = dict(auto, mode="RISE_ONLY", model=model)
                self.row["nor12r"]["model"] = nor12r.Q_MODEL if sensor == "q" else nor12r.HIGH1_MODEL
                if sensor == "high1":
                    self.c.update(high1_mv=427., q_prediction=dict(q=.380, status="RISE_ONLY"))
                published = self.row["nor12r"].copy()
                text = self.screen()
                self.assertIn("SIGNAL COVERAGE", text)
                self.assertIn("NEARBY WEIGHTS", text)
                self.assertIn("5,140.000000 ns", text)
                nearby = " ".join(text.split("NEARBY WEIGHTS")[1].split())
                for pair in levels.values():
                    for cell in pair:
                        self.assertIn(cell, nearby)
                page = nor14.WeightPage()
                def view(move=0):
                    lines = page.render(self.row, False, self.cache, 18, move, 160)
                    return " ".join(" ".join(lines).split())
                first = view()
                self.assertIn("RISE ONLY", first)
                self.assertIn("Coefficient", first)
                for cell in primary:
                    self.assertIn(cell, first)
                self.assertNotIn(primary[0], view(1))
                self.assertEqual(view(None), first)
                self.assertEqual(self.row["nor12r"], published)
        # The saved levels must remain visible when the live bracket moves away.
        self.c.update(q=.410, high1_mv=434.)
        self.c["high1"]["high1_mv"] = 434.
        self.c["q_prediction"]["q"] = .410
        shifted = self.screen(79)
        self.assertLessEqual(max(map(len, shifted.splitlines())), 79)
        for cell in ("0.380 0.310000 2", "427 0.347000 0"):
            self.assertIn(cell, " ".join(shifted.split("NEARBY WEIGHTS")[1].split()))
        self.cache.read.assert_not_called()

    def test_provisional_estimates_stay_separate_from_visits(self):
        model = self.info["model"]
        model.update(curves={"ALL": [node(q=.360), node(q=.370)]},
                     provisional=[dict(q=.365, current_wf=.345, last_sequence=121)])
        model["high1"].update(curves={"ALL": []},
                              provisional=[dict(high1_mv=362, current_wf=.349, last_sequence=121)])
        self.c.update(status="PROVISIONAL", fall_weight=.345, nodes=2, visits=4)
        self.c["high1"].update(status="PROVISIONAL", fall_weight=.349)
        hour = dict(applied_seconds=6, provisional_seconds=4, fixed_seconds=0,
                    unavailable_seconds=1, missing_seconds=0)
        self.row["nor12r"].update(source="PROVISIONAL", reason="PROVISIONAL",
                                  fall_weight=.345, lap_buckets={"60_min": hour})
        text = self.screen()
        self.assertIn("PROVISIONAL  Early estimate 0.345000", text)
        self.assertIn("PROVISIONAL  Weight 0.349000", text)
        self.assertIn("PROVISIONAL 4", text)
        self.assertIn("60.0% of timed seconds", text)
        self.assertIn("+  P  +", text)
        self.assertIn("2 learned  4 visits  1 provisional", text)
        self.assertIn("0 learned  0 visits  1 provisional", text)
        self.assertNotIn("121", text.split("LAST VISIT PER LEVEL")[1])
        for value in ("0.345000", "0.349000"):
            self.assertIn(value + " 0 - - PROVISIONAL", " ".join(text.split()))
        self.assertLessEqual(max(map(len, self.screen(79).splitlines())), 79)

        page = nor14.WeightPage()
        lines = page.render(self.row, False, self.cache, 10)
        self.assertIn("PROVISIONAL   wF 0.345000", lines[1])
        self.assertIn("Learned 2/3", lines[2])
        self.assertIn("Gaps 1   PROVISIONAL 1", lines[2])
        self.assertEqual(lines[6].split(), [">", "0.365", "0.345000", "0", "-", "PROVISIONAL"])
        model["provisional"] = [dict(q=.400, current_wf=.342, last_sequence=122)]
        model["curves"]["ALL"].append(node(q=.365))
        model["revision"] = self.c["revision"] = 1
        self.row["nor12r"].update(source="APPLIED", fall_weight=.31)
        new = page.render(self.row, False, self.cache, 10)
        self.assertEqual(new[6].split(), [">", "0.365", "0.310000", "2", "0.014142"])

    def test_baseline_follows_displayed_profile(self):
        page = nor14.WeightPage()
        model = self.info["model"]
        self.c.update(profile="Peninsula1", revision=1604, mode="FROZEN")
        model.update(revision=1604, curves={"ALL": []}, reference=dict(lap_ns=5143.858576343927))
        label = "Baseline LAP 5143.858576344 ns"
        self.assertIn(label, page.render(self.row, False, self.cache, 10, width=79)[0])
        self.assertIn(label, self.screen())
        self.c.update(profile="Peninsula2", mode="AUTO", revision=0)
        self.cache.get.return_value = None, "Loading"
        self.assertNotIn(label, " ".join(page.render(self.row, False, self.cache, 10)))
        self.cache.get.return_value = dict(model=dict(model, revision=0, reference=None)), None
        self.assertIn("Baseline LAP unset", page.render(self.row, False, self.cache, 10)[0])

    def test_live_and_per_node_offsets(self):
        self.c.update(lookup="CONTINUOUS_V1", seed=.33, q=.331)
        self.info["model"].update(curves={"ALL": [node(q=.330)]}, offsets_ns={"66": -.1})
        self.row["nor12r"].update(source="APPLIED", b_ns=-.08)
        lines = nor14.WeightPage().render(self.row, False, self.cache, 10)
        self.assertIn("b -80.00 ps", lines[1])
        self.assertIn("b ps", lines[3])
        self.assertIn("Evidence", lines[3])
        self.assertIn("Residual SD (ps)", lines[3])
        self.assertNotIn("Quality", lines[3])
        self.assertIn("Residual N", lines[3])
        self.assertIn("Residual Mean (ps)", lines[3])
        self.assertEqual(lines[6].split()[-4:], ["-100.00", "0", "-", "-"])
        self.assertEqual(lines[6].spans[0][2], "active")
        self.info["model"]["q_residual_ps"] = {"66": dict(n=2, mean=-5., sd=123.456)}
        lines = nor14.WeightPage().render(self.row, False, self.cache, 10)
        self.assertEqual(lines[6].split()[-4:], ["-100.00", "2", "-5.00", "123.46"])
        self.info["model"]["q_residual_ps"]["67"] = dict(n=1, mean=12.34, sd=None)
        lines = nor14.WeightPage().render(self.row, False, self.cache, 10, width=79)
        self.assertIn("Res N", lines[3])
        self.assertEqual(lines[6].split()[-3:], ["2", "-5.00", "123.46"])
        self.assertEqual(lines[7].split()[-3:], ["1", "+12.34", "-"])
        self.assertLessEqual(max(map(len, lines)), 79)

    def test_high1_weights_use_mv_residuals_and_distinguish_b0_from_applied_b(self):
        self.row = row(1, 26.05)  # FL-RL = -0.5 ns
        del self.row["campaign"], self.row["photons"]["pd_out"]["low1_mv"]
        set_high1(self.row, 330.)
        model = cal.initial("high1", self.row, .33, pooled=True)
        model["high1"].update(provisional={"330": dict(current_wf=.31, sum_dd=25., seconds=5)},
                              offsets_ns={"330": -.1})
        model["high1_residual_ps"] = {"330": dict(n=3, mean=4., m2=72.)}
        run = cal.Run("AUTO", "Peninsula3", model, self.row)
        run.decorate(self.row)
        self.row["nor14_calibration"]["gate"] = self.c["gate"]
        self.row["nor12r"] = nor12r.q_result(self.row)
        self.cache.get.return_value = run.info(), None
        text = self.screen(79)
        self.assertLess(text.index("Top of the pulse (active)"), text.index("(comparison only)"))
        self.assertIn("FL-RL -0.500 ns  CROSSOVER", text)
        self.assertIn("Missing voltage reading", text)
        page = nor14.WeightPage()
        lines = page.render(self.row, False, self.cache, 10, width=79)
        self.assertIn("HIGH1 330.000 mV", lines[1])
        self.assertIn("b -50.00 ps", lines[1])
        self.assertIn("CROSSOVER", lines[1])
        self.assertIn("b0 ps", lines[3])
        self.assertEqual(lines[6].split()[:3], [">", "330", "0.310000"])
        self.assertEqual(lines[6].split()[-4:], ["-100.00", "3", "+4.00", "6.00"])
        away = page.render(self.row, False, self.cache, 10, 1, 79)
        self.assertIn("PgUp", away[2])
        self.assertLessEqual(max(map(len, lines + away)), 79)
        self.assertEqual(lines, page.render(self.row, False, self.cache, 10, None, 79))

    def test_cell_colors_follow_evidence(self):
        self.c.update(lookup="CONTINUOUS_V1", seed=.33, q=.330)
        model = self.info["model"]
        single = node(q=.325)
        single["weight"].update(n=1, sd=None)
        model.update(curves={"ALL": [single, node(q=.330)]}, provisional=[
            dict(q=.340, current_wf=0., sum_dd=20., seconds=75),
            dict(q=.345, current_wf=.3, sum_dd=2., seconds=1),
            dict(q=.350, current_wf=.4)])
        def colors():
            lines = nor14.WeightPage().render(self.row, False, self.cache, 21)
            return {line.split()[-5]: line.spans[-1][2] for line in lines[4:-1]}
        self.assertEqual(colors(), dict(REPEATED="repeat", SINGLE="repeat", DIRECT="repeat",
                                        LEGACY="warning", WEAK="warning", ENDPOINT="estimate",
                                        BRIDGE="estimate"))
        model.update(curves={"ALL": []}, provisional=[])
        self.assertEqual(colors(), {"PRIOR": "dim"})

    def test_weights_stay_put_through_growth_and_refresh(self):
        page = nor14.WeightPage()
        single = node(q=.360)
        single["weight"].update(n=1, sd=None)
        self.info["model"]["curves"] = {"ALL": [single, node(q=.370)]}

        def view(move=0):
            return page.render(self.row, False, self.cache, 10, move)

        self.row["nor12r"].update(source="INTERPOLATED", fall_weight=.345)
        lines = view()
        self.assertIn("INTERPOLATED   wF 0.345000", lines[1])
        self.assertIn("2/3", lines[2])
        self.assertEqual(lines[5].split(), ["0.360", "0.310000", "1", "-"])
        self.assertEqual(lines[6].split(), [">", "0.365", "-", "0", "-"])
        self.assertEqual(lines[7].split(), ["0.370", "0.310000", "2", "0.014142"])
        self.c.update(q=.41, revision=1)
        self.cache.get.return_value = None, "Loading"
        pending = view()
        self.assertIn("Rev 0", pending[0])
        self.assertIn("Live rev 1", pending[1])
        self.assertEqual(pending[7], lines[7])
        model = dict(self.info["model"], revision=1, curves={"ALL": [single, node(q=.365), node(q=.41)]})
        self.cache.get.return_value = dict(self.info, model=model, revision=1), None
        self.assertEqual(view()[6].split(), ["0.365", "0.310000", "2", "0.014142"])
        self.assertIn("0.385", view(None)[6])

    def test_weights_limits_stale_and_pinned_models(self):
        page = nor14.WeightPage()

        def view(move=0):
            return page.render(self.row, False, self.cache, 25, move)

        self.assertIn("Directional", " ".join(view()))
        self.info["model"]["curves"] = {"ALL": [node(q=.365)]}
        original = view()
        for _ in range(15):
            low = view(-1)
        self.assertIn("0.005", low[4])
        for _ in range(15):
            high = view(1)
        self.assertIn("0.995", high[-2])
        self.assertEqual(view(None), original)
        self.assertNotIn("0.310000", " ".join(page.render(self.row, True, self.cache, 25)))
        self.c.update(session="reset", q=.55)
        self.info["model"]["curves"] = {"ALL": []}
        self.assertIn("No visits", view()[2])
        self.assertEqual(view()[14].split(), [">", "0.550", "-", "0", "-"])
        self.c.update(mode="FROZEN", session="campaign")
        self.cache.get.return_value = None, "Loading"
        self.assertEqual(view()[-1], "Loading")
        self.c.update(status="FAULT", revision=None)
        self.assertIn("FAULT", view()[-1])

    def test_live_gaps_and_direction_blend(self):
        curves = self.info["model"]["curves"]
        curves["ASC"] = [node(q=.365), node(q=.370)]
        curves["DESC"] = [node(q=.36), node(q=.375)]
        text = self.screen()
        self.assertIn("LEARNING", text)
        self.assertIn("One minute held", text)
        self.assertIn("FIXED 0.33", text)
        self.assertIn("Missing 0.365 and 0.370", text)
        self.assertIn("Missing 362 and 363", text)
        self.assertIn(">  0.365", text)
        self.assertIn(">  0.370", text)
        self.c.update(direction="ASC", asc_fraction=.25)
        text = self.screen()
        self.assertIn("blend 25% rising", text)
        self.assertIn("Missing falling 0.365, 0.370", text)
        self.c.update(q=.37, direction="DESC", asc_fraction=0.)
        self.assertIn("Missing 0.370\n", self.screen())

    def test_no_stale_training_or_profile_after_fault(self):
        for x, stale in (({}, False), (self.row, True), ({"sequence": 8}, False)):
            lines = nor14.render(x, stale, self.cache)
            self.assertNotIn("LEARNING", " ".join(lines))
        self.c.update(mode="FROZEN", revision=None, session=None,
                      status="FAULT", error="unavailable pinned NOR14 revision 212")
        self.row["nor12r"].update(source="UNAVAILABLE", reason="FAULT", lap_ns=None)
        text = self.screen()
        self.assertIn("FAULT", text)
        self.assertIn("UNAVAILABLE", text)
        self.assertNotIn("FIXED 0.33", text)
        self.assertNotIn("FROZEN", text)
        self.cache.get.assert_not_called()

    def test_interpolation_preserves_measured_coverage_and_hour_share(self):
        self.info["model"]["curves"]["DESC"] = [node(q=.36), node(q=.375)]
        self.info["model"]["high1"]["curves"]["ASC"] = [node(high1_mv=361), node(high1_mv=364)]
        self.c.update(status="INTERPOLATED", fall_weight=.31)
        self.c["high1"].update(status="INTERPOLATED", fall_weight=.31)
        hour = dict(applied_seconds=100, interpolated_seconds=60, fixed_seconds=40,
                    unavailable_seconds=5, missing_seconds=6)
        self.row["nor12r"].update(source="INTERPOLATED", reason="INTERPOLATED",
                                  fall_weight=.31, lap_buckets={"60_min": hour})
        text = self.screen()
        self.assertIn("INTERPOLATED  Estimated weight 0.310000", text)
        self.assertEqual(text.count("INTERPOLATED  Weight 0.310000"), 2)
        self.assertIn("+  .  .  +", text)
        self.assertIn("APPLIED 100  INTERPOLATED 60  CLAMPED 0  FIXED 40", text)
        self.assertIn("50.0% of timed seconds", text)
        self.assertLessEqual(max(map(len, self.screen(79).splitlines())), 79)

    def test_clamped_predictions_preserve_measured_coverage_and_hour_share(self):
        self.info["model"]["curves"]["DESC"] = [node(q=.36)]
        self.info["model"]["high1"]["curves"]["ASC"] = [node(high1_mv=364)]
        self.c.update(status="CLAMPED", fall_weight=.31)
        self.c["high1"].update(status="CLAMPED", fall_weight=.31)
        hour = dict(applied_seconds=100, interpolated_seconds=40, clamped_seconds=20,
                    fixed_seconds=40, unavailable_seconds=5, missing_seconds=6)
        self.row["nor12r"].update(source="CLAMPED", reason="CLAMPED",
                                  fall_weight=.31, lap_buckets={"60_min": hour})
        text = self.screen()
        self.assertIn("CLAMPED  Using nearest endpoint weight 0.310000", text)
        self.assertEqual(text.count("CLAMPED  Weight 0.310000"), 2)
        self.assertIn("APPLIED 100  INTERPOLATED 40  CLAMPED 20  FIXED 40", text)
        self.assertIn("50.0% of timed seconds", text)
        self.assertIn("APPLIED, INTERPOLATED, CLAMPED", text)
        self.assertNotIn("Missing nearby weights", text)
        self.assertLessEqual(max(map(len, self.screen(79).splitlines())), 79)

    def test_optical_pause_displays_independent_parking_time(self):
        self.info["model"]["curves"] = {"ALL": [node(q=.365)]}
        for reason in ("HEALTH", "PAIRS", "ADC"):
            self.c["gate"].update(reason=reason, pending=False, dwell_s=246)
            self.assertIn("Parked 246/300 s", self.screen(79))
            page = nor14.WeightPage().render(self.row, False, self.cache, 10)
            self.assertIn(reason + "   Parked 246/300 s", page[0])
        self.c["gate"].update(reason="AWAY", dwell_s=0)
        self.assertNotIn("Parked 0/300 s", self.screen(79))

    def test_gates_and_unavailable_inputs(self):
        self.c.update(q=None, status="ADC", direction="STEADY", asc_fraction=None)
        self.c["high1"].update(status="APPLIED", fall_weight=.34, lap_ns=5001.)
        self.row["nor12r"]["reason"] = "ADC"
        for reason, expected in (("DWELL", "300/300"), ("STORAGE_ERROR", "Could not save"),
                                 ("MOVING", "moving"), ("AWAY", "Outside"), ("STALE_FIX", "fresh position")):
            self.c["gate"].update(reason=reason)
            text = self.screen()
            self.assertIn(expected, text)
            self.assertIn("Missing voltage reading", text)
            self.assertIn("Weight 0.340000", text)
            self.assertIn("FIXED 0.33", text)
        self.row["nor12r"] = dict(model="RAW")
        self.assertNotIn("FIXED 0.33", self.screen())

    def test_matched_populations_and_drift(self):
        scores = cal.Comparison()
        ref = dict(raw_ns=5140., lap_ns=5130.)
        for i, error in enumerate((.003, .005)):
            scores.score(ref, 5130.+error, 5130., 5130., 5140., 3600 * i)
            self.info["comparison_seconds"] = scores.summary()
            if not i:
                self.assertIn("3.00           -        3.00           -", self.screen())
        text = self.screen()
        self.assertIn("NOR14-QFI   ClosedQH1FI", text)
        self.assertIn("NOR14-QFI           4.00        1.41        4.12        2.00", text)
        self.assertNotIn("Full minutes", text)
        self.c["comparison"] = scores.summary()
        self.assertIn("Full minutes", self.screen())
        self.assertIn("Single seconds", self.screen())
        self.c.update(matched_seconds=120)
        self.cache.get.return_value = (None, "Loading training details...")
        self.assertIn("Full minutes", self.screen())
        self.assertNotIn("Single seconds", self.screen())

    def test_widths_and_full_domain(self):
        self.info["model"]["curves"]["DESC"] = [node(q=.01), node(q=.99)]
        for width in (79, 92, 93, 94, 110, 120, 160, 193, 210):
            lines = self.screen(width).splitlines()
            self.assertLessEqual(max(map(len, lines)), width)
            self.assertIn("0.010", " ".join(lines))
            self.assertIn("0.990", " ".join(lines))
            self.assertIn("SD", " ".join(lines))
            self.assertTrue(any("   SE" in line for line in lines))

    def test_coverage_counts_repeat_visits_and_hour_share(self):
        grid = self.info["model"]["curves"]
        grid["ASC"] = [node(q=.36), node(q=.365), node(q=.375)]
        grid["ASC"][0]["weight"].update(n=1, sd=None, se=None)
        grid["ASC"][0]["last_wf"] = None
        grid["ASC"][2]["weight"]["n"] = 5
        self.row["nor12r"]["lap_buckets"] = {
            "60_min": dict(applied_seconds=120, fixed_seconds=40,
                           unavailable_seconds=5, missing_seconds=6)}
        text = self.screen()
        self.assertIn("o  +  .  #", text)
        self.assertIn("3 learned     2 repeated", text)
        self.assertIn("75.0% of timed seconds", text)
        self.assertIn("0.300000   0.320000   0.310000", text)
        self.assertNotIn("0.360", text.split("LAST VISIT PER LEVEL")[1])

    def test_new_minute_updates_scores_without_a_revision_change(self):
        cache = self.cache = nor14.ReportCache(Mock())
        cache.report = self.info
        self.info["model"]["curves"]["ASC"] = [node(q=.365)]
        self.c.update(blocks=1, matched_seconds=6)
        with patch("threading.Thread.start") as start:
            text = self.screen()
            start.assert_called_once()
        self.assertIn("0.310000", text)
        self.assertIn("6 matched seconds. Loading", text)
        self.assertNotIn("Single seconds", text)
        self.assertNotIn("Rejected fits 0", text)

    def test_nonblocking_fetch_and_publication_identity(self):
        entered, release = threading.Event(), threading.Event()
        def read():
            entered.set()
            release.wait(2)
            return self.info

        cache = nor14.ReportCache(Mock(side_effect=read))
        self.addCleanup(release.set)
        self.assertIsNone(cache.get(self.c)[0])
        self.assertTrue(entered.wait(1))
        for _ in range(10):
            self.assertIsNone(cache.get(self.c)[0])
        self.assertEqual(cache.read.call_count, 1)
        worker = next(t for t in threading.enumerate() if t.name == "metrics-nor14")
        release.set()
        worker.join(1)
        self.assertIs(cache.get(self.c)[0], self.info)
        self.assertEqual(cache.read.call_count, 1)
        with patch("threading.Thread.start") as start:
            other = dict(self.c, session="next", mode="FROZEN")
            self.assertIsNone(cache.get(other)[0])
            start.assert_called_once()
        for key, value in (("session", "new"), ("mode", "FROZEN"), ("profile", "new"), ("revision", 1)):
            cache.busy = True
            self.assertIsNone(cache.get(dict(self.c, **{key: value}))[0])

    def test_failure_retry_and_mismatched_model(self):
        cache = nor14.ReportCache(Mock(side_effect=[RuntimeError("offline"), self.info]))
        with patch("time.monotonic", return_value=10):
            cache._load(nor14._key(self.c))
            self.assertIn("Retrying", cache.get(self.c)[1])
            self.assertEqual(cache.read.call_count, 1)
        self.info["model"]["revision"] = 1
        cache._load(nor14._key(self.c))
        self.assertIsNone(cache.report)

    def test_read_only_command(self):
        with patch.object(metrics, "send_command", return_value=dict(success=True, payload=self.info)) as read:
            self.assertIs(metrics._training_details(), self.info)
            read.assert_called_once_with(machine="PI", subsystem="PHOTONS", command="NOR14_CAL_INFO",
                                         retries=1, timeout_s=5)

    def test_rise_only_cache_reads_the_exact_background_revision(self):
        background = dict(profile="DracV_341", mode="AUTO", session="learner",
                          revision=16, blocks=3, error=None)
        requested = dict(background, mode="RISE_ONLY")
        model = dict(revision=16, seed=.33)
        ambient = dict(requested, model=model, background=background, seed=0.)
        frozen = dict(ambient, session="pin", revision=4, model=dict(revision=4))
        for current in (ambient, frozen):
            with self.subTest(session=current["session"]):
                cache = nor14.ReportCache(metrics._training_details)
                replies = [dict(success=True, payload=current), dict(success=True, payload=model)]
                with patch.object(metrics, "send_command", side_effect=replies) as read:
                    cache._load(nor14._key(requested))
                    self.assertIs(cache.get(requested)[0]["model"], model)
                    self.assertIs(cache.get(dict(requested, blocks=4))[0]["model"], model)
                    self.assertEqual(read.call_count, 1 if current is ambient else 2)
                    if current is frozen:
                        self.assertEqual(read.call_args.kwargs["args"],
                                         dict(profile="DracV_341", revision="16"))

        # A missing revision cannot be replaced by the campaign pin.
        cache = nor14.ReportCache(metrics._training_details)
        with patch.object(metrics, "send_command", side_effect=[
                dict(success=True, payload=frozen), dict(success=False, message="missing")]):
            cache._load(nor14._key(requested))
            self.assertIsNone(cache.report)

    def test_keyboard_lock_paging_resize_and_clipping(self):
        names = [entry[0] for entry in metrics.READOUTS]
        self.assertEqual(names[names.index("PHOTONS") + 1], "NOR14")
        window = Mock()
        self.info["model"]["curves"] = {"ALL": [node(q=.365)]}
        window.getch.side_effect = [ord("N"), core.curses.KEY_NPAGE, core.curses.KEY_PPAGE,
                                    core.curses.KEY_RESIZE, ord("W"), core.curses.KEY_NPAGE,
                                    core.curses.KEY_PPAGE, core.curses.KEY_HOME, ord("q")]
        window.getmaxyx.return_value = (20, 80)
        with patch.object(metrics, "_TRAINING", self.cache), patch.object(metrics, "_PHOTONS_LIVE_TAP") as tap, \
                patch.object(core, "status_header", return_value="ZPNet"), \
                patch.multiple(core.curses, curs_set=Mock(), use_default_colors=Mock(),
                               can_change_color=Mock(return_value=False), init_pair=Mock(), color_pair=lambda i: i):
            tap.latest.return_value, tap.stale.return_value = self.row, False
            core._main(window)
        body = [c.args[2] for c in window.addstr.call_args_list]
        self.assertEqual(body.count("* ZPNet"), 8)
        weights = body[next(i for i, s in enumerate(body) if s.startswith("NORMALIZATION")):]
        self.assertEqual(sum("Coefficient" in s for s in weights), 4)
        self.assertEqual(sum("> 0.365" in s for s in weights), 3)
        self.assertEqual(sum("NOR14   TRAINING" in s for s in body), 3)
        self.assertTrue(any("NEARBY WEIGHTS" in s for s in body))
        self.assertFalse(any("ERROR" in s or "\0" in s for s in body))
        for call in window.chgat.call_args_list:
            row_no, start, length, _ = call.args
            self.assertLess(row_no, 20)
            self.assertLessEqual(start + length, 79)
            self.assertGreater(length, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
