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
from tests.photons_nor14_calibration_test import row
from zpnet.processes.photons import nor14_calibration as cal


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
        self.assertIn("APPLIED  Using learned weight 0.330000", text)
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

    def test_keyboard_lock_paging_resize_and_clipping(self):
        names = [entry[0] for entry in metrics.READOUTS]
        self.assertEqual(names[names.index("PHOTONS") + 1], "NOR14")
        window = Mock()
        window.getch.side_effect = [ord("N"), core.curses.KEY_NPAGE, core.curses.KEY_PPAGE,
                                    core.curses.KEY_RESIZE, ord("q")]
        window.getmaxyx.return_value = (20, 80)
        with patch.object(metrics, "_TRAINING", self.cache), patch.object(metrics, "_PHOTONS_LIVE_TAP") as tap, \
                patch.object(core, "status_header", return_value="ZPNet"), \
                patch.multiple(core.curses, curs_set=Mock(), use_default_colors=Mock(),
                               can_change_color=Mock(return_value=False), init_pair=Mock(), color_pair=lambda i: i):
            tap.latest.return_value, tap.stale.return_value = self.row, False
            core._main(window)
        body = [c.args[2] for c in window.addstr.call_args_list]
        self.assertEqual(body.count("* ZPNet"), 4)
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
