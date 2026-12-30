"""zt system_metrics_test -v — exercise METRICS without hardware, sockets or a DB."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

with patch("threading.Thread.start"):
    from zpnet.metrics import core, readout_blocks as metrics, system


def telemetry(volts):
    rail = dict(label="Battery", volts=volts, amps=500., watts=volts / 2,
                ideal_voltage_v=12., read_ok=True, stale=False)
    return dict(power={"i2c-1": {"0x44": rail}},
                environment=dict(pd=dict(status="OK", temperature_c=30.25)))


class SystemPanel(unittest.TestCase):
    def test_shared_addresses_signed_milliamps_and_independent_watts(self):
        report = telemetry(13.39)
        battery = report["power"]["i2c-1"]["0x44"]
        battery.update(amps=632.50, watts=8.47)
        report["power"]["i2c-2"] = {"0x44": dict(read_ok=True, volts=3.312, amps=-146.25, watts=.49)}
        lines = system.render(report, {}, 139)
        self.assertIn("BATTERY 1/44 13.390 632.50 8.47 12.0", " ".join("\n".join(lines).split()))
        self.assertIn("OCXO1 2/44 3.312 -146.25 0.49", " ".join("\n".join(lines).split()))
        battery.update(stale=True, read_ok=False)
        text = "\n".join(system.render(report, {}, 79))
        self.assertIn("STALE", text)
        self.assertNotIn("13.390", text)
        self.assertNotIn("632.50", text)
        with patch.object(metrics._HEADER_PI, "get", return_value=report), \
                patch.object(metrics._HEADER_TEENSY, "get", return_value={}):
            self.assertIn("BAT: STALE", metrics.status_header())

    def test_raw_temperature_differences_and_stale_sources(self):
        report = telemetry(12)
        report["environment"]["pd"].update(raw_temperature_c=30.125, humidity_pct=42.5)
        report["environment"]["out"] = dict(status="OK", raw_temperature_c=20.)
        report["rtd"] = dict(status="RETIRED", raw_temperature_c=55.)
        text = "\n".join(system.render(report, {}, 120))
        for value in ("30.1250", "30.2500", "42.50", "+10.125°C"):
            self.assertIn(value, text)
        self.assertNotIn("55.0000", text)
        report["environment"]["pd"]["status"] = "STALE"
        text = "\n".join(system.render(report, {}, 120))
        for value in ("30.1250", "30.2500", "42.50", "+10.125°C"):
            self.assertNotIn(value, text)

    def test_limit_history_and_zero_pps_error(self):
        report = telemetry(12)
        report["pi"] = dict(undervoltage_flags=dict(currently_undervolted=False,
                                                   previously_undervolted=True),
                            throttling=dict(currently_throttled=True, previously_throttled=True))
        report["gnss"] = dict(pps_valid=True, discipline=dict(pps_timing_error_ns=0,
                                                             freq_mode_name="FINE_LOCK"))
        lines = system.render(report, {}, 119)
        text = " ".join("\n".join(lines).split())
        self.assertIn("UNDERVOLT PAST", text)
        self.assertIn("THROTTLE ACTIVE", text)
        self.assertIn("PPS OK ERR +0 ns", text)
        colors = {line[i:j].strip(): role for line in lines for i, j, role in getattr(line, "spans", ())}
        self.assertEqual(colors["PAST"], "warning")
        self.assertEqual(colors["ACTIVE"], "error")
        report["gnss"]["announcement"] = dict(source_fresh=False)
        self.assertNotIn("FINE_LOCK", "\n".join(system.render(report, {}, 119)))

    def test_layout_and_lamp_coverage(self):
        report = telemetry(12)
        report["features"] = {"PI": {"SYSTEM": {"POSTGRES": "DOWN"}},
                              "TEENSY": {"CLOCKS": {"STATIC_PREDICTION": "INITIALIZING"}}}
        for width in (79, 99, 116, 119, 129, 155, 210):
            lines = system.render(report, {}, width)
            self.assertLessEqual(max(map(len, lines)), width)
            if width >= 116:
                self.assertLessEqual(len(lines), 25)
            text = "\n".join(lines)
            self.assertRegex(text, "POSTGRES +ANOMALY")
            self.assertRegex(text, "STATIC_PRED +INIT")
            for line in lines:
                for start, end, _ in getattr(line, "spans", ()):
                    self.assertTrue(0 <= start < end <= len(line))


class SystemIntegration(unittest.TestCase):
    def setUp(self):
        self.live = self.enterContext(patch.object(metrics, "_LIVE_CACHE"))
        features = dict(TEENSY=dict(INTERRUPT=dict(OBSERVED_EDGE_AUTHORITY="HOLD")))
        self.live.get.return_value = dict(telemetry(12.25), clocks={}, features=features)
        self.live.age_s.return_value = 4.
        self.enterContext(patch.object(metrics._HEADER_PI, "get", return_value=telemetry(11.75)))
        self.enterContext(patch.object(metrics._HEADER_TEENSY, "get", return_value=dict(cpu_temp_c=43.5)))
        self.rpc = self.enterContext(patch.object(metrics, "send_command"))

    def test_cached_sources_and_stale_readiness(self):
        fresh = "\n".join(metrics.system_readout())
        for field in ("POWER", "BATTERY", "12.25", "BME PD", "OBS_EDGE", "HOLD"):
            self.assertIn(field, fresh)
        self.assertNotIn("CLOCKS STALE", fresh)
        for age in (4.01, None):
            self.live.age_s.return_value = age
            stale = "\n".join(metrics.system_readout())
            self.assertIn("CLOCKS STALE", stale)
            self.assertIn("11.75", stale)
            self.assertNotIn("12.25", stale)
            self.assertNotIn("HOLD", stale)
        self.rpc.assert_not_called()

    def test_unavailable_feed_and_missing_sensors(self):
        self.live.get.return_value = {}
        with patch.object(metrics._HEADER_PI, "get", return_value={}):
            waiting = metrics.system_readout()
            self.assertIn("Waiting for SYSTEM", waiting[0])
        self.assertNotIn("NOMINAL", "\n".join(metrics.system_readout()))

    def test_clocks_no_longer_renders_readiness_grid(self):
        with patch.object(metrics, "_recoverable_status", return_value="NOMINAL") as recovery, \
                patch.object(metrics.last_tempest, "get", return_value=None), \
                patch.object(metrics._PHOTONS_LIVE_TAP, "latest", return_value={}):
            for snapshot in (self.live.get.return_value, {}):
                self.live.get.return_value = snapshot
                text = "\n".join(metrics.clocks_combined_readout())
                self.assertIn("OCXO1", text)
                self.assertNotIn("RECOVERABLE", text)
                self.assertNotRegex(text, r"OBS_EDGE|QTIMER_CNT|CTR32_LINE|PPS/V_AUTH|"
                                          r"ALPHA_EPOCH|DWT_CAL|STATIC_PRED|OCXO_ORIGIN")

            recovery.return_value = "HOLD"
            self.live.get.return_value = dict(telemetry(12.25), clocks={})
            self.assertIn("RECOVERABLE: HOLD", metrics.clocks_combined_readout()[0])

    def test_system_shortcuts_lock_scroll_and_resize(self):
        self.assertEqual(metrics.READOUTS[-1], ("SYSTEM", metrics.system_readout, True))
        for shortcut in "sS":
            with self.subTest(shortcut=shortcut):
                self.exercise_keyboard(shortcut)

    def exercise_keyboard(self, shortcut):
        c = core.curses
        window = Mock()
        window.getmaxyx.return_value = (10, 120)
        keys = iter((ord(shortcut), c.KEY_NPAGE, c.KEY_PPAGE, c.KEY_NPAGE,
                     c.KEY_HOME, c.KEY_RESIZE, ord("q")))
        frames = []

        def getch():
            key = next(keys)
            if key == c.KEY_RESIZE:
                window.getmaxyx.return_value = (8, 42)
            return key

        def capture():
            height, width = window.getmaxyx()
            rows = {call.args[0]: call.args[2] for call in window.addstr.call_args_list}
            self.assertEqual(rows[0], "* ZPNet")
            self.assertLess(max(rows), height)
            self.assertLess(max(map(len, rows.values())), width)
            for call in window.chgat.call_args_list:
                row, start, length, _ = call.args
                self.assertTrue(0 <= start < start + length <= len(rows[row]))
            frames.append(rows[2])
            window.addstr.reset_mock()
            window.chgat.reset_mock()

        window.getch.side_effect = getch
        window.refresh.side_effect = capture
        with patch.object(core, "status_header", return_value="ZPNet"), \
                patch.multiple(c, curs_set=Mock(), use_default_colors=Mock(),
                               can_change_color=Mock(return_value=False), init_pair=Mock(), color_pair=int):
            core._main(window)
        top, down, up, again, home, narrow = frames
        self.assertTrue(top.lstrip().startswith("SYSTEM"))
        self.assertNotEqual(down, top)
        self.assertEqual((up, again, home), (top, down, top))
        self.assertTrue(narrow.lstrip().startswith("SYSTEM"))
        self.rpc.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)
