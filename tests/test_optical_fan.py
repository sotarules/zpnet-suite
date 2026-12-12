"""Pi-only fan commands, kernel PWM, tachometer and observation boundaries."""

from itertools import accumulate
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import MagicMock, Mock, patch

from tests.photons_high1_restore_test import current_row
from zpnet.processes.photons import core, optical_fan as fan
from zpnet.shared.display_format import optical_fan_text
from zpnet.stats import core as stats


def pulses(count, interval_ms=20):
    return [SimpleNamespace(timestamp_ns=i * interval_ms * 1_000_000, line_seqno=i + 1)
            for i in range(count)]


def tach_events(intervals_ns):
    return [SimpleNamespace(timestamp_ns=t, line_seqno=i)
            for i, t in enumerate(accumulate(intervals_ns, initial=0), 1)]


class PwmTest(TestCase):
    def setUp(self):
        root = Path(self.enterContext(TemporaryDirectory()))
        self.chip = root / "fe20c000.pwm" / "pwm" / "pwmchip2"
        self.chip.mkdir(parents=True)
        self.line = self.chip / "pwm1"
        self.mux = self.enterContext(patch.object(fan.subprocess, "check_output",
                                                  return_value="13: a0 pd | hi // GPIO13 = PWM0_1"))
        self.enterContext(patch.object(Path, "glob", return_value=[root / "pwmchip0", self.chip]))
        self.control = fan.OpticalFan()
        self.enterContext(patch.object(core, "_fan", self.control))
        self.enterContext(patch.object(core, "send_command", side_effect=AssertionError))
        self.enterContext(patch.object(core, "_heater", spec=[]))

    def export(self, *_):
        self.line.mkdir()
        for key, value in dict(period="0", duty_cycle="0", enable="0", polarity="normal").items():
            (self.line / key).write_text(value)

    def test_info_never_exports_and_only_channel_one_drives(self):
        info = core.COMMANDS["FAN_INFO"]({})["payload"]
        self.assertEqual((info["pwm_gpio_bcm"], info["tach_gpio_bcm"]), (13, 6))
        self.assertIsNone(info["duty_percent"])
        self.assertIsNone(info["pwm_hz"])
        self.assertFalse((self.chip / "export").exists())
        self.mux.assert_called_once_with(["pinctrl", "get", "13"], text=True, timeout=1)

        with patch.object(fan.time, "sleep", side_effect=self.export):
            self.assertTrue(core.COMMANDS["FAN_SPEED"]({"percent": "25"})["success"])
        self.assertEqual((self.chip / "export").read_text(), "1")
        self.assertEqual((self.line / "period").read_text(), "40000")
        self.assertEqual((self.line / "duty_cycle").read_text(), "10000")
        for percent in (1, 20, 50, 100, 0):
            reply = core.COMMANDS["FAN_SPEED"]({"percent": percent})
            self.assertTrue(reply["success"], reply)
            self.assertEqual(reply["payload"]["pwm_hz"], 25000)
            self.assertEqual((self.line / "duty_cycle").read_text(), str(400 * percent))
            self.assertEqual((self.line / "enable").read_text(), "1")
            self.assertEqual(fan.OpticalFan().control()["duty_percent"], percent)

    def test_invalid_arguments_and_mux_cannot_drive_a_pin(self):
        for args in (None, {}, {"percent": 5, "speed": 5}, *(
                {"percent": value} for value in (-1, 101, "NaN", 5.5, True, None))):
            self.assertFalse(core.COMMANDS["FAN_SPEED"](args)["success"])
        self.mux.assert_not_called()
        self.mux.return_value = "13: ip pd | lo"
        self.assertFalse(core.COMMANDS["FAN_SPEED"]({"percent": 50})["success"])
        self.assertFalse((self.chip / "export").exists())

    def test_preexisting_incompatible_output_is_left_alone(self):
        self.export()
        for key, value in (("period", "1000000"), ("polarity", "inversed")):
            original = (self.line / key).read_text()
            (self.line / key).write_text(value)
            reply = core.COMMANDS["FAN_SPEED"]({"percent": 75})
            self.assertFalse(reply["success"])
            self.assertIsNone(reply["payload"]["duty_percent"])
            self.assertEqual((self.line / key).read_text(), value)
            self.assertEqual((self.line / "duty_cycle").read_text(), "0")
            (self.line / key).write_text(original)

    def test_unconfirmed_write_is_not_reported_as_commanded_duty(self):
        self.export()
        original = Path.write_text

        def skip_duty(path, data):
            if path.name != "duty_cycle":
                return original(path, data)

        with patch.object(Path, "write_text", skip_duty):
            failed = core.COMMANDS["FAN_SPEED"]({"percent": 100})
        self.assertFalse(failed["success"])
        self.assertIn("readback", failed["message"])
        self.assertIsNone(failed["payload"]["duty_percent"])
        self.assertEqual(core.COMMANDS["FAN_INFO"]({})["payload"]["duty_percent"], 0)

    def test_absent_overlay_preserves_tach_feedback(self):
        now = fan.time.monotonic()
        self.control._observe(now - 1, now, pulses(10, 100))
        with patch.object(Path, "glob", return_value=[]):
            info = core.COMMANDS["FAN_INFO"]({})["payload"]
            self.assertIn("dtoverlay=pwm,pin=13,func=4", info["pwm_error"])
            self.assertIsNone(info["pwm_hz"])
            self.assertEqual(info["rpm"], 300)
            for args in ({"percent": 100}, {"percent": 50}, {"percent": 25}, {}):
                reply = core.COMMANDS["FAN_SPEED" if args else "FAN_STOP"](args)
                self.assertFalse(reply["success"])
                self.assertEqual(reply["payload"]["tach_status"], "MEASURED")
                self.assertEqual(reply["payload"]["rpm"], 300)
                self.assertEqual(reply["payload"]["tach_pulses"], 10)
                self.assertIsNone(reply["payload"]["duty_percent"])
        self.mux.assert_not_called()

    def test_rejected_pin_mode_keeps_the_original_sample_time(self):
        self.mux.return_value = "13: ip pd | hi // GPIO13 = input"
        with patch.object(fan.time, "monotonic", return_value=8) as now:
            self.control._observe(6, 7, pulses(48, 21))
            reply = core.COMMANDS["FAN_STOP"]({})
            self.assertFalse(reply["success"])
            self.assertEqual(reply["payload"]["tach_age_ms"], 1000)
            self.assertEqual(reply["payload"]["rpm"], 1428.6)
            now.return_value = 11
            self.assertEqual(self.control.snapshot()["tach_status"], "STALE")
        self.assertFalse((self.chip / "export").exists())

    def test_info_trace_distinguishes_uneven_spacing_from_uniform_speed(self):
        self.export()
        self.control.control(20)
        now = fan.time.monotonic()
        with patch.object(fan.time, "monotonic", return_value=now + 2):
            regular = pulses(11, 97)
            self.control._observe(now, now + 1, regular)
            extra = [SimpleNamespace(timestamp_ns=1_000_000_000 + i * 48_500_000, line_seqno=n)
                     for n, i in enumerate([*range(17), 18, 20], 12)]
            self.control._observe(now + 1, now + 2, extra)
            info = core.COMMANDS["FAN_INFO"]
            self.assertNotIn("tach_trace", self.control.snapshot())
            self.assertNotIn("tach_trace", info({})["payload"])
            with patch.object(Path, "write_text", side_effect=AssertionError):
                result = info({"trace": "15"})["payload"]
            a, b = result["tach_trace"]
            self.assertEqual(a["intervals_ns"], [97_000_000] * 10)
            self.assertEqual(b["intervals_ns"], [48_500_000] * 16 + [97_000_000] * 2)
            self.assertEqual((a["gap_ns"], b["gap_ns"]), (None, 30_000_000))
            self.assertEqual((a["rpm"], a["raw_rpm"]), (309.3, 309.3))
            self.assertEqual((b["rpm"], b["raw_rpm"]), (309.3, 556.7))
            self.assertEqual(b["rpm"], result["rpm"])
            self.assertEqual(info({"trace": 1})["payload"]["tach_trace"], [dict(b, gap_ns=None)])
            self.assertEqual(self.control.control(25, trace=15)["tach_trace"], [])

    def test_trace_limits_expiry_and_restart_after_a_long_window(self):
        for bad in (0, 16, "1.5", True):
            self.assertFalse(core.COMMANDS["FAN_INFO"]({"trace": bad})["success"])
        self.mux.assert_not_called()
        with patch.object(fan.time, "monotonic", return_value=17) as clock:
            for i in range(17):
                self.control._observe(i, i + 1, pulses(1))
            self.assertEqual(len(self.control.snapshot(trace=15)["tach_trace"]), 15)
            clock.return_value = 21
            self.assertEqual(self.control.snapshot(trace=15)["tach_trace"], [])
            self.control._observe(17, 21, pulses(50))
            clock.return_value = 22
            self.control._observe(21, 22, [])
            row, = self.control.snapshot(trace=15)["tach_trace"]
            self.assertEqual((row["tach_pulses"], row["intervals_ns"]), (0, []))

    def test_info_and_stop_remain_available_during_recovery(self):
        self.export()
        self.control.control(100)
        with (patch.object(core, "_hard_failure_active", return_value=True),
              patch.object(core, "_stats_reset_in_progress") as reset):
            reset.is_set.return_value = True
            self.assertFalse(core.COMMANDS["FAN_SPEED"]({"percent": 25})["success"])
            self.assertEqual(core.COMMANDS["FAN_INFO"]({})["payload"]["duty_percent"], 100)
            self.assertTrue(core.COMMANDS["FAN_STOP"]({})["success"])
            self.assertEqual((self.line / "duty_cycle").read_text(), "0")
            self.assertEqual((self.line / "enable").read_text(), "1")


class TachTest(TestCase):
    def test_tach_pin_pull_up_and_single_edge(self):
        gpio, line = MagicMock(), MagicMock()
        chip = gpio.Chip.return_value.__enter__.return_value
        chip.get_info.return_value.num_lines = 54
        chip.get_line_info.return_value.name = "GPIO6"
        with (patch.dict("sys.modules", {"gpiod": gpio, "gpiod.line": line}),
              patch.object(Path, "glob", return_value=[Path("/dev/gpiochip0")])):
            fan._tach_line()
        gpio.LineSettings.assert_called_once_with(
            direction=line.Direction.INPUT, bias=line.Bias.PULL_UP, edge_detection=line.Edge.FALLING)
        chip.request_lines.assert_called_once_with(
            consumer="zpnet-photons-fan", config={6: gpio.LineSettings.return_value}, event_buffer_size=256)

    def test_timestamps_missing_pulses_and_sequence_gap(self):
        self.assertEqual(fan._rpm(pulses(50)), 1500)
        self.assertEqual(fan._rpm(pulses(10, 100)), 300)
        self.assertEqual(fan._rpm([]), 0)
        self.assertIsNone(fan._rpm(pulses(1)))
        self.assertIsNone(fan._rpm(pulses(7)[::2]))

    def test_replay_pi_burst_preserves_the_raw_trace(self):
        # Window 11 at 20% duty. The first 15 gaps span two tach periods.
        intervals = [
            2038912, 39907, 39944, 80018, 14004919, 76481, 14083122, 14078493,
            36667, 40073, 52678256, 3562493, 14081808, 20239764, 59186654,
            97112847, 97216347, 97185144, 97250995, 97278032, 97331901, 97283180,
        ]
        f = fan.OpticalFan()
        end = fan.time.monotonic()
        f._observe(end - 1, end, tach_events(intervals))
        report = f.snapshot()
        self.assertEqual((report["rpm"], report["tach_pulses"]), (308.6, 23))
        self.assertNotIn("raw_rpm", report)
        row, = f.snapshot(trace=1)["tach_trace"]
        self.assertEqual((row["rpm"], row["raw_rpm"]), (308.6, 754.3))
        self.assertEqual(row["intervals_ns"], intervals)

    def test_full_speed_jitter_and_other_real_speeds(self):
        # Synthetic full-speed train bounded by the recorded 100% extrema.
        gaps = [21_011_963, 21_127_684] * 23
        self.assertEqual(fan._rpm(tach_events(gaps)), round(46 * 30e9 / sum(gaps), 1))
        for period in (21_000_000, 33_000_000, 48_500_000, 97_000_000, 230_000_000):
            train = [period] * (1_000_000_000 // period - 1)
            self.assertEqual(fan._rpm(tach_events(train)), round(30e9 / period, 1))
            train[1:2] = [period // 2, period // 2]
            self.assertEqual(fan._rpm(tach_events(train)), round(30e9 / period, 1))

    def test_partial_periods_and_isolated_long_gap(self):
        gaps = [48_500_000] + [97_000_000] * 8 + [48_500_000]
        self.assertEqual(fan._rpm(tach_events(gaps)), 309.3)
        gaps = [100_000_000] * 4 + [200_000_000] + [100_000_000] * 3
        self.assertEqual(fan._rpm(tach_events(gaps)), 300)

    def test_noise_only_and_unresolved_cadence_are_incomplete(self):
        f = fan.OpticalFan()
        for gaps in ([40_000] * 100, [21_000_000, 80_000_000, 320_000_000]):
            end = fan.time.monotonic()
            f._observe(end - 1, end, tach_events(gaps))
            self.assertEqual(f.snapshot()["tach_status"], "INCOMPLETE")
            self.assertIsNone(f.snapshot()["rpm"])

    def test_change_and_stale_windows_do_not_relabel_rpm(self):
        f = fan.OpticalFan()
        with (patch.object(fan, "_pwm", side_effect=lambda p: p),
              patch.object(fan.time, "monotonic", return_value=2) as now):
            f._observe(1, 2, pulses(50))
            self.assertEqual(f.snapshot()["rpm"], 1500)
            self.assertIsNone(f.control(20)["rpm"])
            f._observe(1.5, 2.5, pulses(35))
            self.assertEqual(f.snapshot()["tach_status"], "WAITING")
            now.return_value = 4
            f._observe(3, 4, pulses(10, 100))
            self.assertEqual(optical_fan_text(f.snapshot()), "20% / 300 RPM")
            now.return_value = 8
            f._observe(4, 8, pulses(40, 100))
            self.assertIsNone(f.snapshot()["rpm"])
            self.assertEqual(f.snapshot()["tach_status"], "STALE")
            f._observe(7, 8, [])
            self.assertEqual(optical_fan_text(f.snapshot()), "20% / NO PULSES")

    def test_tach_works_without_pwm_and_releases_on_exit(self):
        f, line = fan.OpticalFan(), MagicMock()
        line.wait_edge_events.side_effect = [True, True, False]
        line.read_edge_events.side_effect = [pulses(50)[:25], pulses(50)[25:]]
        with (patch.object(fan, "_pwm", side_effect=OSError("missing overlay")) as pwm,
              patch.object(fan, "_tach_line") as request,
              patch.object(f._closed, "wait", side_effect=[False, True])):
            request.return_value.__enter__.return_value = line
            f.startup()
            f.close()
        pwm.assert_called_once_with(None)
        request.return_value.__exit__.assert_called_once()
        self.assertEqual(optical_fan_text(f.snapshot()), "PWM FAULT / 1500 RPM")

    def test_no_tach_device_and_failed_pwm_write_remain_distinct(self):
        f = fan.OpticalFan()
        with (patch.object(fan, "_tach_line", side_effect=OSError("busy")),
              patch.object(fan, "_pwm", side_effect=[50, PermissionError("denied")]),
              self.assertLogs(level="ERROR")):
            f._monitor()
            self.assertEqual(optical_fan_text(f.control(50)), "50% / TACH FAULT")
            fault = f.control(0)
            self.assertIsNone(fault["duty_percent"])
            self.assertEqual((fault["tach_error"], fault["pwm_error"]), ("busy", "denied"))
            self.assertIsNone(fault["rpm"])

    def test_publication_freezes_ingress_state_and_phone_expires_it(self):
        f, queue = fan.OpticalFan(), Mock()
        sample = current_row(1, 800)
        with (patch.object(core, "_fan", f), patch.object(core, "_fragment_queue", queue),
              patch.object(core, "_note_ingress_queue_depth"),
              patch.multiple(core, _latest_fragment=None, _latest_fragment_received_monotonic=None,
                             _latest_fragment_received_utc=None, _fragments_received=0, _fragments_queued=0),
              patch.object(fan, "_pwm", side_effect=AssertionError)):
            now = fan.time.monotonic()
            f._observe(now - 1, now, pulses(50))
            core.on_photons_fragment(sample)
            f._observe(now - 1, now, [])
        received = queue.put_nowait.call_args.args[0]
        self.assertNotIn("_pi_optical_fan", sample)
        system = {"environment": {"pd": {}}, "_pi_context_timing": {
            "context_at_utc": received["_pi_ingress"]["utc"], "round_trip_ms": 0,
            "monotonic": received["_pi_ingress"]["monotonic"]}}
        with (patch.object(core, "_cadence_mark"), patch.object(core, "_ppb_checkpoint_ingest"),
              patch.object(core, "_validate_photons_fragment", return_value=(1, 1, 1, sample["photons"]))):
            state, _ = core._make_photons(received, system, {})
        self.assertEqual(state["optical_fan"]["observation_at_utc"], received["_pi_ingress"]["utc"])
        self.assertEqual(state["optical_fan"]["rpm"], 1500)
        state.update(campaign=sample["campaign"], stability={}, temperature_stats={})
        self.assertEqual(core._lantern_report_from_photons(state)["optical_fan"], state["optical_fan"])
        cache = Mock()
        cache.age_s.side_effect = lambda topic: 0 if topic == "PHOTONS" else 10
        cache.get.return_value = state
        with patch.object(stats.last_tempest, "get", return_value=None), \
                patch.object(stats.last_lantern, "get", return_value=None):
            self.assertEqual(stats.snapshot(cache)["optical_fan"], optical_fan_text(state["optical_fan"]))
            cache.age_s.side_effect = None
            cache.age_s.return_value = 10
            self.assertEqual(stats.snapshot(cache)["optical_fan"], "UNAVAILABLE")
