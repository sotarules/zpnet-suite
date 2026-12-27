"""Regression checks for field Wi-Fi gateway retention and hotspot failover."""

import subprocess
import unittest
from unittest.mock import call, patch

from zpnet.zpnet_choosenet import core


def fix(knots, age=.5):
    return {"success": True, "payload": {"navigation": {"speed_knots": knots, "oldest_age_s": age}}}


class ChoosenetGatewayTests(unittest.TestCase):
    def setUp(self):
        self.gnss = self.enterContext(patch.object(core, "send_command", return_value=fix(0)))

    @patch.object(core.subprocess, "run")
    def test_associated_hotspot_with_gateway_is_healthy_without_internet(self, run):
        run.side_effect = [
            subprocess.CompletedProcess(["iwgetid"], 0, 'wlan0    ESSID:"Galaxy S23"\n'),
            subprocess.CompletedProcess(["ip"], 0, "default via 192.168.43.1 dev wlan0\n"),
        ]
        self.assertTrue(core.wifi_gateway_available())
        self.assertEqual(run.call_args.args[0],
                         ["ip", "-4", "route", "show", "default", "dev", "wlan0"])

    @patch.object(core.subprocess, "run")
    def test_disassociated_hotspot_requires_recovery(self, run):
        run.return_value = subprocess.CompletedProcess(["iwgetid"], 1, "")
        self.assertFalse(core.wifi_gateway_available())
        run.assert_called_once()

    @patch.object(core.subprocess, "run")
    def test_associated_hotspot_without_gateway_requires_recovery(self, run):
        run.side_effect = [
            subprocess.CompletedProcess(["iwgetid"], 0, 'wlan0    ESSID:"Galaxy S23"\n'),
            subprocess.CompletedProcess(["ip"], 0, ""),
        ]
        self.assertFalse(core.wifi_gateway_available())

    @patch.object(core, "run_choosenet")
    @patch.object(core.time, "sleep", side_effect=StopIteration)
    @patch.object(core, "wifi_gateway_available", return_value=True)
    @patch.object(core, "get_ssid", return_value="iPhone")
    def test_healthy_local_network_never_invokes_healer(self, ssid, gateway, sleep, healer):
        with self.assertRaises(StopIteration):
            core.run()
        healer.assert_not_called()
        self.gnss.assert_not_called()
        sleep.assert_called_once_with(core.CHOOSENET_RETRY_INTERVAL_S)

    @patch.object(core, "run_choosenet")
    @patch.object(core.time, "sleep", side_effect=[None, StopIteration])
    @patch.object(core, "wifi_gateway_available", side_effect=[False, True])
    @patch.object(core, "get_ssid", return_value="iPhone")
    def test_transient_route_loss_does_not_bounce_wifi(self, ssid, gateway, sleep, healer):
        with self.assertRaises(StopIteration):
            core.run()
        healer.assert_not_called()
        self.assertEqual(gateway.call_count, 2)
        self.assertEqual(sleep.call_args_list[0].args[0], core.GATEWAY_CONFIRM_DELAY_S)

    @patch.object(core, "run_choosenet", return_value=(False, ""))
    @patch.object(core.time, "sleep", side_effect=[None, StopIteration])
    @patch.object(core, "wifi_gateway_available", side_effect=[False, False])
    @patch.object(core, "get_ssid", return_value="")
    def test_dead_hotspot_invokes_healer_after_confirmation(self, ssid, gateway, sleep, healer):
        with self.assertRaises(StopIteration):
            core.run()
        healer.assert_called_once_with()

    def test_speed_and_age_follow_local_receiver_units(self):
        for knots, age, expected in ((.43, 0, False), (.44, 3, True), (30, 3.01, False),
                                     (30, -1, False), (None, .5, False), (True, 1, False),
                                     (float("nan"), 0, False), (float("inf"), 1, False)):
            with self.subTest(knots=knots, age=age):
                self.gnss.return_value = fix(knots, age)
                self.assertIs(core.moving(), expected)
        self.gnss.assert_called_with(machine="PI", subsystem="GNSS", command="REPORT",
                                     retries=1, timeout_s=1.0)

    def test_motion_on_loss_or_departure_during_confirmation_blocks_selection(self):
        def stop_after_attempt(seconds):
            if seconds == core.CHOOSENET_RETRY_INTERVAL_S:
                raise StopIteration

        for reports in ([fix(20)], [fix(0), fix(20)], [TimeoutError(), fix(20)],
                        [fix(0), {"success": True, "payload": {}}, fix(20)]):
            with (self.subTest(reports=reports), patch.object(core, "get_ssid", return_value="Car"),
                  patch.object(core, "wifi_gateway_available", return_value=False),
                  patch.object(core, "run_choosenet") as heal, patch.object(core, "create_event") as event,
                  patch.object(core.time, "sleep", side_effect=stop_after_attempt) as sleep,
                  self.assertLogs(level="INFO") as logs):
                self.gnss.side_effect = reports
                with self.assertRaises(StopIteration):
                    core.run()
                heal.assert_not_called()
                event.assert_not_called()
                self.assertIn("motion detected", " ".join(logs.output))
                self.assertIn(call(core.GATEWAY_CONFIRM_DELAY_S), sleep.call_args_list)
                sleep.assert_called_with(core.CHOOSENET_RETRY_INTERVAL_S)

    def test_movement_expires_and_parked_recovery_still_emits_success(self):
        self.gnss.side_effect = [fix(20), fix(0), fix(0)]
        with (patch.object(core, "get_ssid", side_effect=["Car", "Home"]),
              patch.object(core, "wifi_gateway_available", return_value=False),
              patch.object(core.time, "sleep", side_effect=[None, None, None, StopIteration]),
              patch.object(core, "run_choosenet", return_value=(True, "connected")) as heal,
              patch.object(core, "create_event") as event, self.assertLogs(level="INFO"),
              self.assertRaises(StopIteration)):
            core.run()
        heal.assert_called_once_with()
        event.assert_called_once_with("CHOOSENET_SUCCESS", dict(
            previous_ssid="Car", new_ssid="Home", script_output="connected"))

    def test_unavailable_or_stale_receiver_does_not_strand_remote_pi(self):
        for report in ({"success": False}, TimeoutError(), RuntimeError(), fix(20, 8.0)):
            self.gnss.side_effect = [report, report]
            with (self.subTest(report=report), patch.object(core, "get_ssid", return_value="Car"),
                  patch.object(core, "wifi_gateway_available", return_value=False),
                  patch.object(core.time, "sleep", side_effect=[None, StopIteration]),
                  patch.object(core, "run_choosenet", return_value=(False, "")) as heal,
                  self.assertLogs(level="WARNING"), self.assertRaises(StopIteration)):
                core.run()
            heal.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
