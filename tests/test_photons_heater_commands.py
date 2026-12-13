"""PI.PHOTONS commands, lifecycle boundaries and SYSTEM cache exchange."""

from threading import Event
from unittest import TestCase
from unittest.mock import Mock, create_autospec, patch

from tests.test_optical_heater_control import reading
from zpnet.processes import processes
from zpnet.processes.photons import core as photons, optical_heater
from zpnet.processes.pubsub import core as broker
from zpnet.processes.system import core as system, temperature
from zpnet.shared import transport


class HeaterCommandsTest(TestCase):
    def setUp(self):
        self.now = 0
        self.heater = optical_heater.OpticalHeater(lambda: self.now)
        self.gpio = Mock()
        with patch.object(optical_heater, "HeaterRelay", return_value=self.gpio):
            self.heater.open()
        self.addCleanup(self.heater.close)
        self.now = 31
        self.target = Mock()
        self.target.settings.return_value = {"target_c": 29.5, "tolerance_c": 0.01}
        self.enabled = Event()
        self.enabled.set()
        self.enterContext(patch.object(photons, "_subsystem_enabled", self.enabled))
        self.enterContext(patch.object(photons, "_heater", self.heater))
        self.enterContext(patch.object(photons, "_temperature_target", self.target))

    def test_setpoint_uses_raw_pd_and_edits_never_arm(self):
        self.assertFalse(photons.cmd_heater_start({})["success"])
        self.heater.observe(reading(1, temp=27), self.now)
        self.target.configure.return_value = self.target.settings.return_value
        with patch.object(photons, "send_command") as rpc:
            self.assertTrue(photons.cmd_temperature_target({"target_c": 29.5})["success"])
            info = photons.cmd_heater_info({})["payload"]
            self.assertFalse(info["armed"])
            self.assertEqual(info["temperature_watchdog"]["sample_sequence"], 1)
            self.assertIsNone(info["temperature_watchdog"]["last_stale_trip"])
            self.assertFalse(photons.cmd_heater_start({"target_c": 32})["success"])
            self.enabled.clear()
            self.assertFalse(photons.cmd_heater_start({})["success"])
            self.enabled.set()
            state = photons.cmd_heater_start({})["payload"]
            self.assertEqual((state["target_c"], state["owner"]), (29.5, "PI.PHOTONS"))
            self.assertTrue(state["relay_on"])
            self.target.configure.return_value = {"target_c": 26, "tolerance_c": 0.5}
            photons.cmd_temperature_target({"tolerance_c": 0.5})
            self.assertTrue(self.heater.snapshot()["relay_on"])
            photons.cmd_temperature_target({"target_c": 26})
            self.assertEqual(self.heater.snapshot()["status"], "HOLD")
            self.target.configure.return_value = {"target_c": 50, "tolerance_c": 0.5}
            self.assertTrue(photons.cmd_temperature_target({"target_c": 50})["success"])
            self.assertFalse(self.heater.snapshot()["armed"])
            rpc.assert_not_called()

    def test_stop_and_info_work_during_acquisition_failure(self):
        self.heater.observe(reading(1), self.now)
        self.assertTrue(photons.cmd_heater_start({})["success"])
        with (patch.object(photons, "_hard_failure_active", return_value=True),
              patch.object(photons, "_stats_reset_in_progress") as reset,
              patch.object(photons, "send_command", side_effect=AssertionError)):
            reset.is_set.return_value = True
            self.assertTrue(photons.COMMANDS["HEATER_STOP"]({})["success"])
            self.assertEqual(photons.COMMANDS["HEATER_INFO"]({})["payload"]["status"], "OFF")
            self.assertFalse(photons.COMMANDS["HEATER_START"]({})["success"])

    def test_poll_uses_local_system_cache_even_without_a_campaign(self):
        def exchange(**kwargs):
            self.assertEqual((kwargs["machine"], kwargs["subsystem"]), ("PI", "SYSTEM_THERMAL"))
            return system.THERMAL_COMMANDS[kwargs["command"]](kwargs["args"])

        send = create_autospec(processes.send_command, side_effect=exchange)
        with (patch.object(temperature.time, "monotonic", return_value=self.now),
              patch.dict(temperature._READINGS, receiver=reading(1)),
              patch.dict(temperature._OBSERVED_AT, receiver=self.now),
              patch.object(temperature, "_PI_HEATER", None)):
            self.heater.poll_once(send)
            self.assertTrue(photons.cmd_heater_start({})["success"])
            self.heater.poll_once(send)
            state = temperature.build_temperature_context()["environment"]["pd"]["heater"]
            self.assertEqual((state["owner"], state["status"]), ("PI.PHOTONS", "HEATING"))
            send.side_effect = TimeoutError("SYSTEM busy")
            with self.assertLogs(level="WARNING"):
                self.heater.poll_once(send)
            self.assertTrue(self.heater.snapshot()["armed"])
            self.assertEqual(self.heater.snapshot()["status"], "PD_FAULT")
            self.gpio.write.assert_called_with(False)

    def test_disable_drops_heat_before_waiting_for_firmware(self):
        self.heater.observe(reading(1), self.now)
        self.assertTrue(photons.cmd_heater_start({})["success"])

        def offline(*args, **kwargs):
            self.gpio.write.assert_called_with(False)
            raise RuntimeError("offline")

        with (patch.object(photons, "_repair_active", return_value=False),
              patch.object(photons, "_hard_failure_active", return_value=True),
              patch.object(photons, "_runtime_recovery_hold", Event()),
              patch.object(photons, "_campaign_control_ready", Event()),
              patch.object(photons, "_enter_maintenance_queue_hold"),
              patch.object(photons, "_leave_maintenance_queue_hold"),
              patch.object(photons, "_request_teensy_subsystem_command", side_effect=offline)):
            reply = photons.cmd_disable({})
        self.assertFalse(reply["success"])
        self.assertIn("offline", reply["message"])
        self.assertFalse(self.heater.snapshot()["armed"])

    def test_exit_drops_output_and_releases_request(self):
        self.heater.observe(reading(1), self.now)
        photons.cmd_heater_start({})
        with (patch.object(photons.signal, "signal") as register,
              patch.object(photons, "_run", side_effect=SystemExit)):
            with self.assertRaises(SystemExit):
                photons.run()
            register.assert_called_once_with(photons.signal.SIGTERM, photons._terminate)
        self.gpio.write.assert_called_with(False)
        self.gpio.close.assert_called_once()

    def test_retired_actuation_never_reaches_the_teensy(self):
        with patch.object(broker, "_wait_for_transport_generation", side_effect=AssertionError):
            for command in ("HEATER_START", "HEATER_TARGET"):
                answer = broker._teensy_rpc_exchange({}, subsystem="PHOTONS", command=command,
                                                       source="PI_RPC")
                self.assertFalse(answer["success"])

    def test_serial_generation_change_before_write_cannot_redirect_request(self):
        port = Mock()
        with (patch.object(transport, "_transport_supervisor_started", True),
              patch.object(transport, "_transport_ready") as ready,
              patch.object(transport, "_transport_ready_generation", 12),
              patch.object(transport, "_ser", port),
              patch.object(transport, "transport_wait_ready", side_effect=AssertionError)):
            ready.is_set.return_value = True
            with self.assertRaisesRegex(RuntimeError, "not ready"):
                transport.transport_send(1, {"command": "REQUEST"}, ready_generation=11)
            port.write.assert_not_called()
