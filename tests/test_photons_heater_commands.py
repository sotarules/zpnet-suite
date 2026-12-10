"""Absolute PHOTONS target, explicit arm, and single-generation actuator delivery."""
from threading import Event
from unittest import TestCase
from unittest.mock import Mock, patch

from zpnet.processes.photons import core as photons
from zpnet.processes.pubsub import core as broker
from zpnet.shared import transport


def firmware(status, **extra):
    armed = status in ("HEATING", "HOLD")
    return {"success": True, "message": "OK", "payload": {
        "schema": "PHOTONS_OPTICAL_HEATER_V1", "status": status,
        "armed": armed, "relay_on": status == "HEATING", **extra}}


class HeaterCommandsTest(TestCase):
    def test_setpoint_delivery_never_arms_and_start_loads_persisted_target(self):
        target = Mock()
        settings = {"target_c": 31.25, "tolerance_c": 0.02}
        target.configure.return_value = target.settings.return_value = target.load.return_value = settings
        changed = Event()
        with (patch.object(photons, "_temperature_target", target),
              patch.object(photons, "_heater_target_changed", changed),
              patch.object(photons, "send_command", return_value=firmware("OFF")) as rpc):
            self.assertTrue(photons.cmd_temperature_target({"tolerance_c": .02})["success"])
            self.assertFalse(changed.is_set())
            self.assertTrue(photons.cmd_temperature_target({"target_c": 31.25})["success"])
            self.assertTrue(changed.is_set())
            rpc.assert_not_called()
            self.assertFalse(photons._heater_target_sync()["payload"]["armed"])
            self.assertFalse(changed.is_set())
            rpc.assert_called_once_with(machine="TEENSY", subsystem="PHOTONS", command="HEATER_TARGET",
                                        args={"target_c": 31.25}, retries=1)
            self.assertFalse(photons.cmd_heater_start({"target_c": 40})["success"])
            rpc.return_value = firmware("HOLD", target_c=31.25)
            self.assertTrue(photons.cmd_heater_start({})["payload"]["armed"])
            target.load.assert_called_once_with()
            self.assertEqual(rpc.call_args.kwargs["command"], "HEATER_START")
            self.assertEqual(rpc.call_args.kwargs["args"], {"target_c": 31.25})

    def test_stop_and_info_work_when_race_acquisition_is_unavailable(self):
        with (patch.object(photons, "_hard_failure_active", return_value=True),
              patch.object(photons, "_stats_reset_in_progress") as reset,
              patch.object(photons, "send_command", return_value=firmware("OFF")) as rpc):
            reset.is_set.return_value = True
            for command in ("HEATER_INFO", "HEATER_STOP"):
                self.assertEqual(photons.COMMANDS[command]({})["payload"]["status"], "OFF")
                self.assertEqual(rpc.call_args.kwargs["command"], command)
            rpc.side_effect = RuntimeError("offline")
            self.assertFalse(photons.COMMANDS["HEATER_INFO"]({})["success"])

    def test_hardware_fault_message_reaches_operator(self):
        reply = firmware("RTD_FAULT", error="RTD_FAULT")
        reply["success"] = False
        with (patch.object(photons, "send_command", return_value=reply),
              patch.object(photons, "_temperature_target") as target):
            target.load.return_value = {"target_c": 29.5}
            answer = photons.cmd_heater_start({})
            self.assertFalse(answer["success"])
            self.assertIn("RTD_FAULT", answer["message"])
            self.assertFalse(answer["payload"]["armed"])

    def test_offline_arm_and_lost_ack_are_never_replayed(self):
        def arm():
            return broker._teensy_rpc_exchange({}, subsystem="PHOTONS", command="HEATER_START",
                                               source="PI_RPC", reply_timeout_s=.001)
        with (patch.object(broker, "_transport_state_snapshot", return_value=(False, 8)) as status,
              patch.object(transport, "transport_diagnostics", return_value={"ready": True, "ready_generation": 12}),
              patch.object(broker, "_wait_for_transport_generation", side_effect=AssertionError),
              patch.object(broker, "transport_send") as send):
            self.assertFalse(arm()["success"])
            send.assert_not_called()
            status.return_value = (True, 8)
            self.assertFalse(arm()["success"])
            self.assertEqual(send.call_count, 1)
            self.assertEqual(send.call_args.kwargs, {"ready_generation": 12})

    def test_serial_generation_change_before_write_cannot_redirect_start(self):
        port = Mock()
        with (patch.object(transport, "_transport_supervisor_started", True),
              patch.object(transport, "_transport_ready") as ready,
              patch.object(transport, "_transport_ready_generation", 12),
              patch.object(transport, "_ser", port),
              patch.object(transport, "transport_wait_ready", side_effect=AssertionError)):
            ready.is_set.return_value = True
            with self.assertRaisesRegex(RuntimeError, "not ready"):
                transport.transport_send(1, {"command": "HEATER_START"}, ready_generation=11)
            port.write.assert_not_called()
