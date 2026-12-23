"""Monitor enclosure temperatures without commanding the Auber or fan."""

from unittest import TestCase
from unittest.mock import Mock, patch

from tests.photons_high1_restore_test import current_row
from zpnet.processes.photons import core as photons
from zpnet.processes.pubsub import core as broker
from zpnet.processes.system import core as system
from zpnet.shared import transport
from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE


class PhotonsMonitoringTest(TestCase):
    def test_no_thermal_commands_or_live_fan_state(self):
        for commands in (photons.COMMANDS, photons._HARD_FAILURE_READ_ONLY_COMMANDS,
                         photons._STATS_RESET_ALLOWED_COMMANDS, system.COMMANDS):
            self.assertFalse(any(k.startswith(("HEATER_", "THERMAL_", "FAN_")) for k in commands))
        for report in (photons.cmd_report(None)["payload"], photons.cmd_photons_info(None)["payload"],
                       photons._pi_report_surface()):
            self.assertNotIn("optical_fan", report)

    def test_target_only_changes_reporting_reference(self):
        reference = {"target_c": 30.5, "tolerance_c": 0.25}
        with (patch.object(photons, "_temperature_target") as target,
              patch.object(photons, "send_command") as rpc):
            target.configure.return_value = reference
            reply = photons.COMMANDS["TEMPERATURE_TARGET"](reference)
            target.configure.assert_called_once_with(reference)
            self.assertTrue(reply["success"])
            self.assertEqual(reply["payload"], reference)
            rpc.assert_not_called()

    def test_ingress_and_campaign_retain_sensor_and_dac_observations(self):
        sample = current_row(1, 800)
        sample["photons"]["recovery"] = {"generation": 1}
        with (patch.object(photons, "_fragment_queue") as queue,
              patch.object(photons, "_note_ingress_queue_depth"),
              patch.multiple(photons, _latest_fragment=None, _latest_fragment_received_monotonic=None,
                             _latest_fragment_received_utc=None, _fragments_received=0, _fragments_queued=0)):
            photons.on_photons_fragment(sample)
        received = queue.put_nowait.call_args.args[0]
        self.assertNotIn("_pi_optical_fan", received)
        ingress = received["_pi_ingress"]
        pd = {"source": OPTICAL_TEMPERATURE_SOURCE, "status": "OK", "age_ms": 50,
              "sampled_at_utc": ingress["utc"], "raw_temperature_c": 30.25, "temperature_c": 30.0}
        rtd = {"status": "OK", "age_ms": 100, "sample_sequence": 1, "sampled_at_ms32": 1000,
               "raw_temperature_c": 30.75, "temperature_c": 30.5}
        context = {"environment": {"pd": pd}, "rtd": rtd, "_pi_context_timing": {
            "context_at_utc": ingress["utc"], "round_trip_ms": 0, "monotonic": ingress["monotonic"]}}
        with (patch.object(photons, "_normalizer", photons.Normalizer()),
              patch.object(photons, "_cadence_mark"), patch.object(photons, "_ppb_checkpoint_ingest"),
              patch.object(photons, "_validate_photons_fragment", return_value=(1, 1, 1, sample["photons"]))):
            state, _ = photons._make_photons(received, context, {})
        self.assertEqual(state["temperature_monitor"]["current_c"], 30.25)
        self.assertEqual(state["laser_dac"]["observation_at_utc"], ingress["utc"])
        state.update(campaign=sample["campaign"], stability={}, temperature_stats={})
        for row in (state, photons._lantern_report_from_photons(state)):
            self.assertEqual(row["environment"]["pd"], pd)
            self.assertEqual(row["rtd"], rtd)
            self.assertNotIn("optical_fan", row)

    def test_shutdown_still_suspends_dac_control_and_closes_calibration(self):
        with (patch.object(photons.signal, "signal") as register,
              patch.object(photons, "_nor12") as nor12,
              patch.object(photons, "_calibration") as calibration,
              patch.object(photons, "_campaign_control_ready"),
              patch.object(photons, "_run", side_effect=SystemExit)):
            with self.assertRaises(SystemExit):
                photons.run()
            register.assert_called_once_with(photons.signal.SIGTERM, photons._terminate)
            nor12.suspend.assert_called_once_with("SHUTDOWN")
            calibration.close.assert_called_once_with()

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
