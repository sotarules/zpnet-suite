"""NOR10 thermal history, handoff and the live SYSTEM-to-Teensy bridge."""
from unittest import TestCase
from unittest.mock import patch

from zpnet.processes.photons import thermal_bridge as thermal


class ThermalDirectionTest(TestCase):
    def test_interpolated_lag_and_blend_use_observation_time(self):
        direction = thermal.ThermalDirection()
        # The 180-second lookback falls between observations at 0 and 2.5.
        for i in range(73):
            t = 2.5 * i
            self.assertEqual(direction.observe(t, 31 + 0.01 * t, (i, i))[1], 0)
        lagged, weight = direction.observe(181, 32.81, (73, 73))
        self.assertAlmostEqual(lagged, 31.01)
        self.assertEqual(weight, 17)
        # Multiple reads of the same two conversions never manufacture samples.
        self.assertEqual(direction.observe(182, 32.81, (73, 73)), (lagged, weight))
        for t in range(183, 241, 3):
            lagged, weight = direction.observe(t, 31 + 0.01 * t, (t, t))
        self.assertEqual(weight, 1000)
        self.assertAlmostEqual(lagged, 31.6)

    def test_plateau_holds_direction_then_blends_on_reversal(self):
        direction = thermal.ThermalDirection()
        for t in range(501):
            temp = 32 + 0.001 * min(250, t)
            lagged, weight = direction.observe(t, temp, (t, t))
        self.assertEqual((lagged, weight), (32.25, 1000))
        for t in range(501, 562):
            _, weight = direction.observe(t, 32.25 - .01 * (t - 500), (t, t))
            if t == 501:
                self.assertEqual(weight, 1000)
            if t == 531:
                self.assertEqual(weight, 500)
        self.assertEqual(weight, 0)

    def test_warm_history_expires_on_gap_or_source_restart(self):
        for t, sequences in ((247, (247, 247)), (241, (241, 1))):
            with self.subTest(t=t, sequences=sequences):
                direction = thermal.ThermalDirection()
                for i in range(241):
                    _, weight = direction.observe(i, 32 + 0.001 * i, (i, i))
                self.assertEqual(weight, 1000)
                self.assertEqual(direction.observe(t, 32.24, sequences), (32.24, 0))


class BridgeTest(TestCase):
    def test_wire_inputs_and_stale_lease(self):
        updates = []
        probe = 0

        def command(*, command, args, **_):
            nonlocal probe
            if command == "THERMAL_PROBE":
                probe += 1
                payload = {"probe": probe, "status": "thermal_probe",
                           "acquisition_id": thermal.NOR10_ACQUISITION_ID}
            else:
                self.assertEqual(command, "THERMAL_UPDATE")
                updates.append(args)
                payload = {"status": "thermal_updated" if args["lease_ms"] else "thermal_hold"}
            return {"success": True, "payload": payload}

        rtd = {"schema": "PT1000_MAX31865_V1", "source": "TEENSY.SPI1.MAX31865",
               "status": "OK", "temperature_c": 33.0, "age_ms": 200,
               "smoothing": {"window_samples": 30}}
        temp = {"schema": "SYNTHETIC_TEMPERATURE_V1", "source": "PI.SYSTEM.TEMPERATURE",
                "model_id": thermal.THERMAL_TEMPERATURE_MODEL_ID, "status": "OK", "age_ms": 200,
                "components": {"environment": {"age_ms": 100}, "rtd": {"age_ms": 200}}}
        timing = {"monotonic": 0}
        bridge = thermal.ThermalBridge(command, lambda: {"rtd": rtd, "temperature": temp,
                                                          "_pi_context_timing": timing})

        def tick(t):
            timing["monotonic"] = t
            temp["temperature_c"] = 32 + 0.001 * t
            for component in temp["components"].values():
                component["sample_sequence"] = t
            return bridge.update()

        with patch.object(thermal.time, "monotonic", side_effect=lambda: timing["monotonic"]):
            for i in range(242):
                self.assertEqual(tick(i), "thermal_updated")
            self.assertEqual(updates[-1]["warm_weight_permille"], 1000)
            self.assertAlmostEqual(float(updates[-1]["lagged_temperature_c"]), 32.061)
            self.assertEqual(updates[-1]["lease_ms"], 2800)
            temp["age_ms"] = 3100
            self.assertEqual(tick(242), "thermal_hold")
            self.assertEqual(float(updates[-1]["temperature_c"]), 0.0)
            self.assertEqual(bridge.direction.sequences, (241, 241))
            temp.update(status="UNAVAILABLE", age_ms=200)
            self.assertEqual(tick(243), "thermal_hold")
            self.assertEqual(bridge.direction.sequences, (241, 241))
            temp["status"] = "OK"
            self.assertEqual(tick(244), "thermal_updated")
            self.assertEqual(updates[-1]["warm_weight_permille"], 1000)
            probe = 0  # Same-Pi Teensy reboot starts a new thermal history.
            self.assertEqual(tick(245), "thermal_updated")
            self.assertEqual(updates[-1]["warm_weight_permille"], 0)
