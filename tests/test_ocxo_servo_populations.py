"""Exercise the operator selector through the completed-row DAC decision."""
from fractions import Fraction
from threading import Event
from unittest import TestCase
from unittest.mock import patch

from zpnet.processes.clocks import core


class TestServoPopulations(TestCase):
    def setUp(self):
        self.lanes = {name: core._DacLaneState(name, addr, target_code=20000)
                      for name, addr in (("ocxo1", 1), ("ocxo2", 2))}
        self.enterContext(patch.multiple(
            core, _dac_lanes=self.lanes, _dac_servo_mode="OFF", _dac_control_wakeup=Event(),
            _dac_stats_reset_count=None, _dac_stats_update_count=None, _dac_stats_last_sequence=None,
            _dac_stats_reset_fence_count=None, _dac_control_second=0, _dac_dither_operator_enabled=True,
            _decay=core.DecayProfiler(), _decay_system_sum={name: Fraction(0) for name in self.lanes},
        ))
        self.row = {"stats": {"reset_count": 19, "update_count": 20, "control_eligible": True},
                    "clockfaces": {"gnss_ns": 20_000_000_000}, "raw_cycles": {}}
        for lane, sign in (("ocxo1", 1), ("ocxo2", -1)):
            self.row[lane + "_interval_ns"] = 1_000_000_000 + sign
            self.row["stats"][lane] = {"ppb_buckets": {
                "60_sec": 2 * sign, "10_min": 3 * sign, "60_min": 4 * sign,
                "8_hour": 5 * sign, "24_hour": 6 * sign, "total": 7 * sign}}
            self.row["stats"][lane + "_tau_state"] = {"sample_count": 20}
        for name in ("vclock", *self.lanes):
            self.row["raw_cycles"][name] = {"observed_cycles": 600_000_000}

    def test_command_selects_each_lanes_actual_population(self):
        modes = [("1-SEC", 1, 1), ("60-SEC", 2, 1), ("10-MIN", 3, 1),
                 ("1-HOUR", 4, 6), ("8-HOUR", 5, 48), ("24-HOUR", 6, 144)]
        for seq, (mode, ppb, divisor) in enumerate(modes, 20):
            with self.subTest(mode=mode):
                response = core.cmd_servos({"mode": mode.lower()})
                self.assertEqual(response["payload"]["effective_mode"], mode)
                self.assertFalse(self.lanes["ocxo1"].pacing_pending)
                self.row["stats"]["update_count"] = seq
                obs = core._dac_process_completed_row(self.row, seq)
                self.assertEqual(obs["servo_mode"], mode)
                for name, expected in (("ocxo1", ppb), ("ocxo2", -ppb)):
                    lane = self.lanes[name]
                    self.assertEqual(lane.servo_last_residual, expected)
                    self.assertAlmostEqual(lane.pacing_pending_step,
                                           -(expected - core.SERVO_TARGET_PPB) / (100 * divisor))

    def test_missing_bucket_and_interlock(self):
        core.cmd_servos({"mode": "24-HOUR"})
        del self.row["stats"]["ocxo1"]["ppb_buckets"]["24_hour"]
        self.row["stats"]["ocxo2"]["ppb_buckets"]["24_hour"] = 0.0
        self.row["stats"]["control_eligible"] = False
        core._dac_process_completed_row(self.row, 20)
        self.assertFalse(any(lane.pacing_pending for lane in self.lanes.values()))
        self.row["stats"].update(control_eligible=True, update_count=21)
        core._dac_process_completed_row(self.row, 21)
        self.assertFalse(self.lanes["ocxo1"].pacing_pending)
        self.assertTrue(self.lanes["ocxo2"].pacing_pending)

    def test_restore_24_hour_and_legacy_camp(self):
        core.cmd_servos({"mode": "24-HOUR"})
        saved_control = core._dac_control_snapshot()
        clock = {"control": saved_control, "stats": self.row["stats"], "completed_pps_sequence": 20}
        with patch.object(core, "_dac_next_frame_monotonic", 0.0):
            for saved, expected in (("24-HOUR", "24-HOUR"), ("1-HOUR", "1-HOUR"), ("CAMP", "10-MIN")):
                with self.subTest(saved=saved):
                    core.cmd_servos({"mode": "OFF"})
                    saved_control["servo_mode"] = saved
                    restored = core._dac_restore_control_from_clocks(clock, realize=False)
                    self.assertEqual(restored["control"]["servo_mode"], expected)
        self.assertFalse(core.cmd_servos({"mode": "CAMP"})["success"])
