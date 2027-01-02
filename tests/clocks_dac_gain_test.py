"""zt clocks_dac_gain_test — offline DAC register and CLOCKS recovery tests."""
from contextlib import nullcontext
from fractions import Fraction
from pathlib import Path
import sys
from threading import Event
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.clocks import core
from zpnet.shared import clocks_gain as cg


class GainTest(unittest.TestCase):
    def setUp(self):
        state = patch.multiple(
            core, _dac_lanes={}, _dac_gain_plan=None, _dac_profile=None, _dac_startup_writes=0,
            _dac_hardware_initialized=False, _dac_servo_mode="OFF",
            _dac_dither_operator_enabled=True, _dac_control_wakeup=Event(),
            _dac_next_frame_monotonic=0.0, _dac_control_second=0,
            _dac_stats_reset_count=None, _dac_stats_update_count=None,
            _dac_stats_last_sequence=None, _dac_stats_reset_fence_count=None,
            _decay=core.DecayProfiler(), _decay_system_sum={key: Fraction(0) for key in cg.LANES},
        )
        self.addCleanup(state.stop)
        state.start()
        self.plan = cg.GainPlan(cg.MIXED, 20363, 23263)
        self.codes = {0x4E: 20363, 0x4C: 23263}
        self.gain = {0x4E: 2, 0x4C: 2}
        self.trace = []
        self.cut = None
        self.thread = self.mock(core, "_dac_start_control_thread")
        self.mock(core, "open_db", return_value=nullcontext(None))
        self.mock(cg, "load", side_effect=lambda db: self.plan)
        self.retire = self.mock(cg, "replace")
        self.mock(core, "_ad5693r_read_input", side_effect=lambda addr: self.codes[addr])
        self.mock(core, "_ad5693r_write_24", side_effect=self.write)

    def mock(self, parent, attr, **kwargs):
        op = patch.object(parent, attr, **kwargs)
        self.addCleanup(op.stop)
        return op.start()

    def write(self, addr, command, value):
        self.trace.append((addr, command, value))
        if command == 0x30:
            self.assertTrue(0 <= value <= 65535)
            self.codes[addr] = value
        else:
            self.assertEqual(command, 0x40)
            self.assertIn(value, (0, 0x0800))
            self.gain[addr] = 1 + (value >> 11)
        if self.plan.mode == cg.BOTH:
            self.assertEqual(self.gain[addr], 1)
        else:
            self.assertLessEqual(self.codes[addr] * self.gain[addr], 2 * self.plan.base(
                "ocxo1" if addr == 0x4E else "ocxo2"))
        if self.cut == len(self.trace):
            raise OSError("interrupted I2C operation")

    def startup(self):
        core._dac_lanes = {name: core._DacLaneState(name, addr)
                           for name, addr in zip(cg.LANES, (0x4E, 0x4C))}
        core._dac_hardware_initialized = False
        core._dac_gain_plan = None
        core._dac_profile = None
        core._dac_startup_writes = 0
        core._dac_servo_mode = "OFF"
        core._dac_dither_operator_enabled = True
        core._dac_startup()

    def check_mixed(self):
        info = core.cmd_dac_info({"read_inputs": True})["payload"]
        self.assertEqual(self.gain, {0x4E: 1, 0x4C: 2})
        self.assertEqual(info["servo_mode"], "OFF")
        self.assertFalse(info["dither_operator_enabled"])
        self.assertEqual(info["realization_mode"], "STATIC_ROUNDED")
        for name in cg.LANES:
            lane = info[name]
            self.assertEqual(lane["input_code_now"], self.plan.raw(name))
            self.assertEqual(lane["hw_code"], self.plan.raw(name))
            self.assertEqual(lane["desired"], self.plan.base(name))
            self.assertEqual(lane["nominal_v"], 5 * self.plan.base(name) / 65536)
        self.thread.assert_not_called()

    def test_conversion_and_powered_restart(self):
        self.startup()
        self.check_mixed()
        self.assertEqual(self.trace, [(0x4E, 0x40, 0), (0x4E, 0x30, 40726), (0x4C, 0x40, 2048)])
        self.trace.clear()
        self.startup()
        self.check_mixed()
        self.assertFalse(any(cmd == 0x30 for _, cmd, _ in self.trace))

    def test_both_chips_lost_power(self):
        self.codes = {0x4E: 0, 0x4C: 0}
        self.gain = {0x4E: 1, 0x4C: 1}
        self.startup()
        self.check_mixed()

    def test_cut_after_each_write_in_both_directions(self):
        for mode in (cg.MIXED, cg.RETURN):
            self.plan = cg.GainPlan(mode, 20363, 23263)
            for self.cut in range(1, 4):
                self.codes[0x4E] = 20363 if mode == cg.MIXED else 40726
                self.gain[0x4E] = 2 if mode == cg.MIXED else 1
                self.trace.clear()
                with self.assertRaises(OSError):
                    self.startup()
                self.cut = None
                self.startup()
                self.assertEqual(self.gain[0x4E], self.plan.gain("ocxo1"))
                self.assertEqual(self.codes[0x4E], self.plan.raw("ocxo1"))
        self.retire.assert_not_called()
        core._dac_finish_return()
        self.retire.assert_called_once_with(None, self.plan, None)
        self.thread.assert_called_once()
        self.assertIsNone(core._dac_gain_plan)

    def test_mismatch_checks_both_before_writing(self):
        self.codes[0x4C] += 1
        with self.assertRaises(RuntimeError):
            self.startup()
        self.assertFalse(self.trace)

    def test_rollback_readback_failure_never_raises_gain(self):
        self.startup()
        self.plan = cg.GainPlan(cg.RETURN, 20363, 23263)
        with patch.object(core, "_ad5693r_read_input", side_effect=[40726, 23263, 40726]):
            with self.assertRaises(RuntimeError):
                self.startup()
        self.assertEqual(self.gain[0x4E], 1)
        self.retire.assert_not_called()

    def test_no_motion_or_stale_restore(self):
        self.startup()
        self.trace.clear()
        for command, args in ((core.cmd_set_dac, {"dac1": 21000}),
                              (core.cmd_servos, {"mode": "10-MIN"}),
                              (core.cmd_set_dither, {"dither": True}),
                              (core.cmd_dither_enable, {})):
            self.assertFalse(command(args)["success"])
        control = core._dac_control_snapshot()
        control.update(servo_mode="10-MIN", dither_operator_enabled=True)
        control["ocxo1"]["target_code"] = 20362.91
        control["ocxo2"]["target_code"] = 23000
        clocks = {"control": control, "completed_pps_sequence": 51,
                  "stats": {"reset_count": 1, "update_count": 21}}
        core._dac_restore_control_from_clocks(clocks, realize=True)
        proof = core._holistic_restore_expected_probe({"clocks": clocks})
        self.assertEqual(proof["ocxo1_dac"], 20363)
        self.assertEqual(proof["ocxo2_dac"], 23263)
        self.assertFalse(proof["dither_operator_enabled"])
        self.assertEqual(proof["servo_mode"], "OFF")
        self.check_mixed()
        self.assertFalse(self.trace)
        sample = core._dac_process_completed_row(
            {"stats": {"reset_count": 1, "update_count": 22},
             "clockfaces": {"gnss_ns": 52_000_000_000}}, sequence=52)
        self.assertEqual(sample["ocxo1"], 20363)
        self.assertEqual(sample["_dac_welfords"]["ocxo1_dac"]["mean"], 20363)

    def test_reset_recovery_retries_control_if_data_was_accepted(self):
        self.startup()
        self.gain[0x4C], self.codes[0x4C] = 1, 0
        self.cut = len(self.trace) + 1
        with self.assertRaises(OSError):
            core._dac_apply_gain_plan(self.plan, startup=False)
        self.assertFalse(core._dac_lanes["ocxo2"].readback_valid)
        core._dac_apply_gain_plan(self.plan, startup=False)
        self.check_mixed()

    def test_limits(self):
        for a, b in ((0, 42), (32768, 42), (42, 43254), (42, -1), (1.25, 42)):
            with self.assertRaises(ValueError):
                cg.GainPlan(cg.MIXED, a, b)
        self.assertEqual(cg.GainPlan(cg.MIXED, 32767, 43253).raw("ocxo1"), 65534)

    def begin_conversion(self):
        self.plan = cg.GainPlan(cg.CONVERT, 20363, 23263)
        self.codes = {0x4E: 40726, 0x4C: 23263}
        self.gain = {0x4E: 1, 0x4C: 2}
        self.trace.clear()

    def commission(self):
        self.begin_conversion()
        self.startup()
        self.assertEqual(core._dac_gain_plan, self.plan)
        self.thread.assert_not_called()
        self.assertFalse(core.cmd_servos({"mode": "10-MIN"})["success"])
        self.assertFalse(core.cmd_dither_enable()["success"])
        self.assertFalse(core.cmd_set_dac({"dac2": 22222})["success"])
        self.assertEqual(self.gain, {0x4E: 1, 0x4C: 1})
        self.assertEqual(self.codes, {0x4E: 40726, 0x4C: 46526})
        self.assertEqual([item for item in self.trace if item[1] == 0x30],
                         [(0x4C, 0x30, 46526)])
        core._dac_finish_return()
        both = cg.GainPlan(cg.BOTH, 20363, 23263)
        self.retire.assert_called_once_with(None, self.plan, both)
        self.plan = both
        self.thread.assert_called_once()
        self.assertIsNone(core._dac_gain_plan)
        self.trace.clear()

    def restore(self, control):
        clocks = {"control": control, "completed_pps_sequence": 51,
                  "stats": {"reset_count": 1, "update_count": 21}}
        # Cold Alpha recovery arms persistence before restoring the Pi DACs.
        # Its first proof and the subsequent live proof must both accept N+1.
        source = {"clocks": clocks}
        armed = core._holistic_restore_expected_probe(source)
        core._dac_restore_control_from_clocks(clocks, realize=True)
        live = core._holistic_restore_expected_probe(source)
        observed = core._holistic_restore_probe(
            {"clocks": {"control": core._dac_control_snapshot()}})
        for stage, expected in (("armed", armed), ("live", live)):
            for key in ("servo_mode", "dither_operator_enabled", "ocxo1_dac", "ocxo2_dac"):
                self.assertEqual(expected[key], observed[key], f"{stage} {key}")
            self.assertTrue(core._holistic_restore_probe_satisfied(expected, observed))
        core._dac_finish_return()
        return core.cmd_dac_info({"read_inputs": True})["payload"]

    def test_convert_then_enable_normal_controls(self):
        self.commission()
        info = core.cmd_dac_info({"read_inputs": True})["payload"]
        control = core._dac_control_snapshot()
        for view in (info, control):
            self.assertEqual(view["gain_profile"], cg.BOTH)
            self.assertIsNone(view.get("gain_test"))
            self.assertFalse(view["dither_operator_enabled"])
            self.assertEqual(view["servo_mode"], "OFF")
        for name, code in zip(cg.LANES, (20363, 23263)):
            self.assertEqual(info[name]["desired"], code)
            self.assertEqual(control[name]["target_code"], code)
            self.assertEqual(info[name]["hw_code"], 2 * code)
            self.assertEqual(info[name]["input_code_now"], 2 * code)
            self.assertEqual(info[name]["output_gain"], 1)
            self.assertEqual(info[name]["nominal_v"], 5 * code / 65536)
        self.assertTrue(core.cmd_servos({"mode": "10-MIN"})["success"])
        self.assertTrue(core.cmd_dither_enable()["success"])
        self.assertTrue(core.cmd_servos({"mode": "OFF"})["success"])
        self.assertTrue(core.cmd_dither_disable()["success"])
        self.assertFalse(self.trace)

    def test_conversion_interruption_after_each_write(self):
        for cut in range(1, 4):
            with self.subTest(write=cut):
                self.begin_conversion()
                self.cut = cut
                with self.assertRaises(OSError):
                    self.startup()
                self.retire.assert_not_called()
                self.thread.assert_not_called()
                self.cut = None
                self.startup()
                self.assertEqual(self.codes, {0x4E: 40726, 0x4C: 46526})
                self.assertEqual(self.gain, {0x4E: 1, 0x4C: 1})
                self.assertEqual([item for item in self.trace if item[1] == 0x30],
                                 [(0x4C, 0x30, 46526)])
                self.assertEqual(core._dac_gain_plan, self.plan)

    def test_conversion_commit_failure_keeps_lock(self):
        self.begin_conversion()
        self.startup()
        self.retire.side_effect = RuntimeError("lost database connection")
        with self.assertRaises(RuntimeError):
            core._dac_finish_return()
        self.assertEqual(core._dac_gain_plan, self.plan)
        self.assertFalse(core.cmd_servos({"mode": "10-MIN"})["success"])
        self.thread.assert_not_called()
        self.retire.side_effect = None
        self.trace.clear()
        self.startup()
        core._dac_finish_return()
        self.assertFalse(any(cmd == 0x30 for _, cmd, _ in self.trace))
        self.assertIsNone(core._dac_gain_plan)
        self.thread.assert_called_once()

    def test_stale_mixed_checkpoint_after_promotion_and_power_loss(self):
        self.startup()
        old = core._dac_control_snapshot()
        old.pop("gain_profile", None)
        old.update(servo_mode="10-MIN", dither_operator_enabled=True)
        old["ocxo2"]["target_code"] = 23000
        self.commission()
        self.codes = {0x4E: 0, 0x4C: 0}
        self.startup()
        info = self.restore(old)
        self.assertEqual(info["gain_profile"], cg.BOTH)
        self.assertEqual(info["servo_mode"], "OFF")
        self.assertFalse(info["dither_operator_enabled"])
        self.assertEqual(self.codes, {0x4E: 40726, 0x4C: 46526})
        self.codes = {0x4E: 40723, 0x4C: 0}
        self.trace.clear()
        self.startup()
        info = self.restore(old)
        self.assertEqual(info["ocxo1"]["desired"], 20361.5)
        self.assertEqual(info["ocxo2"]["desired"], 23263)
        self.assertEqual([item for item in self.trace if item[1] == 0x30],
                         [(0x4C, 0x30, 46526)])

    def test_production_powered_restart_adopts_odd_register_without_writes(self):
        self.commission()
        control = core._dac_control_snapshot()
        self.codes = {0x4E: 40725, 0x4C: 46529}
        self.startup()
        info = self.restore(control)
        self.assertFalse(any(cmd == 0x30 for _, cmd, _ in self.trace))
        self.assertEqual(info["ocxo1"]["desired"], 20362.5)
        self.assertEqual(info["ocxo2"]["desired"], 23264.5)
        sample = core._dac_process_completed_row(
            {"stats": {"reset_count": 1, "update_count": 22},
             "clockfaces": {"gnss_ns": 52_000_000_000}}, sequence=52)
        for name in cg.LANES:
            self.assertEqual(sample[name], info[name]["desired"])
            self.assertEqual(sample["_dac_welfords"][name + "_dac"]["mean"], sample[name])

    def test_production_cold_restore_uses_new_targets(self):
        self.commission()
        result = core.cmd_set_dac({"dac1": 20361.25, "dac2": 23262.5})
        self.assertTrue(result["success"])
        self.assertEqual(result["payload"]["ocxo1_dac_voltage"], 5 * 20361.5 / 65536)
        self.assertEqual(self.codes, {0x4E: 40723, 0x4C: 46525})
        control = core._dac_control_snapshot()
        self.codes = {0x4E: 0, 0x4C: 0}
        self.trace.clear()
        self.startup()
        info = self.restore(control)
        self.assertEqual(info["ocxo1"]["desired"], 20361.5)
        self.assertEqual(self.codes, {0x4E: 40723, 0x4C: 46525})
        self.assertCountEqual([item for item in self.trace if item[1] == 0x30],
                              [(0x4E, 0x30, 40723), (0x4C, 0x30, 46525)])

    def test_production_servo_static_step_and_dither_frame(self):
        self.commission()
        self.assertTrue(core.cmd_servos({"mode": "10-MIN"})["success"])
        for lane in core._dac_lanes.values():
            core._servo_apply_step(lane, -0.5)
        core._dac_service_static_servo(float("inf"))
        self.assertEqual(self.codes, {0x4E: 40725, 0x4C: 46525})
        self.assertTrue(core.cmd_dither_enable()["success"])
        self.assertTrue(core.cmd_set_dac({"dac1": 20363.25, "dac2": 23263.75})["success"])
        core._dac_begin_dither_frame(100.0)
        core._dac_service_dither_transitions(100.499)
        self.assertEqual(self.codes, {0x4E: 40726, 0x4C: 46527})
        core._dac_service_dither_transitions(100.5)
        self.assertEqual(self.codes, {0x4E: 40727, 0x4C: 46528})
        control = core._dac_control_snapshot()
        self.trace.clear()
        self.startup()
        info = self.restore(control)
        self.assertTrue(info["dither_operator_enabled"])
        self.assertEqual(info["servo_mode"], "10-MIN")
        self.assertEqual(info["ocxo1"]["desired"], 20363.25)
        self.assertEqual(info["ocxo2"]["desired"], 23263.75)
        self.assertFalse(any(cmd == 0x30 for _, cmd, _ in self.trace))
        # The second channel's retained code is 1.5 register steps from its
        # saved dither target, so it takes precedence over the saved fraction.
        self.codes[0x4C] = 46529
        self.startup()
        info = self.restore(control)
        self.assertEqual(info["ocxo1"]["desired"], 20363.25)
        self.assertEqual(info["ocxo2"]["desired"], 23264.5)
        self.assertFalse(any(cmd == 0x30 for _, cmd, _ in self.trace))

    def test_release_holds_last_dither_endpoints_without_writes(self):
        self.commission()
        core.cmd_dither_enable()
        core.cmd_servos({"mode": "10-MIN"})
        core.cmd_set_dac({"dac1": 20363.40, "dac2": 23263.10})
        core._dac_begin_dither_frame(100.0)
        core._dac_service_dither_transitions(100.5)
        self.assertEqual(self.codes, {0x4E: 40727, 0x4C: 46526})
        self.trace.clear()
        core.cmd_servos({"mode": "OFF"})
        core.cmd_dither_disable()
        core._dac_service_dither_transitions(102.0)
        held = core._dac_control_snapshot()
        self.assertEqual(held["ocxo1"]["target_code"], 20363.5)
        self.assertEqual(held["ocxo2"]["target_code"], 23263)
        self.assertFalse(self.trace)
        self.codes = {0x4E: 0, 0x4C: 0}
        self.startup()
        self.restore(held)
        self.assertEqual(self.codes, {0x4E: 40727, 0x4C: 46526})

    def test_missing_profile_checks_both_before_raising_gain(self):
        self.commission()
        self.plan = None
        with self.assertRaisesRegex(RuntimeError, "exceeds 2x limit"):
            self.startup()
        self.assertFalse(self.trace)

    def test_production_symmetric_limits_before_either_write(self):
        for mode in (cg.CONVERT, cg.BOTH):
            with self.assertRaises(ValueError):
                cg.GainPlan(mode, 20363, 32768)
        self.commission()
        for args in ({"dac1": 32768}, {"dac1": 21000, "dac2": 32767.51},
                     {"dac1": 21000, "dac2": float("nan")}):
            self.assertFalse(core.cmd_set_dac(args)["success"])
        self.assertFalse(self.trace)
        self.assertTrue(core.cmd_set_dac({"dac1": 32767.5, "dac2": 32767.5})["success"])
        self.assertEqual(self.codes, {0x4E: 65535, 0x4C: 65535})


if __name__ == "__main__":
    unittest.main(verbosity=2)
