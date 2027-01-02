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
            core, _dac_lanes={}, _dac_gain_plan=None, _dac_startup_writes=0,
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
        self.assertLessEqual(self.codes[addr] * self.gain[addr], 2 * self.plan.base(
            "ocxo1" if addr == 0x4E else "ocxo2"))
        if self.cut == len(self.trace):
            raise OSError("interrupted I2C operation")

    def startup(self):
        core._dac_lanes = {name: core._DacLaneState(name, addr)
                           for name, addr in zip(cg.LANES, (0x4E, 0x4C))}
        core._dac_hardware_initialized = False
        core._dac_gain_plan = None
        core._dac_startup_writes = 0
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
