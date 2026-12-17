"""Host-only manual PHOTONS DAC tests. Run with zt photons_dac_resume_test."""
from __future__ import annotations

import sys
from unittest import TestCase, defaultTestLoader, TextTestRunner
from unittest.mock import Mock, call

from zpnet.processes.photons.laser_dac import (
    LaserDac, MAX_CODE, WRITE_DAC_AND_INPUT, WRITE_CONTROL,
    INTERNAL_REFERENCE_GAIN_ONE, requested_code,
)


def fixture(*codes):
    dac = LaserDac()
    dac._read = Mock(side_effect=codes)
    dac._write = Mock()
    return dac


def initial_writes(code):
    return [call(WRITE_DAC_AND_INPUT, 0),
            call(WRITE_CONTROL, INTERNAL_REFERENCE_GAIN_ONE),
            call(WRITE_DAC_AND_INPUT, code)]


class ManualDacTest(TestCase):
    def test_warm_restart_and_reads_leave_code_untouched(self):
        code = requested_code({"volts": "1.7"})
        dac = fixture(code, code, code + 1)
        state = dac.startup(commission=False)  # retained manual setting
        self.assertEqual(state["mode"], "MANUAL")
        self.assertEqual(state["state"], "CONFIGURED")
        self.assertEqual(state["commanded_code"], code)
        self.assertEqual(state["startup_policy"], "RETAINED_LIVE_DAC_INPUT")
        self.assertEqual(state["write_count"], 0)
        self.assertIsNone(state["last_write_at_utc"])
        self.assertEqual(dac.startup(), state)
        self.assertEqual(dac.snapshot(), state)
        self.assertEqual(dac.readback(), state)
        dac._write.assert_not_called()
        updated = dac.set_code(requested_code({"code": str(code + 1)}))
        self.assertEqual(updated["commanded_code"], code + 1)
        self.assertEqual(dac.startup(), updated)
        dac._write.assert_called_once_with(WRITE_DAC_AND_INPUT, code + 1)

    def test_cold_zero_commissions_once(self):
        code = requested_code({"volts": 1.75})
        self.assertEqual(code, 45875)
        dac = fixture(0, code, code)
        state = dac.startup()
        self.assertEqual(state["startup_policy"], "CONFIGURED_STARTUP_VOLTAGE")
        self.assertEqual(state["commanded_code"], code)
        self.assertEqual(state["write_count"], 1)
        self.assertEqual(dac.startup(), state)
        self.assertEqual(dac.readback(), state)
        self.assertEqual(dac._write.call_args_list, initial_writes(code))

    def test_early_command_supersedes_startup(self):
        dac = fixture(0)
        state = dac.set_code(0)
        self.assertEqual(dac.startup(), state)
        self.assertEqual(dac._write.call_args_list, initial_writes(0))
        dac._read.assert_called_once_with()

    def test_unsuitable_readback_never_triggers_commissioning(self):
        for value in (MAX_CODE + 1, -1, None, False, OSError("read failed")):
            with self.subTest(value=value), self.assertLogs(level="ERROR"):
                dac = fixture(value, MAX_CODE)
                fault = dac.startup()
                self.assertEqual(fault["state"], "FAULT")
                self.assertTrue(fault["last_error"])
                self.assertEqual(dac.startup(), fault)
                dac._read.assert_called_once_with()
                dac._write.assert_not_called()
                self.assertEqual(dac.set_code(MAX_CODE)["state"], "CONFIGURED")
                self.assertEqual(dac._write.call_args_list, initial_writes(MAX_CODE))

    def test_failed_verification_never_replays_or_reports_new_setting(self):
        dac = fixture(35000, 35001)
        dac.startup(commission=False)
        with self.assertRaisesRegex(RuntimeError, "readback"):
            dac.set_code(35002)
        self.assertEqual(dac.startup()["state"], "FAULT")
        self.assertEqual(dac.snapshot()["commanded_code"], 35000)
        dac._write.assert_called_once_with(WRITE_DAC_AND_INPUT, 35002)

    def test_readback_mismatch_faults_without_correction(self):
        dac = fixture(MAX_CODE, 0)
        dac.startup(commission=False)
        with self.assertRaisesRegex(RuntimeError, "differs"):
            dac.readback()
        self.assertEqual(dac.startup()["state"], "FAULT")
        dac._write.assert_not_called()

    def test_operator_limits_leave_hardware_untouched(self):
        self.assertEqual(requested_code({"volts": 1.85}), MAX_CODE)
        self.assertEqual(MAX_CODE, 48496)
        for value in (1.850001, -0.00001, float("nan"), float("inf"), True):
            with self.assertRaises(ValueError):
                requested_code({"volts": value})
        dac = fixture()
        for value in (MAX_CODE + 1, -1, True, 0.5):
            with self.assertRaises(ValueError):
                requested_code({"code": value})
            with self.assertRaises(ValueError):
                dac.set_code(value)
        dac._write.assert_not_called()
        dac._read.assert_not_called()


def main(_argv):
    suite = defaultTestLoader.loadTestsFromTestCase(ManualDacTest)
    result = TextTestRunner(stream=sys.stdout).run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
