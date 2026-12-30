"""zt photons_nor12_test — fixed drive, command and RAW paths, in-memory DAC only."""
from pathlib import Path
import copy
import io
from contextlib import nullcontext, redirect_stdout
from types import SimpleNamespace
import sys
import tempfile
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_high1_restore_test import current_row
from tests.photons_voltage_witness import parse_row, print_report, split_epochs
from zpnet.processes.photons import core
from zpnet.processes.photons.laser_dac import (
    LaserDac, STARTUP_DAC_V, WRITE_CONTROL, WRITE_DAC_AND_INPUT, requested_code,
)
from zpnet.processes.photons.nor12 import Nor12Servo, MIN_CODE, MAX_CODE
from zpnet.shared.photons_advisory import advisory
from zpnet.shared.photons_voltage import NOR11_MODEL

FIXED_CODE = requested_code({"volts": STARTUP_DAC_V})


class Loop(unittest.TestCase):
    def setUp(self):
        self.now = self.received = 0.
        self.seq = 0
        self.observations = []
        self.register = FIXED_CODE
        self.log = []
        storage = tempfile.TemporaryDirectory()
        self.addCleanup(storage.cleanup)
        self.hold = Path(storage.name) / "state" / "nor12-hold"
        selected = patch.multiple(
            core, _servo=None, _laser_dac=None, _operational_state={"state": "RUNNING"})
        selected.start()
        self.addCleanup(selected.stop)
        for event in (core._subsystem_lifecycle_known, core._subsystem_enabled, core._campaign_control_ready):
            if not event.is_set():
                event.set()
                self.addCleanup(event.clear)

        self.restart()

    def restart(self, *, before_adoption=None):
        self.dac = core._laser_dac = LaserDac()
        self.dac._read = lambda: self.register
        self.dac._write = self.write
        self.loop = core._servo = Nor12Servo(
            self.dac, core._servo_ready, lambda: self.received, lambda: self.now,
            hold_path=self.hold)
        # Capture expected startup warnings for simulated stop/fault cases.
        with self.assertLogs(level="WARNING") if self.hold.exists() else nullcontext():
            self.loop.restore_hold()
        if before_adoption:
            before_adoption()
        self.loop.startup_dac()

    def write(self, command, code):
        self.assertEqual(command, WRITE_DAC_AND_INPUT)
        self.log.append((self.seq, self.register, code))
        self.register = code

    def command(self, name, ok=True, **args):
        # Exercise the historical fixed policy through the shared drive API.
        reply = core.COMMANDS[name.replace("NOR12_", "SERVO_")](args)
        self.assertEqual(reply["success"], ok, reply)
        return reply.get("payload")

    def arm(self):
        state = self.command("NOR12_START")
        self.assertTrue(state["enabled"])
        self.assertEqual(self.register, FIXED_CODE)
        self.assertEqual(self.tick(hi=330.)["status"], "SETTLING")
        return state

    def tick(self, lo=210., hi=None, age=0., change=None, missing_high=False):
        self.seq += 1
        self.received += 1.
        self.now = self.received + age
        receipt = self.dac.snapshot()
        if hi is None:
            # Independent plant: baseline follows temperature, pulse height follows DAC.
            hi = lo + 145. + 87.35 * (receipt["commanded_dac_v"] - 1.80)
        row = current_row(self.seq, 840, race_cycles=3085 + self.seq % 3)
        row["laser_dac"] = receipt
        data = row["photons"]
        data["science"]["excluded"] = {"count_this_fragment": 0}
        data["race"]["missed_this_fragment"] = 0
        pd = data["pd_out"]
        pd.update(low_sample_count=840, low_acquisition="PRELAUNCH_MEDIAN3_V1")
        for key, mv in (("low", lo), ("high", hi)):
            total = round(mv * 4095 * 840 / 3300)
            val, r = divmod(total, 840)
            pd[key + "_sum_counts"] = total
            pd[key + "_sum_squares_counts"] = (840-r)*val**2 + r*(val+1)**2
            pd[key + "1_mv"] = total / 840 * 3300 / 4095
        data["voltage_normalization"]["high_mv"] = pd["high1_mv"]
        if missing_high:
            pd.update(sample_count=0, high_sum_counts=0, high_sum_squares_counts=0)
            del pd["high1_mv"]
            data["voltage_normalization"]["adc_sample_count"] = 0
            del data["voltage_normalization"]["high_mv"]
        row["pd_out_statistics"] = core._pd_out_statistics(data)
        row["measurement"] = core.Normalizer().measure(row)
        if change:
            change(row)
        before = copy.deepcopy(row)
        result = self.loop.step(row, self.received)
        self.assertEqual(row, before)
        if not change:
            if result:
                row["nor12"] = result
            obs = parse_row(self.seq, "NOR12", row)
            self.observations.append(obs)
            self.assertEqual(obs.adjustment_ns, 0)
            self.assertEqual(obs.raw_ns, obs.published_ns)
        return result

    def test_startup_and_recovery_only_arm_on_fresh_live_data(self):
        with patch.object(self.dac, "_read", wraps=self.dac._read) as read:
            for event in (core._subsystem_lifecycle_known, core._subsystem_enabled,
                          core._campaign_control_ready):
                event.clear()
                try:
                    self.assertEqual(self.tick()["status"], "WAITING")
                    self.command("NOR12_START", ok=False)
                finally:
                    event.set()
            for event in (core._runtime_recovery_hold, core._maintenance_queue_hold,
                          core._stats_reset_in_progress, core._repair_event):
                event.set()
                try:
                    self.assertEqual(self.tick()["status"], "WAITING")
                finally:
                    event.clear()
            with patch.dict(core._operational_state, state="STARTING"):
                self.assertEqual(self.tick()["status"], "WAITING")
            with patch.object(self.loop, "latest", return_value=9999):
                self.assertEqual(self.tick()["status"], "WAITING")
            self.assertEqual(self.tick(age=0.9)["status"], "WAITING")
            read.assert_not_called()
            self.assertEqual(self.tick()["status"], "WARMUP")
            read.assert_called_once()
        for reason in ("RECOVERY", "STATS RESET", "REPAIR", "maintenance"):
            for _ in range(5):
                self.tick()
            self.assertEqual(len(self.loop.pairs), 4)
            self.loop.suspend(reason)
            self.assertFalse(self.loop.enabled)
            self.assertEqual(self.tick()["samples"], 0)
            self.assertTrue(self.loop.enabled)
        self.loop.suspend("SHUTDOWN")
        self.restart()
        self.assertTrue(self.tick()["enabled"])
        self.assertFalse(self.log)
        self.assertFalse(self.hold.exists())

    def test_recovery_during_readback_is_not_a_fault(self):
        def read():
            core._runtime_recovery_hold.set()
            return self.register
        try:
            with patch.object(self.dac, "_read", side_effect=read):
                self.assertEqual(self.tick()["status"], "WAITING")
            self.assertFalse(self.hold.exists())
            self.assertFalse(self.loop.enabled)
        finally:
            core._runtime_recovery_hold.clear()
        self.assertEqual(self.tick()["status"], "WARMUP")
        self.assertFalse(self.log)

    def test_durable_stop_and_override(self):
        self.tick()
        self.command("NOR12_STOP")
        self.loop.suspend("RECOVERY")
        self.restart()
        for _ in range(10):
            self.assertEqual(self.tick()["reason"], "OPERATOR")
        self.assertFalse(self.log)
        self.arm()
        self.assertFalse(self.hold.exists())
        self.command("SET_DAC", volts=1.5)
        self.loop.suspend("SHUTDOWN")
        self.restart()
        for _ in range(10):
            self.assertEqual(self.tick()["reason"], "MANUAL")
        self.assertEqual(len(self.log), 1)
        self.arm()
        self.assertFalse(self.hold.exists())
        self.restart()
        self.assertTrue(self.tick()["enabled"])

    def test_explicit_resume_requires_verified_input(self):
        self.command("NOR12_STOP")
        with patch.object(self.dac, "_read", return_value=0):
            self.command("NOR12_START", ok=False)
        self.assertEqual(self.tick()["status"], "FAULT")
        self.restart()
        self.assertFalse(self.tick()["enabled"])
        self.assertFalse(self.log)

    def test_cold_commission_once_then_fixed_drive(self):
        self.register = 0
        transactions = []
        def write(command, value):
            transactions.append((command, value))
            if command == WRITE_DAC_AND_INPUT:
                self.register = value
        with patch.object(self, "write", new=write):
            self.restart()
            self.loop.startup_dac()
            self.assertTrue(self.tick()["enabled"])
        self.assertEqual(transactions, [(WRITE_DAC_AND_INPUT, 0), (WRITE_CONTROL, 0),
                                       (WRITE_DAC_AND_INPUT, requested_code({"volts": STARTUP_DAC_V}))])

    def test_startup_fault_survives_restart(self):
        with self.assertLogs(level="ERROR"):
            self.restart(before_adoption=lambda: setattr(self.dac, "_read", lambda: -1))
        self.assertEqual(self.tick(hi=330.)["status"], "FAULT")
        self.restart()
        self.assertEqual(self.tick(hi=330.)["reason"], "DAC")
        self.assertFalse(self.log)

    def test_manual_zero_and_early_stop_block_commissioning(self):
        self.command("SET_DAC", code=0)
        self.restart()
        self.assertEqual(self.tick(hi=330.)["reason"], "MANUAL")
        self.assertEqual(self.register, 0)
        self.assertEqual(len(self.log), 1)
        self.hold.unlink()  # simulate a separate fresh install
        self.restart(before_adoption=lambda: self.command("NOR12_STOP"))
        self.assertEqual(self.tick(hi=330.)["reason"], "OPERATOR")
        self.assertEqual(len(self.log), 1)

    def test_unreadable_intent_and_failed_acknowledgement(self):
        self.hold.parent.mkdir()
        self.hold.write_bytes(b"")
        self.restart()
        self.assertEqual(self.tick()["reason"], "STORAGE")
        self.arm()
        with patch.object(self.loop, "_save_hold", side_effect=OSError("disk full")):
            self.command("NOR12_STOP", ok=False)
            self.assertEqual(self.tick()["status"], "FAULT")
            with self.assertLogs(level="ERROR"):
                self.command("SET_DAC", ok=False, volts=1.6)
            self.assertEqual(self.tick()["reason"], "STORAGE")
        self.assertFalse(self.log)

    def test_auto_readback_fault_not_retried(self):
        with patch.object(self.dac, "_read", side_effect=OSError("I2C")) as read:
            with self.assertLogs(level="ERROR"):
                self.assertEqual(self.tick()["status"], "FAULT")
            for _ in range(8):
                self.assertEqual(self.tick()["reason"], "DAC")
            read.assert_called_once()
        self.loop.suspend("RECOVERY")
        self.restart()
        self.assertEqual(self.tick()["status"], "FAULT")
        self.assertFalse(self.log)
        self.arm()

    def test_no_automatic_clamp(self):
        # An explicit resume must not pull an out-of-band manual code into range.
        self.command("SET_DAC", code=MAX_CODE + 1)
        self.command("NOR12_START", ok=False)
        self.assertEqual(self.tick()["reason"], "DAC RANGE")
        self.assertEqual(len(self.log), 1)
        self.assertEqual(self.register, MAX_CODE + 1)

    def test_fixed_headroom_and_crossing(self):
        def light(decision):
            return advisory({"photons": {"voltage_normalization": {"model_id": NOR11_MODEL}},
                             "nor12": decision, "nor12r": {"model": "RAW", "lap_ns": 5145.}})

        self.command("NOR12_START")
        writes = len(self.log)
        self.assertEqual(light(self.tick(hi=260.)), ("green", "RAW"))
        for _ in range(5):
            self.tick(lo=239., hi=381.)
        # Two isolated excursions six seconds apart used to blank ten rows.
        for i in range(12):
            d = self.tick(lo=241. if i % 6 == 0 else 239., hi=381.)
            narrow = i % 6 < 5
            self.assertEqual((d["status"], d["samples"]), ("FIXED", 5))
            self.assertEqual(d["reason"], "RAW")
            self.assertAlmostEqual(d["low5_mv"], 239.4 if narrow else 239., delta=.001)
            self.assertAlmostEqual(d["midpoint_mv"], 310.2 if narrow else 310., delta=.001)
        # Both levels on the same side of threshold, even at ADC rails.
        for lo, hi in ((210., 260.), (271., 381.), (0., 0.), (3300., 3300.)):
            for _ in range(5):
                d = self.tick(lo=lo, hi=hi)
                self.assertEqual((d["status"], d["samples"], light(d)), ("FIXED", 5, ("green", "RAW")))
            self.assertAlmostEqual(d["high5_mv"], hi, delta=.001)
        self.assertEqual(len(self.log), writes)

    def test_rolling_pairs_are_witness_only(self):
        self.command("NOR12_START", ok=False, mode="unknown")
        self.assertEqual(self.arm()["mode"], "rolling")
        self.command("NOR12_START", ok=False, mode="settled")
        info = self.command("NOR12_INFO")
        self.assertEqual((info["mode"], info["max_step_codes"]), ("rolling", 87))
        # Both levels move; MID stays at 271 without changing drive.
        for i in range(6):
            result = self.tick(lo=210. + i, hi=332. - i)
            self.assertEqual(result["mode"], "rolling")
            self.assertFalse(result["step_in_window"])
        self.assertFalse(self.log)
        self.assertAlmostEqual(result["low5_mv"], 213., places=3)
        self.assertAlmostEqual(result["high5_mv"], 329., places=3)
        for hi in (330.2, 329.):  # first in band, then on the opposite side
            result = self.tick(hi=hi)
            self.assertLess(result["error_mv"], -0.25)
            self.assertEqual(result["delta_v"], 0)
        self.assertEqual(self.tick(age=0.9)["reason"], "STALE")
        for _ in range(4):
            self.tick()
        self.assertFalse(self.log)

    def test_witness_keeps_control_modes_separate(self):
        self.arm()
        # Two full windows with -5 and -4 mV midpoint errors.
        for hi in [330.] * 5 + [320.]:
            self.tick(lo=220., hi=hi)
        self.command("NOR12_STOP")
        self.arm()
        self.tick()
        # Historical samples predate mode. No live selector is needed to read them.
        for obs in self.observations[-2:]:
            obs.nor12.pop("mode")
        self.assertEqual([len(g) for g in split_epochs(self.observations)], [7, 2])
        buf = io.StringIO()
        with redirect_stdout(buf):
            print_report(SimpleNamespace(rows=9, campaign="NOR12", show=9),
                         self.observations, 0, [])
        self.assertIn("mode=rolling writes=0", buf.getvalue())
        self.assertIn("mode=settled writes=0", buf.getvalue())
        self.assertIn("mean=-4.5000 RMS=4.5277", buf.getvalue())
        self.assertNotIn("STEP IN WINDOW", buf.getvalue())

    def test_witness_separates_manual_from_feedback(self):
        self.tick()
        self.command("SET_DAC", volts=1.5)
        self.tick()
        self.tick()
        self.arm()
        groups = split_epochs(self.observations)
        self.assertEqual([g[0].servo_mode for g in groups], ["rolling", "paused", "rolling"])
        self.assertEqual([len(g) for g in groups], [1, 2, 1])

    def test_fixed_drive_during_thermal_changes(self):
        self.arm()
        # Worst case for a split cut: the next second still sees the old DAC.
        previous = self.dac.snapshot()["commanded_dac_v"]
        for lo in (210., 206., 213.):
            for _ in range(150):
                hi = lo + 145. + 87.35 * (previous - 1.80)
                previous = self.dac.snapshot()["commanded_dac_v"]
                result = self.tick(lo, hi)
            self.assertEqual(result["status"], "FIXED")
            self.assertFalse(result["step_in_window"])
            self.assertAlmostEqual(result["midpoint_mv"], (hi + lo) / 2, delta=.001)
            self.assertEqual((result["next_code"], result["writes"]), (FIXED_CODE, 0))
        self.assertFalse(self.log)

    def test_resume_from_near_rails_writes_fixed_code_once(self):
        for rail, offset, hi in ((MIN_CODE, 10, 351.), (MAX_CODE, -10, 315.)):
            self.command("SET_DAC", code=rail + offset)
            before = len(self.log)
            self.arm()
            for _ in range(12):
                result = self.tick(hi=hi)
            self.assertEqual(result["status"], "FIXED")
            self.assertFalse(result["step_in_window"])
            self.assertEqual((self.register, len(self.log) - before), (FIXED_CODE, 1))
            self.command("NOR12_STOP")

    def test_automatic_raw_fixed_drive(self):
        self.assertEqual(self.command("NOR12_INFO")["status"], "WAITING")
        self.assertEqual(self.tick()["status"], "WARMUP")
        self.assertTrue(self.loop.enabled)
        self.assertEqual(self.tick()["status"], "SETTLING")
        self.assertEqual(self.command("NOR12_INFO")["max_step_codes"], 87)
        for n in range(1, 5):
            self.assertEqual(self.tick()["samples"], n)
        self.assertFalse(self.log)
        first = self.tick(hi=355.)
        self.assertEqual(first["status"], "FIXED")
        self.assertAlmostEqual(first["midpoint_mv"], (first["high5_mv"] + 210.) / 2, delta=.001)
        self.assertAlmostEqual(first["target_high5_mv"], 330., places=3)
        self.assertEqual((first["delta_v"], first["writes"]), (0, 0))
        self.assertFalse(self.log)
        self.assertFalse(self.hold.exists())
        buf = io.StringIO()
        with redirect_stdout(buf):
            print_report(SimpleNamespace(rows=300, campaign="NOR12", show=5),
                         self.observations, 0, [])
        self.assertIn("NOR12 (RAW) servo:", buf.getvalue())
        self.assertIn("NOR12 FIXED RAW MID=", buf.getvalue())
        self.now += 3
        self.assertEqual(self.command("NOR12_INFO")["reason"], "STALE")

    def test_hold_reset_and_no_replay(self):
        self.arm()
        writes = len(self.log)
        for _ in range(4):
            self.tick()
        self.seq += 1
        self.assertEqual(self.tick()["samples"], 1)
        self.assertEqual(self.tick(age=0.9)["reason"], "STALE")
        self.assertEqual(self.tick(lo=250.)["samples"], 1)
        self.assertEqual(self.tick(hi=260.)["samples"], 2)
        gap = self.tick(change=lambda r: r["pd_out_statistics"].update(low=None))
        self.assertEqual((gap["status"], gap["samples"]), ("FIXED", 0))
        self.assertEqual(self.tick(change=lambda r: r["laser_dac"].update(write_count=3))["reason"], "DAC CHANGED")
        self.assertEqual(self.tick(change=lambda r: r["photons"]["race"].update(
            missed_this_fragment=100))["reason"], "MISSED RETURNS")
        for _ in range(4):
            self.tick()
        self.assertEqual(self.tick(change=lambda r: r["photons"]["stats"].update(reset_count=9))["samples"], 1)
        self.assertEqual(len(self.log), writes)

    def test_mode_manual_stop_and_limits(self):
        self.command("NOR12_START", ok=False, mode="rolling")
        self.command("NOR12_START", ok=False, target=300)
        self.arm()
        for _ in range(5):
            result = self.tick(hi=315.)
        self.assertEqual(result["status"], "FIXED")
        self.assertFalse(self.log)
        self.command("SET_DAC", ok=False, volts=5)
        self.assertTrue(self.loop.enabled)
        self.command("SET_DAC", volts=1.05)
        self.assertFalse(self.loop.enabled)
        self.assertEqual(self.dac.snapshot()["mode"], "MANUAL")
        self.arm()
        for _ in range(5):
            result = self.tick(hi=351.)
        self.assertEqual(result["status"], "FIXED")
        self.command("NOR12_STOP")
        self.assertEqual(self.tick()["status"], "PAUSED")
        self.assertEqual([code for _, _, code in self.log], [MIN_CODE, FIXED_CODE])
        self.assertEqual(self.register, FIXED_CODE)
        self.command("SET_DAC", volts=1.0)
        self.command("NOR12_START", ok=False)
        self.assertEqual(self.register, requested_code({"volts": 1.0}))

    def test_readback_fault_and_restart(self):
        self.arm()
        for _ in range(3):
            self.tick()
        self.register = 0
        with self.assertLogs(level="ERROR"):
            fault = self.tick()
        self.assertEqual(fault["status"], "FAULT")
        self.assertIsNone(fault["next_dac_v"])
        self.assertFalse(self.loop.enabled)
        self.command("NOR12_START", ok=False)
        self.assertFalse(self.log)
        self.assertEqual(self.tick()["status"], "FAULT")
        self.restart()
        self.assertEqual(self.tick(hi=330.)["status"], "FAULT")
        self.assertFalse(self.loop.enabled)
        self.assertFalse(self.log)

    def test_periodic_readback_without_high_adc(self):
        self.arm()
        with patch.object(self.dac, "_read", wraps=self.dac._read) as read:
            for _ in range(9):
                result = self.tick(missing_high=True)
                self.assertEqual((result["status"], result["samples"]), ("FIXED", 0))
                self.assertIsNone(result["high5_mv"])
                self.assertEqual(self.observations[-1].adc_n, 0)
                self.assertEqual(self.observations[-1].races, 840)
            self.assertEqual(read.call_count, 2)
        for n in range(1, 6):
            self.assertEqual(self.tick()["samples"], n)
        self.assertFalse(self.log)

    def test_periodic_readback_freshness_and_fault(self):
        self.arm()
        for _ in range(3):
            self.tick()
        def slow_read():
            self.now += 1.
            return self.register
        with patch.object(self.dac, "_read", side_effect=slow_read):
            self.assertEqual(self.tick()["reason"], "STALE")
        self.assertFalse(self.log)
        for _ in range(4):
            self.tick()
        with patch.object(self.dac, "_read", return_value=1234):
            with self.assertLogs(level="ERROR"):
                self.assertEqual(self.tick()["status"], "FAULT")
        self.assertFalse(self.loop.enabled)
        self.assertFalse(self.log)

    def test_write_failure_does_not_retry(self):
        self.command("SET_DAC", volts=1.5)
        with patch.object(self.dac, "_write", side_effect=OSError("I2C")) as write:
            self.command("NOR12_START", ok=False)
            self.assertEqual(self.tick()["status"], "FAULT")
            self.assertEqual(self.tick()["reason"], "DAC")
            write.assert_called_once()
        self.assertEqual(self.dac.snapshot()["state"], "FAULT")

    def test_no_adjustment_even_on_corrupt_input(self):
        self.arm()
        result = self.tick(change=lambda r: r["photons"]["voltage_normalization"].update(adjustment_ns=1.0))
        self.assertEqual(result["reason"], "NOT RAW")
        self.assertFalse(self.loop.enabled)
        self.assertFalse(self.log)


def main(argv):
    names = argv[1:] or ["Loop"]
    suite = unittest.defaultTestLoader.loadTestsFromNames(names, sys.modules[__name__])
    return int(not unittest.TextTestRunner(stream=sys.stdout, verbosity=2).run(suite).wasSuccessful())


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
