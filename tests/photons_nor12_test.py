"""zt photons_nor12_test — real Pi feedback, command and RAW paths, in-memory DAC only."""
from pathlib import Path
import copy
import io
from contextlib import redirect_stdout
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_high1_restore_test import current_row
from tests.photons_voltage_witness import parse_row, print_report, split_epochs
from zpnet.processes.photons import core
from zpnet.processes.photons.laser_dac import LaserDac, WRITE_DAC_AND_INPUT, requested_code
from zpnet.processes.photons.nor12 import Nor12Servo, MIN_CODE, MAX_CODE, STEP_CODES
from zpnet.shared.photons_advisory import advisory
from zpnet.shared.photons_voltage import NOR11_MODEL, NOR11_ACQUISITION_ID, H10T_MODEL


class Loop(unittest.TestCase):
    def setUp(self):
        self.now = self.received = 0.
        self.seq = 0
        self.observations = []
        self.register = MAX_CODE
        self.log = []
        self.dac = LaserDac()
        self.dac._read = lambda: self.register
        self.dac._write = self.write
        self.dac.startup()
        self.loop = Nor12Servo(self.dac, core._nor12_ready,
                              lambda: self.received, lambda: self.now)
        selected = patch.multiple(
            core, _nor12=self.loop, _laser_dac=self.dac, ACTIVE_LAP_MODEL=NOR11_MODEL,
            ACQUISITION_ID=NOR11_ACQUISITION_ID, _operational_state={"state": "RUNNING"})
        selected.start()
        self.addCleanup(selected.stop)
        for event in (core._subsystem_lifecycle_known, core._subsystem_enabled, core._campaign_control_ready):
            if not event.is_set():
                event.set()
                self.addCleanup(event.clear)

    def write(self, command, code):
        self.assertEqual(command, WRITE_DAC_AND_INPUT)
        self.log.append((self.seq, self.register, code))
        self.register = code

    def command(self, name, ok=True, **args):
        reply = core.COMMANDS[name](args)
        self.assertEqual(reply["success"], ok, reply)
        return reply.get("payload")

    def arm(self, **args):
        state = self.command("NOR12_START", **args)
        self.assertTrue(state["enabled"])
        # Use a healthy first pair even for the simulated rail positions.
        self.assertEqual(self.tick(hi=330.)["status"], "SETTLING")
        return state

    def tick(self, lo=210., hi=None, age=0., change=None):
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

    def test_first_cut_and_motion_interlocks(self):
        def light(decision):
            return advisory({"photons": {"voltage_normalization": {"model_id": NOR11_MODEL}},
                             "nor12": decision})

        self.command("NOR12_START")
        self.assertEqual(light(self.tick(hi=260.)), ("amber", "HOLD: NO CROSS"))
        for _ in range(6):
            blocked = self.tick(lo=245., hi=335.)
            self.assertEqual((blocked["status"], blocked["reason"]), ("HOLD", "LOW HEADROOM"))
            self.assertEqual(light(blocked), ("green", "NOMINAL"))
        for _ in range(4):
            self.assertEqual(self.tick()["status"], "WARMUP")
        self.assertFalse(self.log)
        self.assertEqual(self.tick()["status"], "TRACKING")
        self.assertEqual(light(self.tick(hi=250.)), ("amber", "HOLD: NO CROSS"))
        self.assertEqual(len(self.log), 1)

    def test_rolling_pairs_and_newest_veto(self):
        self.command("NOR12_START", ok=False, mode="unknown")
        self.assertEqual(self.arm()["mode"], "rolling")
        self.command("NOR12_START", ok=False, mode="settled")
        info = self.command("NOR12_INFO")
        self.assertEqual((info["mode"], info["max_step_codes"]), ("rolling", 87))
        # Both levels move; MID stays at 271. Two successive -2 mV HIGH
        # errors each call for -50 codes at 1/12 response, below the cap.
        for i in range(6):
            result = self.tick(lo=210. + i, hi=332. - i)
            self.assertEqual(result["mode"], "rolling")
            self.assertEqual(result["step_in_window"], i == 5)
        self.assertEqual([(seq, code - old) for seq, old, code in self.log], [(6, -50), (7, -50)])
        self.assertAlmostEqual(result["low5_mv"], 213., places=3)
        self.assertAlmostEqual(result["high5_mv"], 329., places=3)
        for hi in (330.2, 329.):  # first in band, then on the opposite side
            result = self.tick(hi=hi)
            self.assertLess(result["error_mv"], -0.25)
            self.assertEqual(result["delta_v"], 0)
        self.assertEqual(self.tick(age=0.9)["reason"], "STALE")
        for _ in range(4):
            self.tick()
        self.assertEqual(len(self.log), 2)

    def test_witness_keeps_control_modes_separate(self):
        self.arm()
        # Two full windows with -5 and -4 mV midpoint errors.
        for hi in [330.] * 5 + [320.]:
            self.tick(lo=220., hi=hi)
        self.command("NOR12_STOP")
        self.arm(mode="settled")
        # No sequence gap, but don't pool these results. Older rows predate mode.
        self.observations[-1].nor12.pop("mode")
        self.tick()
        self.assertEqual([len(g) for g in split_epochs(self.observations)], [7, 2])
        buf = io.StringIO()
        with redirect_stdout(buf):
            print_report(SimpleNamespace(rows=9, campaign="NOR12", show=9),
                         self.observations, 0, [])
        # Newest MID=270 vetoes the second move despite the -4 mV mean error.
        self.assertIn("mode=rolling writes=1", buf.getvalue())
        self.assertIn("mode=settled writes=0", buf.getvalue())
        self.assertIn("mean=-4.5000 RMS=4.5277", buf.getvalue())
        self.assertIn("STEP IN WINDOW", buf.getvalue())

    def test_rolling_delayed_response(self):
        self.arm()
        # Worst case for a split cut: the next second still sees the old DAC.
        previous = self.dac.snapshot()["commanded_dac_v"]
        for lo in (210., 206., 213.):
            for _ in range(150):
                hi = lo + 145. + 87.35 * (previous - 1.80)
                previous = self.dac.snapshot()["commanded_dac_v"]
                result = self.tick(lo, hi)
            self.assertEqual(result["status"], "LOCKED")
            self.assertFalse(result["step_in_window"])
            self.assertLessEqual(abs((hi + lo) / 2 - 270), 0.25)
        self.assertTrue(any(code > old for _, old, code in self.log))
        self.assertTrue(all(MIN_CODE <= code <= MAX_CODE and 0 < abs(code-old) <= 87
                            for _, old, code in self.log))

    def test_rolling_reaches_limits_without_rewriting(self):
        for rail, offset, hi, status in ((MIN_CODE, 10, 351., "LIMIT LOW"),
                                          (MAX_CODE, -10, 315., "LIMIT HIGH")):
            self.command("SET_DAC", code=rail + offset)
            self.arm()
            before = len(self.log)
            for _ in range(12):
                result = self.tick(hi=hi)
            self.assertEqual(result["status"], status)
            self.assertFalse(result["step_in_window"])
            self.assertEqual((self.register, len(self.log) - before), (rail, 1))
            self.command("NOR12_STOP")

    def test_settled_raw_closed_loop(self):
        self.assertIsNone(self.tick())
        self.assertEqual(self.arm(mode="settled")["max_step_codes"], STEP_CODES)
        for n in range(1, 5):
            self.assertEqual(self.tick()["samples"], n)
        self.assertFalse(self.log)
        first = self.tick()
        self.assertEqual(first["status"], "TRACKING")
        self.assertAlmostEqual(first["midpoint_mv"], 282.5, places=3)
        self.assertAlmostEqual(first["target_high5_mv"], 330., places=3)
        self.assertTrue(-0.020 <= first["delta_v"] < 0)
        self.assertEqual(self.tick()["status"], "SETTLING")
        for lo in (210., 206., 213.):
            for _ in range(150):
                result = self.tick(lo)
                if result["status"] == "LOCKED":
                    break
            self.assertEqual(result["status"], "LOCKED")
            self.assertLessEqual(abs(result["error_mv"]), 0.25)
            count = len(self.log)
            for _ in range(10):
                self.assertEqual(self.tick(lo)["status"], "LOCKED")
            self.assertEqual(len(self.log), count)
        self.assertTrue(any(code > old for _, old, code in self.log))
        self.assertTrue(all(MIN_CODE <= code <= MAX_CODE and 0 < abs(old-code) <= STEP_CODES
                            for _, old, code in self.log))
        self.assertTrue(all(b[0]-a[0] >= 6 for a, b in zip(self.log, self.log[1:])))
        buf = io.StringIO()
        with redirect_stdout(buf):
            print_report(SimpleNamespace(rows=300, campaign="NOR12", show=5),
                         self.observations, 0, [])
        self.assertIn("NOR12 (RAW) servo:", buf.getvalue())
        self.assertIn("NOR12 LOCKED MID=", buf.getvalue())
        self.now += 3
        self.assertEqual(self.command("NOR12_INFO")["reason"], "STALE")

    def test_hold_reset_and_no_replay(self):
        self.arm()
        for _ in range(4):
            self.tick()
        self.seq += 1
        self.assertEqual(self.tick()["samples"], 1)
        self.assertEqual(self.tick(age=0.9)["reason"], "STALE")
        self.assertEqual(self.tick(lo=250.)["reason"], "LOW HEADROOM")
        self.assertEqual(self.tick(hi=260.)["reason"], "NO CROSS")
        self.assertEqual(self.tick(change=lambda r: r["pd_out_statistics"].update(low=None))["reason"], "NO PAIR")
        self.assertEqual(self.tick(change=lambda r: r["laser_dac"].update(write_count=3))["reason"], "DAC CHANGED")
        self.assertEqual(self.tick(change=lambda r: r["photons"]["race"].update(
            missed_this_fragment=100))["reason"], "MISSED RETURNS")
        for _ in range(4):
            self.tick()
        self.assertEqual(self.tick(change=lambda r: r["photons"]["stats"].update(reset_count=9))["samples"], 1)
        self.assertFalse(self.log)

    def test_mode_manual_stop_and_limits(self):
        with patch.object(core, "ACTIVE_LAP_MODEL", H10T_MODEL):
            self.command("NOR12_START", ok=False)
        self.command("NOR12_START", ok=False, target=300)
        self.arm()
        for _ in range(5):
            result = self.tick(hi=315.)
        self.assertEqual(result["status"], "LIMIT HIGH")
        self.assertFalse(self.log)
        self.command("SET_DAC", ok=False, volts=5)
        self.assertTrue(self.loop.enabled)
        self.command("SET_DAC", volts=1.05)
        self.assertFalse(self.loop.enabled)
        self.assertEqual(self.dac.snapshot()["mode"], "MANUAL")
        self.arm()
        for _ in range(5):
            result = self.tick(hi=351.)
        self.assertEqual(result["status"], "LIMIT LOW")
        self.command("NOR12_STOP")
        self.assertIsNone(self.tick())
        self.assertEqual(len(self.log), 1)
        self.assertEqual(self.register, MIN_CODE)
        self.command("SET_DAC", volts=1.0)
        self.command("NOR12_START", ok=False)
        self.assertEqual(self.register, requested_code({"volts": 1.0}))

    def test_readback_fault_and_restart(self):
        self.arm()
        for _ in range(4):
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
        fresh = Nor12Servo(self.dac, lambda: True, lambda: self.received)
        self.assertFalse(fresh.info()["enabled"])

    def test_prewrite_freshness_and_readback(self):
        self.arm()
        for _ in range(4):
            self.tick()
        def slow_read():
            self.now += 1.
            return self.register
        with patch.object(self.dac, "_read", side_effect=slow_read):
            self.assertEqual(self.tick()["reason"], "STALE")
        self.assertFalse(self.log)
        for _ in range(4):
            self.tick()
        with patch.object(self.dac, "_read", side_effect=[self.register, 1234]):
            with self.assertLogs(level="ERROR"):
                self.assertEqual(self.tick()["status"], "FAULT")
        self.assertFalse(self.loop.enabled)
        self.assertEqual(len(self.log), 1)
        self.assertNotEqual(self.log[-1][-1], 0)

    def test_write_failure_does_not_retry(self):
        self.arm()
        for _ in range(4):
            self.tick()
        with patch.object(self.dac, "_write", side_effect=OSError("I2C")) as write:
            with self.assertLogs(level="ERROR"):
                self.assertEqual(self.tick()["status"], "FAULT")
            self.tick()
            write.assert_called_once()
        self.assertEqual(self.dac.snapshot()["state"], "FAULT")

    def test_no_adjustment_even_on_corrupt_input(self):
        self.arm()
        result = self.tick(change=lambda r: r["photons"]["voltage_normalization"].update(adjustment_ns=1.0))
        self.assertEqual(result["reason"], "NOT RAW")
        self.assertFalse(self.loop.enabled)
        self.assertFalse(self.log)


def main(argv):
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(Loop)
    return int(not unittest.TextTestRunner(stream=sys.stdout, verbosity=2).run(suite).wasSuccessful())


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
