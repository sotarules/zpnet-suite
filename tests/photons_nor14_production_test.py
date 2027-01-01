"""zt photons_nor14_production_test — exercise the canonical Pi path offline."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_auto_test as automatic
from tests.photons_nor12r_test import buckets
from tests.photons_nor14_calibration_test import row, set_low1
from tests.photons_nor14_site_test import add_navigation
from zpnet.processes.photons import core, nor12r


class Production(unittest.TestCase):
    def setUp(self):
        self.rig = automatic.AutomaticTest()
        self.rig.setUp()
        self.addCleanup(self.rig.doCleanups)
        self.rig.save_profile(201, .33, .36)
        self.rig.boot()
        self.state = core.AnalysisState()
        self.counts = {}
        self.enterContext(patch.multiple(core, _cadence_mark=lambda *args: None,
            _calibration=self.rig.svc, _analysis=self.state,
            _active_campaign=None, _closing_campaigns=[], _latest_photons=None))

    def publish(self, count, temp=30., *, off=False, final=False, low_mv=None):
        for _ in range(count):
            seq = len(self.counts) + 1
            x = row(seq, temp)
            del x["campaign"], x["nor12r"]
            x["environment"] = x["rtd"] = {}
            add_navigation(x, seq)
            x["published_at_utc"] = x["context_timing"]["context_at_utc"]
            x["context_timing"]["fragment_received_at_utc"] = x["published_at_utc"]
            if low_mv is not None:
                set_low1(x, low_mv)
            if off:
                del x["photons"]["nor14"]
                x["nor14_alpha"] = core.nor14_alpha.preview(x["photons"], .33)
            x["pd_out_statistics"] = core._pd_out_statistics(x["photons"])
            saved = self.state.memory()
            x["measurement"] = self.state.normalizer.measure(x)
            self.counts[seq] = 2
            buckets(x, self.counts)
            if core._active_campaign:
                start = core._active_campaign["start_after_sequence"]
                fw = dict(campaign="Field", schema=core.LANTERN_FRAGMENT_SCHEMA,
                    start_after_sequence=start, public_count=seq-start, final=final,
                    stop_after_sequence=seq, stats=dict(lap_count=2*(seq-start), mean_lap_ns=5150.))
                x["campaign"] = core._campaign_decoration_from_firmware(fw, {}, x)
            self.state.populations(x, None)
            x["nor12"] = dict(status="FIXED")
            thermal, scatter = self.state.finish_live(x, saved, None, self.rig.svc)
            self.checkpoint = dict(temperature_rolling=thermal, lap_scatter=scatter,
                                   normalization_state=self.state.normalizer.checkpoint())
            core._latest_photons = x
            self.rig.commit(x)
        return x

    def start(self, model=nor12r.Q_MODEL):
        core._active_campaign = dict(campaign="Field", campaign_id=7, started_at="UTC",
            start_after_sequence=len(self.counts), nor14_pin=self.rig.svc.pin(),
            lap_bookend_window="60_min", lap_model=model)

    def test_rise341_variable_drive(self):
        self.enterContext(patch.multiple(core, _nor14_rise=True, _nor15_enabled=False))
        model = self.rig.svc.loaded
        model["settings"].update(threshold_mv=341, drive="MANUAL", dac=48496)
        model["q_settings"]["threshold_mv"] = 341
        dac = dict(state="CONFIGURED", mode="MANUAL", threshold_mv=341,
                   commanded_code=45220, readback_input_code=45220, write_count=1)
        def capture(seq, temp):
            x = automatic.row(seq, temp)
            x["laser_dac"] = dac.copy()
            return x
        self.enterContext(patch(__name__ + ".row", capture))
        def check():
            x = self.publish(1)
            lap = x["nor12r"]
            self.assertEqual(lap["reason"], "RISE_ONLY", x["nor14_calibration"])
            self.assertEqual(lap["lap_ns"], x["nor14_alpha"]["rise_ns"])
            self.assertEqual((lap["fall_weight"], lap["b_ns"]), (0, 0))
            return x
        check()
        core._nor14_rise = False
        self.assertEqual(self.publish(1)["nor12r"]["reason"], "FAULT")
        core._nor14_rise = True
        dac.update(mode="SERVO_Q", servo_target_q=.400)
        check()
        dac.update(servo_target_q=.430)
        x = check()
        x["servo"] = dict(enabled=True, status="LOCKED", mean_q=.430, samples=30, target_q=.430)
        def drive():
            return core.nor15.readiness(x)["checks"]["LASER_DRIVE"]["status"]
        self.assertEqual(drive(), "NOMINAL")
        x["servo"]["mean_q"] = .45
        self.assertEqual(drive(), "HOLD")
        self.start()
        core._active_campaign["nor14_pin"].update(lap_policy=nor12r.RISE_ONLY,
            rise_drive="SERVO_Q", rise_target_q=.430)
        for code in (36700, 41943, 45220, 48496):
            dac.update(commanded_code=code, readback_input_code=code)
            check()
        dac.update(servo_target_q=.400)
        self.assertIsNone(self.publish(1)["nor12r"]["lap_ns"])
        dac.update(servo_target_q=.430)
        for code in (36699, 48497):
            dac.update(commanded_code=code, readback_input_code=code)
            self.assertIsNone(self.publish(1)["nor12r"]["lap_ns"])
        dac.update(commanded_code=45220, readback_input_code=45221)
        self.assertIsNone(self.publish(1)["nor12r"]["lap_ns"])
        dac.update(readback_input_code=45220, mode="MANUAL", servo_target_q=None)
        self.assertIsNone(self.publish(1)["nor12r"]["lap_ns"])

    def test_rise341_background_learning_and_campaign_pin(self):
        from tests.photons_nor14_calibration_test import set_high1
        self.enterContext(patch.multiple(core, _nor14_rise=True, _nor15_enabled=False,
                                         _campaign_control_gate=lambda action: None))
        dac = dict(state="CONFIGURED", mode="MANUAL", threshold_mv=341,
                   commanded_code=48496, readback_input_code=48496, write_count=1)
        algorithm = "DRACONIAN_V5_PEAK_DESCENT"

        def capture(seq, temp):
            x = automatic.row(seq, temp)
            x["photons"]["core"]["algorithm"] = algorithm
            x.update(schema=core.PHOTONS_SCHEMA, laser_dac=dac.copy())
            high = 427 - 10 * (temp - 30)
            set_high1(x, high)
            set_low1(x, (341 - .380 * high) / (1 - .380))
            return x

        def check_rise(x):
            lap, c = x["nor12r"], x["nor14_calibration"]
            self.assertEqual((c["mode"], lap["source"], lap["reason"]),
                             ("RISE_ONLY", "FIXED", "RISE_ONLY"))
            self.assertEqual((lap["fall_weight"], lap["b_ns"]), (0., 0.))
            self.assertEqual(lap["lap_ns"], x["nor14_alpha"]["rise_ns"])
            return c

        self.enterContext(patch(__name__ + ".row", capture))
        self.enterContext(patch.object(core._laser_dac, "snapshot", return_value=dac))
        select = core.COMMANDS["SET_CALIBRATION"]
        self.publish(1)
        args = dict(profile="DracV_341", site="Peninsula", sensor="q", lap="FIRST_PAIRED")
        self.assertFalse(select(args)["success"])  # Manual DAC
        result = select(dict(profile="DracV2_341", site="Peninsula", sensor="q", lap="5092.38"))
        self.assertTrue(result["success"], result)
        old = self.rig.store.load("DracV2_341")
        dac.update(mode="SERVO_Q", servo_target_q=.380, commanded_code=40347,
                   readback_input_code=40347, write_count=2)
        mismatch = check_rise(self.publish(1))
        self.assertEqual(mismatch["gate"]["reason"], "PROFILE_MISMATCH")

        self.assertFalse(select(dict(args, profile="DracV2_341"))["success"])
        result = select(args)
        self.assertTrue(result["success"], result)
        blank = self.rig.store.load("DracV_341")
        self.assertEqual(blank["reference_policy"], "FIRST_PAIRED")
        self.assertNotIn("target_ns", blank)
        self.assertEqual(blank["settings"]["target_q"], .380)
        self.assertEqual(blank["core_algorithm"], algorithm)
        dac["servo_target_q"] = .400
        self.assertEqual(check_rise(self.publish(1))["gate"]["reason"], "PROFILE_MISMATCH")
        self.assertFalse(select(args)["success"])
        dac["servo_target_q"] = .380
        algorithm = "DRACONIAN_V4_LARGEST_POPULATION"
        self.assertEqual(check_rise(self.publish(1))["gate"]["reason"], "PROFILE_MISMATCH")
        algorithm = blank["core_algorithm"]
        self.publish(150)
        dac.update(commanded_code=40427, readback_input_code=40427, write_count=3)
        self.assertEqual(check_rise(self.publish(150))["gate"]["dwell_s"], 299)
        held = self.publish(60)
        self.assertEqual(check_rise(held)["gate"]["reason"], "LEARNING")
        self.assertTrue(select(args)["success"])  # A retry must preserve the held minute.
        self.publish(59)
        self.assertIsNone(self.rig.store.load("DracV_341")["reference"])
        self.publish(1)
        first = self.rig.store.load("DracV_341")
        ref = first["reference"]
        self.assertEqual(ref["sequence"], held["sequence"])
        self.assertAlmostEqual(ref["lap_ns"], 5140 + .33 * (5100 - 5140))
        self.assertEqual(first["target_ns"], ref["lap_ns"])
        self.assertTrue(first["curves"]["ALL"])
        self.assertTrue(first["high1"]["curves"]["ALL"])
        live = check_rise(self.publish(1))["background"]
        self.assertEqual((live["mode"], live["profile"], live["blocks"]), ("AUTO", "DracV_341", 1))
        self.assertAlmostEqual(live["fixed_ns"], ref["lap_ns"])

        # Move HIGH1 one cell while the campaign owns the first revision.
        self.start()
        core._active_campaign["nor14_pin"].update(lap_policy=nor12r.RISE_ONLY,
            rise_drive="SERVO_Q", rise_target_q=.380)
        pin = core._active_campaign["nor14_pin"].copy()
        self.publish(179, 30.1)
        end = self.publish(1, 30.1, final=True)
        c = check_rise(end)
        self.assertEqual(end["campaign"]["nor14_pin"], pin)
        self.assertEqual(end["nor12r"]["revision"], pin["revision"])
        self.assertEqual(end["campaign"]["nor14_population"]["fixed_seconds"], 180)
        bg = c["background"]
        self.assertGreater(bg["revision"], pin["revision"])
        report = self.rig.store.report(bg["session"])
        self.assertGreater(report["blocks"], 1)
        self.assertEqual((report["q_blocks"], report["high1_blocks"]), (report["blocks"],) * 2)
        info = core.cmd_nor14_cal_info({})["payload"]
        self.assertEqual(info["mode"], "RISE_ONLY")
        for field in ("revision", "q_blocks", "high1_blocks"):
            self.assertEqual(info["background"][field], report[field])
        self.assertEqual(self.rig.store.load("DracV_341")["reference"], ref)
        self.assertEqual(self.rig.store.load("DracV2_341"), old)

        core._active_campaign = None
        self.rig.svc.close()
        self.rig.boot()
        core._calibration = self.rig.svc
        self.rig.svc.restore_lookup(end, self.checkpoint["lap_scatter"])
        resumed = check_rise(self.publish(1))
        self.assertEqual(resumed["gate"]["reason"], "LEARNING")
        self.assertEqual(resumed["background"]["blocks"], 0)
        self.assertEqual(select(args)["payload"]["lap_ns"], ref["lap_ns"])

    def test_commission_415_restart_and_preserve_341(self):
        from contextlib import redirect_stdout
        from io import StringIO
        from tests import photons_commission_415 as commissioning
        from tests.photons_nor14_calibration_test import set_high1
        from zpnet.processes.photons.laser_dac import LaserDac

        self.enterContext(redirect_stdout(StringIO()))
        root = Path(self.enterContext(TemporaryDirectory()))
        now = 0

        def drive():
            dac = LaserDac()
            dac._read = lambda: 42000
            dac._write = lambda cmd, value: None
            servo = core.High1Servo(dac, lambda: True, lambda: now, lambda: now, hold_path=root/"hold")
            return dac, servo

        dac, servo = drive()
        dac.set_code(42000)
        servo.set_threshold(341)
        servo.start("Q", .380)
        self.enterContext(patch.multiple(core, _servo=servo, _laser_dac=dac, _nor14_rise=True,
            _nor15_enabled=False, _NOR14_RISE_PATH=root/"rise", _campaign_control_gate=lambda _: None))

        def capture(seq, temp):
            nonlocal now
            now = seq
            x = automatic.row(seq, temp)
            x["photons"]["core"]["algorithm"] = "DRACONIAN_V5_PEAK_DESCENT"
            x.update(schema=core.PHOTONS_SCHEMA, laser_dac=dac.snapshot())
            high = 427 if servo.target_q == .380 else 421
            set_high1(x, high)
            set_low1(x, (341 - high * servo.target_q) / (1 - servo.target_q))
            x["pd_out_statistics"] = core._pd_out_statistics(x["photons"])
            x["servo"] = servo.step(x, now)
            return x

        self.enterContext(patch(__name__ + ".row", capture))
        self.publish(35)
        at_retarget = []
        def call(name, **args):
            if name == "SERVO_TARGET":
                at_retarget.append(self.rig.store.load("DracV_341"))
            if name == "REPORT":
                return dict(campaign_control_ready=True, latest_photons=core._latest_photons,
                            lantern=dict(active=bool(core._active_campaign), closing_window_count=0))
            result = core.COMMANDS[name](args)
            self.assertTrue(result["success"], (name, result["message"]))
            return result["payload"]

        call("SET_CALIBRATION", profile="DracV_341", site="Peninsula", sensor="high1", lap="FIRST_PAIRED")
        self.publish(425)
        call("NOR14_RISE", enable=0)
        self.publish(1)
        old = self.rig.store.load("DracV_341")
        def advance(seconds):
            self.assertLess(now, 1300)
            self.publish(seconds)

        def restart():
            nonlocal dac, servo
            servo.suspend("SHUTDOWN")
            self.rig.svc.close()
            dac, servo = drive()
            core._laser_dac, core._servo = dac, servo
            saved = core._restore_nor14_rise()
            servo.restore_hold(rise_only=core._nor14_rise, nor14_341=saved == "0")
            self.rig.boot()
            core._calibration = self.rig.svc
            core._startup_photons_dac()

        commissioning.commission("check", call, advance)
        with patch.object(core, "_active_campaign", dict(campaign="Field")):
            with self.assertRaisesRegex(RuntimeError, "LANTERN"):
                commissioning.commission("apply", call, advance)
        self.assertFalse(core._nor14_rise)
        self.assertFalse(core.cmd_servo_target(dict(target_q=.415))["success"])

        def interrupt(seconds):
            advance(seconds)
            if self.rig.svc.profile == "DracV_415":
                raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            commissioning.commission("apply", call, interrupt)
        self.assertFalse(core.cmd_nor14_rise(dict(enable=0))["success"])
        restart()
        self.assertTrue(core._nor14_rise)
        self.assertEqual(servo.target_q, .415)
        self.publish(35)
        commissioning.commission("apply", call, advance)
        new = self.rig.store.load("DracV_415")
        self.assertEqual((new["sensor"], new["settings"]["target_q"]), ("high1", .415))
        self.assertTrue(new["curves"]["ALL"] and new["high1"]["curves"]["ALL"])
        self.assertNotEqual(old["reference"]["sequence"], new["reference"]["sequence"])
        self.assertEqual(self.rig.store.load("DracV_341", old["revision"]), old)
        self.assertEqual(at_retarget, [self.rig.store.load("DracV_341")])
        self.assertEqual(core._restore_nor14_rise(), "0")
        restart()
        self.publish(35)
        self.assertTrue(servo.enabled)
        self.assertEqual((servo.target_q, servo.info()["status"]), (.415, "LOCKED"))
        commissioning.commission("verify", call, advance)
        commissioning.commission("apply", call, advance)
        self.assertEqual(self.rig.store.load("DracV_415", new["revision"]), new)
        self.assertFalse(core.cmd_servo_target(dict(target_q=.380))["success"])
        self.start(nor12r.HIGH1_MODEL)
        pin = core._active_campaign["nor14_pin"]
        self.assertEqual((pin["profile"], pin["sensor"]), ("DracV_415", "high1"))
        frozen = self.publish(1)
        self.assertEqual(frozen["nor14_calibration"]["mode"], "FROZEN")
        self.assertEqual(frozen["nor14_calibration"]["target_q"], .415)
        self.assertEqual(frozen["nor12r"]["revision"], pin["revision"])
        self.assertEqual(frozen["nor12r"]["application"], "APPLIED")
        core._active_campaign = None
        servo.stop()
        with self.assertLogs(level="WARNING"):
            restart()
        self.assertEqual(servo.info()["status"], "PAUSED")
        self.assertFalse(core.cmd_servo_start(dict(mode="Q", target_q=.380))["success"])
        self.assertEqual(call("SERVO_START", mode="Q")["target_q"], .415)
        servo._save_q(.380)
        with self.assertLogs(level="ERROR"):
            restart()
        self.assertEqual((servo.info()["status"], servo.info()["reason"]), ("FAULT", "CONTROL"))
        self.assertFalse(servo.enabled)
        self.assertEqual(self.rig.store.load("DracV_341", old["revision"]), old)
        self.assertEqual(at_retarget, [self.rig.store.load("DracV_341")])

    def test_qfi341_apply_learn_pin_and_recover(self):
        self._exercise_341("q", nor12r.Q_MODEL)

    def test_high1_341_apply_learn_pin_and_recover(self):
        self._exercise_341("high1", nor12r.HIGH1_MODEL)

    def _exercise_341(self, sensor, model_name):
        from tests.photons_nor14_calibration_test import set_high1
        from zpnet.processes.photons.laser_dac import LaserDac
        root = Path(self.enterContext(TemporaryDirectory()))
        dac = LaserDac()
        dac._read = lambda: 40347
        dac._write = lambda cmd, value: None
        dac.set_code(40347)
        servo = core.High1Servo(dac, lambda: True, lambda: 1, hold_path=root/"hold")
        servo.set_threshold(341)
        servo.start("Q", .380)
        db = MagicMock()
        cur = db.return_value.__enter__.return_value.cursor.return_value
        cur.fetchone.side_effect = [None, None, {"id": 7}]
        self.enterContext(patch.multiple(core, _servo=servo, _laser_dac=dac, _nor14_rise=True,
            _nor15_enabled=False, _NOR14_RISE_PATH=root/"rise", open_db=db,
            _campaign_control_gate=lambda action: None, _campaign_start_count=0,
            _last_campaign_transition=None, _request_teensy_campaign_command=lambda *a, **kw: {}))
        algorithm = "DRACONIAN_V5_PEAK_DESCENT"
        drive = {}

        def capture(seq, temp):
            x = automatic.row(seq, temp)
            x["photons"]["core"]["algorithm"] = algorithm
            x.update(schema=core.PHOTONS_SCHEMA, laser_dac={**dac.snapshot(), **drive})
            high = 427 - 10 * (temp - 30)
            q = .380 + .05 * (temp - 30)
            set_high1(x, high)
            set_low1(x, (341 - q * high) / (1 - q))
            return x

        def applied(x, mode):
            lap, c, edge = x["nor12r"], x["nor14_calibration"], x["nor14_alpha"]
            self.assertEqual((c["mode"], lap["model"], lap.get("application")),
                             (mode, model_name, "APPLIED"), c)
            if sensor == "high1":
                self.assertEqual(lap["fall_weight"], c["high1"]["fall_weight"])
                self.assertIsNotNone(c["q_prediction"]["fall_weight"])
            self.assertNotEqual(lap["quality"], "PRIOR")
            self.assertGreater(lap["fall_weight"], 0)
            self.assertAlmostEqual(lap["lap_ns"], edge["rise_ns"] +
                                   lap["fall_weight"] * (edge["fall_ns"] - edge["rise_ns"]))
            return lap

        self.enterContext(patch(__name__ + ".row", capture))
        switch = core.cmd_nor14_rise
        self.publish(1)
        result = core.cmd_set_calibration(dict(profile="DracV_341", sensor="q", lap="FIRST_PAIRED"))
        self.assertTrue(result["success"], result)
        self.publish(1)
        self.assertFalse(switch(dict(enable=0))["success"])  # No measured curve yet.
        self.assertTrue(core._nor14_rise)
        self.publish(420)
        before = self.rig.svc.info()
        with patch.dict(core._latest_photons["nor14_calibration"], q=None):
            self.assertFalse(switch(dict(enable=0))["success"])
        result = switch(dict(enable=0))
        self.assertTrue(result["success"], result)
        self.assertEqual(core._restore_nor14_rise(), "0")
        self.assertFalse(core._nor14_rise)
        self.assertEqual((servo.enabled, servo.target_q), (True, .380))
        self.assertFalse(core.cmd_servo_target(dict(target_q=.400))["success"])
        self.assertFalse(core.cmd_nor14_cal_reset({})["success"])
        self.assertFalse(core.cmd_start(dict(campaign="Field"))["success"])  # Still a rise row.
        db.assert_not_called()
        if sensor == "high1":
            # Promote an active QFI profile offline, keeping the persisted AUTO selection.
            self.assertEqual(self.publish(1)["nor12r"]["model"], nor12r.Q_MODEL)
            self.rig.svc.close()
            old = self.rig.store.load("DracV_341")
            new = automatic.cal.to_high1(old)
            run = SimpleNamespace(profile="DracV_341", token="convert", campaign=[None, 0, None],
                                  mode="HIGH1_CONVERSION")
            self.rig.store.record(run, new, {}, detail=0, changed=True)
            self.rig.boot()
            core._calibration = self.rig.svc
            self.assertFalse(core.cmd_start(dict(campaign="StaleQ"))["success"])
            db.assert_not_called()
        first = self.publish(1)
        applied(first, "AUTO")
        if sensor == "high1":
            self.assertEqual(first["nor12r"]["revision"], old["revision"] + 1)
            self.assertEqual(self.rig.store.load("DracV_341", old["revision"]), old)
            before = self.rig.svc.info()
        self.assertEqual(first["lap_scatter"]["windows"]["60_sec"]["n"], 1)
        if sensor == "high1":
            with patch.dict(first["nor14_calibration"]["high1"], high1_mv=None):
                self.assertFalse(switch(dict(enable=0))["success"])
            self.assertTrue(switch(dict(enable=0))["success"])
            self.publish(300)  # Fresh service dwell after the offline conversion.
        prior = self.publish(179, 30.1)
        lap = applied(prior, "AUTO")
        self.assertNotAlmostEqual(lap["fall_weight"], .33)
        report = core.cmd_nor14_cal_info({})["payload"]
        self.assertEqual(report["session"], before["session"])
        for key in ("q_blocks", "high1_blocks"):
            self.assertGreater(report[key], before[key])
        reply = core.cmd_start(dict(campaign="Field"))
        self.assertTrue(reply["success"], reply)
        master = json.loads(cur.execute.call_args.args[1][-1])
        pin = master["nor14_pin"]
        self.assertEqual((pin["sensor"], pin["revision"]), (sensor, report["revision"]))
        self.assertEqual(set(pin["endpoint_medians"]), {"q", "high1_mv"})
        self.assertFalse(switch(dict(enable=1))["success"])
        core._active_campaign.pop("temperature_monitor")
        core._active_campaign["start_after_sequence"] = prior["sequence"]
        x = self.publish(180, 30.2)
        frozen = applied(x, "FROZEN")
        self.assertEqual(frozen["revision"], pin["revision"])
        bg = core.cmd_nor14_cal_info({})["payload"]["background"]
        for key in ("q_blocks", "high1_blocks", "revision"):
            self.assertGreater(bg[key], report[key])

        canonical, checkpoint = json.loads(json.dumps([x, self.checkpoint]))
        self.rig.svc.close()
        self.rig.boot()
        core._calibration = self.rig.svc
        self.state = core._analysis = core.AnalysisState()
        core._rehydrate_pi_campaign(dict(campaign="Field", campaign_id=7, started_at="UTC",
            master_payload=master), source=dict(canonical=canonical,
            campaign_restore=dict(start_after_sequence=prior["sequence"], public_count=180)),
            live_report=None, allow_first_public_count_splice=False)
        core._restore_photons_pi_state(SimpleNamespace(canonical=canonical, ppb_restore_checkpoint=checkpoint))
        end = self.publish(1, 30.2, final=True)
        last = applied(end, "FROZEN")
        self.assertEqual((last["revision"], last["fall_weight"]), (pin["revision"], frozen["fall_weight"]))
        self.assertEqual(end["campaign"]["nor14_pin"], pin)
        core._active_campaign = None
        self.assertEqual(applied(self.publish(1, 30.2), "AUTO")["revision"], bg["revision"])
        servo.stop()
        self.assertIsNone(self.publish(1)["nor12r"]["lap_ns"])
        db.reset_mock()
        self.assertFalse(core.cmd_start(dict(campaign="Manual"))["success"])
        db.assert_not_called()
        self.assertFalse(core.cmd_servo_start(dict(mode="Q", target_q=.400))["success"])
        core._NOR14_RISE_PATH.unlink()
        restart = core.cmd_servo_start(dict(mode="Q"))
        self.assertTrue(restart["success"], restart)
        self.assertEqual(core._restore_nor14_rise(), "0")
        self.assertEqual(restart["payload"]["target_q"], .380)
        applied(self.publish(1), "AUTO")
        for drive in (dict(commanded_code=36699, readback_input_code=36699),
                      dict(readback_input_code=40348), dict(last_error="DAC"), dict(servo_target_q=.400)):
            self.assertIsNone(self.publish(1)["nor12r"]["lap_ns"])
        drive = {}
        algorithm = "DRACONIAN_V4_LARGEST_POPULATION"
        bad = self.publish(1)
        self.assertIsNone(bad["nor12r"]["lap_ns"])
        self.assertNotEqual(bad["nor14_calibration"]["gate"]["reason"], "LEARNING")
        self.assertFalse(core.cmd_start(dict(campaign="Bad"))["success"])
        db.assert_not_called()
        self.assertTrue(switch(dict(enable=1))["success"])
        self.assertFalse(switch(dict(enable=0))["success"])
        self.assertEqual(self.publish(1)["nor12r"]["reason"], "RISE_ONLY")
        self.assertEqual((servo.enabled, servo.target_q), (True, .380))

    def test_rise341_servo(self):
        from tests.photons_voltage_witness import check_servo
        from tests.photons_nor14_calibration_test import set_high1
        from zpnet.processes.photons.laser_dac import LaserDac
        root = Path(self.enterContext(TemporaryDirectory()))
        dac = LaserDac()
        reg = [45220]
        dac._read = lambda: reg[0]
        dac._write = lambda cmd, value: reg.__setitem__(0, value)
        dac.set_code(45220)
        def loop():
            return core.High1Servo(dac, lambda: True, lambda: now, lambda: now,
                                   hold_path=root/"hold")
        now = 0
        servo = loop()
        servo.set_threshold(341)
        self.enterContext(patch.multiple(core, _nor14_rise=False, _nor15_enabled=False, _servo=servo))
        def start():
            return core.cmd_servo_start(dict(mode="Q"))
        self.assertFalse(start()["success"])
        core._nor14_rise = True
        self.assertTrue(start()["success"])
        self.assertEqual(servo.info()["target_q"], .430)
        self.assertEqual(servo.info()["min_code"], 36700)
        with self.assertRaises(ValueError):
            servo.set_threshold(375)
        with self.assertRaises(ValueError):
            servo.retarget_q(.625)
        def tick(high, n=1, low=273):
            nonlocal now
            for _ in range(n):
                now += 1
                x = row(now)
                set_high1(x, high)
                set_low1(x, low)
                x["laser_dac"] = dac.snapshot()
                x["pd_out_statistics"] = core._pd_out_statistics(x["photons"])
                decision = servo.step(x, now)
                check_servo(decision, x["photons"]["pd_out"])
                if decision["step_codes"]:
                    with self.assertRaises(ValueError):
                        check_servo(dict(decision, next_code=36699), x["photons"]["pd_out"])
            return decision
        self.assertEqual(tick(440, 30)["status"], "WARMUP")
        self.assertEqual(tick(440)["step_codes"], -80)
        self.assertEqual(tick(440)["action"], "WAIT")
        for code, high, action in ((45220,420,"UP"), (36700,440,"LIMIT LOW"),
                                   (48496,420,"LIMIT HIGH"), (45220,431,"BAND")):
            servo.stop()
            dac.set_code(code)
            servo.start("Q")
            self.assertEqual(tick(high, 31)["action"], action, servo.info())
        # Cross the old 1.600 V floor and clip the final step at 1.400 V.
        servo.stop()
        dac.set_code(41943)
        servo.start("Q", .380)
        self.assertEqual(tick(433, 31, 288.5)["next_code"], 41863)
        self.assertEqual(tick(433, 335, 288.5)["status"], "LIMIT LOW")
        self.assertEqual(reg[0], 36700)
        self.assertEqual(tick(420, 35, 288.5)["action"], "UP")
        # Simulate the Peninsula HIGH1 slope, starting at the previous manual ceiling.
        servo.stop()
        dac.set_code(48496)
        servo.start("Q", .430)
        for _ in range(300):
            result = tick(440 + 87.35 * (reg[0] * 2.5 / 65536 - 1.85))
        self.assertEqual(result["status"], "LOCKED")
        self.assertLessEqual(abs(result["mean_q"] - .430), .0025)
        self.assertTrue(41943 < reg[0] < 48496)
        # Peninsula observed LOW1 ~279 and HIGH1 ~423 at 1.600 V.
        servo.stop()
        dac.set_code(41943)
        servo.start("Q", .430)
        self.assertEqual(tick(423, 31, 279)["status"], "LOCKED")
        for q in (.380, .460):
            self.assertEqual(servo.retarget_q(q)["target_q"], q)
        for q in (.37999, .46001):
            with self.assertRaises(ValueError):
                servo.retarget_q(q)
            self.assertEqual(dac.snapshot()["servo_target_q"], .460)
        servo.retarget_q(.430)
        tick(423, 31, 279)
        change = core.cmd_servo_target(dict(target_q="0.400"))
        self.assertTrue(change["success"], change)
        self.assertEqual(change["payload"]["samples"], 0)
        self.assertEqual(dac.snapshot()["servo_target_q"], .400)
        self.assertEqual(reg[0], 41943)
        self.assertEqual(tick(423, 30, 279)["status"], "WARMUP")
        self.assertEqual(tick(423, 1, 279)["action"], "UP")
        for _ in range(300):
            result = tick(423 + 87.35 * (reg[0] * 2.5 / 65536 - 1.6), low=279)
        self.assertEqual(result["status"], "LOCKED")
        self.assertLessEqual(abs(result["mean_q"] - .400), .0025)
        self.assertTrue(41943 < reg[0] < 48496)
        servo.stop()
        self.assertEqual(servo.start("Q", ".400")["target_q"], .400)
        servo.retarget_q(.380)
        servo.suspend("SHUTDOWN")
        servo = loop()
        servo.restore_hold(rise_only=True)
        self.assertFalse(servo.enabled)
        self.assertEqual(servo.info()["target_q"], .380)
        self.assertEqual(tick(431, low=286)["status"], "WARMUP")
        self.assertEqual(dac.snapshot()["servo_target_q"], .380)
        self.assertEqual(tick(431, 30, 286)["samples"], 29)
        self.assertEqual(tick(431, low=286)["status"], "LOCKED")
        servo.suspend("SHUTDOWN")
        servo = loop()
        servo.restore_hold(nor14_341=True)
        self.assertTrue(servo.owns_rise_drive)
        self.assertEqual(tick(431, low=286)["status"], "WARMUP")
        self.assertEqual(dac.snapshot()["servo_target_q"], .380)
        servo.suspend("SHUTDOWN")
        restarted = loop()
        restarted.restore_hold()
        self.assertEqual(restarted.info()["status"], "FAULT")
        servo.start("Q", .430)
        servo.suspend("SHUTDOWN")
        restarted = loop()
        restarted.restore_hold(nor14_341=True)
        with patch.multiple(core, _servo=restarted, _nor14_rise=False), \
             patch.object(core._calibration, "require_nor14_341", return_value=.380), \
             self.assertLogs(level="ERROR"):
            core._startup_photons_dac()
        self.assertEqual(restarted.info()["status"], "FAULT")
        servo.stop()
        dac.set_code(48496)
        servo.set_threshold(375)
        self.assertEqual(servo.start("Q", .625)["min_code"], 46531)

    def test_persistent_rise_only(self):
        root = self.enterContext(TemporaryDirectory())
        path = Path(root) / "state" / "photons-nor14-rise"
        self.enterContext(patch.object(core, "_NOR14_RISE_PATH", path))
        from tests.photons_nor14_alpha import sample, rise_check
        switch = core.COMMANDS["NOR14_RISE"]
        with patch.multiple(core, _nor14_rise=False, _nor15_enabled=False,
                            _campaign_control_gate=lambda name: None):
            core._restore_nor14_rise()
            self.assertFalse(switch({})["payload"]["requested"])
            self.assertFalse(path.exists())
            normal = self.publish(1)["nor12r"]
            self.assertTrue(switch(dict(enable="1"))["success"])
            core._nor14_rise = False
            core._restore_nor14_rise()
            self.assertTrue(switch({})["payload"]["requested"])
            with patch.object(core, "_save_photons_setting", side_effect=OSError("disk full")):
                self.assertFalse(switch(dict(enable="0"))["success"])
                self.assertTrue(switch({})["payload"]["requested"])
            a, hold, b = self.publish(1), self.publish(1, off=True), self.publish(1)
            self.assertIsNone(hold["nor12r"]["lap_ns"])
            for x in (a, b):
                lap = x["nor12r"]
                self.assertEqual(sample(x, None)[1]["rise_ns"], lap["lap_ns"])
                self.assertEqual((lap["fall_weight"], lap["b_ns"]), (0., 0.))
                self.assertEqual(x["nor14_calibration"]["mode"], "RISE_ONLY")
            self.assertEqual(b["lap_scatter"]["windows"]["60_sec"]["n"], 2)
            self.assertEqual(rise_check(dict(seq=x["sequence"], lap=x["nor12r"],
                                             pair=x["photons"].get("nor14")) for x in (b, hold, a)), 0)
            self.assertTrue(switch(dict(enable="0"))["success"])
            core._nor14_rise = True
            core._restore_nor14_rise()
            self.assertFalse(switch({})["payload"]["requested"])
            back = self.publish(1)
            self.assertEqual(back["nor12r"]["lap_ns"], normal["lap_ns"])
            self.assertEqual(back["lap_scatter"]["windows"]["60_sec"]["n"], 1)


    def test_same_weight_distinct_sources_and_unavailable(self):
        first = self.publish(1)
        lap = first["nor12r"]
        self.assertEqual((lap["model"], lap["source"], lap["reason"], lap["fall_weight"]),
                         ("NOR14-QFI", "CLAMPED", "CLAMPED", .33))
        self.assertAlmostEqual(lap["lap_ns"], 5126.8)
        self.assertEqual((lap["n"], lap["raw_ns"]), (800, 5150.))
        self.publish(59)
        admitted = self.publish(30, 30.165)
        applied = admitted["nor12r"]
        self.assertEqual(applied["source"], "APPLIED")
        self.assertAlmostEqual(applied["fall_weight"], .33)
        self.assertEqual(applied["lap_ns"], admitted["nor14_calibration"]["lap_ns"])
        self.assertAlmostEqual(admitted["nor14_calibration"]["high1"]["fall_weight"], .36)
        self.assertEqual(core.cmd_nor14_cal_info({})["payload"]["lap"], applied)
        self.assertEqual(admitted["measurement"]["raw_flight_ns"]["mean"], 5150.)
        empty = self.publish(1, off=True)["nor12r"]
        self.assertEqual((empty["source"], empty["reason"], empty["lap_ns"], empty["n"]),
                         ("UNAVAILABLE", "OFF", None, 0))
        self.assertEqual(empty["raw_ns"], 5150.)
        self.assertEqual(empty["lap_buckets"]["60_sec"]["unavailable_seconds"], 1)

    def test_provisional_uses_q_weight_and_keeps_high1_separate(self):
        model = self.rig.svc.loaded
        for part, key, weight in ((model, "60", .31), (model["high1"], "375", .34)):
            part["curves"]["ALL"].clear()
            part["provisional"] = {key: dict(current_wf=weight, last_sequence=100)}
        x = self.publish(1, 30.5)
        lap, c = x["nor12r"], x["nor14_calibration"]
        self.assertEqual((lap["source"], lap["reason"], c["high1"]["status"]),
                         ("PROVISIONAL", "PROVISIONAL", "PROVISIONAL"))
        self.assertEqual((lap["fall_weight"], c["high1"]["fall_weight"]), (.31, .34))
        self.assertEqual(lap["lap_ns"], x["nor14_alpha"]["lap_ns"])
        self.assertNotAlmostEqual(lap["lap_ns"], c["fixed_ns"])
        self.assertNotAlmostEqual(lap["lap_ns"], c["high1"]["lap_ns"])
        bucket = lap["lap_buckets"]["60_sec"]
        self.assertEqual(bucket["provisional_seconds"], 1)
        self.assertEqual(bucket["fixed_seconds"] + bucket["applied_seconds"], 0)
        self.assertIsNone(bucket["applied_mean_lap_ns"])
        self.start()
        frozen = self.publish(1, 30.5)
        pinned = frozen["nor12r"]
        high = frozen["nor14_calibration"]["high1"]
        self.assertEqual((pinned["source"], high["status"]), ("PROVISIONAL", "PROVISIONAL"))
        self.assertEqual((pinned["fall_weight"], high["fall_weight"]), (.31, .34))
        self.assertEqual((pinned["lap_ns"], high["lap_ns"]), (lap["lap_ns"], c["high1"]["lap_ns"]))
        self.assertEqual(pinned["lap_buckets"]["60_sec"]["provisional_seconds"], 2)
        pop = frozen["campaign"]["nor14_population"]
        self.assertEqual((pop["fixed_seconds"], pop["provisional_seconds"]), (0, 1))
        self.assertAlmostEqual(pop["mean_lap_ns"], pinned["lap_ns"], places=5)
        self.assertIsNone(pop["applied_mean_lap_ns"])
        # Move q beyond the old limit while HIGH1 remains in the observed cell.
        end = self.publish(1, 30.5, low_mv=210., final=True)
        self.assertEqual(end["nor14_calibration"]["high1"]["status"], "PROVISIONAL")
        self.assertEqual((end["nor12r"]["source"], end["nor12r"]["fall_weight"]), ("CLAMPED", .31))
        pop = end["campaign"]["nor14_population"]
        self.assertEqual((pop["fixed_seconds"], pop["provisional_seconds"]), (0, 1))

    def test_local_provisional_beats_wider_interpolation_in_both_modes(self):
        model = self.rig.svc.loaded
        # At 30.2 the observations are near q .280 and HIGH1 378 mV.
        # Both have a short bracket of precision means and a local estimate.
        for part, old, new, weight in ((model, "56", "58", .31),
                                       (model["high1"], "378", "376", .34)):
            curve = part["curves"]["ALL"]
            curve[new] = curve.pop(old)
            part["provisional"] = {old: dict(current_wf=weight, last_sequence=100)}
        live = self.publish(1, 30.2)["nor14_calibration"]
        self.start()
        frozen = self.publish(1, 30.2)["nor14_calibration"]
        for a, b in ((live, frozen), (live["high1"], frozen["high1"])):
            self.assertEqual((a["application"], b["application"]), ("APPLIED", "APPLIED"))
            self.assertAlmostEqual(a["fall_weight"], .31 if "q" in a else .34, places=4)
            self.assertEqual(a["fall_weight"], b["fall_weight"])
            self.assertEqual(a["lap_ns"], b["lap_ns"])

    def test_pinned_interpolation_is_separate_from_fixed_and_applied_only(self):
        # Use the full four-hole allowance for q and a one-hole HIGH1 gap.
        model = self.rig.svc.loaded
        q = model["curves"]["ALL"]
        high = model["high1"]["curves"]["ALL"]
        q["60"] = q.pop("56")
        q["60"]["weight"]["mean"] = .28
        high["380"] = high.pop("379")
        high["380"]["weight"]["mean"] = .38
        self.publish(60)
        self.publish(30, 30.165)
        self.start()
        x = self.publish(60, 30.165)
        lap, c = x["nor12r"], x["nor14_calibration"]
        self.assertEqual((lap["source"], lap["reason"]), ("INTERPOLATED", "INTERPOLATED"))
        self.assertAlmostEqual(lap["fall_weight"], .33 - .05 * (c["q"] - .275) / .025)
        self.assertEqual(lap["lap_ns"], c["lap_ns"])
        self.assertNotAlmostEqual(lap["lap_ns"], c["fixed_ns"])
        self.assertEqual(c["high1"]["status"], "INTERPOLATED")
        self.assertAlmostEqual(c["high1"]["fall_weight"], .36 + .02 * (c["high1"]["high1_mv"] - 378) / 2)
        self.assertEqual(c["mode"], "FROZEN")
        for pop in (lap["lap_buckets"]["60_sec"], x["campaign"]["nor14_population"]):
            self.assertEqual(pop["interpolated_seconds"], 60)
            self.assertEqual(pop["fixed_seconds"] + pop["applied_seconds"], 0)
            self.assertIsNone(pop["applied_mean_lap_ns"])
            self.assertAlmostEqual(pop["mean_lap_ns"], lap["lap_ns"], places=5)
        window = x["stability"]["windows"]["60"]
        self.assertEqual(window["normalized"]["block_count"], 1)
        self.assertEqual(window["applied"]["block_count"], 0)
        self.assertEqual(set(q), {"55", "60"})
        self.assertEqual(set(high), {"378", "380"})

    def test_pinned_clamps_taper_to_median_and_stay_out_of_applied_only(self):
        model = self.rig.svc.loaded
        model["curves"]["ALL"]["56"]["weight"]["mean"] = .31
        self.publish(60)
        self.publish(30, 30.165)
        self.start()
        # q ~0.295 above 0.280, HIGH1 ~375.8 mV below 378 mV.
        x = self.publish(60, 30.42)
        lap, c = x["nor12r"], x["nor14_calibration"]
        self.assertEqual((c["mode"], c["revision"]), ("FROZEN", 201))
        self.assertEqual((lap["source"], lap["reason"], c["high1"]["status"]),
                         ("CLAMPED", "CLAMPED", "CLAMPED"))
        distance = c["q"] * 200 - 56
        self.assertAlmostEqual(c["endpoint_median"], .32)
        self.assertAlmostEqual(lap["fall_weight"], .31 + .01 * distance / (4 + distance))
        self.assertAlmostEqual(c["high1"]["fall_weight"], .36)
        self.assertEqual(lap["lap_ns"], c["lap_ns"])
        self.assertNotAlmostEqual(lap["lap_ns"], c["fixed_ns"])
        for pop in (lap["lap_buckets"]["60_sec"], x["campaign"]["nor14_population"]):
            self.assertEqual(pop["clamped_seconds"], 60)
            self.assertEqual(pop["fixed_seconds"] + pop["interpolated_seconds"] + pop["applied_seconds"], 0)
            self.assertEqual(pop["missing_seconds"], 0)
            self.assertIsNone(pop["applied_mean_lap_ns"])
            self.assertAlmostEqual(pop["mean_lap_ns"], lap["lap_ns"], places=5)
        window = x["stability"]["windows"]["60"]
        self.assertEqual(window["normalized"]["block_count"], 1)
        self.assertEqual(window["applied"]["block_count"], 0)

    def test_background_discovery_cannot_change_campaign_or_rolling_laps(self):
        self.publish(300)
        self.start()
        first = self.publish(1, 35.8268)["nor12r"]
        self.assertEqual((first["revision"], first["quality"]), (201, "ENDPOINT"))
        self.publish(119, 35.8268)
        end = self.publish(1, 35.8268, final=True)
        auto = end["nor14_calibration"]["background"]
        self.assertGreater(auto["revision"], first["revision"])
        self.assertNotAlmostEqual(auto["lap_ns"], first["lap_ns"])
        lap = end["nor12r"]
        for key in ("revision", "fall_weight", "lap_ns", "quality"):
            self.assertEqual(lap[key], first[key])
        self.assertEqual(end["campaign"]["nor14_pin"]["revision"], 201)
        for pop, count in ((end["campaign"]["nor14_population"], 121),
                           (lap["lap_buckets"]["60_sec"], 60)):
            self.assertEqual(pop["clamped_seconds"], count)
            self.assertAlmostEqual(pop["mean_lap_ns"], first["lap_ns"], places=5)

    def test_high1_prediction_never_substitutes_for_q(self):
        self.publish(60)
        self.publish(30, 30.165)
        x = self.publish(1, 30.165, low_mv=271.)
        lap, high = x["nor12r"], x["nor14_calibration"]["high1"]
        self.assertEqual(high["status"], "APPLIED")
        self.assertEqual((lap["source"], lap["reason"], lap["fall_weight"]), ("FIXED", "THRESHOLD", .33))
        self.assertNotEqual(high["lap_ns"], lap["lap_ns"])
        self.assertEqual(lap["lap_ns"], x["nor14_calibration"]["fixed_ns"])

    def test_rise_campaign_pin_restart_and_endpoint(self):
        db = MagicMock()
        cur = db.return_value.__enter__.return_value.cursor.return_value
        cur.fetchone.side_effect = [None, None, {"id": 7}]
        self.enterContext(patch.multiple(core, _nor14_rise=False, _nor15_enabled=False,
            open_db=db, _campaign_control_gate=lambda action: None,
            _campaign_start_count=0, _last_campaign_transition=None,
            _request_teensy_campaign_command=lambda *a, **kw: {},
            _latest_canonical_photons_snapshot=lambda: core._latest_photons))
        def receipt():
            x = self.publish(1)
            x["laser_dac"]["threshold_mv"] = 270
            return x
        self.enterContext(patch.object(core._laser_dac, "snapshot",
                                       side_effect=lambda: core._latest_photons["laser_dac"]))
        receipt()
        core._nor14_rise = True
        self.assertFalse(core.cmd_start(dict(campaign="Field"))["success"])
        db.assert_not_called()
        self.publish(60)
        prior = receipt()
        reply = core.cmd_start(dict(campaign="Field"))
        self.assertTrue(reply["success"], reply)
        master = json.loads(cur.execute.call_args.args[1][-1])
        self.assertEqual(master["nor14_pin"]["lap_policy"], nor12r.RISE_ONLY)
        self.assertFalse(core.cmd_nor14_rise(dict(enable=0))["success"])
        # This fixture supplies no SYSTEM temperature monitor.
        core._active_campaign.pop("temperature_monitor")
        core._active_campaign["start_after_sequence"] = prior["sequence"]
        x = self.publish(2)
        self.assertEqual(x["campaign"]["start_lap_ns"], prior["nor12r"]["lap_buckets"]["10_min"]["mean_lap_ns"])
        self.assertIsNotNone(x["campaign"]["start_lap_ns"])
        self.assertEqual(x["nor12r"]["lap_ns"], x["nor14_alpha"]["rise_ns"])
        self.assertIn("nor14_lookup", self.checkpoint["lap_scatter"])
        canonical, checkpoint = json.loads(json.dumps([x, self.checkpoint]))
        self.rig.svc.close()
        self.rig.boot()
        core._calibration = self.rig.svc
        core._nor14_rise = False  # Ambient preference cannot change an active pin.
        self.state = core._analysis = core.AnalysisState()
        core._rehydrate_pi_campaign(dict(campaign="Field", campaign_id=7, started_at="UTC",
            master_payload=master), source=dict(canonical=canonical,
            campaign_restore=dict(start_after_sequence=prior["sequence"], public_count=2)),
            live_report=None, allow_first_public_count_splice=False)
        core._restore_photons_pi_state(SimpleNamespace(canonical=canonical, ppb_restore_checkpoint=checkpoint))
        self.assertIsNone(self.publish(1, off=True)["nor12r"]["lap_ns"])
        end = self.publish(1, 30.165, final=True)
        c, lap = end["campaign"], end["nor12r"]
        self.assertEqual(lap["policy"], nor12r.RISE_ONLY)
        self.assertEqual((lap["fall_weight"], lap["b_ns"]), (0., 0.))
        self.assertEqual(lap["lap_ns"], end["nor14_alpha"]["rise_ns"])
        self.assertEqual(c["nor14_population"]["fixed_seconds"], 3)
        self.assertEqual(c["nor14_population"]["unavailable_seconds"], 1)
        expected = (2 * x["nor14_alpha"]["rise_ns"] + end["nor14_alpha"]["rise_ns"]) / 3
        self.assertAlmostEqual(c["mean_lap_ns"], expected, places=5)
        self.assertEqual(c["end_lap_ns"], lap["lap_buckets"]["10_min"]["mean_lap_ns"])
        self.assertGreater(c["end_lap_ns"], c["start_lap_ns"])
        self.assertEqual(c["nor14_pin"], master["nor14_pin"])

    def test_legacy_pin_ignores_ambient_rise(self):
        self.publish(1)
        self.start()
        with patch.object(core, "_nor14_rise", True):
            self.assertNotEqual(self.publish(1)["nor12r"]["policy"], nor12r.RISE_ONLY)

    def test_campaign_start_restart_and_endpoint(self):
        self.publish(60)
        self.publish(30, 30.165)
        self.start()
        self.publish(21, 30.165)
        base = self.checkpoint
        x = self.publish(9, 30.165)
        self.assertEqual(x["campaign"]["nor14_population"]["applied_seconds"], 30)
        delta = core.checkpoint_io._windows(base, self.checkpoint, restore=False)
        image = json.loads(json.dumps([x, delta], allow_nan=False))
        image[1] = core.checkpoint_io._windows(base, image[1], restore=True)
        self.assertEqual(image[1], self.checkpoint)
        self.rig.svc.close()
        self.rig.boot()
        core._calibration = self.rig.svc
        core._calibration.restore_pin(core._active_campaign["nor14_pin"])
        self.state = core._analysis = core.AnalysisState()
        core._restore_photons_pi_state(SimpleNamespace(canonical=image[0], ppb_restore_checkpoint=image[1]))
        x = self.publish(30, 30.165)
        window = x["stability"]["windows"]["60"]
        self.assertEqual(window["applied"]["block_count"], 1)
        self.assertEqual(window["normalized"]["block_count"], 1)
        self.assertEqual(window["raw"]["completed_mean_ns"], 5150.)
        self.assertAlmostEqual(window["applied"]["completed_mean_ns"], x["nor12r"]["lap_ns"])
        self.publish(59, 31.2)
        x = self.publish(1, 31.2, final=True)
        self.assertEqual(x["nor12r"]["source"], "CLAMPED")
        self.assertEqual(x["nor12r"]["application"], "APPLIED")
        pop = x["campaign"]["nor14_population"]
        self.assertEqual((pop["applied_seconds"], pop["fixed_seconds"], pop["clamped_seconds"]), (60, 0, 60))
        self.assertEqual(x["campaign"]["mean_lap_ns"], pop["mean_lap_ns"])
        self.assertEqual(x["campaign"]["raw_mean_lap_ns"], 5150.)
        self.assertEqual(x["campaign"]["nor14_pin"]["revision"], 201)
        window = x["stability"]["windows"]["60"]
        self.assertEqual(window["applied"]["block_count"], 1)
        self.assertEqual(window["normalized"]["block_count"], 2)
        self.assertAlmostEqual(window["normalized"]["latest_completed_mean_ns"], x["nor12r"]["lap_ns"])
        self.assertAlmostEqual(window["normalized"]["completed_mean_ns"], pop["mean_lap_ns"], places=5)

    def test_restart_recovers_full_dwell_but_no_training_samples(self):
        x = self.publish(369, 30.5)
        self.assertTrue(x["nor14_calibration"]["gate"]["pending"])
        canonical, checkpoint = json.loads(json.dumps([x, self.checkpoint], allow_nan=False))
        self.rig.svc.close()
        self.rig.boot()
        core._calibration = self.rig.svc
        self.state = core._analysis = core.AnalysisState()
        core._restore_photons_pi_state(SimpleNamespace(canonical=canonical, ppb_restore_checkpoint=checkpoint))

        first = self.publish(1)["nor14_calibration"]
        self.assertNotEqual(first["session"], x["nor14_calibration"]["session"])
        gate = first["gate"]
        self.assertEqual((gate["reason"], gate["dwell_s"], gate["pending"]), ("LEARNING", 300, False))
        self.assertEqual(len(self.rig.svc.ambient.block), 1)
        self.publish(68)
        self.assertEqual(self.rig.svc.info()["revision"], 201)
        self.publish(1)
        saved = self.rig.store.load("ClosedQH1FI")
        self.assertEqual(set(saved["provisional"]), {"53"})
        self.assertEqual(saved["provisional"]["53"]["last_sequence"], 379)
        self.assertEqual(set(saved["high1"]["provisional"]), {"380"})

    def test_parked_learning_keeps_raw_reference(self):
        self.publish(421)
        x = self.publish(180, 30.165)
        model = self.rig.store.load("ClosedQH1FI")
        self.assertGreater(model["revision"], 201)
        self.assertEqual(model["reference"]["raw_ns"], 5140.)
        self.assertEqual(model["curves"]["ALL"]["55"]["weight"]["n"], 3)
        self.assertEqual(x["nor12r"]["revision"], model["revision"])
        self.assertEqual(x["nor12r"]["source"], "APPLIED")
        self.assertNotAlmostEqual(x["nor12r"]["fall_weight"], .33)
        self.assertNotAlmostEqual(x["nor12r"]["lap_ns"], x["nor14_calibration"]["fixed_ns"])

    def test_missing_pin_never_fills_from_newer_revision_or_seed(self):
        self.publish(1)
        self.start()
        core._active_campaign["nor14_pin"]["revision"] = 200
        lost = self.publish(1)
        lap = lost["nor12r"]
        self.assertEqual((lap["source"], lap["reason"]), ("UNAVAILABLE", "FAULT"))
        self.assertIsNone(lap["lap_ns"])
        self.assertIsNone(lost["campaign"]["mean_lap_ns"])
        self.assertEqual(lost["campaign"]["raw_mean_lap_ns"], 5150.)
        self.assertEqual(lost["campaign"]["nor14_population"]["unavailable_seconds"], 1)

    def test_open_raw_campaign_finishes_in_raw(self):
        self.publish(3)
        self.start("RAW")
        x = self.publish(1, final=True)
        self.assertEqual(x["nor12r"]["model"], "RAW")
        self.assertEqual(x["nor12r"]["lap_ns"], 5150.)
        self.assertNotIn("nor14_population", x["campaign"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
