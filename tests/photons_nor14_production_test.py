"""zt photons_nor14_production_test — exercise the canonical Pi path offline."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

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

    def test_temporary_rise_only(self):
        from tests.photons_nor14_alpha import sample, rise_check
        switch = core.COMMANDS["NOR14_RISE"]
        with patch.multiple(core, _nor14_rise=False, _nor15_enabled=False,
                            _campaign_control_gate=lambda name: None):
            normal = self.publish(1)["nor12r"]
            self.assertTrue(switch(dict(enable="1"))["success"])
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
