"""zt photons_nor15_live_test -v. No devices or database required."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.photons import core, nor15, nor12r, nor14_alpha
from zpnet.shared.photons_voltage import HIGH1_VOLTAGE_SOURCE
from zpnet.metrics import nor14


def fragment():
    # 800 paired rising and falling edges at 5140 and 5145 ns.
    edge = dict(schema=nor14_alpha.QFI_SCHEMA, population=nor14_alpha.POPULATION,
                changes=0, enabled=1, n=800, input=800, cps=600000000,
                r=5140*480, f2=5145*960, missing_fall=0, delayed_fall=0,
                width_outlier=0, tx_outlier=0)
    pd = dict(high_delay_target_ns=4700, sample_count=800,
              high_sum_counts=575*800, high_sum_squares_counts=575**2*800,
              high1_mv=575*3300/4095, low_acquisition="PRELAUNCH_MEDIAN3_V1",
              low_sample_count=800, low_sum_counts=370*800,
              low_sum_squares_counts=370**2*800, low1_mv=370*3300/4095)
    ph = dict(nor14=edge, pd_out=pd, snapshot_ok=True, fragment_period_ns=1000000000,
        core=dict(input_count=800, dwt_cycles_per_second=600000000),
        stats=dict(acquisition_id=nor15.QFI4_ACQUISITION_ID, update_count=1, reset_count=0,
                   lap_buckets={"10_min":dict(mean_lap_ns=5141)},
                   rolling_ppb_checkpoint={"10_min":dict(anchor=dict(sequence=0))}),
        race=dict(applied_laps_per_second=1000, pulse_ns=4000, pulse_changes_this_fragment=0,
                  missed_this_fragment=0, flight_ns=dict(n=800, mean=5141)),
        science=dict(excluded=dict(count_this_fragment=0)),
        voltage_normalization=dict(model_id=nor15.NOR11_MODEL, voltage_source=HIGH1_VOLTAGE_SOURCE,
                                   high_mv=pd["high1_mv"], adc_sample_count=800))
    sensor = dict(status="OK", age_ms=20, raw_temperature_c=30)
    return dict(sequence=1, photons=ph, environment=dict(pd=sensor), rtd=sensor.copy(),
                nor12=dict(status="PAUSED"), nor12r=dict(raw_ns=5141),
                laser_dac=dict(mode="MANUAL", state="CONFIGURED", threshold_mv=349, commanded_code=48496,
                               readback_input_code=48496))


class Live(unittest.TestCase):
    def publish(self, row):
        nor15.apply(row)
        return nor12r.q_result(row, model="NOR15")

    def test_draconian_health(self):
        ph = fragment()["photons"]
        race = ph["race"]
        race["flight_ns"]["n"] = 160
        ph["science"]["excluded"]["count_this_fragment"] = 640
        self.assertEqual(nor15.race_health(ph), "LAPS EXCLUDED")
        race["draconian_excluded_this_fragment"] = 640
        self.assertEqual(nor15.race_health(ph), "NOMINAL")
        race["draconian_excluded_this_fragment"] = 600
        self.assertEqual(nor15.race_health(ph), "LAPS EXCLUDED")
        race["flight_ns"]["n"] = 0
        self.assertEqual(nor15.race_health(ph), "NO ACCEPTED LAPS")

    def test_select(self):
        with patch.multiple(core, _active_campaign=None, _closing_campaigns=[],
                            _campaign_control_gate=lambda name: None,
                            _nor15_enabled=False, _laser_dac=Mock()):
            core._laser_dac.snapshot.return_value = fragment()["laser_dac"]
            start = core.COMMANDS["NOR15_START"]
            self.assertFalse(start({})["success"])
            self.assertTrue(start(dict(threshold_mv="349"))["success"])
            core._active_campaign = dict(campaign="live")
            self.assertFalse(core.COMMANDS["NOR15_STOP"]({})["success"])
            core._active_campaign = None
            self.assertTrue(core.COMMANDS["NOR15_STOP"]({})["success"])
            core._laser_dac.set_code.assert_not_called()

    def test_coyote(self):
        from tests.photons_voltage_witness import check_nor12r
        row = fragment()
        dac = row["laser_dac"]
        dac["threshold_mv"] = 375.
        with patch.multiple(core, _active_campaign=None, _closing_campaigns=[],
                            _campaign_control_gate=lambda name: None,
                            _nor15_enabled=False, _laser_dac=Mock()):
            core._laser_dac.snapshot.return_value = dac
            start = core.COMMANDS["NOR15_START"]
            self.assertFalse(start(dict(threshold_mv=349))["success"])
            dac["readback_input_code"] = 45875
            self.assertFalse(start(dict(threshold_mv=375))["success"])
            dac["readback_input_code"] = 48496
            pin = start(dict(threshold_mv="375"))["payload"]["pin"]
            self.assertEqual(pin["revision"], 3)
            core._laser_dac.set_code.assert_not_called()
        row["campaign"] = dict(nor14_pin=pin)
        edge = row["photons"]["nor14"]
        edge.update(r=5154*480, f2=5124*960)
        lap = row["nor12r"] = self.publish(row)
        expected = 5154 - 30*.698693 + 10.629809
        self.assertAlmostEqual(lap["lap_ns"], expected)
        self.assertEqual(lap["raw_ns"], 5141)
        self.assertEqual((lap["source"], lap["reason"]), ("APPLIED", "APPLIED"))
        window = core.LapScatter().ingest(row)["windows"]["1_sec"]
        self.assertEqual((window["applied_seconds"], window["provisional_seconds"]), (1, 0))
        self.assertIn("NOMINAL", nor14.render(row, False, None)[0])
        self.assertIn("+10.629809 ns", str(nor14.render(row, False, None)))
        row.update(servo={}, measurement=dict(normalization_id=nor15.NOR11_MODEL))
        check_nor12r(row, dict(n=800, mean=5141))
        old = dict(lap, source="PROVISIONAL", reason="PROVISIONAL")
        check_nor12r(dict(row, nor12r=old), dict(n=800, mean=5141))
        lap["b_ns"] = 0.
        with self.assertRaises(ValueError):
            check_nor12r(row, dict(n=800, mean=5141))
        edge.update(r=5155*480, f2=5125*960)
        self.assertAlmostEqual(self.publish(row)["lap_ns"], expected + 1)
        for f, reason in ((5155, "CROSSOVER"), (5157, "OTHER_SIDE")):
            edge.update(f2=f*960)
            self.assertEqual(self.publish(row)["reason"], reason)
        dac.update(mode="SERVO", servo_target_mv=430)
        self.assertEqual(self.publish(row)["reason"], "DRIVE")

    def test_published_campaign_and_recovery(self):
        row = fragment()
        row["campaign"] = dict(lap_model="NOR15", nor14_pin=dict(nor15.PIN),
                               stats=dict(mean_lap_ns=5141), public_count=1, final=True,
                               lap_bookend_window="10_min")
        state = core.AnalysisState()
        saved = state.memory()
        calibration = Mock()
        with patch.object(core, "_cadence_mark"), patch.object(core.TemperatureAccumulator, "preflight"), \
             patch.object(core.TemperatureAccumulator, "ingest"), patch.object(core.StabilityAccumulator, "ingest"):
            _, image = state.finish_live(row, saved, None, calibration)
        calibration.apply.assert_not_called()
        calibration.save_lookup.assert_not_called()
        lap = row["nor12r"]
        self.assertEqual((lap["model"], lap["source"], lap["raw_ns"]), ("NOR15","PROVISIONAL",5141))
        self.assertAlmostEqual(lap["lap_ns"], 5140+5*nor15.WF)
        self.assertAlmostEqual(row["campaign"]["end_lap_ns"], lap["lap_ns"], places=5)
        self.assertEqual(row["campaign"]["nor14_population"]["provisional_seconds"], 1)
        core.LapScatter().restore(row, image)
        self.assertIn("NOR15", str(nor14.render(row, False, None)))

    def test_holds_no_fallback(self):
        for key, change in (("laser_dac",dict(readback_input_code=45875)),
                            ("campaign",dict(nor14_pin=None))):
            row = fragment()
            row.setdefault(key, {}).update(change)
            self.assertIsNone(self.publish(row)["lap_ns"])
        for change in (dict(n=799,missing_fall=1), dict(f2=5140*960), dict(f2=5135*960)):
            row = fragment()
            row["photons"]["nor14"].update(change)
            self.assertEqual(self.publish(row)["source"], "UNAVAILABLE")

    def test_temperature_does_not_withhold_provisional_lap(self):
        for pd, rtd, age in ((25, 30, 20), (30, 33, 20),
                             (30, 30, 5000)):
            row = fragment()
            row["environment"]["pd"]["raw_temperature_c"] = pd
            row["rtd"].update(raw_temperature_c=rtd, age_ms=age)
            lap = self.publish(row)
            self.assertEqual(lap["source"], "PROVISIONAL")
            self.assertAlmostEqual(lap["lap_ns"], 5140+5*nor15.WF)

    def test_switch_back_isolates_rolling_means(self):
        row = fragment()
        state = core.LapScatter()
        row["nor12r"] = self.publish(row)
        state.ingest(row)
        self.assertEqual(state.current.provisional_seconds, 1)
        row["sequence"] = row["photons"]["stats"]["update_count"] = 2
        row["nor12r"].update(model=nor12r.HIGH1_MODEL, source="APPLIED",
                             profile="Peninsula3", revision=17015)
        state.ingest(row)
        self.assertEqual((state.current.provisional_seconds, state.current.applied_seconds), (0,1))
        self.assertEqual(state.identity["axis"], "high1")

    def test_common_delay(self):
        row = fragment()
        before = self.publish(row)["lap_ns"]
        row["photons"]["nor14"].update(r=5141*480, f2=5146*960)
        self.assertAlmostEqual(self.publish(row)["lap_ns"]-before, 1.)


if __name__ == "__main__":
    unittest.main()
