"""Offline sweep sequencing, abort and statistics checks."""
import copy
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

if __package__:
    from . import photons_laser_sweep as sweep
else:
    import photons_laser_sweep as sweep


def record(seq, code=45875, count=0, mode="NOR12", pd=32.0):
    return dict(sequence=seq, published_at_utc="UTC", campaign=None,
                photons=dict(stats=dict(update_count=seq, reset_count=1, acquisition_id="QFI4")),
                laser_dac=dict(state="CONFIGURED", commanded_code=code, mode=mode, write_count=count),
                environment=dict(pd=dict(status="OK", age_ms=10, raw_temperature_c=pd)))


class Fake:
    def __init__(self, bad=None, fault=None):
        self.state = dict(record(0)["laser_dac"], readback_input_code=45875,
                          commanded_dac_v=1.749992, max_code=48496)
        self.enabled = True
        self.active = False
        self.seq = 0
        self.writes = []
        self.rows = []
        self.bad, self.fault = bad, fault
        self.model = dict(revision=42, settings={"dac":45875, "drive":"NOR12"},
                          reference={"lap_ns":5143.9})

    def call(self, name, args=None):
        if name == "REPORT":
            return dict(lantern=dict(active=self.active, closing_window_count=0))
        if name == "DAC_INFO":
            return self.state.copy()
        if name == "NOR12_INFO":
            return dict(enabled=self.enabled)
        if name == "SET_DAC":
            code = int(args["code"])
            self.writes.append(code)
            self.state.update(commanded_code=code, readback_input_code=code,
                              mode="MANUAL", commanded_dac_v=code*2.5/65536,
                              write_count=self.state["write_count"]+1)
            self.enabled = False
            return self.state.copy()
        if name == "NOR12_START":
            self.enabled = True
            self.state["mode"] = "NOR12"
            return {}
        raise AssertionError(name)

    def matched(self, state):
        self.seq += 1
        if self.fault and self.state["mode"] == "MANUAL":
            raise self.fault
        return record(self.seq, self.state["commanded_code"],
                      self.state["write_count"], self.state["mode"])

    def configuration(self, row):
        return dict(dac=row["laser_dac"]["commanded_code"], drive=row["laser_dac"]["mode"])

    def start(self, row):
        pass

    def sample(self, row):
        good = row["laser_dac"]["commanded_code"] != self.bad
        return dict(high_mv=350., low_mv=205., pairs=800 if good else 0, input=800,
                    raw_ns=5148., delta_ns=-20., wf=.25, b_ns=0.,
                    local_lap_ns=5143.9 if good else None, source="APPLIED" if good else "PAIRS",
                    quality="REPEATED" if good else None)

    def writerow(self, row):
        self.rows.append(row)


def args(**kw):
    return SimpleNamespace(**dict(dict(profile="Peninsula3", pd_range=(30,34),
                                       settle=1, seconds=2, min_coverage=.95,
                                       one_way=False), **kw))


def execute(fake, a=None):
    with redirect_stdout(StringIO()):
        return sweep.run_sweep(fake.call, fake, fake, [48000,40000,30000], a or args(), fake)


class SweepTest(unittest.TestCase):
    def test_return_and_restore_original_mode(self):
        f = Fake()
        saved = copy.deepcopy(f.model)
        self.assertEqual(execute(f), 0)
        self.assertEqual(f.writes, [48000,40000,30000,40000,48000,45875])
        self.assertEqual(f.state["mode"], "NOR12")
        self.assertEqual(f.model, saved)
        self.assertEqual(len(f.rows), 15)
        self.assertEqual(sum(r["phase"] == "measure" for r in f.rows), 10)
        self.assertEqual({r["revision"] for r in f.rows}, {42})

    def test_low_boundary_stops_descent_and_reverses(self):
        f = Fake(bad=40000)
        self.assertEqual(execute(f), 2)
        self.assertEqual(f.writes, [48000,40000,48000,45875])
        self.assertEqual(f.state["mode"], "NOR12")

    def test_active_campaign_refused_without_writes(self):
        f = Fake()
        f.active = True
        with self.assertRaisesRegex(RuntimeError, "Stop the LANTERN"):
            execute(f)
        self.assertEqual(f.writes, [])

    def test_interrupt_or_tap_failure_restores(self):
        for fault in (KeyboardInterrupt(), TimeoutError("tap")):
            f = Fake(fault=fault)
            with self.assertRaises(type(fault)):
                execute(f)
            self.assertEqual(f.writes, [48000,45875])
            self.assertEqual(f.state["mode"], "NOR12")

    def test_servo_ownership_refused_before_any_write(self):
        f = Fake()
        f.state["mode"] = "SERVO"
        with self.assertRaisesRegex(RuntimeError, "SERVO owns"):
            execute(f)
        self.assertFalse(f.writes)
        self.assertTrue(f.enabled)

    def test_manual_original_restores_manual(self):
        f = Fake()
        f.enabled = False
        f.state["mode"] = f.model["settings"]["drive"] = "MANUAL"
        self.assertEqual(execute(f, args(one_way=True)), 0)
        self.assertEqual(f.writes, [48000,40000,30000,45875])
        self.assertEqual(f.state["mode"], "MANUAL")

    def test_no_gap_packing_and_no_fixed_predictions(self):
        f = Fake()
        rows = []
        for i in range(120):
            pred = f.sample(record(i))
            pred.update(pd_c=32., pi_c=None, out_c=None, rtd_c=None)
            rows.append(pred)
        rows[4]["local_lap_ns"] = None
        v = sweep.summary(rows, 5143.9)
        self.assertEqual(v["used"], 119)
        self.assertEqual(v["minutes"], 1)
        self.assertIsNone(v["minute_sd"])
        self.assertEqual(v["tens"], 0)

    def test_temperature_and_sequence_boundaries(self):
        with self.assertRaisesRegex(RuntimeError, "outside measurement"):
            sweep.environment(record(1, pd=35), (30,34))
        with self.assertRaisesRegex(RuntimeError, "sequence"):
            sweep.consecutive(sweep.identity(record(1)), record(3))

    def test_preview_writes_nothing(self):
        with patch.object(sweep,"command",side_effect=AssertionError("hardware")):
            with redirect_stdout(StringIO()):
                self.assertEqual(sweep.main(["Peninsula3"]),0)

    def test_frozen_local_predictor_on_real_fixture(self):
        # Repo's actual acquisition contract, not a hand-implemented wF formula.
        from zpnet.processes.photons import nor14_calibration as cal, nor12r
        from zpnet.shared.photons_voltage import QFI4_ACQUISITION_ID, NOR11_MODEL, HIGH1_VOLTAGE_SOURCE
        x = record(1)
        n, adc = 800, 434
        high = adc*3300/4095
        x["photons"].update(snapshot_ok=True, fragment_period_ns=1_000_000_000,
            core=dict(input_count=n,dwt_cycles_per_second=600_000_000),
            race=dict(pulse_ns=4000, pulse_changes_this_fragment=0, applied_laps_per_second=1000,
                      flight_ns=dict(n=n), missed_this_fragment=0),
            science=dict(excluded=dict(count_this_fragment=0)),
            pd_out=dict(high_delay_target_ns=4700,sample_count=n,high_sum_counts=adc*n,
                        high_sum_squares_counts=adc*adc*n, high1_mv=high),
            voltage_normalization=dict(model_id=NOR11_MODEL,voltage_source=HIGH1_VOLTAGE_SOURCE,
                                       adc_sample_count=n, high_mv=high),
            nor14=dict(schema="NOR14_GPIO_FALL_IRQ_V1", population="POST_SEED_PRE_CORE",
                       enabled=1, changes=0, input=n, n=n, cps=600_000_000,
                       r=3090*n, f2=2*3080*n, missing_fall=0, delayed_fall=0,
                       width_outlier=0, tx_outlier=0))
        x["photons"]["stats"]["acquisition_id"] = QFI4_ACQUISITION_ID
        x["measurement"] = dict(raw_flight_ns=dict(n=n, mean=5150.))
        x["nor12r"] = nor12r.raw_result(x)
        model = cal.initial("high1", x, .33, pooled=True)
        model["revision"] = 42
        model["reference"] = dict(lap_ns=5143.9)
        model["high1"]["provisional"] = {
            "340": dict(current_wf=.2, sum_dd=20.),
            "345": dict(current_wf=.4, sum_dd=20.),
        }
        original = copy.deepcopy(model)
        p = sweep.FrozenPredictor(model, "Peninsula3")
        p.start(x)
        a = p.sample(x)
        changed = copy.deepcopy(x)
        changed["laser_dac"].update(commanded_code=40000, write_count=1, mode="MANUAL")
        p.start(changed)
        b = p.sample(changed)
        self.assertEqual(a["local_lap_ns"], b["local_lap_ns"])
        self.assertIsNotNone(b["local_lap_ns"])
        self.assertEqual(b["quality"], "ENDPOINT")
        expected = .4 + (high-345)/(4+high-345)*(.3-.4)
        self.assertAlmostEqual(b["wf"], expected, places=8)
        self.assertEqual(model, original)
        changed["photons"]["pd_out"]["high_delay_target_ns"] += 1
        with self.assertRaisesRegex(RuntimeError, "Capture configuration"):
            p.start(changed)


if __name__ == "__main__":
    unittest.main()
