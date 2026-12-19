"""zt photons_nor14_calibration_test [--postgres] (TEMP tables only)."""
from contextlib import contextmanager
import copy
import json
from pathlib import Path
import sqlite3
import statistics
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_nor14_alpha import sample
from tests.photons_nor14_alpha_test import observation
from zpnet.processes.photons import core, nor14_alpha, nor14_calibration as cal


POSTGRES = "--postgres" in sys.argv
START = dict(profile="Closed", campaign="Field", mode="learn", sensor="pd", stationary=1)


def row(seq, temp=30., name="Field", shift=0.):
    x = observation(seq)
    x["campaign"].update(campaign=name, started_at="2026-12-18T01:00:00Z", final=False)
    ph = x["photons"]
    ph["race"].update(applied_laps_per_second=1000, missed_this_fragment=0)
    ph["science"]["excluded"] = dict(count_this_fragment=0)
    ph["pd_out"]["high_delay_target_ns"] = 4700
    ph["core"]["input_count"] = n = 800
    r, f = 5140 + 4 * (temp - 30) + shift, 5100 - 6 * (temp - 30) + shift
    ph["nor14"].update(n=n, input=n, timeout=0, r=round(r * n * .6), f2=round(f * n * 1.2))
    x["nor12r"].update(raw_ns=r, lap_ns=r, adjustment_ns=0.)
    x["nor14_alpha"] = nor14_alpha.preview(ph, .33)
    pd = dict(status="OK", raw_temperature_c=temp, age_ms=25, source=core.OPTICAL_TEMPERATURE_SOURCE)
    x.update(environment=dict(pd=pd), rtd=dict(pd, source="TEENSY.SPI1.MAX31865"),
             laser_dac=dict(state="CONFIGURED", commanded_code=45875, write_count=0, mode="NOR12"))
    return x


def set_high1(x, mv):
    """Build the firmware's recorded mean and integer ADC moments together."""
    ph = x["photons"]
    n = 800
    total = round(mv * n * 4095 / 3300)
    v, r = divmod(total, n)
    mean = total / n * 3300 / 4095
    ph["pd_out"].update(sample_count=n, high_sum_counts=total, busy_edges=0,
                        high_sum_squares_counts=(n-r)*v*v + r*(v+1)**2, high1_mv=round(mean, 6))
    ph["voltage_normalization"].update(adc_sample_count=n, high_mv=mean)


class CalibrationTest(unittest.TestCase):
    def setUp(self):
        if POSTGRES:
            from zpnet.shared.db import open_db
            db = open_db()
            self.conn = db.__enter__()
            self.addCleanup(db.__exit__, None, None, None)
            self.conn.execute("SET search_path TO pg_temp")
            for sql in (cal.DDL, cal.AUDIT):
                self.conn.execute(sql.replace("CREATE TABLE", "CREATE TEMP TABLE"))
            self.conn.commit()
        else:
            # Exercise the same DDL, SQL and serialization without a server.
            self.conn = sqlite3.connect(":memory:", check_same_thread=False)
            self.conn.row_factory = lambda _, values: (json.loads(values[0]),)
            self.addCleanup(self.conn.close)
        self.service = cal.Calibration(self.database, core._calibration_temperature)
        self.addCleanup(self.service.writer.shutdown)
        self.seq = 0

    @contextmanager
    def database(self):
        if POSTGRES:
            with self.conn.transaction():
                yield self.conn
            return
        class Adapter:
            def execute(_, sql, args=()):
                return self.conn.execute(sql.replace("%s", "?"), args)
        with self.conn:
            yield Adapter()

    def feed(self, temperatures, name="Field", shift=0., prepare=None):
        results = []
        for temp in temperatures:
            self.seq += 1
            x = row(self.seq, temp, name, shift)
            if prepare:
                prepare(x, temp)
            raw = copy.deepcopy(x["nor12r"])
            self.service.apply(self.service.token, x)
            self.assertEqual(raw, x["nor12r"])
            self.assertEqual(sample(x, None)[0], "PI")
            self.service.committed(x, self.seq + 100)
            if self.service.pending:
                self.service.pending.result()
            self.assertIsNone(self.service.active.error)
            results.append(x)
        return results

    @staticmethod
    def ramp():
        return [30 + (600 - abs(i - 600)) / 1000 for i in range(1200)]

    def test_round_trip_and_out_of_sample(self):
        svc = self.service
        svc.start(START, row(0), .33)
        data = self.feed(self.ramp() * 2)
        info = svc.stop()["previous"]
        curves = info["model"]["curves"]
        for leg in cal.DIRECTIONS:
            self.assertGreaterEqual(len(curves[leg]), 4)
            repeated = [v for v in curves[leg] if v["weight"]["n"] == 2]
            self.assertTrue(repeated)
            self.assertEqual(repeated[0]["prior_error_ps"]["n"], 1)
            self.assertIsNotNone(repeated[0]["weight"]["sd"])
        self.assertGreater(info["scored"], 2)
        self.assertTrue(any(x["nor14_alpha"]["fall_weight"] != .33 for x in data))
        self.assertEqual(svc.info(dict(profile="Closed")), info["model"])
        self.assertIsNone(svc.token)
        self.assertEqual(svc.info(dict(profile="Closed", revision=1))["curves"]["WARM"], [])
        opts = dict(START, mode="validate", revision=info["revision"])
        with self.assertRaisesRegex(ValueError, "outside"):
            svc.start(opts, row(0), .33)
        # Restore from PostgreSQL or the test adapter into a fresh process object.
        self.service = svc = cal.Calibration(self.database, core._calibration_temperature)
        self.addCleanup(svc.writer.shutdown)
        self.assertIsNone(svc.token)
        svc.start(dict(opts, campaign="New"), row(0, name="New"), .33)
        validated = self.feed(self.ramp(), "New")
        report = svc.stop()["previous"]
        self.assertGreater(report["scored"], 3)
        self.assertLess(report["sd_ps"], report["scores"]["fixed_ps"]["sd"])
        self.assertEqual(report["model"], info["model"])
        stored = svc.info(dict(session=report["session"]))
        self.assertEqual(stored["scores"], report["scores"])
        self.assertEqual(sum(stored["seconds"].values()), len(validated))
        svc.start(dict(opts, mode="frozen", campaign="New"), row(0, name="New"), .33)
        moved = self.feed(self.ramp(), "New", .35)
        for a, b in zip(validated, moved):
            if a["nor14_calibration"]["status"] == "APPLIED":
                self.assertAlmostEqual(b["nor14_alpha"]["lap_ns"] - a["nor14_alpha"]["lap_ns"], .35)
        self.assertEqual(svc.stop()["previous"]["scored"], 0)
        self.assertEqual(svc.info(dict(profile="Closed")), info["model"])

    def test_dual_revision_and_matched_scores(self):
        svc = self.service
        opts = dict(START, high1=1)
        svc.start(opts, row(0), .33)

        def cooling_voltage(x, t):
            set_high1(x, 380 - 10 * (t - 30))

        data = self.feed(self.ramp() * 2, prepare=cooling_voltage)
        info = svc.stop()["previous"]
        model = info["model"]
        self.assertEqual(model, svc.info(dict(profile="Closed")))
        self.assertEqual(model["schema"], cal.DUAL_SCHEMA)
        with patch.object(cal, "HIGH1", cal.HIGH1._replace(scale=2)):
            with self.assertRaisesRegex(ValueError, "grid settings"):
                svc.info(dict(profile="Closed"))
        self.assertEqual(model["reference"]["sequence"], 60)
        for d in ("ASC", "DESC"):
            nodes = model["high1"]["curves"][d]
            self.assertEqual([n["high1_mv"] for n in nodes], [375, 376, 377, 378, 379])
            for n in nodes:
                self.assertEqual(n["weight"]["n"], 2)
                self.assertEqual(n["prior_error_ps"]["n"], 1)

        def predictions(x):
            c = x["nor14_calibration"]
            h = c["high1"]
            if c["status"] == h["status"] == "APPLIED":
                return (x["nor14_alpha"]["lap_ns"], h["lap_ns"], c["fixed_ns"], x["nor12r"]["raw_ns"])

        self.assertTrue(any(x["nor14_calibration"]["direction"] == "WARM" and
                            x["nor14_calibration"]["high1"]["direction"] == "DESC" for x in data))
        seconds = [predictions(x) for x in data]
        minutes = []
        for start in range(0, len(seconds), 60):
            block = seconds[start:start + 60]
            if None not in block:
                minutes.append(tuple(map(statistics.fmean, zip(*block))))
        self.assertGreater(len(minutes), 2)
        self.assertLess(len(minutes) * 60, sum(x is not None for x in seconds))
        for key, values in (("comparison", minutes), ("comparison_seconds", [x for x in seconds if x])):
            score = info[key]
            self.assertEqual(score["n"], len(values))
            for name, series in zip(("temperature_ps", "high1_ps", "fixed_ps", "raw_ps"), zip(*values)):
                anchor = model["reference"]["raw_ns" if name == "raw_ps" else "lap_ns"]
                errors = [1000 * (x - anchor) for x in series]
                self.assertEqual(score[name]["n"], len(errors))
                self.assertAlmostEqual(score[name]["mean"], statistics.mean(errors))
                self.assertAlmostEqual(score[name]["sd"], statistics.stdev(errors))
            self.assertEqual(svc.info(dict(session=info["session"]))[key], score)

        # A new session uses the persisted revision without any online fitting.
        test = dict(START, mode="validate", revision=info["revision"], campaign="Hold")
        svc.start(test, row(1, name="Hold"), .33)
        held = self.feed(self.ramp(), "Hold", prepare=cooling_voltage)
        checked = svc.stop()["previous"]
        self.assertGreater(checked["comparison"]["n"], 2)
        self.assertEqual(checked["model"], model)
        svc.start(dict(test, mode="frozen"), row(1, name="Hold"), .33)
        moved = self.feed(self.ramp(), "Hold", .35, prepare=cooling_voltage)
        for a, b in zip(held, moved):
            if predictions(a):
                for before, after in zip(predictions(a), predictions(b)):
                    self.assertAlmostEqual(after - before, .35)
        frozen = svc.stop()["previous"]
        self.assertEqual(frozen["comparison"]["n"], 0)
        self.assertEqual(frozen["model"], model)

    def test_high1_independent_and_no_substitution(self):
        svc = self.service
        svc.start(dict(START, high1="1"), row(0), .33)

        def independent(x, t):
            # Hold temperature steady through the first voltage reversal.
            set_high1(x, 380 + 10 * (t - 30))
            x["environment"]["pd"]["raw_temperature_c"] = 30.

        self.feed(self.ramp(), prepare=independent)
        model = svc.info(None)["model"]
        self.assertEqual(model["curves"], {"WARM": [], "COOL": []})
        self.assertTrue(model["high1"]["curves"]["ASC"])
        self.assertTrue(model["high1"]["curves"]["DESC"])
        data = self.feed(self.ramp()[:350], prepare=independent)
        c = data[-1]["nor14_calibration"]
        self.assertEqual((c["status"], c["high1"]["status"]), ("NO_DIRECTION", "APPLIED"))

        def change(x, t):
            set_high1(x, 383.7)
            del x["environment"]["pd"]

        x = self.feed([30.35], prepare=change)[0]
        c = x["nor14_calibration"]
        self.assertEqual((c["status"], c["high1"]["status"]), ("SENSOR", "APPLIED"))
        self.assertEqual(c["high1"]["high1_mv"], x["photons"]["pd_out"]["high1_mv"])
        self.assertEqual(x["nor14_alpha"]["fall_weight"], .33)
        self.assertEqual(c["comparison"]["n"], 0)
        for bad in (dict(sample_count=0), dict(high1_mv=500.), dict(busy_edges=1),
                    dict(high_sum_squares_counts=0)):
            x = self.feed([30.35], prepare=lambda x, t: x["photons"]["pd_out"].update(bad))[0]
            h = x["nor14_calibration"]["high1"]
            self.assertEqual(h["status"], "ADC")
            self.assertIsNone(h["lap_ns"])
            self.assertIsNone(h["fall_weight"])
        x = self.feed([30.35], prepare=independent)[0]
        self.assertEqual(x["nor14_calibration"]["high1"]["status"], "WARMUP")
        self.assertEqual(svc.info(None)["received_seconds"]["high1"]["ADC"], 4)

    def test_missing_adc_keeps_temperature_and_breaks_crossings(self):
        svc = self.service
        svc.start(dict(START, high1=1), row(0), .33)

        def no_adc(x, t):
            x["photons"]["pd_out"].pop("high1_mv")

        data = self.feed(self.ramp() * 2, prepare=no_adc)
        info = svc.stop()["previous"]
        self.assertTrue(any(x["nor14_calibration"]["status"] == "APPLIED" for x in data))
        self.assertEqual(info["comparison_seconds"]["n"], 0)
        self.assertEqual(info["high1_blocks"], 0)
        self.assertEqual(info["model"]["high1"]["curves"], {"ASC": [], "DESC": []})
        svc.start(START, row(0), .33)
        for mv in [380., None, 382., 391.]:
            self.feed([30.] * 60, prepare=no_adc if mv is None else lambda x, t: set_high1(x, mv))
        self.assertEqual(svc.stop()["previous"]["model"]["high1"]["curves"], {"ASC": [], "DESC": []})

    def test_legacy_profile_is_immutable(self):
        svc = self.service
        svc.start(START, row(0), .33)
        self.feed([30.] * 60)
        first = svc.stop()["previous"]["model"]
        with self.assertRaisesRegex(ValueError, "new profile"):
            svc.start(dict(START, high1=1), row(1), .33)
        for bad in (0, 2, "HIGH5"):
            with self.assertRaisesRegex(ValueError, "high1=1"):
                svc.start(dict(START, high1=bad), row(1), .33)
        self.assertEqual(svc.info(dict(profile="Closed")), first)

    def test_commands_and_ingress(self):
        svc = self.service
        with patch.multiple(core, _calibration=svc, _latest_photons=row(1), _alpha_fall_weight=.33):
            start = core.COMMANDS["NOR14_CAL_START"]
            for bad in (dict(stationary=0), dict(sensor="out"), dict(campaign="Other"),
                        dict(profile="."), dict(revision=1), dict(typo=1)):
                self.assertFalse(start(dict(START, **bad))["success"])
            self.assertTrue(start(START)["success"])
            self.assertFalse(start(START)["success"])
            self.assertFalse(core.COMMANDS["NOR14_ALPHA_SET"](dict(fall_weight=.2))["success"])
            x = row(2)
            svc.apply(None, x)
            self.assertNotIn("nor14_calibration", x)
            self.assertEqual(core.COMMANDS["NOR14_CAL_INFO"](None)["payload"]["mode"], "LEARN")
            self.assertTrue(core.COMMANDS["NOR14_CAL_STOP"](None)["success"])
            self.assertTrue(core.COMMANDS["NOR14_ALPHA_SET"](dict(fall_weight=.2))["success"])

    def test_admission_and_boundaries(self):
        svc = self.service
        svc.start(dict(START, sensor="rtd"), row(0), .33)
        self.feed([30.] * 59)
        x = row(60)
        del x["rtd"]
        svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "SENSOR")
        self.seq = 62
        self.feed([30.] * 59)
        self.assertEqual(svc.info(None)["revision"], 0)
        self.feed([30.])
        self.assertEqual(svc.info(None)["revision"], 1)
        x = row(123)
        x["rtd"]["age_ms"] = 3001
        svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "SENSOR")
        x = row(124)
        x["photons"]["race"]["missed_this_fragment"] = 300
        svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "HEALTH")
        x = row(125)
        x["nor14_alpha"]["n"] = 5
        svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "PAIRS")
        x = row(126)
        x["laser_dac"]["write_count"] += 1
        with self.assertLogs(level="ERROR"):
            svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "FAULT")
        svc.stop()
        with self.assertRaisesRegex(ValueError, "mismatch"):
            svc.start(START, row(127), .33)
        svc.start(dict(START, sensor="rtd"), row(127), .33)
        x = row(128, name="Elsewhere")
        svc.apply(svc.token, x)
        self.assertNotIn("nor14_calibration", x)
        self.assertIn("ended", svc.info(None)["error"])

    def test_calibration_write_failure(self):
        svc = self.service
        svc.start(START, row(0), .33)
        self.feed([30.] * 59)
        x = row(60)
        svc.apply(svc.token, x)
        self.assertEqual(svc.info(None)["revision"], 0)
        with patch.object(svc.store, "record", side_effect=RuntimeError("write failed")), \
                self.assertLogs(level="ERROR"):
            svc.committed(x, 160)
            svc.pending.result()
        self.assertEqual(svc.info(None)["error"], "write failed")
        self.assertEqual(svc.info(None)["revision"], 0)
        self.assertIsNone(svc.store.load("Closed", create=True))

    def test_independent_warm_cool_predictions(self):
        model = cal.initial("pd", row(0), .33)
        model["reference"] = dict(lap_ns=5130.)
        for j in range(2):
            traversal = cal.Traversal()
            for t, r in [(30., 5140.), (30.15, 5140. + j),
                         (30.30, 5140.), (30.15, 5142.), (30., 5142.)]:
                cal.learn(model, traversal, (t, r, 5100.), ["ref", j, "date"], 100)
        warm = model["curves"]["WARM"]["301"]
        cool = model["curves"]["COOL"]["301"]
        self.assertEqual(warm["weight"]["n"], 2)
        self.assertGreater(cal.sd(warm["weight"]), 0)
        self.assertAlmostEqual(warm["error_ps"]["mean"], 500.)
        self.assertAlmostEqual(cool["error_ps"]["mean"], 0.)
        self.assertNotEqual(warm["weight"]["mean"], cool["weight"]["mean"])
        run = cal.Lookup(cal.TEMPERATURE)
        for t in [30.1] * 60 + [30.19] * 60:
            status, w = run.select(model, {}, t)
        self.assertEqual(status, "APPLIED")
        self.assertAlmostEqual(run.mix, 1.)
        # The first confirmed reversal must not instantly select the other curve.
        for _ in range(60):
            c = {}
            run.select(model, c, 30.11)
            if c["direction"] == "COOL":
                break
        self.assertAlmostEqual(run.mix, 59 / 60)
        for _ in range(60):
            run.select(model, {}, 30.11)
        self.assertEqual(run.mix, 0.)

    def test_no_replay_or_unsupported_extrapolation(self):
        svc = self.service
        svc.start(START, row(0), .33)
        token = svc.token
        x = self.feed([30.] * 60)[-1]
        self.assertEqual(svc.info(None)["revision"], 1)
        if POSTGRES:
            from psycopg.errors import UniqueViolation as duplicate
        else:
            duplicate = sqlite3.IntegrityError
        with self.assertRaises(duplicate):
            # Duplicate model PK must fail, never overwrite an older revision.
            svc.store.record(svc.active, *svc.active.snapshot, detail=99, changed=True)
        svc.stop()
        with self.assertRaisesRegex(ValueError, "adjacent"):
            svc.start(dict(START, mode="frozen", revision=1), row(0), .33)
        svc.start(START, row(0), .33)
        svc.committed(x, 1)
        self.assertEqual(svc.active.block, [])
        y = row(61)
        svc.apply(token, y)
        self.assertNotIn("nor14_calibration", y)
        traversal = cal.Traversal()
        self.assertEqual(list(traversal.crossings((31., 5150., 5110.))), [])
        self.assertEqual(list(traversal.crossings((33., 5150., 5110.))), [])
        model = cal.initial("pd", row(0), .33)
        self.assertEqual(cal.learn(model, traversal, (33., 5100., 5100.), [], 0), (False, 1))
        self.assertIsNone(model["reference"])

    def test_nodes_hysteresis_and_statistics(self):
        curve = {str(i): dict(weight=dict(mean=w)) for i, w in [(300, .3), (301, .4), (303, .2)]}
        self.assertAlmostEqual(cal.interpolate(curve, 30.05), .35)
        self.assertIsNone(cal.interpolate(curve, 30.2))
        self.assertIsNone(cal.interpolate(curve, 29.99))
        traversal = cal.Traversal()
        legs = []
        for i in [*range(8, 23), *range(21, 7, -1)]:
            legs.extend((leg, k) for leg, k, *_ in traversal.crossings((30+i/100, 5, 3)))
        self.assertEqual(legs, [("WARM","301"), ("WARM","302"), ("COOL","302"), ("COOL","301")])
        m = cal.moments()
        for x in (4., 8., 6.):
            cal.add(m, x)
        self.assertEqual(cal.sd(m), 2.)


if __name__ == "__main__":
    if POSTGRES:
        sys.argv.remove("--postgres")
    unittest.main(verbosity=2)
