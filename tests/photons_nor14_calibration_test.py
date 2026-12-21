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
from zpnet.processes.photons.nor14_auto import Automatic


POSTGRES = "--postgres" in sys.argv
START = dict(profile="Closed", campaign="Field", mode="learn", sensor="q", stationary=1)


def row(seq, temp=30., name="Field", shift=0.):
    x = observation(seq, qfi=True)
    x["campaign"].update(campaign=name, started_at="2026-12-18T01:00:00Z", final=False)
    ph = x["photons"]
    ph["race"].update(applied_laps_per_second=1000, missed_this_fragment=0)
    ph["science"]["excluded"] = dict(count_this_fragment=0)
    ph["pd_out"]["high_delay_target_ns"] = 4700
    ph["core"]["input_count"] = n = 800
    r, f = 5140 + 4 * (temp - 30) + shift, 5100 - 6 * (temp - 30) + shift
    ph["nor14"].update(n=n, input=n, missing_fall=0,
                       r=round(r * n * .6), f2=2 * round(f * n * .6))
    x["nor12r"].update(raw_ns=r, lap_ns=r, adjustment_ns=0.)
    x["nor14_alpha"] = nor14_alpha.preview(ph, .33)
    pd = dict(status="OK", raw_temperature_c=temp, age_ms=25, source=core.OPTICAL_TEMPERATURE_SOURCE)
    x.update(environment=dict(pd=pd), rtd=dict(pd, source="TEENSY.SPI1.MAX31865"),
             laser_dac=dict(state="CONFIGURED", commanded_code=45875, write_count=0, mode="NOR12"))
    set_high1(x, 380 - 10 * (temp - 30))
    set_low1(x, 230 - 10 * (temp - 30))
    return x


def set_low1(x, mv):
    """Independent median-of-three prelaunch population."""
    n = 777
    total = round(mv * n * 4095 / 3300)
    v, r = divmod(total, n)
    x["photons"]["pd_out"].update(low_acquisition="PRELAUNCH_MEDIAN3_V1",
        low_sample_count=n, low_sum_counts=total,
        low_sum_squares_counts=(n-r)*v*v + r*(v+1)**2, low1_mv=round(total/n*3300/4095, 6))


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


class Replay(Automatic):
    """Drive the underlying Run directly with synthetic stationary ramps.
    Production eligibility and holdback are covered by photons_nor14_auto_test.
    """

    @property
    def token(self):
        return self.active.token if self.active else None

    def start(self, args, first, seed):
        name, mode = args["profile"], args["mode"].upper()
        model = self.store.load(name, args.get("revision"), create=mode == "LEARN")
        self.active = cal.Run(mode, name, model or cal.initial("q", first, seed), first)

    def stop(self):
        run, self.active = self.active, None
        return {"previous": run.info()}

    def apply(self, token, x):
        if token == self.token:
            self.active.decorate(x)
            self.active.latest = x["nor14_calibration"]

    def committed(self, x, detail):
        if x["nor14_calibration"]["session"] != self.token or self.active.mode == "FROZEN":
            return
        batch = self.active.collect(x)
        if batch:
            self.pending = self.writer.submit(self.active.process, self.store, *batch, detail)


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
        self.service = Replay(self.database)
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
        for leg in cal.Q.legs:
            self.assertGreaterEqual(len(curves[leg]), 4)
            repeated = [v for v in curves[leg] if v["weight"]["n"] == 2]
            self.assertTrue(repeated)
            self.assertEqual(repeated[0]["prior_error_ps"]["n"], 1)
            self.assertIsNotNone(repeated[0]["weight"]["sd"])
        self.assertGreater(info["scored"], 2)
        self.assertTrue(any(x["nor14_alpha"]["fall_weight"] != .33 for x in data))
        self.assertEqual(svc.info(dict(profile="Closed")), info["model"])
        self.assertIsNone(svc.token)
        self.assertEqual(svc.info(dict(profile="Closed", revision=1))["curves"]["ASC"], [])
        opts = dict(START, mode="validate", revision=info["revision"])
        self.assertIn(cal.campaign_key(row(0)), info["model"]["trained_on"])
        self.assertNotIn(cal.campaign_key(row(0, name="New")), info["model"]["trained_on"])
        # Restore from PostgreSQL or the test adapter into a fresh process object.
        self.service = svc = Replay(self.database)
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
        self.assertEqual(sum(v for k, v in stored["seconds"].items() if k != "high1"), len(validated))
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

        data = self.feed(self.ramp() * 2)
        info = svc.stop()["previous"]
        model = info["model"]
        self.assertEqual(model, svc.info(dict(profile="Closed")))
        self.assertEqual(model["schema"], cal.Q_SCHEMA)
        self.assertEqual(model["q_settings"]["threshold_mv"], 270.)
        self.assertEqual(model["q_settings"]["step_q"], .005)
        for change in (patch.object(cal, "Q", cal.Q._replace(scale=100)),
                       patch.object(cal, "THRESHOLD_MV", 271.)):
            with change, self.assertRaisesRegex(ValueError, "threshold or grid"):
                svc.start(START, row(1), .33)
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
            covered = ("APPLIED", "INTERPOLATED", "CLAMPED")
            if c["status"] in covered and h["status"] in covered:
                return (x["nor14_alpha"]["lap_ns"], h["lap_ns"], c["fixed_ns"], x["nor12r"]["raw_ns"])

        self.assertTrue(any(x["nor14_calibration"]["direction"] == "ASC" and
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
            for name, series in zip(("q_ps", "high1_ps", "fixed_ps", "raw_ps"), zip(*values)):
                anchor = model["reference"]["raw_ns" if name == "raw_ps" else "lap_ns"]
                errors = [1000 * (x - anchor) for x in series]
                self.assertEqual(score[name]["n"], len(errors))
                self.assertAlmostEqual(score[name]["mean"], statistics.mean(errors))
                self.assertAlmostEqual(score[name]["sd"], statistics.stdev(errors))
            self.assertEqual(svc.info(dict(session=info["session"]))[key], score)

        # A new session uses the persisted revision without any online fitting.
        test = dict(START, mode="validate", revision=info["revision"], campaign="Hold")
        svc.start(test, row(1, name="Hold"), .33)
        held = self.feed(self.ramp(), "Hold")
        checked = svc.stop()["previous"]
        self.assertGreater(checked["comparison"]["n"], 2)
        self.assertEqual(checked["model"], model)
        svc.start(dict(test, mode="frozen"), row(1, name="Hold"), .33)
        moved = self.feed(self.ramp(), "Hold", .35)
        for a, b in zip(held, moved):
            if predictions(a):
                for before, after in zip(predictions(a), predictions(b)):
                    self.assertAlmostEqual(after - before, .35)
        frozen = svc.stop()["previous"]
        self.assertEqual(frozen["comparison"]["n"], 0)
        self.assertEqual(frozen["model"], model)

    def test_low_motion_drives_q_with_constant_high1(self):
        # Only LOW1 moves. HIGH1 has no direction and temperature is absent.
        def baseline_only(x, t):
            del x["environment"], x["rtd"]
            set_high1(x, 375.)

        svc = self.service
        svc.start(START, row(0), .33)
        self.feed(self.ramp(), prepare=baseline_only)
        data = self.feed(self.ramp(), prepare=baseline_only)
        info = svc.stop()["previous"]
        legs = set()
        for x in data:
            c = x["nor14_calibration"]
            self.assertEqual(c["high1"]["status"], "NO_DIRECTION")
            if c["status"] == "APPLIED":
                legs.add(c["direction"])
                self.assertEqual(c["q"], (270. - c["low1_mv"]) / (c["high1"]["high1_mv"] - c["low1_mv"]))
                self.assertIsNone(c["high1"]["lap_ns"])
        self.assertEqual(legs, {"ASC", "DESC"})
        self.assertGreater(info["scored"], 0)
        self.assertLess(info["scores"]["alpha_ps"]["sd"], info["scores"]["fixed_ps"]["sd"])
        self.assertEqual(info["comparison_seconds"]["n"], 0)

    def test_high1_independent_and_no_substitution(self):
        svc = self.service
        svc.start(dict(START, high1="1"), row(0), .33)

        def independent(x, t):
            # Hold the threshold fraction at 1/4 while HIGH1 reverses.
            high = 380 + 10 * (t - 30)
            set_high1(x, high)
            set_low1(x, (270 - .25 * high) / .75)
            del x["environment"], x["rtd"]

        self.feed(self.ramp(), prepare=independent)
        model = svc.info(None)["model"]
        self.assertEqual(model["curves"], {"ASC": [], "DESC": []})
        self.assertTrue(model["high1"]["curves"]["ASC"])
        self.assertTrue(model["high1"]["curves"]["DESC"])
        data = self.feed(self.ramp()[:350], prepare=independent)
        c = data[-1]["nor14_calibration"]
        self.assertEqual((c["status"], c["high1"]["status"]), ("NO_DIRECTION", "APPLIED"))

        def change(x, t):
            set_high1(x, 383.7)
            del x["photons"]["pd_out"]["low1_mv"]

        x = self.feed([30.35], prepare=change)[0]
        c = x["nor14_calibration"]
        self.assertEqual((c["status"], c["high1"]["status"]), ("ADC", "APPLIED"))
        self.assertEqual(c["high1"]["high1_mv"], x["photons"]["pd_out"]["high1_mv"])
        self.assertEqual(x["nor14_alpha"]["fall_weight"], .33)
        self.assertEqual(c["comparison"]["n"], 0)
        for bad in (dict(sample_count=0), dict(high1_mv=500.), dict(busy_edges=1),
                    dict(high_sum_squares_counts=0)):
            x = self.feed([30.35], prepare=lambda x, t: x["photons"]["pd_out"].update(bad))[0]
            self.assertEqual(x["nor14_calibration"]["status"], "ADC")
            self.assertIsNone(x["nor14_calibration"]["q"])
            h = x["nor14_calibration"]["high1"]
            self.assertEqual(h["status"], "ADC")
            self.assertIsNone(h["lap_ns"])
            self.assertIsNone(h["fall_weight"])
        x = self.feed([30.35], prepare=independent)[0]
        self.assertEqual(x["nor14_calibration"]["high1"]["status"], "WARMUP")
        self.assertEqual(svc.info(None)["received_seconds"]["high1"]["ADC"], 4)

    def test_missing_high_breaks_both_crossings(self):
        svc = self.service
        svc.start(dict(START, high1=1), row(0), .33)

        def no_adc(x, t):
            x["photons"]["pd_out"].pop("high1_mv")

        data = self.feed(self.ramp() * 2, prepare=no_adc)
        info = svc.stop()["previous"]
        self.assertTrue(all(x["nor14_calibration"]["status"] == "ADC" for x in data))
        self.assertEqual(info["revision"], 0)
        self.assertEqual(info["comparison_seconds"]["n"], 0)
        self.assertEqual(info["high1_blocks"], 0)
        self.assertEqual(info["model"]["high1"]["curves"], {"ASC": [], "DESC": []})
        svc.start(START, row(0), .33)
        for mv in [380., None, 382., 391.]:
            self.feed([30.] * 60, prepare=no_adc if mv is None else lambda x, t: set_high1(x, mv))
        model = svc.stop()["previous"]["model"]
        self.assertEqual(model["high1"]["curves"], {"ASC": [], "DESC": []})
        self.assertEqual(model["curves"], {"ASC": [], "DESC": []})

    def test_fragment_fraction_and_adc_custody(self):
        svc = self.service
        svc.start(START, row(0), .33)
        self.assertEqual(cal.threshold_fraction(375., 225.), .3)
        for high, low in ((270., 230.), (380., 270.), (240., 240.), (225., 375.)):
            self.assertIsNone(cal.threshold_fraction(high, low))

        def waveform(x, t):
            del x["environment"], x["rtd"]
            set_high1(x, 375. if x["sequence"] % 2 else 345.)
            set_low1(x, 225.)

        data = self.feed([30.] * 60, prepare=waveform)
        qs = []
        for x in data:
            c, pd = x["nor14_calibration"], x["photons"]["pd_out"]
            self.assertNotIn("temperature_c", c)
            self.assertEqual(c["low1_mv"], pd["low1_mv"])
            self.assertEqual(c["threshold_mv"], 270.)
            self.assertNotEqual(pd["sample_count"], pd["low_sample_count"])
            expected = (270 - pd["low1_mv"]) / (pd["high1_mv"] - pd["low1_mv"])
            self.assertEqual(c["q"], expected)
            qs.append(expected)
        # A mean of instantaneous fractions is different from a ratio of means.
        self.assertEqual(svc.info(None)["model"]["reference"]["q"], statistics.fmean(qs))

        for bad in (dict(low_acquisition="unknown"), dict(low_sample_count=0),
                    dict(low_sum_counts=-1), dict(low_sum_squares_counts=0),
                    dict(low1_mv=228.), dict(low1_mv=float("nan"))):
            x = self.feed([30.], prepare=lambda x, t: x["photons"]["pd_out"].update(bad))[0]
            c = x["nor14_calibration"]
            self.assertEqual(c["status"], "ADC")
            self.assertNotEqual(c["high1"]["status"], "ADC")
            self.assertIsNone(c["q"])
            self.assertEqual(x["nor14_alpha"]["fall_weight"], .33)
        for high, low in ((250., 230.), (380., 280.), (230., 230.), (230., 280.)):
            def outside(x, t):
                set_high1(x, high)
                set_low1(x, low)
            x = self.feed([30.], prepare=outside)[0]
            self.assertEqual(x["nor14_calibration"]["status"], "THRESHOLD")
            self.assertIsNone(x["nor14_calibration"]["q"])
        self.assertEqual(self.feed([30.])[0]["nor14_calibration"]["status"], "WARMUP")

    def test_low_gap_breaks_q_only(self):
        svc = self.service
        svc.start(START, row(0), .33)

        def gap(x, t):
            if x["sequence"] == 90:
                x["photons"]["pd_out"].pop("low1_mv")

        self.feed([30.] * 60 + [30.08] * 60 + [30.15] * 60, prepare=gap)
        result = svc.stop()["previous"]
        self.assertEqual(result["q_blocks"], 2)
        self.assertEqual(result["high1_blocks"], 3)
        self.assertEqual(result["model"]["curves"]["ASC"], [])
        self.assertTrue(result["model"]["high1"]["curves"]["DESC"])

    def test_legacy_profile_is_immutable(self):
        svc = self.service
        for schema, sensor in ((cal.SCHEMA, "rtd"), (cal.DUAL_SCHEMA, "pd")):
            profile = "Old" + sensor
            svc.start(dict(START, profile=profile), row(0), .33)
            old = dict(schema=schema, sensor=sensor, revision=1, seed=.33,
                       settings=cal.configuration(row(0)), curves={"WARM": {}, "COOL": {}})
            old["curves"]["WARM"]["320"] = dict(weight=cal.moments(), error_ps=cal.moments(),
                last_sequence=50, last_campaign="Original")
            if schema == cal.DUAL_SCHEMA:
                old["high1"] = svc.active.snapshot[0]["high1"]
            svc.store.record(svc.active, old, svc.active.snapshot[1], detail=50, changed=True)
            svc.stop()
            first = svc.info(dict(profile=profile))
            self.assertEqual(first["curves"]["WARM"][0]["temperature_c"], 32.)
            self.assertNotIn(first["schema"], cal.Q_SCHEMAS)
            self.assertEqual(svc.info(dict(profile=profile)), first)

    def test_read_only_commands(self):
        self.assertNotIn("NOR14_CAL_START", core.COMMANDS)
        self.assertNotIn("NOR14_CAL_STOP", core.COMMANDS)
        self.assertNotIn("NOR14_ALPHA_SET", core.COMMANDS)
        with patch.object(core, "_calibration", self.service):
            info = core.COMMANDS["NOR14_CAL_INFO"]
            self.assertTrue(info(None)["success"])
            self.assertFalse(info({"mode": "learn"})["success"])

    def test_elapsed_time_drift(self):
        comparison = cal.Comparison()
        ref = dict(lap_ns=5000., raw_ns=5001.)
        for seq in (10000, 10060, 10540, 13600):
            hours = (seq - 10000) / 3600
            comparison.score(ref, 5000. + .12 * hours, 5000. - .08 * hours,
                             5000., 5001. + hours, seq)
        report = comparison.summary()
        self.assertEqual(report["span_h"], 1.)
        for name, expected in (("q_ps", 120), ("high1_ps", -80), ("fixed_ps", 0), ("raw_ps", 1000)):
            self.assertAlmostEqual(report[name]["slope_ps_hr"], expected)

    def test_admission_and_boundaries(self):
        svc = self.service
        svc.start(START, row(0), .33)
        self.feed([30.] * 59)
        x = row(60)
        del x["photons"]["pd_out"]["low1_mv"]
        svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "ADC")
        self.seq = 62
        self.feed([30.] * 59)
        self.assertEqual(svc.info(None)["revision"], 0)
        self.feed([30.])
        self.assertEqual(svc.info(None)["revision"], 1)
        x = row(123)
        x["photons"]["pd_out"]["busy_edges"] = 1
        svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "ADC")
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
        with self.assertRaisesRegex(ValueError, "drive changed"):
            svc.apply(svc.token, x)
        self.assertEqual(x["nor14_calibration"]["status"], "FAULT")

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

    def test_independent_q_predictions_and_blend(self):
        model = cal.initial("q", row(0), .33)
        model["reference"] = dict(lap_ns=5130.)
        for j in range(2):
            traversal = cal.Traversal(cal.Q)
            for q, r in [(.270, 5140.), (.2775, 5140. + j),
                         (.285, 5140.), (.2775, 5142.), (.270, 5142.)]:
                cal.learn(model, traversal, (q, r, 5100.), ["ref", j, "date"], 100)
        asc = model["curves"]["ASC"]["55"]
        desc = model["curves"]["DESC"]["55"]
        self.assertEqual(asc["weight"]["n"], 2)
        self.assertGreater(cal.sd(asc["weight"]), 0)
        self.assertAlmostEqual(asc["error_ps"]["mean"], 500.)
        self.assertAlmostEqual(desc["error_ps"]["mean"], 0.)
        self.assertNotEqual(asc["weight"]["mean"], desc["weight"]["mean"])
        run = cal.Lookup(cal.Q)
        for q in [.275] * 60 + [.2795] * 60:
            status, w = run.select(model, {}, q)
        self.assertEqual(status, "APPLIED")
        self.assertAlmostEqual(run.mix, 1.)
        # A confirmed reversal blends two covered branches over one minute.
        for _ in range(60):
            c = {}
            run.select(model, c, .2755)
            if c["direction"] == "DESC":
                break
        self.assertAlmostEqual(run.mix, 59 / 60)
        for _ in range(60):
            run.select(model, {}, .2755)
        self.assertEqual(run.mix, 0.)

    def test_mean_weights_and_independent_visit_statistics(self):
        model = cal.initial("q", row(0), .33)
        model["reference"] = dict(lap_ns=5130.)
        q, high = cal.Traversal(cal.Q), cal.Traversal(cal.HIGH1)
        asc, desc = [.25, .375, .5], [.50, .25, .375]
        for cycle, (up, down) in enumerate(zip(asc, desc), 1):
            # q and HIGH1 traverse the same pulse in opposite directions.
            for i, wf in [(-1, .25), (0, up), (1, .25), (0, down), (-1, .25)]:
                r = 5130. + 40 * wf
                cal.learn(model, q, (.275 + i * .005, r, r - 40), ["Field"], cycle,
                          (high, (378 - i, r, r - 40)))
            for axis, part, x, up_values, down_values in (
                    (cal.Q, model, .275, asc, desc),
                    (cal.HIGH1, model["high1"], 378., desc, asc)):
                for leg, history in (("ASC", up_values[:cycle]), ("DESC", down_values[:cycle])):
                    curve = part["curves"][leg]
                    stats = cal.weight_stats(curve[str(round(x * axis.scale))]["weight"])
                    self.assertEqual(stats["n"], cycle)
                    self.assertAlmostEqual(stats["mean"], statistics.mean(history))
                    self.assertAlmostEqual(cal.interpolate(curve, x, axis.scale), statistics.mean(history))
                    if cycle == 1:
                        self.assertIsNone(stats["sd"])
                        self.assertIsNone(stats["se"])
                    else:
                        self.assertAlmostEqual(stats["sd"], statistics.stdev(history))
                        self.assertAlmostEqual(stats["se"], statistics.stdev(history) / cycle**.5)
        # Score the third crossing against the prior mean .3125.
        for node in (model["curves"]["ASC"]["55"], model["high1"]["curves"]["DESC"]["378"]):
            self.assertEqual(node["error_ps"], dict(n=2, mean=6250., m2=3125000.))
            self.assertEqual(node["mean_error_ps"], node["error_ps"])
        self.assertAlmostEqual(cal.interpolate(model["curves"]["ASC"], .2775), .3125)
        lookup = cal.Lookup(cal.Q)
        for value in [.270] * 60 + [.275] * 60:
            reading = {}
            status, wf = lookup.select(model, reading, value)
        self.assertEqual((status, wf), ("APPLIED", .375))
        self.assertAlmostEqual(reading["weight_sd"], .125)
        self.assertAlmostEqual(reading["weight_se"], .125 / 3**.5)

    def test_rejected_visit_keeps_latest_and_zero_is_a_weight(self):
        model = cal.initial("q", row(0), .33)
        model["reference"] = dict(lap_ns=5130.)
        curve = model["curves"]["ASC"]
        for rise, fall in [(5140., 5100.), (5130., 5100.), (5140., 5140.), (5140., 5135.)]:
            traversal = cal.Traversal(cal.Q)
            cal.learn(model, traversal, (.270, rise, fall), ["Field"], 1)
            accepted, rejected = cal.learn(model, traversal, (.275, rise, fall), ["Field"], 2)
            self.assertEqual((accepted, rejected), (True, 0) if fall == 5100. else (False, 1))
        self.assertEqual(model["revision"], 2)
        self.assertEqual(curve["55"]["last_wf"], 0.)
        self.assertEqual(cal.interpolate(curve, .275), .125)
        self.assertEqual(curve["55"]["weight"]["n"], 2)
        self.assertAlmostEqual(curve["55"]["weight"]["mean"], .125)

    def test_resume_mean_profile_without_rewriting_old_revisions(self):
        svc = self.service
        svc.start(START, row(0), .33)
        self.feed(self.ramp())
        old = copy.deepcopy(svc.active.snapshot[0])
        old.update(schema=cal.Q_MEAN_SCHEMA, revision=old["revision"] + 1)
        for part in (old, old["high1"]):
            for curve in part["curves"].values():
                for node in curve.values():
                    del node["last_wf"]
                    cal.add(node["weight"], .25)
        svc.store.record(svc.active, old, svc.active.snapshot[1], 1200, True)
        svc.stop()
        svc.start(dict(START, mode="frozen", revision=old["revision"]), row(0), .33)
        self.assertEqual(svc.stop()["previous"]["model"], cal.describe(old))
        svc.start(START, row(0), .33)
        self.feed(self.ramp()[:360], shift=.2)
        active = svc.stop()["previous"]["model"]
        self.assertEqual(active["schema"], cal.Q_SCHEMA)
        self.assertEqual(active["reference"], old["reference"])
        self.assertEqual(svc.store.load("Closed", old["revision"]), old)
        self.assertEqual(svc.info(dict(profile="Closed")), active)
        for part, leg, opposite in ((active, "ASC", "DESC"), (active["high1"], "DESC", "ASC")):
            visited = next(n for n in part["curves"][leg] if n["weight"]["n"] == 3)
            self.assertEqual(visited["current_wf"], visited["weight"]["mean"])
            self.assertNotEqual(visited["last_wf"], visited["current_wf"])
            untouched = part["curves"][opposite][0]
            self.assertEqual(untouched["current_wf"], untouched["weight"]["mean"])
            self.assertEqual(untouched["weight"]["n"], 2)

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
        self.assertIsNone(cal.interpolate(svc.store.load("Closed", 1)["curves"]["ASC"], .275))
        svc.start(START, row(0), .33)
        svc.committed(x, 1)
        self.assertEqual(svc.active.block, [])
        y = row(61)
        svc.apply(token, y)
        self.assertNotIn("nor14_calibration", y)
        traversal = cal.Traversal()
        self.assertEqual(list(traversal.crossings((.27, 5150., 5110.))), [])
        self.assertEqual(list(traversal.crossings((.29, 5150., 5110.))), [])
        model = cal.initial("q", row(0), .33)
        self.assertEqual(cal.learn(model, traversal, (.29, 5100., 5100.), [], 0), (False, 1))
        self.assertIsNone(model["reference"])

    def test_lookup_gap_limit_and_endpoints(self):
        for axis, start in ((cal.Q, 76), (cal.HIGH1, 357)):
            for missing in range(6):
                end = start + missing + 1
                curve = {str(k): dict(weight=dict(mean=w), last_wf=.8)
                         for k, w in ((start, .28), (end, .38))}
                before = copy.deepcopy(curve)
                def lookup(x):
                    return cal._estimate(curve, x / axis.scale, axis.scale)
                self.assertEqual(lookup(start), ("APPLIED", .28))
                self.assertEqual(lookup(end), ("APPLIED", .38))
                for distance in (.1, 1, 3.99, 4):
                    self.assertEqual(lookup(start - distance), ("CLAMPED", .28))
                    self.assertEqual(lookup(end + distance), ("CLAMPED", .38))
                for distance in (4.000001, 5):
                    self.assertEqual(lookup(start - distance), ("NO_COVERAGE", None))
                    self.assertEqual(lookup(end + distance), ("NO_COVERAGE", None))
                # Include the exact missing levels and both fringes of the gap.
                for x in (start + .1, *range(start + 1, end), end - .1):
                    with self.subTest(axis=axis.coordinate, missing=missing, x=x):
                        source, w = lookup(x)
                        if missing > 4:
                            self.assertEqual((source, w), ("NO_COVERAGE", None))
                        else:
                            self.assertEqual(source, "INTERPOLATED" if missing else "APPLIED")
                            self.assertAlmostEqual(w, .28 + .10 * (x - start) / (end - start))
                self.assertEqual(curve, before)

    def test_clamp_uses_numeric_extremes_and_never_extends_itself(self):
        curve = {"100": dict(weight=dict(mean=.32)), "99": dict(weight=dict(mean=.31))}
        self.assertEqual(cal._estimate(curve, .475, 200), ("CLAMPED", .31))
        self.assertEqual(cal._estimate(curve, .520, 200), ("CLAMPED", .32))
        self.assertEqual(cal._estimate(curve, .525, 200), ("NO_COVERAGE", None))
        self.assertEqual(cal._estimate({}, .495, 200), ("NO_COVERAGE", None))
        self.assertEqual(cal._estimate(curve, 10.1, cal.TEMPERATURE.scale), ("NO_COVERAGE", None))
        self.assertEqual(set(curve), {"99", "100"})

    def test_reversal_requires_both_legs_and_real_visits_replace_estimates(self):
        def node(w):
            return dict(weight=dict(mean=w, n=1, m2=0.))
        for axis, k in ((cal.Q, 78), (cal.HIGH1, 359)):
            for sparse in ("ASC", "DESC"):
                curves = {"ASC": {str(k): node(.4)}, "DESC": {str(k): node(.4)}}
                curves[sparse] = {str(k - 1): node(.2), str(k + 1): node(.4)}
                x = k / axis.scale
                run = cal.Lookup(axis)
                run.restore(dict(values=[x]*60, low=x, high=x, leg="DESC", mix=.5))
                reading = {}
                source, w = run.select(dict(curves=curves), reading, x)
                self.assertEqual(source, "INTERPOLATED")
                share = run.mix if sparse == "ASC" else 1 - run.mix
                self.assertAlmostEqual(w, .3 * share + .4 * (1 - share))
                self.assertIsNone(reading.get("weight_sd"))
                self.assertNotIn(str(k), curves[sparse])
                del curves[sparse][str(k - 1)]
                # A lone real endpoint can clamp. During a reversal a clamp
                # on either side takes precedence over a gap on the other.
                self.assertEqual(run.select(dict(curves=curves), {}, x)[0], "CLAMPED")
                other = "DESC" if sparse == "ASC" else "ASC"
                curves[other] = {str(k - 1): node(.2), str(k + 1): node(.4)}
                reading = {}
                source, w = run.select(dict(curves=curves), reading, x)
                self.assertEqual(source, "CLAMPED")
                share = run.mix if sparse == "ASC" else 1 - run.mix
                self.assertAlmostEqual(w, .4 * share + .3 * (1 - share))
                self.assertNotIn("weight_sd", reading)
                self.assertNotIn("weight_se", reading)
                curves[sparse].clear()
                self.assertEqual(run.select(dict(curves=curves), {}, x), ("NO_COVERAGE", None))
                curves[other][str(k)] = node(.4)
                curves[sparse][str(k)] = node(.4)
                source, w = run.select(dict(curves=curves), {}, x)
                self.assertEqual(source, "APPLIED")
                self.assertAlmostEqual(w, .4)

    def test_exact_q_reversal(self):
        trend = cal.Direction(cal.Q)
        self.assertEqual([trend.observe(v) for v in (.280, .28249, .2825, .28001, .280)],
                         ["STEADY", "STEADY", "ASC", "ASC", "DESC"])

    def test_nodes_hysteresis_and_statistics(self):
        curve = {str(i): dict(weight=dict(mean=w)) for i, w in [(54, .3), (55, .4), (57, .2)]}
        self.assertAlmostEqual(cal.interpolate(curve, .2725), .35)
        self.assertAlmostEqual(cal.interpolate(curve, .280), .30)
        self.assertEqual(cal.interpolate(curve, .269), .3)
        self.assertIsNone(cal.interpolate(curve, .249))
        traversal = cal.Traversal(cal.Q)
        legs = []
        for i in [*range(8, 23), *range(21, 7, -1)]:
            legs.extend((leg, k) for leg, k, *_ in traversal.crossings((.270 + i/2000, 5, 3)))
        self.assertEqual(legs, [("ASC","55"), ("ASC","56"), ("DESC","56"), ("DESC","55")])
        m = cal.moments()
        for x in (4., 8., 6.):
            cal.add(m, x)
        self.assertEqual(cal.sd(m), 2.)


if __name__ == "__main__":
    if POSTGRES:
        sys.argv.remove("--postgres")
    unittest.main(verbosity=2)
