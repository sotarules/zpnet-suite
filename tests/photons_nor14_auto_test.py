"""zt photons_nor14_auto_test — live policy, with an in-memory calibration store."""
from contextlib import contextmanager
import json
from pathlib import Path
import sqlite3
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_nor14_calibration_test import row
from tests.photons_nor14_site_test import SITE, add_navigation
from zpnet.processes.photons import core, nor14_calibration as cal
from zpnet.processes.photons.nor14_auto import Automatic


class AutomaticTest(unittest.TestCase):
    def setUp(self):
        self.seq = 0
        self.conn = sqlite3.connect(":memory:", check_same_thread=False)
        self.addCleanup(self.conn.close)
        self.conn.row_factory = lambda _, values: (json.loads(values[0]),)
        with self.conn:
            self.conn.execute("CREATE TABLE locations (location text, payload jsonb)")
            self.conn.execute("INSERT INTO locations VALUES ('PENINSULA',?)", (json.dumps(SITE),))
        self.store = cal.Store(self.database)

    @contextmanager
    def database(self):
        class Adapter:
            def execute(_, sql, args=()):
                return self.conn.execute(sql.replace("%s", "?"), args)
        with self.conn:
            yield Adapter()

    def boot(self):
        self.svc = Automatic(self.database)
        self.addCleanup(self.svc.close)
        self.svc.startup()

    def feed(self, count, temp=30., *, pin=None, name="NOR14Cal1", final=False, hdop=.6, fix_offset=0,
             commit=True, shift=0., optical=None, **navigation):
        for _ in range(count):
            self.seq += 1
            x = row(self.seq, temp, name=name, shift=shift)
            if optical == "HEALTH":
                x["photons"]["race"]["missed_this_fragment"] = 150
            elif optical == "PAIRS":
                x["nor14_alpha"]["input"] = 1000
            elif optical == "ADC":
                x["photons"]["pd_out"]["busy_edges"] = 1
            if pin is None:
                del x["campaign"]
            else:
                x["campaign"].update(nor14_pin=pin, final=final)
            add_navigation(x, self.seq + fix_offset, **navigation)
            x["gnss"]["navigation"]["hdop"] = hdop
            raw = x["nor12r"].copy()
            self.svc.apply(x)
            self.assertEqual(x["nor12r"], raw)
            if commit:
                self.commit(x)
        return x

    def commit(self, x):
        self.svc.committed(x, x["sequence"] + 100)
        if self.svc.pending:
            self.svc.pending.result()

    def gate(self):
        return self.svc.info(None)["gate"]["reason"]

    def test_dwell_holdback_and_resume(self):
        self.boot()
        self.feed(299)
        self.assertEqual(self.gate(), "DWELL")
        self.feed(119)
        self.assertEqual(self.gate(), "LEARNING")
        self.assertEqual(self.svc.info(None)["revision"], 0)
        self.feed(3)
        first = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(first["revision"], 1)
        # q rises and HIGH1 falls. Both learn by crossing adjacent nodes.
        for t in (30.1, 30.2, 30.3, 30.4):
            self.feed(60, t)
        saved = self.store.load(cal.DEFAULT_PROFILE)
        self.assertTrue(saved["curves"][cal.POOLED])
        self.assertTrue(saved["high1"]["curves"][cal.POOLED])
        self.assertEqual(saved["reference"], first["reference"])
        self.svc.close()
        self.boot()
        self.assertEqual(self.svc.pin()["revision"], saved["revision"])
        self.feed(1)
        self.assertEqual(self.gate(), "DWELL")
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), saved)

    def test_partial_dwell_survives_restart_and_dac_adoption_without_credit_for_gap(self):
        self.boot()
        saved = self.feed(125, optical="HEALTH")
        self.svc.close()
        self.boot()
        self.svc.restore_lookup(saved, {})
        self.seq += 13
        for state, delay in (("WAITING", 2500), ("WARMUP", 10)):
            self.seq += 1
            x = add_navigation(row(self.seq), self.seq)
            del x["campaign"]
            x["context_timing"]["context_after_ingress_ms"] = delay
            x["laser_dac"]["mode"] = "MANUAL"
            x["nor12"] = dict(status=state)
            self.svc.apply(x)
            self.commit(x)
            self.assertEqual(self.gate(), "STARTUP")
            self.assertIsNone(self.svc.ambient)
        g = self.feed(1, optical="PAIRS")["nor14_calibration"]["gate"]
        self.assertEqual((g["reason"], g["dwell_s"]), ("PAIRS", 125))
        self.feed(174)
        self.assertEqual(self.svc.info()["gate"]["dwell_s"], 299)
        self.feed(1)
        self.assertEqual(self.gate(), "LEARNING")
        self.seq += 1
        self.feed(1)
        self.assertEqual(self.svc.info()["gate"]["dwell_s"], 0)

    def test_restart_requires_fresh_parked_fix_and_same_producer(self):
        self.boot()
        saved = self.feed(301)
        self.svc.close()
        for case in ("moving", "away", "quality", "old", "same", "backward",
                     "reset", "generation", "update", "missing", "stale_startup"):
            with self.subTest(case=case):
                self.boot()
                self.svc.restore_lookup(None if case == "missing" else saved, {})
                self.seq = saved["sequence"] + 1
                fix = self.seq + {"old": 60, "same": -1, "backward": -2}.get(case, 0)
                x = add_navigation(row(self.seq), fix, speed_knots=2. if case == "moving" else 0.,
                                   longitude=-118.99 if case == "away" else -119.)
                del x["campaign"]
                if case == "quality":
                    x["gnss"]["navigation"]["hdop"] = 5.
                if case == "reset":
                    x["photons"]["stats"]["reset_count"] += 1
                if case == "generation":
                    x["photons"]["recovery"] = dict(generation=2)
                if case == "update":
                    x["photons"]["stats"]["update_count"] += 1
                if case == "stale_startup":
                    x["laser_dac"]["mode"] = "MANUAL"
                    x["nor12"] = dict(status="WAITING")
                    del x["context_timing"]
                self.svc.apply(x)
                self.assertEqual(self.svc.info()["gate"]["dwell_s"], 0)
                self.feed(1)
                self.assertNotEqual(self.gate(), "LEARNING")
                self.svc.close()

    def test_reset_before_next_observation_cancels_saved_dwell(self):
        self.boot()
        saved = self.feed(301)
        self.svc.reset(saved)
        self.svc.close()
        self.boot()
        self.svc.restore_lookup(saved, {})
        self.feed(1)
        self.assertEqual(self.svc.info()["gate"]["dwell_s"], 0)

    def test_interruption_discards_pending_minute_and_restarts_dwell(self):
        self.boot()
        for event in (dict(speed_knots=2.), dict(longitude=-118.99),
                      dict(hdop=5.), dict(fix_offset=-2), dict()):
            with self.subTest(event=event):
                self.feed(400)
                self.assertEqual(self.gate(), "LEARNING")
                if not event:
                    self.seq += 1  # Lost fragment and GNSS second.
                self.feed(1, **event)
                self.assertNotEqual(self.gate(), "LEARNING")
                self.feed(1)
                self.assertEqual(self.gate(), "DWELL")
                self.assertEqual(self.svc.info(None)["revision"], 0)
        self.svc.close()
        self.assertIsNone(self.store.load(cal.DEFAULT_PROFILE, create=True))

    def test_recovered_rows_cannot_train(self):
        self.boot()
        self.feed(301)
        # Old process decorated these rows, but the persistence queue
        # did not commit them before shutdown.
        backlog = [self.feed(1, pin=pin, commit=False)
                   for pin in (None, self.svc.pin()) for _ in range(130)]
        self.assertEqual(self.svc.info(None)["revision"], 0)
        self.svc.close()
        self.boot()
        self.feed(1)
        for x in backlog:
            self.commit(x)
        self.assertEqual(self.gate(), "DWELL")
        self.assertEqual(self.svc.info(None)["revision"], 0)
        self.assertIsNone(self.store.load(cal.DEFAULT_PROFILE, create=True))

    def test_no_site(self):
        with self.conn:
            self.conn.execute("DELETE FROM locations")
        self.boot()
        self.feed(430)
        self.assertEqual(self.gate(), "NO_SITE")
        self.assertEqual(self.svc.info(None)["revision"], 0)

    def save_profile(self, revision, q_weight, high_weight, *, pooled=True, step=0., lap=5126.8, sensor="q"):
        # Make the last visit distinctly different from the mean on both
        # sides of each interpolation interval.
        self.store.load(cal.DEFAULT_PROFILE, create=True)
        model = cal.initial(sensor, row(1), .33, pooled=pooled)
        model.update(revision=revision, reference=dict(lap_ns=lap, raw_ns=5140., sequence=1))
        for part, leg, keys, mean in ((model, "ASC", (55, 56), q_weight),
                                     (model["high1"], "DESC", (378, 379), high_weight)):
            for k in keys:
                w = cal.moments()
                value = mean + step * (k - keys[0])
                cal.add(w, value-.05)
                cal.add(w, value+.05)
                part["curves"][cal.POOLED if pooled else leg][str(k)] = dict(weight=w, last_wf=value+.05,
                    error_ps=cal.moments(), last_sequence=2, last_campaign="NOR14Cal1")
        run = SimpleNamespace(profile=cal.DEFAULT_PROFILE, token=str(revision),
                              campaign=["NOR14Cal1", 143, "old"], mode="LEARN")
        self.store.record(run, model, {}, 2, True)
        return model

    def test_released_residuals_use_original_predictions_once(self):
        from statistics import mean, stdev

        old = self.save_profile(1, .34, .36)
        old.update(b_evidence=cal.nor14_offsets.empty(), offsets_ns={"66": -.1, "67": -.1})
        old["high1"]["offsets_ns"] = {}
        with self.database() as db:
            db.execute("UPDATE photons_nor14_calibration SET model=%s", (json.dumps(old),))
        self.boot()
        self.feed(300)
        points = [self.feed(1, 31., shift=i/100.)["nor14_calibration"] for i in range(60)]
        self.assertAlmostEqual(points[0]["b_ns"], -.1)
        predicted = [p["lap_ns"] for p in points]
        self.feed(9, 31.)
        self.assertNotIn("q_residual_ps", self.svc.info()["model"])
        self.feed(1, 31.)
        self.assertEqual(self.svc.info()["model"]["q_residual_ps"]["67"]["n"], 10)
        self.feed(50, 31.)
        recorded = self.svc.info()["model"]["q_residual_ps"]
        errors = [(lap-old["reference"]["lap_ns"])*1000 for lap in predicted]
        self.assertEqual(recorded["67"]["n"], 60)
        self.assertAlmostEqual(recorded["67"]["mean"], mean(errors))
        self.assertAlmostEqual(recorded["67"]["sd"], stdev(errors))
        pin = self.svc.pin()
        self.svc.close()
        self.boot()
        self.svc.restore_pin(pin)
        self.feed(430, 30.5, pin=pin, shift=2.)
        newer = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(newer["q_residual_ps"]["60"]["n"], 70)
        self.assertEqual(newer["b_evidence"]["seconds"], old["b_evidence"]["seconds"] + 130)
        self.assertEqual(self.svc.info()["model"]["q_residual_ps"], recorded)
        self.assertNotIn("q_residual_ps", self.store.load(cal.DEFAULT_PROFILE, 1))

    def test_residual_sd_includes_offset_and_requires_two_predictions(self):
        model = dict(reference=dict(lap_ns=100.))
        def point(q, lap):
            return (q, 100., 100., 100., 100., lap, 364., 100.)
        cal.score_residuals(model, [point(.331, 99.875), point(None, 100.), point(.34, None)])
        self.assertEqual(set(model["q_residual_ps"]), {"66"})
        m = model["q_residual_ps"]["66"]
        self.assertIsNone(cal.sd(m))
        cal.score_residuals(model, [point(.329, 100.125)])
        self.assertAlmostEqual(cal.sd(m), 125 * 2**.5)

    def test_discovery_then_precision_preserves_saved_visits(self):
        old = self.save_profile(1, .34, .36)
        self.boot()
        # Bias the first ten seconds so a pseudo-visit in the full fit is detectable.
        self.feed(310, 30.5, shift=1.)
        self.feed(59, 30.5)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), old)
        first = self.feed(1, 30.5)["nor14_calibration"]
        self.assertEqual(first["revision"], 1)  # No look-ahead into this fragment.
        rough = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(rough["revision"], 2)
        report = self.store.report(self.svc.ambient.token)
        self.assertEqual((report["blocks"], report["discovery_sequence"],
                          report["discovery_detail_id"]), (0, 310, 410))
        live = self.feed(1, 30.5)["nor14_calibration"]
        for c in (live, live["high1"]):
            self.assertEqual(c["application"], "APPLIED")
            self.assertAlmostEqual(c["fall_weight"], .36, places=4)
            self.assertIsNone(c["weight_sd"])
        self.feed(49, 30.5)
        learned = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual((learned["revision"], learned["reference"]), (7, old["reference"]))
        for new, temp, prior, k in ((learned, rough, old, "60"),
                                   (learned["high1"], rough["high1"], old["high1"], "375")):
            self.assertEqual(temp["curves"], prior["curves"])
            self.assertEqual(temp["provisional"][k]["last_sequence"], 310)
            self.assertNotIn(k, new.get("provisional", {}))
            cells = new["curves"][cal.POOLED]
            for key, original in prior["curves"][cal.POOLED].items():
                self.assertEqual(cells[key], original)
            self.assertEqual(cells[k]["weight"]["n"], 1)
            self.assertIsNone(cal.sd(cells[k]["weight"]))
            self.assertEqual(cells[k]["error_ps"]["n"], 0)
            self.assertAlmostEqual(cells[k]["weight"]["mean"], (5142 + 1/6 - 5126.8) / 45)
        self.feed(120, 30.5)  # More short windows at rest cannot manufacture visits.
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), learned)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 2), rough)

    def test_fresh_anchor_replays_first_sweep_and_keeps_visits_separate(self):
        self.boot()
        self.feed(300)
        for t in range(6):
            self.feed(10, 30 + t / 10)
        self.feed(59)
        self.assertIsNone(self.store.load(cal.DEFAULT_PROFILE, create=True))
        self.feed(1)
        m = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(m["reference"]["sequence"], 360)
        self.assertEqual(m["revision"], 1)
        for part, keys in ((m, (53, 55, 56, 57, 59, 60)), (m["high1"], range(375, 381))):
            self.assertEqual(set(part["provisional"]), set(map(str, keys)))
            self.assertFalse(part["curves"][cal.POOLED])
        self.assertEqual(m["provisional"]["53"]["last_sequence"], 310)
        self.assertEqual(m["provisional"]["60"]["last_sequence"], 360)
        self.assertEqual(self.svc.info()["blocks"], 1)

    def test_sweep_records_only_observed_cells(self):
        old = self.save_profile(1, .34, .36)
        self.boot()
        self.feed(300)
        # Cover q .235 to .290 in one minute. The two pre-existing q cells
        # (.275, .280) and both saved HIGH1 cells must remain untouched.
        for q in (.235, .246, .257, .268, .279, .290):
            self.feed(10, 30 + (q * 150 - 40) / 10)
        self.feed(60)
        m = self.store.load(cal.DEFAULT_PROFILE)
        for part, original, keys in ((m, old, (47, 49, 51, 54, 56, 58)),
                                     (m["high1"], old["high1"], (385, 383, 381, 380, 378, 377))):
            self.assertEqual(part["curves"], original["curves"])
            learned = set(original["curves"][cal.POOLED])
            self.assertEqual(set(part["provisional"]), set(map(str, keys)) - learned)
        # Old pins retain the legacy estimator and limits.
        q_lookup = cal.Lookup(cal.Q)
        self.assertEqual(q_lookup.select(m, {}, .230), ("NO_COVERAGE", None))
        self.assertEqual(q_lookup.select(m, {}, .235)[0], "PROVISIONAL")
        self.assertEqual(q_lookup.select(m, {}, .2725)[0], "PROVISIONAL")
        self.assertEqual(q_lookup.select(m, {}, .2775), ("APPLIED", .34))
        self.assertEqual(q_lookup.select(m, {}, .295), ("CLAMPED", .34))

    def test_discovery_retries_unusable_fit_and_never_bridges_a_jump_or_gap(self):
        m = self.save_profile(1, .34, .36)
        d = cal.Discovery()
        def observe(end, q, high, fall=5100.):
            one = (q, 5140., fall, 5140., 5126.8, None, high, None)
            return d.observe(m, (1, end), [one] * cal.DISCOVERY_SECONDS)
        self.assertFalse(observe(10, .24, 386, 5139.9))  # Too little separation.
        self.assertFalse(observe(20, .24, 386, 5139.))  # Outside [0, 1].
        self.assertTrue(observe(30, .24, 386))
        self.assertTrue(observe(40, .26, 382))  # Beyond the bounded crossing step.
        self.assertTrue(observe(60, .27, 380))  # Missing slice.
        self.assertEqual(set(m["provisional"]), {"48", "52", "54"})
        self.assertEqual(set(m["high1"]["provisional"]), {"386", "382", "380"})
        self.assertTrue(observe(70, None, 382))  # Missing LOW1 still permits HIGH1.
        self.assertIn("381", m["high1"]["provisional"])
        self.assertTrue(observe(80, .26, 376))
        self.assertNotIn("53", m["provisional"])

    def test_optical_gaps_keep_parking_but_drop_unreleased_evidence(self):
        saved = self.save_profile(1, .34, .36)
        self.boot()
        pin = self.svc.pin()
        self.feed(150, optical="HEALTH")
        self.assertEqual(self.svc.info()["gate"]["dwell_s"], 149)
        self.feed(150)
        for issue in ("HEALTH", "PAIRS", "ADC"):
            self.feed(69, 30.5, pin=pin)
            self.assertTrue(self.svc.info()["gate"]["pending"])
            self.feed(1, pin=pin, optical=issue)
            g = self.svc.info()["gate"]
            self.assertEqual((g["reason"], g["dwell_s"], g["pending"]), (issue, 300, False))
            self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), saved)
        self.feed(69, 30.5, pin=pin)
        self.feed(1, pin=pin, longitude=-118.99)
        self.assertEqual(self.gate(), "AWAY")
        self.assertFalse(self.svc.info()["gate"]["pending"])
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), saved)
        self.feed(300, pin=pin)
        self.feed(1)
        self.assertEqual(self.gate(), "LEARNING")
        self.feed(68)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), saved)
        self.feed(1)
        m = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(set(m["provisional"]), {"53"})
        self.assertEqual(set(m["high1"]["provisional"]), {"380"})
        self.feed(1, optical="HEALTH", speed_knots=2.)
        self.assertEqual(self.gate(), "MOVING")
        self.assertEqual(self.svc.info()["gate"]["dwell_s"], 0)
        self.feed(1)
        self.assertEqual(self.gate(), "DWELL")

    def test_campaign_restart_restores_dwell_and_pin_but_not_held_evidence(self):
        self.save_profile(1, .34, .36)
        self.boot()
        self.feed(370, 30.5)
        ambient = self.feed(1, 30.5)["nor14_calibration"]
        pin = self.svc.pin()
        rough = self.store.load(cal.DEFAULT_PROFILE)
        saved = self.feed(1, 30.5, pin=pin)
        first = saved["nor14_calibration"]
        self.assertTrue(self.svc.info()["gate"]["pending"])
        scatter = {}
        self.svc.save_lookup(saved, scatter)
        self.svc.close()
        self.boot()
        self.svc.restore_pin(pin)
        self.svc.restore_lookup(saved, scatter)
        self.seq += 1
        startup = add_navigation(row(self.seq), self.seq)
        startup["campaign"]["nor14_pin"] = pin
        startup["laser_dac"]["mode"] = "MANUAL"
        startup["nor12"] = dict(status="WARMUP")
        self.svc.apply(startup)
        self.commit(startup)
        self.assertEqual(self.gate(), "STARTUP")
        self.assertEqual(self.svc.info()["mode"], "FROZEN")
        restored = self.feed(1, 30.5, pin=pin)["nor14_calibration"]
        self.assertNotEqual(first["background"]["session"], restored["background"]["session"])
        self.assertFalse(self.svc.info()["gate"]["pending"])
        self.feed(68, 30.5, pin=pin)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), rough)
        self.feed(51, 30.5, pin=pin)
        final = self.feed(1, 30.5, pin=pin, final=True)["nor14_calibration"]
        learned = self.store.load(cal.DEFAULT_PROFILE)
        self.assertIn("60", learned["curves"][cal.POOLED])
        self.assertGreater(learned["revision"], pin["revision"])
        info = self.svc.info()
        self.assertEqual((info["blocks"], info["scored"], info["comparison"]["n"]), (0, 0, 0))
        self.assertEqual(info["received_seconds"]["INTERPOLATED"], 121)
        self.assertEqual(info["received_seconds"]["high1"]["INTERPOLATED"], 121)
        self.assertEqual(info["model"], cal.describe(rough))
        self.assertEqual(info["background"]["revision"], learned["revision"])
        for c in (first, restored, final):
            self.assertEqual((c["mode"], c["gate"]["reason"], c["revision"]),
                             ("FROZEN", "LEARNING", pin["revision"]))
            for actual, expected in ((c, ambient), (c["high1"], ambient["high1"])):
                self.assertEqual(actual["application"], "APPLIED")
                self.assertEqual(actual["fall_weight"], expected["fall_weight"])
                self.assertEqual(actual["lap_ns"], expected["lap_ns"])
        after = self.feed(1, 30.5)
        self.assertEqual(self.gate(), "LEARNING")
        self.assertEqual(after["nor14_calibration"]["revision"], learned["revision"])
        for c in (ambient, after["nor14_calibration"]):
            self.assertEqual((c["application"], c["high1"]["application"]), ("APPLIED", "APPLIED"))
        self.svc.reset(after)
        blank = self.store.load(cal.DEFAULT_PROFILE)
        self.assertFalse(blank.get("provisional"))
        self.assertFalse(blank["high1"].get("provisional"))
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, pin["revision"]), rough)

    def test_median_endpoint_pin_survives_restart_and_newer_profile(self):
        self.save_profile(1, .2, .4, step=.1)
        self.boot()
        ambient = self.feed(1, 32.)["nor14_calibration"]
        pin = json.loads(json.dumps(self.svc.pin()))
        centers = pin["endpoint_medians"]
        self.assertAlmostEqual(centers["q"], .25)
        self.assertAlmostEqual(centers["high1_mv"], .45)
        frozen = self.feed(1, 32., pin=pin)["nor14_calibration"]
        self.svc.close()
        self.save_profile(2, .5, .6, step=.1)
        self.boot()
        self.svc.restore_pin(pin)
        recovered = self.feed(1, 32., pin=pin)["nor14_calibration"]
        for c in (ambient, frozen, recovered):
            for item, distance, edge, center in (
                    (c, c["q"] * 200 - 56, .3, .25),
                    (c["high1"], 378 - c["high1"]["high1_mv"], .4, .45)):
                self.assertEqual((item["application"], item["quality"]), ("APPLIED", "ENDPOINT"))
                self.assertAlmostEqual(item["endpoint_median"], center)
                self.assertAlmostEqual(item["fall_weight"], edge + distance/(4+distance)*(center-edge))

    def test_untapered_continuous_campaign_recovers_unchanged(self):
        self.save_profile(1, .2, .4, step=.1)
        self.boot()
        pin = self.svc.pin()
        del pin["endpoint_medians"]
        c = self.feed(1, 32., pin=pin)["nor14_calibration"]
        self.assertAlmostEqual(c["fall_weight"], .3)
        self.assertAlmostEqual(c["high1"]["fall_weight"], .4)

    def test_previous_pins_keep_their_original_lookup(self):
        self.save_profile(1, .34, .36)
        self.boot()
        pin = self.svc.pin()
        self.assertEqual(pin.pop("lookup"), "CONTINUOUS_V1")
        frame = self.feed(1, 32., pin=pin)
        self.assertEqual(frame["nor14_calibration"]["status"], "NO_COVERAGE")

    def test_discovery_write_failure_keeps_last_durable_model(self):
        saved = self.save_profile(1, .34, .36)
        self.boot()
        pin = self.svc.pin()
        self.feed(369, 30.5, pin=pin)
        with self.assertLogs(level="ERROR"), patch.object(self.svc.store, "record",
                                                         side_effect=RuntimeError("offline")):
            self.feed(1, 30.5, pin=pin)
        frozen = self.feed(1, 30.5, pin=pin)["nor14_calibration"]
        self.assertEqual(frozen["background"]["error"], "offline")
        self.assertIsNone(self.svc.info()["error"])
        self.assertEqual((frozen["revision"], frozen["status"]), (1, "CLAMPED"))
        c = self.feed(1, 30.5)["nor14_calibration"]
        self.assertEqual(self.gate(), "STORAGE_ERROR")
        self.assertEqual((c["revision"], c["status"]), (1, "CLAMPED"))
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), saved)

    def test_pool_migration_preserves_history_and_pinned_revision(self):
        import statistics
        old = self.save_profile(7, .34, .36, pooled=False)
        # Asymmetric populations in both predictors; the between-direction
        # term is essential to obtain the original sample SD.
        for part, leg, key, values in (
                (old, "DESC", "55", [.30, .32, .33]),
                (old["high1"], "ASC", "379", [.31, .33, .34])):
            w = cal.moments()
            for value in values:
                cal.add(w, value)
            part["curves"][leg][key] = dict(weight=w, error_ps=cal.moments(),
                last_wf=values[-1], last_sequence=1, last_campaign="Earlier")
        with self.database() as db:
            db.execute("UPDATE photons_nor14_calibration SET model=%s WHERE revision=7",
                       (json.dumps(old),))
        self.boot()
        latest = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(latest["revision"], 8)
        self.assertEqual(latest["pooled_from_revision"], 7)
        self.assertEqual(latest["reference"], old["reference"])
        self.assertEqual(latest["settings"], old["settings"])
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 7), old)
        for part, key, values in ((latest, "55", [.29, .39, .30, .32, .33]),
                                  (latest["high1"], "379", [.31, .41, .31, .33, .34])):
            self.assertEqual(set(part["curves"]), {cal.POOLED})
            node = part["curves"][cal.POOLED][key]
            w = node["weight"]
            self.assertEqual(w["n"], len(values))
            self.assertAlmostEqual(w["mean"], statistics.mean(values))
            self.assertAlmostEqual(cal.sd(w), statistics.stdev(values))
            self.assertIsNone(node["last_wf"])
            self.assertEqual(node["mean_error_ps"]["n"], 0)
        self.assertEqual(latest["curves"][cal.POOLED]["56"],
                         dict(old["curves"]["ASC"]["56"], mean_error_ps=cal.moments()))
        # Even the first covered second can apply a pooled estimate.
        c = self.feed(1, 30.165)["nor14_calibration"]
        self.assertEqual((c["direction"], c["status"], c["high1"]["status"]),
                         (cal.POOLED, "APPLIED", "APPLIED"))
        self.svc.close()
        self.boot()
        self.assertEqual(self.svc.pin()["revision"], 8)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), latest)
        old_pin = dict(profile=cal.DEFAULT_PROFILE, revision=7, seed=.33, policy=cal.POLICY)
        self.svc.restore_pin(old_pin)
        self.feed(60, pin=old_pin)
        c = self.feed(120, 30.165, pin=old_pin)["nor14_calibration"]
        self.assertEqual((c["revision"], c["status"]), (7, "APPLIED"))
        self.assertAlmostEqual(c["fall_weight"], .34)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 7), old)

    def test_failed_migration_is_not_a_partial_revision(self):
        old = self.save_profile(3, .34, .36, pooled=False)
        with patch.object(cal.Store, "record", side_effect=RuntimeError("offline")):
            with self.assertLogs(level="ERROR"):
                self.boot()
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), old)
        self.assertEqual(self.svc.info()["error"], "offline")
        self.svc.close()
        self.boot()
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE)["revision"], 4)

    def test_pooled_visits_rearm_without_direction_and_ignore_a_hold(self):
        for axis, centre in ((cal.Q, 55), (cal.HIGH1, 375)):
            traversal = cal.PooledTraversal(axis)
            def visit(x):
                return list(traversal.crossings((x / axis.scale, 5140., 5100.)))
            self.assertEqual(visit(centre), [(cal.POOLED, str(centre), 5140., 5100.)])
            for _ in range(20):
                self.assertEqual(visit(centre), [])
                self.assertEqual(visit(centre + .2), [])
            self.assertEqual(visit(centre + .75), [])
            self.assertEqual(visit(centre), [(cal.POOLED, str(centre), 5140., 5100.)])
            self.assertEqual(visit(centre - .75), [])
            self.assertEqual(visit(centre), [(cal.POOLED, str(centre), 5140., 5100.)])

    def test_ambient_visits_extend_saved_moments(self):
        old = self.save_profile(1, .34, .36)
        self.boot()
        self.feed(421)
        self.feed(180, 30.165)
        model = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 1), old)
        self.assertEqual(model["schema"], cal.POOLED_SCHEMA)
        self.assertEqual(model["reference"], old["reference"])
        for node, prior in ((model["curves"][cal.POOLED]["55"], .34),
                            (model["high1"]["curves"][cal.POOLED]["379"], .36)):
            self.assertEqual(node["weight"]["n"], 3)
            self.assertAlmostEqual(node["weight"]["mean"], (2 * prior + node["last_wf"]) / 3)
            self.assertEqual(node["mean_error_ps"]["n"], 1)

    def test_start_master_hot_cut_and_recovery(self):
        self.save_profile(1, .34, .36)
        self.boot()
        db = MagicMock()
        cur = db.return_value.__enter__.return_value.cursor.return_value
        cur.fetchone.side_effect = [None, None, {"id": 201}, None, {"id": 202}]
        cur.rowcount = 1
        dac = dict(state="CONFIGURED", mode="MANUAL", threshold_mv=270, commanded_code=45875)
        latest = dict(nor12r=dict(schema=core.nor12r.RAW_SCHEMA, lap_ns=5140.), laser_dac=dac)
        self.enterContext(patch.object(core._laser_dac, "snapshot", return_value=dac))
        with patch.multiple(core, _calibration=self.svc, open_db=db, _active_campaign=None,
                            _closing_campaigns=[], _campaign_start_count=0, _flash_cut_count=0,
                            _last_campaign_transition=None, _campaign_control_gate=lambda action: None,
                            _latest_canonical_photons_snapshot=lambda: latest,
                            _lap_bookend=lambda *a, **kw: 5140.,
                            _request_teensy_campaign_command=lambda *a, **kw: {}):
            with patch.dict(dac, threshold_mv=375):
                self.assertFalse(core.cmd_start(dict(campaign="WrongThreshold"))["success"])
                db.assert_not_called()
            first = core.cmd_start(dict(campaign="NOR14Cal1"))
            self.assertTrue(first["success"], first)
            master = json.loads(cur.execute.call_args.args[1][-1])
            self.assertEqual(first["payload"]["nor14_pin"], master["nor14_pin"])
            self.assertEqual(first["payload"]["lap_model"], "NOR14-QFI")
            self.assertEqual(master["nor14_pin"]["revision"], 1)
            self.assertEqual(master["nor14_pin"]["threshold_mv"], 270)
            self.assertTrue(core.cmd_start(dict(campaign="Summit"))["success"])
            self.assertEqual(core._closing_campaigns[0]["nor14_pin"], master["nor14_pin"])
            self.assertEqual(core._active_campaign["campaign"], "Summit")

            self.svc.close()
            self.save_profile(2, .44, .46)
            self.boot()
            core._calibration = self.svc
            item = dict(campaign="NOR14Cal1", campaign_id=201, started_at=master["started_at"],
                        master_payload=master)
            master.update(start_lap_ns=5140., start_after_sequence=5, firmware_public_count=3)
            master.pop("temperature_monitor")
            core._rehydrate_pi_campaign(item, source=None, live_report=None,
                                        allow_first_public_count_splice=False)
            final = dict(campaign="NOR14Cal1", start_after_sequence=5, stop_after_sequence=9,
                         public_count=4, final=True, stats={}, schema=core.LANTERN_FRAGMENT_SCHEMA)
            x = add_navigation(row(9), 9)
            x["campaign"] = core._campaign_decoration_from_firmware(final, {}, x)
            self.svc.apply(x)
            self.assertEqual(x["nor14_calibration"]["revision"], 1)
            self.assertEqual(self.gate(), "DWELL")
            self.assertEqual(x["nor14_calibration"]["background"]["revision"], 2)
            # A damaged Q pin is a visible fault, never permission to adopt.
            del master["nor14_pin"]
            core._rehydrate_pi_campaign(item, source=None, live_report=None,
                                        allow_first_public_count_splice=False)
            self.assertIsNone(core._active_campaign["nor14_pin"])
            # An older RAW campaign predating the automatic service adopts once.
            master["lap_model"] = "RAW"
            core._rehydrate_pi_campaign(item, source=None, live_report=None,
                                        allow_first_public_count_splice=False)
            self.assertEqual(core._active_campaign["nor14_pin"]["revision"], 2)

    def test_store_failure_holds_last_committed_revision(self):
        saved = self.save_profile(1, .34, .36)
        self.boot()
        self.feed(419, 30.165)  # Stay on saved cells until the precision write.
        with self.assertLogs(level="ERROR"), patch.object(self.svc.store, "record",
                                                         side_effect=RuntimeError("offline")):
            self.feed(1)
        x = self.feed(120, 30.165)
        self.assertEqual(self.gate(), "STORAGE_ERROR")
        self.assertEqual(self.svc.info()["error"], "offline")
        self.assertAlmostEqual(x["nor14_alpha"]["fall_weight"], .34)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), saved)

    def test_hot_campaign_boundaries_preserve_held_minute_and_parked_learner(self):
        self.boot()
        self.feed(419)
        self.assertTrue(self.svc.info(None)["gate"]["pending"])
        pin = self.svc.pin()
        self.assertEqual(pin["revision"], 0)
        first = self.feed(1, pin=pin, commit=False)
        bg = first["nor14_calibration"]["background"]
        self.assertEqual(bg["revision"], 0)
        self.assertEqual(self.svc.pin(), pin)
        self.commit(first)
        next_pin = self.svc.pin()
        self.assertEqual(next_pin["revision"], 1)
        final = self.feed(1, pin=pin, final=True)["nor14_calibration"]
        opened = self.feed(1, name="Summit", pin=next_pin)["nor14_calibration"]
        self.assertEqual((final["revision"], opened["revision"]), (0, 1))
        for c in (final, opened):
            self.assertEqual(c["background"]["revision"], 1)
            for field in ("session", "segment"):
                self.assertEqual(c["background"][field], bg[field])
            self.assertEqual(c["gate"]["dwell_s"], 300)
        self.feed(1, name="Summit", pin=next_pin, final=True)
        auto = self.feed(1)["nor14_calibration"]
        self.assertEqual((auto["session"], auto["segment"]), (bg["session"], bg["segment"]))
        self.assertEqual(self.gate(), "LEARNING")

    def test_revision_zero_keeps_seed_after_restart(self):
        self.boot()
        pin = self.svc.pin()
        self.assertEqual(pin["revision"], 0)
        self.feed(60, pin=pin)
        self.svc.close()
        self.save_profile(1, .34, .36)
        self.boot()
        self.svc.restore_pin(pin)
        self.feed(60, pin=pin)
        x = self.feed(400, 30.165, pin=pin)
        c = x["nor14_calibration"]
        self.assertIsNone(self.svc.info(None)["error"])
        self.assertEqual((c["revision"], c["status"], c["high1"]["status"]),
                         (0, "PROVISIONAL", "PROVISIONAL"))
        self.assertEqual(x["nor14_alpha"]["fall_weight"], pin["seed"])
        self.assertEqual(c["high1"]["quality"], "PRIOR")
        self.assertEqual(c["high1"]["fall_weight"], pin["seed"])

    def test_missing_revision_never_substitutes_latest(self):
        self.save_profile(2, .34, .36)
        self.boot()
        missing = dict(self.svc.pin(), revision=1)
        with self.assertLogs(level="ERROR"):
            self.svc.restore_pin(missing)
        self.feed(60, pin=missing)
        x = self.feed(400, 30.165, pin=missing)
        self.assertTrue(self.svc.info(None)["error"])
        self.assertEqual(x["nor14_alpha"]["fall_weight"], missing["seed"])
        self.assertNotEqual(x["nor14_calibration"]["status"], "APPLIED")
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE)["revision"], 2)

    def test_reset_is_durable_and_restarts_both_learners(self):
        old = self.save_profile(7, .34, .36, sensor="high1")
        self.boot()
        last = self.feed(360, 30.165)  # First held minute, before any HIGH1 release.
        self.assertTrue(self.svc.info()["gate"]["pending"])
        old_session = self.svc.ambient.token
        old_pin = self.svc.pin()
        backlog = [self.feed(1, commit=False) for _ in range(70)]

        receipt = self.svc.reset(backlog[-1])
        self.assertEqual((receipt["previous_revision"], receipt["revision"]), (7, 8))
        self.assertNotEqual(receipt["session"], old_session)
        self.assertEqual(self.svc.info()["blocks"], 0)
        self.assertFalse(self.svc.info()["gate"]["pending"])
        self.assertEqual(self.svc.info()["gate"]["dwell_s"], 0)
        self.assertEqual(self.svc.pin()["revision"], 8)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 7), old)
        blank = self.store.load(cal.DEFAULT_PROFILE, 8)
        self.assertIsNone(blank["reference"])
        self.assertEqual(blank["trained_on"], [])
        for axis in (blank, blank["high1"]):
            self.assertEqual(axis["curves"], {cal.POOLED: {}})
        self.assertEqual(self.store.report(receipt["session"])["reset_from_revision"], 7)

        for x in [last, *backlog]:
            self.commit(x)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), blank)
        x = self.feed(1, 30.2)
        self.assertEqual(self.gate(), "DWELL")
        self.assertEqual(x["nor14_calibration"]["quality"], "PRIOR")
        self.assertEqual(x["nor14_alpha"]["fall_weight"], .33)

        # The empty revision survives a restart, and an archived science pin
        # still resolves exactly to its original model.
        self.svc.close()
        self.boot()
        self.assertEqual(self.svc.pin()["revision"], 8)
        self.svc.restore_pin(old_pin)
        self.feed(60, pin=old_pin)
        self.assertEqual(self.svc.info()["revision"], 7)
        self.feed(421, 30.2)
        new = self.store.load(cal.DEFAULT_PROFILE)
        # HIGH1 persists crossover evidence and residuals every 10 s after
        # the first reference, even on a hold with no new precision visits.
        self.assertEqual((new["sensor"], new["revision"]), ("high1", 15))
        self.assertEqual(new["b_evidence"]["seconds"], 120)
        self.assertIsNotNone(new["reference"])
        self.assertNotEqual(new["reference"]["lap_ns"], old["reference"]["lap_ns"])
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 8), blank)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 7), old)
        self.feed(180, 30.365)
        trained = self.store.load(cal.DEFAULT_PROFILE)
        self.assertTrue(trained["curves"][cal.POOLED])
        self.assertTrue(trained["high1"]["curves"][cal.POOLED])
        for axis in (trained, trained["high1"]):
            for node in axis["curves"][cal.POOLED].values():
                self.assertEqual(node["weight"]["n"], 1)

    def test_reset_storage_failure_leaves_old_run_and_held_minute(self):
        old = self.save_profile(3, .34, .36)
        self.boot()
        x = self.feed(419, 30.165)
        run, held = self.svc.ambient, self.svc.held
        with patch.object(self.svc.store, "record", side_effect=RuntimeError("offline")):
            with self.assertRaisesRegex(RuntimeError, "offline"):
                self.svc.reset(x)
        self.assertIs(self.svc.ambient, run)
        self.assertIs(self.svc.held, held)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), old)

    def test_reset_refuses_inflight_write_or_campaign(self):
        from concurrent.futures import Future
        self.save_profile(3, .34, .36)
        self.boot()
        x = self.feed(1)
        self.svc.pending = Future()
        with self.assertRaisesRegex(ValueError, "write in progress"):
            self.svc.reset(x)
        self.svc.pending.set_result(None)
        x = self.feed(1, pin=self.svc.pin())
        with self.assertRaisesRegex(ValueError, "campaign-free"):
            self.svc.reset(x)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE)["revision"], 3)

    def test_reset_can_rebind_changed_dac_without_importing_old_weights(self):
        old = self.save_profile(3, .34, .36)
        self.boot()
        x = self.feed(1)
        x["laser_dac"]["commanded_code"] = 46000
        x["laser_dac"]["mode"] = "MANUAL"
        x["nor12"] = dict(status="WARMUP")
        with self.assertRaisesRegex(ValueError, "stable DAC ownership"):
            self.svc.reset(x)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), old)
        x["laser_dac"]["mode"] = "NOR12"
        x["nor12"]["status"] = "HOLD"
        receipt = self.svc.reset(x)
        new = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(receipt["revision"], 4)
        self.assertEqual(new["settings"]["dac"], 46000)
        self.assertIsNone(new["reference"])
        self.assertEqual(new["curves"], {cal.POOLED: {}})
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 3), old)

    def test_profile_selection_is_durable_and_keeps_training_independent(self):
        original = self.save_profile(2, .34, .36)
        self.boot()
        old_pin = dict(self.svc.pin(), profile="ClosedQH1FI")
        x = self.feed(365)
        self.assertIsNotNone(self.svc.held)
        self.svc.select(x, dict(profile="Peninsula2", lap="5127.25"))
        self.assertIsNone(self.svc.held)
        self.assertEqual(self.svc.pin()["revision"], 1)
        self.assertEqual(self.svc.info()["model"]["curves"], {"ALL": []})
        self.assertEqual(self.store.load(report_seed=.33)["profile"], "Peninsula2")
        self.assertEqual(self.gate(), "LEARNING")
        self.commit(x)
        x = self.feed(120, 30.5)
        second = self.store.load()
        self.assertEqual((second["profile"], second["revision"]), ("Peninsula2", 2))
        self.assertEqual(second["reference"]["lap_ns"], 5127.25)
        self.assertNotEqual(second["reference"], original["reference"])
        self.assertEqual(second["b_evidence"]["seconds"], 60)
        self.assertEqual(self.store.load("ClosedQH1FI"), original)
        self.svc.close()
        self.boot()
        pin = self.svc.pin()
        self.assertEqual((pin["profile"], pin["revision"]), ("Peninsula2", 2))
        self.svc.restore_pin(old_pin)
        for p, name in ((old_pin, "Peninsula1"), (pin, "Peninsula2")):
            c = self.feed(1, pin=p)["nor14_calibration"]
            self.assertEqual((c["mode"], c["profile"], c["revision"]), ("FROZEN", name, 2))
            self.assertEqual(c["background"]["profile"], "Peninsula2")
            self.assertEqual(self.svc.active.snapshot[0], self.store.load(name))
        x = self.feed(1)
        self.svc.reset(x)
        self.assertEqual(self.store.load("Peninsula2")["revision"], 3)
        self.assertEqual(self.store.load("Peninsula2")["target_ns"], 5127.25)
        self.svc.select(x, dict(profile="Peninsula1", lap="Peninsula1"))
        self.assertEqual(self.svc.loaded, original)
        self.assertEqual(self.store.load()["profile"], "Peninsula1")

    def test_named_lap_copies_only_the_exact_target(self):
        from zpnet.shared.display_format import nor14_baseline

        lap = 5143.858576343927
        first = self.save_profile(7, .34, .36, lap=lap)
        self.boot()
        self.svc.select(self.feed(301), dict(profile="Peninsula2", lap=5142.953812765572))
        x = self.feed(120, 30.5, shift=5.)
        second = self.store.load("Peninsula2")
        with self.assertRaisesRegex(ValueError, "baseline LAP"):
            self.svc.select(x, dict(profile="Peninsula1", lap=f"{lap:.9f}"))
        self.assertEqual(self.svc.profile, "Peninsula2")
        reply = self.svc.select(x, dict(profile="Peninsula3", lap="Peninsula1"))
        self.assertEqual(reply["lap_ns"], lap)
        blank = self.store.load("Peninsula3")
        self.assertEqual(nor14_baseline(blank), "Baseline LAP 5143.858576344 ns")
        self.assertIsNone(blank["reference"])
        self.assertEqual(blank["b_evidence"]["seconds"], 0)
        for part in (blank, blank["high1"]):
            self.assertEqual(part["curves"], {"ALL": {}})
            self.assertFalse(part.get("provisional"))
        self.svc.close()
        self.boot()
        self.assertEqual(self.svc.loaded, blank)
        self.feed(420, 30.5, shift=5.)
        third = self.store.load("Peninsula3")
        ref = third["reference"]
        self.assertEqual((ref["lap_ns"], ref["raw_ns"], ref["sequence"]), (lap, 5147., self.seq-60))
        for part, key in ((third, "60"), (third["high1"], "375")):
            weight = part["curves"]["ALL"][key]["weight"]
            self.assertEqual(weight["n"], 1)
            self.assertAlmostEqual(weight["mean"], (lap - 5147.) / (5102. - 5147.))
        self.assertEqual(self.store.load("Peninsula1"), first)
        self.assertEqual(self.store.load("Peninsula2"), second)

    def test_set_calibration_site_and_command_boundaries(self):
        self.save_profile(1, .34, .36)
        self.boot()
        x = self.feed(315)
        x["laser_dac"]["threshold_mv"] = 270
        self.enterContext(patch.object(core._laser_dac, "snapshot", return_value=x["laser_dac"]))
        x["measurement"] = dict(raw_flight_ns=dict(n=800, mean=x["nor12r"]["raw_ns"]))
        x["nor12r"] = core.nor12r.q_result(x)
        with self.database() as db:
            db.execute("INSERT INTO locations VALUES ('Pinos',%s)", (json.dumps(dict(SITE, latitude=35.)),))
        with patch.multiple(core, _calibration=self.svc, _active_campaign=None,
                            _closing_campaigns=[], _campaign_control_gate=lambda action: None,
                            _latest_canonical_photons_snapshot=lambda: dict(x)):
            cmd = core.COMMANDS["SET_CALIBRATION"]
            args = dict(profile="Pinos1", site="Pinos", lap="Peninsula1")
            for active, closing in (({}, []), (None, [{}])):
                core._active_campaign, core._closing_campaigns = active, closing
                self.assertFalse(cmd(args)["success"])
            core._active_campaign, core._closing_campaigns = None, []
            for bad in ({}, dict(profile="Peninsula1"), dict(profile="X"),
                        dict(profile="ClosedQH1", lap=5126.8), dict(profile="X", site="missing", lap=5126.8)):
                self.assertFalse(cmd(bad)["success"])
            for lap in ("", "missing", "NaN", "inf", -1, 0, True, None):
                self.assertFalse(cmd(dict(profile="X", lap=lap))["success"])
            token = self.svc.ambient.token
            self.assertFalse(cmd(dict(profile="Peninsula1", lap=5127))["success"])
            self.assertTrue(cmd(dict(profile="Peninsula1", lap=5126.8))["success"])
            self.assertEqual(self.svc.ambient.token, token)
            self.assertTrue(cmd(args)["success"])
            self.assertFalse(cmd(dict(args, site="Peninsula"))["success"])
            self.assertEqual(self.svc.info(dict(profiles=1))["sites"]["Pinos1"], "Pinos")
        self.svc.close()
        self.boot()
        self.feed(1)
        self.assertEqual((self.svc.gate["site"], self.gate()), ("Pinos", "AWAY"))

    def test_selection_failure_preserves_held_minute_and_profile(self):
        self.boot()
        x = self.feed(360)
        run, held = self.svc.ambient, self.svc.held
        with self.database() as db:
            db.execute("""CREATE TRIGGER offline BEFORE UPDATE ON photons_nor14_selection
                BEGIN SELECT RAISE(ABORT, 'offline'); END""")
        with self.assertRaisesRegex(sqlite3.IntegrityError, "offline"):
            self.svc.select(x, dict(profile="Peninsula2", lap=5126.8))
        self.assertIsNone(self.store.load("Peninsula2", create=True))
        self.assertIs(self.svc.ambient, run)
        self.assertIs(self.svc.held, held)
        self.assertEqual(self.svc.pin()["profile"], "Peninsula1")

    def test_reset_command_uses_raw_witness_and_blocks_campaign_boundaries(self):
        self.save_profile(3, .34, .36)
        self.boot()
        x = self.feed(1)
        x["laser_dac"]["threshold_mv"] = 270
        self.enterContext(patch.object(core._laser_dac, "snapshot", return_value=x["laser_dac"]))
        x["measurement"] = dict(raw_flight_ns=dict(n=800, mean=x["nor12r"]["raw_ns"]))
        x["nor12r"] = core.nor12r.q_result(x)
        with patch.multiple(core, _calibration=self.svc, _active_campaign=None,
                            _closing_campaigns=[], _campaign_control_gate=lambda action: None,
                            _latest_canonical_photons_snapshot=lambda: dict(x)):
            cmd = core.COMMANDS["NOR14_CAL_RESET"]
            self.assertFalse(cmd(dict(profile="other"))["success"])
            for active, closing in (({"campaign": "Field"}, []), (None, [{"campaign": "Field"}])):
                core._active_campaign, core._closing_campaigns = active, closing
                self.assertFalse(cmd({})["success"])
            core._active_campaign, core._closing_campaigns = None, []
            reply = cmd({})
            self.assertTrue(reply["success"], reply)
            self.assertEqual(reply["payload"]["revision"], 4)
        self.assertIsNone(self.store.load(cal.DEFAULT_PROFILE)["reference"])

    def test_frozen_endpoint_trains_and_scores_with_newer_ambient_weights(self):
        pinned = self.save_profile(1, .34, .36)
        self.boot()
        pin = json.loads(json.dumps(self.svc.pin()))
        temp = 35.8268  # Fixture voltages yield q ≈ .655121, well beyond .280.
        before = self.feed(1, temp, pin=pin)["nor14_calibration"]
        self.svc.close()
        newest = self.save_profile(2, .44, .46)
        self.boot()
        self.svc.restore_pin(pin)
        self.feed(369, temp, pin=pin)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), newest)
        x = self.feed(1, temp, pin=pin)
        first = x["nor14_calibration"]
        self.assertAlmostEqual(first["q"], .655121, places=5)
        bg = first["background"]
        self.assertEqual((bg["mode"], bg["revision"], bg["error"]), ("AUTO", 2, None))
        self.assertNotEqual(bg["session"], first["session"])
        self.assertIn("131", self.store.load(cal.DEFAULT_PROFILE)["provisional"])
        next_pin = self.svc.pin()
        self.feed(50, temp, pin=pin)
        learned = self.store.load(cal.DEFAULT_PROFILE)
        self.assertEqual(learned["curves"][cal.POOLED]["131"]["weight"]["n"], 1)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE, 1), pinned)
        # Two newer pins can evict revision 1 from the lookup cache while
        # its active campaign still owns the original snapshot.
        self.assertGreater(self.svc.pin()["revision"], next_pin["revision"])
        # The held minute was predicted at revision 2. Neither the campaign's
        # pin nor the intervening discovery writes may change its score.
        science = self.svc.info()
        self.assertEqual(science["background"]["revision"], learned["revision"])
        self.assertEqual(science["comparison"]["n"], 0)
        report = self.store.report(bg["session"])
        for key, weight in (("q_ps", .44), ("high1_ps", .46), ("fixed_ps", .33)):
            lap = cal.nor14_alpha.preview(x["photons"], weight)["lap_ns"]
            error = (lap - newest["reference"]["lap_ns"]) * 1000
            self.assertAlmostEqual(report["comparison"][key]["mean"], error)
        after = self.feed(1, temp, pin=pin)["nor14_calibration"]
        for c in (first, after):
            self.assertEqual((c["mode"], c["revision"], c["quality"]), ("FROZEN", 1, "ENDPOINT"))
            self.assertEqual(c["lap_ns"], before["lap_ns"])
            self.assertEqual(c["high1"]["lap_ns"], before["high1"]["lap_ns"])
        x = self.feed(1, 30.165, pin=pin, final=True)
        self.assertAlmostEqual(x["nor14_alpha"]["fall_weight"], .34)
        self.assertAlmostEqual(x["nor14_calibration"]["high1"]["fall_weight"], .36)
        science = self.svc.info()
        self.assertGreater(science["received_seconds"]["APPLIED"], 0)
        self.assertGreater(science["received_seconds"]["high1"]["APPLIED"], 0)
        self.assertEqual(self.gate(), "LEARNING")


if __name__ == "__main__":
    unittest.main(verbosity=2)
