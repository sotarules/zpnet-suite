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

    def feed(self, count, temp=30., *, pin=None, final=False, hdop=.6, fix_offset=0, commit=True, **navigation):
        for _ in range(count):
            self.seq += 1
            x = row(self.seq, temp, name="NOR14Cal1")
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
        backlog = [self.feed(1, commit=False) for _ in range(130)]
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

    def save_profile(self, revision, q_weight, high_weight, *, pooled=True):
        # Make the last visit distinctly different from the mean on both
        # sides of each interpolation interval.
        self.store.load(cal.DEFAULT_PROFILE, create=True)
        model = cal.initial("q", row(1), .33, pooled=pooled)
        model.update(revision=revision, reference=dict(lap_ns=5126.8, raw_ns=5140., sequence=1))
        for part, leg, keys, mean in ((model, "ASC", (55, 56), q_weight),
                                     (model["high1"], "DESC", (378, 379), high_weight)):
            for k in keys:
                w = cal.moments()
                cal.add(w, mean-.05)
                cal.add(w, mean+.05)
                part["curves"][cal.POOLED if pooled else leg][str(k)] = dict(weight=w, last_wf=mean+.05,
                    error_ps=cal.moments(), last_sequence=2, last_campaign="NOR14Cal1")
        run = SimpleNamespace(profile=cal.DEFAULT_PROFILE, token=str(revision),
                              campaign=["NOR14Cal1", 143, "old"], mode="LEARN")
        self.store.record(run, model, {}, 2, True)
        return model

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
        latest = dict(nor12r=dict(schema=core.nor12r.RAW_SCHEMA, lap_ns=5140.))
        with patch.multiple(core, _calibration=self.svc, open_db=db, _active_campaign=None,
                            _closing_campaigns=[], _campaign_start_count=0, _flash_cut_count=0,
                            _last_campaign_transition=None, _campaign_control_gate=lambda action: None,
                            _latest_canonical_photons_snapshot=lambda: latest,
                            _lap_bookend=lambda *a, **kw: 5140.,
                            _request_teensy_campaign_command=lambda *a, **kw: {}):
            first = core.cmd_start(dict(campaign="NOR14Cal1"))
            self.assertTrue(first["success"], first)
            master = json.loads(cur.execute.call_args.args[1][-1])
            self.assertEqual(first["payload"]["nor14_pin"], master["nor14_pin"])
            self.assertEqual(first["payload"]["lap_model"], "NOR14-QFI")
            self.assertEqual(master["nor14_pin"]["revision"], 1)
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
            self.assertEqual(self.gate(), "SCIENCE")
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
        self.feed(419)
        with self.assertLogs(level="ERROR"), patch.object(self.svc.store, "record",
                                                         side_effect=RuntimeError("offline")):
            self.feed(1)
        x = self.feed(120, 30.165)
        self.assertEqual(self.gate(), "STORAGE_ERROR")
        self.assertEqual(self.svc.info()["error"], "offline")
        self.assertAlmostEqual(x["nor14_alpha"]["fall_weight"], .34)
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), saved)

    def test_campaign_discards_held_minute(self):
        self.boot()
        self.feed(419)
        self.assertTrue(self.svc.info(None)["gate"]["pending"])
        pin = self.svc.pin()
        self.assertEqual(pin["revision"], 0)
        # A campaign takes ownership just before the next second would
        # release the first training minute.
        self.feed(1, pin=pin)
        self.assertEqual(self.gate(), "SCIENCE")
        self.assertFalse(self.svc.info(None)["gate"]["pending"])
        self.feed(1, pin=pin, final=True)
        self.feed(400)
        self.assertEqual(self.gate(), "LEARNING")
        self.assertIsNone(self.store.load(cal.DEFAULT_PROFILE, create=True))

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
                         (0, "NO_COVERAGE", "NO_COVERAGE"))
        self.assertEqual(x["nor14_alpha"]["fall_weight"], pin["seed"])
        self.assertIsNone(c["high1"]["lap_ns"])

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
        old = self.save_profile(7, .34, .36)
        self.boot()
        last = self.feed(419)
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
        self.assertEqual(x["nor14_calibration"]["status"], "NO_COVERAGE")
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
        self.assertEqual(new["revision"], 9)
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
        x = self.feed(419)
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

    def test_reset_command_uses_raw_witness_and_blocks_campaign_boundaries(self):
        self.save_profile(3, .34, .36)
        self.boot()
        x = self.feed(1)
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

    def test_campaign_uses_pinned_means_through_restart_and_final(self):
        self.save_profile(1, .34, .36)
        self.boot()
        self.feed(400)
        pin = json.loads(json.dumps(self.svc.pin()))
        self.assertEqual(pin["revision"], 1)
        self.feed(60, pin=pin)
        self.assertEqual(self.gate(), "SCIENCE")
        self.svc.close()
        # A newer model at startup cannot change a recovered science campaign.
        newest = self.save_profile(2, .44, .46)
        self.boot()
        self.svc.restore_pin(pin)
        self.feed(60, pin=pin)
        x = self.feed(400, 30.165, pin=pin)
        c = x["nor14_calibration"]
        self.assertEqual((c["revision"], c["status"], c["high1"]["status"]), (1, "APPLIED", "APPLIED"))
        self.assertAlmostEqual(x["nor14_alpha"]["fall_weight"], .34)
        self.assertAlmostEqual(c["high1"]["fall_weight"], .36)
        science = self.svc.info()
        self.assertGreater(science["received_seconds"]["APPLIED"], 0)
        self.assertGreater(science["received_seconds"]["high1"]["APPLIED"], 0)
        self.assertEqual(science["comparison"]["n"], 0)
        self.assertEqual(self.gate(), "SCIENCE")
        x = self.feed(1, 30.165, pin=pin, final=True)
        self.assertEqual(x["nor14_calibration"]["revision"], 1)
        self.assertEqual(self.gate(), "SCIENCE")
        self.feed(1)
        self.assertEqual(self.gate(), "DWELL")
        self.assertEqual(self.store.load(cal.DEFAULT_PROFILE), newest)


if __name__ == "__main__":
    unittest.main(verbosity=2)
