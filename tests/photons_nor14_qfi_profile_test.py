"""zt photons_nor14_qfi_profile_test — isolate FI and R500 in one database."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_auto_test as automatic
from tests.photons_nor14_alpha_test import observation
from tests.photons_nor14_calibration_test import row
from zpnet.processes.photons import nor12r, nor14_alpha, nor14_calibration as cal
from zpnet.shared.photons_voltage import QFI4_ACQUISITION_ID


class ProfileIsolation(unittest.TestCase):
    def setUp(self):
        self.rig = automatic.AutomaticTest()
        self.rig.setUp()
        self.addCleanup(self.rig.doCleanups)
        self.store = self.rig.store
        self.store.load("ClosedQH1", create=True)
        # Simulate a pre-upgrade row. Original settings predate capture IDs.
        self.old = cal.initial("q", row(1), .33)
        self.old.update(revision=1, reference=dict(sequence=8, lap_ns=5131., raw_ns=5149.),
                        settings=dict(cadence=1000, delay_ns=4700, dac=45875, drive="NOR12"))
        for part, leg, k in ((self.old, "ASC", "55"), (self.old["high1"], "DESC", "379")):
            part["curves"][leg][k] = dict(weight=dict(n=20, mean=.29, m2=.001),
                error_ps=cal.moments(), last_sequence=4, last_campaign="Before")
        self.insert_old("ClosedQH1")

    def insert_old(self, profile):
        with self.rig.database() as db:
            db.execute("""INSERT INTO photons_nor14_calibration
                (profile, revision, session_id, campaign_id, source_detail_id, model)
                VALUES (%s,1,'old',0,8,%s)""", (profile, json.dumps(self.old)))

    def test_fresh_reference_curves_and_revisions_preserve_archive(self):
        self.rig.boot()
        svc = self.rig.svc
        pin = svc.pin()
        self.assertEqual((pin["profile"], pin["revision"]), ("ClosedQH1FI", 0))
        self.assertEqual(svc.info(dict(profile="ClosedQH1")), cal.describe(self.old))
        self.rig.feed(419)
        before = svc.info()["model"]
        self.assertIsNone(before["reference"])
        self.assertFalse(before["curves"][cal.POOLED])
        self.assertFalse(before["high1"]["curves"][cal.POOLED])
        self.rig.feed(1)
        first = self.store.load("ClosedQH1FI", 1)
        self.assertEqual(first["settings"]["acquisition_id"], QFI4_ACQUISITION_ID)
        self.assertEqual(first["settings"]["pulse_ns"], 4000)
        self.assertEqual(first["settings"]["edge_schema"], "NOR14_GPIO_FALL_IRQ_V1")
        self.assertAlmostEqual(first["reference"]["lap_ns"], 5140 + .33 * (5100 - 5140))
        self.rig.feed(180, 30.165)
        trained = self.store.load("ClosedQH1FI")
        for part, leg, k in ((trained, "ASC", "55"), (trained["high1"], "DESC", "379")):
            self.assertEqual(part["curves"][cal.POOLED][k]["weight"]["n"], 1)
        svc.close()
        self.rig.boot()
        self.assertEqual(self.rig.svc.loaded, trained)
        self.assertEqual(self.store.load("ClosedQH1"), self.old)
        with self.assertRaisesRegex(ValueError, "read-only"):
            self.store.record(SimpleNamespace(profile="ClosedQH1"), trained, {}, 9, True)

    def test_startup_dac_handoff_does_not_bind_manual_receipt(self):
        self.rig.boot()
        svc = self.rig.svc
        for seq, state in enumerate(("WAITING", "WARMUP", "SETTLING"), 1):
            x = row(seq)
            del x["campaign"]
            x["laser_dac"]["mode"] = "MANUAL"
            x["nor12"] = dict(status=state)
            svc.apply(x)
            self.rig.commit(x)
            self.assertIsNone(svc.ambient)
            self.assertEqual(x["nor14_calibration"]["status"], "STARTUP")
            self.assertEqual(nor12r.q_result(x)["source"], "UNAVAILABLE")
        self.rig.seq = 3
        self.rig.feed(1)
        self.assertEqual(svc.ambient.snapshot[0]["settings"]["drive"], "NOR12")
        self.assertEqual(self.rig.gate(), "DWELL")
        x = row(5)
        del x["campaign"]
        x["laser_dac"]["mode"] = "MANUAL"
        x["nor12"] = dict(status="PAUSED")
        svc.apply(x)
        self.assertEqual(x["nor14_calibration"]["status"], "FAULT")
        self.assertEqual(nor12r.q_result(x)["source"], "UNAVAILABLE")
        self.assertEqual(self.store.load("ClosedQH1"), self.old)

    def test_legacy_pin_cannot_select_identical_fi_revision_or_seed(self):
        self.rig.save_profile(1, .33, .36)
        self.rig.boot()
        svc = self.rig.svc
        for revision in (1, 0):
            pin = dict(profile="ClosedQH1", revision=revision, seed=.33, policy=cal.POLICY)
            with self.assertLogs(level="ERROR"), patch.object(svc.store, "load") as load:
                svc.restore_pin(pin)
                load.assert_not_called()
            svc.pin()  # Cache FI revision 1 before presenting a bracket pin.
            x = self.rig.feed(1, pin=pin)
            self.assertEqual(x["nor14_calibration"]["high1"]["status"], "FAULT")
            self.assertEqual(nor12r.q_result(x)["source"], "UNAVAILABLE")
            self.assertEqual(self.rig.gate(), "SCIENCE")

    def test_renaming_old_model_is_not_a_migration(self):
        self.insert_old("ClosedQH1FI")
        with self.assertLogs(level="ERROR"):
            self.rig.boot()
        self.assertIn("QFI4", self.rig.svc.pin()["error"])
        x = self.rig.feed(1)
        self.assertEqual(nor12r.q_result(x)["source"], "UNAVAILABLE")
        self.assertEqual(self.rig.gate(), "HOLD")

    def test_bracket_preview_and_offline_replay_cannot_train_live_fi(self):
        self.rig.boot()
        x = row(1)
        del x["campaign"]
        ph = x["photons"]
        old = observation()["photons"]
        ph["stats"], ph["nor14"] = old["stats"], old["nor14"]
        ph["race"]["pulse_ns"] = 500
        ph["core"]["input_count"] = 4
        x["nor14_alpha"] = nor14_alpha.preview(ph, .33)
        self.assertEqual(x["nor14_alpha"]["status"], "OK")
        replay = cal.initial("q", x, .33)
        self.assertEqual(replay["settings"]["pulse_ns"], 500)
        self.rig.svc.apply(x)
        self.rig.commit(x)
        self.assertEqual(nor12r.q_result(x)["source"], "UNAVAILABLE")
        self.assertEqual(self.rig.gate(), "HOLD")
        self.assertIsNone(self.rig.svc.ambient)
        self.rig.feed(1)
        self.assertEqual(self.rig.gate(), "DWELL")


if __name__ == "__main__":
    unittest.main(verbosity=2)
