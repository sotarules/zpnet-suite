"""zt photons_nor14_convert_test -v [--postgres] (optional TEMP tables only)."""
from contextlib import nullcontext, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_convert as cli
from tests.photons_nor14_calibration_test import row
from zpnet.processes.photons import nor14_calibration as cal


def model(pooled=True):
    m = cal.initial("q", row(1), .33, pooled=pooled)
    m.update(revision=7, reference=dict(sequence=60, lap_ns=5126.8, raw_ns=5140.,
                                      q=.33, rise_ns=5140., fall_ns=5100., high1_mv=360.))
    m["high1"]["curves"][cal.POOLED if pooled else "ASC"]["360"] = dict(
        weight=dict(n=8, mean=.33, m2=.001), error_ps=cal.moments())
    m["high1"]["provisional"] = {"359": dict(current_wf=.3)}
    m["high1"]["offsets_ns"] = {"360": 99.}
    return m


class Conversion(unittest.TestCase):
    def setUp(self):
        self.selection = dict(profile="Peninsula3", sites={"Peninsula1": "Peninsula",
                                                          "Peninsula3": "Peninsula"})
        self.out = self.enterContext(redirect_stdout(StringIO()))

    def test_registered_only_default_alias_and_explicit_names(self):
        self.assertEqual(cli.profiles(self.selection, [], False), ["Peninsula3"])
        self.assertEqual(cli.profiles(self.selection, ["ClosedQH1FI", "peninsula1"], False), ["Peninsula1"])
        self.assertEqual(cli.profiles(self.selection, [], True), ["Peninsula1", "Peninsula3"])
        with self.assertRaisesRegex(ValueError, "Unknown"):
            cli.profiles(self.selection, [cal.BRACKET_PROFILE], False)

    def test_servo_q_341_requires_evidence_on_the_publication_axis(self):
        m = model()
        m.update(reference_policy=cal.FIRST_PAIRED, core_algorithm="DRACONIAN_V5_PEAK_DESCENT")
        m["settings"].update(drive="SERVO_Q", dac=None, threshold_mv=341, target_q=.380)
        m["q_settings"]["threshold_mv"] = 341
        with patch.object(cal.Store, "selection", return_value=self.selection), \
             patch.object(cal.Store, "load", return_value=m):
            # A populated HIGH1 curve is sufficient even if Q has no learned nodes.
            _, plans = cli.prepare(MagicMock(), [], False, True)
            _, new, seconds = plans["Peninsula3"]
            self.assertEqual((new["sensor"], new["high1_from_revision"], seconds), ("high1", 7, 0))
            for key in ("settings", "reference", "curves", "q_settings"):
                self.assertEqual(new[key], m[key])
            for key in ("curves", "provisional"):
                self.assertEqual(new["high1"][key], m["high1"][key])
            m["settings"]["target_q"] = .415
            _, plans = cli.prepare(MagicMock(), [], False, True)
            self.assertEqual(plans["Peninsula3"][1]["settings"]["target_q"], .415)
            m["settings"]["target_q"] = .470
            with self.assertRaisesRegex(ValueError, "0.460"):
                cli.prepare(MagicMock(), [], False, True)
            m["settings"]["target_q"] = .380
            m["high1"]["curves"][cal.POOLED].clear()
            cli.prepare(MagicMock(), [], False, True)  # Local provisional evidence.
            m["high1"]["provisional"].clear()
            m["provisional"] = {"76": dict(current_wf=.30)}
            with self.assertRaisesRegex(ValueError, "NOR14-HIGH1"):
                cli.prepare(MagicMock(), [], False, True)

    def test_apply_rechecks_owner_and_revision(self):
        db = MagicMock()
        with patch.object(cli.subprocess, "check_output", return_value="active\n"), \
             self.assertRaisesRegex(ValueError, "Stop zpnet-photons"):
            cli.save(db, self.selection, {})
        with patch.object(cli, "require_stopped"), patch.object(cal, "Store") as store:
            store.return_value.selection.return_value = self.selection
            store.return_value.load.return_value = dict(revision=8)
            with self.assertRaisesRegex(ValueError, "changed"):
                cli.save(db, self.selection, {"Peninsula3": (7, {}, 0)})
            store.return_value.record.assert_not_called()

    def test_unavailable_archive_requires_explicit_weights_only(self):
        db = MagicMock()
        with patch.object(cal.Store, "selection", return_value=self.selection), \
             patch.object(cal.Store, "load", return_value=model()), \
             patch.object(cli.nor14_history, "rebuild_high1_offsets", side_effect=ValueError("missing")) as replay:
            with self.assertRaisesRegex(ValueError, "--weights-only"):
                cli.prepare(db, [], False, False)
            self.assertEqual(replay.call_args.args[1]["profile"], "Peninsula3")
            _, plans = cli.prepare(db, [], False, True)
            replay.assert_called_once()
            old, new, seconds = plans["Peninsula3"]
            self.assertEqual((old, new["revision"], seconds), (7, 8, 0))
            self.assertEqual(new["high1"]["offsets_ns"], {})
            self.assertEqual(new["high1"]["provisional"], model()["high1"]["provisional"])

    def test_directional_pooling_and_empty_registry_entries(self):
        with patch.object(cal.Store, "selection", return_value=self.selection), \
             patch.object(cal.Store, "load", side_effect=[model(False), model(False), dict(revision=0)]):
            with self.assertRaisesRegex(ValueError, "--weights-only"):
                cli.prepare(MagicMock(), [], False, False)
            _, plans = cli.prepare(MagicMock(), [], True, True)
        self.assertEqual(list(plans), ["Peninsula1"])
        _, new, _ = plans["Peninsula1"]
        self.assertEqual(new["revision"], 8)
        self.assertEqual(new["high1"]["curves"][cal.POOLED]["360"]["weight"]["n"], 8)

    @unittest.skipUnless("--postgres" in sys.argv, "optional temporary PostgreSQL tables")
    def test_replay_and_append_preserve_pinned_revision_and_selection(self):
        from zpnet.shared.db import open_db
        with open_db() as db:
            db.execute("SET search_path TO pg_temp")
            for ddl in (cal.DDL, cal.AUDIT):
                db.execute(ddl.replace("CREATE TABLE", "CREATE TEMP TABLE"))
            db.execute("CREATE TEMP TABLE photons_nor14_selection (id int, settings jsonb)")
            db.execute("INSERT INTO photons_nor14_selection VALUES (1,%s)", (json.dumps(self.selection),))
            db.execute("CREATE TEMP TABLE campaign_detail (id bigint PRIMARY KEY, sequence bigint, "
                       "campaign_type text, campaign text, viable bool, payload jsonb)")
            db.execute("INSERT INTO photons_nor14_calibration "
                       "(profile,revision,source_detail_id,session_id,campaign_id,model) "
                       "VALUES (%s,7,60,'old',0,%s)", (cal.LEGACY_PROFILE, json.dumps(model())))
            for first, q, r, f in ((1, .33, 5140., 5100.), (61, .55, 5127., 5127.)):
                c = dict(profile="Peninsula1", mode="AUTO", session="a", segment=1, q=q,
                         high1=dict(high1_mv=360.), gate=dict(reason="LEARNING"))
                payload = dict(nor14_calibration=c, nor12r=dict(raw_ns=r),
                               nor14_alpha=dict(status="OK", rise_ns=r, fall_ns=f))
                db.execute("INSERT INTO campaign_detail SELECT n,n,'LANTERN',NULL,true,%s::jsonb "
                           "FROM generate_series(%s::int, %s::int) n", (json.dumps(payload), first, 60 if first == 1 else 180))
            db.commit()
            selection, plans = cli.prepare(db, [], True, False)
            self.assertEqual(db.execute("SHOW transaction_read_only").fetchone(), ("on",))
            store = cal.Store(lambda: nullcontext(db))
            self.assertEqual(store.load("Peninsula1"), model())
            db.commit()
            with patch.object(cli, "require_stopped"):
                cli.save(db, selection, plans)
            db.commit()
            new = store.load("Peninsula1")
            self.assertEqual((new["revision"], new["sensor"]), (8, "high1"))
            self.assertEqual(new["reference"], model()["reference"])
            self.assertEqual(new["high1"]["curves"], model()["high1"]["curves"])
            self.assertEqual(new["b_evidence"]["seconds"], 120)
            self.assertLess(new["high1"]["offsets_ns"]["360"], 0.)
            self.assertEqual(store.load("Peninsula1", 7), model())
            self.assertEqual(store.selection(db), self.selection)
            self.assertEqual(db.execute("SELECT mode FROM photons_nor14_runs").fetchall(),
                             [("HIGH1_CONVERSION",)])
            db.commit()
            self.assertEqual(cli.prepare(db, [], True, False)[1], {})


if __name__ == "__main__":
    unittest.main(argv=[s for s in sys.argv if s != "--postgres"])
