"""zt photons_nor14_backfill_cli_test. No database or running daemon needed."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14_backfill as cli
from zpnet.processes.photons import nor14_calibration as cal


class BackfillCLI(unittest.TestCase):
    def setUp(self):
        self.send = self.enterContext(patch.object(cli, "send_command"))
        self.sleep = self.enterContext(patch.object(cli.time, "sleep"))
        self.load = self.enterContext(patch.object(cli.report, "load_coefficients"))
        self.load.return_value = dict(schema=cal.POOLED_SCHEMA, curves={cal.POOLED: {}})
        self.out = self.enterContext(redirect_stdout(StringIO()))
        self.err = self.enterContext(redirect_stderr(StringIO()))

    @staticmethod
    def reply(state):
        return dict(success=True, payload=dict(state=state, token="abc", revision=153,
            result_revision=154 if state == "SAVED" else None, target_ns=5143.858576344,
            profile=cal.DEFAULT_PROFILE, seconds=120, runs=1, slices=6,
            first_detail_id=10, last_detail_id=150,
            q={"66": dict(current_wf=.31, last_sequence=20)},
            high1={"360": dict(current_wf=.27, last_sequence=30)}))

    def test_preview_polls_and_compares_exact_gaps(self):
        self.send.side_effect = [dict(success=True, payload=dict(state="SCANNING", token="abc")),
                                 self.reply("PREVIEW")]
        self.assertEqual(cli.main(["zt"]), 0)
        self.assertEqual([c.kwargs["args"] for c in self.send.call_args_list], [{}, {"status": "abc"}])
        self.load.assert_called_once_with(cal.DEFAULT_PROFILE, 153)
        self.assertNotIn("provisional", self.load.return_value)
        for text in ("5143.858576344", "0.330   wF 0.310000", "360.000   wF 0.270000",
                     "0.2000 <= q <= 0.6000", "0.2000 <= q < 0.3275", "0.3325 < q <= 0.6000",
                     "zt photons_nor14_backfill --apply abc"):
            self.assertIn(text, self.out.getvalue())

    def test_no_op_preview(self):
        self.send.return_value = self.reply("PREVIEW")
        self.send.return_value["payload"].update(q={}, high1={})
        self.assertEqual(cli.main(["zt"]), 0)
        self.assertNotIn("--apply", self.out.getvalue())

    def test_saved_even_if_local_read_fails(self):
        self.send.return_value = self.reply("SAVED")
        self.load.side_effect = ValueError("read failed")
        self.assertEqual(cli.main(["zt", "--apply", "abc"]), 0)
        self.send.assert_called_once()
        self.assertEqual(self.send.call_args.kwargs["args"], {"apply": "abc"})
        self.assertEqual(self.send.call_args.kwargs["retries"], 1)
        self.assertIn("Saved revision 154", self.out.getvalue())
        self.assertIn("read failed", self.err.getvalue())

    def test_refusal_is_final(self):
        self.send.return_value = dict(success=False, message="session changed")
        self.assertEqual(cli.main(["zt", "--apply", "abc"]), 1)
        self.send.assert_called_once()
        self.load.assert_not_called()
        self.assertIn("session changed", self.err.getvalue())

    def test_lost_apply_reply_does_not_retry(self):
        self.send.side_effect = TimeoutError()
        self.assertEqual(cli.main(["zt", "--apply", "abc"]), 1)
        self.send.assert_called_once()
        self.assertIn("Save outcome unknown", self.err.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
