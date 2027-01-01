"""zt metrics_restart_test — terminal recovery without a live Pi or services."""
from contextlib import redirect_stderr
import io
import logging
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

with patch("threading.Thread.start"):
    from zpnet.metrics import core, readout_blocks as metrics
    from zpnet.shared import campaign_endpoints


class Restart(unittest.TestCase):
    def setUp(self):
        self.path = Path(self.enterContext(TemporaryDirectory()))
        self.enterContext(patch.object(core, "CACHE_PATH", self.path))
        self.console = self.enterContext(redirect_stderr(io.StringIO()))
        self.handler = logging.StreamHandler(self.console)
        self.enterContext(patch.multiple(logging.getLogger(), handlers=[self.handler], level=logging.INFO))

    def test_campaign_poll_during_restart(self):
        for service in ("PHOTONS", "CLOCKS"):
            old = dict(campaign_id=1, active=False)
            new = dict(campaign_id=2, active=False)
            footer = campaign_endpoints.LastCompletedCampaign(service)
            footer.row = old
            with patch.object(campaign_endpoints, "send_command", side_effect=[
                    ConnectionRefusedError("socket restarting"),
                    dict(success=True, payload=dict(campaigns=[new]))]), core._screen_diagnostics():
                worker = threading.Thread(target=footer._refresh)
                worker.start()
                worker.join()
                self.assertEqual(footer.row, old)
                footer._refresh()
                self.assertEqual(footer.row, new)
                print("worker stderr", file=sys.stderr)
        self.assertEqual(self.console.getvalue(), "")
        diagnostics = (self.path / "metrics.log").read_text()
        for message in ("PHOTONS", "CLOCKS", "socket restarting", "Traceback", "worker stderr"):
            self.assertIn(message, diagnostics)
        self.assertIs(sys.stderr, self.console)
        self.assertEqual(logging.getLogger().handlers, [self.handler])

    def test_no_log_directory_and_unwind(self):
        bad = self.path / "file"
        bad.touch()
        with patch.object(core, "CACHE_PATH", bad), self.assertRaises(KeyboardInterrupt):
            with core._screen_diagnostics():
                logging.error("offline")
                print("direct warning", file=sys.stderr)
                raise KeyboardInterrupt
        logging.error("outside curses")
        self.assertEqual(self.console.getvalue(), "outside curses\n")

    def test_live_stale_live_and_manual_repaint(self):
        window = Mock()
        window.getmaxyx.return_value = (25, 100)
        window.getch.side_effect = [ord("L"), 0, 0, 0, 0, 12, ord("q")]
        panel = Mock(side_effect=[["LIVE 1"], ["STALE"], ["LIVE 2"],
                                  ConnectionResetError("broken\nTraceback"), ["LIVE 3"], ["LIVE 4\r\nOK"]])
        with patch.object(core, "READOUTS", [("PHOTONS", panel)]), \
                patch.object(metrics._PHOTONS_LIVE_TAP, "stale", side_effect=[False, True] + [False]*4), \
                patch.object(core, "status_header", return_value="ZPNet"), \
                patch.multiple(core.curses, curs_set=Mock(), use_default_colors=Mock(),
                               can_change_color=Mock(return_value=False), init_pair=Mock(), color_pair=lambda i: i), \
                core._screen_diagnostics():
            core._main(window)
        output = [call.args[2] for call in window.addstr.call_args_list]
        self.assertEqual(output.count("* ZPNet"), 6)
        self.assertEqual(output[1::2], ["LIVE 1", "STALE", "LIVE 2", "PHOTONS UNAVAILABLE   RETRYING",
                                        "LIVE 3", "LIVE 4  OK"])
        self.assertEqual(window.clearok.call_count, 3)
        self.assertEqual(window.refresh.call_count, 6)
        self.assertEqual(self.console.getvalue(), "")

    def test_campaign_metadata_retries_after_outage(self):
        model = metrics._PhotonsReadModel()
        with patch.object(metrics, "_get_lantern_campaign_summaries",
                          side_effect=[ConnectionError("lost\nconnection"), []]) as fetch, \
                patch.object(metrics.time, "monotonic", return_value=100.) as clock, core._screen_diagnostics():
            self.assertEqual(model.get(campaigns=True)[1], "UNAVAILABLE   RETRYING")
            clock.return_value = 104.
            model.get(campaigns=True)
            self.assertEqual(fetch.call_count, 1)
            clock.return_value = 105.
            self.assertEqual(model.get(campaigns=True), ([], None, None))


if __name__ == "__main__":
    unittest.main(verbosity=2)
