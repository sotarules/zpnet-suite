"""The Pi phone display must work without Internet, Dashboard or publisher."""

from http.client import HTTPConnection
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import patch

from zpnet.stats import core, publisher


class LocalPhoneTests(unittest.TestCase):
    def setUp(self):
        self.font = Path(self.enterContext(TemporaryDirectory())) / "3270.ttf"
        self.frame = {"clocks_live": True, "photons_live": True,
                      "system_time": "12:00:01", "private": "raw only"}
        self.enterContext(patch("http.server.BaseHTTPRequestHandler.log_message"))

    def start(self):
        with patch("socket.getfqdn", side_effect=AssertionError("unexpected DNS lookup")):
            server = self.enterContext(core.phone_server(
                ("127.0.0.1", 0), self.font, self.frame.copy, lambda: json.dumps(self.frame)))
        worker = threading.Thread(target=server.serve_forever, args=(.02,), daemon=True)
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(server.shutdown)
        self.port = server.server_port

    def get(self, path):
        conn = HTTPConnection("127.0.0.1", self.port, timeout=2)
        try:
            conn.request("GET", path, headers={"Host": f"zpnet.local:{self.port}"})
            response = conn.getresponse()
            return response.status, response.headers, response.read()
        finally:
            conn.close()

    def test_offline_page_and_live_display_use_only_the_pi(self):
        self.font.write_bytes(b"local font")
        self.start()
        status, headers, page = self.get("/")
        self.assertEqual(status, 200)
        self.assertEqual(headers.get_content_type(), "text/html")
        self.assertIn(b'fetch("/display.json"', page)
        self.assertNotIn(b"://", page)
        self.assertEqual(self.get("/?bookmark")[2], page)
        self.assertEqual(self.get("/3270.ttf")[2], b"local font")
        for stamp in ("12:00:01", "12:00:02"):
            self.frame["system_time"] = stamp
            status, headers, body = self.get("/display.json")
            self.assertEqual(status, 200)
            self.assertEqual(headers["Cache-Control"], "no-store")
            self.assertEqual(json.loads(body), json.loads(publisher.public_frame(self.frame)))
            self.assertIn(stamp.encode(), body)
            self.assertNotIn(b"raw only", body)
        self.assertEqual(json.loads(self.get("/stats.json")[2]), self.frame)
        self.assertEqual(self.get("/publish")[0], 404)

    def test_missing_font_does_not_stop_stats_and_missing_feeds_clear(self):
        with self.assertLogs(level="WARNING"):
            self.start()
        self.assertEqual(self.get("/")[0], 200)
        self.assertEqual(self.get("/3270.ttf")[0], 404)
        self.frame.clear()
        model = json.loads(self.get("/display.json")[2])
        self.assertEqual(model["status"], "CLOCKS + PHOTONS FEED UNAVAILABLE")

    def test_default_lan_listener_with_publisher_enabled(self):
        with (patch.object(core, "create_pubsub_cache"),
              patch.object(core, "phone_server") as serve,
              patch.object(core.threading, "Thread") as thread, patch("builtins.print"),
              patch.dict(core.os.environ, ZPNET_STATS_TOKEN_FILE="/unused/token"),
              patch("sys.argv", ["stats"])):
            core.main()
        self.assertEqual(serve.call_args.args[0], ("0.0.0.0", 8080))
        self.assertIn(publisher.run, [c.kwargs["target"] for c in thread.call_args_list])
        serve.return_value.__enter__.return_value.serve_forever.assert_called_once()
