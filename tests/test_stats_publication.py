"""STATS contract and cell-link recovery. No instruments or external network."""

import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
import ssl
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import AsyncMock, Mock, patch

from zpnet.stats import publisher
from zpnet.stats.display import display_model


class DisplayTests(unittest.TestCase):
    def test_one_display_includes_campaign_names_but_not_raw_telemetry(self):
        frame = {
            "clocks_live": True, "photons_live": True, "system_time": "05:04:03",
            "altitude": "2,531 (8,304)", "latitude_deg": 34.123456, "longitude_deg": -118.987654,
            "bme_out": "0.00", "bme_pd": "PRIVATE", "norm_tone": "red",
            "norm_advisory": "FAULT: PRIVATE", "optical_fan": "PRIVATE",
            "future_field": {"extra": "PRIVATE"},
            "lantern": {"name": "Pinos", "active": True, "lap_window": "10-MIN",
                        "delta": "-1.234567", "delta_alt": "+30 (+98)"},
            "tempest": {"name": "Peninsula", "active": False, "ppb_window": "PRIVATE",
                        "ocxo1": {"delta_ppb": "PRIVATE", "bookend_delta_ppb": "+0.000000"}},
        }
        local = display_model(frame)
        wire = publisher.public_frame(frame)
        public = json.loads(wire)
        self.assertEqual(public["version"], 1)
        self.assertEqual(public["status"], "")
        self.assertEqual(public, local)
        for secret in ("PRIVATE", "latitude", "longitude", "34.123456", "-118.987654"):
            self.assertNotIn(secret, wire)
        facts, mode, lap, clocks = public["sections"]
        self.assertEqual(mode["badge"], "● MODE UNKNOWN")
        self.assertEqual([r["value"] for r in facts["rows"]],
                         ["05:04:03", "2,531 (8,304)", "---", "---", "0.00"])
        self.assertEqual((lap["title"], lap["badge"]), ("LANTERN - Pinos", "NORM: ● FAULT"))
        self.assertEqual(clocks["title"], "LAST TEMPEST - Peninsula")
        self.assertEqual(clocks["rows"][3]["value"], "+0.000000")
        self.assertEqual(lap["rows"][-1]["value"], "+30 (+98)")

    def test_v1_limits_and_normalization_details(self):
        for note, expected in (
            ("APPLIED", "APPLIED"), ("INTERPOLATED", "INTERPOLATED"), ("CLAMPED", "CLAMPED"),
            ("FIXED 0.33 NO_COVERAGE", "FIXED 0.33 NO_COVERAGE"),
            ("UNAVAILABLE NO_PAIRS", "UNAVAILABLE NO_PAIRS"),
            ("FAULT: DAC", "FAULT · DAC"), ("APPLIED / RECOVERY", "APPLIED / RECOVERY"),
            ("APPLIED / PRIVATE", "APPLIED"), ("UNAVAILABLE PRIVATE", "FAULT"),
        ):
            frame = {"norm_advisory": note, "norm_tone": "red",
                     "lantern": {"name": "Test · <&>\n" + "x" * 110, "active": False}}
            public = json.loads(publisher.public_frame(frame))
            self.assertEqual(public, display_model(frame))
            lap = public["sections"][2]
            self.assertTrue(lap["title"].startswith("LAST LANTERN - Test"))
            self.assertEqual(len(lap["title"]), 96)
            self.assertNotRegex(lap["title"], r"[·<>&\n]")
            self.assertEqual(lap["badge"], "NORM: ● " + expected)

    def test_missing_instrument_is_not_an_uplink_outage(self):
        for frame, feeds in (({}, "CLOCKS + PHOTONS"), ({"clocks_live": True}, "PHOTONS"),
                             ({"photons_live": True}, "CLOCKS")):
            model = json.loads(publisher.public_frame(frame))
            self.assertEqual(model["status"], feeds + " FEED UNAVAILABLE")
            self.assertTrue(all(r["value"] == "---" for s in model["sections"] for r in s["rows"]))

    def test_relay_limit_is_utf8_bytes(self):
        frame = publisher.public_frame({})
        with patch.object(publisher, "MAX_BYTES", len(frame)):
            with self.assertRaises(ValueError):
                publisher.public_frame({})


class UplinkTests(unittest.IsolatedAsyncioTestCase):
    def test_token_only_in_handshake(self):
        path = Path(self.enterContext(TemporaryDirectory())) / "publisher.token"
        token = "a1" * 32
        with patch("websockets.asyncio.client.connect") as connect:
            path.write_text(token + "\nInjected: header")
            with self.assertRaises(ValueError):
                publisher.dial(path)
            connect.assert_not_called()
            path.write_text(token + "\n")
            publisher.dial(path)
            args, kwargs = connect.call_args
            self.assertEqual(args, ("wss://mulecorpus.org:8443/publish",))
            self.assertEqual(kwargs["additional_headers"], {"Authorization": "Bearer " + token})
            self.assertIsNone(kwargs.get("origin"))
            self.assertIsNone(kwargs["compression"])
            self.assertEqual(kwargs["server_hostname"], "mulecorpus.org")
            self.assertTrue(kwargs["ssl"].check_hostname)
            self.assertEqual(kwargs["ssl"].verify_mode, ssl.CERT_REQUIRED)

    async def test_one_in_flight_and_no_replay(self):
        pong = asyncio.get_running_loop().create_future()
        ws = AsyncMock()
        ws.ping.return_value = pong
        read = Mock(return_value={"lap_1s": "5,128.000001"})
        with patch.object(publisher, "PERIOD", 0):
            sending = asyncio.create_task(publisher.send_latest(ws, read))
            await asyncio.sleep(0)
            self.assertFalse(sending.done())
            ws.send.assert_awaited_once()
            pong.set_result(0.05)
            await sending
        self.assertIn("5,128.000001", ws.send.await_args.args[0])
        read.assert_called_once_with()

    async def test_retry_is_bounded_and_resamples_only_after_connect(self):
        attempts, waits, sent = [], [], []
        current = {"lap_1s": "5,128.000000"}

        @asynccontextmanager
        async def connect(_):
            attempts.append(1)
            if len(attempts) <= 7:
                raise OSError("PRIVATE")
            yield AsyncMock()

        async def send(ws, read):
            sent.append(read()["lap_1s"])
            if len(sent) == 2:
                raise ConnectionResetError("PRIVATE")
            if len(sent) == 3:
                raise asyncio.CancelledError

        async def sleep(delay):
            waits.append(delay)
            current["lap_1s"] = f"5,128.{len(waits):06d}"

        with (patch.object(publisher, "dial", connect), patch.object(publisher, "send_latest", send),
              patch.object(asyncio, "sleep", sleep), patch("builtins.print"),
              self.assertLogs(publisher.LOG) as log):
            with self.assertRaises(asyncio.CancelledError):
                await publisher.publish(lambda: current, Path("unused"))
        self.assertEqual(waits, [1, 2, 4, 8, 16, 30, 30, 1])
        self.assertEqual(sent, ["5,128.000007", "5,128.000007", "5,128.000008"])
        self.assertNotIn("PRIVATE", str(log.output))
