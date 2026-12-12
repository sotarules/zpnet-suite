"""Exercise the reverse-forward routes on ephemeral loopback ports."""

import asyncio
import json
import socket
import unittest
from unittest.mock import patch

import websockets

from zpnet.stats import relay


class StatsRelayTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.enterContext(patch.multiple(relay, RELAY_HOST="127.0.0.1", RELAY_PORT=0,
                                         RETRY_SECONDS=0.02))

    async def start_relay(self):
        server = await asyncio.wait_for(relay.listen(lambda: '{"clocks_live":true}'), 2)
        await self.enterAsyncContext(server)
        return f"ws://127.0.0.1:{server.sockets[0].getsockname()[1]}"

    async def test_stats_survives_screen_start_and_exit(self):
        # Reserve a port without listening until the remote viewer is attached.
        local = self.enterContext(socket.socket())
        local.bind(("127.0.0.1", 0))
        self.enterContext(patch.object(relay, "DASHBOARD_PORT", local.getsockname()[1]))
        url = await self.start_relay()
        frame = '{"header":"NET","body":["CLOCKS"]}'

        async def screen(ws):
            await ws.send(frame)

        async with websockets.connect(url + "/stats") as stats, websockets.connect(url) as viewer:
            self.assertEqual(await asyncio.wait_for(stats.recv(), 2), '{"clocks_live":true}')
            offline = await asyncio.wait_for(viewer.recv(), 2)
            self.assertEqual(json.loads(offline), {"header": "DASHBOARD OFFLINE", "body": []})
            async with websockets.serve(screen, sock=local):
                self.assertEqual(await asyncio.wait_for(viewer.recv(), 2), frame)
            self.assertEqual(await asyncio.wait_for(viewer.recv(), 2), offline)
            self.assertEqual(await asyncio.wait_for(stats.recv(), 2), '{"clocks_live":true}')

    async def test_old_listener_releases_port_during_upgrade(self):
        old = self.enterContext(socket.socket())
        old.bind(("127.0.0.1", 0))
        old.listen()
        port = old.getsockname()[1]
        with patch.object(relay, "RELAY_PORT", port), \
                patch.object(relay.logging, "warning", side_effect=lambda *_: old.close()) as warn:
            self.assertEqual(await self.start_relay(), f"ws://127.0.0.1:{port}")
        warn.assert_called_once()
