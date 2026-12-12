"""STATS owns the existing reverse forward, even with no touchscreen session."""

import asyncio
from contextlib import suppress
import errno
import logging

import websockets
from websockets.exceptions import ConnectionClosed, WebSocketException

RELAY_HOST = "0.0.0.0"  # Preserve the original listener independently of HTTP --host.
RELAY_PORT = 8765
DASHBOARD_HOST = "127.0.0.1"
DASHBOARD_PORT = 8766
RETRY_SECONDS = 3


async def stream_stats(ws, read_frame):
    """Use the phone's snapshot directly, independent of the HTTP port."""
    while True:
        await ws.send(await asyncio.to_thread(read_frame))
        try:
            await asyncio.wait_for(ws.wait_closed(), timeout=1)
            return
        except asyncio.TimeoutError:
            pass


async def _mirror_dashboard(ws):
    # Meteor subscribes once to the screen. Keep it attached across X restarts.
    url = f"ws://{DASHBOARD_HOST}:{DASHBOARD_PORT}/"
    offline_sent = False
    while True:
        try:
            async with websockets.connect(url, open_timeout=3) as screen:
                async for frame in screen:
                    await ws.send(frame)
                    offline_sent = False
        except (OSError, WebSocketException):
            pass
        if not offline_sent:
            await ws.send('{"header":"DASHBOARD OFFLINE","body":[]}')
            offline_sent = True
        await asyncio.sleep(RETRY_SECONDS)


async def handle_socket(ws, read_frame):
    # websockets 14+ puts the handshake path on ws.request.
    if getattr(ws, "request", ws).path == "/stats":
        with suppress(ConnectionClosed):
            await stream_stats(ws, read_frame)
        return

    # Stop the screen connection or its retry loop when the viewer leaves.
    mirror = asyncio.create_task(_mirror_dashboard(ws))
    try:
        await ws.wait_closed()
    finally:
        mirror.cancel()
        with suppress(asyncio.CancelledError, ConnectionClosed):
            await mirror


async def listen(read_frame):
    async def handler(ws):
        await handle_socket(ws, read_frame)

    # An old Dashboard process can still own 8765 during a rolling upgrade.
    warned = False
    while True:
        try:
            return await websockets.serve(handler, RELAY_HOST, RELAY_PORT)
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            if not warned:
                logging.warning("Port %d busy. Waiting for the old listener to exit.", RELAY_PORT)
                warned = True
            await asyncio.sleep(RETRY_SECONDS)


async def serve(read_frame):
    async with await listen(read_frame) as server:
        print(f"ZPNet STATS WebSocket listening on {RELAY_HOST}:{RELAY_PORT}", flush=True)
        await server.serve_forever()
