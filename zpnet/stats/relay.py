"""Serve the phone's STATS snapshot through the existing Dashboard tunnel."""

import asyncio
from contextlib import closing
from http.client import HTTPConnection, HTTPException
import os

from websockets.exceptions import ConnectionClosed


def _read_snapshot():
    # A non-default zpnet-stats --port can be set in Dashboard's environment.
    port = int(os.environ.get("ZPNET_STATS_HTTP_PORT", "8080"))
    with closing(HTTPConnection("127.0.0.1", port, timeout=3)) as connection:
        connection.request("GET", "/stats.json")
        with connection.getresponse() as response:
            if response.status != 200:
                raise ConnectionError(f"STATS HTTP status {response.status}")
            return response.read().decode("utf-8")


async def stream_stats(ws):
    """Send one text frame per refresh without blocking the Dashboard socket."""
    try:
        while True:
            frame = await asyncio.to_thread(_read_snapshot)
            await ws.send(frame)
            try:
                await asyncio.wait_for(ws.wait_closed(), timeout=1)
                return
            except asyncio.TimeoutError:
                pass
    except ConnectionClosed:
        pass
    except (OSError, HTTPException):
        await ws.close(code=1013, reason="ZPNET STATS unavailable")
