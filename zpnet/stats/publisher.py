"""One outbound STATS connection. Nothing listens for commands from the relay."""

import asyncio
import inspect
import json
import logging
import re
import ssl

from zpnet.stats.display import display_model


HOST, PORT = "mulecorpus.org", 8443
URI = f"wss://{HOST}:{PORT}/publish"
MAX_BYTES = 32 * 1024
PERIOD = 1.0
MAX_RETRY = 30
LOG = logging.getLogger(__name__)
# WebSocket wire debugging includes the handshake's Authorization header.
WIRE = logging.Logger("stats-uplink", level=logging.CRITICAL + 1)


def public_frame(snapshot):
    text = json.dumps(display_model(snapshot, public=True), ensure_ascii=False, separators=(",", ":"))
    if len(text.encode("utf-8")) > MAX_BYTES:
        raise ValueError("STATS frame exceeds the relay limit")
    return text


def dial(token_file):
    # Optional dependency for the Pi's uplink; no proxy discovery on cellular.
    from websockets.asyncio.client import connect

    token = token_file.read_text(encoding="ascii").strip()
    if not re.fullmatch(r"[0-9a-fA-F]{64}", token):
        raise ValueError("Invalid STATS publisher credential")
    # websockets added automatic proxies in v15. Pin host/port as well as
    # the TLS identity so a redirect cannot move the bearer to another origin.
    options = {"proxy": None} if "proxy" in inspect.signature(connect).parameters else {}
    return connect(
        URI, host=HOST, port=PORT, server_hostname=HOST, ssl=ssl.create_default_context(),
        additional_headers={"Authorization": "Bearer " + token},
        open_timeout=5, close_timeout=2, ping_interval=None, compression=None,
        max_queue=1, max_size=1024, logger=WIRE, **options,
    )


async def send_latest(ws, read_snapshot):
    """One frame in flight. Never drain a queue of old readings after a cell gap."""
    loop = asyncio.get_running_loop()
    start = loop.time()
    text = public_frame(read_snapshot())
    async with asyncio.timeout(5):
        await ws.send(text)
        pong = await ws.ping()
        await pong  # The peer has read through this frame, even on a slow link.
    await asyncio.sleep(max(0, start + PERIOD - loop.time()))


async def publish(read_snapshot, token_file):
    retry = 1
    while True:
        try:
            async with dial(token_file) as ws:
                print("ZPNet STATS publisher connected to Mule Corpus", flush=True)
                while True:
                    await send_latest(ws, read_snapshot)
                    retry = 1
        except Exception as exc:
            # No packet contents, credentials, exception text or server-supplied reasons.
            status = getattr(getattr(exc, "response", None), "status_code", None)
            reason = f"HTTP {status}" if status else type(exc).__name__
            LOG.warning("STATS uplink offline (%s); retry in %ds", reason, retry)
            await asyncio.sleep(retry)
            retry = min(retry * 2, MAX_RETRY)


def run(read_snapshot, token_file):
    asyncio.run(publish(read_snapshot, token_file))
