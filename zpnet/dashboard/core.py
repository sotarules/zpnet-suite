"""800×480 STATS terminal. Only the local STATS service reads instrument data."""

import argparse
import asyncio
from contextlib import suppress
from functools import lru_cache
from http.client import HTTPConnection, HTTPException
import json
import logging
import os
import signal
import time

# This dashboard is visual-only. Never initialize host audio.
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import pygame
import websockets
from websockets.exceptions import ConnectionClosed

from zpnet.stats.relay import DASHBOARD_HOST, DASHBOARD_PORT


OFFLINE = {"sections": [], "status": "NO CONNECTION"}
GREEN = "#00ff00"
LABEL = "#85ff85"
RULE = "#285428"
TONES = {"green": LABEL, "amber": "#ffd35c", "red": "#ff716d"}


def read_display(port):
    # Never use an HTTP proxy or follow a redirect off the Pi.
    conn = HTTPConnection("127.0.0.1", port, timeout=0.8)
    try:
        conn.request("GET", "/display.json")
        response = conn.getresponse()
        if response.status == 200:
            model = json.load(response)
            if model["version"] == 1:
                return model
    except (OSError, HTTPException, ValueError, KeyError, TypeError):
        pass  # STATS may start after the screen, or restart mid-request.
    finally:
        conn.close()
    return OFFLINE


def reading(row):
    return f"{row['value']} {row['unit']}" if row.get("unit") else row["value"]


def mirror_frame(model):
    """Preserve the existing local 8766 header/body wire format."""
    lines = []
    for section in model["sections"]:
        if section["title"]:
            lines.append(section["title"])
        if section.get("badge"):
            lines.append(section["badge"])
        lines.extend(f"{row['label']}  {reading(row)}" for row in section["rows"])
    return json.dumps({"header": model["status"] or "ZPNET STATS", "body": lines})


async def serve_mirror(handler):
    try:
        async with websockets.serve(handler, DASHBOARD_HOST, DASHBOARD_PORT):
            await asyncio.Future()
    except OSError as exc:
        logging.warning("STATS mirror unavailable: %s", exc)


@lru_cache(maxsize=8)
def font(size):
    return pygame.font.SysFont("IBM 3270,3270,DejaVu Sans Mono", size)


def draw(screen, model):
    """Facts across the top. Keep PHOTONS and LANTERN in the left lane."""
    screen.fill("black")
    width, height = screen.get_size()

    def text(value, x, y, w, size, color=GREEN, align="centerx"):
        image = font(size).render(value, True, color)
        if image.get_width() > w:
            image = pygame.transform.smoothscale(image, (w, size))
        rect = image.get_rect(centery=y, **{align: x})
        screen.blit(image, rect)
        return rect

    if not model["sections"]:
        text(model["status"], width // 2, height // 2, width - 24, 30, TONES["amber"])
        return

    facts, *columns = model["sections"]
    for i, row in enumerate(facts["rows"]):
        cell = width // len(facts["rows"])
        center = cell * i + cell // 2
        if i:
            pygame.draw.line(screen, RULE, (i * cell, 9), (i * cell, 59))
        text(row["label"], center, 18, cell - 16, 18, LABEL)
        text(reading(row), center, 46, cell - 16, 24)
    pygame.draw.line(screen, RULE, (0, 69), (width, 69))

    # STATS can be upgraded independently of the dashboard. The PHOTONS
    # strip occupies the first two lines above LANTERN when present.
    photons = columns.pop(0) if columns and columns[0]["title"] == "PHOTONS" else None
    for i, column in enumerate(columns):
        span = width // len(columns)
        left, right = span * i + 14, span * (i + 1) - 14
        if i:
            pygame.draw.line(screen, RULE, (left - 14, 69), (left - 14, height - 35))
        y = 116
        if i == 0 and photons:
            badge = text(photons["badge"], right, 86, right - left - 100, 20,
                         TONES.get(photons["tone"], "#cccccc"), "right")
            text(photons["title"], left, 86, badge.left - left - 8, 19, LABEL, "left")
            detail = photons["rows"][0]
            value = text(reading(detail), right, 109, span // 2, 19, GREEN, "right")
            text(detail["label"], left, 109, value.left - left - 8, 19, GREEN, "left")
            pygame.draw.line(screen, RULE, (left, 125), (right, 125))
            y += 56
        text(column["title"], (left + right) // 2, y - 22, right - left, 24, LABEL)
        if column.get("badge"):
            text(column["badge"], (left + right) // 2, y + 13, right - left, 20,
                 TONES.get(column.get("tone"), "#cccccc"))
            y += 32
        rows = column["rows"]
        if not rows:
            continue
        gaps = sum(8 for row in rows if row.get("gap"))
        step = (height - 35 - y - gaps) // len(rows)
        for row in rows:
            if row.get("gap"):
                y += 8
            center = y + step // 2
            size = min(28 if row.get("emphasis") else 23, step - 2)
            value = text(reading(row), right, center, span // 2, size, GREEN, "right")
            text(row["label"], left, center, value.left - left - 8, min(19, size), LABEL, "left")
            y += step
    if model["status"]:
        text(model["status"], width // 2, height - 16, width - 24, 20, TONES["amber"])


async def run(screen, port):
    latest = OFFLINE
    frame = mirror_frame(OFFLINE)

    async def poll():
        nonlocal latest
        while True:
            start = time.monotonic()
            latest = await asyncio.to_thread(read_display, port)
            await asyncio.sleep(max(0, start + 1 - time.monotonic()))

    async def mirror(ws):
        # No cross-thread client set or send backlog; slow readers skip frames.
        last = None
        with suppress(ConnectionClosed):
            while True:
                if last != frame:
                    last = frame
                    await ws.send(last)
                try:
                    await asyncio.wait_for(ws.wait_closed(), timeout=0.1)
                    return
                except asyncio.TimeoutError:
                    pass

    tasks = [asyncio.create_task(poll()), asyncio.create_task(serve_mirror(mirror))]
    previous = None
    try:
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                    return
            if previous != latest:
                try:
                    draw(screen, latest)
                    frame = mirror_frame(latest)
                except (KeyError, TypeError, ValueError, AttributeError, pygame.error):
                    latest = OFFLINE
                    draw(screen, latest)
                    frame = mirror_frame(latest)
                pygame.display.flip()
                previous = latest
            await asyncio.sleep(0.05)
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stats-port", type=int, default=8080)
    args = parser.parse_args()
    pygame.display.init()
    pygame.font.init()
    try:
        screen = pygame.display.set_mode((800, 480))
        pygame.display.set_caption("ZPNET STATS")
        signal.signal(signal.SIGTERM, lambda *_: pygame.event.post(pygame.event.Event(pygame.QUIT)))
        asyncio.run(run(screen, args.stats_port))
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()
