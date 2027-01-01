"""
ZPNet Metrics — Full-Screen Generalized Campaign Display

Green-screen curses application for SSH-based system monitoring.
Consumes canonical CLOCKS_V4 and PHOTONS_V1 readouts; campaign_master/campaign_detail
schema interpretation remains isolated in readout_blocks and is not a repaint-engine
concern.
Designed for the road: run from a ThinkPad over SSH, maximized
in Putty with 3270 font.

Controls:
  L        — Lock/unlock display on current readout
  SPACE    — Advance to next readout (when locked)
  S        — Jump to system health and lock the display
  N        — Jump to NOR14 training and lock the display
  W        — Jump to normalization weights and lock the display
  PGUP/PGDN — Page through system status, weights, campaigns or training details
  HOME     — Top of SYSTEM or center the weights on the learned q range
  Ctrl-L   — Repaint the entire terminal without changing page or lock
  Q        — Quit

Display layout:
  Row 0   — White status title; ``* `` prefix indicates display lock
  Row 1   — Status overflow on narrow terminals
  Row 2+  — Readout content; the body itself supplies section spacing

When unlocked, cycles through readouts on a fixed cadence.
When locked, holds the current readout until manually advanced.

Usage:
    python -m zpnet.metrics

Author: The Mule + GPT
"""

import curses
import logging
import math
import time
from contextlib import contextmanager, redirect_stderr
from dataclasses import dataclass
from logging.handlers import RotatingFileHandler
from typing import Callable

from zpnet.shared.constants import CACHE_PATH
from zpnet.shared.logger import setup_logging
from zpnet.metrics.nor14 import PanelLine, WeightPage
from zpnet.metrics.readout_blocks import READOUTS, NormalizationLine, feed_stale, status_header

# ---------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------

REFRESH_INTERVAL_S = 1.0         # screen repaint cadence
CYCLE_INTERVAL_S = 8.0           # auto-advance cadence (when unlocked)
_CONTROLS = str.maketrans({i: " " for i in (*range(32), 127)})


class _ScreenStderr:
    """Keep Python warnings and uncaught worker exceptions off the terminal."""

    def write(self, text):
        if text.rstrip():
            logging.error("%s", text.rstrip())
        return len(text)

    def flush(self):
        pass  # The log handler flushes each record.


@contextmanager
def _screen_diagnostics():
    """Curses must be the only writer to the terminal until wrapper returns."""
    try:
        CACHE_PATH.mkdir(parents=True, exist_ok=True)
        sink = RotatingFileHandler(CACHE_PATH / "metrics.log", maxBytes=1 << 20,
                                   backupCount=1, encoding="utf-8")
        sink.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(threadName)s %(message)s"))
    except OSError:
        sink = logging.NullHandler()

    # setup_logging has already bound its console handler to the original
    # stderr. Redirecting sys.stderr alone still lets a failed RPC draw over us.
    root = logging.getLogger()
    handlers, report_errors = root.handlers, logging.raiseExceptions
    logging.raiseExceptions = False  # A full disk cannot log back into stderr.
    root.handlers = [sink]
    try:
        with redirect_stderr(_ScreenStderr()):
            yield
    finally:
        root.handlers = handlers
        logging.raiseExceptions = report_errors
        sink.close()


@dataclass(frozen=True)
class ReadoutSpec:
    """Core-owned readout registration and body behavior."""

    name: str
    render: Callable[..., list[str]]
    scrollable: bool = False


def _normalize_readout(entry) -> ReadoutSpec:
    """Accept the new descriptor and the legacy ``(name, render)`` tuple."""
    if isinstance(entry, ReadoutSpec):
        return entry
    if len(entry) == 3:
        name, render, scrollable = entry
        return ReadoutSpec(name=name, render=render, scrollable=bool(scrollable))
    name, render = entry
    return ReadoutSpec(name=name, render=render, scrollable=False)


def _page_step(body_height: int) -> int:
    """Move by almost one viewport so adjacent pages retain one context line."""
    return max(1, body_height - 1)


def _photons_visible_lines(lines: list[str], body_height: int) -> list[str]:
    """Keep the fixed headings and newest tail rows on shorter terminals."""
    if len(lines) <= body_height:
        return lines
    for index, line in enumerate(lines):
        columns = line.split()
        if len(columns) < 2 or columns[0] != "SEC":
            continue
        if columns[1] != "LAP" and columns[1:3] != ["RAW", "LAP"]:
            continue
        head, tail = lines[:index], lines[index + 1:]
        if "PAIRS/IN" in columns and len(head) + 2 > body_height:
            # Shorten the live tail before sacrificing any section. On
            # very short terminals omit whole lower-priority sections,
            # retaining one blank line between the remaining sections.
            for name in ("BARO hPa", "mV ", "TEMP ", "GNSS "):
                if len(head) + 2 <= body_height:
                    break
                start = next((i for i, s in enumerate(head) if s.startswith(name)), None)
                if start is not None:
                    end = head.index("", start)
                    del head[start:end + 1]
        row_count = body_height - len(head) - 1
        if row_count <= 0:
            return head[:body_height]
        # Drop the campaign footer if it would hide every live row.
        if "" in tail and len(tail) - tail.index("") >= row_count:
            tail = tail[:tail.index("")]
        return head + [line] + tail[-row_count:]
    return lines[:body_height]


# ---------------------------------------------------------------------
# Curses display engine
# ---------------------------------------------------------------------

def _main(stdscr: curses.window) -> None:
    """
    Main curses loop.

    One fault barrier wraps the entire display lifecycle.
    """
    # ---------------------------------------------------------
    # Terminal setup
    # ---------------------------------------------------------
    curses.curs_set(0)               # hide cursor
    curses.use_default_colors()
    stdscr.nodelay(True)             # non-blocking getch
    stdscr.keypad(True)              # decode navigation keys such as PGUP/PGDN

    # Redefine the ANSI green/white palette entries when the terminal permits
    # mutable colors. GNOME Terminal/VTE supports this; PuTTY commonly does not.
    # On immutable terminals, retain their existing ANSI palette definitions.
    # curses RGB components use 0..1000.
    if curses.can_change_color():
        curses.init_color(curses.COLOR_GREEN, 0, 1000, 0)          # #00FF00
        curses.init_color(curses.COLOR_WHITE, 1000, 1000, 1000)   # #FFFFFF

    # Green body and white title on the terminal's default background.
    # Using curses.COLOR_BLACK here forces ANSI palette color 0, which is not
    # necessarily the terminal's actual background (for example, GNOME Terminal
    # may render it as a dark purple/navy).  Since use_default_colors() is active,
    # -1 preserves the terminal's configured background exactly.
    curses.init_pair(1, curses.COLOR_GREEN, -1)
    curses.init_pair(2, curses.COLOR_WHITE, -1)

    curses.init_pair(3, curses.COLOR_YELLOW, -1)
    curses.init_pair(4, curses.COLOR_RED, -1)
    curses.init_pair(5, curses.COLOR_CYAN, -1)
    COLOR_WARNING = curses.color_pair(3)
    COLOR_NORMAL = curses.color_pair(1)
    COLOR_HEADER = curses.color_pair(2) | curses.A_BOLD
    panel_colors = {
        "title": COLOR_HEADER, "dim": curses.color_pair(2) | curses.A_DIM,
        "once": COLOR_WARNING, "repeat": COLOR_NORMAL, "many": COLOR_NORMAL | curses.A_BOLD,
        "active": COLOR_HEADER | curses.A_REVERSE, "warning": COLOR_WARNING | curses.A_BOLD,
        "error": curses.color_pair(4) | curses.A_BOLD, "estimate": curses.color_pair(5),
    }

    # ---------------------------------------------------------
    # State
    # ---------------------------------------------------------
    readouts = [_normalize_readout(entry) for entry in READOUTS]
    readout_index = 0
    locked = False
    weights = WeightPage()
    shortcuts = {"sS": "SYSTEM", "nN": "NOR14", "wW": "NORMALIZATION"}
    jumps = {ord(key): name for keys, name in shortcuts.items() for key in keys}
    navigation = {curses.KEY_PPAGE: -1, curses.KEY_NPAGE: 1, curses.KEY_HOME: None}
    scroll_offsets = {readout.name: 0 for readout in readouts}
    readout_top_identity = {readout.name: None for readout in readouts}
    last_cycle_time = time.monotonic()
    next_repaint_time = time.monotonic()
    waiting = False

    # ---------------------------------------------------------
    # Main loop
    # ---------------------------------------------------------
    while True:
        # -----------------------------------------------------
        # Input handling
        # -----------------------------------------------------
        # Publications and metadata update caches; only this clock schedules
        # periodic repaints. Keyboard/resize events still wake immediately.
        remaining = next_repaint_time - time.monotonic()
        stdscr.timeout(max(0, math.ceil(remaining * 1000)))
        key = stdscr.getch()

        if key == -1 and time.monotonic() < next_repaint_time:
            continue

        if key == ord("q") or key == ord("Q"):
            break

        elif key == ord("l") or key == ord("L"):
            locked = not locked
            last_cycle_time = time.monotonic()

        elif key in jumps:
            name = jumps[key]
            readout_index = next(i for i, r in enumerate(readouts) if r.name == name)
            scroll_offsets[name] = 0
            locked = True

        elif key == ord(" "):
            if locked:
                readout_index = (readout_index + 1) % len(readouts)
                scroll_offsets[readouts[readout_index].name] = 0

        elif readouts[readout_index].name == "NORMALIZATION" and key in navigation:
            locked = True

        elif readouts[readout_index].name == "SYSTEM" and key == curses.KEY_HOME:
            scroll_offsets["SYSTEM"] = 0
            locked = True

        elif key in (curses.KEY_PPAGE, curses.KEY_NPAGE):
            readout = readouts[readout_index]
            if readout.scrollable:
                if readout.name == "SYSTEM":
                    locked = True
                max_y, _ = stdscr.getmaxyx()
                body_height = max(1, max_y - 2)
                step = _page_step(body_height)
                current = scroll_offsets.get(readout.name, 0)
                if key == curses.KEY_PPAGE:
                    scroll_offsets[readout.name] = max(0, current - step)
                else:
                    scroll_offsets[readout.name] = current + step

        # -----------------------------------------------------
        # Auto-cycle (when unlocked)
        # -----------------------------------------------------
        if not locked:
            now = time.monotonic()
            if now - last_cycle_time >= CYCLE_INTERVAL_S:
                readout_index = (readout_index + 1) % len(readouts)
                scroll_offsets[readouts[readout_index].name] = 0
                last_cycle_time = now

        # -----------------------------------------------------
        # Fetch data
        # -----------------------------------------------------
        readout = readouts[readout_index]
        readout_name = readout.name

        was_waiting = waiting
        try:
            waiting = feed_stale(readout_name)
            if readout_name == "NORMALIZATION":
                rows, cols = stdscr.getmaxyx()
                lines = readout.render(weights, rows - 2, navigation.get(key, 0), cols - 1)
            elif readout_name in ("NOR14", "SYSTEM"):
                lines = readout.render(max(1, stdscr.getmaxyx()[1] - 1))
            else:
                lines = readout.render()
        except Exception:
            logging.exception("[metrics] could not render %s", readout_name)
            waiting = True
            lines = [PanelLine(("warning", f"{readout_name} UNAVAILABLE   RETRYING"))]

        # -----------------------------------------------------
        # Render
        # -----------------------------------------------------
        if key in (12, curses.KEY_RESIZE) or (was_waiting and not waiting):
            # erase() alone leaves curses' physical screen cache intact.
            stdscr.clearok(True)
        stdscr.erase()
        max_y, max_x = stdscr.getmaxyx()
        body_height = max(0, max_y - 2)

        # At 120 x 24 the SYSTEM tables fit if we close the three gutters.
        if readout_name == "SYSTEM" and len(lines) > body_height:
            compact = [line for line in lines if line]
            if len(compact) <= body_height:
                lines = compact

        scroll_offset = 0
        max_scroll = max(0, len(lines) - body_height)
        if readout.scrollable and not waiting:
            # The first body line is a stable identity token supplied by the
            # readout.  A new newest campaign resets CAMPAIGNS to the top, while
            # ordinary live value changes do not disturb the operator's position.
            top_identity = lines[0][1:] if lines and lines[0].startswith("\0") else None
            previous_identity = readout_top_identity.get(readout.name)
            if previous_identity is not None and top_identity != previous_identity:
                scroll_offsets[readout.name] = 0
            readout_top_identity[readout.name] = top_identity

            if lines and lines[0].startswith("\0"):
                lines = lines[1:]
                max_scroll = max(0, len(lines) - body_height)
            scroll_offset = min(scroll_offsets.get(readout.name, 0), max_scroll)
            scroll_offsets[readout.name] = scroll_offset

        # Row 0 — white status title. Match the dashboard convention: the
        # title itself carries the lock state as a leading ``* `` marker.
        title_prefix = "* " if locked else ""
        try:
            header = status_header(max_x - 1 - len(title_prefix))
        except Exception:
            header = "STATUS: ERROR"
        try:
            for row, text in enumerate((title_prefix + header.lstrip()).splitlines()[:2]):
                stdscr.addstr(row, 0, text[:max_x - 1].translate(_CONTROLS), COLOR_HEADER)
        except curses.error:
            pass

        # The body starts on row 2 in both header layouts.
        visible_lines = lines[scroll_offset:scroll_offset + body_height]
        if readout_name == "PHOTONS":
            visible_lines = _photons_visible_lines(lines, body_height)
        for i, line in enumerate(visible_lines):
            row = 2 + i
            if row >= max_y:
                break
            # Keep error text and server-provided labels in their own row.
            text = line[:max_x - 1].translate(_CONTROLS)
            try:
                stdscr.addstr(row, 0, text, COLOR_NORMAL)
                if isinstance(line, PanelLine):
                    for start, end, role in line.spans:
                        if start < len(text):
                            stdscr.chgat(row, start, min(len(text), end) - start, panel_colors[role])
                if isinstance(line, NormalizationLine) and line.lamp_start < len(text):
                    color = {"red": curses.color_pair(4), "amber": COLOR_WARNING,
                             "idle": COLOR_HEADER, "green": COLOR_NORMAL}[line.tone]
                    stdscr.chgat(row, line.lamp_start, len(text)-line.lamp_start, color | curses.A_BOLD)
            except curses.error:
                pass

        stdscr.refresh()
        now = time.monotonic()
        if now >= next_repaint_time:
            # Keep the one-second cadence independent of render time or keys.
            # A slow repaint skips elapsed slots instead of issuing a burst.
            elapsed_slots = int((now - next_repaint_time) / REFRESH_INTERVAL_S) + 1
            next_repaint_time += elapsed_slots * REFRESH_INTERVAL_S


# ---------------------------------------------------------------------
# Entrypoint
# ---------------------------------------------------------------------

def run() -> None:
    """
    Launch the metrics terminal.

    Not a systemd service — run interactively over SSH.
    """
    setup_logging()

    try:
        with _screen_diagnostics():
            curses.wrapper(_main)
    except KeyboardInterrupt:
        pass
    except Exception:
        logging.exception("💥 [metrics] unhandled exception")
        raise
