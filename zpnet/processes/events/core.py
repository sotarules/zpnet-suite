"""Persist local EVENTS and despool acknowledged events and campaign rows over REST."""

from __future__ import annotations

import json
import logging
import threading
import time
from datetime import datetime, timezone
from typing import List

import requests

from zpnet.processes.events.campaign_egress import (
    fetch_campaign_rows, install_campaign_egress, mark_campaign_rows,
)
from zpnet.processes.processes import server_setup
from zpnet.shared.constants import (
    Payload,
    ZPNET_REMOTE_HOST,
    HTTP_TIMEOUT,
)
from zpnet.shared.db import open_db
from zpnet.shared.events import create_event
from zpnet.shared.http import gzip_text
from zpnet.shared.logger import setup_logging


# ---------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------

DESPOOL_BATCH_SIZE = 50          # records per HTTP POST
DESPOOL_INTERVAL_S = 5.0         # polling interval when server is reachable
DESPOOL_BACKOFF_S = 60.0         # polling interval when server is unreachable
REMOTE_DESPOOL_ENABLED = True


# ---------------------------------------------------------------------
# EVENTS topic handler (INGRESS)
# ---------------------------------------------------------------------

def on_events(payload: Payload) -> None:
    """
    Handle EVENTS topic payload from Teensy.

    Payload shape (authoritative):
        {
            "events": [
                { "event_type": "...", "payload": {...} },
                ...
            ]
        }

    Semantics:
      • Each item is persisted verbatim
      • No retries
      • No inference
      • Any failure is fatal to this execution context
    """
    for item in payload["events"]:
        create_event(item["event_type"], item.get("payload"))


def on_publication(topic: str, payload: Payload) -> None:
    """Execute one publication that PUBSUB already routed to PI:EVENTS."""
    if topic != "EVENTS":
        raise RuntimeError(f"PI:EVENTS received unexpected static route topic {topic!r}")
    on_events(payload)


# ---------------------------------------------------------------------
# Events despooler helpers (EGRESS)
# ---------------------------------------------------------------------

def _serialize_event(row: dict) -> dict:
    """
    Convert an events DB row into JSON-safe wire format.
    """
    return {
        "id": row["id"],
        "ts": (
            row["ts"].astimezone(timezone.utc).isoformat(timespec="microseconds").replace("+00:00", "Z")
            if isinstance(row.get("ts"), datetime)
            else row.get("ts")
        ),
        "event_type": row["event_type"],
        "payload": row["payload"],
    }


def _fetch_undespooled_events(limit: int) -> List[dict]:
    """
    Fetch undelivered events from PostgreSQL.

    Truth source:
      • despooled IS NULL
      • ordered oldest → newest
    """
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT id, ts, event_type, payload
            FROM zpnet_events
            WHERE despooled IS NULL
            ORDER BY ts ASC, id ASC
            LIMIT %s
            """,
            (limit,),
        )
        rows = cur.fetchall()

    return [_serialize_event(row) for row in rows]


def _mark_events_despooled(ids: List[int]) -> None:
    """
    Mark events as successfully despooled.
    """
    if not ids:
        return

    ts = datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")

    with open_db() as conn:
        cur = conn.cursor()
        cur.executemany(
            """
            UPDATE zpnet_events
            SET despooled = %s
            WHERE id = %s
            """,
            [(ts, event_id) for event_id in ids],
        )


# ---------------------------------------------------------------------
# REST egress
# ---------------------------------------------------------------------

def _post_batch(table, body, headers, ids):
    response = requests.post(f"http://{ZPNET_REMOTE_HOST}/api/{table}", data=body,
                             headers=headers, timeout=HTTP_TIMEOUT, allow_redirects=False)
    response.raise_for_status()
    if response.status_code != 200 or response.json().get("ids") != ids:
        raise RuntimeError(f"[{table}] missing or mismatched receipt for {len(ids)} rows")


def _send_documents(table, documents, ids):
    body, headers = gzip_text("[" + ",".join(documents) + "]", content_type="application/json")
    try:
        _post_batch(table, body, headers, ids)
    except requests.HTTPError as exc:
        if exc.response.status_code != 413 or len(ids) == 1:
            raise
        mid = len(ids) // 2
        _send_documents(table, documents[:mid], ids[:mid])
        _send_documents(table, documents[mid:], ids[mid:])


def _despool_events():
    rows = _fetch_undespooled_events(DESPOOL_BATCH_SIZE)
    if rows:
        ids = [row["id"] for row in rows]
        _send_documents("events", [json.dumps(row, separators=(",", ":")) for row in rows], ids)
        _mark_events_despooled(ids)


def _despool_campaign(table):
    rows = fetch_campaign_rows(table, DESPOOL_BATCH_SIZE)
    if rows:
        _send_documents(table, [r.document for r in rows], [r.id for r in rows])
        mark_campaign_rows(table, rows)


def _despool_loop(table):
    down = False
    prepare_table = table != "events"
    while True:
        try:
            if prepare_table:
                install_campaign_egress(table)
                prepare_table = False
            if table == "events":
                _despool_events()
            else:
                _despool_campaign(table)
            if down:
                logging.info("[%s] despool resumed", table)
                down = False
            time.sleep(DESPOOL_INTERVAL_S)
        except Exception as exc:
            if not down:
                logging.warning("[%s] despool paused: %s", table, exc)
                down = True
            time.sleep(DESPOOL_BACKOFF_S)


# ---------------------------------------------------------------------
# Entrypoint
# ---------------------------------------------------------------------

def run() -> None:
    """
    Start the EVENTS process.

    Execution contexts:
      • Pub/Sub handler via server_setup (EVENTS topic)
      • Events despooler loop thread (optional remote egress)
      • Campaign master and detail despooler threads (optional remote egress)
    """
    setup_logging()

    try:
        # --------------------------------------------------------------
        # Expose the static-route target socket before active service work.  The
        # route itself already exists independently of this process lifetime.
        # --------------------------------------------------------------
        server_setup(
            subsystem="EVENTS",
            publication_handler=on_publication,
            blocking=False,
        )

        if REMOTE_DESPOOL_ENABLED:
            for table in ("events", "campaign_master", "campaign_detail"):
                threading.Thread(target=_despool_loop, args=(table,), daemon=True,
                                 name=table.replace("_", "-") + "-despooler").start()
        else:
            logging.info(
                "[events] remote REST despooling paused; "
                "local ingress and PostgreSQL persistence remain active"
            )

        logging.info("🏁 [events] entering main loop")
        while True:
            time.sleep(3600)

    except Exception:
        logging.exception("💥 [events] unhandled exception in main thread")


if __name__ == "__main__":
    run()
