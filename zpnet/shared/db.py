"""
ZPNet Shared Database Helper — PostgreSQL Backend (psycopg v3)

This module centralizes all database access policy for ZPNet.

Design principles:
  • Short-lived connections by default; opt-in worker-owned reuse
  • Explicit transaction boundaries
  • Multi-writer safe (PostgreSQL)
  • No global locks
  • Ordered workers retry rolled-back contention through shared policy
  • Other failures remain visible to the caller

Payload semantics:
  • JSON payloads are stored as TEXT
  • Interpretation happens at higher layers

Author: The Mule + GPT
"""

from contextlib import contextmanager
import logging
import os
import sys
import time

import psycopg
from psycopg import sql
from psycopg.rows import dict_row


# ---------------------------------------------------------------------
# Connection configuration
# ---------------------------------------------------------------------

# Prefer environment override, fall back to local defaults.
PG_DSN = os.environ.get(
    "ZPNET_PG_DSN",
    "host=127.0.0.1 dbname=zpnet user=zpnet password=mule",
)


def _env_nonnegative_int(name: str, default: int) -> int:
    """Read one integer PostgreSQL policy knob and fail loud if malformed."""
    raw = os.environ.get(name)
    if raw is None or not raw.strip():
        return int(default)
    try:
        value = int(raw)
    except ValueError as exc:
        raise RuntimeError(f"{name} must be an integer, got {raw!r}") from exc
    if value < 0:
        raise RuntimeError(f"{name} may not be negative, got {value}")
    return value


def _default_application_name() -> str:
    """Return a compact process identity for pg_stat_activity testimony."""
    argv0 = os.path.normpath(sys.argv[0] or "python")
    parts = [part for part in argv0.split(os.sep) if part]
    process = "/".join(parts[-3:]) if parts else "python"
    return f"ZPNET:{process}:{os.getpid()}"


# Bound database waits globally.  A value of 0 disables the corresponding
# PostgreSQL timeout, but the defaults intentionally make indefinite waiting
# impossible.  Long intentional maintenance can override these through the
# environment rather than silently weakening ordinary process behavior.
PG_CONNECT_TIMEOUT_S = _env_nonnegative_int("ZPNET_PG_CONNECT_TIMEOUT_S", 5)
PG_LOCK_TIMEOUT_MS = _env_nonnegative_int("ZPNET_PG_LOCK_TIMEOUT_MS", 5_000)
PG_STATEMENT_TIMEOUT_MS = _env_nonnegative_int(
    "ZPNET_PG_STATEMENT_TIMEOUT_MS", 60_000
)
PG_IDLE_IN_TRANSACTION_TIMEOUT_MS = _env_nonnegative_int(
    "ZPNET_PG_IDLE_IN_TRANSACTION_TIMEOUT_MS", 60_000
)
PG_APPLICATION_NAME = os.environ.get(
    "ZPNET_PG_APPLICATION_NAME", _default_application_name()
).strip() or _default_application_name()

# libpq applies these session settings before the first application statement,
# so a query that is already running server-side is itself covered by the
# statement timeout.  In particular, a dead client cannot leave an unbounded
# historical rewrite running forever and blocking later ZPNet lifetimes.
PG_SESSION_OPTIONS = (
    f"-c lock_timeout={PG_LOCK_TIMEOUT_MS} "
    f"-c statement_timeout={PG_STATEMENT_TIMEOUT_MS} "
    f"-c idle_in_transaction_session_timeout={PG_IDLE_IN_TRANSACTION_TIMEOUT_MS}"
)


# These errors establish that the transaction did not commit. Connection loss
# and statement cancellation do not belong here: they need the caller's
# existing failure handling, not an automatic replay of a possibly committed row.
DB_CONTENTION_ERRORS = (
    psycopg.errors.LockNotAvailable,
    psycopg.errors.DeadlockDetected,
    psycopg.errors.SerializationFailure,
)
DB_CONTENTION_RETRY_S = 0.25
DB_CONTENTION_WARNING_S = 60.0


class DatabaseContentionRetry:
    """Per-item retry policy for an ordered database worker.

    Call retry() only after leaving open_db(), so rollback and connection close
    have completed. A True result asks the owner to replay the entire database
    transaction for the same item. Never replay post-commit actions this way.
    Brief contention is quiet; a sustained blockage is reported once a minute.
    open_db itself cannot replay the body of a caller's with statement.
    """

    def __init__(self, operation: str):
        self.operation = operation
        self.attempts = 0
        self._next_warning = 0.0

    def retry(self, exc: BaseException) -> bool:
        if not isinstance(exc, DB_CONTENTION_ERRORS):
            return False
        now = time.monotonic()
        self.attempts += 1
        if self.attempts == 1:
            self._next_warning = now + DB_CONTENTION_WARNING_S
        if now >= self._next_warning:
            logging.warning(
                "[db] %s still waiting on transaction contention; "
                "retrying same item (attempts=%d sqlstate=%s)",
                self.operation, self.attempts, exc.sqlstate,
            )
            self._next_warning = now + DB_CONTENTION_WARNING_S
        time.sleep(DB_CONTENTION_RETRY_S)
        return True


# ---------------------------------------------------------------------
# Connection helper
# ---------------------------------------------------------------------

def _connect_db(*, row_dict: bool = False):
    return psycopg.connect(
        PG_DSN,
        row_factory=dict_row if row_dict else None,
        connect_timeout=PG_CONNECT_TIMEOUT_S,
        application_name=PG_APPLICATION_NAME,
        options=PG_SESSION_OPTIONS,
    )


def truncate_campaign_tables(cur, lock_timeout):
    """Truncate campaign storage in the caller's recovery-cleanup transaction."""
    cur.execute("SELECT set_config('lock_timeout', %s, true)", (str(lock_timeout),))
    # Stabilize the parent before checking for the optional legacy mirror.
    cur.execute("LOCK TABLE campaign_detail, campaign_master IN ACCESS EXCLUSIVE MODE")
    cur.execute("""
        SELECT 1 FROM pg_constraint
        WHERE contype = 'f' AND confrelid = 'campaign_detail'::regclass
          AND conrelid = to_regclass('clocks_ocxo_endpoint')
    """)
    tables = ["campaign_detail", "campaign_master"]
    if cur.fetchone():
        tables.append("clocks_ocxo_endpoint")
    cur.execute(sql.SQL("TRUNCATE TABLE {} RESTART IDENTITY").format(
        sql.SQL(", ").join(map(sql.Identifier, tables))
    ))
    from zpnet.shared import ocxo_checkpoint
    ocxo_checkpoint.clear(cur)
    return tables


class DatabaseWorkerSession:
    """One ordered worker's connection, with a separate transaction per open().

    Never share this object across threads or nest open() calls. Reuse removes
    per-fragment connection setup without batching commits or holding an idle
    transaction. Rotate between transactions every five minutes. Any exception
    discards the connection (and its uncommitted transaction); only the caller
    decides whether to retry. In particular, a lost commit acknowledgement is
    not proof of rollback and this helper never replays a transaction.
    """

    def __init__(self, *, row_dict: bool = False):
        self._row_dict = row_dict
        self._conn = None
        self._opened_at = 0.0

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()

    def close(self):
        conn, self._conn = self._conn, None
        if conn is not None:
            conn.close()

    @contextmanager
    def open(self):
        if self._conn is not None and time.monotonic() - self._opened_at >= 300.0:
            self.close()
        if self._conn is None:
            self._conn = _connect_db(row_dict=self._row_dict)
            self._opened_at = time.monotonic()
        try:
            yield self._conn
            self._conn.commit()
        except BaseException:
            # PostgreSQL discards an uncommitted transaction on disconnect.
            # A broken connection need not support an explicit ROLLBACK.
            self.close()
            raise


@contextmanager
def open_db(*, row_dict: bool = False):
    """
    Open a PostgreSQL connection with ZPNet policy.

    Args:
        row_dict (bool): If True, rows are returned as dicts
                         (similar to sqlite3.Row).

    Yields:
        psycopg.Connection
    """
    conn = _connect_db(row_dict=row_dict)

    try:
        yield conn
        conn.commit()
    except Exception:
        conn.rollback()
        raise
    finally:
        conn.close()
