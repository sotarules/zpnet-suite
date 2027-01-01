"""
ZPNet Metrics Readout Blocks — Generalized Campaign Detail Edition

Data source:
  CLOCKS_V4 owns the clock operator view and PHOTONS_V1 owns the optical
  operator view.  Both are canonical always-on instruments with optional
  campaign decoration. Campaign comparisons use the campaign lists.
  Metrics never waits for or reads TIMEBASE.
  The title bar polls Pi/Teensy SYSTEM separately so thermal telemetry keeps
  updating even if an instrument stream stops.

Stats policy:
  Lead with published one-second LAP and producer-authored 60-second OCXO PPB.
  Campaigns delimit observations; start/end readings and altitudes are saved
  bookends in their recorded window. Never substitute campaign means for PPB.
  The rolling PHOTONS tail retains the actual one-second PUBSUB publications.
  PostgreSQL remains the authority for durable history.

Clock row doctrine:
  The dense operator table shows GNSS, VCLOCK, OCXO1, and OCXO2 only.
  GN_RAW and DWT remain available in CLOCKS/focused diagnostics but are omitted
  here because they are not primary TEMPEST science clocks.
  VALUE is the Beta-authored campaign-relative clockface while a campaign is
  active; otherwise it is the canonical always-on instrument clockface.
  LIVE shows the current OCXO interval offset and the producer-authored PPB windows.
  DAC MEAN remains the separate Pi-recorded actuator population; it never
  resets the running servo.
  CAMP VOLTS derives from that fractional mean at nominal 5 V / 65536 codes.
  DAC N counts recorded eligible samples; DAC FROM identifies recording onset.
  Legacy campaigns have no DAC recording; missing history is not backfilled.
  RES is the firmware-published residual for the prior PPS interval.

Column layout (clock rows):
  CLOCK  NANOSECONDS
  LIVE  1-SEC  60-SEC  10-MIN  1-HOUR  8-HOUR  24-HOUR
  CYCLES  PREDICTED  ACTUAL  RES

Column layout (DAC rows):
  OCXO   VOUT   MEAN_V
  With a baseline: BASELINE_V   DELTA_V   DELTA_PPB
  MEAN_V uses the campaign mean while active, otherwise the system mean.
  DELTA_V is that same mean minus BASELINE_V.
  Raw DAC codes, dither and Welford populations remain in the source reports.

Column layout (INT rows):
  NAME   END_GNSS_NS   DELTA_NS
"""

import json
import logging
import math
import socket
import threading
import time
from collections import deque
from fractions import Fraction

from zpnet.metrics import nor14, photons_alpha as alpha_panel, system as system_panel
from zpnet.processes.processes import PUBSUB_TAP_SOCKET, create_pubsub_cache, send_command
from zpnet.shared.campaign_endpoints import last_lantern, last_tempest
from zpnet.shared.display_format import (
    altitude_text as _altitude_text, fixed_fraction_cell as _fixed_fraction_cell,
    ocxo_tau, photons_model_label, RtdDisplay, window_label as _window_label,
)
from zpnet.shared.db import open_db
from zpnet.shared.nor14_grid import POLICY as GRID_POLICY
from zpnet.shared.photons_readiness import LABELS as SCIENCE_LABELS
from zpnet.shared.photons_advisory import (
    NOR15_SERVO_Q_REVISION, advisory, nor12_control, q_revision_note, recovery_status, _photons_race_health,
)
from zpnet.shared.photons_voltage import (
    HIGH1_VOLTAGE_SOURCE, NOR10_MODEL, NOR11_MODEL, fragment_high1, voltage_adjustment,
    HIGH1_MODEL, NOR12_SECONDS, Q_MODELS,
)

# AD5693R doctrine mirrors Pi CLOCKS, the sole actuator authority:
# internal 2.5 V reference, 2x gain, nominal 0..5 V output span, with the
# OCXO EFC path hard-limited to the 3.3 V equivalent code.
DAC_INTERNAL_REF_VOLTAGE = 2.5
DAC_OUTPUT_GAIN = 2.0
DAC_OUTPUT_FULL_SCALE_VOLTAGE = 5.0
DAC_SAFE_MAX_OUTPUT_VOLTAGE = 3.3
DAC_CODE_SCALE = 65536.0

# Approximate physical tuning slopes from the reversible +/-8-code witness
# run (12-second plateaus), rounded from the companion-subtracted medians.
# These fixed reporting coefficients never affect clocks or servo feedback.
# DELTA_PPB uses the mean code difference after removing the corresponding
# mean decay corrections. Lower corrected voltage implies a faster oscillator
# at the baseline voltage. Six decimal
# PPB places resolve 1 fs over 1 s; that is resolution, not calibration accuracy.
DAC_DELTA_PPB_PER_CODE = {"ocxo1": Fraction(364, 1000), "ocxo2": Fraction(384, 1000)}
DAC_REPORT_VOLTS_PER_CODE = Fraction(5, 65536)

DAC_MIN_CODE = 0.0
DAC_MAX_CODE = float(
    int((DAC_SAFE_MAX_OUTPUT_VOLTAGE / DAC_OUTPUT_FULL_SCALE_VOLTAGE) * DAC_CODE_SCALE)
)

PPB_BUCKET_KEYS = ("60_sec", "10_min", "60_min", "8_hour", "24_hour")

CLOCKS_TOPIC = "CLOCKS"
PHOTONS_TOPIC = "PHOTONS"
CLOCKS_RECOVERY_CONFIG_KEY = "CLOCKS_RECOVERY"
PHOTONS_RECOVERY_CONFIG_KEY = "PHOTONS_RECOVERY"
CAMPAIGN_TYPE_LANTERN = "LANTERN"
# Legacy voltage windows need four prior seconds and one predecessor
# to detect a DAC step. RAW can display the entire bounded tap history.
PHOTONS_ROLLING_ROWS = 20
# 100,000.000000 ns fits without shifting adjacent mean/temperature columns.
PHOTONS_MEAN_WIDTH = 14

_LIVE_CACHE = create_pubsub_cache(CLOCKS_TOPIC)


HEADER_POLL_INTERVAL_S = 2.0
HEADER_MAX_AGE_S = 6.0


class _HeaderTelemetry:
    """One background RPC per source; repaint never waits for hardware.

    Pi thermal monitoring is frequent, but the Teensy die reading is an
    independent slow diagnostic. A periodic SYSTEM.REPORT must not add 2 Hz
    command traffic to our clock and optical acquisition processes.
    """

    def __init__(self, machine: str, command: str, *,
                 poll_interval_s: float = HEADER_POLL_INTERVAL_S,
                 max_age_s: float = HEADER_MAX_AGE_S):
        self._machine = machine
        self._command = command
        self._poll_interval_s = poll_interval_s
        self._max_age_s = max_age_s
        self._lock = threading.Lock()
        self._thread = None
        self._payload = {}
        self._sampled_at = 0.0

    def get(self) -> dict:
        with self._lock:
            if self._thread is None:
                self._thread = threading.Thread(
                    target=self._run,
                    name=f"metrics-header-{self._machine.lower()}",
                    daemon=True,
                )
                self._thread.start()
            if time.monotonic() - self._sampled_at > self._max_age_s:
                return {}
            return self._payload

    def _run(self):
        while True:
            sampled_at = time.monotonic()
            try:
                response = send_command(
                    machine=self._machine,
                    subsystem="SYSTEM",
                    command=self._command,
                    retries=1,
                )
                if response.get("success") and isinstance(response.get("payload"), dict):
                    with self._lock:
                        self._payload = response["payload"]
                        self._sampled_at = sampled_at
            except Exception:
                # An unavailable command plane must not freeze the UI. The
                # previous reading expires rather than looking current forever.
                pass
            time.sleep(self._poll_interval_s)


_HEADER_PI = _HeaderTelemetry("PI", "REPORT_METRICS")
_HEADER_TEENSY = _HeaderTelemetry("TEENSY", "REPORT", poll_interval_s=20.0,
                                  max_age_s=60.0)


class _RollingPubSubTap:
    """Retain one topic's latest payload plus bounded arrival-ordered history."""

    def __init__(self, topic: str, *, max_payloads: int, reconnect_s: float = 1.0):
        if not str(topic):
            raise ValueError("rolling PUBSUB tap requires a topic")
        if int(max_payloads) < 2:
            raise ValueError("rolling PUBSUB tap requires at least two payload slots")
        self._topic = str(topic)
        self._reconnect_s = float(reconnect_s)
        self._lock = threading.Lock()
        self._payloads = deque(maxlen=int(max_payloads))
        self._last_photons_key = None
        self._last_received = 0.0
        self._error = None
        self._thread = None

    def start(self):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return self
            self._thread = threading.Thread(
                target=self._listen_loop,
                name=f"zpnet-metrics-tail-{self._topic.lower()}",
                daemon=True,
            )
            self._thread.start()
        return self

    def latest(self) -> dict:
        self.start()
        with self._lock:
            return dict(self._payloads[-1]) if self._payloads else {}

    def history(self) -> list[dict]:
        self.start()
        with self._lock:
            return [dict(payload) for payload in self._payloads]

    def age_s(self) -> float:
        with self._lock:
            return time.monotonic() - self._last_received

    def stale(self) -> bool:
        return self.age_s() > 4.0

    def error(self) -> str | None:
        self.start()
        with self._lock:
            return self._error

    def _receive(self, payload: dict) -> None:
        with self._lock:
            if self._topic == PHOTONS_TOPIC:
                key = alpha_panel.publication_key(payload)
                if key is not None and key == self._last_photons_key:
                    return
                self._last_photons_key = key
            self._payloads.append(dict(payload))
            self._last_received = time.monotonic()
            self._error = None

    def _listen_loop(self) -> None:
        subscribe = (
            json.dumps(
                {"type": "set_topics", "topics": [self._topic]},
                separators=(",", ":"),
            ).encode("utf-8")
            + b"\n"
        )

        while True:
            try:
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
                    sock.settimeout(2.0)
                    sock.connect(PUBSUB_TAP_SOCKET)
                    sock.settimeout(None)
                    with sock.makefile("rwb") as stream:
                        stream.write(subscribe)
                        stream.flush()
                        with self._lock:
                            self._error = None

                        for raw in stream:
                            try:
                                msg = json.loads(raw.decode("utf-8"))
                            except Exception:
                                continue
                            if not isinstance(msg, dict) or msg.get("type") != "publish":
                                continue
                            if str(msg.get("topic") or "") != self._topic:
                                continue
                            payload = msg.get("payload")
                            if not isinstance(payload, dict):
                                continue
                            campaign = payload.get("campaign") or {}
                            if self._topic == PHOTONS_TOPIC and campaign.get("final"):
                                last_lantern.remember_final(campaign)
                            self._receive(payload)
            except Exception as exc:
                with self._lock:
                    self._error = str(exc)
                time.sleep(self._reconnect_s)


_PHOTONS_LIVE_TAP = _RollingPubSubTap(
    PHOTONS_TOPIC,
    max_payloads=PHOTONS_ROLLING_ROWS + NOR12_SECONDS,
).start()
_PHOTONS_RTD = RtdDisplay()
_CLOCKS_RTD = RtdDisplay()

# ---------------------------------------------------------------------
# Data fetchers
# ---------------------------------------------------------------------

def _get_system_snapshot() -> dict:
    """Return latest CLOCKS without command/response traffic."""
    return _LIVE_CACHE.get(CLOCKS_TOPIC) or {}


def _monitor_root() -> dict:
    """Return the CLOCKS publication itself.

    PubSubTapCache already removes the transport envelope and returns the
    published payload.  CLOCKS also legitimately contains a top-level
    ``payload`` block for Teensy Payload allocator/serialization metrics; that
    block is data, not another message envelope.  Unwrapping it hides sibling
    surfaces such as ``clocks``, ``features``, and ``gnss``.
    """
    return _get_system_snapshot()


def _get_pi_clocks_report() -> dict:
    """Return one presentation view over the canonical CLOCKS_V4 surfaces."""
    root = _monitor_root()
    clocks = root.get("clocks")
    if not isinstance(clocks, dict):
        return {}

    report = dict(clocks)
    campaign = root.get("campaign") if isinstance(root.get("campaign"), dict) else {}
    public_count = _to_int(campaign.get("public_count"))
    state = str(campaign.get("state") or "STOPPED").upper()

    report["gnss_altitude_m"] = (root.get("gnss") or {}).get("altitude_m")
    report["campaign_delta"] = campaign
    report["campaign_present"] = bool(campaign) and state != "STOPPED"
    report["campaign_state"] = state
    report["campaign"] = campaign.get("name") if campaign else None
    report["campaign_type"] = "TEMPEST" if campaign.get("schema") == "TEMPEST_FRAGMENT_V1" else None
    report["campaign_elapsed"] = _seconds_to_hms(public_count) if public_count is not None else "00:00:00"
    report["instrument_elapsed"] = _seconds_to_hms(_to_int(clocks.get("instrument_age_seconds")) or 0)
    report["published_at_utc"] = root.get("published_at_utc")
    return report


def _seconds_to_hms(seconds) -> str:
    value = _to_int(seconds)
    if value is None or value < 0:
        value = 0
    return f"{value // 3600:02d}:{(value % 3600) // 60:02d}:{value % 60:02d}"


# ---------------------------------------------------------------------
# GNSS normalization
# ---------------------------------------------------------------------

def _merge_missing(dst: dict, src: dict | None) -> dict:
    if not isinstance(src, dict):
        return dst
    for key, value in src.items():
        if value is not None and dst.get(key) is None:
            dst[key] = value
    return dst


def _derive_gnss_lock_quality(g: dict) -> str:
    """Return binary GNSS/PPS readiness from zpnet-gnss receiver testimony.

    Satellite count and HDOP do not determine discipline/PPS readiness.
    """
    freq_mode = str(g.get("freq_mode_name") or "").upper()
    time_status = str(g.get("time_status") or "").upper()
    pps_sync = str(g.get("pps_sync") or "").upper()
    traim = str(g.get("traim") or "").upper()
    pps_valid = _to_bool(g.get("pps_valid"))
    pps_active = _to_bool(g.get("pps_active"))

    fine_lock = freq_mode == "FINE_LOCK"
    time_locked = time_status == "LS_FIX"
    pps_synced = pps_sync in ("GPS", "UTC_USNO", "UTC_SU", "UTC_EU", "UTC_NICT")
    traim_ok = traim == "OK"

    if (
        fine_lock
        and time_locked
        and pps_synced
        and traim_ok
        and pps_valid is True
        and pps_active is True
    ):
        return "NOMINAL"
    return "INITIALIZING"

def _gnss_from_timebase(r: dict) -> dict:
    return {
        "lock_quality": _field(r, "gnss.lock_quality"),
        "pos_mode": _field(r, "gnss.pos_mode"),
        "freq_mode_name": _field(r, "gnss.freq_mode_name"),
        "satellites": _field(r, "gnss.satellites"),
        "hdop": _field(r, "gnss.hdop"),
        "traim": _field(r, "gnss.traim"),
        "latitude_deg": _field(r, "gnss.latitude_deg", "location.latitude_deg"),
        "longitude_deg": _field(r, "gnss.longitude_deg", "location.longitude_deg"),
        "altitude_m": _field(r, "environment.gnss_altitude_m", "gnss.altitude_m"),
        "ellipsoid_height_m": _field(r, "environment.ellipsoid_height_m", "gnss.ellipsoid_height_m"),
        "geoid_sep_m": _field(r, "environment.geoid_sep_m", "gnss.geoid_sep_m"),
        "pps_valid": _field(r, "gnss.pps_valid"),
        "pps_active": _field(r, "gnss.pps_active"),
        "estimated_accuracy_ns": _field(r, "gnss.estimated_accuracy_ns"),
        "pps_timing_error_ns": _field(r, "gnss.pps_timing_error_ns"),
        "time_status": _field(r, "gnss.time_status"),
        "pps_sync": _field(r, "gnss.pps_sync"),
        "clock_drift_ppb": _field(r, "gnss.clock_drift_ppb"),
        "temperature_c": _field(r, "gnss.temperature_c", "environment.gnss_temp_c"),
    }


def _gnss_from_system_snapshot(snapshot: dict) -> dict:
    if not isinstance(snapshot, dict):
        return {}

    gnss = snapshot.get("gnss", {}) if isinstance(snapshot.get("gnss"), dict) else {}
    discipline = gnss.get("discipline", {}) if isinstance(gnss.get("discipline"), dict) else {}
    clock = gnss.get("clock", {}) if isinstance(gnss.get("clock"), dict) else {}
    integrity = gnss.get("integrity", {}) if isinstance(gnss.get("integrity"), dict) else {}
    survey = gnss.get("survey_mode", {}) if isinstance(gnss.get("survey_mode"), dict) else {}
    pps = gnss.get("pps", {}) if isinstance(gnss.get("pps"), dict) else {}

    return {
        "lock_quality": gnss.get("lock_quality"),
        "pos_mode": gnss.get("pos_mode") or integrity.get("pos_mode") or survey.get("receiver_mode"),
        "freq_mode_name": gnss.get("freq_mode_name") or discipline.get("freq_mode_name"),
        "satellites": gnss.get("satellites"),
        "hdop": gnss.get("hdop"),
        "traim": gnss.get("traim") or integrity.get("traim"),
        "latitude_deg": gnss.get("latitude_deg"),
        "longitude_deg": gnss.get("longitude_deg"),
        "altitude_m": gnss.get("altitude_m"),
        "ellipsoid_height_m": gnss.get("ellipsoid_height_m"),
        "geoid_sep_m": gnss.get("geoid_sep_m"),
        "pps_valid": gnss.get("pps_valid"),
        "pps_active": pps.get("active"),
        "estimated_accuracy_ns": gnss.get("estimated_accuracy_ns") or pps.get("estimated_accuracy_ns"),
        "pps_timing_error_ns": gnss.get("pps_timing_error_ns") or discipline.get("pps_timing_error_ns"),
        "time_status": gnss.get("time_status") or clock.get("time_status_name"),
        "pps_sync": gnss.get("pps_sync") or clock.get("pps_sync"),
        "clock_drift_ppb": gnss.get("clock_drift_ppb") or clock.get("drift_ppb"),
        "temperature_c": gnss.get("temperature_c") or clock.get("temperature_c"),
    }


def _gnss_status(r: dict | None = None, snapshot: dict | None = None) -> dict:
    # TIMEBASE owns accepted clock-correlated GNSS evidence. CLOCKS supplies
    # the broader last-known-good receiver snapshot.
    g: dict = {}
    if r is not None:
        _merge_missing(g, _gnss_from_timebase(r))
    if snapshot is not None:
        _merge_missing(g, _gnss_from_system_snapshot(snapshot))

    g["lock_quality"] = _derive_gnss_lock_quality(g)
    return g


def _gnss_status_line(snapshot: dict) -> str:
    gnss = _gnss_status(snapshot.get("clocks"), snapshot)
    freq_mode_name = gnss.get("freq_mode_name") or "?"
    pos_mode = gnss.get("pos_mode") or "?"
    traim = gnss.get("traim") or "?"
    sats = gnss.get("satellites") if gnss.get("satellites") is not None else "?"
    hdop = gnss.get("hdop")
    hdop_str = f"{float(hdop):.2f}" if hdop is not None else "---"
    lat = gnss.get("latitude_deg")
    lon = gnss.get("longitude_deg")
    alt_gnss = gnss.get("altitude_m")
    gnss_line = (
        f"GNSS  MODE: {pos_mode}"
        f"  DISC: {freq_mode_name}"
        f"  SATS: {sats}"
        f"  HDOP: {hdop_str}"
        f"  TRAIM: {traim}"
    )
    pos_parts = []
    if lat is not None and lon is not None:
        pos_parts.append(f"LAT: {float(lat):.6f}")
        pos_parts.append(f"LON: {float(lon):.6f}")
    if alt_gnss is not None:
        pos_parts.append("ALT: " + _altitude_text(alt_gnss))
    if pos_parts:
        gnss_line += "  " + "  ".join(pos_parts)
    return gnss_line


# ---------------------------------------------------------------------
# Formatting helpers
# ---------------------------------------------------------------------

def _fmt(value, fmt_str, width, fallback="---"):
    if value is None:
        return f"{fallback:>{width}}"
    return f"{value:{fmt_str}}"


def _sign_int(value, width):
    if value is None:
        return f"{'---':>{width}}"
    return f"{value:>+{width}d}"


def _sign_float(value, width, decimals=1):
    if value is None:
        return f"{'---':>{width}}"
    return f"{value:>+{width}.{decimals}f}"


def _comma_int(value, width):
    if value is None:
        return f"{'---':>{width}}"
    return f"{value:>{width},d}"


def feed_stale(readout):
    """Read the existing tap clocks without polling the services."""
    if readout in ("PHOTONS", "NOR14", "NORMALIZATION"):
        return _PHOTONS_LIVE_TAP.stale()
    if readout in ("CLOCKS", "SYSTEM"):
        age = _LIVE_CACHE.age_s(CLOCKS_TOPIC)
        return age is None or age > 4
    return False


def _path_get(obj, path: str, default=None):
    if not isinstance(obj, dict):
        return default
    cur = obj
    for part in path.split("."):
        if not isinstance(cur, dict):
            return default
        if part not in cur:
            return default
        cur = cur.get(part)
    return cur if cur is not None else default


def _payload_root(r: dict) -> dict:
    # UI helpers receive the already-normalized CLOCKS.clocks presentation view.
    return r if isinstance(r, dict) else {}

def _fragment_root(r: dict) -> dict:
    # CLOCKS_V4 has no embedded TIMEBASE/fragment mirror in the live instrument.
    return _payload_root(r)

def _frag(r: dict, key: str, default=None):
    """Read one dotted field from the canonical CLOCKS_V4 presentation view."""
    root = _payload_root(r)
    frag = _fragment_root(root)
    for source in (frag, root):
        val = _path_get(source, key, None)
        if val is not None:
            return val
    return default


def _extra(r: dict, key: str, default=None):
    root = _payload_root(r)
    gnss_raw = root.get("gnss_raw")
    if not isinstance(gnss_raw, dict):
        return default
    aliases = {
        "gnss_raw_ns": ("instrument.ns",),
        "gnss_raw_ref_ns": ("instrument.ref_ns",),
        "gnss_raw_tau": ("instrument.tau",),
        "gnss_raw_ppb": ("instrument.ppb",),
        "gnss_raw_drift_ppb": ("drift_ppb",),
        "gnss_raw_welford_n": ("welford.n",),
        "gnss_raw_welford_mean": ("welford.mean",),
        "gnss_raw_welford_stddev": ("welford.stddev",),
        "gnss_raw_welford_stderr": ("welford.stderr",),
        "gnss_raw_welford_min": ("welford.min",),
        "gnss_raw_welford_max": ("welford.max",),
    }
    for path in aliases.get(key, (key,)):
        val = _path_get(gnss_raw, path, None)
        if val is not None:
            return val
    return default

def _field(r: dict, *keys, default=None):
    for key in keys:
        val = _frag(r, key, None)
        if val is not None:
            return val
    return default


def _stats_value(r: dict, prefix: str, field: str):
    val = _frag(r, f"stats.{prefix}.{field}")
    if val is not None:
        return val
    return _frag(r, f"{prefix}_{field}")


def _freq_value(r: dict, prefix: str, field: str):
    val = _frag(r, f"stats.{prefix}.{field}")
    if val is not None:
        return val
    return _frag(r, f"{prefix}_{field}")


def _ppb_bucket(r: dict, lane: str, bucket: str):
    """Read one producer-authored always-on PPB bucket.

    Canonical V1 publication is ``stats.<lane>.ppb_buckets.<bucket>``.  The
    aliases keep this readout usable while the producer surfaces are introduced
    independently.  Only TOTAL may fall back to the legacy scalar PPB because
    that scalar already denotes the always-on population.  A missing rolling
    bucket remains missing; substituting TOTAL would falsely label its window.
    """
    if lane == "gnss":
        return 0.0

    aliases = {
        "10_min": ("10_min", "min_10", "m10", "10m"),
        "60_min": ("60_min", "min_60", "m60", "60m"),
        "8_hour": ("8_hour", "hour_8", "h8", "8h"),
        "24_hour": ("24_hour", "hour_24", "h24", "24h"),
        "total": ("total",),
    }.get(bucket, (bucket,))

    paths = []
    for alias in aliases:
        paths.extend((
            f"stats.{lane}.ppb_buckets.{alias}",
            f"stats.{lane}.ppb_windows.{alias}",
            f"{lane}.ppb_buckets.{alias}",
            f"{lane}.ppb_windows.{alias}",
        ))

    value = _to_float(_field(r, *paths, default=None))
    if value is not None:
        return value

    if bucket != "total":
        return None

    if lane == "gnss_raw":
        return _to_float(_extra(r, "gnss_raw_ppb"))

    return _to_float(_freq_value(r, lane, "ppb"))


def _welford_value(r: dict, prefix: str, field: str):
    if prefix.endswith("_dac"):
        lane = prefix[:-4]
        return _field(r, f"stats.auxiliary_welford.{lane}_dac.{field}", default=None)
    return _field(r, f"stats.{prefix}.welford.{field}", default=None)

def _to_float(v):
    if v is None:
        return None
    try:
        return float(v)
    except Exception:
        return None


def _to_bool(v):
    if isinstance(v, bool):
        return v
    if v is None:
        return None
    s = str(v).strip().lower()
    if s in ("true", "1", "yes", "on"):
        return True
    if s in ("false", "0", "no", "off"):
        return False
    return None


def _to_int(v):
    if v is None:
        return None
    try:
        return int(v)
    except Exception:
        return None


def _has_any(r: dict, *keys) -> bool:
    return any(_frag(r, k, None) is not None for k in keys)


def _none_if_zero(v):
    iv = _to_int(v)
    return None if iv == 0 else iv


def _ns_interval_from_residual(residual_ns):
    res = _to_int(residual_ns)
    return None if res is None else 1_000_000_000 + res


def _vclock_interval_ns(r: dict):
    # VCLOCK is the disciplined reference in V4; its nanosecond interval is exact.
    return 1_000_000_000

def _ocxo_interval_ns(r: dict, key: str):
    campaign = r.get("campaign_delta") if isinstance(r.get("campaign_delta"), dict) else {}
    science = _path_get(campaign, f"{key}.science", {})
    direct = _to_int(science.get("clock_interval_ns")) if isinstance(science, dict) else None
    if direct is not None:
        return direct
    residual = _ocxo_residual_ns(r, key)
    return _ns_interval_from_residual(-residual) if residual is not None else None

def _ocxo_residual_ns(r: dict, key: str):
    campaign = r.get("campaign_delta") if isinstance(r.get("campaign_delta"), dict) else {}
    science = _path_get(campaign, f"{key}.science", {})
    if isinstance(science, dict):
        value = _to_int(science.get("fast_residual_ns"))
        if value is not None:
            return value
    return _to_int(_field(r, f"stats.{key}_tau_state.last_fast_residual_ns", default=None))

def _prediction_value(r: dict, lane: str, field: str, default=None):
    """Read the static-prediction surface for a clock lane.

    Supports both hierarchical V3:
      prediction.<lane>.prediction_cycles / actual_cycles / residual_cycles

    and the older flat/legacy spellings:
      <lane>_prediction_cycles / <lane>_actual_cycles / <lane>_residual_cycles
      prediction.<lane>_static_prediction_cycles / ...
    """
    raw_field = {
        "prediction_cycles": "previous_observed_cycles",
        "actual_cycles": "observed_cycles",
        "residual_cycles": "residual_cycles",
        "completed_interval_count": "completed_interval_count",
        "valid": "valid",
    }.get(field)
    if raw_field is not None:
        value = _field(r, f"raw_cycles.{lane}.{raw_field}", default=None)
        if value is not None:
            return value

    aliases = {
        "prediction_cycles": ("prediction_cycles", "static_prediction_cycles"),
        "actual_cycles":     ("actual_cycles",),
        "residual_cycles":   ("residual_cycles", "static_residual_cycles"),
        "completed_interval_count": ("completed_interval_count",),
        "valid":             ("valid", "prediction_valid", "static_prediction_valid"),
    }.get(field, (field,))

    keys = []
    for alias in aliases:
        keys.append(f"prediction.{lane}.{alias}")
        keys.append(f"prediction.{lane}_{alias}")
        keys.append(f"{lane}_{alias}")

    for key in keys:
        val = _field(r, key, default=None)
        if val is not None:
            return val
    return default


def _derived_tau_ppb(actual_cycles, prediction_cycles):
    """Derive a local interval ratio from the static-prediction surface.

    This is used only when firmware does not publish stats.<lane>.tau/ppb.
    It is intentionally not a cumulative clock-value tau; it is the best
    available truth for the local interval surface instead of spoofing 1.0.
    """
    actual = _to_float(actual_cycles)
    pred = _to_float(prediction_cycles)
    if actual is None or pred is None or pred == 0.0:
        return None, None
    tau = actual / pred
    return tau, (tau - 1.0) * 1_000_000_000.0


def _servo_state(r: dict) -> str:
    control = r.get("control") if isinstance(r.get("control"), dict) else {}
    mode = str(control.get("servo_mode") or "OFF").strip().upper()
    if mode in ("OFF", "NONE", "IDLE"):
        return "IDLE"
    return mode


def _recoverable_status(config_key: str) -> str:
    return recovery_status(config_key, open_db)


def _dac_value(r: dict, lane: str):
    return _to_float(_field(r, f"control.{lane}.target_code", default=None))

def _dac_voltage(dac_code):
    code = _to_float(dac_code)
    if code is None:
        return None
    # Presentation mirror of Pi CLOCKS' AD5693R realization.
    return code * DAC_OUTPUT_FULL_SCALE_VOLTAGE / DAC_CODE_SCALE


def _dac_label(dac_code, dac_voltage=None):
    code = _to_float(dac_code)
    volts = _to_float(dac_voltage)
    if volts is None:
        volts = _dac_voltage(code)
    if code is None or volts is None:
        return "---"
    return f"{code:>.3f} {volts:.{DAC_VOLTAGE_DECIMALS}f}V"


def _dac_current_value(r: dict, lane: str):
    """Return the Pi-owned target code carried by canonical CLOCKS."""
    return _dac_value(r, lane)


def _dac_current_voltage(r: dict, lane: str):
    """Return presentation voltage for the canonical Pi-owned target."""
    return _dac_voltage(_dac_current_value(r, lane))


def _clamp_dac_code(value: float) -> float:
    if value < DAC_MIN_CODE:
        return DAC_MIN_CODE
    if value > DAC_MAX_CODE:
        return DAC_MAX_CODE
    return value


def _dac_dither_summary_from_fractional_code(dac_code) -> str:
    """Format the two integer DAC codes used to realize a fractional code.

    Pi CLOCKS uses a one-second fractional-code realization:
    low=floor(code), high=ceil(code), and the fractional part determines the
    high-code duty count over 1000 scheduler ticks.  This is presentation only;
    the desired fractional code itself still comes from CLOCKS.
    """
    code = _to_float(dac_code)
    if code is None:
        return ""

    code = _clamp_dac_code(code)
    low_code = int(code)
    high_code = low_code if low_code >= int(DAC_MAX_CODE) else low_code + 1
    high_ms = int(round((code - float(low_code)) * 1000.0))
    if high_ms < 0:
        high_ms = 0
    if high_ms > 1000:
        high_ms = 1000
    low_ms = 1000 - high_ms

    return f"{low_code}:{low_ms:03d} {high_code}:{high_ms:03d}"


def _dac_timebase_dither_summary(r: dict, lane: str, dac_now=None) -> str:
    """Render the canonical CLOCKS_V4 control realization."""
    control = r.get("control") if isinstance(r.get("control"), dict) else {}
    enabled = _to_bool(control.get("dither_operator_enabled"))
    realization = str(control.get("realization_mode") or "").upper()
    if enabled is False or realization == "STATIC_ROUNDED":
        return "OFF"
    return _dac_dither_summary_from_fractional_code(
        dac_now if dac_now is not None else _dac_value(r, lane)
    ) or (realization or "ON")

def _get_campaign_dac_recording(campaign: str) -> dict | None:
    """Read the durable Pi recorder, independent of the instrument's live totals."""
    with open_db(row_dict=True) as conn:
        with conn.cursor() as cur:
            cur.execute(
                "SELECT payload -> 'campaign_dac' AS campaign_dac "
                "FROM campaign_master WHERE campaign_type = 'TEMPEST' AND campaign = %s",
                (campaign,),
            )
            row = cur.fetchone()
    if row is None:
        raise RuntimeError(f"TEMPEST campaign master missing: {campaign}")
    return row["campaign_dac"]


def _campaign_dac_values(recording: dict | None, lane: str):
    """Mean fractional target, nominal volts, N, and first recorded public count.

    Absence denotes a historical campaign predating this recorder. N=0 denotes
    an established recording with no admitted DAC samples. Neither invents a
    mean from the instrument population or the latest actuator setting.
    """
    if recording is None:
        return None, None, None, None
    if recording["schema"] != "CAMPAIGN_DAC_V1":
        raise ValueError("unsupported campaign DAC recording schema")
    stats = recording[lane]
    n = stats["n"]
    first = recording["first_public_count"]
    if type(n) is not int or n < 0 or type(first) is not int or first <= 0:
        raise ValueError("invalid campaign DAC recording population")
    if n == 0:
        return None, None, 0, first
    mean = stats["mean"]
    if not math.isfinite(mean) or not DAC_MIN_CODE <= mean <= DAC_MAX_CODE:
        raise ValueError("campaign DAC mean outside actuator bounds")
    volts = mean * DAC_OUTPUT_FULL_SCALE_VOLTAGE / DAC_CODE_SCALE
    return mean, volts, n, first


def _decay_fraction(value: dict | None) -> Fraction:
    # Older recorded populations predate correction and contribute zero.
    return Fraction(value["numerator"], value["denominator"]) if value is not None else Fraction(0)


def _campaign_decay_mean(recording: dict | None, lane: str) -> Fraction:
    if recording is None or not recording[lane]["n"]:
        return Fraction(0)
    return _decay_fraction(recording.get("decay_sum_codes", {}).get(lane)) / recording[lane]["n"]


def _dac_mean_voltage_cells(
    lane: str, mean_code, baseline: dict | None, width: int,
    mean_correction: Fraction = Fraction(0),
) -> list[str]:
    """Share the exact mean/baseline conversion between live and campaign views.

    Use full stored codes until final rendering; nanovolt display rounding
    must not discard femtoseconds from the derived one-second PPB equivalent.
    An absent mean or historical baseline stays absent, never inferred.
    """
    mean = Fraction(str(mean_code)) if mean_code is not None else None
    mean_v = mean * DAC_REPORT_VOLTS_PER_CODE if mean is not None else None
    base_v = delta_v = delta_ppb = None
    if baseline is not None:
        base_code = Fraction(str(baseline[lane]["mean_code"]))
        base_v = base_code * DAC_REPORT_VOLTS_PER_CODE
        if mean is not None:
            delta_code = mean - base_code
            delta_v = delta_code * DAC_REPORT_VOLTS_PER_CODE
            # Voltage columns remain the recorded physical target means. Only
            # PPB removes the correction averaged over those same observations.
            base_correction = _decay_fraction(baseline[lane].get("decay_mean_code"))
            delta_ppb = -DAC_DELTA_PPB_PER_CODE[lane] * (
                delta_code - (mean_correction - base_correction)
            )
    return [
        _fixed_fraction_cell(mean_v, 9, width),
        _fixed_fraction_cell(base_v, 9, width),
        _fixed_fraction_cell(delta_v, 9, width, signed=True),
        _fixed_fraction_cell(delta_ppb, 6, width, signed=True),
    ]


def _dac_detail_lines(r: dict, campaign_dac: dict | None) -> list[str]:
    """Voltage-only view; the offset is a fixed one-second equivalent, not accumulated."""
    W_NAME = 8
    W_NUMBER = PHOTONS_MEAN_WIDTH
    baseline = r.get("dac_baseline")
    use_campaign = bool(r.get("campaign_present"))
    columns = ["VOUT", "MEAN_V"]
    lines = []
    if baseline is not None:
        columns.extend(["BASELINE_V", "DELTA_V", "DELTA_PPB"])
    lines.append(f"{'OCXO':<{W_NAME}}" + "".join(f" {label:>{W_NUMBER}}" for label in columns))
    for name, key in (("OCXO1", "ocxo1"), ("OCXO2", "ocxo2")):
        system_mean = _to_float(_welford_value(r, f"{key}_dac", "mean"))
        wn = _to_int(_welford_value(r, f"{key}_dac", "n"))
        if not wn:
            system_mean = None
        camp_mean, _, _, _ = _campaign_dac_values(campaign_dac, key)
        # An active campaign without samples never substitutes system history.
        mean = camp_mean if use_campaign else system_mean
        target = _dac_current_value(r, key)
        vout = Fraction(str(target)) * DAC_REPORT_VOLTS_PER_CODE if target is not None else None
        cells = [_fixed_fraction_cell(vout, 9, W_NUMBER)]
        if use_campaign:
            correction = _campaign_decay_mean(campaign_dac, key)
        else:
            total = r.get("decay_system", {}).get(key, {}).get("sum")
            correction = _decay_fraction(total) / wn if wn else Fraction(0)
        mean_cells = _dac_mean_voltage_cells(key, mean, baseline, W_NUMBER, correction)
        cells.extend(mean_cells if baseline is not None else mean_cells[:1])
        lines.append(f"{name:<{W_NAME}} " + " ".join(cells))
    return lines


# ---------------------------------------------------------------------
# Status header
# ---------------------------------------------------------------------

def _header_temperature(value, digits: int = 2) -> str:
    temperature = _to_float(value)
    if temperature is None or not math.isfinite(temperature):
        return "?"
    return f"{temperature:.{digits}f}°C"


def status_header(width: int | None = None) -> str:
    """Show platform telemetry without depending on the optical feed."""
    try:
        s = _HEADER_PI.get()
        teensy = _HEADER_TEENSY.get()
        net = s.get("network", {}).get("ssid") or "?"
        pi_temperature = _header_temperature(s.get("pi", {}).get("cpu_temp_c"), 1)
        teensy_temperature = _header_temperature(teensy.get("cpu_temp_c"), 1)

        altitude = _altitude_text(_path_get(s, "gnss.altitude_m"))
        bat_v = "?"
        power = s.get("power", {})
        for bus_key, devices in power.items():
            if not str(bus_key).startswith("i2c-") or not isinstance(devices, dict):
                continue
            for rail in devices.values():
                if isinstance(rail, dict) and str(rail.get("label", "")).lower() == "battery":
                    if rail.get("stale") or rail.get("read_ok") is False:
                        bat_v = "STALE" if rail.get("stale") else "?"
                        continue
                    volts = _to_float(rail.get("volts"))
                    if volts is not None:
                        bat_v = f"{volts:.2f}V"

        battery = f"BAT: {bat_v}"
        cpus = f"PI: {pi_temperature}  TEENSY: {teensy_temperature}"
        alt = f"ALT: {altitude}"
        platform = f"{battery}  {cpus}  {alt}"
        if width is None or len(platform) + 8 <= width:
            room = len(net) if width is None else width - len(platform) - 7
            if len(net) > room:
                net = net[:room - 1].rstrip() + "…"
            return f"NET: {net}  {platform}"
        # Two header rows are available on narrow terminals. Keep ALT intact.
        first = f"{alt}  {battery}  NET: {net}"
        if len(first) > width:
            first = first[:max(0, width - 1)].rstrip() + "…"
        return first[:width] + "\n" + cpus[:width]
    except Exception:
        return " STATUS: UNAVAILABLE"


def _photons_delta_mv(high, low):
    high, low = _to_float(high), _to_float(low)
    return high - low if high is not None and low is not None else None


def photons_temperature_block(snapshot: dict, *, clocks=False) -> list[str]:
    """Share TEMP, but keep the CLOCKS panel's instantaneous sensor summary."""
    environment = snapshot.get("environment") or {}
    rtd = snapshot.get("rtd") or {}
    windows = _path_get(snapshot, "temperature_stats.windows", {})
    spans = (("60", "60-SEC"), ("600", "10-MIN"), ("3600", "1-HOUR"),
             ("28800", "8-HOUR"), ("86400", "24-HOUR"))
    headings = ["1-SEC", *(label for _, label in spans)]
    columns = " ".join(f"{label:>{PHOTONS_MEAN_WIDTH}}" for label in headings)
    lines = [f"{'TEMP':<8} {columns}"]

    def observed(value, digits=4, width=PHOTONS_MEAN_WIDTH):
        number = _to_float(value)
        if number is None or not math.isfinite(number):
            return f"{'---':>{width}}"
        return f"{number:>{width}.{digits}f}"

    def period_row(label, now, lane, field, digits):
        means = (_path_get(windows, f"{span}.{lane}.{field}") for span, _ in spans)
        return f"{label:<8} " + " ".join(observed(v, digits) for v in (now, *means))

    probes = (("pi", "BME PI"), ("pd", "BME PD"), ("out", "BME OUT"))
    for key, label in (*probes, ("rtd", "MAX31865")):
        if key == "rtd" and rtd.get("status") == "RETIRED":
            continue
        reading = rtd if key == "rtd" else environment.get(key) or {}
        temp = _to_float(reading.get("temperature_c")) if reading.get("status") == "OK" else None
        lines.append(period_row(label, temp, key, "mean_c", 4))

    pd_out = _path_get(snapshot, "photons.pd_out", {})
    if not clocks:
        lines.extend(["", f"{'mV / Q':<8} {columns}"])
        lines.append(period_row("HIGH1", pd_out.get("high1_mv"), "high1", "mean_mv", 3))
        lines.extend([period_row("LOW1", pd_out.get("low1_mv"), "low1", "mean_mv", 3),
                      period_row("Q", _path_get(snapshot, "temperature_stats.observed.q"), "q", "mean_q", 6),
                      "", f"{'BARO hPa':<8} {columns}"])
        for key, label in probes:
            reading = environment.get(key) or {}
            pressure = reading.get("pressure_hpa") if reading.get("status") == "OK" else None
            lines.append(period_row(label, pressure, f"pressure_{key}", "mean_hpa", 6))
        return lines

    high, low = pd_out.get("high1_mv"), pd_out.get("low1_mv")
    lines.extend([
        "",
        f"{'mV':<8} " + " ".join(f"{label:>{PHOTONS_MEAN_WIDTH}}" for label in ("HIGH1", "LOW1", "DELTA")),
        f"{'1-SEC':<8} " + " ".join(observed(v, 3) for v in (high, low, _photons_delta_mv(high, low))),
    ])

    # The SENSOR label column is four characters wider than TEMP's.
    rh_width = PHOTONS_MEAN_WIDTH - 4
    lines.extend(["", f"{'SENSOR':<12} {'RH(%)':>{rh_width}}"
                  f" {'BARO(HPA)':>{PHOTONS_MEAN_WIDTH}} {'BARO_ALT':>{PHOTONS_MEAN_WIDTH}}"])
    for key, label in (("pi", "BME280 PI"), ("pd", "BME280 PD"),
                       ("out", "BME280 OUT")):
        reading = environment.get(key) or {}
        valid = reading.get("status") == "OK"
        lines.append(
            f"{label:<12} "
            + observed(reading.get("humidity_pct") if valid else None, 2, rh_width)
            + " " + observed(reading.get("pressure_hpa") if valid else None, 2)
            + f" {_altitude_text(reading.get('altitude_m') if valid else None):>{PHOTONS_MEAN_WIDTH}}"
        )
    return lines

# ---------------------------------------------------------------------
# Welford row renderer — reads firmware-owned statistics verbatim
# ---------------------------------------------------------------------

def _welford_cols_fragment(r, prefix, w_mean, w_sd, w_se, w_n, mean_decimals=3):
    mean = _to_float(_welford_value(r, prefix, "mean"))
    sd   = _to_float(_welford_value(r, prefix, "stddev"))
    se   = _to_float(_welford_value(r, prefix, "stderr"))
    wn   = _to_int  (_welford_value(r, prefix, "n"))
    if wn == 0:
        mean = sd = se = wn = None
    return (
        f"{_fmt(mean, f'>{w_mean}.{mean_decimals}f', w_mean)}"
        f"{_fmt(sd,   f'>{w_sd}.3f',   w_sd)}"
        f"{_fmt(se,   f'>{w_se}.3f',   w_se)}"
        f"{_fmt(wn,   f'>{w_n}d',      w_n)}"
    )


def _welford_cols_extra(r, prefix, w_mean, w_sd, w_se, w_n, mean_decimals=3):
    mean = _to_float(_extra(r, f"{prefix}_welford_mean"))
    sd   = _to_float(_extra(r, f"{prefix}_welford_stddev"))
    se   = _to_float(_extra(r, f"{prefix}_welford_stderr"))
    wn   = _to_int  (_extra(r, f"{prefix}_welford_n"))
    if wn == 0:
        mean = sd = se = wn = None
    return (
        f"{_fmt(mean, f'>{w_mean}.{mean_decimals}f', w_mean)}"
        f"{_fmt(sd,   f'>{w_sd}.3f',   w_sd)}"
        f"{_fmt(se,   f'>{w_se}.3f',   w_se)}"
        f"{_fmt(wn,   f'>{w_n}d',      w_n)}"
    )


def _welford_cols_zero(w_mean, w_sd, w_se, w_n, n=None, mean_decimals=3):
    """Display a definitionally zero Welford row.

    Used for reference-style rows where the visible residual surface is fixed at
    zero by construction.  This is display normalization, not Pi-side stats.
    """
    wn = _to_int(n)
    return (
        f"{_fmt(0.0, f'>{w_mean}.{mean_decimals}f', w_mean)}"
        f"{_fmt(0.0, f'>{w_sd}.3f',   w_sd)}"
        f"{_fmt(0.0, f'>{w_se}.3f',   w_se)}"
        f"{_fmt(wn,  f'>{w_n}d',     w_n)}"
    )


def _welford_cols_fragment_or_zero(r, prefix, w_mean, w_sd, w_se, w_n, mean_decimals=3):
    """Render firmware Welford stats, falling back to zero values with no N.

    Older TIMEBASE rows may omit a reference-style Welford.  Zero-valued
    MEAN/SD/SE remain truthful, but campaign PPS count is not a statistical
    population and must never be substituted for Welford N.
    """
    mean = _to_float(_welford_value(r, prefix, "mean"))
    sd   = _to_float(_welford_value(r, prefix, "stddev"))
    se   = _to_float(_welford_value(r, prefix, "stderr"))
    wn   = _to_int  (_welford_value(r, prefix, "n"))

    if (mean is None and sd is None and se is None and wn is None) or not wn:
        return _welford_cols_zero(w_mean, w_sd, w_se, w_n, n=None, mean_decimals=mean_decimals)

    return (
        f"{_fmt(mean, f'>{w_mean}.{mean_decimals}f', w_mean)}"
        f"{_fmt(sd,   f'>{w_sd}.3f',   w_sd)}"
        f"{_fmt(se,   f'>{w_se}.3f',   w_se)}"
        f"{_fmt(wn,   f'>{w_n}d',      w_n)}"
    )



def _dwt_expected_cycles(r: dict):
    """Return the firmware-authored PPS static prediction in DWT cycles.

    CLOCKS_V4 carries this as
    raw_cycles.pps.previous_observed_cycles. Older prediction/FloorLine aliases
    remain readable, but the current ACTUAL interval is never used as EXPECTED.
    """
    explicit = _prediction_value(r, "pps", "prediction_cycles")
    if explicit is not None:
        return _to_int(explicit)

    return _to_int(_field(
        r,
        # Transitional explicit DWT/GNSS prediction aliases.
        "prediction.dwt.prediction_cycles",
        "dwt.prediction_cycles",
        "dwt.static_prediction_cycles",
        "dwt_prediction_cycles",
        "dwt_static_prediction_cycles",
        # Older FloorLine prediction surfaces retained only for historical rows.
        "vclock.science.clock_floorline_interval_cycles",
        "vclock.science.vclock_floorline_interval_cycles",
        "vclock.science.floorline_interval_cycles",
        "vclock.science.clock_floorline.endpoint_interval_cycles",
        "vclock.science.floorline.endpoint_interval_cycles",
        "forensics.v_fl_cyc",
        "forensics.v_court_fl_int",
        "v_fl_cyc",
        "v_court_fl_int",
        "vclock_floorline_interval_cycles",
        "vclock_fl_cyc",
        "gnss_floorline_interval_cycles",
        "gnss_fl_cyc",
        "prediction.gnss.floorline_cycles",
        "prediction.gnss.floorline_interval_cycles",
        "prediction.gnss.floorline_prediction_cycles",
        "prediction.gnss.floorline.prediction_cycles",
        "prediction.gnss.floorline.interval_cycles",
        "prediction.pps.floorline_prediction_cycles",
        "prediction.pps.floorline_interval_cycles",
    ))


# ---------------------------------------------------------------------
# Campaign history readout
# ---------------------------------------------------------------------


def _get_campaign_rows() -> list[dict]:
    """Show the recorded windows, using witnessed minutes for legacy ten-minute runs."""
    with open_db(row_dict=True) as conn:
        with conn.cursor() as cur:
            cur.execute(
                """
                WITH runs AS (
                    SELECT id, ts, campaign, active, payload,
                           COALESCE(payload->>'ppb_bookend_window', '60_sec') AS win,
                           payload->>'ppb_bookend_window' = '10_min'
                               AND NOT (payload ? 'ppb_start_window') AS legacy_ten
                    FROM campaign_master WHERE campaign_type = 'TEMPEST'
                )
                SELECT r.id, r.campaign, r.active,
                       CASE WHEN r.legacy_ten THEN '60_sec' ELSE r.win END AS ppb_bookend_window,
                       CASE WHEN r.legacy_ten THEN '60_sec'
                            ELSE COALESCE(r.payload->>'ppb_start_window', r.win) END AS ppb_start_window,
                       r.payload ->> 'start_altitude_m' AS start_altitude_m,
                       CASE WHEN r.active THEN r.payload ->> 'latest_altitude_m'
                            ELSE r.payload ->> 'end_altitude_m' END AS end_altitude_m,
                       CASE WHEN r.legacy_ten THEN archive.minutes->'start'
                            ELSE r.payload->'start_ppb' END AS start_ppb,
                       CASE WHEN r.legacy_ten THEN archive.minutes->'end'
                            ELSE r.payload->(CASE WHEN r.active THEN 'latest_ppb' ELSE 'end_ppb' END) END AS end_ppb,
                       r.payload -> 'mean_ppb' AS mean_ppb,
                       COALESCE(CASE WHEN NOT r.active THEN NULLIF(r.payload->'end_ratio', 'null'::jsonb) END,
                                r.payload -> 'ratio') AS ratio,
                       r.payload ? 'report' AS report_present,
                       (r.payload #>> '{report,science_eligible}')::boolean AS viable,
                       COALESCE(r.payload->>'end_public_count', r.payload->>'latest_public_count',
                                r.payload #>> '{report,public_count}')::bigint AS pps_count
                FROM runs r
                LEFT JOIN LATERAL (
                    SELECT jsonb_object_agg(edge, COALESCE(
                        NULLIF(jsonb_strip_nulls(jsonb_build_object(
                            'ocxo1', d.payload #> '{clocks,stats,ocxo1,ppb_buckets,60_sec}',
                            'ocxo2', d.payload #> '{clocks,stats,ocxo2,ppb_buckets,60_sec}')), '{}'::jsonb),
                        d.payload #> '{clocks,stats,ppb_60s}')) AS minutes
                    FROM (
                        -- Legacy details normally interleave one CLOCKS and one PHOTONS row per second.
                        -- Bound neighbor probes by primary key even on Pis without the optional report indexes.
                        -- A missing witness stays unknown; proximity alone never identifies a boundary.
                        (SELECT 'start' AS edge, payload
                         FROM campaign_detail
                         WHERE campaign_type = 'TEMPEST'
                           AND id BETWEEN (r.payload #>> '{campaign_dac,first_detail_id}')::bigint - 64
                                      AND (r.payload #>> '{campaign_dac,first_detail_id}')::bigint - 1
                         ORDER BY id DESC LIMIT 1)
                        UNION ALL
                        -- Legacy STOP could freeze the last public row.
                        (SELECT 'end', payload FROM campaign_detail
                         WHERE id = (r.payload #>> '{campaign_dac,last_detail_id}')::bigint
                           AND campaign_type = 'TEMPEST' AND campaign = r.campaign)
                        UNION ALL
                        -- A private STOP/flash cut follows the outgoing last public row.
                        (SELECT 'end', payload FROM campaign_detail
                         WHERE NOT r.active AND campaign_type = 'TEMPEST'
                           AND id BETWEEN (r.payload #>> '{campaign_dac,last_detail_id}')::bigint + 1
                                      AND (r.payload #>> '{campaign_dac,last_detail_id}')::bigint + 64
                         ORDER BY id LIMIT 1)
                        UNION ALL
                        -- The live public row may precede the corresponding DAC receipt.
                        (SELECT 'end', payload FROM campaign_detail
                         WHERE r.active AND campaign_type = 'TEMPEST' AND campaign = r.campaign
                           AND id >= (SELECT max(id) FROM campaign_detail) - 64
                         ORDER BY id DESC LIMIT 1)
                    ) d
                    WHERE r.legacy_ten
                      AND d.payload->>'schema' = 'CLOCKS_V4'
                      AND NOT (d.payload @> '{"holistic_restore_superseded":true}'
                               OR d.payload @> '{"startup_lifetime_unclassified":true}')
                      AND CASE
                          WHEN edge = 'start' THEN d.payload->>'published_at_utc' = r.payload->>'start_mean_at_utc'
                          WHEN r.active THEN
                              CASE WHEN r.payload ? 'latest_public_count'
                                   THEN d.payload #>> '{campaign,public_count}' = r.payload->>'latest_public_count'
                                   ELSE d.payload->>'published_at_utc' = r.payload->>'latest_mean_at_utc' END
                          ELSE d.payload->>'published_at_utc' = r.payload->>'end_mean_at_utc'
                               AND (r.payload->>'end_boundary_source' IS DISTINCT FROM 'PRODUCER_PPS'
                                    OR (d.payload->>'end_campaign' = r.campaign
                                        AND d.payload->>'sequence' = r.payload->>'stop_after_sequence'))
                          END
                ) archive ON true
                ORDER BY r.ts DESC, r.id DESC
                """
            )
            return list(cur.fetchall())


def _campaign_cell(name: str, active: bool, width: int) -> str:
    """Return one bounded campaign label, reserving the final cell for ``*``."""
    marker = "*" if active else ""
    usable = max(1, width - len(marker))
    label = str(name or "?")
    if len(label) > usable:
        label = label[:max(1, usable - 1)] + "~"
    return f"{label + marker:<{width}}"


def _campaign_cells(start, end, start_alt, end_alt, mean, *, signed=False):
    delta = end - start if start is not None and end is not None else None
    altitude_delta = end_alt - start_alt if start_alt is not None and end_alt is not None else None
    fmt = "+,.6f" if signed else ",.6f"
    return (_fmt(start, fmt, 0), _altitude_text(start_alt), _fmt(end, fmt, 0), _altitude_text(end_alt),
            _fmt(mean, fmt, 0), _fmt(delta, "+,.6f", 0), _altitude_text(altitude_delta, signed=True))


def _campaign_mean_ppb(campaign, lane):
    mean = campaign.get("mean_ppb")
    if mean is not None:
        return mean.get(lane)
    return (campaign.get("ratio") or {}).get(lane + "_ppb")


def _clock_campaign_cells(campaign, lane, end_ppb, end_alt):
    start = (campaign.get("start_ppb") or {}).get(lane)
    return _campaign_cells(start, end_ppb, _to_float(campaign.get("start_altitude_m")), end_alt,
                           _campaign_mean_ppb(campaign, lane), signed=True)


def _clock_campaign_lines(data, r=None):
    window = data.get("ppb_bookend_window", "60_sec")
    start_window = data.get("ppb_start_window", window)
    reading = "LIVE" if r is not None else "END"
    name = data["name"] if r is not None else data["campaign"]
    altitude = _to_float(r.get("gnss_altitude_m") if r is not None else data.get("end_altitude_m"))
    ratio = data.get("ratio") or {}
    temperature = data.get("temperature_monitor") or {}
    table = [("CAMP", "OCXO", "START C", "START WIN", "START PPB", "START ALT",
              f"{reading} PPB {_window_label(window)}", f"{reading} ALT", "DELTA PPB", "DELTA ALT", "OCXO NS", "VCLOCK NS", "TAU", "N")]
    for lane in ("ocxo1", "ocxo2"):
        ppb = _ppb_bucket(r, lane, window) if r is not None else (data.get("end_ppb") or {}).get(lane)
        start, start_alt, end, end_alt, _, delta, delta_alt = _clock_campaign_cells(data, lane, ppb, altitude)
        table.append((name, lane.upper(), _fmt(temperature.get("start_c"), ".4f", 0),
                      _window_label(start_window), start, start_alt, end, end_alt, delta, delta_alt,
                      _comma_int(ratio.get(lane + "_ns"), 0), _comma_int(ratio.get("gnss_ns"), 0),
                      (ocxo_tau(ratio, lane) if ratio else None) or "---", _comma_int(ratio.get("n"), 0)))
    return _campaign_table_lines(table, 2, separator="  ")


def _campaign_table_lines(table, left_columns, *, separator=" "):
    widths = [max(map(len, column)) for column in zip(*table)]
    return [separator.join(cell.ljust(width) if col < left_columns else cell.rjust(width)
                           for col, (cell, width) in enumerate(zip(cells, widths)))
            for cells in table]


def campaigns_readout() -> list[str]:
    """Keep each campaign's two OCXO bookend rows together."""
    try:
        rows = _get_campaign_rows()
    except Exception:
        logging.exception("[metrics] TEMPEST campaigns unavailable")
        return ["\0CAMPAIGNS:ERROR", "CAMPAIGNS UNAVAILABLE   RETRYING"]

    if not rows:
        return ["\0CAMPAIGN:EMPTY", "", "NO TEMPEST CAMPAIGNS"]
    table = [("CAMPAIGN", "OCXO", "SEC", "START WIN", "START PPB", "START ALT",
              "END WIN", "END PPB", "END ALT", "DELTA PPB", "DELTA ALT", "CAMP N", "CAMP PPB", "CAMP TAU")]

    for row in rows:
        active = bool(row.get("active"))
        name = str(row.get("campaign") or "?")
        if not row.get("report_present"):
            name += " [WAIT]"
        elif row.get("viable") is False:
            name += " [X]"
        end_ppb = row.get("end_ppb") or {}
        end_alt = _to_float(row.get("end_altitude_m"))
        ratio = row.get("ratio") or {}
        count = _fmt(ratio.get("n"), ",d", 0)
        seconds = _fmt(_to_int(row.get("pps_count")), "d", 0)
        name = _campaign_cell(name, active, 18).rstrip()
        start_win = _window_label(row.get("ppb_start_window", "60_sec"))
        end_win = _window_label(row.get("ppb_bookend_window", "60_sec"))
        for lane in ("ocxo1", "ocxo2"):
            start, start_alt, end, altitude, mean, delta, delta_alt = (
                _clock_campaign_cells(row, lane, end_ppb.get(lane), end_alt))
            tau = ocxo_tau(ratio, lane) if ratio else None
            table.append((name, lane.upper(), seconds, start_win, start, start_alt, end_win, end, altitude,
                          delta, delta_alt, count, mean, tau or "---"))

    lines = [f"\0CAMPAIGN:{rows[0]['id']}"]
    for index, line in enumerate(_campaign_table_lines(table, 2, separator="  ")):
        if index > 1 and index % 2 == 1:
            lines.append("")  # Separate campaigns while keeping their OCXO rows together.
        lines.append(line)
    return lines



def _clockface_value(r: dict, lane: str):
    """Return the operator clockface in the currently active coordinate scope."""
    if lane == "vclock":
        # V4 deliberately has no duplicate VCLOCK ns clockface; GNSS is the
        # canonical disciplined nanosecond reference in both coordinate scopes.
        lane = "gnss"

    field = {
        "gnss": "gnss_ns",
        "ocxo1": "ocxo1_ns",
        "ocxo2": "ocxo2_ns",
        "dwt": "dwt_cycles",
    }.get(lane)
    if field is None:
        return None

    campaign = r.get("campaign_delta") if isinstance(r.get("campaign_delta"), dict) else {}
    if r.get("campaign_present"):
        clockfaces = campaign.get("clockfaces") if isinstance(campaign.get("clockfaces"), dict) else {}
        return _to_int(clockfaces.get(field))

    return _to_int(_field(r, f"clockfaces.{field}", default=None))

def _campaign_ppb(r: dict, lane: str):
    """Return firmware-authored TEMPEST campaign PPB from the optional delta."""
    campaign = r.get("campaign_delta") if isinstance(r.get("campaign_delta"), dict) else {}
    if not campaign or str(campaign.get("state") or "STOPPED").upper() != "STARTED":
        return None
    if lane == "gnss_raw":
        adjudication = campaign.get("adjudication") if isinstance(campaign.get("adjudication"), dict) else {}
        return _to_float(_path_get(adjudication, "extra_clocks.gnss_raw_ppb", None))
    return _to_float(_path_get(campaign, f"stats.ppb.{lane}", None))





def _monitor_count(r: dict) -> int:
    value = _to_int(_field(r, "stats.ocxo1.welford.n", default=None))
    if value is not None:
        return value
    return _to_int(r.get("instrument_age_seconds")) or 0

# ---------------------------------------------------------------------
# Combined clocks readout
# ---------------------------------------------------------------------

def _ocxo_window_lines(r):
    headings = ("1-SEC", "60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR")
    lines = ["", f"{'LIVE':<8} " + " ".join(label.rjust(PHOTONS_MEAN_WIDTH) for label in headings)]
    for lane in ("ocxo1", "ocxo2"):
        interval = r.get(lane + "_interval_ns")
        now = None if interval is None else interval - 1_000_000_000
        values = [now, *(_ppb_bucket(r, lane, key) for key in PPB_BUCKET_KEYS)]
        cells = (_sign_float(value, PHOTONS_MEAN_WIDTH, 6) for value in values)
        lines.append(f"{lane.upper():<8} " + " ".join(cells))
    return lines


def clocks_combined_readout() -> list[str]:
    lines = []

    try:
        p = _get_pi_clocks_report()
    except Exception:
        return ["CLOCKS: UNAVAILABLE", *_ocxo_window_lines({})]

    report = p.get("report") if isinstance(p.get("report"), dict) else p
    if not isinstance(report, dict) or not report:
        return ["CLOCKS: FEED UNAVAILABLE", *_ocxo_window_lines({})]

    age = _LIVE_CACHE.age_s(CLOCKS_TOPIC)
    if age is not None and age > 4:
        return ["CLOCKS: FEED STALE", *_ocxo_window_lines({})]

    r = report
    state = str(r.get("campaign_state") or ("STARTED" if r.get("campaign_present") else "STOPPED")).upper()
    campaign = r.get("campaign") or "STOPPED"
    elapsed = r.get("campaign_elapsed") or "00:00:00"
    instrument_elapsed = r.get("instrument_elapsed") or "00:00:00"

    active = state == "STARTED"
    if active:
        identity = f"CAMPAIGN: {campaign}  ELAPSED: {elapsed}"
    else:
        identity = f"CAMPAIGN: STOPPED  INSTRUMENT: {instrument_elapsed}"
    line = identity + f"    SERVO: {_servo_state(r)}"
    recoverable = _recoverable_status(CLOCKS_RECOVERY_CONFIG_KEY)
    if recoverable != "NOMINAL":
        line += f"    RECOVERABLE: {recoverable}"
    lines.append(line)
    lines.append("")

    # Span the first two LIVE buckets including their separator.
    clock_width = 2 * PHOTONS_MEAN_WIDTH + 1
    lines.append(f"{'CLOCK':<8} {'NANOSECONDS':>{clock_width}}")
    for name in ("GNSS", "VCLOCK"):
        value = _clockface_value(r, name.lower())
        lines.append(f"{name:<8} {_comma_int(value, clock_width)}")

    lines.extend(_ocxo_window_lines(r))

    try:
        snapshot = _get_system_snapshot()
    except Exception:
        snapshot = {}
    # Pair current CLOCKS probe readings with the PHOTONS rolling means.
    snapshot = _CLOCKS_RTD.project(snapshot, age)
    photons = _PHOTONS_LIVE_TAP.latest()
    lines.append("")
    lines.extend(photons_temperature_block({
        **snapshot, "temperature_stats": photons.get("temperature_stats"),
        "photons": photons.get("photons"),
    }, clocks=True))

    # ── DAC detail ──
    lines.append("")
    campaign_dac = (
        _get_campaign_dac_recording(campaign) if r.get("campaign_present") else None
    )
    lines.extend(_dac_detail_lines(r, campaign_dac))
    lines.append("")

    # ── Raw cycle static prediction ──
    raw_cycle_rows = (
        ("GNSS", "pps"),
        ("VCLOCK", "vclock"),
        ("OCXO1", "ocxo1"),
        ("OCXO2", "ocxo2"),
    )
    raw_cycle_values = []
    for name, lane in raw_cycle_rows:
        valid = _to_bool(_prediction_value(r, lane, "valid"))
        predicted = _to_int(_prediction_value(r, lane, "prediction_cycles"))
        actual = _to_int(_prediction_value(r, lane, "actual_cycles"))
        residual = _to_int(_prediction_value(r, lane, "residual_cycles"))
        if valid is not True:
            predicted = actual = residual = None
        raw_cycle_values.append((name, predicted, actual, residual))

    if any(value is not None for _, predicted, actual, residual in raw_cycle_values
           for value in (predicted, actual, residual)):
        width = PHOTONS_MEAN_WIDTH
        lines.append(
            f"{'CYCLES':<8} {'PREDICTED':>{width}} {'ACTUAL':>{width}} {'RES':>{width}}"
        )
        for name, predicted, actual, residual in raw_cycle_values:
            lines.append(
                f"{name:<8} {_comma_int(predicted, width)} {_comma_int(actual, width)}"
                f" {_sign_int(residual, width)}"
            )
        lines.append("")

    # ── GNSS status ──
    lines.append(_gnss_status_line(snapshot))
    lines.append("")

    data = r["campaign_delta"] if active else last_tempest.get()
    if data:
        lines.extend(_clock_campaign_lines(data, r if active else None))

    return lines


# ---------------------------------------------------------------------
# PHOTONS / LANTERN presentation
# ---------------------------------------------------------------------


def _json_object(value) -> dict:
    """Normalize a JSONB/text payload into a dictionary for read-only display."""
    if isinstance(value, dict):
        return value
    if isinstance(value, str):
        try:
            import json
            parsed = json.loads(value)
        except Exception:
            return {}
        return parsed if isinstance(parsed, dict) else {}
    return {}


def _photons_cumulative_stats(payload: dict | None) -> dict | None:
    """Return the firmware cumulative accepted-lap sufficient state."""
    root = _json_object(payload)
    instrument = root.get("photons") if isinstance(root.get("photons"), dict) else {}
    stats = instrument.get("stats") if isinstance(instrument.get("stats"), dict) else {}
    w = stats.get("lap_time") if isinstance(stats.get("lap_time"), dict) else {}
    science = instrument.get("science") if isinstance(instrument.get("science"), dict) else {}
    accepted = science.get("accepted") if isinstance(science.get("accepted"), dict) else {}
    excluded = science.get("excluded") if isinstance(science.get("excluded"), dict) else {}

    n = _to_int(w.get("n"))
    if n is None:
        n = _to_int(stats.get("lap_count"))
    mean = _to_float(w.get("mean"))
    m2 = _to_float(w.get("m2"))
    total = _to_int(stats.get("total_lap_gnss_ns"))
    accepted_total = _to_int(accepted.get("count"))
    excluded_total = _to_int(excluded.get("count"))

    if n is None or mean is None or m2 is None:
        return None
    return {
        "n": n,
        "mean": mean,
        "m2": m2,
        "total": total,
        "accepted_total": accepted_total,
        "excluded_total": excluded_total,
    }


def _photons_population_delta(before_payload: dict | None, after_payload: dict | None) -> dict | None:
    """Reverse two cumulative Welford snapshots into their exact intervening population.

    PHOTONS publishes sufficient state, so Metrics can reconstruct campaign
    scatter only when its exclusive start boundary and unchanged epoch survive.
    The grand-ratio total supplies the displayed mean when available; Welford
    subtraction supplies M2/SD/SE.
    """
    before = _photons_cumulative_stats(before_payload)
    after = _photons_cumulative_stats(after_payload)
    if after is None:
        return None

    if before is None:
        return None

    before_root = _json_object(before_payload)
    after_root = _json_object(after_payload)
    campaign = after_root.get("campaign") or {}
    first_stats = (before_root.get("photons") or {}).get("stats") or {}
    last_stats = (after_root.get("photons") or {}).get("stats") or {}
    start = _to_int(campaign.get("start_after_sequence"))
    count = _to_int(campaign.get("public_count"))
    sequence = _to_int(after_root.get("sequence"))
    reset = _to_int(first_stats.get("reset_count"))
    if (start is None or count is None or sequence != start + count
            or _to_int(before_root.get("sequence")) != start
            or reset is None or reset != _to_int(last_stats.get("reset_count"))):
        return None
    campaign_stats = _photons_producer_campaign_stats(after_root)
    total0, total1 = before.get("total"), after.get("total")
    if (total0 is None or total1 is None
            or after["n"] - before["n"] != _to_int(campaign_stats.get("lap_count"))
            or total1 - total0 != _to_int(campaign_stats.get("total_lap_gnss_ns"))):
        return None

    n0 = int(before["n"])
    n1 = int(after["n"])
    n = n1 - n0
    if n <= 0:
        return None

    # Reverse the Welford merge formula.  Use cumulative Welford means for the
    # cross term, then prefer the integer grand-ratio difference for display.
    if n0 == 0:
        subset_mean_w = float(after["mean"])
        subset_m2 = float(after["m2"])
    else:
        subset_mean_w = (
            n1 * float(after["mean"]) - n0 * float(before["mean"])
        ) / n
        delta = subset_mean_w - float(before["mean"])
        cross = delta * delta * n0 * n / n1
        subset_m2 = float(after["m2"]) - float(before["m2"]) - cross

    # Published doubles can leave a microscopic negative after subtraction.
    if subset_m2 < 0.0 and abs(subset_m2) < 1.0e-6 * max(1.0, abs(float(after["m2"]))):
        subset_m2 = 0.0
    if subset_m2 < 0.0:
        raise ValueError("PHOTONS campaign Welford subtraction has negative M2")

    total0 = before.get("total")
    total1 = after.get("total")
    if total0 is not None and total1 is not None and int(total1) >= int(total0):
        mean = (int(total1) - int(total0)) / n
    else:
        mean = subset_mean_w

    sd = math.sqrt(subset_m2 / (n - 1)) if n >= 2 else None
    se = sd / math.sqrt(n) if n >= 2 else None

    accepted0 = before.get("accepted_total")
    accepted1 = after.get("accepted_total")
    excluded0 = before.get("excluded_total")
    excluded1 = after.get("excluded_total")

    return {
        "n": n,
        "mean": mean,
        "m2": subset_m2,
        "stddev": sd,
        "stderr": se,
        "accepted": (
            int(accepted1) - int(accepted0)
            if accepted0 is not None and accepted1 is not None and int(accepted1) >= int(accepted0)
            else n
        ),
        "excluded": (
            int(excluded1) - int(excluded0)
            if excluded0 is not None and excluded1 is not None and int(excluded1) >= int(excluded0)
            else None
        ),
    }


def _photons_instrument_stats(payload: dict | None) -> dict | None:
    """Return the current always-on accepted-lap Welford without differencing."""
    state = _photons_cumulative_stats(payload)
    if state is None:
        return None
    n = int(state["n"])
    if n == 0:
        return None
    sd = math.sqrt(float(state["m2"]) / (n - 1)) if n >= 2 else None
    se = sd / math.sqrt(n) if n >= 2 else None
    return {
        "n": n,
        "mean": float(state["mean"]),
        "m2": float(state["m2"]),
        "stddev": sd,
        "stderr": se,
        "accepted": state.get("accepted_total"),
        "excluded": state.get("excluded_total"),
    }


def _photons_fragment_stats(payload: dict | None) -> dict:
    """Return the producer-authored statistics and counts for one cadence cell."""
    root = _json_object(payload)
    instrument = root.get("photons")
    if not isinstance(instrument, dict):
        raise ValueError("PHOTONS_FRAGMENT.photons is required")

    race = instrument.get("race")
    if not isinstance(race, dict):
        raise ValueError("PHOTONS_FRAGMENT.photons.race is required")
    if race.get("accounting") != "TIMEPOP_CADENCE_V1":
        raise ValueError(
            f"unsupported PHOTONS race accounting {race.get('accounting')!r}"
        )

    flight = race.get("flight_ns")
    if not isinstance(flight, dict):
        raise ValueError("PHOTONS_FRAGMENT.photons.race.flight_ns is required")

    science = instrument.get("science")
    if not isinstance(science, dict):
        raise ValueError("PHOTONS_FRAGMENT.photons.science is required")
    accepted = science.get("accepted")
    excluded = science.get("excluded")
    if not isinstance(accepted, dict) or not isinstance(excluded, dict):
        raise ValueError("PHOTONS_FRAGMENT science counts are required")

    values = {
        "n": _to_int(flight.get("n")),
        "mean": _to_float(flight.get("mean")),
        "m2": _to_float(flight.get("m2")),
        "stddev": _to_float(flight.get("stddev")),
        "stderr": _to_float(flight.get("stderr")),
        "accepted": _to_int(accepted.get("count_this_fragment")),
        "excluded": _to_int(excluded.get("count_this_fragment")),
        "missed": _to_int(race.get("missed_this_fragment")),
    }
    missing = [name for name, value in values.items() if value is None]
    if missing:
        raise ValueError(
            "PHOTONS_FRAGMENT cadence testimony is missing " + ", ".join(missing)
        )

    projected = _to_int(instrument.get("projected_laps_this_fragment"))
    if projected is None:
        raise ValueError(
            "PHOTONS_FRAGMENT.photons.projected_laps_this_fragment is required"
        )
    if values["n"] != projected:
        raise ValueError(
            "PHOTONS_FRAGMENT flight population disagrees with projected laps: "
            f"flight_n={values['n']} projected={projected}"
        )

    # SPURIOUS counts edges, independently of completed or MISSED flights.
    # Historical rows have no gate testimony; display unavailable, never zero.
    values["spurious"] = None
    reasons = ("early", "duplicate", "late", "unarmed")
    values.update({reason: None for reason in reasons})
    spurious_fields = ("spurious_count_total", "spurious_this_fragment")
    reason_fields = tuple(f"spurious_{reason}_{suffix}" for reason in reasons
                          for suffix in ("count_total", "this_fragment"))
    bounds = ("capture_min_ns", "capture_max_ns",
              "capture_min_cycles", "capture_max_cycles")
    if "capture_gate" in race:
        if race["capture_gate"] not in ("TOTAL_MEAN_6SD_V1", "EXPLICIT_WINDOW_V1"):
            raise ValueError("PHOTONS_FRAGMENT has an unknown capture gate contract")
        total, count = (race.get(field) for field in spurious_fields)
        if any(isinstance(value, bool) or not isinstance(value, int) or value < 0
               for value in (total, count)):
            raise ValueError("PHOTONS_FRAGMENT spurious counts must be nonnegative integers")
        if total > 0xFFFFFFFFFFFFFFFF or count > total:
            raise ValueError("PHOTONS_FRAGMENT has impossible spurious edge counts")
        values["spurious"] = count
        if race["capture_gate"] == "EXPLICIT_WINDOW_V1":
            window = tuple(race.get(field) for field in bounds)
            if any(isinstance(v, bool) or not isinstance(v, int) or v < 1
                   for v in window):
                raise ValueError("PHOTONS_FRAGMENT acquisition bounds must be positive integers")
            low_ns, high_ns, low_cycles, high_cycles = window
            if not (low_ns < high_ns <= 0xFFFFFFFF and
                    low_cycles <= high_cycles <= 0x7FFFFFFF):
                raise ValueError("PHOTONS_FRAGMENT has impossible acquisition bounds")
            reason_total = reason_count = 0
            for reason in reasons:
                rt = race.get(f"spurious_{reason}_count_total")
                rf = race.get(f"spurious_{reason}_this_fragment")
                if any(isinstance(v, bool) or not isinstance(v, int) or v < 0
                       for v in (rt, rf)):
                    raise ValueError("PHOTONS_FRAGMENT spurious reasons must be nonnegative integers")
                if rt > 0xFFFFFFFFFFFFFFFF or rf > rt:
                    raise ValueError("PHOTONS_FRAGMENT has impossible spurious reason counts")
                values[reason] = rf
                reason_total += rt
                reason_count += rf
            if (reason_total, reason_count) != (total, count):
                raise ValueError("PHOTONS_FRAGMENT spurious reason counts do not close")
        elif any(field in race for field in reason_fields + bounds):
            raise ValueError("PHOTONS_FRAGMENT explicit fields have a historical gate contract")
    elif any(field in race for field in spurious_fields + reason_fields + bounds):
        raise ValueError("PHOTONS_FRAGMENT spurious counts lack a capture gate contract")

    return values


def _photons_producer_lap_buckets(payload: dict | None, *, historical: bool = False) -> dict:
    """Read absolute means; decode old campaign rows under their recorded contract."""
    root = _json_object(payload)
    if not root and historical:
        return {}
    stats = (root.get("photons") or {}).get("stats") or {}
    semantics = stats.get("lap_semantics")
    if semantics == "MEAN_LAP_NS_V1":
        # The Pi owns corrected means. Never fill gaps from the RAW windows.
        buckets = (root.get("nor12r") or stats).get("lap_buckets")
        if not isinstance(buckets, dict):
            raise ValueError("PHOTONS lap_buckets are missing")
        field = "mean_lap_ns"
        baseline_ns = None
    elif historical and semantics is None:
        buckets = stats.get("ppb_buckets")
        if not isinstance(buckets, dict):
            raise ValueError("historical PHOTONS buckets are missing")
        baseline_fs = _to_int(stats.get("lap_baseline_fs"))
        standard_ps = _to_int(stats.get("standard_lap_ps"))
        if baseline_fs is not None:
            baseline_ns = baseline_fs / 1_000_000.0
        elif standard_ps is not None:
            baseline_ns = standard_ps / 1000.0
        else:
            raise ValueError("historical PHOTONS bucket coordinate is missing")
        if baseline_ns <= 0:
            raise ValueError("historical PHOTONS bucket coordinate is invalid")
        if stats.get("ppb_semantics") not in (None, "LAP_BASELINE_NS_OFFSET_V1"):
            raise ValueError("unsupported historical PHOTONS bucket semantics")
        field = "ppb"
    else:
        raise ValueError(f"unsupported PHOTONS lap semantics {semantics!r}")
    values = {}
    for key in PPB_BUCKET_KEYS:
        item = buckets.get(key)
        if item is None:
            values[key] = None
            continue
        if not isinstance(item, dict):
            raise ValueError(f"PHOTONS {key} bucket must be an object")
        n = _to_int(item.get("sample_count"))
        value = _to_float(item.get(field))
        if ((root.get("nor12r") or {}).get("model") in Q_MODELS
                and n == 0 and item.get(field) is None):
            # Empty Q buckets still carry the count of unavailable seconds.
            values[key] = None
            continue
        if n is None or n <= 0 or value is None or not math.isfinite(value):
            raise ValueError(f"PHOTONS {key} bucket has invalid population/mean")
        if baseline_ns is not None:
            value = (baseline_ns + value if stats.get("ppb_semantics") is not None
                     else baseline_ns * (1.0 + value / 1.0e9))
        if value <= 0:
            raise ValueError(f"PHOTONS {key} mean must be positive")
        values[key] = value
    return values


def _photons_producer_campaign_stats(payload: dict | None) -> dict:
    """Return the Teensy-authored LANTERN campaign statistics, if present."""
    root = _json_object(payload)
    campaign = root.get("campaign") if isinstance(root.get("campaign"), dict) else {}
    stats = campaign.get("stats") if isinstance(campaign.get("stats"), dict) else {}
    return stats


def _campaign_mean_lap(campaign):
    return campaign.get("mean_lap_ns", (campaign.get("stats") or {}).get("mean_lap_ns"))


def _photons_population_mean(stats: dict, *, count_key: str = "lap_count"):
    """Display the producer mean only for a real, internally consistent population."""
    n = _to_int(stats.get(count_key))
    total = _to_int(stats.get("total_lap_gnss_ns"))
    if n is None or n < 0 or total is None or total < 0:
        raise ValueError("PHOTONS population count/time are invalid")
    if n == 0:
        if total != 0:
            raise ValueError("PHOTONS empty population has nonzero total time")
        return None
    mean = _to_float(stats.get("mean_lap_ns"))
    if total == 0 or mean is None or not math.isfinite(mean) or abs(mean - total / n) > 1.0e-6:
        raise ValueError("PHOTONS mean does not close with count/time")
    return mean


def _photons_summary(payload: dict) -> dict:
    instrument_stats = (payload.get("photons") or {}).get("stats") or {}
    campaign = payload.get("campaign") or {}
    seconds = _to_int(campaign.get("public_count") if campaign else instrument_stats.get("update_count"))
    if seconds is None or seconds < 0:
        raise ValueError("PHOTONS observation seconds are missing")
    return {
        "seconds": seconds,
        "buckets": _photons_producer_lap_buckets(payload),
    }


def _photons_summary_header(label="SEC") -> str:
    headings = ("1-SEC", "60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR")
    return f"{label:<8} " + " ".join(f"{name:>{PHOTONS_MEAN_WIDTH}}" for name in headings)


def _photons_summary_line(summary: dict, lap_1s) -> str:
    buckets = summary["buckets"]
    means = [lap_1s, *(buckets[key] for key in PPB_BUCKET_KEYS)]
    cells = [_fmt(value, f">{PHOTONS_MEAN_WIDTH},.6f", PHOTONS_MEAN_WIDTH) for value in means]
    return _fmt(summary["seconds"], "d", 0).ljust(8) + " " + " ".join(cells)


def _get_lantern_campaign_summaries() -> list[dict]:
    """Read the latest durable display summary from each LANTERN master.

    PHOTONS writes master.report in the same transaction as the canonical
    detail row, including the final observation. A master without a report
    has no summary to show; opening this panel never searches per-second history.
    """
    with open_db(row_dict=True) as conn:
        conn.execute("SET TRANSACTION READ ONLY")
        conn.execute("SET LOCAL statement_timeout = '2s'")
        conn.execute("SET LOCAL max_parallel_workers_per_gather = 0")
        rows = conn.execute(
            """
            SELECT master.id, master.campaign, master.active,
                   master.payload ->> 'interrupted_at' AS interrupted_at,
                   master.payload ->> 'lap_model' AS lap_model,
                   master.payload #> '{nor14_pin,revision}' AS pinned_revision,
                   master.payload #> '{nor14_start,applied_revision}' AS start_revision,
                   CASE WHEN master.active THEN master.payload #> '{nor14_latest,applied_revision}'
                        ELSE master.payload #> '{nor14_end,applied_revision}' END AS end_revision,
                   master.payload #>> '{nor14_population,fixed_seconds}' AS fixed_seconds,
                   master.payload #>> '{nor14_start,fixed_seconds}' AS start_fixed,
                   CASE WHEN master.active THEN master.payload #>> '{nor14_latest,fixed_seconds}'
                        ELSE master.payload #>> '{nor14_end,fixed_seconds}' END AS end_fixed,
                   master.payload #>> '{nor14_population,interpolated_seconds}' AS interpolated_seconds,
                   master.payload #>> '{nor14_start,interpolated_seconds}' AS start_interpolated,
                   CASE WHEN master.active THEN master.payload #>> '{nor14_latest,interpolated_seconds}'
                        ELSE master.payload #>> '{nor14_end,interpolated_seconds}' END AS end_interpolated,
                   master.payload #>> '{nor14_population,clamped_seconds}' AS clamped_seconds,
                   master.payload #>> '{nor14_start,clamped_seconds}' AS start_clamped,
                   CASE WHEN master.active THEN master.payload #>> '{nor14_latest,clamped_seconds}'
                        ELSE master.payload #>> '{nor14_end,clamped_seconds}' END AS end_clamped,
                   master.payload #>> '{nor14_population,provisional_seconds}' AS provisional_seconds,
                   master.payload #>> '{nor14_start,provisional_seconds}' AS start_provisional,
                   CASE WHEN master.active THEN master.payload #>> '{nor14_latest,provisional_seconds}'
                        ELSE master.payload #>> '{nor14_end,provisional_seconds}' END AS end_provisional,
                   master.payload ->> 'start_altitude_m' AS start_altitude_m,
                   CASE WHEN master.active THEN master.payload ->> 'latest_altitude_m'
                        ELSE master.payload ->> 'end_altitude_m' END AS end_altitude_m,
                   master.payload ->> 'start_lap_ns' AS start_lap_ns,
                   CASE
                       WHEN master.payload #> '{report,nor12r}' IS NOT NULL
                            OR master.payload ->> 'lap_bookend_window' IN ('10_min', '60_min')
                           THEN master.payload ->> (CASE WHEN master.active THEN 'latest_lap_ns'
                                                         ELSE 'end_lap_ns' END)
                       ELSE COALESCE(
                           CASE WHEN COALESCE(master.payload ->> 'lap_bookend_window', '60_sec') = '60_sec'
                                THEN master.payload ->> (CASE WHEN master.active THEN 'latest_lap_ns'
                                                              ELSE 'end_lap_ns' END) END,
                           CASE WHEN master.active OR master.payload #>> '{report,campaign_final}' = 'true'
                                THEN master.payload #>> '{report,instrument_stats,lap_buckets,60_sec,mean_lap_ns}' END
                       )
                   END AS end_lap_ns,
                   COALESCE(master.payload ->> 'lap_bookend_window', '60_sec')
                       AS lap_bookend_window,
                   master.payload @> '{"stop_boundary_pending":true}'::jsonb AS stop_pending,
                   master.payload #>> '{report,campaign_public_count}' AS seconds,
                   CASE WHEN master.payload ? 'mean_lap_ns' THEN master.payload ->> 'mean_lap_ns'
                        ELSE master.payload #>> '{report,campaign_stats,mean_lap_ns}' END AS mean_lap_ns
            FROM campaign_master AS master
            WHERE master.campaign_type = %s
            ORDER BY master.ts DESC, master.id DESC
            """,
            (CAMPAIGN_TYPE_LANTERN,),
        ).fetchall()

    summaries = []
    for row in rows:
        summaries.append({
            "id": _to_int(row["id"]),
            "campaign": row["campaign"],
            "active": bool(row["active"]),
            "interrupted_at": row["interrupted_at"],
            "start_altitude_m": _to_float(row["start_altitude_m"]),
            "end_altitude_m": _to_float(row["end_altitude_m"]),
            "start_lap_ns": _to_float(row["start_lap_ns"]),
            "end_lap_ns": _to_float(row["end_lap_ns"]),
            "lap_model": row["lap_model"],
            "revision_note": q_revision_note(row["pinned_revision"], row["start_revision"], row["end_revision"]),
            "fixed_seconds": _to_int(row["fixed_seconds"]),
            "start_fixed": _to_int(row["start_fixed"]),
            "end_fixed": _to_int(row["end_fixed"]),
            "interpolated_seconds": _to_int(row["interpolated_seconds"]),
            "start_interpolated": _to_int(row["start_interpolated"]),
            "end_interpolated": _to_int(row["end_interpolated"]),
            "clamped_seconds": _to_int(row["clamped_seconds"]),
            "start_clamped": _to_int(row["start_clamped"]),
            "end_clamped": _to_int(row["end_clamped"]),
            "provisional_seconds": _to_int(row["provisional_seconds"]),
            "start_provisional": _to_int(row["start_provisional"]),
            "end_provisional": _to_int(row["end_provisional"]),
            "lap_bookend_window": row["lap_bookend_window"],
            "stop_pending": row["stop_pending"],
            "mean_lap_ns": _to_float(row["mean_lap_ns"]),
            "seconds": _to_int(row["seconds"]),
        })
    return summaries


def _get_photons_rolling_payloads() -> list[dict]:
    """Return arrival-ordered PHOTONS publications seen by this Metrics process.

    This is deliberately a live PUBSUB tail.  Metrics does not bootstrap or
    repair it from campaign_detail: after Metrics starts, the window fills from
    actual PHOTONS publications and stops moving immediately if the feed stops.
    """
    return _PHOTONS_LIVE_TAP.history()


def _nor12_observe(samples, previous, payload, high, low):
    """Reconstruct paired optical levels only on feeds without a producer decision."""
    stats = payload["photons"]["stats"]
    dac = payload.get("laser_dac") or {}
    volts = _to_float(dac.get("commanded_dac_v"))
    if dac.get("state") != "CONFIGURED" or volts is None or not math.isfinite(volts):
        samples.clear()
        return {}

    seq = payload.get("sequence")
    update = stats.get("update_count")
    if seq is None or update is None or any(v is None or not math.isfinite(v) for v in (low, high)):
        samples.clear()
        return {}

    if previous is not None:
        # The receipt snapshot can postdate some races. Skip the change
        # fragment, including consecutive changes, then collect five new pairs.
        prior = previous.get("laser_dac") or {}
        keys = ("commanded_dac_v", "commanded_code", "write_count", "last_write_at_utc")
        if prior.get("state") == "CONFIGURED" and any(prior.get(k) != dac.get(k) for k in keys):
            samples.clear()
            return {}
        before = previous["photons"]["stats"]
        if samples and (seq != previous["sequence"] + 1 or update != before["update_count"] + 1
                        or stats.get("reset_count") != before.get("reset_count")
                        or stats.get("acquisition_id") != before.get("acquisition_id")):
            samples.clear()

    samples.append((low, high))
    if len(samples) < NOR12_SECONDS:
        return {}

    # Equal weight per paired second, not per ADC conversion.
    low5 = math.fsum(lo for lo, _ in samples) / NOR12_SECONDS
    high5 = math.fsum(hi for _, hi in samples) / NOR12_SECONDS
    return dict(low5=low5, high5=high5, midpoint=(high5 + low5) / 2)


def _photons_rolling_rows(payloads: list[dict]) -> list[dict]:
    """Display the Pi LAP alongside the independent firmware race health."""
    # Do not mix normalization or optical window sources in the live tail.
    start = len(payloads)
    if payloads:
        model = payloads[-1]["photons"]["voltage_normalization"]["model_id"]
        controlled = bool(nor12_control(payloads[-1]))
        threshold = (payloads[-1].get("laser_dac") or {}).get("threshold_mv")
        target_q = (payloads[-1].get("servo") or {}).get("target_q")
        tracking = bool((payloads[-1].get("servo") or {}).get("enabled"))
        # Keep older q decisions out of the HIGH1 voltage column and vice versa.
        last_lap = payloads[-1].get("nor12r") or {}
        schema, lap_model = last_lap.get("schema"), last_lap.get("model")
        policy = last_lap.get("policy")
        while (start and payloads[start - 1]["photons"]["voltage_normalization"]["model_id"] == model
               and (payloads[start - 1].get("nor12r") or {}).get("schema") == schema
               and (payloads[start - 1].get("nor12r") or {}).get("model") == lap_model
               and (payloads[start - 1].get("nor12r") or {}).get("policy") == policy
               and (payloads[start - 1].get("laser_dac") or {}).get("threshold_mv") == threshold
               and (payloads[start - 1].get("servo") or {}).get("target_q") == target_q
               and bool((payloads[start - 1].get("servo") or {}).get("enabled")) == tracking
               and bool(nor12_control(payloads[start - 1])) == controlled):
            start -= 1
    rows = []
    samples = deque(maxlen=NOR12_SECONDS)
    previous = None
    for current in payloads[start:]:
        stats = _photons_fragment_stats(current)
        campaign = current.get("campaign") or {}
        instrument_stats = (current.get("photons") or {}).get("stats") or {}
        seconds = _to_int(campaign.get("public_count") if campaign else instrument_stats.get("update_count"))
        if seconds is None or seconds < 0:
            raise ValueError("PHOTONS cadence-cell seconds are missing")
        n = stats["n"]
        result = current.get("nor12r")
        q = (result or {}).get("model") in Q_MODELS
        witness_only = q or (result or {}).get("model") == "RAW"
        normalization = current["photons"]["voltage_normalization"]
        if not witness_only:
            pd_out = current["photons"].get("pd_out") or {}
            if normalization["voltage_source"] == HIGH1_VOLTAGE_SOURCE:
                high1_mv = fragment_high1(normalization, pd_out)
            else:
                # An older model's correction can use a different predictor.
                high1_mv = pd_out.get("high1_mv") if pd_out.get("sample_count", 0) > 0 else None
        raw = normalization["raw_flight_ns"]
        published = normalization["published_flight_ns"]
        if raw["n"] != n or published != current["photons"]["race"]["flight_ns"]:
            raise ValueError("PHOTONS rolling raw/normalized populations disagree")
        reference = float(normalization["reference_mv"])
        adjustment = float(normalization["adjustment_ns"])
        if not all(math.isfinite(v) for v in (reference, adjustment)):
            raise ValueError("PHOTONS normalization coefficients/adjustment must be finite")
        if n > 0:
            raw_mean = float(raw["mean"])
            if witness_only:
                if (not math.isfinite(raw_mean) or published != raw or adjustment != 0
                        or (not q and (result["adjustment_ns"] != 0 or result["lap_ns"] != raw_mean))):
                    raise ValueError("PHOTONS RAW timing must be unadjusted")
            else:
                recorded_mv = float(normalization["high_mv"])
                if not all(math.isfinite(v) for v in (raw_mean, stats["mean"], recorded_mv)):
                    raise ValueError("PHOTONS populated second requires finite means and voltage")
                if not math.isclose(adjustment, voltage_adjustment(normalization, recorded_mv),
                                    rel_tol=0.0, abs_tol=1e-6):
                    raise ValueError("PHOTONS voltage formula does not close")
            if not math.isclose(raw_mean + adjustment, stats["mean"],
                                rel_tol=0.0, abs_tol=1e-6):
                raise ValueError("PHOTONS RAW + ADJ does not equal NORM")
        if witness_only:
            # NOR14 uses the same fragment's paired returns even without ADC.
            cells = {"alpha": alpha_panel.sample(current), "calibration": current.get("nor14_calibration")}
            if q:
                cells["canonical_q"] = result
                if result["model"] == "NOR15":
                    cells["science_ready"] = current.get("science_ready")
                    cells["ten_min"] = (current.get("lap_scatter") or {}).get("windows", {}).get("10_min")
        else:
            # Preserve historical voltage witnesses and published corrections.
            servo = nor12_control(current)
            if servo:
                cells = {"low5": servo["low5_mv"], "high5": servo["high5_mv"],
                         "midpoint": servo["midpoint_mv"]}
            else:
                cells = _nor12_observe(samples, previous, current, high1_mv, pd_out.get("low1_mv"))

        # The Pi correction is a separate layer, not a firmware adjustment.
        lap = result["lap_ns"] if result else stats["mean"]
        rows.append({
            "second": seconds,
            "servo": current.get("servo"),
            "health": _photons_race_health(stats, current["photons"]["race"]),
            "normalized_mean": lap if q or n else None,
            "adjustment_ns": (result["adjustment_ns"] if result else adjustment) if q or n else None,
            "raw_mean": raw_mean if n > 0 else None,
            **cells,
        })
        previous = current
    return rows


def _photons_lap_scatter_lines(payload: dict) -> list[str]:
    """Use the producer's published LAP population and scatter."""
    keys = ("1_sec", *PPB_BUCKET_KEYS)
    fields = [("LAP N", "n", ",d"), ("SD PS", "sd_ps", ",.3f"), ("SE PS", "se_ps", ",.3f")]
    show_sources = ((payload.get("nor12r") or {}).get("model") in Q_MODELS and
                    (payload.get("nor14_calibration") or {}).get("lookup") != GRID_POLICY)
    if show_sources and payload["nor12r"]["model"] == "NOR15":
        if payload["nor12r"].get("revision") == NOR15_SERVO_Q_REVISION:
            fields.extend([("RAW N", "raw_n", ",d"), ("SPAN S", "span_seconds", ",d")])
        else:
            fields.extend([("APPLIED", "applied_seconds", ",d"), ("PROV N", "provisional_seconds", ",d")])
        fields.extend([("UNAVAIL", "unavailable_seconds", ",d"), ("MISSING", "missing_seconds", ",d")])
    lines = []
    scatter = payload.get("lap_scatter") or {}
    for label, field, spec in fields:
        windows = scatter.get("raw_windows" if field == "raw_n" else "windows", {})
        if field == "raw_n":
            field = "n"
        cells = []
        for key in keys:
            window = windows.get(key, {})
            legacy = field == "provisional_seconds" and "fixed_seconds" in window
            value = window.get(field, 0 if legacy else None)
            cells.append(_fmt(value, spec, PHOTONS_MEAN_WIDTH).rjust(PHOTONS_MEAN_WIDTH))
        lines.append(f"{label:<8} " + " ".join(cells))
    if show_sources:
        if payload["nor12r"]["model"] != "NOR15":
            # Reserve the four NOR14 rows for the annunciators on the right.
            lines.extend([" " * len(lines[0])] * 4)
        pin = ((payload.get("campaign") or {}).get("nor14_pin") or {}).get("revision")
        warnings = {}
        for key, heading in zip(PPB_BUCKET_KEYS, ("60-SEC", "10-MIN", "1-HOUR", "8-HOUR", "24-HOUR")):
            bucket = payload["nor12r"]["lap_buckets"].get(key) or {}
            note = q_revision_note(pin, bucket.get("applied_revision"))
            if note:
                warnings.setdefault(note, []).append(heading)
        for note, headings in warnings.items():
            lines[-1] += "    " + note + " " + "/".join(headings)
    return lines


def _q_bookend_note(campaign, end):
    return q_revision_note((campaign.get("nor14_pin") or {}).get("revision"),
                           (campaign.get("nor14_start") or {}).get("applied_revision"),
                           (end or {}).get("applied_revision"))


def _q_counts(fixed, interpolated, clamped, provisional):
    return "---" if fixed is None else f"{fixed:,}/{interpolated or 0:,}/{clamped or 0:,}/{provisional or 0:,}"


def _q_campaign_counts(campaign, end):
    return tuple(_q_counts(item.get("fixed_seconds"), item.get("interpolated_seconds"),
                           item.get("clamped_seconds"), item.get("provisional_seconds")) if item else "---"
                 for item in (campaign.get("nor14_start"), end, campaign.get("nor14_population")))


class _PhotonsReadModel:
    """Refresh durable metadata without delaying the live publication display."""

    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._recoverable = "LOADING"
        self._campaign_lock = threading.Lock()
        self._campaign_rows = None
        self._campaign_error = None
        self._next_campaign_read = 0.0
        self._campaign_key = None

    def get(self, *, campaigns=False, campaign_key=None):
        if campaigns:
            with self._campaign_lock:
                if campaign_key != self._campaign_key or time.monotonic() >= self._next_campaign_read:
                    self._campaign_key = campaign_key
                    try:
                        self._campaign_rows = _get_lantern_campaign_summaries()
                        self._campaign_error = None
                    except Exception:
                        logging.exception("[metrics] LANTERN campaigns unavailable")
                        self._campaign_rows = None
                        self._campaign_error = "UNAVAILABLE   RETRYING"
                    awaiting_boundary = False
                    if self._campaign_rows is not None and campaign_key is not None:
                        # A publication can lead its database commit at START or STOP.
                        expected_active, finals = campaign_key
                        active_id = next((row["id"] for row in self._campaign_rows if row["active"]), None)
                        awaiting_boundary = active_id != expected_active or any(
                            row["stop_pending"] and row["id"] in finals for row in self._campaign_rows)
                    self._next_campaign_read = time.monotonic() + (
                        5.0 if self._campaign_error else 1.0 if awaiting_boundary else 30.0)
                return self._campaign_rows, self._campaign_error, None

        with self._lock:
            if self._thread is None:
                self._thread = threading.Thread(
                    target=self._refresh_loop,
                    name="zpnet-metrics-photons-metadata",
                    daemon=True,
                )
                self._thread.start()
            return None, None, self._recoverable

    def _refresh_loop(self):
        while True:
            try:
                recoverable = _recoverable_status(PHOTONS_RECOVERY_CONFIG_KEY)
            except Exception:
                logging.exception("[metrics] PHOTONS recovery status unavailable")
                recoverable = "UNAVAILABLE"
            with self._lock:
                self._recoverable = recoverable
            time.sleep(5.0)


_PHOTONS_READ_MODEL = _PhotonsReadModel()

def _stability_cell(value, decimals=2, width=11) -> str:
    if value is None:
        return f"{'---':>{width}}"
    return f"{float(value):>{width}.{decimals}f}"


def _photons_stability_lines(payload: dict) -> list[str]:
    """Compact uppercase block table; meaning and checkpoint authority unchanged.

    ROLL_NS is the displayed trailing instrument mean; OPEN_NS is the campaign's
    unfinished block. The SD columns describe completed disjoint block means,
    not uncertainty on the campaign mean. Operational context is displayed on
    the CAMPAIGN line, never in extra caption rows.
    """
    data = payload.get("stability")
    if not isinstance(data, dict) or data.get("schema") != "PI_PHOTONS_STABILITY_V1":
        return []
    if data.get("status") != "ACTIVE":
        return []
    bucket_means = _photons_producer_lap_buckets(payload)
    labels = ((60, "60-SEC", "60_sec"), (600, "10-MIN", "10_min"),
              (3600, "60-MIN", "60_min"), (14400, "4-HOUR", None),
              (28800, "8-HOUR", "8_hour"), (86400, "24-HOUR", "24_hour"))
    lines = [
        f"{'WINDOW':<8} {'ROLL_NS':>{PHOTONS_MEAN_WIDTH}} {'OPEN_NS':>{PHOTONS_MEAN_WIDTH}} {'BLOCKS':>7} "
        f"{'RAW_SDPS':>10} {'NORM_SDPS':>10} {'ADJPS':>10} {'TRENDPS/H':>11}",
    ]
    windows = data.get("windows") or {}
    for seconds, label, bucket in labels:
        stat = windows.get(str(seconds)) or {}
        raw = stat.get("raw") or {}
        normalized = stat.get("normalized") or {}
        roll = bucket_means.get(bucket) if bucket is not None else None
        blocks = raw.get("block_count")
        lines.append(
            f"{label:<8}"
            + " " + _fmt(roll, f'>{PHOTONS_MEAN_WIDTH},.6f', PHOTONS_MEAN_WIDTH)
            + " " + _fmt(raw.get("current_block_mean_ns"), f'>{PHOTONS_MEAN_WIDTH},.6f', PHOTONS_MEAN_WIDTH)
            + f"{str(blocks if blocks is not None else '---'):>7} "
            + _stability_cell(raw.get("block_sd_ps"), 2, 10)
            + _stability_cell(normalized.get("block_sd_ps"), 2, 11)
            + _stability_cell(raw.get("allan_ps"), 2, 10)
            + _stability_cell(raw.get("trend_ps_per_hour"), 2, 11)
        )
    return lines


class NormalizationLine(str):
    def __new__(cls, prefix, tone, note):
        line = super().__new__(cls, f"{prefix}  NORM: ● {note}")
        line.tone = tone
        line.lamp_start = len(prefix) + 2
        return line


def _science_hold_reason(live):
    """Explain the current producer decision without applying a second set of gates."""
    ready = live["science_ready"]
    checks = ready["checks"]
    blockers = ready.get("blockers") or []
    if not blockers:
        return "CHECK READINESS"
    key = blockers[0]
    label = checks.get(key, {}).get("label", key).replace("_", " ")
    if key == "LASER_DRIVE":
        servo = live.get("servo") or {}
        name = "SERVO-Q" if servo.get("target_q") is not None else "HIGH1 SERVO"
        if label == "CHECK DAC":
            return "CHECK LASER DRIVE"
        if label == "OUT OF BAND":
            return "SERVO-Q OUTSIDE SCIENCE BAND"
        if label == "NO Q30":
            return "WAITING FOR FULL Q30"
        if label == "TRACKING":
            return name + " OUTSIDE LOCK BAND"
        if label in ("LIMIT HIGH", "LIMIT LOW"):
            return "DAC AT " + ("UPPER" if label == "LIMIT HIGH" else "LOWER") + " LIMIT"
        if label == "LOCKED":
            return "CHECK SERVO TARGET"
        reason = servo.get("reason") or label
        return name + " " + reason.replace("_", " ")
    if key == "POPULATION":
        return "FILLING 10-MIN WINDOW" if label == "FILLING" else "GAPS IN 10-MIN WINDOW"
    if key == "THERMAL_ENVELOPE":
        if label == "NO RANGE":
            return "NO THERMAL RANGE FOR THRESHOLD"
        return "LASER TEMPERATURE MISSING" if label == "NO RTD" else "LASER TEMPERATURE OUT OF RANGE"
    return {
        "NO SIGNAL": "OPTICAL SIGNAL MISSING",
        "THRESHOLD": "CHECK COMPARATOR THRESHOLD",
        "CROSSOVER": "EDGES TOO CLOSE",
        "OTHER SIDE": "EDGES IN REVERSE ORDER",
        "NO EDGES": "EDGE TIMING UNAVAILABLE",
        "PAIR LOSS": "INCOMPLETE EDGE PAIRS",
        "PIN MISMATCH": "CAMPAIGN CALIBRATION MISMATCH",
        "CONFIGURATION": "CHECK CAPTURE SETTINGS",
    }.get(label, label)


def _display_stability(live, check):
    """A short RTD gap needn't restart ten minutes of display warmup."""
    ready = live["science_ready"]
    pd = ready.get("mean_60_minus_600_c", {}).get("pd")
    envelope = ready["checks"].get("THERMAL_ENVELOPE", {})
    # The PD delta requires two complete, uninterrupted windows. Use only
    # measured RTD samples, never the held TEMP cell, for the two means.
    if pd is None or envelope.get("status") != "NOMINAL":
        return check
    windows = (live.get("temperature_stats") or {}).get("windows", {})
    short, long = (windows.get(span, {}).get("rtd", {}) for span in ("60", "600"))
    if (short.get("n", 0) < 60 - RtdDisplay.GRACE_S
            or long.get("n", 0) < 600 - RtdDisplay.GRACE_S):
        return check
    rtd = short["mean_c"] - long["mean_c"]
    stable = max(abs(pd), abs(rtd)) <= ready["stability_limit_c"] + 1e-9
    return dict(check, label="STABLE" if stable else "DRIFT",
                detail=f"PD {pd:+.3f} C  RTD {rtd:+.3f} C")


def _science_lamps(lines, live, stale):
    """Place readiness beside LAP, padding short layouts before the live tail."""
    checks = live.get("science_ready", {}).get("checks", {})
    start = 3
    # RAW and grid layouts have fewer scatter rows than the QFI layout.
    lines.extend([""] * (start + len(SCIENCE_LABELS) - len(lines)))
    column = max(map(len, lines[start:start+len(SCIENCE_LABELS)])) + 5
    for i, (key, title) in enumerate(SCIENCE_LABELS.items(), start):
        check = {} if stale else checks.get(key, {})
        if key == "THERMAL_STABILITY" and check.get("label") == "WARMUP":
            check = _display_stability(live, check)
        if (not stale and key == "SCIENCE_READY" and not check
                and live.get("science_ready", {}).get("status") == "HOLD"):
            check = dict(status="HOLD", label="HOLD")
        status = check.get("status")
        label = check.get("label", "STALE" if stale else "WAITING")
        detail = check.get("detail", "")
        if key == "SCIENCE_READY" and status == "HOLD":
            detail = _science_hold_reason(live)
        tone = "many" if status == "NOMINAL" else "error" if status == "HOLD" else "warning"
        if key == "THERMAL_ENVELOPE" and status == "NOMINAL" and label == "RETAINED":
            label = "NOMINAL"
            detail = detail.partition("  AGE ")[0]
        if key == "THERMAL_STABILITY" and check:
            tone = "many"  # Live witness only, including DRIFT and WARMUP.
        lines[i] = nor14.PanelLine((None, lines[i].ljust(column)),
            ("title" if key == "SCIENCE_READY" else None, f"{title:<20}"),
            (tone, "● "+label), (None, " " * max(2, 13-len(label)) + detail))


def photons_detail_readout() -> list[str]:
    """Show selected population means/scatter above individual cadence cells."""
    gnss_line = _gnss_status_line(_get_system_snapshot())
    payloads = _get_photons_rolling_payloads()
    if not payloads:
        return ["PHOTONS: FEED UNAVAILABLE", gnss_line]
    live = payloads[-1]
    _, _, recoverable = _PHOTONS_READ_MODEL.get()
    campaign = live.get("campaign") or {}
    summary = _photons_summary(live)
    name = str(campaign.get("campaign") or "STOPPED")
    if campaign.get("final"):
        name += " [FINAL]"

    # Only the campaign name retains its operator-selected capitalization.
    witness = live["photons"]["voltage_normalization"]
    model_id = witness["model_id"]
    servo = nor12_control(live)
    residual = live.get("nor12r")
    if residual:
        normalization = residual.get("model", "NOR12R")
    elif model_id == NOR11_MODEL:
        normalization = "NOR12 (RAW)" if servo else "NOR11 (RAW)"
    elif model_id == NOR10_MODEL:
        if not witness["temperature_sequence"]:
            normalization = "NOR10 (NO THERMAL INPUT)"
        else:
            weight = witness["warm_weight_permille"]
            if weight == 0:
                normalization = "NOR10 (NOR9.1 STAND-IN)"
            elif weight == 1000:
                normalization = "NOR10 (WARM)"
            else:
                normalization = f"NOR10 (WARM {weight / 10:.1f}%)"
    else:
        normalization = photons_model_label(model_id)
    rolling_rows = _photons_rolling_rows(payloads)
    line = (f"CAMPAIGN: {name}  NORMALIZATION: {normalization}"
            f"  ELAPSED: {_seconds_to_hms(summary['seconds'])}")
    if recoverable != "NOMINAL":
        line += f"  RECOVERABLE: {str(recoverable).upper()}"
    stale = _PHOTONS_LIVE_TAP.stale()
    drive = live.get("servo")
    if drive:
        state = "ON" if drive["enabled"] else "OFF"
        if drive["status"] == "FAULT":
            state = "FAULT " + drive["reason"]
        elif drive["enabled"] and drive.get("target_q") is not None:
            state = f"Q  TARGET {drive['target_q']:.4f}  {drive['status']}"
        elif drive["enabled"]:
            state += f"  {drive['target_mv']:g} mV  {drive['status']}"
        elif drive["reason"]:
            state += " " + drive["reason"]
        line += "  SERVO: " + ("STALE" if stale else state)
    threshold = (live.get("laser_dac") or {}).get("threshold_mv")
    if threshold is not None and not stale:
        line += f"  THRESHOLD: {threshold:g} mV"
    # Same one-second HIGH1 as the mV table, independent of the active LAP model.
    high1 = _to_float(_path_get(live, "photons.pd_out.high1_mv"))
    if stale:
        line += "  HIGH1: STALE"
    elif high1 is None or not math.isfinite(high1):
        line += "  HIGH1: --- mV"
    else:
        line += f"  HIGH1: {high1:.3f} mV"
    tone, note = ("idle", "STALE") if stale else advisory(live)
    line = NormalizationLine(line, tone, note)
    raw = normalization == "RAW"
    q = normalization in Q_MODELS
    counter = "N15 SEC" if normalization == "NOR15" else "H1 SEC" if normalization == HIGH1_MODEL else "Q SEC" if q else "RAW SEC" if raw else "SEC"
    lines = [line, "", _photons_summary_header(counter),
             _photons_summary_line(summary, rolling_rows[-1]["normalized_mean"])]
    if not (raw or q):
        lines.append("")
    lines.extend(_photons_lap_scatter_lines(live))
    _science_lamps(lines, live, stale)
    temps = _PHOTONS_RTD.project(live, None if stale else _PHOTONS_LIVE_TAP.age_s())
    lines.extend(["", *photons_temperature_block(temps), "", gnss_line, ""])
    if raw or q or (drive and drive["enabled"]):
        lines.extend(alpha_panel.table(rolling_rows, PHOTONS_MEAN_WIDTH))
    else:
        gap = "    "
        adjustment = "B ADJ (ns)" if normalization == "NOR13-B" else "ADJ (ns)"
        lines.append(gap.join((
            f"{'SEC':<8} {'LAP':>{PHOTONS_MEAN_WIDTH}}", adjustment.rjust(10),
            "RAW LAP".rjust(PHOTONS_MEAN_WIDTH), "LOW5".rjust(7), "HIGH5".rjust(7),
            "MID mV".rjust(7), "HEALTH",
        )))
        for row in rolling_rows[-PHOTONS_ROLLING_ROWS:]:
            lines.append(gap.join((
                _fmt(row["second"], "d", 0).ljust(8) + " "
                + _fmt(row["normalized_mean"], f">{PHOTONS_MEAN_WIDTH},.6f", PHOTONS_MEAN_WIDTH),
                _fmt(row["adjustment_ns"], ">+10.6f", 10),
                _fmt(row["raw_mean"], f">{PHOTONS_MEAN_WIDTH},.6f", PHOTONS_MEAN_WIDTH),
                _fmt(row.get("low5"), ">7.3f", 7),
                _fmt(row.get("high5"), ">7.3f", 7),
                _fmt(row.get("midpoint"), ">7.3f", 7), row["health"],
            )))
    footer = campaign or last_lantern.get()
    if footer:
        window = footer.get("lap_bookend_window", "60_sec")
        label = _window_label(window)
        if campaign and not campaign.get("final"):
            reading = "LAST" if _PHOTONS_LIVE_TAP.stale() else "LIVE"
            end = summary["buckets"][window]
            end_alt = (live.get("gnss") or {}).get("altitude_m")
        else:
            reading = "END"
            end = footer.get("end_lap_ns")
            end_alt = footer.get("end_altitude_m")
        cells = _campaign_cells(footer.get("start_lap_ns"), end, footer.get("start_altitude_m"),
                                end_alt, _campaign_mean_lap(footer))
        start, start_alt, lap, altitude, mean, delta, delta_alt = cells
        lap_heading = label if reading == "LIVE" else f"{reading} LAP"
        if reading != "LIVE" and window in ("10_min", "60_min"):
            lap_heading += f" {label}"
        if q and not campaign and footer.get("lap_model") != normalization:
            lap_heading += " " + (footer.get("lap_model") or "LEGACY")
        show_sources = (footer.get("lap_model") in Q_MODELS and
                        (live.get("nor14_calibration") or {}).get("lookup") != GRID_POLICY)
        if show_sources:
            bookend = (residual["lap_buckets"].get(window) if campaign and not campaign.get("final")
                       else footer.get("nor14_end"))
            note = _q_bookend_note(footer, bookend)
            if note:
                delta += " " + note
        table = [("CAMP", "START LAP", "START ALT", lap_heading,
                  "DELTA LAP", f"{reading} ALT", "CAMP MEAN", "DELTA ALT"),
                 (footer["campaign"], start, start_alt, lap, delta, altitude, mean, delta_alt)]
        if show_sources:
            table[0] += ("START FIX/INTERP/CLAMP/PROV", reading + " FIX/INTERP/CLAMP/PROV", "CAMP FIX/INTERP/CLAMP/PROV")
            table[1] += _q_campaign_counts(footer, bookend)
        lines.extend(["", *_campaign_table_lines(table, 1, separator="    ")])
    return lines


def photons_campaigns_readout() -> list[str]:
    """Show each run's own bookends alongside its independent whole-campaign mean."""
    tail = _get_photons_rolling_payloads()
    live = tail[-1] if tail else {}
    live_campaign = live.get("campaign") or {}
    active_id = None if live_campaign.get("final") else live_campaign.get("campaign_id")
    # Keep the outgoing final visible across a flash cut until its master catches up.
    observations = {frame["campaign"]["campaign_id"]: frame for frame in tail
                    if (frame.get("campaign") or {}).get("final")}
    campaign_key = (active_id, tuple(observations)) if live else None
    if active_id is not None:
        observations[active_id] = live
    rows, campaign_error, _ = _PHOTONS_READ_MODEL.get(campaigns=True, campaign_key=campaign_key)
    if campaign_error:
        return ["\0LANTERN_CAMPAIGNS:ERROR", f"LANTERN CAMPAIGNS {campaign_error}"]
    if rows is None:
        return ["\0LANTERN_CAMPAIGNS:LOADING", "LANTERN CAMPAIGNS: LOADING"]
    newest_identity = str(rows[0].get("id")) if rows else "EMPTY"
    lines = [f"\0LANTERN_CAMPAIGN:{newest_identity}"]
    if not rows:
        return lines + ["", "NO LANTERN CAMPAIGNS"]
    table = [("CAMPAIGN", "SEC", "START WIN", "START LAP", "START ALT", "END LAP", "END ALT",
              "DELTA LAP", "DELTA ALT", "CAMP LAP")]
    show_model = any(r.get("lap_model") in Q_MODELS for r in rows) or any(
        frame["campaign"].get("lap_model") in Q_MODELS for frame in observations.values())
    show_sources = show_model and (live.get("nor14_calibration") or {}).get("lookup") != GRID_POLICY
    if show_model and not show_sources:
        table[0] += ("MODEL",)
    if show_sources:
        table[0] += ("MODEL", "START FIX/INTERP/CLAMP/PROV", "END FIX/INTERP/CLAMP/PROV", "CAMP FIX/INTERP/CLAMP/PROV")
    for row in rows:
        active = bool(row.get("active"))
        window = row["lap_bookend_window"]
        start = row.get("start_lap_ns")
        start_alt = row.get("start_altitude_m")
        seconds = row.get("seconds")
        mean = row["mean_lap_ns"]
        end = row.get("end_lap_ns")
        end_alt = row.get("end_altitude_m")
        model = row.get("lap_model")
        note = row.get("revision_note")
        if show_sources:
            counts = (_q_counts(row.get("start_fixed"), row.get("start_interpolated"), row.get("start_clamped"),
                                 row.get("start_provisional")),
                      _q_counts(row.get("end_fixed"), row.get("end_interpolated"), row.get("end_clamped"),
                                 row.get("end_provisional")),
                      _q_counts(row.get("fixed_seconds"), row.get("interpolated_seconds"), row.get("clamped_seconds"),
                                 row.get("provisional_seconds")))
        frame = observations.get(row["id"])
        if frame is not None:
            campaign = frame["campaign"]
            final = bool(campaign.get("final"))
            if ((active or (final and row.get("stop_pending")))
                    and campaign["campaign"] == row["campaign"]
                    and campaign["public_count"] >= (seconds or 0)):
                seconds = campaign["public_count"]
                start = campaign.get("start_lap_ns", start)
                start_alt = campaign.get("start_altitude_m", start_alt)
                window = campaign.get("lap_bookend_window", window)
                end = (campaign.get("end_lap_ns") if final
                       else _photons_producer_lap_buckets(frame)[window])
                end_alt = (frame.get("gnss") or {}).get("altitude_m")
                mean = _campaign_mean_lap(campaign)
                if campaign.get("lap_model") in Q_MODELS:
                    model = campaign["lap_model"]
                    bookend = (campaign.get("nor14_end") if final
                               else frame["nor12r"]["lap_buckets"].get(window))
                    note = _q_bookend_note(campaign, bookend)
                    counts = _q_campaign_counts(campaign, bookend)
                active = not final
        name = str(row.get("campaign") or "?")
        if row.get("interrupted_at"):
            name += " [INT]"
        elif start is None or (not active and end is None):
            name += " [WAIT]"
        start_cell, start_alt, end_cell, end_alt, camp, delta, delta_alt = _campaign_cells(
            start, end, start_alt, end_alt, mean)
        if show_sources and note:
            delta += " " + note
        table.append((_campaign_cell(name, active, 18).rstrip(), _fmt(seconds, "d", 0),
                      _window_label(window), start_cell, start_alt, end_cell, end_alt,
                      delta if window in ("60_sec", "10_min", "60_min") else "---", delta_alt, camp))
        if show_model:
            table[-1] += (model or "---", *counts) if show_sources else (model or "---",)
    for index, line in enumerate(_campaign_table_lines(table, 1, separator="  ")):
        if index > 1:
            lines.append("")
        lines.append(line)
    return lines


def _training_details():
    # Prefer the in-memory report. A RISE_ONLY campaign can have an older
    # pinned model while its background learner advances independently.
    reply = send_command(machine="PI", subsystem="PHOTONS", command="NOR14_CAL_INFO",
                         retries=1, timeout_s=5)
    if not reply["success"]:
        raise RuntimeError(reply.get("message"))
    info = reply["payload"]
    bg = info.get("background")
    if (info["mode"] == "RISE_ONLY" and bg and not bg["error"]
            and bg["session"] != info["session"]):
        reply = send_command(machine="PI", subsystem="PHOTONS", command="NOR14_CAL_INFO",
                             args=dict(profile=bg["profile"], revision=str(bg["revision"])),
                             retries=1, timeout_s=5)
        if not reply["success"]:
            raise RuntimeError(reply.get("message"))
        return dict(bg, mode="RISE_ONLY", model=reply["payload"])
    return info


_TRAINING = nor14.ReportCache(_training_details)


def nor14_readout(width=120) -> list[str]:
    return nor14.render(_PHOTONS_LIVE_TAP.latest(), _PHOTONS_LIVE_TAP.stale(), _TRAINING, width)


def normalization_readout(page, height, move, width=120) -> list[str]:
    return page.render(_PHOTONS_LIVE_TAP.latest(), _PHOTONS_LIVE_TAP.stale(), _TRAINING, height, move, width)


def system_readout(width=120) -> list[str]:
    """CLOCKS_V4 carries SYSTEM.REPORT plus the Teensy readiness leaves."""
    snapshot = _get_system_snapshot()
    age = _LIVE_CACHE.age_s(CLOCKS_TOPIC)
    notice = ""
    if not snapshot or age is None or age > 4:
        # REPORT_METRICS keeps power and sensors available during a CLOCKS
        # restart. Never carry over old readiness lamps or host statistics.
        notice = "CLOCKS STALE" if snapshot else "WAITING FOR CLOCKS"
        snapshot = _HEADER_PI.get()
    else:
        shown = _CLOCKS_RTD.project(snapshot, age)
        if shown is not snapshot:
            features = shown.get("features") or {}
            pi = features.get("PI") or {}
            system = pi.get("SYSTEM") or {}
            if system.get("RTD") == "HOLD":
                shown["features"] = dict(features, PI=dict(pi, SYSTEM=dict(system, RTD="NOMINAL")))
        snapshot = shown
    return system_panel.render(snapshot, _HEADER_TEENSY.get(), width, notice)


READOUTS = [
    ("CLOCKS", clocks_combined_readout, False),
    ("CAMPAIGNS", campaigns_readout, True),
    ("PHOTONS", photons_detail_readout, False),
    ("NOR14", nor14_readout, True),
    ("NORMALIZATION", normalization_readout, False),
    ("PHOTON CAMPAIGNS", photons_campaigns_readout, True),
    ("SYSTEM", system_readout, True),
]
