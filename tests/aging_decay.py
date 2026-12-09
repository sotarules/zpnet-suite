"""
ZPNet OCXO Aging Decay Analyzer

Characterizes what happens to OCXO frequency when the servo is OFF —
the natural drift that Holdover must compensate for. Reads completed TEMPEST
campaign science from CLOCKS_V4 campaign_detail rows.

When GNSS disappears, the OCXOs are on their own.  This tool examines
campaigns whose same-second CLOCKS control state has servo_mode = OFF (or any campaign, really) and
models the PPB trajectory over time to answer:

  1. What is the shape of the drift?  Linear?  Exponential?  Phased?
  2. What is the drift rate, and is it accelerating or decelerating?
  3. How closely do the two OCXOs track each other?
  4. Can we fit a simple model that predicts PPB at time T?
  5. What prediction error accumulates from that model?

Models fitted:
  - Linear:      ppb(t) = a·t + b
  - Quadratic:   ppb(t) = a·t² + b·t + c
  - Exponential: ppb(t) = A·(1 - e^(-t/τ)) + c  (thermal settling)

The exponential model is the one most likely to match OCXO physics:
  - A fast initial drift as the crystal adjusts post-servo
  - Asymptotic settling toward a steady-state aging rate
  - The time constant τ tells you how long until the transient dies

For Holdover, the critical output is:
  - The model coefficients (so we can extrapolate during GNSS loss)
  - The residual error (so we know our uncertainty budget per second)
  - The inter-OCXO divergence (so we know when cross-checking fails)

Usage:
    python -m zpnet.tests.aging_decay <campaign_name> [--servo-ok]
    zt aging_decay Float1 --free-run-quadratic
    .zt aging_decay FreeRun1
    .zt aging_decay Shakeout10 --servo-ok

By default, warns if the servo was active (since the drift is masked).
Pass --servo-ok to analyze servo-active campaigns anyway (useful for
examining the residual drift the servo couldn't fully correct).
"""

from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime
import json
import math
import sys
from typing import Any, Dict, List, Optional, Tuple

from zpnet.shared.db import open_db
from zpnet.shared.ocxo_servo_modes import RECORDED_ACTIVE_SERVO_MODES


CAMPAIGN_TYPE = "TEMPEST"
PPS_COUNT_SQL = """
NULLIF(
    payload #>> '{campaign,public_count}',
    ''
)::bigint
"""


def _dict(value: Any) -> Dict[str, Any]:
    return value if isinstance(value, dict) else {}


def _first(*values: Any) -> Any:
    for value in values:
        if value is not None:
            return value
    return None


def _root(payload: Dict[str, Any]) -> Dict[str, Any]:
    """Return one persisted CLOCKS_V4 state detail."""
    if not isinstance(payload, dict):
        return {}
    if payload.get("schema") == "CLOCKS_V4":
        return payload
    inner = _dict(payload.get("payload"))
    return inner if inner.get("schema") == "CLOCKS_V4" else payload


def _campaign(payload: Dict[str, Any]) -> Dict[str, Any]:
    """Return the canonical TEMPEST_FRAGMENT_V1 campaign delta."""
    campaign = _dict(_root(payload).get("campaign"))
    return campaign if campaign.get("schema") == "TEMPEST_FRAGMENT_V1" else {}


def _clocks(payload: Dict[str, Any]) -> Dict[str, Any]:
    return _dict(_root(payload).get("clocks"))


def _normalized_row(payload: Dict[str, Any], db_pps: int, db_ts: str) -> Dict[str, Any]:
    root = _root(payload)
    campaign = _campaign(payload)
    clocks = _clocks(payload)
    clockfaces = _dict(campaign.get("clockfaces"))
    control = _dict(clocks.get("control"))
    root_gnss = _dict(root.get("gnss"))

    payload_pps = safe_int(campaign.get("public_count"))
    if payload_pps is None:
        raise ValueError("TEMPEST campaign row missing campaign.public_count")
    if payload_pps != db_pps:
        raise ValueError(
            f"campaign_detail campaign PPS mismatch db={db_pps} payload={payload_pps}"
        )

    return {
        "pps_count": db_pps,
        "gnss_time_utc": _first(
            root_gnss.get("gnss_time_utc"),
            clocks.get("gnss_time_utc"),
            root.get("published_at_utc"),
        ),
        "system_time_utc": _first(
            clocks.get("system_time_utc"),
            root.get("published_at_utc"),
            db_ts,
        ),
        "servo_mode": str(control.get("servo_mode") or "UNKNOWN").upper(),
        "teensy_gnss_ns": safe_int(clockfaces.get("gnss_ns")),
        "teensy_ocxo1_ns": safe_int(clockfaces.get("ocxo1_ns")),
        "teensy_ocxo2_ns": safe_int(clockfaces.get("ocxo2_ns")),
    }


# ─────────────────────────────────────────────────────────────────────
# Welford online accumulator
# ─────────────────────────────────────────────────────────────────────

class Welford:
    __slots__ = ("n", "mean", "m2", "min_val", "max_val")

    def __init__(self) -> None:
        self.n = 0
        self.mean = 0.0
        self.m2 = 0.0
        self.min_val = float("inf")
        self.max_val = float("-inf")

    def update(self, x: float) -> None:
        self.n += 1
        d1 = x - self.mean
        self.mean += d1 / self.n
        d2 = x - self.mean
        self.m2 += d1 * d2
        if x < self.min_val:
            self.min_val = x
        if x > self.max_val:
            self.max_val = x

    @property
    def stddev(self) -> float:
        return math.sqrt(self.m2 / (self.n - 1)) if self.n >= 2 else 0.0

    @property
    def stderr(self) -> float:
        return self.stddev / math.sqrt(self.n) if self.n >= 2 else 0.0


# ─────────────────────────────────────────────────────────────────────
# Database fetch
# ─────────────────────────────────────────────────────────────────────

def fetch_timebase(campaign: str) -> List[Dict[str, Any]]:
    """Fetch completed TEMPEST campaign details in campaign-public PPS order."""
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            f"""
            SELECT id, ts, {PPS_COUNT_SQL} AS pps_count, payload
            FROM campaign_detail
            WHERE campaign_type = %s
              AND campaign = %s
              AND payload #>> '{{campaign,schema}}' = 'TEMPEST_FRAGMENT_V1'
              AND {PPS_COUNT_SQL} IS NOT NULL
            ORDER BY {PPS_COUNT_SQL} ASC, id ASC
            """,
            (CAMPAIGN_TYPE, campaign),
        )
        rows = cur.fetchall()

    result: List[Dict[str, Any]] = []
    for row in rows:
        payload = row["payload"]
        if isinstance(payload, str):
            payload = json.loads(payload)
        if not isinstance(payload, dict):
            continue
        result.append(
            _normalized_row(payload, int(row["pps_count"]), str(row["ts"]))
        )
    return result


# ─────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────

def safe_float(val: Any) -> Optional[float]:
    if val is None:
        return None
    try:
        return float(val)
    except (ValueError, TypeError):
        return None


def safe_int(val: Any) -> Optional[int]:
    if val is None:
        return None
    try:
        return int(val)
    except (ValueError, TypeError):
        return None


def seconds_to_hms(s: int) -> str:
    h = s // 3600
    m = (s % 3600) // 60
    sec = s % 60
    return f"{h:02d}:{m:02d}:{sec:02d}"


def compute_ppb(ocxo_ns: int, gnss_ns: int) -> Optional[float]:
    if gnss_ns == 0:
        return None
    return ((ocxo_ns - gnss_ns) / gnss_ns) * 1e9


# ─────────────────────────────────────────────────────────────────────
# Model fitting — pure Python, no numpy dependency
# ─────────────────────────────────────────────────────────────────────

def fit_linear(ts: List[float], ys: List[float]) -> Tuple[float, float]:
    """
    Least-squares linear fit: y = a·t + b
    Returns (a, b).
    """
    n = len(ts)
    sum_t = sum(ts)
    sum_y = sum(ys)
    sum_tt = sum(t * t for t in ts)
    sum_ty = sum(t * y for t, y in zip(ts, ys))

    denom = n * sum_tt - sum_t * sum_t
    if abs(denom) < 1e-30:
        return 0.0, (sum_y / n if n > 0 else 0.0)

    a = (n * sum_ty - sum_t * sum_y) / denom
    b = (sum_y * sum_tt - sum_t * sum_ty) / denom
    return a, b


def fit_quadratic(ts: List[float], ys: List[float]) -> Tuple[float, float, float]:
    """
    Least-squares quadratic fit: y = a·t² + b·t + c
    Returns (a, b, c).

    Uses normal equations solved via Cramer's rule (3x3).
    """
    n = len(ts)
    s1 = sum(ts)
    s2 = sum(t * t for t in ts)
    s3 = sum(t * t * t for t in ts)
    s4 = sum(t * t * t * t for t in ts)
    sy = sum(ys)
    sty = sum(t * y for t, y in zip(ts, ys))
    st2y = sum(t * t * y for t, y in zip(ts, ys))

    # Normal equations:  [[s4 s3 s2] [s3 s2 s1] [s2 s1 n]] · [a b c]' = [st2y sty sy]'
    # Cramer's rule
    det_m = s4 * (s2 * n - s1 * s1) - s3 * (s3 * n - s1 * s2) + s2 * (s3 * s1 - s2 * s2)

    if abs(det_m) < 1e-30:
        a_lin, b_lin = fit_linear(ts, ys)
        return 0.0, a_lin, b_lin

    det_a = st2y * (s2 * n - s1 * s1) - s3 * (sty * n - s1 * sy) + s2 * (sty * s1 - s2 * sy)
    det_b = s4 * (sty * n - s1 * sy) - st2y * (s3 * n - s1 * s2) + s2 * (s3 * sy - sty * s2)
    det_c = s4 * (s2 * sy - sty * s1) - s3 * (s3 * sy - sty * s2) + st2y * (s3 * s1 - s2 * s2)

    return det_a / det_m, det_b / det_m, det_c / det_m


def fit_exponential(ts: List[float], ys: List[float]) -> Tuple[float, float, float, bool]:
    """
    Fit: y = A·(1 - e^(-t/τ)) + c

    This is a nonlinear model.  We use a simple iterative approach:
    grid search over τ, then solve the resulting linear system for A and c.

    Returns (A, tau, c, converged).
    """
    if len(ts) < 10:
        return 0.0, 1.0, 0.0, False

    t_max = max(ts)
    if t_max < 1.0:
        return 0.0, 1.0, 0.0, False

    best_sse = float("inf")
    best_A = 0.0
    best_tau = 1.0
    best_c = 0.0

    # Grid search over tau from 60s to t_max
    # Use logarithmic spacing for broad coverage
    tau_candidates = []
    tau_val = 60.0
    while tau_val < t_max * 2:
        tau_candidates.append(tau_val)
        tau_val *= 1.2

    for tau in tau_candidates:
        # For fixed tau, y = A·(1 - e^(-t/τ)) + c is linear in A and c
        # Let u_i = 1 - e^(-t_i/τ)
        # Then y_i = A·u_i + c
        # This is a standard linear fit in (u, y) space

        us = [1.0 - math.exp(-t / tau) for t in ts]

        n = len(us)
        su = sum(us)
        sy = sum(ys)
        suu = sum(u * u for u in us)
        suy = sum(u * y for u, y in zip(us, ys))

        denom = n * suu - su * su
        if abs(denom) < 1e-30:
            continue

        A = (n * suy - su * sy) / denom
        c = (sy * suu - su * suy) / denom

        sse = sum((y - (A * u + c)) ** 2 for u, y in zip(us, ys))

        if sse < best_sse:
            best_sse = sse
            best_A = A
            best_tau = tau
            best_c = c

    # Refine: narrow search around best tau
    lo = best_tau / 1.5
    hi = best_tau * 1.5
    for _ in range(50):
        mid1 = lo + (hi - lo) / 3
        mid2 = hi - (hi - lo) / 3

        def sse_at_tau(tau):
            us = [1.0 - math.exp(-t / tau) for t in ts]
            n = len(us)
            su = sum(us)
            sy = sum(ys)
            suu = sum(u * u for u in us)
            suy = sum(u * y for u, y in zip(us, ys))
            denom = n * suu - su * su
            if abs(denom) < 1e-30:
                return float("inf"), 0.0, 0.0
            A = (n * suy - su * sy) / denom
            c = (sy * suu - su * suy) / denom
            sse = sum((y - (A * u + c)) ** 2 for u, y in zip(us, ys))
            return sse, A, c

        sse1, A1, c1 = sse_at_tau(mid1)
        sse2, A2, c2 = sse_at_tau(mid2)

        if sse1 < sse2:
            hi = mid2
            if sse1 < best_sse:
                best_sse = sse1
                best_A = A1
                best_tau = mid1
                best_c = c1
        else:
            lo = mid1
            if sse2 < best_sse:
                best_sse = sse2
                best_A = A2
                best_tau = mid2
                best_c = c2

    return best_A, best_tau, best_c, True


def compute_residuals(ts: List[float], ys: List[float],
                      predict_fn) -> Tuple[Welford, float]:
    """
    Compute prediction residuals and max absolute error.
    Returns (welford_stats, max_abs_error).
    """
    w = Welford()
    max_abs = 0.0

    for t, y in zip(ts, ys):
        predicted = predict_fn(t)
        residual = y - predicted
        w.update(residual)
        if abs(residual) > max_abs:
            max_abs = abs(residual)

    return w, max_abs


# ─────────────────────────────────────────────────────────────────────
# Holdover error accumulation
# ─────────────────────────────────────────────────────────────────────

def compute_holdover_error(ts: List[float], ys: List[float],
                           predict_fn) -> List[Tuple[int, float, float]]:
    """
    Simulate holdover: at each second, the PPB prediction error
    accumulates into a nanosecond time error.

    PPB is parts-per-billion, so each second of holdover at X ppb
    error accumulates X nanoseconds of time error.

    Returns checkpoints: [(elapsed_s, accumulated_ns_error, ppb_error)]
    at 1min, 5min, 10min, 30min, 1hr, 2hr, 4hr, 8hr, 12hr, 24hr.
    """
    checkpoints_s = [60, 300, 600, 1800, 3600, 7200, 14400, 28800, 43200, 86400]
    results = []
    accum_ns = 0.0
    checkpoint_idx = 0

    for i, (t, y) in enumerate(zip(ts, ys)):
        predicted_ppb = predict_fn(t)
        ppb_error = y - predicted_ppb
        accum_ns += ppb_error  # 1 ppb for 1 second = 1 ns

        elapsed = int(t)
        while checkpoint_idx < len(checkpoints_s) and elapsed >= checkpoints_s[checkpoint_idx]:
            results.append((checkpoints_s[checkpoint_idx], accum_ns, ppb_error))
            checkpoint_idx += 1

    return results


# ─────────────────────────────────────────────────────────────────────
# Phased drift detection
# ─────────────────────────────────────────────────────────────────────

def detect_phases(ts: List[float], ys: List[float],
                  window: int = 300) -> List[Dict[str, Any]]:
    """
    Slide a window across the data and compute local drift rate (ppb/hour).
    Returns a list of phase descriptors where the drift rate changes
    significantly.
    """
    if len(ts) < window * 2:
        return []

    phases = []
    step = max(1, window // 2)

    prev_rate = None
    phase_start = 0

    for i in range(0, len(ts) - window, step):
        chunk_t = ts[i:i + window]
        chunk_y = ys[i:i + window]
        a, _ = fit_linear(chunk_t, chunk_y)
        rate_ppb_per_hour = a * 3600.0

        if prev_rate is not None:
            # Significant change: rate changed by more than 50% or flipped sign
            rate_changed = (
                abs(rate_ppb_per_hour - prev_rate) > max(0.5, abs(prev_rate) * 0.5)
                or (prev_rate * rate_ppb_per_hour < 0 and abs(prev_rate) > 0.1)
            )

            if rate_changed:
                phases.append({
                    "start_s": int(ts[phase_start]),
                    "end_s": int(ts[i]),
                    "rate_ppb_hr": prev_rate,
                    "duration_s": int(ts[i] - ts[phase_start]),
                })
                phase_start = i

        prev_rate = rate_ppb_per_hour

    # Final phase
    if prev_rate is not None:
        phases.append({
            "start_s": int(ts[phase_start]),
            "end_s": int(ts[-1]),
            "rate_ppb_hr": prev_rate,
            "duration_s": int(ts[-1] - ts[phase_start]),
        })

    return phases


# ─────────────────────────────────────────────────────────────────────
# Main analysis
# ─────────────────────────────────────────────────────────────────────

def free_run_rows(campaign):
    # Bound the work before expanding JSON. Each page releases its read-only
    # transaction, and the startup watermark fixes the end of an active run.
    with open_db(row_dict=True) as db:
        db.execute("SET TRANSACTION READ ONLY")
        bounds = db.execute(
            "SELECT min(id) AS first, max(id) AS last FROM campaign_detail "
            "WHERE campaign_type = %s AND campaign = %s", (CAMPAIGN_TYPE, campaign)
        ).fetchone()
    if bounds["first"] is None:
        raise SystemExit(f"No TEMPEST rows for {campaign}")
    first, last = bounds["first"], bounds["last"]
    print(f"Reading {campaign} through detail {last} (read only).", flush=True)
    for start in range(first, last + 1, 512):
        with open_db(row_dict=True) as db:
            db.execute("SET TRANSACTION READ ONLY")
            rows = db.execute(
                """
                WITH parts AS MATERIALIZED (
                    SELECT id, payload -> 'campaign' AS camp,
                           payload #> '{clocks,control}' AS ctrl,
                           payload #>> '{clocks,stats,reset_count}' AS epoch,
                           payload #>> '{clocks,gnss_time_utc}' AS utc
                    FROM campaign_detail
                    WHERE campaign_type = %s AND campaign = %s AND id BETWEEN %s AND %s
                      AND payload ->> 'schema' = 'CLOCKS_V4'
                      AND payload -> 'holistic_restore_superseded' IS DISTINCT FROM 'true'::jsonb
                )
                SELECT id, utc, epoch, (camp ->> 'public_count')::bigint AS pps,
                       (camp #>> '{status,timeline_valid}')::boolean
                           AND (camp #>> '{status,ocxo_clockface_valid}') IS DISTINCT FROM 'false'
                           AS clockfaces_present,
                       (camp #>> '{clockfaces,gnss_ns}')::bigint AS gnss,
                       (camp #>> '{clockfaces,ocxo1_ns}')::bigint AS o1,
                       (camp #>> '{clockfaces,ocxo2_ns}')::bigint AS o2,
                       ctrl ->> 'servo_mode' AS mode,
                       (ctrl ->> 'dither_operator_enabled')::boolean AS dither,
                       ctrl #>> '{ocxo1,target_code}' AS target1,
                       ctrl #>> '{ocxo2,target_code}' AS target2
                FROM parts WHERE camp ->> 'schema' = 'TEMPEST_FRAGMENT_V1' ORDER BY id
                """, (CAMPAIGN_TYPE, campaign, start, min(start + 511, last)),
            ).fetchall()
        yield from rows


def free_run_blocks(rows):
    # An observed target/epoch change starts a new experiment. Dither changes
    # the hardware code within a second, so compare its fractional target.
    segments = []
    counts = Counter()
    segment = previous = first = None
    ns = 1_000_000_000
    for row in rows:
        counts["rows"] += 1
        identity = (row["epoch"], row["target1"], row["target2"])
        eligible = (row["mode"] == "OFF" and row["dither"] is True
                    and None not in identity and row["pps"] is not None)
        if not eligible:
            counts["outside_or_unknown_controls"] += 1
            segment = first = None
            previous = row
            continue

        step = (row["pps"] - previous["pps"] if previous and previous["pps"] is not None
                else None)
        discontinuity = (
            previous is not None and step is not None and step > 0
            and row["clockfaces_present"] and previous["clockfaces_present"]
            and all(row[k] is not None and previous[k] is not None for k in ("gnss", "o1", "o2"))
            and (row["gnss"] - previous["gnss"] != step * ns
                 or row["o1"] <= previous["o1"] or row["o2"] <= previous["o2"])
        )
        if discontinuity:
            counts["clock_discontinuities"] += 1
        if (segment is None or segment["identity"] != identity or step is None
                or step <= 0 or discontinuity):
            release = (step == 1 and previous["mode"] in RECORDED_ACTIVE_SERVO_MODES
                       and previous["epoch"] == row["epoch"])
            segment = dict(anchor=row, identity=identity, blocks=[], last_pps=row["pps"],
                           gaps=0, release=release)
            segments.append(segment)
            first = None
        elif step != 1:
            # Preserve elapsed PPS time across a hole, but never measure across it.
            segment["gaps"] += 1
            first = None
        segment["last_pps"] = row["pps"]
        if not row["clockfaces_present"] or any(row[k] is None for k in ("gnss", "o1", "o2")):
            counts["unusable_endpoints"] += 1
            first = None
        else:
            if first is None:
                first = row
            elif row["pps"] - first["pps"] == 60:
                elapsed = row["gnss"] - first["gnss"]
                midpoint_h = (first["pps"] + 30 - segment["anchor"]["pps"]) / 3600
                rates = [compute_ppb(row[k] - first[k], elapsed) for k in ("o1", "o2")]
                segment["blocks"].append((midpoint_h, *rates))
                first = row
        previous = row
    return segments, counts


def free_run_fit(times, rates):
    # Center and scale before using the existing least-squares solver. Return
    # coefficients in hours from the run anchor, including the tiny correction
    # for observing a 60-second average of a quadratic, centered on its midpoint.
    center = (times[0] + times[-1]) / 2
    scale = (times[-1] - times[0]) / 2
    a, b, c = fit_quadratic([(t - center) / scale for t in times], rates)
    a, b = a / scale**2, b / scale
    return a, b - 2*a*center, c - b*center + a*(center**2 - (1/60)**2/12)


def free_run_report(campaign, release_utc=None):
    segments, counts = free_run_blocks(free_run_rows(campaign))
    print("Recorded endpoints:", dict(counts))
    if not segments:
        raise SystemExit("No servo-OFF, dither-enabled interval with recorded DAC targets.")
    run = max(segments, key=lambda s: len(s["blocks"]))
    blocks = run["blocks"]
    anchor = run["anchor"]
    print(f"Using run with most complete minutes among {len(segments)} control segments.")
    print(f"Segment begins at PPS {anchor['pps']}, detail {anchor['id']}, GNSS UTC {anchor['utc']}; "
          + ("first OFF sample following active servo." if run["release"] else
             "first observed sample in this segment; physical release time unconfirmed."))
    print(f"Through PPS {run['last_pps']}; fixed DAC targets {anchor['target1']}, "
          f"{anchor['target2']}; {len(blocks)} nonoverlapping 60-s rates from "
          f"{(run['last_pps']-anchor['pps'])/3600:.3f} h; PPS gaps {run['gaps']}.")
    if run["gaps"]:
        print("Rates exclude gaps. Continued control settings inside gaps are assumed.")
    if len(blocks) < 5:
        raise SystemExit("Need five complete minutes in one control segment for a fit and holdout.")
    offset = 0.0
    if release_utc is not None:
        if not anchor["utc"]:
            raise SystemExit("A recorded GNSS UTC anchor is required for --release-utc.")
        start = datetime.fromisoformat(anchor["utc"].replace("Z", "+00:00"))
        offset = (start - release_utc).total_seconds() / 3600
        if offset < 0 or (run["release"] and offset > 1 / 3600):
            raise SystemExit("Supplied release time disagrees with the selected segment.")
        print(f"t=0 at operator-supplied release {release_utc.isoformat()}.")
    else:
        print("t=0 at the first recorded PPS of the selected segment.")
    times = [offset + block[0] for block in blocks]
    cut = len(times) * 4 // 5
    print(f"Fit range {times[0]-1/120:.5f}..{times[-1]+1/120:.5f} h. "
          f"Holdout uses the final {len(times)-cut} minutes after training on {cut}.")
    for col, lane in enumerate(("OCXO1", "OCXO2"), 1):
        ys = [block[col] for block in blocks]
        a, b, c = free_run_fit(times, ys)
        print(f"{lane} frequency error (ppb) = {a:+.12g}*t^2 {b:+.12g}*t {c:+.12g}")
        print("  t in hours from t=0 above; coefficients use all accepted minutes.")
        aq, bq, cq = free_run_fit(times[:cut], ys[:cut])
        bl, cl = fit_linear(times[:cut], ys[:cut])
        for model, aa, bb, cc in (("quadratic", aq, bq, cq), ("linear", 0, bl, cl)):
            errors = [y - (aa*(t*t + (1/60)**2/12) + bb*t + cc)
                      for t, y in zip(times[cut:], ys[cut:])]
            print(f"  {model:<9} holdout RMS {math.sqrt(sum(e*e for e in errors)/len(errors)):.6f}"
                  f" ppb; mean observed minus predicted {sum(errors)/len(errors):+.6f} ppb")


def analyze(campaign: str, servo_ok: bool = False) -> None:
    rows = fetch_timebase(campaign)

    if not rows:
        print(f"No TEMPEST campaign_detail rows found for campaign '{campaign}'")
        return

    total = len(rows)
    first_pps = safe_int(rows[0].get("pps_count") or rows[0].get("teensy_pps_count")) or 0
    last_pps = safe_int(rows[-1].get("pps_count") or rows[-1].get("teensy_pps_count")) or 0
    campaign_seconds = last_pps - first_pps
    first_ts = rows[0].get("system_time_utc") or rows[0].get("gnss_time_utc", "?")
    last_ts = rows[-1].get("system_time_utc") or rows[-1].get("gnss_time_utc", "?")

    # Check servo state
    servo_modes = set()
    for row in rows:
        mode = row.get("servo_mode")
        if mode and mode != "OFF":
            servo_modes.add(mode)

    print("=" * 90)
    print(f"OCXO AGING DECAY ANALYSIS — Campaign: {campaign}")
    print("=" * 90)
    print()
    print(f"  Time range:     {first_ts}")
    print(f"               -> {last_ts}")
    print(f"  Records:        {total}")
    print(f"  Duration:       {seconds_to_hms(campaign_seconds)} ({campaign_seconds:,} seconds)")

    if servo_modes:
        print(f"  Servo:          {', '.join(sorted(servo_modes))}")
        if not servo_ok:
            print()
            print("  ⚠️  Servo was ACTIVE during this campaign.")
            print("     The drift curve reflects servo-corrected behavior, not natural aging.")
            print("     For true aging characterization, run with servo OFF.")
            print("     Pass --servo-ok to analyze anyway.")
            print()
    else:
        print(f"  Servo:          OFF (free-running — ideal for aging analysis)")

    # ── Extract PPB time series ──

    ppb1_series: List[Tuple[float, float]] = []
    ppb2_series: List[Tuple[float, float]] = []

    for row in rows:
        pps = safe_int(row.get("pps_count") or row.get("teensy_pps_count"))
        gnss_ns = safe_int(row.get("teensy_gnss_ns"))
        o1_ns = safe_int(row.get("teensy_ocxo1_ns"))
        o2_ns = safe_int(row.get("teensy_ocxo2_ns"))

        if pps is None or gnss_ns is None:
            continue

        t = float(pps - first_pps)

        if o1_ns:
            ppb1 = compute_ppb(o1_ns, gnss_ns)
            if ppb1 is not None:
                ppb1_series.append((t, ppb1))

        if o2_ns:
            ppb2 = compute_ppb(o2_ns, gnss_ns)
            if ppb2 is not None:
                ppb2_series.append((t, ppb2))

    for label, series in [("OCXO1", ppb1_series), ("OCXO2", ppb2_series)]:
        if len(series) < 20:
            print(f"\n  [{label}] Insufficient data ({len(series)} points)")
            continue

        ts = [t for t, _ in series]
        ys = [y for _, y in series]

        print()
        print("=" * 90)
        print(f"  [{label}] — {len(series)} samples over {seconds_to_hms(int(ts[-1]))} ")
        print("=" * 90)

        # ── Raw trajectory ──

        print()
        print(f"  RAW TRAJECTORY")
        print(f"    First PPB:     {ys[0]:+.3f}")
        print(f"    Last PPB:      {ys[-1]:+.3f}")
        print(f"    Total drift:   {ys[-1] - ys[0]:+.3f} ppb")

        w = Welford()
        for y in ys:
            w.update(y)
        print(f"    Mean PPB:      {w.mean:+.3f}")
        print(f"    Stddev:        {w.stddev:.3f}")
        print(f"    Range:         {w.min_val:+.3f} -> {w.max_val:+.3f}")

        # ── Linear model ──

        a_lin, b_lin = fit_linear(ts, ys)
        res_lin, max_lin = compute_residuals(ts, ys, lambda t: a_lin * t + b_lin)

        print()
        print(f"  LINEAR MODEL:  ppb(t) = {a_lin:+.9f}·t + {b_lin:+.6f}")
        print(f"    Drift rate:    {a_lin * 3600:+.6f} ppb/hour")
        print(f"    Residual sd:   {res_lin.stddev:.3f} ppb")
        print(f"    Max |error|:   {max_lin:.3f} ppb")

        # ── Quadratic model ──

        a_q, b_q, c_q = fit_quadratic(ts, ys)
        res_quad, max_quad = compute_residuals(ts, ys, lambda t: a_q * t * t + b_q * t + c_q)

        print()
        print(f"  QUADRATIC MODEL:  ppb(t) = {a_q:+.12f}·t² + {b_q:+.9f}·t + {c_q:+.6f}")

        # Express the curvature in human terms
        if abs(a_q) > 1e-15:
            accel_ppb_hr2 = a_q * 3600 * 3600
            print(f"    Acceleration:  {accel_ppb_hr2:+.6f} ppb/hr²")
        initial_rate = b_q * 3600
        print(f"    Initial rate:  {initial_rate:+.6f} ppb/hour")
        print(f"    Residual sd:   {res_quad.stddev:.3f} ppb")
        print(f"    Max |error|:   {max_quad:.3f} ppb")

        improvement = res_lin.stddev / res_quad.stddev if res_quad.stddev > 0 else 0
        print(f"    vs linear:     {improvement:.2f}x improvement")

        # ── Exponential model ──

        A_exp, tau_exp, c_exp, exp_ok = fit_exponential(ts, ys)

        if exp_ok:
            def exp_predict(t):
                return A_exp * (1.0 - math.exp(-t / tau_exp)) + c_exp

            res_exp, max_exp = compute_residuals(ts, ys, exp_predict)

            print()
            print(f"  EXPONENTIAL MODEL:  ppb(t) = {A_exp:+.6f}·(1 - e^(-t/{tau_exp:.1f})) + {c_exp:+.6f}")
            print(f"    Amplitude A:   {A_exp:+.6f} ppb  (total thermal excursion)")
            print(f"    Time const τ:  {tau_exp:.1f} s  ({tau_exp / 60:.1f} min, {tau_exp / 3600:.2f} hr)")
            print(f"    Offset c:      {c_exp:+.6f} ppb  (initial PPB at t=0)")
            print(f"    Asymptote:     {A_exp + c_exp:+.6f} ppb  (steady-state)")
            print(f"    Residual sd:   {res_exp.stddev:.3f} ppb")
            print(f"    Max |error|:   {max_exp:.3f} ppb")

            improvement_exp = res_lin.stddev / res_exp.stddev if res_exp.stddev > 0 else 0
            print(f"    vs linear:     {improvement_exp:.2f}x improvement")

        # ── Phase detection ──

        phases = detect_phases(ts, ys)
        if phases and len(phases) > 1:
            print()
            print(f"  DRIFT PHASES")
            print(f"    {'PHASE':>6s}  {'START':>8s}  {'END':>8s}  {'DURATION':>10s}  {'RATE':>12s}")
            print(f"    {'─' * 6}  {'─' * 8}  {'─' * 8}  {'─' * 10}  {'─' * 12}")
            for i, ph in enumerate(phases):
                print(f"    {f'P{i}':<6s}"
                      f"  {seconds_to_hms(ph['start_s']):>8s}"
                      f"  {seconds_to_hms(ph['end_s']):>8s}"
                      f"  {seconds_to_hms(ph['duration_s']):>10s}"
                      f"  {ph['rate_ppb_hr']:>+10.3f}/hr")

        # ── Best model selection ──

        models = [("Linear", res_lin.stddev, max_lin)]
        models.append(("Quadratic", res_quad.stddev, max_quad))
        if exp_ok:
            models.append(("Exponential", res_exp.stddev, max_exp))

        models.sort(key=lambda m: m[1])
        best = models[0]

        print()
        print(f"  BEST FIT: {best[0]}  (residual sd = {best[1]:.3f} ppb, max |err| = {best[2]:.3f} ppb)")

        # ── Holdover error projection ──

        # Use the best model for holdover projection
        if best[0] == "Linear":
            predict_fn = lambda t: a_lin * t + b_lin
        elif best[0] == "Quadratic":
            predict_fn = lambda t: a_q * t * t + b_q * t + c_q
        elif best[0] == "Exponential" and exp_ok:
            predict_fn = exp_predict
        else:
            predict_fn = lambda t: a_lin * t + b_lin

        holdover = compute_holdover_error(ts, ys, predict_fn)

        if holdover:
            print()
            print(f"  HOLDOVER ERROR ACCUMULATION (using {best[0]} model)")
            print(f"    {'ELAPSED':>10s}  {'ACCUM ERROR':>14s}  {'PPB ERROR':>12s}")
            print(f"    {'─' * 10}  {'─' * 14}  {'─' * 12}")

            for elapsed_s, accum_ns, ppb_err in holdover:
                if elapsed_s < 3600:
                    elapsed_str = f"{elapsed_s // 60}min"
                else:
                    elapsed_str = f"{elapsed_s / 3600:.0f}hr"

                # Format accumulated error sensibly
                abs_ns = abs(accum_ns)
                if abs_ns < 1000:
                    err_str = f"{accum_ns:+.1f} ns"
                elif abs_ns < 1000000:
                    err_str = f"{accum_ns / 1000:+.2f} µs"
                else:
                    err_str = f"{accum_ns / 1000000:+.3f} ms"

                print(f"    {elapsed_str:>10s}  {err_str:>14s}  {ppb_err:>+10.3f} ppb")

    # ── Inter-OCXO correlation ──

    if ppb1_series and ppb2_series:
        print()
        print("=" * 90)
        print("INTER-OCXO AGING CORRELATION")
        print("=" * 90)

        min_len = min(len(ppb1_series), len(ppb2_series))
        ys1 = [y for _, y in ppb1_series[:min_len]]
        ys2 = [y for _, y in ppb2_series[:min_len]]

        # Correlation of PPB trajectories
        m1 = sum(ys1) / min_len
        m2 = sum(ys2) / min_len
        cov = sum((a - m1) * (b - m2) for a, b in zip(ys1, ys2)) / (min_len - 1) if min_len >= 2 else 0
        s1 = math.sqrt(sum((a - m1)**2 for a in ys1) / (min_len - 1)) if min_len >= 2 else 0
        s2 = math.sqrt(sum((b - m2)**2 for b in ys2) / (min_len - 1)) if min_len >= 2 else 0
        corr = cov / (s1 * s2) if (s1 > 0 and s2 > 0) else 0

        print(f"\n  PPB correlation:       r = {corr:+.6f}")

        # Divergence
        diff_w = Welford()
        for a, b in zip(ys1, ys2):
            diff_w.update(a - b)

        print(f"  PPB divergence mean:   {diff_w.mean:+.3f} ppb")
        print(f"  PPB divergence sd:     {diff_w.stddev:.3f} ppb")
        print(f"  PPB divergence range:  {diff_w.min_val:+.3f} -> {diff_w.max_val:+.3f}")

        # Divergence rate
        diff_series = [(ppb1_series[i][0], ys1[i] - ys2[i]) for i in range(min_len)]
        diff_ts = [t for t, _ in diff_series]
        diff_ys = [y for _, y in diff_series]
        a_div, _ = fit_linear(diff_ts, diff_ys)

        print(f"  Divergence rate:       {a_div * 3600:+.6f} ppb/hr")

        if abs(corr) > 0.95:
            print(f"\n  → Excellent tracking — single model may suffice for both OCXOs")
        elif abs(corr) > 0.8:
            print(f"\n  → Good tracking — OCXOs share dominant drift mode")
        elif abs(corr) > 0.5:
            print(f"\n  → Moderate tracking — independent models recommended")
        else:
            print(f"\n  → Weak tracking — OCXOs aging independently")

        # Cross-check validity window
        # How long until divergence exceeds a threshold?
        if abs(a_div * 3600) > 0.001:
            for threshold_ns in [100, 1000, 10000]:
                # Each ppb of divergence per second = 1 ns/s
                # Divergence rate is ppb/s = ns/s²
                # Time to accumulate threshold: t = sqrt(2·threshold / rate) if rate > 0
                rate_ns_per_s2 = abs(a_div)  # ppb/s ≈ ns/s²
                if rate_ns_per_s2 > 0:
                    t_cross = math.sqrt(2 * threshold_ns / rate_ns_per_s2)
                    print(f"  Cross-check valid to ±{threshold_ns} ns:  ~{seconds_to_hms(int(t_cross))}")

    print()
    print("=" * 90)
    print("END OF AGING DECAY ANALYSIS")
    print("=" * 90)


# ─────────────────────────────────────────────────────────────────────
# Available campaigns listing
# ─────────────────────────────────────────────────────────────────────

def list_campaigns() -> None:
    try:
        with open_db(row_dict=True) as conn:
            cur = conn.cursor()
            cur.execute(
                f"""
                SELECT campaign, count(*) AS cnt,
                       min({PPS_COUNT_SQL}) AS pps_min,
                       max({PPS_COUNT_SQL}) AS pps_max
                FROM campaign_detail
                WHERE campaign_type = %s
                  AND campaign IS NOT NULL
                  AND payload #>> '{{campaign,schema}}' = 'TEMPEST_FRAGMENT_V1'
                  AND {PPS_COUNT_SQL} IS NOT NULL
                GROUP BY campaign
                ORDER BY max(ts) DESC
                LIMIT 15
                """,
                (CAMPAIGN_TYPE,),
            )
            rows = cur.fetchall()
        if rows:
            print("Available campaigns:")
            print(f"  {'CAMPAIGN':<24s} {'RECORDS':>8s} {'DURATION':>10s}")
            print(f"  {'─' * 24} {'─' * 8} {'─' * 10}")
            for r in rows:
                dur = (r["pps_max"] or 0) - (r["pps_min"] or 0)
                print(f"  {r['campaign']:<24s} {r['cnt']:>8d} {seconds_to_hms(dur):>10s}")
    except Exception:
        pass


def main():
    if len(sys.argv) < 2:
        print("Usage: aging_decay <campaign_name> [--servo-ok | --free-run-quadratic]")
        print()
        print("  Analyzes OCXO frequency drift over time to characterize")
        print("  natural aging behavior for Holdover prediction.")
        print()
        print("  --servo-ok    Suppress warning when servo was active")
        print()
        list_campaigns()
        sys.exit(1)

    campaign = sys.argv[1]
    if "--free-run-quadratic" in sys.argv[2:]:
        parser = argparse.ArgumentParser(description="Fit servo-OFF, dither-on OCXO frequency errors.")
        parser.add_argument("--free-run-quadratic", action="store_true")
        parser.add_argument("--release-utc", help="known physical release time, e.g. 2026-11-20T02:00:00Z")
        options = parser.parse_args(sys.argv[2:])
        release = None
        if options.release_utc:
            try:
                release = datetime.fromisoformat(options.release_utc.replace("Z", "+00:00"))
            except ValueError:
                parser.error("--release-utc requires an ISO 8601 timestamp")
            if release.utcoffset() is None:
                parser.error("--release-utc requires Z or a UTC offset")
        free_run_report(campaign, release)
        return
    servo_ok = "--servo-ok" in sys.argv
    analyze(campaign, servo_ok=servo_ok)


if __name__ == "__main__":
    main()