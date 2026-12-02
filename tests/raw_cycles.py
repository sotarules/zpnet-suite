"""ZPNet raw_cycles — conservative server-streamed four-rail audit.

The report reads TEMPEST-decorated ``campaign_detail`` rows in campaign-public
PPS order through a named PostgreSQL cursor. Each unified state payload is
decoded, audited, printed, and discarded. Memory use is therefore independent
of campaign length.

The SQL explicitly selects ``campaign_type='TEMPEST'`` and derives the campaign
PPS identity from ``payload.campaign``. That identity must agree with the
immutable identity carried inside the merged campaign view.  The query projects
only campaign testimony, ``clocks.raw_cycles``, and the receiver's compact GNSS
discipline testimony; the much larger recovery ledger remains durable in
PostgreSQL and is not transferred for this audit.

GNSS columns intentionally preserve the receiver's own distinct surfaces rather
than collapsing them into one invented "correction":

* g_drift — TPS1 receiver-clock drift estimate, ppb.
* dg      — adjacent-row change in g_drift, ppb.
* g_freq  — TPS4 VCLK frequency error, ppb.
* p_err   — TPS4 PPS timing error from the synchronization target, ns.
* dp      — adjacent-row change in p_err, ns.

The adjacent-row deltas surrender across a durable campaign gap.
The quiet NOTE value ``OK`` means this audit found no reportable anomaly; it
does not turn an UNKNOWN interrupt-delay verdict into an ON_TIME claim.

Absolute interval plausibility uses the selected nominal DWT/CPU rate, defaulting
to the current 600 MHz build. For historical 1.008 GHz campaigns, pass
``--cpu-hz 1008000000``. CLOCKS_V4 does not persist an independent nominal CPU
rate, so the report never infers it from the measurements it is auditing.
The default report gate is 128 DWT cycles at either rate. VCLOCK can also
trigger the report when its positive service offset still exceeds this gate
after allowing for one timer tick and the measured ISR entry-to-counter time.
On excursions the
report shows the lane interval minus the same-row PPS interval. Opposite large
offsets on adjacent rows include their two-second sum. These comparisons locate
changes between the measured rails; delay ownership comes from firmware.
VCLOCK service offset, when recorded, is in 10 MHz timer ticks at counter read.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass
from typing import Any, Dict, Iterator, Optional, Sequence, Tuple

from zpnet.shared.db import open_db

RAILS: Tuple[str, ...] = ("PPS", "VCLOCK", "OCXO1", "OCXO2")
RAIL_KEYS = {name: name.lower() for name in RAILS}
DEFAULT_GATE_CYCLES = 128
EXPLANATION_GATE_CYCLES = 16
DEFAULT_CPU_HZ = 600_000_000
VCLOCK_TIMER_HZ = 10_000_000
DEFAULT_BATCH_SIZE = 16
CAMPAIGN_TYPE = "TEMPEST"
PPS_COUNT_SQL = """
NULLIF(
    payload #>> '{campaign,public_count}',
    ''
)::bigint
"""


@dataclass
class Rail:
    observed: Optional[int] = None
    published_previous: Optional[int] = None
    published_residual: Optional[int] = None
    computed_previous: Optional[int] = None
    computed_residual: Optional[int] = None
    previous_difference: Optional[int] = None
    residual_difference: Optional[int] = None
    valid: Optional[bool] = None
    snapshot_ok: Optional[bool] = None
    service: Optional[Dict[str, Any]] = None
    delay_status: str = "UNKNOWN"
    delay_by: str = "UNKNOWN"
    residual_delay_valid: Optional[bool] = None
    residual_delay_cycles: Optional[int] = None
    residual_delay_by: str = "UNKNOWN"
    delay_explains_residual: Optional[bool] = None


@dataclass
class GnssWitness:
    clock_drift_ppb: float
    drift_delta_ppb: Optional[float]
    freq_error_ppb: float
    freq_error_delta_ppb: Optional[float]
    pps_timing_error_ns: float
    pps_timing_error_delta_ns: Optional[float]
    freq_mode_name: str
    phase_skip: int
    alarm: int
    status: int


@dataclass
class AuditRow:
    count: int
    previous_count: Optional[int]
    count_delta: Optional[int]
    gap: bool
    recovery_boundary: bool
    disposition: str
    timeline_valid: Optional[bool]
    gnss: Optional[GnssWitness]
    gnss_status: str
    rails: Dict[str, Rail]
    objection_reason: str
    objection_lane_mask: int


def d(v: Any) -> Dict[str, Any]:
    return v if isinstance(v, dict) else {}


def i(v: Any) -> Optional[int]:
    if v is None or isinstance(v, bool):
        return None
    try:
        return int(v)
    except (TypeError, ValueError, OverflowError):
        return None


def b(v: Any) -> Optional[bool]:
    if isinstance(v, bool):
        return v
    if isinstance(v, int):
        return bool(v)
    if isinstance(v, str):
        s = v.strip().lower()
        if s in {"1", "true", "yes", "on", "nominal", "ready"}:
            return True
        if s in {"0", "false", "no", "off", "hold", "anomaly"}:
            return False
    return None


def req_dict(v: Any, where: str) -> Dict[str, Any]:
    if not isinstance(v, dict):
        raise ValueError(f"{where} must be an object; got {v!r}")
    return v


def req_float(v: Any, where: str) -> float:
    if v is None or isinstance(v, bool):
        raise ValueError(f"{where} must be numeric; got {v!r}")
    try:
        out = float(v)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{where} must be numeric; got {v!r}") from exc
    if not math.isfinite(out):
        raise ValueError(f"{where} must be finite; got {v!r}")
    return out


def req_int(v: Any, where: str) -> int:
    if isinstance(v, bool) or not isinstance(v, (int, str)):
        raise ValueError(f"{where} must be an integer; got {v!r}")
    try:
        return int(v)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{where} must be an integer; got {v!r}") from exc


def first_int(*values: Any) -> Optional[int]:
    for value in values:
        parsed = i(value)
        if parsed is not None:
            return parsed
    return None


def root(payload: Dict[str, Any]) -> Dict[str, Any]:
    """Return one persisted CLOCKS_V4 state detail."""
    if not isinstance(payload, dict):
        return {}
    if payload.get("schema") == "CLOCKS_V4":
        return payload
    inner = d(payload.get("payload"))
    return inner if inner.get("schema") == "CLOCKS_V4" else payload


def campaign_view(payload: Dict[str, Any]) -> Dict[str, Any]:
    campaign = d(root(payload).get("campaign"))
    return campaign if campaign.get("schema") == "TEMPEST_FRAGMENT_V1" else {}


def clocks_view(payload: Dict[str, Any]) -> Dict[str, Any]:
    return d(root(payload).get("clocks"))


def gnss_view(payload: Dict[str, Any]) -> Dict[str, Any]:
    return d(root(payload).get("gnss"))


def parse_gnss_witness(
    payload: Dict[str, Any],
    previous: Optional[GnssWitness],
    *,
    adjacent: bool,
) -> Tuple[Optional[GnssWitness], str]:
    gnss = gnss_view(payload)
    if not gnss:
        return None, "MISSING"

    clock_obj = gnss.get("clock")
    discipline_obj = gnss.get("discipline")
    if clock_obj is None or discipline_obj is None:
        missing = []
        if clock_obj is None:
            missing.append("CLOCK")
        if discipline_obj is None:
            missing.append("DISCIPLINE")
        return None, "+".join(missing) + "_MISSING"

    clock = req_dict(clock_obj, "gnss.clock")
    discipline = req_dict(discipline_obj, "gnss.discipline")

    drift = req_float(clock.get("drift_ppb"), "gnss.clock.drift_ppb")
    # CLOCKS currently carries a compatibility alias.  If it is present, make
    # disagreement loud rather than silently choosing one testimony surface.
    if "clock_drift_ppb" in gnss:
        alias = req_float(gnss.get("clock_drift_ppb"), "gnss.clock_drift_ppb")
        if abs(alias - drift) > 1.0e-9:
            raise ValueError(
                "GNSS drift alias disagreement: "
                f"gnss.clock.drift_ppb={drift} gnss.clock_drift_ppb={alias}"
            )

    freq_error = req_float(
        discipline.get("freq_error_ppb"), "gnss.discipline.freq_error_ppb"
    )
    pps_error = req_float(
        discipline.get("pps_timing_error_ns"),
        "gnss.discipline.pps_timing_error_ns",
    )
    freq_mode_name = str(discipline.get("freq_mode_name") or "").upper()
    if not freq_mode_name:
        raise ValueError("gnss.discipline.freq_mode_name is missing")

    drift_delta = None
    freq_delta = None
    pps_delta = None
    if adjacent and previous is not None:
        drift_delta = drift - previous.clock_drift_ppb
        freq_delta = freq_error - previous.freq_error_ppb
        pps_delta = pps_error - previous.pps_timing_error_ns

    return GnssWitness(
        clock_drift_ppb=drift,
        drift_delta_ppb=drift_delta,
        freq_error_ppb=freq_error,
        freq_error_delta_ppb=freq_delta,
        pps_timing_error_ns=pps_error,
        pps_timing_error_delta_ns=pps_delta,
        freq_mode_name=freq_mode_name,
        phase_skip=req_int(discipline.get("phase_skip"), "gnss.discipline.phase_skip"),
        alarm=req_int(discipline.get("alarm"), "gnss.discipline.alarm"),
        status=req_int(discipline.get("status"), "gnss.discipline.status"),
    ), "OK"


def _payload_pps_count(payload: Dict[str, Any], campaign: Dict[str, Any]) -> Optional[int]:
    return i(campaign.get("public_count"))


def _assert_campaign_indexed(cur: Any, campaign: str) -> None:
    """Fail if any decorated campaign row lacks its public PPS identity.

    This is deliberately an existence probe rather than ``count(*)``.  The old
    full-campaign count made every interactive report pay for a complete JSONB
    audit before the named cursor could return its first row.  With the matching
    partial index installed, the healthy case is an empty index lookup and the
    unhealthy case stops on the first offending row.
    """
    cur.execute(
        f"""
        SELECT id
        FROM campaign_detail
        WHERE campaign_type = %s
          AND campaign = %s
          AND payload #>> '{{campaign,schema}}' = 'TEMPEST_FRAGMENT_V1'
          AND {PPS_COUNT_SQL} IS NULL
        ORDER BY id ASC
        LIMIT 1
        """,
        (CAMPAIGN_TYPE, campaign),
    )
    row = cur.fetchone()
    if row:
        raise RuntimeError(
            f"TEMPEST campaign {campaign!r} has decorated row id={int(row['id'])} "
            "without campaign.public_count"
        )


def iter_payloads(
    campaign: str,
    *,
    skip: int,
    limit: int,
    batch_size: int,
) -> Iterator[Tuple[int, int, Dict[str, Any]]]:
    """Yield ``(db_id, campaign_pps_count, payload)`` using a server-side cursor."""
    with open_db(row_dict=True) as conn:
        conn.execute("SET TRANSACTION READ ONLY")
        check = conn.cursor()
        _assert_campaign_indexed(check, campaign)
        check.close()

        sql = f"""
            SELECT
                id,
                {PPS_COUNT_SQL} AS pps_count,
                payload -> 'campaign' AS campaign_payload,
                payload #> '{{clocks,raw_cycles}}' AS raw_cycles_payload,
                payload -> 'gnss' AS gnss_payload
            FROM campaign_detail
            WHERE campaign_type = %s
              AND campaign = %s
              AND payload #>> '{{campaign,schema}}' = 'TEMPEST_FRAGMENT_V1'
              AND {PPS_COUNT_SQL} IS NOT NULL
        """
        params: list[Any] = [CAMPAIGN_TYPE, campaign]
        if skip > 0:
            sql += f" AND {PPS_COUNT_SQL} > %s"
            params.append(skip)
        sql += f" ORDER BY {PPS_COUNT_SQL} ASC, id ASC"
        if limit > 0:
            sql += " LIMIT %s"
            params.append(limit)

        cur = conn.cursor(name="raw_cycles_stream")
        cur.itersize = max(1, batch_size)
        cur.execute(sql, tuple(params))

        for row in cur:
            campaign = row["campaign_payload"]
            if isinstance(campaign, str):
                campaign = json.loads(campaign)
            if not isinstance(campaign, dict):
                raise ValueError(
                    f"campaign_detail id={row['id']} missing TEMPEST campaign payload"
                )

            raw_cycles = row["raw_cycles_payload"]
            if isinstance(raw_cycles, str):
                raw_cycles = json.loads(raw_cycles)
            if not isinstance(raw_cycles, dict):
                raise ValueError(
                    f"campaign_detail id={row['id']} missing clocks.raw_cycles payload"
                )

            gnss = row["gnss_payload"]
            if isinstance(gnss, str):
                gnss = json.loads(gnss)
            if gnss is None:
                gnss = {}
            elif not isinstance(gnss, dict):
                raise ValueError(
                    f"campaign_detail id={row['id']} gnss payload must be an object or null"
                )

            db_count = int(row["pps_count"])
            payload_count = _payload_pps_count({}, campaign)
            if payload_count != db_count:
                raise ValueError(
                    "campaign_detail relational/payload campaign PPS mismatch: "
                    f"id={row['id']} db={db_count} payload={payload_count}"
                )

            # Build only the tiny canonical view consumed by build_row().  The
            # durable CLOCKS_V4 recovery ledger remains in PostgreSQL and is not
            # transferred or decoded by this raw-cycle audit.
            payload = {
                "schema": "CLOCKS_V4",
                "campaign": campaign,
                "clocks": {"raw_cycles": raw_cycles},
                "gnss": gnss,
            }
            yield int(row["id"]), db_count, payload


def explicit_recovery_row(campaign: Dict[str, Any]) -> bool:
    recovery = d(campaign.get("recovery"))
    if not recovery:
        return False
    return bool(
        b(recovery.get("transition_active")) is True
        or b(recovery.get("degraded_active")) is True
        or b(recovery.get("science_quarantine_active")) is True
        or b(recovery.get("reattach_stalled")) is True
    )


def build_row(
    payload: Dict[str, Any],
    db_count: int,
    previous_count: Optional[int],
    previous_observed: Dict[str, Optional[int]],
    previous_gnss: Optional[GnssWitness],
) -> AuditRow:
    campaign = campaign_view(payload)
    clocks = clocks_view(payload)
    raw = d(clocks.get("raw_cycles"))
    status = d(campaign.get("status"))
    disposition = d(campaign.get("disposition"))

    delta = None if previous_count is None else db_count - previous_count
    gap = delta is not None and delta != 1
    recovery = bool(gap and delta is not None and delta > 1 and explicit_recovery_row(campaign))
    gnss, gnss_status = parse_gnss_witness(
        payload, previous_gnss, adjacent=not gap
    )

    rails: Dict[str, Rail] = {}

    for name in RAILS:
        obj = d(raw.get(RAIL_KEYS[name]))
        snapshot_ok = b(obj.get("snapshot_ok"))
        observed = i(obj.get("observed_cycles")) if snapshot_ok is not False else None
        valid = b(obj.get("valid"))
        published_previous = i(obj.get("previous_observed_cycles"))
        published_residual = i(obj.get("residual_cycles"))
        no_prediction = valid is False and published_previous == 0 and published_residual == 0
        computed_previous = None if gap else previous_observed[name]
        computed_residual = (
            observed - computed_previous
            if observed is not None and computed_previous is not None
            else None
        )
        # CLOCKS_V4 carries the compact ISR-delay verdict beside
        # each raw-cycle rail.  The normalized V4 raw-cycle rail is the sole evidence source.
        delay_status = str(obj.get("delay_status") or "UNKNOWN").upper()
        delay_by = str(obj.get("delay_by") or "UNKNOWN").upper()
        residual_delay_valid = b(obj.get("residual_delay_valid"))
        residual_delay_cycles = i(obj.get("residual_delay_cycles"))
        residual_delay_by = str(obj.get("residual_delay_by") or "UNKNOWN").upper()
        delay_explains_residual = b(obj.get("delay_explains_residual"))

        rails[name] = Rail(
            observed=observed,
            published_previous=published_previous,
            published_residual=published_residual,
            computed_previous=computed_previous,
            computed_residual=computed_residual,
            previous_difference=(
                published_previous - computed_previous
                if not no_prediction and published_previous is not None and computed_previous is not None
                else None
            ),
            residual_difference=(
                published_residual - computed_residual
                if not no_prediction and published_residual is not None and computed_residual is not None
                else None
            ),
            valid=valid,
            snapshot_ok=snapshot_ok,
            service=obj.get("service"),
            delay_status=delay_status,
            delay_by=delay_by,
            residual_delay_valid=residual_delay_valid,
            residual_delay_cycles=residual_delay_cycles,
            residual_delay_by=residual_delay_by,
            delay_explains_residual=delay_explains_residual,
        )
        previous_observed[name] = observed

    return AuditRow(
        count=db_count,
        previous_count=previous_count,
        count_delta=delta,
        gap=gap,
        recovery_boundary=recovery,
        disposition=str(disposition.get("status") or "ACCEPT").upper(),
        timeline_valid=b(status.get("timeline_valid")),
        gnss=gnss,
        gnss_status=gnss_status,
        rails=rails,
        objection_reason=str(disposition.get("reason_name") or ""),
        objection_lane_mask=i(disposition.get("lane_mask")) or 0,
    )


def plausible_cycle_bounds(cpu_hz: int) -> Tuple[int, int]:
    # Match config.h's relative interval band. At the historical 1008 MHz rate
    # this reproduces the original 900M..1100M limits exactly.
    return cpu_hz * 900 // 1008, cpu_hz * 1100 // 1008


def row_note(
    row: AuditRow,
    selected: Sequence[str],
    gate: int,
    *,
    cpu_hz: int = DEFAULT_CPU_HZ,
) -> str:
    if row.recovery_boundary:
        skipped = (row.count_delta - 1) if row.count_delta is not None else 0
        return f"RECOVER GAP ({skipped} skipped)"
    if row.gap:
        return f"NON-ADJACENT GAP delta={row.count_delta}"

    notes: list[str] = []
    if row.disposition != "ACCEPT" or row.objection_reason or row.objection_lane_mask:
        rejection = row.disposition
        if row.objection_reason:
            rejection += " " + row.objection_reason
        if row.objection_lane_mask:
            lanes = [name for bit, name in enumerate(RAILS) if row.objection_lane_mask & (1 << bit)]
            rejection += " lanes=" + (",".join(lanes) or hex(row.objection_lane_mask))
        notes.append(rejection)
    if row.timeline_valid is False:
        notes.append("TIMELINE_INVALID")
    if row.gnss is None:
        notes.append(f"GNSS_{row.gnss_status}")
    else:
        if row.gnss.freq_mode_name != "FINE_LOCK":
            notes.append(f"GNSS_MODE={row.gnss.freq_mode_name}")
        if row.gnss.phase_skip != 0:
            notes.append(f"GNSS_PHASE_SKIP={row.gnss.phase_skip}")
        if row.gnss.alarm != 0:
            notes.append(f"GNSS_ALARM=0x{row.gnss.alarm:X}")

    plausible_min, plausible_max = plausible_cycle_bounds(cpu_hz)
    for name in selected:
        rail = row.rails[name]
        if rail.observed is None:
            notes.append(f"{name}:MISSING")
        elif not plausible_min <= rail.observed <= plausible_max:
            notes.append(f"{name}:IMPLAUSIBLE")
        if rail.valid is False:
            reseeded = (
                rail.snapshot_ok is True
                and rail.published_previous == 0
                and rail.published_residual == 0
                and rail.observed is not None
                and plausible_min <= rail.observed <= plausible_max
            )
            notes.append(f"{name}:PREDICTOR_RESEED" if reseeded else f"{name}:INVALID")
        if rail.previous_difference not in (None, 0):
            notes.append(f"{name}:PREV_DIFF={rail.previous_difference:+d}")
        if rail.residual_difference not in (None, 0):
            notes.append(f"{name}:RES_DIFF={rail.residual_difference:+d}")
        residual = rail.computed_residual
        if residual is None and rail.valid:
            residual = rail.published_residual
        excursion = residual is not None and abs(residual) > gate
        if excursion:
            notes.append(f"{name}:RAW={residual:+d}")
            if rail.residual_delay_valid and rail.residual_delay_cycles:
                normalized = residual - rail.residual_delay_cycles
                notes.append(
                    f"DELAY={rail.residual_delay_cycles:+d} BY={rail.residual_delay_by} NORM={normalized:+d}"
                )
                if (
                    rail.delay_explains_residual is not False
                    and abs(normalized) <= EXPLANATION_GATE_CYCLES
                    and rail.residual_difference in (None, 0)
                ):
                    notes.append("EXPLAINED")
            pps = row.rails["PPS"]
            if name != "PPS" and pps.observed is not None and rail.observed is not None:
                offset = rail.observed - pps.observed
                notes.append(f"{name}-PPS={offset:+d}")
                if rail.computed_previous is not None and pps.computed_previous is not None:
                    prior = rail.computed_previous - pps.computed_previous
                    if abs(prior) > gate and abs(offset) > gate and prior * offset < 0:
                        notes.append(f"2s_SUM={prior + offset:+d}")
        if rail.delay_status == "DELAYED":
            notes.append(f"{name}:DELAYED_BY_{rail.delay_by}")
        elif rail.delay_status not in {"ON_TIME", "UNKNOWN"}:
            notes.append(f"{name}:{rail.delay_status}")
        elif excursion:
            notes.append(f"{name}:ENTRY={rail.delay_status}")
        service = rail.service
        if service is not None:
            # A 10 MHz counter read follows ISR entry. Allow a full tick of
            # quantization and the whole measured entry-to-read interval.
            pre_entry_over_gate = (
                (service["offset_ticks"] - 1) * cpu_hz
                > (gate + service["entry_to_counter_cycles"]) * VCLOCK_TIMER_HZ
            )
            annotated = row.objection_lane_mask & (1 << RAILS.index(name))
            if not (excursion or pre_entry_over_gate or annotated or rail.delay_status == "DELAYED" or rail.valid is False):
                continue
            notes.append(
                f"{name}:CNTR={service['counter_low16']} COMP1={service['compare_low16']} TARGET={service['target_low16']}"
                f" OFFSET={service['offset_ticks']:+d}ticks ENTRY_TO_READ={service['entry_to_counter_cycles']}cy"
                f" PREEMPTED_AFTER_ENTRY={int(service['preempted_after_entry'])}"
                f" CH2_PENDING={int(service['ch2_compare_pending'])}"
            )

    return " | ".join(notes) if notes else "OK"


def fmt(value: Optional[int], width: int, signed: bool = False) -> str:
    if value is None:
        text = "---"
    else:
        text = f"{value:+,d}" if signed else f"{value:,d}"
    return f"{text:>{width}}"


def fmt_float(value: Optional[float], width: int, decimals: int = 3) -> str:
    if value is None:
        return f"{'---':>{width}}"
    return f"{value:+{width}.{decimals}f}"


def parse(argv: Sequence[str]) -> tuple[str, int, int, Optional[str], bool, int, int, int]:
    if len(argv) < 2:
        raise SystemExit(
            "Usage: raw_cycles CAMPAIGN [limit] [clock] [--skip N] "
            "[--pathology-only] [--pathology-gate N] "
            "[--batch-size N] [--cpu-hz HZ (default: 600000000)]"
        )
    campaign = argv[1]
    limit = 0
    skip = 0
    clock: Optional[str] = None
    pathology_only = False
    gate = DEFAULT_GATE_CYCLES
    batch_size = DEFAULT_BATCH_SIZE
    cpu_hz = DEFAULT_CPU_HZ
    positional: list[str] = []

    idx = 2
    while idx < len(argv):
        arg = argv[idx]
        if arg == "--pathology-only":
            pathology_only = True
            idx += 1
        elif arg in {"--skip", "--pathology-gate", "--clock", "--limit",
                     "--batch-size", "--cpu-hz"}:
            if idx + 1 >= len(argv):
                raise SystemExit(f"{arg} requires a value")
            value = argv[idx + 1]
            idx += 2
            if arg == "--skip":
                skip = int(value)
            elif arg == "--pathology-gate":
                gate = int(value)
            elif arg == "--clock":
                clock = value.upper()
            elif arg == "--limit":
                limit = int(value)
            elif arg == "--batch-size":
                batch_size = int(value)
            elif arg == "--cpu-hz":
                cpu_hz = int(value)
        elif "=" in arg and arg.startswith("--"):
            key, value = arg.split("=", 1)
            if key == "--skip":
                skip = int(value)
            elif key == "--pathology-gate":
                gate = int(value)
            elif key == "--clock":
                clock = value.upper()
            elif key == "--limit":
                limit = int(value)
            elif key == "--batch-size":
                batch_size = int(value)
            elif key == "--cpu-hz":
                cpu_hz = int(value)
            else:
                raise SystemExit(f"Unknown option: {key}")
            idx += 1
        elif arg in {"--align-ocxo", "--delay-pps-vclock", "--slip"}:
            idx += 1
        else:
            positional.append(arg)
            idx += 1

    for arg in positional:
        if arg.upper() in RAILS:
            clock = arg.upper()
        else:
            limit = int(arg)

    if min(skip, limit) < 0 or batch_size <= 0:
        raise SystemExit("skip/limit must be nonnegative; batch-size must be positive")
    if clock is not None and clock not in RAILS:
        raise SystemExit("clock must be PPS, VCLOCK, OCXO1, or OCXO2")
    if cpu_hz <= 0:
        raise SystemExit("cpu-hz must be positive")
    return campaign, limit, skip, clock, pathology_only, gate, batch_size, cpu_hz


def main(argv: Sequence[str]) -> None:
    campaign, limit, skip, clock, pathology_only, gate, batch_size, cpu_hz = parse(argv)
    selected = (clock,) if clock else RAILS
    plausible_min, plausible_max = plausible_cycle_bounds(cpu_hz)

    print(
        f"Campaign: {campaign}  view={clock or 'ALL'}  "
        f"server_batch={batch_size}  gate={gate}cy  cpu_hz={cpu_hz:,}  "
        f"plausible_cycles={plausible_min:,}..{plausible_max:,}"
    )
    header = [
        f"{'pps':>7}",
        f"{'g_drift':>9}",
        f"{'dg':>8}",
        f"{'g_freq':>8}",
        f"{'p_err':>7}",
        f"{'dp':>7}",
    ]
    for name in selected:
        prefix = {"PPS": "p", "VCLOCK": "v", "OCXO1": "o1", "OCXO2": "o2"}[name]
        header += [f"{prefix + '_cyc':>13}", f"{prefix + '_raw':>9}"]
    header.append("NOTE")
    print("  ".join(header))
    print("  ".join("─" * len(field) for field in header))

    previous_count: Optional[int] = None
    previous_observed: Dict[str, Optional[int]] = {name: None for name in RAILS}
    previous_gnss: Optional[GnssWitness] = None
    processed = 0
    displayed = 0

    for _db_id, db_count, payload in iter_payloads(
        campaign,
        skip=skip,
        limit=limit,
        batch_size=batch_size,
    ):
        row = build_row(
            payload,
            db_count,
            previous_count,
            previous_observed,
            previous_gnss,
        )
        previous_count = db_count
        previous_gnss = row.gnss
        processed += 1

        note = row_note(row, selected, gate, cpu_hz=cpu_hz)
        pathological = note != "OK"
        if pathology_only and not pathological:
            continue

        gnss = row.gnss
        fields = [
            fmt(row.count, 7),
            fmt_float(None if gnss is None else gnss.clock_drift_ppb, 9),
            fmt_float(None if gnss is None else gnss.drift_delta_ppb, 8),
            fmt_float(None if gnss is None else gnss.freq_error_ppb, 8),
            fmt_float(None if gnss is None else gnss.pps_timing_error_ns, 7, 1),
            fmt_float(None if gnss is None else gnss.pps_timing_error_delta_ns, 7, 1),
        ]
        for name in selected:
            rail = row.rails[name]
            fields += [
                fmt(rail.observed, 13),
                fmt(None if row.gap or rail.valid is False else rail.published_residual, 9, signed=True),
            ]
        fields.append(note)
        print("  ".join(fields))
        displayed += 1

    print(f"\nProcessed {processed:,} rows; displayed {displayed:,}.")


if __name__ == "__main__":
    main(sys.argv)
