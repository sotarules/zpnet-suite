"""Read-only paired-edge LAP preview. No sensor, campaign or controller state."""
import math

from zpnet.shared.photons_voltage import QFI4_ACQUISITION_ID, RAW500_ACQUISITION_ID


DEFAULT_FALL_WEIGHT = 0.5
SCHEMA = "PI_PHOTONS_NOR14_ALPHA_V1"
POPULATION = "POST_SEED_PRE_CORE"
BRACKET_SCHEMA = "NOR14_GPIO_BRACKET_V1"
LOSSES = ("low_first", "timeout", "wide", "tx_outlier")
QFI_SCHEMA = "NOR14_GPIO_FALL_IRQ_V1"
QFI_PULSE_NS = 4000
QFI_LOSSES = ("missing_fall", "delayed_fall", "width_outlier", "tx_outlier")
MIN_PAIR_PCT = 99

# A recorded bracket can still be previewed or replayed. Select the wire
# contract by acquisition identity, never by the presence of a counter.
PROTOCOLS = {
    RAW500_ACQUISITION_ID: (BRACKET_SCHEMA, 500, LOSSES),
    QFI4_ACQUISITION_ID: (QFI_SCHEMA, QFI_PULSE_NS, QFI_LOSSES),
}


def meets_pair_yield(edge, minimum_pct=MIN_PAIR_PCT):
    """Check one second's selected pair counts without rounding or replacing lost pairs."""
    if edge.get("status") != "OK":
        return False
    n, inputs = edge["n"], edge["input"]
    return 0 < n <= inputs and 100 * n >= minimum_pct * inputs


def weight(value):
    if isinstance(value, bool):
        raise ValueError("fall_weight must be numeric")
    try:
        w = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("fall_weight must be numeric") from exc
    if not math.isfinite(w) or not 0 <= w <= 1:
        raise ValueError("fall_weight must be in [0, 1]")
    return w


def preview(instrument, fall_weight=DEFAULT_FALL_WEIGHT):
    """Use the two sums over exactly the same pairs. Keep RAW independent.

    r is in cycles and f2 is in half cycles. Firmware has already referenced
    each edge to its own MOD write. Neither TX nor an ADC delay is subtracted.
    QFI4 stores twice the integer falling interrupt interval in f2.
    """
    fall_weight = weight(fall_weight)
    result = dict(schema=SCHEMA, population=POPULATION, fall_weight=fall_weight,
                  n=None, input=None, rise_ns=None, fall_ns=None, mid_ns=None, lap_ns=None)
    edge = instrument.get("nor14")
    if edge is None:
        return dict(result, status="OFF")
    protocol = PROTOCOLS.get((instrument.get("stats") or {}).get("acquisition_id"))
    if (not protocol or not isinstance(edge, dict) or edge.get("schema") != protocol[0]
            or edge.get("population") != POPULATION):
        return dict(result, status="UNSUPPORTED")
    schema, pulse_ns, loss_keys = protocol
    try:
        race, core = instrument["race"], instrument["core"]
        if edge["changes"] or race["pulse_changes_this_fragment"]:
            return dict(result, status="TRANSITION")
        if edge["enabled"] == 0:
            return dict(result, status="OFF")
        if (edge["enabled"] != 1 or race["pulse_ns"] != pulse_ns
                or instrument["fragment_period_ns"] != 1_000_000_000
                or instrument["snapshot_ok"] is not True):
            return dict(result, status="UNSUPPORTED")

        n, inputs, cps = edge["n"], edge["input"], edge["cps"]
        r, f2 = edge["r"], edge["f2"]
        losses = [edge[k] for k in loss_keys]
        # The first seed may be unpaired. Never dilute the mean with it.
        if (any(type(v) is not int or v < 0 for v in (n, inputs, cps, r, f2, *losses))
                or inputs != core["input_count"] or cps != core["dwt_cycles_per_second"]
                or n + sum(losses) > inputs or (schema == QFI_SCHEMA and f2 % 2)):
            return dict(result, status="INCONSISTENT")
        result.update(n=n, input=inputs)
        if not n:
            return dict(result, status="NO_PAIRS")
        if not (cps and r and f2):
            return dict(result, status="INCONSISTENT")

        k = 1e9 / cps
        rise, fall = k * r / n, k * f2 / (2 * n)
        # Preserve quarter-cycle resolution and match photons_nor14.moments.
        mid = k * (2 * r + f2) / (4 * n)
        lap = mid if fall_weight == 0.5 else (1 - fall_weight) * rise + fall_weight * fall
        return dict(result, status="OK", rise_ns=rise, fall_ns=fall, mid_ns=mid, lap_ns=lap)
    except (KeyError, TypeError, OverflowError):
        # An incomplete optional diagnostic must leave the science row intact.
        return dict(result, status="INCONSISTENT")
