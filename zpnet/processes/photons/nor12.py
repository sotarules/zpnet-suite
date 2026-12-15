"""Opt-in midpoint feedback for RAW PHOTONS. No LAP correction or replay.

The physical comparator stays at 270 mV. Changing DRV200 amplitude moves
the pulse midpoint, not the threshold. A digital DAC readback is not VOUT.
"""
import logging
import math
import threading
import time
from collections import deque

from zpnet.processes.photons.laser_dac import CODE_SCALE, REFERENCE_V, requested_code
from zpnet.shared.photons_voltage import (
    NOR11_ACQUISITION_ID, NOR11_MODEL, NOR12_GAIN_MV_PER_V, NOR12_SECONDS, NOR12_THRESHOLD_MV,
    photons_race_health,
)

# Provisional bench policy. The slope was measured over 1.60..1.80 V;
# approach lower estimates in small, independently remeasured steps.
MIN_CODE = requested_code({"volts": 1.05})
MAX_CODE = requested_code({"volts": 1.80})
STEP_CODES = int(0.020 * CODE_SCALE / REFERENCE_V)
DEADBAND_MV = 0.25
MIN_MARGIN_MV = 30.0
MAX_AGE_S = 0.75


class Nor12Servo:
    """One owner for manual override, readback and live feedback decisions."""

    def __init__(self, dac, ready, latest, clock=time.monotonic):
        self.dac = dac
        self.ready = ready
        self.latest = latest
        self.clock = clock
        self.lock = threading.RLock()
        self.pairs = deque(maxlen=NOR12_SECONDS)
        self.enabled = False
        self.writes = 0
        self.last = {"status": "OFF", "reason": "", "sequence": None}

    def info(self):
        with self.lock:
            out = dict(self.last, enabled=self.enabled, writes=self.writes,
                       threshold_mv=NOR12_THRESHOLD_MV, deadband_mv=DEADBAND_MV,
                       min_code=MIN_CODE, max_code=MAX_CODE, max_step_codes=STEP_CODES,
                       gain_mv_per_v=NOR12_GAIN_MV_PER_V)
            if self.enabled:
                out["age_s"] = self.clock() - self.last_received
                if out["age_s"] > 2.5:
                    out.update(status="HOLD", reason="STALE")
            return out

    def start(self):
        with self.lock:
            if not self.ready():
                raise RuntimeError("NOR12 requires running PHOTONS on matching NOR11 RAW builds")
            if self.enabled:
                return self.info()
            state = self.dac.readback()
            if state["state"] != "CONFIGURED":
                raise RuntimeError("DAC not configured; check DAC_INFO and use SET_DAC")
            if not MIN_CODE <= state["commanded_code"] <= MAX_CODE:
                raise ValueError("NOR12 requires an initial DAC setting in 1.05..1.80 V")
            self.pairs.clear()
            self.previous = None
            self.writes = 0
            self.last_received = self.armed_at = self.clock()
            self.verified_at = self.armed_at
            self.settling = True  # the first cut may include pre-arm/manual races
            self.enabled = True
            self.dac.set_automatic(True)
            self.last = self._decision(None, "WARMUP", state)
            logging.info("[photons/nor12] armed on RAW at code=%d", state["commanded_code"])
            return self.info()

    def stop(self, reason="OPERATOR"):
        """Relinquish control without writing, zeroing or restoring an old code."""
        with self.lock:
            if self.enabled:
                logging.info("[photons/nor12] disarmed: %s", reason)
                self.dac.set_automatic(False)
            self.enabled = False
            self.pairs.clear()
            self.last = {"status": "OFF", "reason": reason, "sequence": None}
            return self.info()

    def _decision(self, seq, status, state, reason="", **fields):
        return {
            "schema": "PI_PHOTONS_NOR12_V1", "sequence": seq, "enabled": self.enabled,
            "status": status, "reason": reason, "samples": len(self.pairs),
            "threshold_mv": NOR12_THRESHOLD_MV, "deadband_mv": DEADBAND_MV,
            "gain_mv_per_v": NOR12_GAIN_MV_PER_V,
            "low5_mv": None, "high5_mv": None, "midpoint_mv": None,
            "error_mv": None, "target_high5_mv": None,
            "delta_v": 0.0 if state else None,
            "next_dac_v": state["commanded_dac_v"] if state else None,
            "next_code": state["commanded_code"] if state else None,
            "writes": self.writes, **fields,
        }

    def fault(self, reason, seq=None):
        with self.lock:
            self.stop(reason)
            self.last = self._decision(seq, "FAULT", None, reason)

    def _fresh(self, received):
        return (received > self.armed_at and received == self.latest()
                and 0 <= self.clock() - received <= MAX_AGE_S and self.ready())

    def step(self, row, received):
        """Only the ordered live worker calls this, after canonical validation."""
        with self.lock:
            if self.enabled:
                try:
                    self.last_received = received
                    self.last = self._step(row, received)
                except Exception:
                    # A failed actuator must not cost us the accepted science row.
                    logging.exception("[photons/nor12] feedback failed; disarming")
                    self.fault("DAC" if self.dac.snapshot()["state"] == "FAULT" else "CONTROL",
                               row["sequence"])
            if self.last["status"] == "OFF":
                return None
            return {**self.last, "sequence": row["sequence"]}

    def _step(self, row, received):
        seq = row["sequence"]
        data = row["photons"]
        stats, race = data["stats"], data["race"]
        w = data["voltage_normalization"]
        if (stats["acquisition_id"] != NOR11_ACQUISITION_ID or w["model_id"] != NOR11_MODEL
                or w["adjustment_ns"] != 0
                or not w["raw_flight_ns"] == w["published_flight_ns"] == race["flight_ns"]):
            self.fault("NOT RAW", seq)
            return self.last

        state = self.dac.snapshot()
        if (state["state"] != "CONFIGURED" or state["mode"] != "NOR12"
                or not MIN_CODE <= state["commanded_code"] <= MAX_CODE):
            self.fault("DAC", seq)
            return self.last

        def hold(reason):
            self.pairs.clear()
            return self._decision(seq, "HOLD", state, reason)

        if not self._fresh(received):
            return hold("STALE")
        receipt = row.get("laser_dac") or {}
        if any(receipt.get(k) != state[k] for k in ("state", "mode", "commanded_code", "write_count")):
            return hold("DAC CHANGED")
        if self.previous is not None:
            prior, update, reset, when = self.previous
            if (seq != prior + 1 or stats["update_count"] != update + 1
                    or stats["reset_count"] != reset or not 0.5 <= received - when <= 1.5):
                self.pairs.clear()
        self.previous = seq, stats["update_count"], stats["reset_count"], received
        if self.settling:
            self.settling = False
            return self._decision(seq, "SETTLING", state)

        health = photons_race_health({
            "n": race["flight_ns"]["n"], "missed": race["missed_this_fragment"],
            "excluded": data["science"]["excluded"]["count_this_fragment"],
            "spurious": race.get("spurious_this_fragment"),
        }, race)
        if health != "NOMINAL":
            return hold(health)
        levels = row["pd_out_statistics"]
        low, high = levels["low"], levels["high"]
        if not low or not high or not low["count"] or not high["count"]:
            return hold("NO PAIR")
        lo, hi = low["mean"], high["mean"]
        if not 0 <= lo < NOR12_THRESHOLD_MV < hi <= 3300:
            return hold("NO CROSS")
        if min(NOR12_THRESHOLD_MV - lo, hi - NOR12_THRESHOLD_MV) < MIN_MARGIN_MV:
            return hold("LOW HEADROOM")
        self.pairs.append((lo, hi))
        if len(self.pairs) < NOR12_SECONDS:
            return self._decision(seq, "WARMUP", state)

        low5 = math.fsum(p[0] for p in self.pairs) / NOR12_SECONDS
        high5 = math.fsum(p[1] for p in self.pairs) / NOR12_SECONDS
        mid = (low5 + high5) / 2
        error = NOR12_THRESHOLD_MV - mid
        target = 2 * NOR12_THRESHOLD_MV - low5
        fields = dict(low5_mv=low5, high5_mv=high5, midpoint_mv=mid,
                      error_mv=error, target_high5_mv=target)
        # Half of the predicted HIGH5 change, quantized in actual DAC codes.
        code = state["commanded_code"]
        change = round(0.5 * (target - high5) / NOR12_GAIN_MV_PER_V * CODE_SCALE / REFERENCE_V)
        step = max(-STEP_CODES, min(STEP_CODES, change))
        locked = abs(error) <= DEADBAND_MV
        goal = code if locked else min(MAX_CODE, max(MIN_CODE, code + step))

        # Verify the input register before AND after every move. Never run
        # the DAC's commissioning / zero sequence from the feedback path.
        # Poll at most once per five seconds when locked or at a rail.
        if goal != code or received - self.verified_at >= NOR12_SECONDS:
            self.dac.readback()
            self.verified_at = received
            if not self._fresh(received):
                return hold("STALE")
        if goal == code:
            status = "LOCKED" if locked else ("LIMIT LOW" if change < 0 else "LIMIT HIGH")
            return self._decision(seq, status, state, **fields)

        after = self.dac.set_code(goal)
        self.writes += 1
        decision = self._decision(seq, "TRACKING", after,
                                  delta_v=after["commanded_dac_v"] - state["commanded_dac_v"],
                                  **fields)
        self.pairs.clear()
        self.settling = True
        return decision
