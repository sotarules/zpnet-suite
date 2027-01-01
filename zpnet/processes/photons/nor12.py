"""Shared Pi drive lifecycle and the original fixed NOR12 policy."""
import logging
import math
import os
import threading
import time
from collections import deque

from zpnet.processes.photons.laser_dac import CODE_SCALE, REFERENCE_V, STARTUP_DAC_V, requested_code
from zpnet.shared.photons_voltage import (
    QFI4_ACQUISITION_ID, NOR11_MODEL, NOR12_GAIN_MV_PER_V, NOR12_SECONDS, NOR12_THRESHOLD_MV,
    photons_race_health,
)

# Provisional bench policy. The slope was measured over 1.60..1.80 V;
# approach lower estimates in small, independently remeasured steps.
MIN_CODE = requested_code({"volts": 1.05})
MAX_CODE = requested_code({"volts": 1.80})
# Spread the original half-response and 20 mV budget across a transition
# plus five measurement cuts. Decide once per fresh second.
STEP_CODES = int(0.020 * CODE_SCALE / REFERENCE_V) // (1 + NOR12_SECONDS)
RESPONSE = 0.5 / (1 + NOR12_SECONDS)
DEADBAND_MV = 0.25
MAX_AGE_S = 0.75


class DriveOwner:
    """One owner for manual override, readback and live feedback decisions."""

    minimum = MIN_CODE

    def __init__(self, dac, ready, latest, clock=time.monotonic, *, hold_path):
        self.dac = dac
        self.ready = ready
        self.latest = latest
        self.clock = clock
        self.lock = threading.RLock()
        self.pairs = deque(maxlen=NOR12_SECONDS)
        self.enabled = False
        self.hold_path = hold_path
        self.writes = 0
        self.last = self._decision(None, "WAITING", None, "STARTUP")

    @property
    def _inhibited(self):
        return self.last["status"] in ("PAUSED", "FAULT")

    def restore_hold(self):
        """Read the last drive instruction before opening the command socket."""
        with self.lock:
            try:
                reason = self.hold_path.read_text().strip()
            except FileNotFoundError:
                return
            except (OSError, UnicodeError):
                logging.exception("[photons/drive] cannot read hold; remaining disarmed")
                reason = "STORAGE"
            self._restore_record(reason)

    def _restore_record(self, reason):
        if reason not in ("OPERATOR", "MANUAL", "CONTROL", "NOT RAW", "DAC", "DAC RANGE"):
            reason = "STORAGE"
        self.last = self._inhibition(reason)
        logging.warning("[photons/drive] restored %s: %s", self.last["status"], reason)

    def _save_arm(self):
        if self._inhibited or self.hold_path.exists():
            self._save_hold(None)

    def startup_dac(self):
        """Adopt retained input. Never commission a zero input through a stop."""
        with self.lock:
            state = self.dac.startup(commission=not self._inhibited, retain=self.retain,
                                     minimum=self.minimum)
            if state["state"] == "FAULT":
                self.fault("DAC")

    def _inhibition(self, reason, seq=None):
        status = "PAUSED" if reason in ("OPERATOR", "MANUAL") else "FAULT"
        return self._decision(seq, status, None, reason)

    def _save_hold(self, reason):
        # A stop replaces any saved arm request. A truncated stop is a fault.
        path = self.hold_path
        if reason:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("w") as f:
                f.write(reason + "\n")
                f.flush()
                os.fsync(f.fileno())
        else:
            path.unlink(missing_ok=True)
        fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def start(self):
        """Explicit resume after lifecycle and DAC readback checks."""
        with self.lock:
            if self.ready() and not self.enabled:
                self._arm()
            if not self.enabled:
                raise RuntimeError("Drive control requires running PHOTONS on RAW")
            return self.info()

    def _arm(self, seq=None):
        """Under the command lock. Check readiness again after the I2C read."""
        try:
            state = self.dac.readback()
        except Exception:
            self.fault("DAC")
            raise
        if not self.ready():
            return  # lifecycle changed during readback; wait for another live cut
        if state["state"] != "CONFIGURED":
            self.fault("DAC")
            raise RuntimeError("DAC not configured; check DAC_INFO and use SET_DAC")
        if not self.minimum <= state["commanded_code"] <= self.ceiling:
            self.fault("DAC RANGE")
            raise ValueError(f"Drive requires an initial DAC code in {self.minimum}..{self.ceiling}")
        target = requested_code({"volts": STARTUP_DAC_V})
        if not self.retain and state["commanded_code"] != target:
            try:
                state = self.dac.set_code(target)
            except Exception:
                self.fault("DAC")
                raise
        # Persist explicit starts only, after readback. Live adoption never rewrites state.
        if seq is None:
            try:
                self._save_arm()
            except OSError:
                self.fault("STORAGE")
                raise
        self.pairs.clear()
        self.previous = None
        self.writes = 0
        self.last_received = self.armed_at = self.clock()
        self.verified_at = self.armed_at
        self.settling = True  # the first cut may include pre-arm/manual races
        self.enabled = True
        if self.mode == "SERVO_Q":
            self.dac.set_automatic(True, target_q=self.target_q)
        else:
            self.dac.set_automatic(True, self.target_mv)
        self.last = self._decision(seq, "WARMUP", state)
        logging.info("[photons/drive] rolling on RAW code=%d", state["commanded_code"])

    def suspend(self, reason):
        """Temporary lifecycle pause; do not erase a stop or a fault."""
        with self.lock:
            if self._inhibited:
                return
            if self.enabled:
                logging.info("[photons/drive] suspended: %s", reason)
                self.dac.set_automatic(False)
            self.enabled = False
            self.pairs.clear()
            self.last = self._decision(None, "WAITING", None, reason)

    def stop(self, reason="OPERATOR", seq=None):
        """Stop before acknowledging an override; never write or restore a code."""
        with self.lock:
            self.suspend(reason)
            self.last = self._inhibition(reason, seq)
            try:
                self._save_hold(reason)
            except OSError:
                self.last = self._inhibition("STORAGE", seq)
                raise
            return self.info()

    def fault(self, reason, seq=None):
        try:
            self.stop(reason, seq)
        except OSError:
            logging.exception("[photons/drive] stopped but could not persist fault %s", reason)

    def _live(self, received):
        return (received == self.latest() and 0 <= self.clock() - received <= MAX_AGE_S
                and self.ready())

    def _fresh(self, received):
        return received > self.armed_at and self._live(received)

    def step(self, row, received):
        """Only the ordered live worker calls this, after canonical validation."""
        with self.lock:
            if not self._inhibited:
                try:
                    self.last = self._step(row, received)
                except Exception:
                    # A failed actuator must not cost us the accepted science row.
                    logging.exception("[photons/drive] feedback failed; disarming")
                    if not self._inhibited:
                        self.fault("DAC" if self.dac.snapshot()["state"] == "FAULT" else "CONTROL",
                                   row["sequence"])
            return {**self.last, "sequence": row["sequence"]}

    def _step(self, row, received):
        seq = row["sequence"]
        data = row["photons"]
        stats, race = data["stats"], data["race"]
        w = data["voltage_normalization"]
        if (stats["acquisition_id"] != QFI4_ACQUISITION_ID or w["model_id"] != NOR11_MODEL
                or w["adjustment_ns"] != 0
                or not w["raw_flight_ns"] == w["published_flight_ns"] == race["flight_ns"]):
            self.fault("NOT RAW", seq)
            return self.last

        if not self.enabled:
            # This receipt precedes adoption. Do not feed it (or old pending
            # fragments) into the window. Campaign boundaries are irrelevant.
            if self._live(received):
                self._arm(seq)
            return self.last

        self.last_received = received
        state = self.dac.snapshot()
        if (state["state"] != "CONFIGURED" or state["mode"] != self.mode
                or not self.minimum <= state["commanded_code"] <= self.ceiling):
            self.fault("DAC", seq)
            return self.last

        def hold(reason):
            self.pairs.clear()
            return self._decision(seq, "HOLD", state, reason)

        if not self._fresh(received):
            return hold("STALE")
        receipt = row.get("laser_dac") or {}
        keys = ("state", "mode", "commanded_code", "readback_input_code", "write_count",
                "servo_target_mv", "servo_target_q", "threshold_mv")
        if any(receipt.get(k) != state.get(k) for k in keys):
            return hold("DAC CHANGED")
        if self.previous is not None:
            prior, update, reset, when = self.previous
            if (seq != prior + 1 or stats["update_count"] != update + 1
                    or stats["reset_count"] != reset or not 0.5 <= received - when <= 1.5):
                self.pairs.clear()
        self.previous = seq, stats["update_count"], stats["reset_count"], received
        transition = self.settling
        self.settling = False

        health = photons_race_health({
            "n": race["flight_ns"]["n"], "missed": race["missed_this_fragment"],
            "excluded": data["science"]["excluded"]["count_this_fragment"],
            "spurious": race.get("spurious_this_fragment"),
        }, race)
        if health != "NOMINAL":
            return hold(health)
        # Readback belongs to drive supervision, not to the optical window.
        if received - self.verified_at >= NOR12_SECONDS:
            self.dac.readback()
            self.verified_at = received
            if not self._fresh(received):
                return hold("STALE")
        # The first cut after arming may include the previous DAC setting.
        if transition and not self.pairs:
            return self._decision(seq, "SETTLING", state)
        return self._control(row, state, received, transition, hold)


class Nor12Servo(DriveOwner):
    """Original diagnostic-only fixed-drive policy."""
    mode = "NOR12"
    ceiling = MAX_CODE
    retain = False
    target_mv = None

    @property
    def _step_in_window(self):
        return any(transition for _, _, transition in self.pairs)

    def info(self):
        with self.lock:
            out = dict(self.last, enabled=self.enabled, writes=self.writes,
                       threshold_mv=NOR12_THRESHOLD_MV, deadband_mv=DEADBAND_MV,
                       min_code=MIN_CODE, max_code=MAX_CODE, max_step_codes=STEP_CODES,
                       response_fraction=RESPONSE,
                       gain_mv_per_v=NOR12_GAIN_MV_PER_V)
            if self.enabled:
                out["age_s"] = self.clock() - self.last_received
                if out["age_s"] > 2.5:
                    out.update(status="HOLD", reason="STALE")
            return out

    def _decision(self, seq, status, state, reason="", **fields):
        return {
            "schema": "PI_PHOTONS_NOR12_V1", "sequence": seq, "enabled": self.enabled,
            "status": status, "reason": reason, "samples": len(self.pairs),
            "mode": "rolling", "step_in_window": self._step_in_window,
            "threshold_mv": NOR12_THRESHOLD_MV, "deadband_mv": DEADBAND_MV,
            "gain_mv_per_v": NOR12_GAIN_MV_PER_V,
            "low5_mv": None, "high5_mv": None, "midpoint_mv": None,
            "error_mv": None, "target_high5_mv": None,
            "delta_v": 0.0 if state else None,
            "next_dac_v": state["commanded_dac_v"] if state else None,
            "next_code": state["commanded_code"] if state else None,
            "writes": self.writes, **fields,
        }

    def _control(self, row, state, received, transition, hold):
        seq = row["sequence"]
        # Even a sampled falling edge or a railed ADC is useful testimony.
        # A gap breaks the paired mean, not the drive state or flight data.
        levels = row["pd_out_statistics"]
        low, high = levels["low"], levels["high"]
        if low and high and low["count"] and high["count"]:
            self.pairs.append((low["mean"], high["mean"], transition))
        else:
            self.pairs.clear()
        if len(self.pairs) < NOR12_SECONDS:
            return self._decision(seq, "FIXED", state, "RAW")

        low5 = math.fsum(p[0] for p in self.pairs) / NOR12_SECONDS
        high5 = math.fsum(p[1] for p in self.pairs) / NOR12_SECONDS
        mid = (low5 + high5) / 2
        error = NOR12_THRESHOLD_MV - mid
        target = 2 * NOR12_THRESHOLD_MV - low5
        fields = dict(low5_mv=low5, high5_mv=high5, midpoint_mv=mid,
                      error_mv=error, target_high5_mv=target)
        return self._decision(seq, "FIXED", state, "RAW", **fields)
