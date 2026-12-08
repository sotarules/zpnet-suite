"""Bounded commissioning search for minimum raw one-second LAP scatter.

All trial voltages are held fixed. The operator owns temperature and threshold.
The result is a local optimum, not a calibrated timing or accuracy claim.
"""
import copy
import math
import statistics
import threading


class SDOptimizer:
    def __init__(self, max_code, codes_per_volt):
        self._lock = threading.RLock()
        self.max_code = max_code
        self.codes_per_volt = codes_per_volt
        self.phase = "IDLE"
        self.reason = None
        self.trials = []
        self.best = None
        self.code = None
        self.samples = []
        self.step = None

    def brief(self):
        with self._lock:
            return {"phase": self.phase, "reason": self.reason,
                    "trial_code": self.code, "sample_count": len(self.samples),
                    "step_v": self.step / self.codes_per_volt if self.step else None,
                    "best": copy.deepcopy(self.best), "trial_count": len(self.trials),
                    "last_trial": copy.deepcopy(self.trials[-1]) if self.trials else None}

    def cancel(self, reason):
        with self._lock:
            if self.phase in ("SETTLING", "MEASURING"):
                self.phase, self.reason = "INTERRUPTED", reason

    def start(self, code, now):
        with self._lock:
            self.trials, self.best = [], None
            self.reason = self.signature = self.previous = self.temperature = None
            self.step = round(0.010 * self.codes_per_volt)
            self.minimum_step = round(0.0025 * self.codes_per_volt)
            radius = round(0.100 * self.codes_per_volt)
            self.lower, self.upper = max(1, code - radius), min(self.max_code, code + radius)
            self.pending = []
            self._visit(code, now)

    def _visit(self, code, now):
        self.code, self.ready_at = code, now + 7.0
        self.samples, self.attempts, self.accepted = [], 0, 0
        self.phase = "SETTLING"
        return code

    def _finish(self):
        self.phase = "COMPLETE"
        self.code = self.best["code"]
        return self.code

    def _neighbors(self):
        center = self.best["code"]
        return [c for c in (center - self.step, center + self.step)
                if self.lower <= c <= self.upper]

    def _record(self, now, rejected=False):
        score = None if rejected else statistics.stdev(self.samples) * 1000.0
        trial = {"code": self.code, "volts": self.code / self.codes_per_volt,
                 "sd_ps": score, "seconds": len(self.samples),
                 "attempts": self.attempts, "accepted": self.accepted,
                 "mean_ns": statistics.mean(self.samples) if self.samples else None,
                 "reference_temperature_c": self.temperature,
                 "status": "LOW_POPULATION" if rejected else "COMPLETE"}
        self.trials.append(trial)
        if self.best is None:
            if rejected:
                self.cancel("INITIAL_POPULATION_TOO_LOW")
                return None
            self.best = trial
            self.pending = self._neighbors()
            self.round_start = len(self.trials)
        elif not self.pending:  # Finish both sides before choosing.
            # The round's last trial has just been appended; compare both sides.
            candidates = self.trials[self.round_start:]
            eligible = [t for t in candidates if t["sd_ps"] is not None]
            winner = min(eligible, key=lambda t: t["sd_ps"], default=self.best)
            if winner["sd_ps"] < 0.95 * self.best["sd_ps"]:
                self.best = winner
            elif self.step > self.minimum_step:
                self.step = max(self.minimum_step, self.step // 2)
            else:
                return self._finish()
            self.pending = self._neighbors()
            self.round_start = len(self.trials)
        if len(self.trials) >= 15 or not self.pending:
            # If the budget expires partway through a round, include its scored trials.
            eligible = [t for t in self.trials if t["sd_ps"] is not None]
            winner = min(eligible, key=lambda t: t["sd_ps"])
            if winner["sd_ps"] < 0.95 * self.best["sd_ps"]:
                self.best = winner
            return self._finish()
        return self._visit(self.pending.pop(0), now)

    def observe(self, f, hold, now):
        """Return the next DAC code, or None; lifecycle interruption never writes."""
        with self._lock:
            if self.phase not in ("SETTLING", "MEASURING"):
                return None
            if hold:
                self.cancel(hold)
                return None
            if f is None or f["received_monotonic"] is None or not 0 <= now - f["received_monotonic"] <= 2.5:
                self.cancel("STALE_FEEDBACK")
                return None
            identity = (f["reset_count"], f["sequence"])
            if identity == self.previous:
                return None
            if self.previous is not None and identity != (self.previous[0], self.previous[1] + 1):
                self.cancel("FEEDBACK_DISCONTINUITY")
                return None
            self.previous = identity
            if self.signature is None:
                self.signature = copy.deepcopy(f["acquisition_signature"])
            if (self.signature != f["acquisition_signature"] or not f["snapshot_ok"]
                    or f["fragment_period_ns"] != 1_000_000_000
                    or not 500 <= f["fragment_elapsed_ms"] <= 1500):
                self.cancel("ACQUISITION_CHANGED_OR_INCOMPLETE")
                return None
            if f["received_monotonic"] < self.ready_at:
                return None
            witness = f["dac_witness"]
            if witness is None or witness["state"] != "CONFIGURED" or witness["commanded_code"] != self.code:
                self.cancel("DAC_WITNESS_MISMATCH")
                return None
            temp = f["temperatures_c"]["rtd"]
            if temp is None or not math.isfinite(temp):
                self.cancel("NO_RTD_TEMPERATURE")
                return None
            if self.temperature is None:
                self.temperature = temp
            if abs(temp - self.temperature) > 0.2:
                self.cancel("TEMPERATURE_DRIFT")
                return None
            self.phase = "MEASURING"
            raw = f["raw_flight_ns"]
            n, attempts = raw["n"], f["attempts"]
            self.attempts += attempts
            self.accepted += n
            if attempts < 400 or n < 400 or n < 0.95 * attempts:
                return self._record(now, rejected=True)
            self.samples.append(raw["mean"])
            if len(self.samples) == 60:
                return self._record(now)
            return None
