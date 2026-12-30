"""HIGH1 and Q drive control. One decision per admitted live second, before Pi LAP selection."""
from collections import deque
import math
import os

from zpnet.processes.photons.laser_dac import CODE_SCALE, MAX_CODE, REFERENCE_V
from zpnet.processes.photons.nor12 import (
    DriveOwner, NOR12_SECONDS, MIN_CODE, STEP_CODES, RESPONSE,
)
from zpnet.shared.photons_voltage import NOR12_GAIN_MV_PER_V, SERVO_THRESHOLD_MV, fragment_high1

Q_MIN_CODE = 46531
Q_GAIN = 98.1  # Peninsula sweep, HIGH1 mV per DAC volt
Q_WINDOW, Q_INTERVAL, Q_STEP = 30, 5, 80
Q_BAND, Q_RESPONSE = .0025, .20
DEFAULT_Q = .640
DEFAULT_TARGET_MV = 410.0
BAND_MV = 0.5
GAIN = NOR12_GAIN_MV_PER_V  # Provisional bench slope, mV of HIGH1 per volt of DAC.


def _millivolts(value):
    if isinstance(value, bool):
        raise ValueError("Expected a voltage in mV")
    return float(value)


def _load(path, default):
    try:
        return _millivolts(path.read_text())
    except FileNotFoundError:
        return default


def _save(path, mv):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with tmp.open("w") as handle:
        handle.write(f"{mv}\n")
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


class High1Servo(DriveOwner):
    target_q = None
    mode = "SERVO"
    ceiling = MAX_CODE
    retain = True
    target_mv = DEFAULT_TARGET_MV
    threshold_mv = SERVO_THRESHOLD_MV

    @property
    def target_path(self):
        return self.hold_path.with_name("photons-servo-target-mv")

    @property
    def threshold_path(self):
        return self.hold_path.with_name("photons-comparator-mv")

    def restore_hold(self):
        # A stop, manual override or fault from the previous release still wins.
        with self.lock:
            self.threshold_mv = None
            try:
                threshold = _load(self.threshold_path, SERVO_THRESHOLD_MV)
                if not 0 < threshold < 3300:
                    raise ValueError("Invalid saved comparator")
                self.threshold_mv = threshold
                target = _load(self.target_path, DEFAULT_TARGET_MV)
                if not threshold < target < 3300:
                    raise ValueError("Invalid saved HIGH1 target")
            except (OSError, ValueError):
                # A damaged target must not relabel manual observations.
                self.dac.set_threshold(self.threshold_mv)
                self.fault("STORAGE")
                return
            self.target_mv = target
            self.dac.set_threshold(threshold)
            self.last = self._decision(None, "WAITING", None, "STARTUP")
            super().restore_hold()

    @staticmethod
    def _q_target(value):
        q = float(value)
        if not 0 < q < 1:
            raise ValueError("target_q must be a fraction between zero and one")
        return q

    def start(self, mode="HIGH1", target_q=None):
        with self.lock:
            if mode not in ("HIGH1", "Q") or (mode != "Q" and target_q is not None):
                raise ValueError("Use mode=Q target_q=0.640 or HIGH1 without target_q")
            if self.enabled:
                if ((mode == "Q") != (self.target_q is not None)
                        or target_q is not None and self._q_target(target_q) != self.target_q):
                    raise ValueError("Stop before changing modes, use SERVO_TARGET to retarget")
                return self.info()
            if not self.ready():
                raise RuntimeError("Drive control requires running PHOTONS on RAW")
            if mode == "Q" and self.threshold_mv != 375:
                raise ValueError("SERVO-Q V1 requires 375 mV")
            q = self._q_target(DEFAULT_Q if target_q is None else target_q) if mode == "Q" else None
            self._check_settings()
            self.target_q = q
            self.mode = "SERVO_Q" if q is not None else "SERVO"
            self.minimum = Q_MIN_CODE if q is not None else MIN_CODE
            # Experimental Q requires explicit rearming after process restart.
            self.explicit_restart = q is not None
            self.pairs = deque(maxlen=Q_WINDOW if q is not None else NOR12_SECONDS)
            return super().start()

    def retarget_q(self, value):
        with self.lock:
            if not self.enabled or self.target_q is None:
                raise ValueError("Start SERVO-Q first")
            self.target_q = self._q_target(value)
            self.dac.set_automatic(True, target_q=self.target_q)
            self.settling = True
            return self._changed("TARGET")

    def _check_settings(self):
        # Explicit START can clear a persisted fault. Require the operator to
        # repair an unreadable setting before allowing that transition.
        with self.lock:
            if (self.threshold_mv is None or not self.threshold_mv < self.target_mv
                    or _load(self.threshold_path, SERVO_THRESHOLD_MV) != self.threshold_mv
                    or _load(self.target_path, DEFAULT_TARGET_MV) != self.target_mv):
                raise ValueError("Check saved comparator and HIGH1 target before SERVO_START")

    def set_threshold(self, value):
        """Record a manual comparator adjustment. Preserve drive ownership."""
        mv = _millivolts(value)
        with self.lock:
            if self.target_q is not None and not self._inhibited and mv != 375:
                raise ValueError("Stop SERVO-Q before changing comparator")
            if not 0 < mv < self.target_mv:
                raise ValueError(f"threshold_mv must be positive and below target {self.target_mv:g} mV")
            _save(self.threshold_path, mv)
            self.threshold_mv = mv
            self.dac.set_threshold(mv)
            if self.enabled:
                self.settling = True  # First cut may straddle a physical adjustment.
            return self._changed("COMPARATOR")

    def retarget(self, value):
        """Retarget atomically without arming, touching hardware or changing a LAP."""
        mv = _millivolts(value)
        with self.lock:
            if self.enabled and self.target_q is not None:
                raise ValueError("Use target_q for SERVO-Q")
            if self.threshold_mv is None:
                raise ValueError("Use SET_COMPARATOR first")
            if not self.threshold_mv < mv < 3300:
                raise ValueError(f"target_mv must be above {self.threshold_mv:g} and below 3300 mV")
            _save(self.target_path, mv)
            self.target_mv = mv
            if self.enabled:
                self.dac.set_automatic(True, mv)
            return self._changed("TARGET")

    def _changed(self, reason):
        if self.enabled:
            self.pairs.clear()
            self.armed_at = self.clock()
            self.last = self._decision(None, "WARMUP", self.dac.snapshot(), reason)
        else:
            self.last = self._decision(None, self.last["status"], None, self.last["reason"])
        return self.info()

    def info(self):
        with self.lock:
            out = dict(self.last, min_code=MIN_CODE, max_code=MAX_CODE,
                       max_step_codes=STEP_CODES, deadband_mv=BAND_MV,
                       window_s=self.pairs.maxlen, gain_mv_per_v=GAIN, response_fraction=RESPONSE)
            if self.target_q is not None:
                out.update(min_code=Q_MIN_CODE, max_step_codes=Q_STEP, deadband_mv=None,
                           deadband_q=Q_BAND, interval_s=Q_INTERVAL, gain_mv_per_v=Q_GAIN,
                           response_fraction=Q_RESPONSE)
            if self.enabled:
                out["age_s"] = self.clock() - self.last_received
                if out["age_s"] > 2.5:
                    out.update(status="HOLD", action="HOLD", reason="STALE",
                               step_codes=0, delta_v=0., high1_mv=None, low1_mv=None,
                               error_mv=None, mean_mv=None, control_error_mv=None)
                    if self.target_q is not None:
                        out.update(q1=None, mean_q=None, error_q=None, control_error_q=None)
            return out

    def _decision(self, seq, status, state, reason="", *, action=None, mean=None, step=0):
        volts = state["commanded_dac_v"] if state else None
        out = dict(schema="PI_PHOTONS_SERVO_V1", sequence=seq, enabled=self.enabled,
                    target_mv=self.target_mv, threshold_mv=self.threshold_mv,
                    high1_mv=None, low1_mv=None, error_mv=None, mean_mv=mean,
                    control_error_mv=None if mean is None else self.target_mv - mean,
                    status=status, reason=reason,
                    action=action or ("OFF" if status == "PAUSED" else "HOLD"),
                    samples=len(self.pairs), step_codes=step, writes=self.writes,
                    delta_v=step * REFERENCE_V / CODE_SCALE, dac_v=volts,
                    next_code=state["commanded_code"] if state else None, next_dac_v=volts)

        if self.target_q is not None:
            avg = math.fsum(x[0] for x in self.pairs) / len(self.pairs) if self.pairs else None
            out.update(target_mv=None, target_q=self.target_q, q1=None, mean_q=avg,
                       error_q=None, control_error_q=None if avg is None else self.target_q - avg)
        return out

    def step(self, row, received):
        with self.lock:
            decision = super().step(row, received)
            # Even inhibited seconds report their own observations. The DAC snapshot
            # at ingress always precedes the verified result of this decision.
            pd = row["photons"].get("pd_out") or {}
            h = pd.get("high1_mv")
            if not isinstance(h, (int, float)) or not math.isfinite(h):
                h = None
            receipt = row.get("laser_dac") or {}
            decision.update(high1_mv=h, low1_mv=pd.get("low1_mv"),
                            error_mv=self.target_mv - h if h is not None else None,
                            dac_v=receipt.get("commanded_dac_v"))
            if self.target_q is not None:
                low = pd.get("low1_mv")
                threshold = receipt.get("threshold_mv")
                q = ((threshold - low) / (h - low)
                     if isinstance(low, (int, float)) and None not in (threshold, h)
                     and 0 < low < threshold < h else None)
                decision.update(q1=q, error_mv=None, error_q=None if q is None else self.target_q - q)
            self.last = decision
            # An older queued receipt must keep its original comparator setting.
            return dict(decision, threshold_mv=receipt.get("threshold_mv", self.threshold_mv))

    def _control(self, row, state, received, transition, hold):
        # This is the capture preview made from the original edge counts,
        # prior to normalization. Neither wF nor any LAP enters the loop.
        edge = row.get("nor14_alpha") or {}
        if edge.get("status") != "OK" or not edge["n"] or edge["n"] != edge["input"]:
            return hold("PAIRS")
        pd = row["photons"].get("pd_out") or {}
        low, high = (row["pd_out_statistics"][k] for k in ("low", "high"))
        if (pd.get("busy_edges") or not low or not high or not low["count"] or not high["count"]
                or pd.get("high1_mv") is None or pd.get("low1_mv") is None):
            return hold("ADC")
        try:
            measured = fragment_high1(row["photons"]["voltage_normalization"], pd)
        except (KeyError, TypeError, ValueError, OverflowError):
            return hold("ADC")
        if not 0 < low["mean"] < self.threshold_mv < measured < 3300:
            return hold("THRESHOLD")

        if self.target_q is not None:
            return self._control_q(row, measured, state, received, hold)

        # A rolling mean deliberately includes the small preceding corrections.
        # No integral term, queued commands or accumulated error at either rail.
        seq = row["sequence"]
        self.pairs.append(measured)
        mean = math.fsum(self.pairs) / len(self.pairs)
        if len(self.pairs) < self.pairs.maxlen:
            return self._decision(seq, "WARMUP", state, "WARMUP", mean=mean)
        error = self.target_mv - mean
        if abs(error) <= BAND_MV:
            return self._decision(seq, "LOCKED", state, action="BAND", mean=mean)
        step = round(error * RESPONSE * CODE_SCALE / (GAIN * REFERENCE_V))
        return self._move(seq, state, received, hold, step, STEP_CODES, mean)

    def _control_q(self, row, high, state, received, hold):
        low = row["photons"]["pd_out"]["low1_mv"]
        if not isinstance(low, (int, float)) or not 0 < low < self.threshold_mv < high:
            return hold("THRESHOLD")
        seq = row["sequence"]
        span = high - low
        self.pairs.append(((self.threshold_mv - low) / span, span))
        if len(self.pairs) == 1:
            self.next_decision = seq + Q_WINDOW - 1
        if len(self.pairs) < Q_WINDOW:
            return self._decision(seq, "WARMUP", state, "WARMUP")
        error = math.fsum(x[0] for x in self.pairs) / Q_WINDOW - self.target_q
        due = seq >= self.next_decision
        if due:
            self.next_decision = seq + Q_INTERVAL
        if abs(error) <= Q_BAND:
            return self._decision(seq, "LOCKED", state, action="BAND")
        code = state["commanded_code"]
        if (error > 0 and code == MAX_CODE) or (error < 0 and code == Q_MIN_CODE):
            limit = "LIMIT HIGH" if error > 0 else "LIMIT LOW"
            return self._decision(seq, limit, state, action=limit)
        if not due:
            return self._decision(seq, "TRACKING", state, action="WAIT")
        # At fixed LOW, required span = span * q / target. Positive
        # excess q calls for MORE drive. Never feed LAP back into drive.
        mean_span = math.fsum(x[1] for x in self.pairs) / Q_WINDOW
        correction_mv = mean_span * error / self.target_q
        step = round(correction_mv * Q_RESPONSE * CODE_SCALE / (Q_GAIN * REFERENCE_V))
        return self._move(seq, state, received, hold, step, Q_STEP, None)

    def _move(self, seq, state, received, hold, step, limit_codes, mean):
        code = state["commanded_code"]
        new = max(self.minimum, min(MAX_CODE, code + max(-limit_codes, min(limit_codes, step))))
        if new == code:
            limit = "LIMIT HIGH" if step > 0 else "LIMIT LOW"
            return self._decision(seq, limit, state, action=limit, mean=mean)
        if not self._fresh(received):
            return hold("STALE")
        verified = self.dac.set_code(new)
        self.writes += 1
        self.verified_at = received
        return self._decision(seq, "TRACKING", verified, mean=mean, step=new - code,
                              action="UP" if new > code else "DOWN")
