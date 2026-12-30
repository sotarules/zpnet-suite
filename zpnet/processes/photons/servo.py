"""HIGH1 drive control. One decision per admitted live second, before Pi LAP selection."""
import math
import os

from zpnet.processes.photons.laser_dac import CODE_SCALE, MAX_CODE, REFERENCE_V
from zpnet.processes.photons.nor12 import (
    DriveOwner, MIN_CODE, STEP_CODES, RESPONSE,
)
from zpnet.shared.photons_voltage import NOR12_GAIN_MV_PER_V, SERVO_THRESHOLD_MV, fragment_high1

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

    def start(self):
        # Explicit START can clear a persisted fault. Require the operator to
        # repair an unreadable setting before allowing that transition.
        with self.lock:
            if (self.threshold_mv is None or not self.threshold_mv < self.target_mv
                    or _load(self.threshold_path, SERVO_THRESHOLD_MV) != self.threshold_mv
                    or _load(self.target_path, DEFAULT_TARGET_MV) != self.target_mv):
                raise ValueError("Check saved comparator and HIGH1 target before SERVO_START")
            return super().start()

    def set_threshold(self, value):
        """Record a manual comparator adjustment. Preserve drive ownership."""
        mv = _millivolts(value)
        with self.lock:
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
            if self.enabled:
                out["age_s"] = self.clock() - self.last_received
                if out["age_s"] > 2.5:
                    out.update(status="HOLD", action="HOLD", reason="STALE",
                               step_codes=0, delta_v=0., high1_mv=None, low1_mv=None,
                               error_mv=None, mean_mv=None, control_error_mv=None)
            return out

    def _decision(self, seq, status, state, reason="", *, action=None, mean=None, step=0):
        volts = state["commanded_dac_v"] if state else None
        return dict(schema="PI_PHOTONS_SERVO_V1", sequence=seq, enabled=self.enabled,
                    target_mv=self.target_mv, threshold_mv=self.threshold_mv,
                    high1_mv=None, low1_mv=None, error_mv=None, mean_mv=mean,
                    control_error_mv=None if mean is None else self.target_mv - mean,
                    status=status, reason=reason,
                    action=action or ("OFF" if status == "PAUSED" else "HOLD"),
                    samples=len(self.pairs), step_codes=step, writes=self.writes,
                    delta_v=step * REFERENCE_V / CODE_SCALE, dac_v=volts,
                    next_code=state["commanded_code"] if state else None, next_dac_v=volts)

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
        code = state["commanded_code"]
        step = round(error * RESPONSE * CODE_SCALE / (GAIN * REFERENCE_V))
        new = max(MIN_CODE, min(MAX_CODE, code + max(-STEP_CODES, min(STEP_CODES, step))))
        if new == code:
            limit = "LIMIT HIGH" if error > 0 else "LIMIT LOW"
            return self._decision(seq, limit, state, action=limit, mean=mean)
        if not self._fresh(received):
            return hold("STALE")
        verified = self.dac.set_code(new)
        self.writes += 1
        self.verified_at = received
        return self._decision(seq, "TRACKING", verified, mean=mean, step=new - code,
                              action="UP" if new > code else "DOWN")
