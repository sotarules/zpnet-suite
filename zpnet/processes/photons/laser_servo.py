"""Pi-owned optical-amplitude control and bounded LAP SD commissioning.

Operator commands (DAC volts and detector millivolts are different units):
    pc photons servo_info
    pc photons servo_start target_mv=440
    pc photons servo_start objective=sd
    pc photons servo_stop
    pc photons set_dac volts=1.4  # also stops automatic control

Startup retains the powered DAC input code across Pi-only process restarts;
only a zero-scale, physically reset DAC is commissioned at 1.4 V.
Automatic mode is volatile and starts enabled by default. STOP campaign does
not stop this instrument controller; SERVO_STOP holds the last DAC setting.
Temperature normalization is independent of the amplitude controller.
"""

import copy
import logging
import math
import threading
import time

from zpnet.processes.photons.voltage_sweep import VoltageSweep
from zpnet.processes.photons.laser_dac import MAX_CODE, REFERENCE_V, CODE_SCALE, requested_code
from zpnet.processes.photons.sd_optimizer import SDOptimizer

# Commissioning policy: edit here, not in firmware. Positive gain assumes that
# increasing modulation amplitude increases measured PD OUT HIGH1.
STARTUP_DAC_V = 1.4
STARTUP_SERVO_ENABLED = True
TARGET_MV = 440.0
DEADBAND_MV = 0.5
# One completed first-sample HIGH population per second supplies the feedback.
# These are bounded DAC volts per measured detector millivolt, not a calibrated
# physical inverse. The incremental law may cross 440 mV on successive seconds.
GAIN_V_PER_MV = 0.005
FAR_GAIN_V_PER_MV = 0.010
NEAR_ERROR_MV = 1.0
FAR_ERROR_MV = 5.0
MAX_STEP_V = 0.025
# Keep startup/recovery settling conservative. A routine automatic DAC write
# waits only for the next fresh producer second, never a recycled observation.
SETTLE_SECONDS = 7.0
POST_WRITE_SETTLE_SECONDS = 0.25
MAX_FEEDBACK_AGE_SECONDS = 2.5
MIN_FRAGMENT_SAMPLES = 400


def _correction_gain(error_mv):
    """Continuous near-to-far gain; the caller owns deadband and DAC limits."""
    fraction = max(0.0, min(1.0,
        (abs(error_mv) - NEAR_ERROR_MV) / (FAR_ERROR_MV - NEAR_ERROR_MV)))
    return GAIN_V_PER_MV + fraction * (FAR_GAIN_V_PER_MV - GAIN_V_PER_MV)


class LaserServo:
    def __init__(self, dac):
        self.dac = dac
        self._sweep = VoltageSweep()
        self._sd = SDOptimizer(MAX_CODE, CODE_SCALE / REFERENCE_V)
        self._control = threading.RLock()
        # Snapshot readers never acquire the actuator lock or wait for I2C.
        self._lock = threading.Lock()
        self._started = False
        self._previous = None
        self._ready_at = 0.0
        self._state = {
            "schema": "PI_PHOTONS_HIGH1_SERVO_V1",
            "mode": "STARTING", "status": "WAITING_STARTUP",
            "target_mv": TARGET_MV, "deadband_mv": DEADBAND_MV,
            "gain_v_per_mv": GAIN_V_PER_MV, "max_step_v": MAX_STEP_V,
            "control_law": "HIGH1_FAST_GAIN_V1",
            "far_gain_v_per_mv": FAR_GAIN_V_PER_MV,
            "near_error_mv": NEAR_ERROR_MV, "far_error_mv": FAR_ERROR_MV,
            "effective_gain_v_per_mv": None,
            "last_servo_step_v": None,
            "settle_seconds": SETTLE_SECONDS,
            "post_write_settle_seconds": POST_WRITE_SETTLE_SECONDS,
            "max_feedback_age_seconds": MAX_FEEDBACK_AGE_SECONDS,
            "minimum_fragment_samples": MIN_FRAGMENT_SAMPLES,
            "startup_dac_v": STARTUP_DAC_V,
            "startup_source": None,
            "startup_servo_enabled": STARTUP_SERVO_ENABLED,
            "feedback_source": "PD_OUT_HIGH1_MV",
            "feedback_path": "VALIDATED_LIVE_FRAGMENT",
            "feedback_age_seconds": None,
            "high1_mv": None, "error_mv": None, "sequence": None,
            "adjustment_count": 0, "last_error": None,
        }

    def snapshot(self):
        with self._lock:
            state = copy.deepcopy(self._state)
        state["sweep"] = self._sweep.brief()
        state["sd_optimizer"] = self._sd.brief()
        return state

    def _update(self, **fields):
        with self._lock:
            previous = self._state["status"]
            self._state.update(fields)
            current = self._state["status"]
        if current == "STALE_FEEDBACK" and previous != current:
            logging.warning("[photons/servo] stale live feedback; holding DAC")
        elif previous == "STALE_FEEDBACK" and current != previous:
            logging.info("[photons/servo] stale-feedback hold ended; status=%s", current)

    def _settle(self):
        self._previous = None
        self._ready_at = time.monotonic() + SETTLE_SECONDS

    def _fault(self, exc):
        # Shared DAC transfers already perform bounded retries. Do not keep
        # reinitializing/zeroing a failed actuator once per feedback tick.
        self._sweep.cancel("DAC_OR_CONTROLLER_FAULT")
        self._sd.cancel("DAC_OR_CONTROLLER_FAULT")
        self._update(mode="FAULT", status="FAULT", last_error=str(exc))
        logging.exception("[photons/servo] latched; explicit SET_DAC then SERVO_START required")

    def startup(self):
        with self._control:
            if self._started:
                return
            self._started = True
            try:
                retained = self.dac.adopt_live_input()
                if retained is None:
                    state = self.dac.set_code(requested_code({"volts": STARTUP_DAC_V}))
                    source = "COLD_ZERO_SCALE_COMMISSION"
                else:
                    state = retained
                    source = "RETAINED_LIVE_DAC_INPUT"
                # The startup gate still requires fresh post-restart feedback.
                # Warm adoption itself does not cause any voltage transition.
                self._settle()
                self._update(mode="AUTO" if STARTUP_SERVO_ENABLED else "MANUAL",
                             status="SETTLING", startup_source=source)
                logging.info("[photons/servo] startup DAC=%.6f source=%s target=%.3f auto=%s",
                             state["commanded_dac_v"], source, TARGET_MV, STARTUP_SERVO_ENABLED)
            except Exception as exc:
                self._fault(exc)

    def manual(self, code):
        with self._control:
            self._sweep.cancel("MANUAL_DAC_COMMAND")
            self._sd.cancel("MANUAL_DAC_COMMAND")
            self._started = True  # An early explicit command supersedes startup.
            self._update(mode="MANUAL", status="MANUAL", last_error=None)
            self._settle()
            try:
                return self.dac.set_code(code)
            except Exception as exc:
                self._fault(exc)
                raise

    def start(self, args):
        args = args or {}
        if args == {"objective": "sd"}:
            return self._start_sd()
        if set(args) - {"target_mv"}:
            raise ValueError("SERVO_START accepts objective=sd or target_mv=<PD OUT millivolts>")
        value = args.get("target_mv", self.snapshot()["target_mv"])
        if isinstance(value, bool):
            raise ValueError("target_mv must be numeric")
        target = float(value)
        if not math.isfinite(target) or not 0 < target < 3300:
            raise ValueError("target_mv must be finite and between 0 and 3300")
        with self._control:
            if self.dac.snapshot()["state"] != "CONFIGURED":
                raise ValueError("configure the DAC with SET_DAC before SERVO_START")
            self._sweep.cancel("EXPLICIT_SERVO_START")
            self._sd.cancel("EXPLICIT_SERVO_START")
            self._started = True
            self._settle()
            self._update(mode="AUTO", status="SETTLING", target_mv=target, last_error=None,
                         control_law="HIGH1_FAST_GAIN_V1", feedback_source="PD_OUT_HIGH1_MV")
            logging.info("[photons/servo] enabled target=%.3f mV", target)
            return self.snapshot()

    def _start_sd(self):
        with self._control:
            dac = self.dac.snapshot()
            if dac["state"] != "CONFIGURED":
                raise ValueError("configure the DAC with SET_DAC before SERVO_START")
            self._sweep.cancel("SD_SERVO_START")
            self._started = True
            self._sd.start(dac["commanded_code"], time.monotonic())
            self._update(mode="SD", status="SD_SETTLING", last_error=None,
                         control_law="LAP_SD_SEARCH_V1", feedback_source="RAW_LAP_1SEC_MEAN",
                         effective_gain_v_per_mv=None, error_mv=None)
            return self.snapshot()

    def stop(self):
        with self._control:
            self._sweep.cancel("SERVO_STOP")
            self._sd.cancel("SERVO_STOP")
            # Stop does not write, zero the output, or clear a DAC fault.
            self._started = True
            self._update(mode="MANUAL", status="HOLDING")
            self._settle()
            logging.info("[photons/servo] stopped; holding DAC output")
            return self.snapshot()

    def sweep_start(self, args):
        with self._control:
            state = self.snapshot()
            if state["mode"] != "AUTO" or self.dac.snapshot()["state"] != "CONFIGURED":
                raise ValueError("SWEEP_START requires an enabled servo and configured DAC")
            target = self._sweep.start(args, state["target_mv"])
            self._settle()
            self._update(target_mv=target, status="SETTLING")
            logging.info("[photons/sweep] started %s", self._sweep.brief())

    def sweep_stop(self):
        with self._control:
            target = self._sweep.cancel("OPERATOR_STOP")
            if target is not None:
                # Restore the pre-survey target through the existing bounded
                # servo, not a sudden DAC jump. Manual commands cancel instead.
                self._settle()
                self._update(target_mv=target, status="SETTLING")
            logging.info("[photons/sweep] stopped %s", self._sweep.brief())

    def sweep_report(self):
        return self._sweep.report()

    def tick(self, feedback, hold_reason, *, sweep_feedback):
        with self._control:
            mode = self.snapshot()["mode"]
            if mode not in ("AUTO", "SD"):
                return
            try:
                if self.dac.snapshot()["state"] != "CONFIGURED":
                    raise RuntimeError("DAC is not configured")
                if mode == "SD":
                    self._tick_sd(sweep_feedback() if not hold_reason else None, hold_reason)
                    return
                # Sweep scoring requires canonical timing/temperature witnesses. A
                # delayed science stream cancels a sweep, but cannot starve the
                # ordinary amplitude servo of fresh producer HIGH1 feedback.
                # Resolve the lazy canonical view under the command lock so a
                # concurrent SWEEP_START cannot race an inactive-sweep check.
                canonical = sweep_feedback() if self._sweep.active() else None
                target = self._sweep.observe(canonical, hold_reason, self.snapshot(),
                                             self._ready_at, MAX_CODE)
                if target is not None:
                    self._settle()
                    self._update(target_mv=target, status="SETTLING")
                    logging.info("[photons/sweep] %s target=%.3f", self._sweep.brief(), target)
                self._tick(feedback, hold_reason)
            except Exception as exc:
                self._fault(exc)

    def _tick_sd(self, feedback, hold_reason):
        code = self._sd.observe(feedback, hold_reason, time.monotonic())
        if code is not None:
            old = self.dac.snapshot()
            if code != old["commanded_code"]:
                result = self.dac.set_code(code)
                self._update(adjustment_count=self.snapshot()["adjustment_count"] + 1,
                             last_servo_step_v=result["commanded_dac_v"] - old["commanded_dac_v"])
        state = self._sd.brief()
        phase = state["phase"]
        self._update(mode="MANUAL" if phase in ("COMPLETE", "INTERRUPTED") else "SD",
                     status="SD_" + phase,
                     high1_mv=feedback["high1_mv"] if feedback is not None else None,
                     sequence=feedback["sequence"] if feedback is not None else None)

    def _tick(self, feedback, hold_reason):
        now = time.monotonic()
        received = feedback["received_monotonic"] if feedback is not None else None
        self._update(feedback_age_seconds=now - received if received is not None else None)
        dac = self.dac.snapshot()
        if dac["state"] != "CONFIGURED":
            raise RuntimeError("DAC is not configured; automatic writes suspended")
        if hold_reason or feedback is None:
            self._settle()
            self._update(status=hold_reason or "WAITING_FEEDBACK")
            return
        if received is None or not 0 <= now - received <= MAX_FEEDBACK_AGE_SECONDS:
            self._settle()
            self._update(status="STALE_FEEDBACK")
            return
        seq = feedback["sequence"]
        identity = (feedback["reset_count"], seq)
        if identity == self._previous:
            return  # Each accepted producer fragment is used at most once.
        if self._previous is not None:
            reset, previous_seq = self._previous
            if identity[0] != reset or seq != previous_seq + 1:
                self._ready_at = now + SETTLE_SECONDS
        self._previous = identity
        if feedback["high1_n"] < MIN_FRAGMENT_SAMPLES:
            self._ready_at = now + POST_WRITE_SETTLE_SECONDS
            self._update(status="WAITING_HIGH1", sequence=seq)
            return
        high = feedback["high1_mv"]
        if not math.isfinite(high) or not 0 < high < 3300:
            raise ValueError("HIGH1 is outside the ADC measurement domain")
        state = self.snapshot()
        error = state["target_mv"] - high
        gain = _correction_gain(error)
        # Report the gain for this feedback even while settling; last_servo_step_v
        # separately records the last successful, quantized automatic DAC move.
        self._update(high1_mv=high, error_mv=error, sequence=seq,
                     effective_gain_v_per_mv=gain)
        # Act only on a newly completed, post-write fragment. The 0.25-s gate
        # is not a seven-second averaging delay; each sequence is used once.
        if received < self._ready_at:
            self._update(status="SETTLING")
            return
        if abs(error) <= DEADBAND_MV:
            self._update(status="IN_BAND")
            return
        delta = max(-MAX_STEP_V, min(MAX_STEP_V, gain * error))
        code = max(0, min(MAX_CODE, int(
            dac["commanded_code"] + delta / REFERENCE_V * CODE_SCALE + 0.5)))
        # Incremental proportional control has no separate accumulated error:
        # at either rail there is no hidden windup waiting to be unwound.
        if code == dac["commanded_code"]:
            self._update(status="LIMIT_HIGH" if error > 0 else "LIMIT_LOW")
            return
        result = self.dac.set_code(code)
        self._ready_at = time.monotonic() + POST_WRITE_SETTLE_SECONDS
        step = result["commanded_dac_v"] - dac["commanded_dac_v"]
        self._update(status="SETTLING", adjustment_count=state["adjustment_count"] + 1,
                     last_servo_step_v=step)
        logging.debug("[photons/servo] seq=%d HIGH1=%.3f target=%.3f DAC=%.6f "
                     "step=%+.6f gain=%.6f",
                     seq, high, state["target_mv"], result["commanded_dac_v"], step, gain)
