"""Coordinated optical thermostat. The heater retains its independent watchdog."""

from collections import deque
from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE
import logging
import os
from pathlib import Path
import tempfile
import threading
import time
from uuid import UUID


# Initial commissioning values. Rates use degrees C/minute.
CONTROL_PERIOD_S = 10.0
TREND_WINDOW_S = 30.0
LOOKAHEAD_S = 30.0
APPROACH_S = 120.0
SOFT_LANDING_C = 0.5
POSITION_BAND_C = 0.05
RATE_BAND_C_PER_MIN = 0.015
MAX_RATE_C_PER_MIN = 0.65
DUTY_RATE_GAIN = 60.0
DUTY_POSITION_GAIN = 30.0
DUTY_BIAS_GAIN = 4.0
MAX_DUTY_STEP = 10.0
MIN_FAN_PERCENT = 20
COAST_S = 20.0


def clamp(value, low, high):
    return max(low, min(high, value))


def requested_rate(error):
    landing = 0.25 + 0.75 * min(1.0, abs(error) / SOFT_LANDING_C)
    if abs(error) <= POSITION_BAND_C:
        return 0.0
    return clamp(-error * 60 / APPROACH_S * landing,
                 -MAX_RATE_C_PER_MIN, MAX_RATE_C_PER_MIN)


class ThermalTrend:
    """Use distinct Pi conversions and their elapsed sample time."""

    def __init__(self):
        self.points = deque()
        self.key = None

    def clear(self):
        self.points.clear()
        self.key = None

    def add(self, key, temp):
        if key == self.key:
            return
        if self.key is None:
            stamp = 0.0
        else:
            elapsed = (key[1] - self.key[1]) / 1000
            if not 0 < elapsed <= TREND_WINDOW_S or key[0] <= self.key[0]:
                self.clear()
                stamp = 0.0
            else:
                stamp = self.points[-1][0] + elapsed
        self.key = key
        self.points.append((stamp, temp))
        while stamp - self.points[0][0] > TREND_WINDOW_S:
            self.points.popleft()

    def estimate(self):
        last = self.points[-1][0]
        recent = [v for t, v in self.points if last - t <= 4]
        temperature = sum(recent) / len(recent)
        if last - self.points[0][0] < 8:
            return temperature, None
        n = len(self.points)
        mean_t = sum(t for t, _ in self.points) / n
        mean_v = sum(v for _, v in self.points) / n
        slope = sum((t - mean_t) * (v - mean_v) for t, v in self.points)
        slope /= sum((t - mean_t) ** 2 for t, _ in self.points)
        return temperature, slope * 60


class ThermalAutoIntent:
    """Durable local AUTO permission; never persist actuator output.

    AUTO survives service restarts and Pi power cycles until explicitly
    revoked. Changes are atomic, synchronized to disk, and independent of
    campaign/PostgreSQL availability.
    """

    TOKEN = "AUTO\n"

    def __init__(self, path):
        self.path = path

    @staticmethod
    def _sync_directory(path):
        fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    @classmethod
    def _ensure_directory(cls, path):
        if not path.is_dir():
            cls._ensure_directory(path.parent)
            path.mkdir(exist_ok=True)
            cls._sync_directory(path.parent)

    def enabled(self):
        try:
            token = self.path.read_text()
        except FileNotFoundError:
            return False
        if token == self.TOKEN:
            return True
        # 5712bbeb stored the Linux boot UUID when the operator selected
        # AUTO. Migrate that affirmative intent, even across a reboot.
        try:
            legacy = str(UUID(token.strip())) + "\n"
        except ValueError:
            return False
        if token != legacy:
            return False
        self.enable()
        return True

    def enable(self):
        self._ensure_directory(self.path.parent)
        # Sync the private temporary file before the atomic rename, then
        # sync the directory entry before acknowledging AUTO.
        fd, temporary = tempfile.mkstemp(dir=self.path.parent, prefix=".thermal-auto-")
        try:
            with os.fdopen(fd, "w") as stream:
                stream.write(self.TOKEN)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            self._sync_directory(self.path.parent)
        finally:
            Path(temporary).unlink(missing_ok=True)

    def disable(self):
        self.path.unlink(missing_ok=True)
        # Acknowledged STOP and fault shutdown must not resurrect the
        # previous directory entry after a subsequent power interruption.
        if self.path.parent.is_dir():
            self._sync_directory(self.path.parent)


class OpticalThermalServo:
    """One actuator owner in AUTO; manual commands explicitly cancel AUTO.

    The controller never holds the heater lock while touching PWM or waiting
    for a temperature. The independent heater watchdog remains authoritative.
    Snapshot readers copy a published, scalar-only state without waiting for I/O.
    """

    def __init__(self, heater, fan, clock=time.monotonic, *, intent=None):
        self.heater, self.fan, self.clock = heater, fan, clock
        self._intent = intent
        self._restore_pending = False
        self._restore_target = None
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._worker = None
        self._trend = ThermalTrend()
        self._target = None
        self._effort = 0.0
        self._bias = 0.0
        self._last_tick = None
        self._fan_off_at = None
        self._state = {"schema": "PHOTONS_THERMAL_SERVO_V1", "enabled": False,
                       "auto_requested": False, "status": "OFF"}

    def snapshot(self):
        return self._state.copy()

    def _publish(self, status, **fields):
        self._state = {"schema": "PHOTONS_THERMAL_SERVO_V1", "enabled": self._target is not None,
                       "auto_requested": self._restore_pending or self._target is not None,
                       "status": status, "target_c": self._target,
                       "temperature_source": OPTICAL_TEMPERATURE_SOURCE, **fields}

    def prepare_restore(self, restore_target):
        """Called after claiming the hardware, before opening the command socket."""
        with self._lock:
            self._restore_target = restore_target
            try:
                if self._intent is None or not self._intent.enabled():
                    return
                if restore_target is None:
                    raise RuntimeError("AUTO restore has no target provider")
                self._restore_pending = True
                # Never replay a previous PWM output. A fresh sample and the
                # normal relay-rest/coast rules will determine the new output.
                if self.heater.snapshot()["relay_on"] is not False:
                    raise RuntimeError("heater LOW unconfirmed at startup")
                self._write_fan(0)
                self._fan_off_at = self.clock()
                self._publish("RESTORE_PENDING")
                logging.info("[photons/thermal] saved AUTO; waiting for enabled PHOTONS and fresh BME PD")
            except Exception as exc:
                self._fault(str(exc))

    def startup(self, restore_target=None):
        self.prepare_restore(restore_target)
        self._worker = threading.Thread(target=self._run, name="optical-thermal-servo", daemon=True)
        self._worker.start()

    def close(self):
        self._closed.set()
        # Ordinary service shutdown stops physical output, not operator intent.
        # Do not preserve AUTO if the independent heater has already tripped.
        with self._lock:
            if self._target is not None or self._restore_pending:
                sample = self.heater.control_sample()
                if (sample["sample_fault"] not in (None, "PD_STALE", "PD_FAULT")
                        or sample["relay_on"] is None
                        or (self._target is not None and not sample["armed"])):
                    self._fault(sample["sample_fault"] if sample["sample_fault"] not in
                                (None, "PD_STALE", "PD_FAULT") else sample["status"])
                else:
                    state = self._stop_locked()
                    if state["status"] == "FAULT":
                        self._fault(state["error"])
        if self._worker:
            self._worker.join(timeout=2)

    def _write_fan(self, percent):
        fan = self.fan.snapshot()
        old = fan["duty_percent"]
        if old != percent or fan["pwm_error"]:
            fan = self.fan.control(percent)
        if fan["pwm_error"] or fan["duty_percent"] != percent:
            raise RuntimeError(fan["pwm_error"] or "fan PWM readback mismatch")
        if percent == 0 and old != 0:
            self._fan_off_at = self.clock()
        return fan

    def _fault(self, reason):
        # Stop heat before doing potentially blocking PWM I/O. Retain a
        # hardware fault status already latched by the heater.
        heater = self.heater.snapshot()
        overtemp = reason == "OVERTEMP" or heater["status"] == "OVERTEMP"
        if heater["armed"]:
            heater = self.heater.stop()
        self._target = None
        self._restore_pending = False
        self._publish("FAULT", error=reason)
        try:
            self._forget_auto()
        except Exception as exc:
            reason = f"{reason}; AUTO intent could not be cleared: {exc}"
            logging.critical("[photons/thermal] %s", reason)
            self._publish("FAULT", error=reason)
        try:
            self._write_fan(100 if overtemp else 0)
        except Exception as exc:
            self._publish("FAULT", error=f"{reason}; fan: {exc}")
        logging.warning("[photons/thermal] %s", self._state["error"])
        return self.snapshot()

    def start(self, target):
        with self._lock:
            self._restore_pending = False
            return self._start_locked(target)

    def _start_locked(self, target, *, restoring=False):
        if self._closed.is_set():
            return self.snapshot()
        if not 15 <= target <= 40:
            return self._fault("TARGET_RANGE")
        sample = self.heater.control_sample()
        if sample["relay_on"] is None:
            return self._fault(sample["status"])
        if restoring and sample["sample_fault"] in ("PD_STALE", "PD_FAULT"):
            return self.snapshot()
        if sample["sample_fault"]:
            return self._fault(sample["sample_fault"])
        try:
            # Commit operator intent before enabling any actuator. Restoring
            # consumes the existing token and does not need to rewrite it.
            if self._intent is not None and not restoring:
                self._intent.enable()
            # Establish the relay interlock before touching the active PWM.
            heater = self.heater.target(target, arm=True, heat_allowed=False)
            if restoring and heater["status"] in ("PD_STALE", "PD_FAULT") and not heater["armed"]:
                return self.snapshot()  # Freshness expired while attempting to arm.
            if not heater["armed"] or heater["relay_on"] is not False:
                return self._fault(heater["status"])
            self._target = target
            self._restore_pending = False
            self._trend.clear()
            self._last_tick = None
            fan = self.fan.control()
            if fan["pwm_error"]:
                raise RuntimeError(fan["pwm_error"])
            if fan["duty_percent"] is None:
                fan = self._write_fan(0)
            self._effort = self._bias = fan["duty_percent"]
            if self._effort:
                self._fan_off_at = None
            elif not restoring:
                self._fan_off_at = self.clock() - COAST_S
            state = self._step()
            if restoring and state["enabled"]:
                logging.info("[photons/thermal] restored AUTO at %.3f C", target)
            return state
        except Exception as exc:
            return self._fault(str(exc))

    def _forget_auto(self):
        if self._intent is not None:
            self._intent.disable()

    def _stop_locked(self, *, forget=False):
        self._target = None
        self._restore_pending = False
        heater = self.heater.stop()
        intent_error = None
        if forget:
            try:
                self._forget_auto()
            except Exception as exc:
                intent_error = f"AUTO intent could not be cleared: {exc}"
                logging.critical("[photons/thermal] %s", intent_error)
        try:
            self._write_fan(0)
            if heater["relay_on"] is not False:
                raise RuntimeError("heater LOW unconfirmed")
            if intent_error is None:
                self._publish("OFF")
            else:
                self._publish("FAULT", error=intent_error, intent_error=intent_error)
        except Exception as exc:
            self._publish("FAULT", error=str(exc) if intent_error is None else f"{intent_error}; {exc}",
                          **({"intent_error": intent_error} if intent_error else {}))
        return self.snapshot()

    def stop(self):
        # Drop heat even if the PWM worker is delayed. A normal tick cannot arm.
        self.heater.stop()
        with self._lock:
            return self._stop_locked(forget=True)

    def cancel(self):
        """Do not disturb manual operation when AUTO is inactive."""
        if self.snapshot()["auto_requested"]:
            self.heater.stop()
        with self._lock:
            if self._target is not None or self._restore_pending:
                state = self._stop_locked(forget=True)
                if state.get("intent_error"):
                    raise RuntimeError(state["intent_error"])
                return state
            # Even an override during startup must revoke saved permission.
            self._forget_auto()
            return self.snapshot()

    def retarget(self, target):
        """Return None outside AUTO so manual thermostat edits still work."""
        with self._lock:
            if self._target is None:
                return None
            if not 15 <= target <= 40:
                return self._fault("TARGET_RANGE")
            self._target = target
            self._last_tick = None
            try:
                return self._step()
            except Exception as exc:
                return self._fault(str(exc))

    def tick(self):
        with self._lock:
            if self._restore_pending and not self._closed.is_set():
                sample = self.heater.control_sample()
                if sample["relay_on"] is None:
                    return self._fault(sample["status"])
                if sample["sample_fault"] not in (None, "PD_STALE", "PD_FAULT"):
                    return self._fault(sample["sample_fault"])
                target = self._restore_target()
                if target is not None:
                    return self._start_locked(target, restoring=True)
            if self._target is not None and not self._closed.is_set():
                try:
                    return self._step()
                except Exception as exc:
                    return self._fault(str(exc))
            return self.snapshot()

    def _step(self):
        now = self.clock()
        target = self._target
        sample = self.heater.control_sample()
        if not sample["armed"]:
            return self._fault(sample["status"])
        if sample["sample_fault"] in ("PD_STALE", "PD_FAULT"):
            self.heater.target(target, heat_allowed=False)
            self._write_fan(0)
            self._trend.clear()
            self._effort = self._bias = 0
            self._last_tick = None
            self._publish(sample["sample_fault"], requested_fan_percent=0, heat_requested=False)
            return self.snapshot()
        if sample["sample_fault"]:
            return self._fault(sample["sample_fault"])
        fan = self.fan.snapshot()
        if fan["pwm_error"] or fan["duty_percent"] is None:
            return self._fault(fan["pwm_error"] or "fan duty unknown")
        self._trend.add(sample["sample_key"], sample["raw_temperature_c"])
        if self._last_tick is not None and now - self._last_tick < CONTROL_PERIOD_S:
            return self.snapshot()
        temperature, slope = self._trend.estimate()
        raw = sample["raw_temperature_c"]
        error = temperature - target
        desired = requested_rate(error)
        forecast = temperature + (slope or 0) * LOOKAHEAD_S / 60
        if slope is None:
            # Coarse initial approach before a temperature trend is available.
            self._effort = max(self._effort, clamp(error * 100, 0, 100))
        else:
            # The bias supplies the cooling needed by a steady external heat
            # load. Rate feedback steers toward a gentler slope near target.
            self._bias = clamp(self._bias + DUTY_BIAS_GAIN * (forecast - target), 0, 100)
            delta = slope - desired
            if abs(delta) < RATE_BAND_C_PER_MIN:
                delta = 0
            wanted = clamp(self._bias + DUTY_RATE_GAIN * delta + DUTY_POSITION_GAIN * error,
                           0, 100)
            self._effort = clamp(wanted, self._effort - MAX_DUTY_STEP, self._effort + MAX_DUTY_STEP)
        if raw <= target - POSITION_BAND_C:
            self._effort = 0
        elif slope is not None and slope < -RATE_BAND_C_PER_MIN and forecast <= target - 0.03:
            self._effort = min(self._effort, clamp(self._bias + 100 * (forecast - target), 0, 100))

        # A running fan has a lower exit threshold than its entry threshold.
        # Avoid commanding uncharacterized low-speed operation.
        threshold = MIN_FAN_PERCENT / 2 if fan["duty_percent"] else MIN_FAN_PERCENT
        duty = max(MIN_FAN_PERCENT, round(self._effort)) if self._effort >= threshold else 0

        # Never start cooling while the relay is on. Allow residual heat to
        # settle before reversing direction unless already well above target.
        if sample["relay_on"] or (sample["relay_state_ms"] < COAST_S * 1000 and raw < target + 0.25):
            duty = 0
            self._effort = self._bias = 0
        heat = (duty == 0 and raw < target and forecast < target - 0.02
                and (sample["relay_on"] or (error <= -POSITION_BAND_C
                     and (slope is None or slope < desired + RATE_BAND_C_PER_MIN))))
        if self._fan_off_at is None or now - self._fan_off_at < COAST_S:
            heat = False
        # Gate the relay LOW before any cooling PWM change. On the heating
        # path the fan must be proven at zero before enabling the thermostat.
        if duty or not heat:
            heater = self.heater.target(target, heat_allowed=False)
            if not heater["armed"] or heater["relay_on"] is not False:
                return self._fault(heater["status"])
            self._write_fan(duty)
        else:
            self._write_fan(0)
            heater = self.heater.target(target, heat_allowed=True)
            if not heater["armed"]:
                return self._fault(heater["status"])
        self._last_tick = now
        status = (heater["status"] if heater["status"] in ("PD_STALE", "PD_FAULT") else
                  "COOLING" if duty else "HEATING" if heater["relay_on"] else
                  "HEAT_WAIT" if heat else "HOLD")
        self._publish(status, temperature_c=round(temperature, 4),
                      raw_temperature_c=raw, slope_c_per_min=None if slope is None else round(slope, 4),
                      requested_slope_c_per_min=round(desired, 4), predicted_temperature_c=round(forecast, 4),
                      requested_fan_percent=duty, fan_bias_percent=round(self._bias, 3),
                      heat_requested=heat)
        return self.snapshot()

    def _run(self):
        while not self._closed.wait(1):
            self.tick()
