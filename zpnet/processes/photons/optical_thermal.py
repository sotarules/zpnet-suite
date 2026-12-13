"""Coordinated optical thermostat. The heater retains its independent watchdog."""

from collections import deque
from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE
import logging
import threading
import time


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


class OpticalThermalServo:
    """One actuator owner in AUTO; manual commands explicitly cancel AUTO.

    The controller never holds the heater lock while touching PWM or waiting
    for a temperature. The independent heater watchdog remains authoritative.
    Snapshot readers copy a published, scalar-only state without waiting for I/O.
    """

    def __init__(self, heater, fan, clock=time.monotonic):
        self.heater, self.fan, self.clock = heater, fan, clock
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._worker = None
        self._trend = ThermalTrend()
        self._target = None
        self._effort = 0.0
        self._bias = 0.0
        self._last_tick = None
        self._fan_off_at = None
        self._state = {"schema": "PHOTONS_THERMAL_SERVO_V1", "enabled": False, "status": "OFF"}

    def snapshot(self):
        return self._state.copy()

    def _publish(self, status, **fields):
        self._state = {"schema": "PHOTONS_THERMAL_SERVO_V1", "enabled": self._target is not None,
                       "status": status, "target_c": self._target,
                       "temperature_source": OPTICAL_TEMPERATURE_SOURCE, **fields}

    def startup(self):
        self._worker = threading.Thread(target=self._run, name="optical-thermal-servo", daemon=True)
        self._worker.start()

    def close(self):
        self._closed.set()
        self.cancel()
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
        if heater["armed"]:
            heater = self.heater.stop()
        self._target = None
        self._publish("FAULT", error=reason)
        try:
            self._write_fan(100 if reason == "OVERTEMP" or heater["status"] == "OVERTEMP" else 0)
        except Exception as exc:
            self._publish("FAULT", error=f"{reason}; fan: {exc}")
        logging.warning("[photons/thermal] %s", self._state["error"])
        return self.snapshot()

    def start(self, target):
        with self._lock:
            if self._closed.is_set():
                return self.snapshot()
            if not 15 <= target <= 40:
                return self._fault("TARGET_RANGE")
            sample = self.heater.control_sample()
            if sample["sample_fault"] or sample["relay_on"] is None:
                return self._fault(sample["sample_fault"] or sample["status"])
            # Establish the relay interlock before touching the active PWM.
            heater = self.heater.target(target, arm=True, heat_allowed=False)
            if not heater["armed"] or heater["relay_on"] is not False:
                return self._fault(heater["status"])
            self._target = target
            self._trend.clear()
            self._last_tick = None
            try:
                fan = self.fan.control()
                if fan["pwm_error"]:
                    raise RuntimeError(fan["pwm_error"])
                if fan["duty_percent"] is None:
                    fan = self._write_fan(0)
                self._effort = self._bias = fan["duty_percent"]
                self._fan_off_at = self.clock() - COAST_S if self._effort == 0 else None
                return self._step()
            except Exception as exc:
                return self._fault(str(exc))

    def _stop_locked(self):
        self._target = None
        heater = self.heater.stop()
        try:
            self._write_fan(0)
            if heater["relay_on"] is not False:
                raise RuntimeError("heater LOW unconfirmed")
            self._publish("OFF")
        except Exception as exc:
            self._publish("FAULT", error=str(exc))
        return self.snapshot()

    def stop(self):
        # Drop heat even if the PWM worker is delayed. A normal tick cannot arm.
        self.heater.stop()
        with self._lock:
            return self._stop_locked()

    def cancel(self):
        """Do not disturb manual operation when AUTO is inactive."""
        if self.snapshot()["enabled"]:
            self.heater.stop()
        with self._lock:
            if self._target is not None:
                return self._stop_locked()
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
