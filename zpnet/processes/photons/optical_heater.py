"""Pi PHOTONS thermostat. Only live SYSTEM samples may authorize relay power."""

import logging
import math
import threading
import time

from zpnet.shared.pi_pins import OPTICAL_HEATER_EN, request_header_line
from zpnet.shared.temperature import TEMPERATURE_POLICY, OPTICAL_TEMPERATURE_SENSOR


_PD = TEMPERATURE_POLICY["sources"][OPTICAL_TEMPERATURE_SENSOR]
MAX_AGE_S = _PD["maximum_age_ms"] / 1000
EXCHANGE_PERIOD_S = 0.5
MIN_OFF_S = 30
REHEAT_BELOW_C = 0.05
TRIP_C = 42.0
COOLING_TRIP_C = 35.0
COOLING_RELEASE_C = 33.5


class HeaterRelay:
    """One exclusive, active-high BCM line on the Pi header. Never claim the fan."""

    def __init__(self):
        from gpiod.line import Direction, Value

        self._value = Value
        self._request = request_header_line(
            OPTICAL_HEATER_EN, "zpnet-photons-heater",
            dict(direction=Direction.OUTPUT, output_value=Value.INACTIVE),
        )

    def write(self, on):
        self._request.set_value(OPTICAL_HEATER_EN, self._value.ACTIVE if on else self._value.INACTIVE)

    def close(self):
        self._request.release()


class OpticalHeater:
    """The lock covers local state and GPIO only. No DB, RPC or campaign dependency."""

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._relay = None
        self._on = None
        self._changed = None
        self._status = "INITIALIZING"
        self._gpio_error = None
        self._target = None
        self._heat_allowed = True
        self._external_pid = False
        self._cooling = False
        self._key = None
        self._errors = None
        self._deadline = 0
        self._raw = None
        self._sample_fault = "PD_FAULT"
        self._last_exchange = None
        self._last_stale = None

    def startup(self, send_command):
        self.open()
        # A blocked SYSTEM socket must never prevent a stale-sample pause.
        threading.Thread(target=self._watchdog, name="heater-watchdog", daemon=True).start()
        threading.Thread(target=self._poll, args=(send_command,),
                         name="heater-pd", daemon=True).start()

    def open(self):
        with self._lock:
            try:
                self._relay = HeaterRelay()
            except Exception as exc:
                # Missing bindings, permissions or a busy line cannot stop acquisition.
                self._status = "GPIO_FAULT"
                self._gpio_error = str(exc)
                logging.error("[photons/heater] GPIO unavailable: %s", exc)
                return
            self._status = "OFF"
            self._on = False
            # Previous process may have exited while heating. Respect the full rest.
            self._changed = self._clock()

    def _set(self, status):
        stale_trip = (status == "PD_STALE" and self._target is not None
                      and self._status != "PD_STALE")
        # A transport freshness interruption suspends heating without
        # canceling the operator's START. Only a fresh conversion can resume.
        if status not in ("HEATING", "AUBER_ON", "HOLD", "PD_STALE", "PD_FAULT"):
            self._target = None
        if self._relay is None:
            return
        on = status in ("HEATING", "AUBER_ON")
        if self._on != on:
            try:
                self._relay.write(on)
            except Exception as exc:
                # A failed write leaves the electrical command unknown. Try LOW
                # immediately, then keep retrying LOW from the watchdog.
                self._status = "GPIO_FAULT"
                self._target = self._on = self._changed = None
                self._gpio_error = str(exc)
                self._retry_low()
                return
            self._on = on
            self._changed = self._clock()
        self._status = status
        self._gpio_error = None
        if stale_trip:
            # Record only after commanding LOW. Keep across subsequent good
            # samples, stop and explicit start, until PHOTONS exits.
            self._last_stale = self._sample_timing()
            self._last_stale["tripped_at_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())

    def _retry_low(self):
        try:
            self._relay.write(False)
        except Exception as exc:
            self._gpio_error = str(exc)
        else:
            self._on = False
            self._changed = self._clock()

    def _snapshot(self):
        result = {
            "schema": "PHOTONS_OPTICAL_HEATER_V1", "owner": "PI.PHOTONS",
            "temperature_source": _PD["source"],
            "gpio_bcm": OPTICAL_HEATER_EN, "status": self._status,
            "armed": self._target is not None, "relay_on": self._on,
            "relay_state_ms": None if self._changed is None else int((self._clock() - self._changed) * 1000),
        }
        if self._target is not None:
            result["target_c"] = self._target
            if self._external_pid:
                result.update(regulation="AUBER", cooling_required=self._cooling)
        if self._gpio_error:
            result["error"] = self._gpio_error
        return result

    def _sample_timing(self):
        now = self._clock()
        return {
            "sample_sequence": self._key[0] if self._key else None,
            "sample_age_ms": round((now - self._deadline + MAX_AGE_S) * 1000) if self._key else None,
            "since_exchange_ms": (round((now - self._last_exchange) * 1000)
                                  if self._last_exchange is not None else None),
        }

    def snapshot(self, *, diagnostics=False):
        with self._lock:
            result = self._snapshot()
            if diagnostics:
                result["temperature_watchdog"] = {
                    **self._sample_timing(),
                    "maximum_age_ms": _PD["maximum_age_ms"],
                    "last_stale_trip": self._last_stale.copy() if self._last_stale else None,
                }
            return result

    def stop(self):
        with self._lock:
            self._set("OFF")
            return self._snapshot()

    def close(self):
        self._closed.set()
        with self._lock:
            if self._relay is not None:
                self._set("OFF")
                if self._on is None:
                    logging.critical("[photons/heater] GPIO LOW failed at shutdown")
                self._relay.close()
                self._relay = None

    def _steer(self):
        if self._external_pid:
            # Run on every fresh observation, not just the fan worker tick.
            # Only the supervisor can restore permission after fan coast.
            if self._raw >= COOLING_TRIP_C:
                self._cooling = True
                self._heat_allowed = False
            elif self._raw <= COOLING_RELEASE_C:
                self._cooling = False
            power = (not self._cooling and self._heat_allowed
                     and (self._on or self._clock() - self._changed >= MIN_OFF_S))
            self._set("AUBER_ON" if power else "HOLD")
        elif not self._heat_allowed or self._raw >= self._target:
            self._set("HOLD")
        elif self._on:
            return  # Keep heating through the narrow deadband.
        elif (self._raw <= round(self._target - REHEAT_BELOW_C, 10)
              and self._clock() - self._changed >= MIN_OFF_S):
            self._set("HEATING")
        else:
            self._set("HOLD")

    def target(self, target_c, *, arm=False, heat_allowed=None, external_pid=False):
        """Only an explicit START may arm. Edits re-evaluate the latest raw sample."""
        with self._lock:
            if self._closed.is_set() or self._on is None:
                return self._snapshot()
            if arm or self._target is not None:
                if arm:
                    self._external_pid = external_pid
                    self._cooling = False
                if arm or heat_allowed is not None:
                    self._heat_allowed = True if heat_allowed is None else heat_allowed
                if not 15 <= target_c <= 40:
                    self._set("TARGET_RANGE")
                elif self._sample_fault or self._clock() > self._deadline:
                    self._sample_fault = self._sample_fault or "PD_STALE"
                    if self._sample_fault in ("PD_STALE", "PD_FAULT") and self._target is not None:
                        self._target = target_c
                    self._set(self._sample_fault)
                else:
                    self._target = target_c
                    self._steer()
            return self._snapshot()

    def control_sample(self):
        """The coordinated servo uses the same fresh raw sample as the thermostat."""
        with self._lock:
            self._expire()
            return {**self._snapshot(), "sample_fault": self._sample_fault,
                    "sample_key": self._key, "raw_temperature_c": self._raw}

    def _fault(self, reason):
        self._sample_fault = reason
        if self._target is not None:
            self._set(reason)

    def _expire(self):
        if self._clock() > self._deadline and not self._sample_fault:
            self._fault("PD_STALE")

    def observe(self, pd, started):
        """Account for both SYSTEM's conversion age and our own RPC latency."""
        with self._lock:
            if self._closed.is_set():
                return
            self._expire()  # Account for a missed deadline before recovery.
            self._last_exchange = self._clock()
            if pd.get("status") == "STALE":
                return self._fault("PD_STALE")
            raw, age = pd.get("raw_temperature_c"), pd.get("age_ms")
            key = (pd.get("sample_sequence"), pd.get("sampled_at_monotonic_ms"))
            errors = pd.get("read_fail_count")
            if (pd.get("status") != "OK" or "heater" in pd
                    or pd.get("schema") != _PD["schema"] or pd.get("source") != _PD["source"]
                    or any(type(v) is not int or v < 0 for v in (*key, errors, age))
                    or type(raw) not in (int, float) or not math.isfinite(raw)):
                return self._fault("PD_FAULT")
            deadline = started + MAX_AGE_S - age / 1000
            if key == self._key:
                # A cached conversion never buys additional time.
                self._deadline = min(self._deadline, deadline)
                if raw >= TRIP_C:
                    return self._fault("OVERTEMP")
                if errors != self._errors or raw != self._raw:
                    return self._fault("PD_FAULT")
                self._expire()
                return
            if self._key and key[1] <= self._key[1]:
                return self._fault("PD_FAULT")  # A delayed conversion cannot renew freshness.
            # SYSTEM can restart and reset its sequence or I2C failure count.
            # The Pi conversion timestamp is monotonic across process restarts.
            self._key, self._errors = key, errors
            self._raw = raw
            self._deadline = deadline
            if self._clock() > self._deadline:
                return self._fault("PD_STALE")
            if raw >= TRIP_C:
                return self._fault("OVERTEMP")
            self._sample_fault = None
            if self._target is not None:
                self._steer()

    def _watchdog(self):
        while not self._closed.wait(0.05):
            with self._lock:
                if self._relay is not None and self._on is None:
                    self._retry_low()
                self._expire()

    def poll_once(self, send_command):
        started = self._clock()
        try:
            reply = send_command(
                machine="PI", subsystem="SYSTEM_THERMAL", command="HEATER_EXCHANGE",
                args={"heater": self.snapshot(), "observed_at": started},
                retries=1, timeout_s=1.0,
            )
            if not reply["success"]:
                raise RuntimeError(reply["message"])
            self.observe(reply["payload"], started)
        except Exception as exc:
            self.observe({}, started)
            logging.warning("[photons/heater] SYSTEM exchange failed: %s", exc)

    def _poll(self, send_command):
        while not self._closed.is_set():
            started = self._clock()
            self.poll_once(send_command)
            # Include the local exchange in the half-second poll period.
            self._closed.wait(max(0.05, EXCHANGE_PERIOD_S - (self._clock() - started)))
