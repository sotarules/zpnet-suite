"""Pi PHOTONS thermostat. Only live SYSTEM samples may drive the optical pad."""

from contextlib import ExitStack
import logging
import math
from pathlib import Path
import threading
import time

from zpnet.shared.pi_pins import OPTICAL_HEATER_EN
from zpnet.shared.temperature import TEMPERATURE_POLICY


_RTD = TEMPERATURE_POLICY["sources"]["rtd"]
MAX_AGE_S = _RTD["maximum_age_ms"] / 1000
MIN_OFF_S = 30
REHEAT_BELOW_C = 0.05
TRIP_C = 42.0


class HeaterRelay:
    """One exclusive, active-high BCM line on the Pi header. Never claim the fan."""

    def __init__(self):
        import gpiod
        from gpiod.line import Direction, Value

        self._value = Value
        # gpiochip numbers differ across Pi generations. Require a unique
        # header line matching both its Linux name and BCM offset.
        name = f"GPIO{OPTICAL_HEATER_EN}"
        with ExitStack() as stack:
            matches = []
            for path in {p.resolve() for p in Path("/dev").glob("gpiochip*")}:
                chip = stack.enter_context(gpiod.Chip(str(path)))
                if (chip.get_info().num_lines > OPTICAL_HEATER_EN
                        and chip.get_line_info(OPTICAL_HEATER_EN).name == name):
                    matches.append(chip)
            if len(matches) != 1:
                raise RuntimeError(f"Expected one {name} line, found {len(matches)}")
            self._request = matches[0].request_lines(
                consumer="zpnet-photons-heater",
                config={OPTICAL_HEATER_EN: gpiod.LineSettings(
                    direction=Direction.OUTPUT, output_value=Value.INACTIVE)},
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
        self._key = None
        self._errors = None
        self._deadline = 0
        self._raw = None
        self._sample_fault = "RTD_FAULT"

    def startup(self, send_command):
        self.open()
        # A blocked SYSTEM socket must never prevent a stale-sample trip.
        threading.Thread(target=self._watchdog, name="heater-watchdog", daemon=True).start()
        threading.Thread(target=self._poll, args=(send_command,),
                         name="heater-rtd", daemon=True).start()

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
        if status not in ("HEATING", "HOLD"):
            self._target = None
        if self._relay is None:
            return
        on = status == "HEATING"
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
            "gpio_bcm": OPTICAL_HEATER_EN, "status": self._status,
            "armed": self._target is not None, "relay_on": self._on,
            "relay_state_ms": None if self._changed is None else int((self._clock() - self._changed) * 1000),
        }
        if self._target is not None:
            result["target_c"] = self._target
        if self._gpio_error:
            result["error"] = self._gpio_error
        return result

    def snapshot(self):
        with self._lock:
            return self._snapshot()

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
        if self._raw >= self._target:
            self._set("HOLD")
        elif self._on:
            return  # Keep heating through the narrow deadband.
        elif (self._raw <= round(self._target - REHEAT_BELOW_C, 10)
              and self._clock() - self._changed >= MIN_OFF_S):
            self._set("HEATING")
        else:
            self._set("HOLD")

    def target(self, target_c, *, arm=False):
        """Only an explicit START may arm. Edits re-evaluate the latest raw sample."""
        with self._lock:
            if self._closed.is_set() or self._on is None:
                return self._snapshot()
            if arm or self._target is not None:
                if not 15 <= target_c <= 40:
                    self._set("TARGET_RANGE")
                elif self._sample_fault:
                    self._set(self._sample_fault)
                elif self._clock() > self._deadline:
                    self._set("RTD_STALE")
                else:
                    self._target = target_c
                    self._steer()
            return self._snapshot()

    def _fault(self, reason):
        self._sample_fault = reason
        if self._target is not None:
            self._set(reason)

    def _expire(self):
        if self._clock() > self._deadline and not self._sample_fault:
            self._fault("RTD_STALE")

    def observe(self, rtd, started):
        """Account for both SYSTEM's conversion age and our own RPC latency."""
        with self._lock:
            if self._closed.is_set():
                return
            self._expire()  # A new reading cannot conceal a missed deadline.
            if rtd.get("status") == "STALE":
                return self._fault("RTD_STALE")
            raw, age = rtd.get("raw_temperature_c"), rtd.get("age_ms")
            key = (rtd.get("sample_sequence"), rtd.get("sampled_at_ms32"))
            errors = rtd.get("errors")
            if (rtd.get("status") != "OK" or "heater" in rtd
                    or rtd.get("schema") != _RTD["schema"] or rtd.get("source") != _RTD["source"]
                    or any(type(v) is not int or v < 0 for v in (*key, errors, age))
                    or type(raw) not in (int, float) or not math.isfinite(raw)):
                return self._fault("RTD_FAULT")
            deadline = started + MAX_AGE_S - age / 1000
            if key == self._key:
                # A cached conversion never buys additional time.
                self._deadline = min(self._deadline, deadline)
                if raw >= TRIP_C:
                    return self._fault("OVERTEMP")
                if errors != self._errors or raw != self._raw:
                    return self._fault("RTD_FAULT")
                self._expire()
                return
            if self._key and (key[0] <= self._key[0] or errors != self._errors):
                self._fault("RTD_FAULT")  # Sensor restart or missed fault.
            self._key, self._errors = key, errors
            self._raw = raw
            self._deadline = deadline
            if self._clock() > self._deadline:
                return self._fault("RTD_STALE")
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
                machine="PI", subsystem="SYSTEM_RTD", command="HEATER_EXCHANGE",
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
            self.poll_once(send_command)
            self._closed.wait(0.5)
