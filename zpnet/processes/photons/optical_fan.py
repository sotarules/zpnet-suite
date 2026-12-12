"""Manual NF-F12 5V PWM on the Pi 4. Kernel PWM and independent GPIO tach."""

from collections import deque
import logging
import os
from pathlib import Path
import subprocess
import threading
import time

from zpnet.shared.pi_pins import OPTICAL_FAN_PWM, OPTICAL_FAN_TACH, request_header_line


PWM_HZ = 25_000
PERIOD_NS = 1_000_000_000 // PWM_HZ
PULSES_PER_REV = 2
NS_PER_MINUTE = 60_000_000_000
MIN_TACH_NS = NS_PER_MINUTE / (PULSES_PER_REV * 1800)  # 20% above the rated 1500 RPM
MAX_AGE_S = 3
TRACE_WINDOWS = 15


class _PwmUnavailable(RuntimeError):
    """Configuration prevented a PWM write. Tach sampling is unaffected."""


def _channel():
    # BCM2711 PWM0 channel 1. Never try the default overlay (GPIO18 is PPS).
    chips = [p for p in Path("/sys/class/pwm").glob("pwmchip*")
             if "fe20c000.pwm" in p.resolve().parts]
    if len(chips) != 1:
        raise _PwmUnavailable("Pi 4 PWM0 unavailable. Check dtoverlay=pwm,pin=13,func=4")
    mux = subprocess.check_output(["pinctrl", "get", str(OPTICAL_FAN_PWM)],
                                  text=True, timeout=1).split()
    if mux[:2] != [f"{OPTICAL_FAN_PWM}:", "a0"]:
        raise _PwmUnavailable("Expected GPIO13 ALT0. Check dtoverlay=pwm,pin=13,func=4")
    return chips[0] / "pwm1"


def _pwm(percent):
    """None only inspects. Leave a stopped fan actively driven at 0% duty."""
    channel = _channel()
    if not channel.exists():
        if percent is None:
            return None
        (channel.parent / "export").write_text("1")
        # Pi OS udev grants gpio group access asynchronously after export.
        for _ in range(50):
            if all(os.access(channel / key, os.W_OK) for key in ("period", "duty_cycle", "enable")):
                break
            time.sleep(0.02)

    def read(key):
        return (channel / key).read_text().strip()

    period = int(read("period"))
    if read("polarity") != "normal" or period not in (0, PERIOD_NS):
        raise _PwmUnavailable("PWM0 channel 1 already has another configuration")
    if percent is None:
        if read("enable") == "0":
            return None
        return int(read("duty_cycle")) * 100 / PERIOD_NS

    if period == 0:
        (channel / "period").write_text(str(PERIOD_NS))
    duty = PERIOD_NS * percent // 100
    (channel / "duty_cycle").write_text(str(duty))
    if read("enable") == "0":
        (channel / "enable").write_text("1")
    actual = int(read("duty_cycle"))
    if read("enable") != "1" or int(read("period")) != PERIOD_NS or actual != duty:
        raise RuntimeError("PWM configuration readback mismatch")
    return actual * 100 / PERIOD_NS


def _tach_line():
    from gpiod.line import Bias, Direction, Edge

    return request_header_line(
        OPTICAL_FAN_TACH, "zpnet-photons-fan",
        dict(direction=Direction.INPUT, bias=Bias.PULL_UP, edge_detection=Edge.FALLING),
        event_buffer_size=256,
    )


def _rpm_from_span(count, span_ns):
    return round(count * NS_PER_MINUTE / (PULSES_PER_REV * span_ns), 1)


def _fit_period(intervals, period):
    """Join split intervals in time order. Each interval contributes at most once."""
    low, high = max(MIN_TACH_NS, period * 0.95), period * 1.05
    pending = span = count = direct = 0
    for interval in intervals:
        pending += interval
        if pending > high:
            pending = interval  # Reacquire after a partial period or missed pulse.
        if low <= pending <= high:
            span += pending
            count += 1
            direct += pending == interval
            pending = 0
    return span, count, direct


def _rpm(events):
    """Estimate the cadence independently in each window of kernel timestamps."""
    if not events:
        return 0
    if len(events) == 1 or events[-1].line_seqno - events[0].line_seqno != len(events) - 1:
        return None
    intervals = [b.timestamp_ns - a.timestamp_ns for a, b in zip(events, events[1:])]
    # Score by time covered. A burst can dominate the edge count in microseconds.
    best = (0, 0)
    for period in set(intervals):
        if period < MIN_TACH_NS:
            continue
        span, count, direct = _fit_period(intervals, period)
        if count == len(intervals):
            return _rpm_from_span(count, span)
        if direct >= 2:  # A single long gap cannot establish a slower cadence.
            best = max(best, (span, count))
    span, count = best
    if span * 2 <= sum(intervals):
        return None
    return _rpm_from_span(count, span)


def _tach_trace(windows):
    """Ordered falling edges. Separate the gap between windows from RPM intervals."""
    rows = []
    previous = None
    for rpm, edges in windows:
        first = edges[0][1] if edges else None
        intervals = [b[1] - a[1] for a, b in zip(edges, edges[1:])]
        raw = 0 if not edges else None
        if intervals and edges[-1][0] - edges[0][0] == len(intervals) and edges[-1][1] > first:
            raw = _rpm_from_span(len(intervals), edges[-1][1] - first)
        rows.append({
            "rpm": rpm, "raw_rpm": raw, "tach_pulses": len(edges),
            "first_seqno": edges[0][0] if edges else None,
            "first_edge_ns": first,
            "gap_ns": first - previous if first is not None and previous is not None else None,
            "intervals_ns": intervals,
        })
        if edges:
            previous = edges[-1][1]
    return rows


class OpticalFan:
    """PHOTONS owns the cooling command independently of the heater and campaigns."""

    def __init__(self):
        self._lock = threading.Lock()
        self._io = threading.Lock()
        self._closed = threading.Event()
        self._worker = None
        self._windows = deque(maxlen=TRACE_WINDOWS)
        self._percent = self._pwm_error = self._tach_error = None
        self._changed = self._sampled = self._rpm = self._pulses = None

    def startup(self):
        self.control()  # Observe retained PWM without changing airflow.
        self._worker = threading.Thread(target=self._monitor, name="fan-tach", daemon=True)
        self._worker.start()

    def close(self):
        # Retain the kernel duty across a PHOTONS restart, including 0%.
        self._closed.set()
        if self._worker:
            self._worker.join(timeout=2)

    def control(self, percent=None, *, trace=0):
        with self._io:
            try:
                duty, error = _pwm(percent), None
            except _PwmUnavailable as exc:
                # No write was attempted. Preserve the independent RPM and its age.
                with self._lock:
                    self._percent, self._pwm_error = None, str(exc)
                return self.snapshot(trace=trace)
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
                duty, error = None, str(exc)
            with self._lock:
                if duty != self._percent or (error and percent is not None):
                    self._changed = time.monotonic()
                    self._sampled = None
                self._percent, self._pwm_error = duty, error
            return self.snapshot(trace=trace)

    def _monitor(self):
        try:
            with _tach_line() as line:
                start = time.monotonic()
                while not self._closed.wait(1):
                    events = []
                    while line.wait_edge_events(0):
                        events.extend(line.read_edge_events())
                    end = time.monotonic()
                    self._observe(start, end, events)
                    start = end
        except Exception as exc:
            logging.error("[photons/fan] Tach unavailable: %s", exc)
            with self._lock:
                self._tach_error = str(exc)
                self._sampled = None

    def _observe(self, start, end, events):
        if end - start > MAX_AGE_S:
            return  # Draining a delayed kernel queue cannot refresh expired RPM.
        rpm = _rpm(events)
        edges = tuple((event.line_seqno, event.timestamp_ns) for event in events)
        with self._lock:
            if self._changed is not None and start < self._changed:
                return  # Discard a window straddling a speed change.
            if start != self._sampled:
                self._windows.clear()  # Duty change or skipped window.
            self._windows.append((rpm, edges))
            self._sampled, self._rpm, self._pulses = end, rpm, len(events)

    def snapshot(self, *, trace=0):
        """Memory only. Do not block fragment receipt on pinctrl or GPIO reads."""
        with self._lock:
            age = None if self._sampled is None else time.monotonic() - self._sampled
            fresh = age is not None and age <= MAX_AGE_S
            if self._tach_error:
                status = "FAULT"
            elif not fresh:
                status = "WAITING" if age is None else "STALE"
            elif self._pulses == 0:
                status = "NO_PULSES"
            else:
                status = "MEASURED" if self._rpm is not None else "INCOMPLETE"
            result = {
                "schema": "PHOTONS_OPTICAL_FAN_V1", "owner": "PI.PHOTONS",
                "pwm_gpio_bcm": OPTICAL_FAN_PWM, "tach_gpio_bcm": OPTICAL_FAN_TACH,
                "pwm_hz": PWM_HZ if self._percent is not None else None,
                "duty_percent": self._percent, "pwm_error": self._pwm_error,
                "tach_status": status,
                "rpm": self._rpm if fresh else None, "tach_error": self._tach_error,
                "tach_pulses": self._pulses if fresh else None,
                "tach_age_ms": None if age is None else int(age * 1000),
            }
            if not trace:
                return result
            windows = list(self._windows)[-trace:] if fresh else []
        result["tach_trace"] = _tach_trace(windows)
        return result
