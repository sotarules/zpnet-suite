"""NOR10 live SYSTEM temperature transport and branch selection.

A Teensy probe starts the input lease before SYSTEM is queried. The producer
latches current and lagged temperatures and the warming weight together at
the first launch of a fragment. Without fresh SYSTEM inputs it holds launches.
A new bridge or a broken sample history uses the provisional NOR9.1 cooling
law while the 180-second synthetic temperature history fills.
"""
from collections import deque
import logging
import math
import threading
import time

from zpnet.shared.photons_voltage import (
    NOR10_ACQUISITION_ID, NOR10_THERMAL_LAG_S, NOR9_RTD_WINDOW_SAMPLES,
    THERMAL_TEMPERATURE_MODEL_ID,
)


# Trend is the change over the same 180 seconds used by the warm formula.
# A small hole in an otherwise live stream can be interpolated. A gap
# longer than two 3-second source leases starts a new history.
_DIRECTION_DEADBAND_C = 0.006
_BLEND_SECONDS = 60
_MAX_SAMPLE_GAP_S = 6


class ThermalDirection:
    """Derive the live warming weight using only fresh SYSTEM observations."""

    def __init__(self):
        self.samples = deque()
        self.sequences = None
        self.lagged = 0.0
        self.warming = False
        self.weight = 0.0

    def observe(self, sample_time, value, sequences):
        elapsed = 0.0
        if self.samples:
            elapsed = sample_time - self.samples[-1][0]
            if sequences == self.sequences:
                # A repeated SYSTEM report cannot advance a blend or its clock.
                return self.lagged, round(1000 * self.weight)
            if (elapsed > _MAX_SAMPLE_GAP_S
                    or any(new < old for new, old in zip(sequences, self.sequences))):
                self.samples.clear()
                self.weight = 0.0
                self.warming = False
            elif elapsed <= 0:
                # Closely spaced conversions can span overlapping RPC time estimates.
                return self.lagged, round(1000 * self.weight)

        self.sequences = sequences
        self.samples.append((sample_time, value))
        target = sample_time - NOR10_THERMAL_LAG_S
        if target < self.samples[0][0]:
            # At weight zero the lagged operand is unused. Use the current live
            # observation until there is an actual bracket at target time.
            self.lagged = value
            return value, 0
        while self.samples[1][0] <= target:
            self.samples.popleft()
        (before, low), (after, high) = self.samples[0], self.samples[1]
        self.lagged = low + (high - low) * ((target - before) / (after - before))

        # The previous direction governed the interval that just elapsed.
        # A new threshold crossing begins its changeover at this sample.
        step = elapsed / _BLEND_SECONDS
        if self.warming:
            self.weight = min(1.0, self.weight + step)
        else:
            self.weight = max(0.0, self.weight - step)
        change = value - self.lagged
        if change > _DIRECTION_DEADBAND_C:
            self.warming = True
        elif change < -_DIRECTION_DEADBAND_C:
            self.warming = False
        return self.lagged, round(1000 * self.weight)


class ThermalBridge:
    def __init__(self, command, system_report):
        self.command = command
        self.system_report = system_report
        self.direction = ThermalDirection()
        self.previous_probe = 0

    def start(self):
        threading.Thread(target=self.run, name="photons-thermal-input", daemon=True).start()

    def rpc(self, command, args=None):
        reply = self.command(machine="TEENSY", subsystem="PHOTONS", command=command,
                             args=args or {}, retries=1, retry_delay_s=0.0)
        if not reply["success"]:
            raise RuntimeError(f"{command}: {reply}")
        return reply["payload"]

    def update(self):
        started = time.monotonic()
        probe = self.rpc("THERMAL_PROBE")
        if probe["status"] != "thermal_probe" or probe["acquisition_id"] != NOR10_ACQUISITION_ID:
            raise ValueError("NOR10 requires matching Teensy acquisition firmware")
        if probe["probe"] <= self.previous_probe:
            self.direction = ThermalDirection()  # Producer reboot (or probe counter wrap).
        self.previous_probe = probe["probe"]
        report = self.system_report()
        temperature, rtd = report["temperature"], report["rtd"]
        if (temperature["model_id"] != THERMAL_TEMPERATURE_MODEL_ID
                or temperature["schema"] != "SYNTHETIC_TEMPERATURE_V1"
                or temperature["source"] != "PI.SYSTEM.TEMPERATURE"):
            raise ValueError("NOR10 requires the frozen SYSTEM synthetic-temperature policy")
        if rtd["schema"] != "PT1000_MAX31865_V1" or rtd["source"] != "TEENSY.SPI1.MAX31865":
            raise ValueError("NOR10 requires SYSTEM MAX31865")
        value, rtd_value, lagged = 0.0, 0.0, 0.0
        weight, lease = 0, 0
        if temperature["status"] == "OK" and rtd["status"] == "OK":
            if rtd["smoothing"]["window_samples"] != NOR9_RTD_WINDOW_SAMPLES:
                raise ValueError("NOR10 requires the frozen 30-sample RTD mean")
            value = float(temperature["temperature_c"])
            rtd_value = float(rtd["temperature_c"])
            ages = (temperature["age_ms"], rtd["age_ms"])
            if (not all(math.isfinite(v) and -100 <= v <= 150 for v in (value, rtd_value))
                    or not all(math.isfinite(a) and a >= 0 for a in ages)):
                raise ValueError("malformed NOR10 temperature observation")
            age = max(ages)
            # Conservative: include all request time, even though SYSTEM's age
            # already includes part of it. Firmware separately charges transit
            # since the probe. Freshness is more important than uninterrupted N.
            lease = max(0, 3000 - math.ceil(age + 1000 * (time.monotonic() - started)))
            if lease:
                components = temperature["components"]
                pi, probe_rtd = components["environment"], components["rtd"]
                sequences = (pi["sample_sequence"], probe_rtd["sample_sequence"])
                # The synthetic changed at its newest contributing sample.
                # Its lease above still expires with the oldest component.
                sample_time = (report["_pi_context_timing"]["monotonic"]
                               - min(pi["age_ms"], probe_rtd["age_ms"]) / 1000)
                lagged, weight = self.direction.observe(sample_time, value, sequences)
            else:
                value = rtd_value = 0.0  # Withdraw the lease without sending expired readings.
        result = self.rpc("THERMAL_UPDATE", {
            "probe": probe["probe"], "lease_ms": lease,
            "temperature_model_id": THERMAL_TEMPERATURE_MODEL_ID,
            "temperature_c": format(value, ".15g"),
            "rtd_temperature_c": format(rtd_value, ".15g"),
            "lagged_temperature_c": format(lagged, ".15g"),
            "warm_weight_permille": weight,
        })
        if result["status"] not in ("thermal_updated", "thermal_hold"):
            raise RuntimeError(f"NOR10 temperature update rejected: {result}")
        return result["status"]

    def run(self):
        previous = None
        while True:
            started = time.monotonic()
            try:
                state = self.update()
            except Exception as exc:
                # Firmware expires its lease independently if transport or
                # SYSTEM fails. This thread never edits acquired statistics.
                state = "thermal_hold: " + str(exc)
            if state != previous:
                logging.info("[photons/nor10] %s", state)
                previous = state
            time.sleep(max(0.05, 1.0 - (time.monotonic() - started)))
