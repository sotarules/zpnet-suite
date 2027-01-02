"""PHOTONS QFI4 paired interrupt timing with independent HIGH1 feedback.

The Teensy owns physical races, admission, GNSS projection, campaign boundaries
and RAW means. The Pi selects the paired LAP model at the live boundary.
"""

from __future__ import annotations

import copy
import gc
import json
from collections import deque
from dataclasses import dataclass
import logging
import math
import queue
import signal
import sys
import threading
import time
from datetime import datetime, timezone
from typing import Any, Dict, List, Optional, Tuple

from psycopg.errors import ForeignKeyViolation, LockNotAvailable

from zpnet.processes.processes import (
    publish,
    send_command,
    server_setup,
)
from zpnet.processes.photons.laser_dac import LaserDac, requested_code
from zpnet.processes.photons.servo import High1Servo, _save as _save_photons_setting
from zpnet.processes.photons import checkpoint as checkpoint_io, nor12r, nor14_alpha, nor15
from zpnet.processes.photons.nor14_auto import Automatic, DEFAULT_SEED
from zpnet.processes.photons.lap_scatter import LapScatter, lap_scatter_identity
from zpnet.processes.photons.persistence_queue import PersistenceQueue
from zpnet.shared.constants import ZPNET_ROOT, Payload
from zpnet.shared.db import DatabaseContentionRetry, DatabaseWorkerSession, open_db, truncate_campaign_tables
from zpnet.shared.logger import setup_logging
from zpnet.shared.temperature import OPTICAL_TEMPERATURE_SOURCE
from zpnet.shared.temperature_monitor import (
    TemperatureTarget, live_temperature, new_campaign_temperature, next_campaign_temperature,
)
from zpnet.shared.photons_voltage import (
    NOR11_ACQUISITION_ID, NOR11_MODEL, QFI4_ACQUISITION_ID,
    voltage_coefficients, voltage_coefficient_fields,
    pd_sample_moments as _pd_sample_moments, pd_low_statistics as _pd_low_statistics,
)


# ======================================================================
# PHOTONS: LAP acquisition and physical sensor identities
# ======================================================================

_laser_dac = LaserDac()  # Pi SMBus2; construction performs no hardware I/O.

# Wire identities, not a model selector. The producer stays RAW.
ACTIVE_LAP_MODEL = NOR11_MODEL
ACQUISITION_ID = QFI4_ACQUISITION_ID
PHOTONS_MEASUREMENT_SCHEMA = "PI_PHOTONS_MEASUREMENT_V1"
THERMAL_SENSOR_PATHS = {
    "pi": (("environment", "pi"), "PI.I2C1.BME280.0x76"),
    "pd": (("environment", "pd"), "PI.I2C1.BME280.0x77"),
    "out": (("environment", "out"), "PI.I2C2.BME280.0x77"),
    "rtd": (("rtd",), "TEENSY.SPI1.MAX31865"),
}
THERMAL_FEATURE_POLICY = {
    "sources": {name: {"path": list(path), "source": source,
                       "value": "raw_temperature_c"}
                for name, (path, source) in THERMAL_SENSOR_PATHS.items()},
    "maximum_sample_age_ms": 3000,
    "maximum_context_delay_ms": 1500,
    "maximum_context_round_trip_ms": 500,
    "maximum_gap_seconds": 3,
    "ema_seconds": [30, 120, 600],
    "warmup_time_constants": 5,
    "integration": "CAUSAL_ENDPOINT_EMA_ACTUAL_SAMPLE_INTERVAL",
}


THERMAL_FEATURE_ID = "PHOTONS_THERMAL_FEATURES_V1"


def model_semantics(model):
    """Return the mathematical correction identity, not the observed voltage."""
    if isinstance(model, dict) and model.get("schema") == "PHOTONS_VOLTAGE_NORMALIZATION_V1":
        return {key: copy.deepcopy(model[key]) for key in
                ("schema", "normalization_id", "application",
                 *voltage_coefficient_fields(model["normalization_id"]))}
    if not isinstance(model, dict) or not model.get("terms"):
        return None
    return {key: copy.deepcopy(model[key]) for key in
            ("application", "terms", "reference", "domain",
             "acquisition_signature", "feature_policy")}


def timestamp(value):
    value = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if value.tzinfo is None:
        raise ValueError("PHOTONS timestamps require a timezone")
    return value.timestamp()


def acquisition_signature(state):
    """Model domain excludes campaign, location, temperature values and time."""
    photons = state["photons"]
    return {
        "acquisition_id": photons["stats"]["acquisition_id"],
        "race": {key: photons["race"].get(key) for key in (
            "schema", "cadence_ns", "pulse_ns", "capture_gate", "capture_min_ns",
            "capture_max_ns", "launch_bracket_max_cycles", "flight_interpretation",
            "launch_timing_policy")},
        "core": {key: photons["core"].get(key) for key in (
            "algorithm", "minimum_count", "minimum_radius_cycles", "mad_multiplier",
            "minimum_retained_pct")},
    }


def _aligned_temperature_context(timing):
    return (0 <= timing["context_after_ingress_ms"] <= THERMAL_FEATURE_POLICY["maximum_context_delay_ms"]
            and 0 <= timing["round_trip_ms"] <= THERMAL_FEATURE_POLICY["maximum_context_round_trip_ms"])


class ThermalHistory:
    """Bounded causal state, keyed by physical source rather than display label."""

    def __init__(self):
        self.previous = None
        self.sensors = {}

    def checkpoint(self):
        return {"previous": copy.deepcopy(self.previous),
                "sensors": copy.deepcopy(self.sensors)}

    def restore(self, checkpoint):
        self.previous = copy.deepcopy(checkpoint["previous"])
        self.sensors = copy.deepcopy(checkpoint["sensors"])

    def observe(self, state):
        timing = state["context_timing"]
        now = timestamp(timing["context_at_utc"])
        received = timestamp(timing["fragment_received_at_utc"])
        cursor = {"sequence": state["sequence"], "received_at": received}
        previous_cursor = self.previous
        gap = (previous_cursor is not None and
               (state["sequence"] != previous_cursor["sequence"] + 1
                or not 0 < received - previous_cursor["received_at"] <=
                THERMAL_FEATURE_POLICY["maximum_gap_seconds"]))
        self.previous = cursor
        values, witnesses = {}, {}
        if not _aligned_temperature_context(timing):
            # Keep the last mathematical state. Its timestamps will expose the
            # observation gap when an aligned physical sample next arrives.
            return {"feature_id": THERMAL_FEATURE_ID, "values": {}, "sensors": {},
                    "status": "CONTEXT_TOO_LATE"}

        for name, (path, source) in THERMAL_SENSOR_PATHS.items():
            item = state
            for part in path:
                item = item.get(part, {})
            status = item.get("status", "NOT_RECORDED")
            if status != "OK":
                witnesses[name] = {"status": status}
                continue
            age = item["age_ms"]
            value = item["raw_temperature_c"]
            if age < 0 or not math.isfinite(value):
                raise ValueError(f"malformed PHOTONS temperature: {name}")
            if age + timing["round_trip_ms"] > THERMAL_FEATURE_POLICY["maximum_sample_age_ms"]:
                witnesses[name] = {"status": "STALE", "age_ms": age}
                continue
            if name == "rtd":
                # RTD sample counters are boot-relative. The restored producer's
                # generation distinguishes a new conversion from a prior boot's
                # numerically identical key. JSON lists retain their type across
                # serialization, unlike the former tuple-only transient state.
                key = [state["photons"]["recovery"]["generation"],
                       item["sample_sequence"], item["sampled_at_ms32"]]
                sample_time = now - age / 1000
            else:
                key = item["sampled_at_utc"]
                sample_time = timestamp(key)
            previous = self.sensors.get(source)
            if previous is not None and key == previous["key"]:
                if value != previous["value"]:
                    raise ValueError("one thermal sample identity has two temperatures")
                current = previous
                sample_time = current["time"]
            else:
                dt = sample_time - previous["time"] if previous is not None else 0
                if previous is None:
                    current = {"start": sample_time, "coverage_start": sample_time,
                               "ema": {str(tau): value for tau in THERMAL_FEATURE_POLICY["ema_seconds"]},
                               "gap_count": 0}
                elif gap or not 0 < dt <= THERMAL_FEATURE_POLICY["maximum_gap_seconds"]:
                    # Restoring memory and knowing the unobserved thermal path
                    # are different claims. Preserve each exact EMA, but do not
                    # invent an integral over the missing interval or advertise
                    # a lag feature as mature until fresh coverage warrants it.
                    current = copy.deepcopy(previous)
                    current.pop("rate", None)
                    current["coverage_start"] = sample_time
                    current["gap_count"] += 1
                else:
                    current = {"start": previous["start"],
                               "coverage_start": previous["coverage_start"],
                               "gap_count": previous["gap_count"],
                               "rate": (value - previous["value"]) / dt,
                               "ema": {tau: old + (-math.expm1(-dt / int(tau))) * (value - old)
                                       for tau, old in previous["ema"].items()}}
                current.update(key=key, time=sample_time, value=value)
                self.sensors[source] = current
            span = sample_time - current["coverage_start"]
            values[f"{name}.temperature_c"] = value
            if "rate" in current:
                values[f"{name}.rate_c_per_s"] = current["rate"]
            for tau, average in current["ema"].items():
                if span >= THERMAL_FEATURE_POLICY["warmup_time_constants"] * int(tau):
                    values[f"{name}.lag_{tau}_c"] = value - average
            witnesses[name] = {"status": "OK", "source": source, "age_ms": age,
                               "history_seconds": span, "gap_count": current["gap_count"],
                               "sample_key": copy.deepcopy(key), "raw_temperature_c": value}
        return {"feature_id": THERMAL_FEATURE_ID, "values": values, "sensors": witnesses,
                "status": "RECORDED"}


def _flight_witness(state):
    """Check the producer's one-second LAP population before ingest or recovery."""
    photons = state["photons"]
    if photons["stats"]["acquisition_id"] != ACQUISITION_ID:
        raise ValueError("PHOTONS acquisition identity does not match this Pi build")
    firmware = photons["voltage_normalization"]
    if firmware["model_id"] != ACTIVE_LAP_MODEL:
        raise ValueError(f"PHOTONS requires the {ACTIVE_LAP_MODEL} flight model")
    voltage_coefficients(firmware)  # Includes frozen RAW metadata and application.
    raw, published = firmware["raw_flight_ns"], firmware["published_flight_ns"]
    if firmware["adjustment_ns"] != 0 or published != raw:
        raise ValueError("RAW acquisition must preserve the measured flight population exactly")
    core = photons["core"]
    if core["sequence"] != state["sequence"] or core["retained_count"] != raw["n"]:
        raise ValueError("PHOTONS flight population differs from retained races")
    if published != photons["race"]["flight_ns"]:
        raise ValueError("PHOTONS published flight differs from the RAW witness")
    if raw["n"]:
        # The producer serializes retained_mean_cycles to nine decimal places.
        measured = core["retained_mean_cycles"] * 1_000_000_000 / core["dwt_cycles_per_second"]
        if not math.isclose(raw["mean"], measured, rel_tol=0.0, abs_tol=2e-9):
            raise ValueError("PHOTONS raw LAP differs from retained cycles")
        if not all(math.isfinite(raw[k]) for k in ("min", "mean", "max", "m2", "stddev", "stderr")):
            raise ValueError("PHOTONS requires finite raw flight times")
    return firmware


class Normalizer:
    def __init__(self):
        self.history = ThermalHistory()

    def checkpoint(self):
        """Called by the state owner at the same boundary as all other populations."""
        return self.history.checkpoint()

    def restore(self, checkpoint):
        self.history = ThermalHistory()
        if checkpoint is not None:
            self.history.restore(checkpoint)
        # A legacy canonical row records feature outputs, not every immature
        # EMA. Do not guess that missing internal state from rounded outputs.

    def measure(self, state):
        firmware = _flight_witness(state)
        raw = firmware["raw_flight_ns"]
        return {
            "schema": PHOTONS_MEASUREMENT_SCHEMA, "authority": "TEENSY.PHOTONS",
            "acquisition_id": ACQUISITION_ID, "acquisition_signature": acquisition_signature(state),
            "thermal": self.history.observe(state),
            "normalization_id": ACTIVE_LAP_MODEL,
            "raw_flight_ns": copy.deepcopy(raw),
            "normalized_flight_ns": copy.deepcopy(raw) if raw["n"] else None,
            "correction_ns": 0.0 if raw["n"] else None,
            "status": "FIRMWARE_RAW" if raw["n"] else "NO_ACCEPTED_RACES",
        }

# ======================================================================
# PHOTONS: Stability populations
# ======================================================================

STABILITY_SCHEMA = "PI_PHOTONS_STABILITY_V1"
STABILITY_WINDOWS = (60, 600, 3600, 14400, 28800, 86400)
TIMING_GAP_SECONDS = 3.0


def _time(value):
    return datetime.fromisoformat(str(value).replace("Z", "+00:00")).timestamp()


def _population():
    return {
        "n": 0, "mean_ns": 0.0, "m2_ns2": 0.0,
        "minimum_ns": None, "maximum_ns": None,
        "previous_index": None, "previous_mean_ns": None,
        "last_completed_index": None,
        "allan_pairs": 0, "allan_sum_sq_ns2": 0.0,
        "x_mean": 0.0, "sxx": 0.0, "sxy": 0.0,
    }


def _window(seconds):
    return {
        "seconds": seconds, "open": None,
        "raw": _population(), "normalized": _population(),
        "discarded_partial_blocks": 0,
    }


def _append(pop, index, mean):
    n = pop["n"] + 1
    dy = mean - pop["mean_ns"]
    updated_mean = pop["mean_ns"] + dy / n
    pop["m2_ns2"] += dy * (mean - updated_mean)
    pop["mean_ns"] = updated_mean
    pop["minimum_ns"] = mean if pop["minimum_ns"] is None else min(pop["minimum_ns"], mean)
    pop["maximum_ns"] = mean if pop["maximum_ns"] is None else max(pop["maximum_ns"], mean)
    # Online covariance between exact campaign-aligned block index and its mean.
    dx = index - pop["x_mean"]
    new_x = pop["x_mean"] + dx / n
    pop["sxx"] += dx * (index - new_x)
    pop["sxy"] += dx * (mean - updated_mean)
    pop["x_mean"] = new_x
    if pop["previous_index"] is not None and index == pop["previous_index"] + 1:
        pop["allan_pairs"] += 1
        pop["allan_sum_sq_ns2"] += (mean - pop["previous_mean_ns"]) ** 2
    pop["previous_index"] = index
    pop["previous_mean_ns"] = mean
    pop["last_completed_index"] = index
    pop["last_completed_mean_ns"] = mean
    pop["n"] = n


def _window_summary(window):
    result = {"seconds": window["seconds"],
              "discarded_partial_blocks": window["discarded_partial_blocks"]}
    opened = window["open"]
    for name in ("raw", "normalized", "applied"):
        if name not in window:
            continue
        pop = window[name]
        n = pop["n"]
        active_n = opened[name + "_n"] if opened is not None else 0
        active_mean = opened[name + "_mean_ns"] if active_n else None
        result[name] = {
            "block_count": n,
            "current_block_mean_ns": active_mean,
            "current_block_observed_seconds": (opened[name + "_slots"] if name == "applied"
                                                else opened["slots"]) if opened else 0,
            "current_block_accepted_races": active_n,
            "completed_mean_ns": pop["mean_ns"] if n else None,
            "latest_completed_mean_ns": pop.get("last_completed_mean_ns", pop["previous_mean_ns"]),
            "last_completed_start_second": (pop["last_completed_index"] * window["seconds"] + 1
                                            if pop["last_completed_index"] is not None else None),
            "last_completed_end_second": ((pop["last_completed_index"] + 1) * window["seconds"]
                                          if pop["last_completed_index"] is not None else None),
            "block_sd_ps": (1000.0 * math.sqrt(max(0.0, pop["m2_ns2"] / (n - 1)))
                            if n > 1 else None),
            "allan_ps": (1000.0 * math.sqrt(pop["allan_sum_sq_ns2"] / (2 * pop["allan_pairs"]))
                         if pop["allan_pairs"] else None),
            "trend_ps_per_hour": (1000.0 * 3600.0 * pop["sxy"] / (pop["sxx"] * window["seconds"])
                                  if n >= 3 and pop["sxx"] > 0 else None),
            "uncertainty_ps": None,  # Correlation-aware campaign uncertainty not yet established.
        }
    return result


def _add_second(open_block, name, flight):
    if not isinstance(flight, dict) or flight.get("n", 0) == 0:
        return
    n = int(flight["n"])
    value = float(flight["mean"])
    if n <= 0 or not math.isfinite(value):
        raise ValueError("PHOTONS stability requires finite positive-count mean")
    prior = open_block[name + "_n"]
    total = prior + n
    open_block[name + "_mean_ns"] += (value - open_block[name + "_mean_ns"]) * n / total
    open_block[name + "_n"] = total
    open_block[name + "_slots"] += 1


class StabilityAccumulator:
    """Single state-worker owner; carry last committed snapshot across Pi restart."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._state = {"schema": STABILITY_SCHEMA, "sequence": None, "published_at_utc": None,
                       "campaign_id": None, "campaign": None, "public_count": None,
                       "acquisition_id": None, "normalization_id": None,
                       "gap_count": 0,
                       "normalization_policy": None, "normalization_changes": 0,
                       "elapsed_pause_count": 0, "elapsed_pause_seconds": 0.0,
                       "windows": {str(s): _window(s) for s in STABILITY_WINDOWS}}

    def checkpoint(self):
        return copy.deepcopy(self._state)

    def restore(self, canonical):
        """Assign the saved Welfords, open blocks, covariance and adjacency state."""
        self.reset()
        if canonical is None:
            return
        model = canonical.get("normalization")
        policy = model_semantics(model)
        name = (model.get("normalization_id") or model.get("calibration_basis")) if policy else None
        if "nor12r" in canonical:
            name = canonical["nor12r"].get("model", "NOR12R")
            policy = {"schema": canonical["nor12r"]["schema"]}
            if name == nor12r.HIGH1_MODEL:
                policy["axis"] = "high1"
        existing = canonical.get("stability")
        if existing is not None:
            self._state = copy.deepcopy(existing["checkpoint"])
            # Legacy checkpoints retained a history-fullness label. The
            # underlying observed blocks and discontinuities are the evidence.
            self._state.pop("complete_from_start", None)
            self._state["normalization_id"] = name
            self._state["normalization_policy"] = policy
            self._state.setdefault("normalization_changes", 0)
            self._state.setdefault("elapsed_pause_count", 0)
            self._state.setdefault("elapsed_pause_seconds", 0.0)
            if policy is None:
                # Older uncalibrated rows stored a fabricated zero-offset
                # normalized copy. Remove only that derivative population;
                # preserve every raw block, gap, cursor and campaign boundary.
                for window in self._state["windows"].values():
                    window["normalized"] = _population()
                    if window["open"] is not None:
                        window["open"].update(normalized_n=0, normalized_mean_ns=0.0,
                                              normalized_slots=0)
            return
        # A pre-feature row never stored these populations. Preserve its cursor
        # without claiming that the new calculator witnessed earlier blocks.
        campaign = canonical.get("campaign") or {}
        self._state.update(sequence=canonical["sequence"],
                           published_at_utc=canonical["published_at_utc"],
                           campaign_id=campaign.get("campaign_id"),
                           campaign=campaign.get("campaign"),
                           public_count=campaign.get("public_count"),
                           acquisition_id=canonical["measurement"]["acquisition_id"],
                           normalization_id=name,
                           normalization_policy=policy)

    def _new_epoch(self, campaign, measurement):
        self.reset()
        self._state.update({
            "campaign_id": campaign["campaign_id"], "campaign": campaign["campaign"],
            "acquisition_id": measurement["acquisition_id"],
            "normalization_id": measurement.get("normalization_id"),
            "gap_count": 0,  # A new campaign/model epoch has its own gap ledger.
        })

    def ingest(self, photons):
        # Rejected input must not partially advance the live checkpoint. The
        # state worker only publishes a returned result after this transaction.
        before = self._state
        self._state = copy.deepcopy(before)
        try:
            return self._ingest(photons)
        except Exception:
            self._state = before
            raise

    def _ingest(self, photons):
        s = self._state
        sequence = int(photons["sequence"])
        measurement = photons["measurement"]
        if "nor12r" in photons:
            measurement = {**measurement, "normalization_id": photons["nor12r"].get("model", "NOR12R"),
                           "normalized_flight_ns": photons["nor12r"]["normalized_flight_ns"]}
        campaign = photons.get("campaign") or {}
        stamp = photons["published_at_utc"]
        if s["sequence"] is not None and sequence <= s["sequence"]:
            raise ValueError("PHOTONS stability sequence did not advance")

        campaign_id = campaign.get("campaign_id")
        public_count = campaign.get("public_count")
        if campaign_id is None:
            # No campaign owns the current observation; avoid reusing a completed
            # campaign's partial block in an unrelated future START.
            self.reset()
            s = self._state
            s.update({"sequence": sequence, "published_at_utc": stamp,
                      "acquisition_id": measurement["acquisition_id"],
                      "normalization_id": measurement.get("normalization_id")})
            return self._surface()

        if not isinstance(public_count, int) or public_count <= 0:
            raise ValueError("PHOTONS stability requires positive campaign public_count")
        policy = ({"schema": photons["nor12r"]["schema"]} if "nor12r" in photons
                  else model_semantics(photons.get("normalization")))
        if (photons.get("nor12r") or {}).get("model") == nor12r.HIGH1_MODEL:
            policy["axis"] = "high1"
        fresh = (s["campaign_id"] != campaign_id
                 or s["acquisition_id"] != measurement["acquisition_id"])
        if fresh:
            self._new_epoch(campaign, measurement)
            s = self._state
        else:
            prior_public = s["public_count"]
            consistent = (prior_public is not None
                          and public_count == prior_public + 1
                          and (s["sequence"] is None or sequence == s["sequence"] + 1))
            if s["published_at_utc"] is not None:
                elapsed = _time(stamp) - _time(s["published_at_utc"])
                if elapsed > TIMING_GAP_SECONDS:
                    s["elapsed_pause_count"] += 1
                    s["elapsed_pause_seconds"] += elapsed - 1.0
            if not consistent:
                s["gap_count"] += 1
                for window in s["windows"].values():
                    if window["open"] is not None:
                        window["discarded_partial_blocks"] += 1
                    window["open"] = None
                    for name in ("raw", "normalized"):
                        window[name]["previous_index"] = None
                        window[name]["previous_mean_ns"] = None

        if s["sequence"] is not None and s["normalization_policy"] != policy:
            # A model deployment/removal is not permission to destroy raw
            # populations; only derived normalized blocks change epochs.
            for window in s["windows"].values():
                window["normalized"] = _population()
                window.pop("applied", None)
                if window["open"] is not None:
                    window["open"].update(normalized_n=0, normalized_mean_ns=0.0,
                                          normalized_slots=0)
            s["normalization_changes"] += 1
        s["normalization_policy"] = policy
        s["normalization_id"] = measurement.get("normalization_id")

        raw = measurement["raw_flight_ns"]
        normalized = measurement["normalized_flight_ns"]
        is_q = (photons.get("nor12r") or {}).get("schema") == nor12r.Q_SCHEMA
        for seconds in STABILITY_WINDOWS:
            window = s["windows"][str(seconds)]
            index = (public_count - 1) // seconds
            position = (public_count - 1) % seconds + 1
            opened = window["open"]
            if opened is None or opened["index"] != index:
                if opened is not None:
                    window["discarded_partial_blocks"] += 1
                    for name in ("raw", "normalized"):
                        window[name]["previous_index"] = None
                        window[name]["previous_mean_ns"] = None
                opened = {"index": index, "slots": 0,
                          "first_position": position,
                          "raw_n": 0, "raw_mean_ns": 0.0, "raw_slots": 0,
                          "normalized_n": 0, "normalized_mean_ns": 0.0,
                          "normalized_slots": 0}
                window["open"] = opened
            opened["slots"] += 1
            _add_second(opened, "raw", raw)
            _add_second(opened, "normalized", normalized)
            if is_q:
                # Only a complete block of calibrated seconds can enter the
                # separate trend/Allan series used for science comparisons.
                if "applied" not in window:
                    window["applied"] = _population()
                if "applied_slots" not in opened:
                    opened.update(applied_n=0, applied_mean_ns=0., applied_slots=0)
                if photons["nor12r"]["source"] == "APPLIED":
                    _add_second(opened, "applied", normalized)
            if position == seconds:
                complete = (opened["first_position"] == 1 and opened["slots"] == seconds)
                if complete and opened["raw_slots"] == seconds:
                    _append(window["raw"], index, opened["raw_mean_ns"])
                else:
                    window["raw"]["previous_index"] = None
                    window["raw"]["previous_mean_ns"] = None
                if complete and opened["normalized_slots"] == seconds:
                    _append(window["normalized"], index, opened["normalized_mean_ns"])
                else:
                    window["normalized"]["previous_index"] = None
                    window["normalized"]["previous_mean_ns"] = None
                if is_q:
                    if complete and opened["applied_slots"] == seconds:
                        _append(window["applied"], index, opened["applied_mean_ns"])
                    else:
                        window["applied"]["previous_index"] = None
                        window["applied"]["previous_mean_ns"] = None
                if not complete or opened["raw_slots"] != seconds:
                    window["discarded_partial_blocks"] += 1
                window["open"] = None

        s.update({"sequence": sequence, "published_at_utc": stamp,
                  "public_count": public_count})
        return self._surface()

    def _surface(self):
        s = self._state
        return {"schema": STABILITY_SCHEMA, "status": ("ACTIVE" if s["campaign_id"] else "NO_CAMPAIGN"),
                "campaign": s["campaign"], "campaign_id": s["campaign_id"],
                "gap_count": s["gap_count"],
                "time_basis": "OBSERVED_PRODUCER_SECONDS",
                "elapsed_pause_count": s["elapsed_pause_count"],
                "elapsed_pause_seconds": s["elapsed_pause_seconds"],
                "normalization_changes": s["normalization_changes"],
                "uncertainty_status": "NOT_ESTABLISHED_CORRELATED_DRIFT",
                "windows": {key: _window_summary(window) for key, window in s["windows"].items()},
                "checkpoint": copy.deepcopy(s)}

# ======================================================================
# PHOTONS: Temperature / applied-ADJ populations and JSON continuation
# ======================================================================

TEMPERATURE_STATS_SCHEMA = "PI_PHOTONS_TEMPERATURE_STATS_V1"
# HIGH1, LOW1, Q and BME pressure use the same one-second and minute rings as TEMP.
# They are readouts, not inputs to the thermal model or campaign Welfords.
TEMPERATURE_SENSORS = (*THERMAL_SENSOR_PATHS, "adjustment")
RAW_ADJUSTMENT_SOURCE = "TEENSY.PHOTONS.ADJ." + ACTIVE_LAP_MODEL
LEGACY_ADJUSTMENT_SOURCE = "PI.PHOTONS.NOR12R.ADJ." + ACTIVE_LAP_MODEL
ADJUSTMENT_SOURCE = "PI.PHOTONS.ADJ." + ACTIVE_LAP_MODEL
PRESSURE_LANES = {f"pressure_{key}": key for key in ("pi", "pd", "out")}
READOUT_SOURCES = {
    "high1": "TEENSY.PHOTONS.PD_OUT.HIGH1",
    "low1": "TEENSY.PHOTONS.PD_OUT.LOW1.PRELAUNCH_MEDIAN3_V1",
    **{lane: THERMAL_SENSOR_PATHS[key][1] + ".pressure_hpa"
       for lane, key in PRESSURE_LANES.items()},
    "q": "PI.PHOTONS.Q1.INGRESS_THRESHOLD_V1",
}
ROLLING_SENSORS = (*TEMPERATURE_SENSORS, *READOUT_SOURCES)
SENSOR_UNITS = {**dict.fromkeys(THERMAL_SENSOR_PATHS, "C"),
                "adjustment": "ns", "high1": "mV", "low1": "mV", "q": "q",
                **dict.fromkeys(PRESSURE_LANES, "hPa")}
SUM_KEYS = {"ns": "sum_femtosecond", "mV": "sum_nanovolt",
            "hPa": "sum_micro_hpa", "C": "sum_microdegree_c", "q": "sum_micro_q"}
TEMPERATURE_WINDOWS = (60, 600, 3600, 28800, 86400)
SHORT_LIMIT = 600
MINUTE_LIMIT = 1440
TEMPERATURE_SCALE = 1_000_000
MISSING = -(1 << 31)


def _sensor_sources(*, rolling=False):
    return {**{name: source for name, (_path, source) in THERMAL_SENSOR_PATHS.items()},
            "adjustment": ADJUSTMENT_SOURCE, **(READOUT_SOURCES if rolling else {})}


def _current_names(values, saved_sources=None, *, rolling=False, missing=None):
    """Project durable hardware identity onto today's readout names.

    Old images precede the explicit source map. Their four physical lanes are
    known: the sole rename was I2C2/0x77, formerly OTDR and now OUT. New images
    always carry the map, so subsequent label changes need no new migration.
    """
    if saved_sources is None:
        saved_sources = {"pi": "PI.I2C1.BME280.0x76",
                         "pd": "PI.I2C1.BME280.0x77",
                         "out" if "out" in values else "otdr": "PI.I2C2.BME280.0x77",
                         "rtd": "TEENSY.SPI1.MAX31865"}
    current = _sensor_sources(rolling=rolling)
    # This diagnostic is the actual applied addition through time. Neither
    # its history nor a prior model's zero offsets enter B's LAP population.
    if saved_sources.get("adjustment") in (RAW_ADJUSTMENT_SOURCE, LEGACY_ADJUSTMENT_SOURCE):
        saved_sources = {**saved_sources, "adjustment": ADJUSTMENT_SOURCE}
    by_source = {source: values[name] for name, source in saved_sources.items()
                 if source in current.values()}
    # Older rings may lack pressure, HIGH1 or LOW1. Never backfill
    # a missing lane with zero or a sample from another instrument.
    by_source.setdefault(ADJUSTMENT_SOURCE, missing)
    if rolling:
        for source in READOUT_SOURCES.values():
            by_source.setdefault(source, missing)
    return {name: copy.deepcopy(by_source[source]) for name, source in current.items()}


def _sum_key(name):
    return SUM_KEYS[SENSOR_UNITS[name]]


def _mean_key(name):
    return "mean_" + SENSOR_UNITS[name].lower()


def _sd_key(name):
    return "sd_" + SENSOR_UNITS[name].lower()


# The outgoing minute of a sliding window needs individual readings.
# Keep each sealed minute immutable across savepoints and queued snapshots.
# Persist its detail ONCE, in the same transaction as the singleton which
# references it. A slot is reusable only after its last second expires.
def _minute_key(index):
    return f"PHOTONS_MIN_{index % MINUTE_LIMIT:04d}"


def _minute_digest(detail):
    import hashlib
    return hashlib.sha256(detail.encode("ascii")).hexdigest()


def _prepare_queued_minute_edges(image):
    """Trim only the detached queue image, never the live or standalone checkpoint.

    The FIFO writer stores detail only on the sealing update. Older detail
    already belongs to an earlier transaction (possibly still in this FIFO).
    Keep the same digest, slot, totals and seal identity on every row.
    """
    for minute in image.get("minutes", ()):
        if "detail" in minute and minute["sealed_at"] != image["update_count"]:
            del minute["detail"]


def _store_minute_edges(cur, image):
    """Detach detail from the private persistence copy, never the live ring."""
    for minute in image.get("minutes", ()):
        detail = minute.pop("detail", None)
        if detail is not None and minute["sealed_at"] == image["update_count"]:
            key = _minute_key(minute["index"])
            cur.execute("UPDATE config SET payload = %s::jsonb WHERE config_key = %s",
                        (detail, key))
            if cur.rowcount == 0:
                cur.execute("INSERT INTO config (config_key, payload) VALUES (%s, %s::jsonb)",
                            (key, detail))


def _load_minute_edges(minutes):
    # Old checkpoints have only whole-minute totals. Standalone snapshots
    # already contain their detail. Only a durable restart needs this read.
    pending = {_minute_key(m["index"]): m for m in minutes
               if "digest" in m and "detail" not in m}
    if not pending:
        return
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        # A full day exceeds a million readings. Read text and verify the
        # sealed form directly instead of decoding and copying every value.
        cur.execute("SELECT config_key, payload::text AS payload FROM config WHERE config_key = ANY(%s)",
                    (list(pending),))
        for row in cur.fetchall():
            minute = pending.pop(row["config_key"])
            # The minute is arrays of fixed sensor names and integers only.
            # Remove jsonb's separator padding. If formatting differs, use
            # the original JSON canonicalization and require the same digest.
            detail = row["payload"].replace(", ", ",")
            if _minute_digest(detail) != minute["digest"]:
                detail = json.dumps(json.loads(row["payload"]), separators=(",", ":"))
                if _minute_digest(detail) != minute["digest"]:
                    raise ValueError("PHOTONS rolling minute does not match checkpoint")
            minute["detail"] = detail
    if pending:
        raise ValueError("PHOTONS rolling minute missing from checkpoint")


def _edge_fields(minute):
    return {key: minute[key] for key in ("sealed_at", "digest", "detail") if key in minute}


def _minute_json(minute, sensors=ROLLING_SENSORS):
    if minute is None:
        return None
    return {**_edge_fields(minute), "index": minute["index"], "slots": minute["slots"],
            "gaps": minute["gaps"],
            "sensors": {name: {"n": minute["counts"][i],
                               _sum_key(name): minute["sums"][i]}
                        for i, name in enumerate(sensors)}}


def _minute_from_json(minute, sources):
    if minute is None:
        return None
    values = _current_names(minute["sensors"], sources, rolling=True)
    return {**_edge_fields(minute), "index": minute["index"], "slots": minute["slots"],
            "gaps": minute["gaps"],
            "counts": [values[k]["n"] if values[k] is not None else 0 for k in ROLLING_SENSORS],
            "sums": [values[k][_sum_key(k)] if values[k] is not None else 0 for k in ROLLING_SENSORS]}


def _read_legacy_rolling(image):
    """Read-only bridge for already committed pre-JSON temperature images.

    This is the old fixed layout, not a second checkpoint writer. Read every
    retained entry once, discard the old packaging, and subsequently persist
    only the named JSON fields returned here. No historical SQL is involved.
    """
    import base64
    import struct
    import zlib

    second = struct.Struct("<qqB4i")
    minute = struct.Struct("<qBB4B4q")
    header = struct.Struct("<III")
    raw = zlib.decompress(base64.b64decode(image["image"]))
    ns, nm, no = header.unpack_from(raw)
    offset = header.size
    seconds = []
    for _ in range(ns):
        sequence, update_count, gap, *values = second.unpack_from(raw, offset)
        offset += second.size
        seconds.append({"sequence": sequence, "update_count": update_count,
                        "gap": bool(gap), "temperature_c": _rolling_values(values)})
    minutes = []
    for _ in range(nm + no):
        index, slots, gaps, *values = minute.unpack_from(raw, offset)
        offset += minute.size
        minutes.append(_minute_json({"index": index, "slots": slots, "gaps": gaps,
                                     "counts": values[:4], "sums": values[4:]},
                                    sensors=tuple(THERMAL_SENSOR_PATHS)))
    # Ordinary unpacking detects short input. An extra suffix is also an
    # implementation-integrity error, not permission to reset the populations.
    if offset != len(raw):
        raise RuntimeError("legacy temperature image has unconsumed bytes")
    return {"sequence": image["sequence"], "update_count": image["update_count"],
            "reset_count": image["reset_count"],
            "sensor_sources": {name: source for name, source in _sensor_sources().items()
                               if name in THERMAL_SENSOR_PATHS},
            "seconds": seconds, "minutes": minutes[:nm],
            "open_minute": minutes[nm] if no else None,
            "short_population": _current_names(image["short_population"], missing=_empty()),
            "short_gaps": image["short_gaps"]}


def _quantized(values):
    out = []
    for name in ROLLING_SENSORS:
        value = values[name]
        if value is None:
            out.append(MISSING)
            continue
        q = round(float(value) * TEMPERATURE_SCALE)
        bits = 64 if name in ("adjustment", "high1", "low1") else 32
        if q == MISSING or not -(1 << (bits - 1)) < q <= (1 << (bits - 1)) - 1:
            raise ValueError(f"PHOTONS {name} reading exceeds the bounded rolling representation")
        out.append(q)
    return tuple(out)


def _rolling_values(q):
    return {name: None if value == MISSING else value / TEMPERATURE_SCALE
            for name, value in zip(ROLLING_SENSORS, q)}


def _new_minute(index):
    return {"index": index, "slots": 0, "gaps": 0,
            "counts": [0] * len(ROLLING_SENSORS),
            "sums": [0] * len(ROLLING_SENSORS)}


def _minute_append(minute, q, gap):
    minute["slots"] += 1
    minute["gaps"] += int(gap)
    if minute["slots"] > 60 or minute["gaps"] > 60:
        raise ValueError("PHOTONS thermal minute grid contains excess observations")
    for i, value in enumerate(q):
        if value != MISSING:
            minute["counts"][i] += 1
            minute["sums"][i] += value


def _empty():
    return {"n": 0, "mean": 0.0, "m2": 0.0}


def _populations():
    return {name: _empty() for name in TEMPERATURE_SENSORS}


def _add(p, value):
    n = p["n"] + 1
    delta = value - p["mean"]
    mean = p["mean"] + delta / n
    p["m2"] += delta * (value - mean)
    p["mean"] = mean
    p["n"] = n


def _remove(p, value):
    n = p["n"]
    if n == 1:
        p.update(_empty())
    else:
        mean = (p["mean"] * n - value) / (n - 1)
        p["m2"] = max(0.0, p["m2"] - (value - p["mean"]) * (value - mean))
        p["mean"] = mean
        p["n"] = n - 1


def _surface(p, name):
    n = p["n"]
    return {
        "n": n,
        _mean_key(name): p["mean"] if n else None,
        _sd_key(name): math.sqrt(max(0.0, p["m2"] / (n - 1))) if n > 1 else None,
    }


def _instantaneous_rtd(state):
    """Return the latest raw RTD conversion aligned to this producer second."""
    rtd = state.get("rtd") or {}
    timing = state.get("context_timing")
    if rtd.get("status") != "OK" or not timing or not _aligned_temperature_context(timing):
        return None
    if rtd["age_ms"] + timing["round_trip_ms"] > THERMAL_FEATURE_POLICY["maximum_sample_age_ms"]:
        return None
    return rtd["raw_temperature_c"]


def _instantaneous_pd(state):
    """Use the raw BME PD conversion aligned to the producer second."""
    pd = (state.get("environment") or {}).get("pd") or {}
    timing = state.get("context_timing")
    if (pd.get("status") != "OK" or pd.get("source") != OPTICAL_TEMPERATURE_SOURCE
            or not timing or not _aligned_temperature_context(timing)):
        return None
    if pd["age_ms"] + timing["round_trip_ms"] > THERMAL_FEATURE_POLICY["maximum_sample_age_ms"]:
        return None
    return pd["raw_temperature_c"]


def _pd_settings():
    return {**_temperature_target.settings(), "source": OPTICAL_TEMPERATURE_SOURCE}


def _campaign_temperature_observation(monitor, live):
    # A campaign's temperature population has the source it started with.
    # Older campaigns had implicit RTD authority; never mix their statistics.
    return live["current_c"] if monitor.get("source") == live.get("source") else None


def _observations(environment, rtd):
    """No fallback paths: an absent/invalid physical sensor remains absent."""
    result = {}
    for name in THERMAL_SENSOR_PATHS:
        node = rtd if name == "rtd" else environment.get(name)
        node = node or {}
        if node.get("status") != "OK":
            result[name] = None
            continue
        value = node.get("temperature_c")
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"PHOTONS {name} OK temperature is not finite numeric testimony")
        result[name] = float(value)
    return result


@dataclass
class _Window:
    seconds: int

    def __post_init__(self):
        self.entries = deque()
        self.populations = {name: _empty() for name in ROLLING_SENSORS}
        self.gaps = 0

    def append(self, sequence, values, gap):
        self.entries.append((sequence, values, bool(gap)))
        self.gaps += bool(gap)
        for name, value in values.items():
            if value is not None:
                _add(self.populations[name], value)
        if len(self.entries) > self.seconds:
            self.expire_oldest()

    def expire_oldest(self):
        _, expired, was_gap = self.entries.popleft()
        self.gaps -= was_gap
        for name, value in expired.items():
            if value is not None:
                _remove(self.populations[name], value)

    def summarize(self):
        # The first entry's gap flag refers to the predecessor OUTSIDE this
        # window. It must not contaminate an otherwise complete local window.
        interrupted = self.gaps - (int(self.entries[0][2]) if self.entries else 0)
        return {
            name: {**_surface(pop, name),
                   "complete": (len(self.entries) == self.seconds
                                and interrupted == 0 and pop["n"] == self.seconds)}
            for name, pop in self.populations.items()
        }


class TemperatureAccumulator:
    """One state owner; canonical Welfords and singleton rings commit together."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = {
            "schema": TEMPERATURE_STATS_SCHEMA, "sensor_sources": _sensor_sources(),
            "sensor_label_history": {source: [name] for name, source in _sensor_sources().items()},
            "sequence": None, "reset_count": None,
            "campaign_id": None, "campaign": None, "public_count": None,
            "total_complete": True, "campaign_complete": False,
            "gap_count": 0, "total_seconds": 0, "camp_seconds": 0,
            "total": _populations(), "camp": _populations(),
        }
        self._clear_rolling()

    def _clear_rolling(self):
        # All five windows share the minute ring and recent-second tail.
        self.short = _Window(SHORT_LIMIT)
        self.second_tail = deque(maxlen=SHORT_LIMIT)
        self.minutes = deque(maxlen=MINUTE_LIMIT)
        self.open_minute = None
        self.last_rolling_sequence = None
        self.last_rolling_update_count = None
        self.last_rolling_reset_count = None

    def rollback_image(self):
        """Save one admission, including evictions and a possible minute seal."""
        # Published seconds and sealed minutes are read-only during admission.
        # Copy their deques so appending, expiry and gaps cannot change the
        # saved membership. The open minute and running moments change in place.
        short = copy.copy(self.short)
        short.entries = self.short.entries.copy()
        short.populations = copy.deepcopy(self.short.populations)
        return dict(vars(self), short=short, state=copy.deepcopy(self.state),
                    second_tail=self.second_tail.copy(), minutes=self.minutes.copy(),
                    open_minute=copy.deepcopy(self.open_minute))

    def _seal_minute(self, update_count):
        minute = self.open_minute
        index = minute["index"]
        # A jump can retire even the previous unfinished minute.
        if (index + 1) * 60 > update_count - TEMPERATURE_WINDOWS[-1]:
            rows = [[u, gap, *q] for _, u, gap, q in list(self.second_tail)[-60:]
                    if (u - 1) // 60 == index]
            if len(rows) != minute["slots"]:
                raise ValueError("PHOTONS minute and retained seconds disagree")
            detail = json.dumps([list(ROLLING_SENSORS), rows], separators=(",", ":"))
            minute.update(sealed_at=update_count, detail=detail, digest=_minute_digest(detail))
            self.minutes.append(minute)
        self.open_minute = None

    def _append_rolling(self, sequence, update_count, reset_count, values):
        if (self.last_rolling_sequence is not None and
                (reset_count != self.last_rolling_reset_count
                 or sequence <= self.last_rolling_sequence
                 or update_count <= self.last_rolling_update_count)):
            # Physical stats reset/source cutover is a distinct rolling epoch.
            self._clear_rolling()
        gap = (self.last_rolling_sequence is not None and
               (sequence != self.last_rolling_sequence + 1
                or update_count != self.last_rolling_update_count + 1))
        q = _quantized(values)
        entry = (sequence, update_count, int(gap), q)
        cutoff = update_count - TEMPERATURE_WINDOWS[-1]
        while self.minutes and (self.minutes[0]["index"] + 1) * 60 <= cutoff:
            self.minutes.popleft()
        minute_index = (update_count - 1) // 60
        if self.open_minute is None:
            self.open_minute = _new_minute(minute_index)
        elif minute_index != self.open_minute["index"]:
            if minute_index <= self.open_minute["index"]:
                raise ValueError("PHOTONS temperature minute index moved backward")
            # A producer gap can skip some or all of a minute; no synthetic
            # complete interval is invented for the missing observations.
            self._seal_minute(update_count)
            self.open_minute = _new_minute(minute_index)
        while self.second_tail and (sequence - self.second_tail[0][0] >= SHORT_LIMIT
                                    or update_count - self.second_tail[0][1] >= SHORT_LIMIT):
            self.short.expire_oldest()
            self.second_tail.popleft()
        self.second_tail.append(entry)
        self.short.append(sequence, _rolling_values(q), gap)

        _minute_append(self.open_minute, q, gap)
        if update_count % 60 == 0:
            self._seal_minute(update_count)

        self.last_rolling_sequence = sequence
        self.last_rolling_update_count = update_count
        self.last_rolling_reset_count = reset_count

    def _last_60_seconds(self):
        """Use the same literal second samples on live and restored instruments."""
        samples = []
        for entry in reversed(self.second_tail):
            sequence, update_count, _, _ = entry
            if (self.last_rolling_sequence - sequence >= 60
                    or self.last_rolling_update_count - update_count >= 60):
                break
            samples.append(entry)
        window = _Window(60)
        for sequence, _, gap, q in reversed(samples):
            window.append(sequence, _rolling_values(q), gap)
        return window.summarize()

    def _minute_surface(self, span):
        """Trailing (update_count - span, update_count], including this second."""
        cutoff = self.last_rolling_update_count - span
        selected = [m for m in self.minutes if (m["index"] + 1) * 60 > cutoff]
        if selected and selected[0]["index"] * 60 <= cutoff and "detail" in selected[0]:
            oldest = selected.pop(0)
            names, rows = json.loads(oldest["detail"])
            edge = _new_minute(oldest["index"])
            for update, gap, *q in rows:
                if update > cutoff:
                    values = dict(zip(names, q))
                    _minute_append(edge, [values.get(k, MISSING) for k in ROLLING_SENSORS],
                                   gap and update != cutoff + 1)
            selected.insert(0, edge)
        elif selected and selected[0]["index"] * 60 < cutoff:
            # A legacy aggregate cannot be split. Never prorate its mean.
            selected.pop(0)
        if self.open_minute is not None:
            selected.append(self.open_minute)
        complete_grid = (sum(m["slots"] for m in selected) == span
                         and not any(m["gaps"] for m in selected))
        out = {}
        for i, name in enumerate(ROLLING_SENSORS):
            n = sum(m["counts"][i] for m in selected)
            total_q = sum(m["sums"][i] for m in selected)
            out[name] = {"n": n,
                         _mean_key(name): total_q / (n*TEMPERATURE_SCALE) if n else None,
                         _sd_key(name): None,
                         "complete": complete_grid and n == span}
        return out

    def _rolling_image(self):
        """Take an independent, readable continuation image at this exact cursor."""
        seconds = []
        for sequence, update_count, gap, q in self.second_tail:
            values = _rolling_values(q)
            seconds.append({
                "sequence": sequence, "update_count": update_count, "gap": bool(gap),
                "temperature_c": {key: values[key] for key in THERMAL_SENSOR_PATHS},
                "adjustment_ns": values["adjustment"],
                "high1_mv": values["high1"], "low1_mv": values["low1"], "q": values["q"],
                "pressure_hpa": {key: values[lane] for lane, key in PRESSURE_LANES.items()},
            })
        return {"sequence": self.last_rolling_sequence,
                "update_count": self.last_rolling_update_count,
                "reset_count": self.last_rolling_reset_count,
                "sensor_sources": _sensor_sources(rolling=True),
                "seconds": seconds,
                "minutes": [_minute_json(minute) for minute in self.minutes],
                "open_minute": _minute_json(self.open_minute),
                "short_population": copy.deepcopy(self.short.populations),
                "short_gaps": self.short.gaps}

    def _restore_rolling(self, image, canonical):
        if "image" in image:
            image = _read_legacy_rolling(image)
        sources = image["sensor_sources"]
        # Build containers directly. Replaying even these bounded samples would
        # take a different floating-point path; the saved Welford is authoritative.
        self.second_tail = deque(maxlen=SHORT_LIMIT)
        self.short = _Window(SHORT_LIMIT)
        for entry in image["seconds"]:
            readings = dict(entry["temperature_c"])
            if sources.get("adjustment") in (ADJUSTMENT_SOURCE, LEGACY_ADJUSTMENT_SOURCE, RAW_ADJUSTMENT_SOURCE):
                readings["adjustment"] = entry["adjustment_ns"]
            for lane in ("high1", "low1"):
                if lane in sources:
                    readings[lane] = entry[lane + "_mv"]
            if "q" in sources:
                readings["q"] = entry["q"]
            for lane, key in PRESSURE_LANES.items():
                if lane in sources:
                    readings[lane] = entry["pressure_hpa"][key]
            values = _current_names(readings, sources, rolling=True)
            sequence, update_count, gap = entry["sequence"], entry["update_count"], entry["gap"]
            self.second_tail.append((sequence, update_count, int(gap), _quantized(values)))
            self.short.entries.append((sequence, values, bool(gap)))
        self.short.populations = _current_names(image["short_population"], sources,
                                                rolling=True, missing=_empty())
        self.short.gaps = image["short_gaps"]
        self.minutes = deque((_minute_from_json(m, sources) for m in image["minutes"]),
                             maxlen=MINUTE_LIMIT)
        _load_minute_edges(self.minutes)
        self.open_minute = _minute_from_json(image["open_minute"], sources)
        self.last_rolling_sequence = image["sequence"]
        self.last_rolling_update_count = image["update_count"]
        self.last_rolling_reset_count = image["reset_count"]
        logging.info("[photons/temperature] restored sequence=%s seconds=%d minutes=%d "
                     "with unfinished minute and exact Welfords; no replay",
                     self.last_rolling_sequence, len(self.second_tail), len(self.minutes))

    def rolling_checkpoint(self):
        """Snapshot the same one-second position as our cumulative checkpoint.

        This object travels ONLY through the ordered persistence queue to the
        existing singleton; it is not copied into published/canonical PHOTONS.
        The state worker must call it immediately after ingest, before any next
        observed fragment advances the accumulator.
        """
        return self._rolling_image()

    def restore(self, canonical, rolling_checkpoint=None):
        """Assign the temperature part of the selected holistic instrument state."""
        self.reset()
        if canonical is None:
            return
        sequence = canonical["sequence"]
        stats = canonical["photons"]["stats"]
        campaign = canonical.get("campaign") or {}
        existing = canonical.get("temperature_stats")
        if existing is not None:
            state = copy.deepcopy(existing["checkpoint"])
            embedded = state.pop("rolling", None)
            if rolling_checkpoint is None:
                rolling_checkpoint = embedded
            sources = state.get("sensor_sources")
            if stats["acquisition_id"] == ACQUISITION_ID:
                allowed = (ADJUSTMENT_SOURCE, LEGACY_ADJUSTMENT_SOURCE)
                if "nor12r" not in canonical:
                    allowed += (RAW_ADJUSTMENT_SOURCE,)
                if (sources is None or sources.get("adjustment") not in allowed
                        or rolling_checkpoint is None
                        or rolling_checkpoint["sensor_sources"].get("adjustment") != sources["adjustment"]):
                    raise ValueError("PHOTONS checkpoint lost its adjustment population custody")
            current_sources = _sensor_sources()
            old_names = list(state["total"])
            old_sources = sources or {name: ("PI.I2C2.BME280.0x77" if name == "otdr"
                                            else current_sources[name]) for name in old_names
                                      if name == "otdr" or name in current_sources}
            labels = state.get("sensor_label_history", {})
            for name, source in (*old_sources.items(), *current_sources.items()):
                names = labels.setdefault(source, [])
                if name not in names:
                    names.append(name)
            state["sensor_label_history"] = {source: labels[source] for source in current_sources.values()}
            state["total"] = _current_names(state["total"], sources, missing=_empty())
            state["camp"] = _current_names(state["camp"], sources, missing=_empty())
            state["sensor_sources"] = _sensor_sources()
            self.state = state
        else:
            # One-time adoption of a row from before temperature statistics
            # existed. It contains no temperature populations to resurrect.
            self.state.update(sequence=sequence, reset_count=stats["reset_count"],
                              campaign_id=campaign.get("campaign_id"),
                              campaign=campaign.get("campaign"),
                              public_count=campaign.get("public_count"),
                              total_complete=False, campaign_complete=False)
        if rolling_checkpoint is not None:
            self._restore_rolling(rolling_checkpoint, canonical)
        else:
            # This is only the pre-rolling implementation's migration path.
            # A current writer always supplies the whole ring, even when empty.
            self.last_rolling_sequence = sequence
            self.last_rolling_update_count = stats["update_count"]
            self.last_rolling_reset_count = stats["reset_count"]
            logging.warning("[photons/temperature] legacy checkpoint did not retain rolling "
                            "history; preserved every available cumulative population")

    def preflight(self, canonical):
        """Validate before ANY accumulator (including stability) advances.

        PHOTONS' producer and stability calculations are stateful. A bad SYSTEM
        temperature must not be discovered only after another one-second
        accumulator has accepted that same ultimately rejected observation.
        """
        sequence = int(canonical["sequence"])
        stats = canonical["photons"]["stats"]
        reset_count = int(stats["reset_count"])
        update_count = int(stats["update_count"])
        campaign = canonical.get("campaign") or {}
        campaign_id = campaign.get("campaign_id")
        public_count = campaign.get("public_count")
        environment = canonical.get("environment") or {}
        values = _observations(environment, canonical.get("rtd") or {})
        for lane, key in PRESSURE_LANES.items():
            reading = environment.get(key) or {}
            values[lane] = reading.get("pressure_hpa") if reading.get("status") == "OK" else None
        normalization = canonical["photons"]["voltage_normalization"]
        pd = canonical["photons"].get("pd_out") or {}
        # Never make timing admission depend on the analog plateau. Keep the
        # independent LOW observation even when this cut has no HIGH.
        if "pd_out_statistics" in canonical:
            high, low = (canonical["pd_out_statistics"][key] for key in ("high", "low"))
            values["high1"] = round(high["mean"], 6) if high and high["count"] else None
        else:
            values["high1"] = pd.get("high1_mv")
            low = _pd_low_statistics(pd)
        values["low1"] = low["mean"] if low is not None else None
        # Average one measured crossing per second using its own comparator.
        threshold = (canonical.get("laser_dac") or {}).get("threshold_mv")
        lo, hi = pd.get("low1_mv"), pd.get("high1_mv")
        values["q"] = ((threshold - lo) / (hi - lo)
                       if None not in (lo, hi, threshold, values["high1"], values["low1"])
                       and 0 < lo < threshold < hi else None)
        adjustment = canonical.get("nor12r", normalization)["adjustment_ns"]
        if adjustment is not None and not math.isfinite(adjustment):
            raise ValueError("PHOTONS applied adjustment must be finite")
        values["adjustment"] = (adjustment
                                 if normalization["raw_flight_ns"]["n"] > 0 else None)
        if campaign_id is not None and (not isinstance(public_count, int) or public_count <= 0):
            raise ValueError("invalid PHOTONS temperature campaign public count")
        s = self.state
        if s["sequence"] is not None and s["reset_count"] == reset_count and sequence <= s["sequence"]:
            raise ValueError("PHOTONS temperature sequence did not advance")
        # Preserve microdegree / femtosecond rolling arithmetic. Source readings
        # and cumulative Welfords retain their original full precision.
        _quantized(values)
        return sequence, reset_count, update_count, campaign, campaign_id, public_count, values

    def ingest(self, canonical, *, prepared=None):
        (sequence, reset_count, update_count, campaign, campaign_id,
         public_count, values) = prepared if prepared is not None else self.preflight(canonical)
        s = self.state
        new_epoch = s["reset_count"] is not None and reset_count != s["reset_count"]
        if new_epoch:
            # Firmware STATS_RESET changes the always-on epoch, not LANTERN.
            # Preserve the still-active campaign's exact population and cursor.
            campaign_state = {key: copy.deepcopy(s[key]) for key in
                              ("camp", "camp_seconds", "campaign_complete", "campaign_id",
                               "campaign", "public_count", "sensor_label_history")}
            self.reset()
            s = self.state
            s.update(campaign_state)
            s["total_complete"] = update_count == 1
        elif s["sequence"] is None:
            # Firmware sequence can continue across STATS_RESET, so the
            # epoch-local update_count (not global sequence) defines TOTAL's
            # first full statistical observation.
            s["total_complete"] = update_count == 1
        if s["sequence"] is not None and sequence != s["sequence"] + 1:
            s["total_complete"] = False
            s["gap_count"] += 1
            if campaign_id == s["campaign_id"]:
                s["campaign_complete"] = False
        if campaign_id != s["campaign_id"]:
            s["camp"] = _populations()
            s["camp_seconds"] = 0
            s["campaign_complete"] = bool(campaign_id is not None and public_count == 1)
        elif campaign_id is not None and s["public_count"] is not None:
            if public_count != s["public_count"] + 1:
                s["campaign_complete"] = False
        s["total_seconds"] += 1
        if campaign_id is not None:
            s["camp_seconds"] += 1
        for name in TEMPERATURE_SENSORS:
            value = values[name]
            if value is not None:
                _add(s["total"][name], value)
                if campaign_id is not None:
                    _add(s["camp"][name], value)
        self._append_rolling(sequence, update_count, reset_count, values)
        s.update({"sequence": sequence, "reset_count": reset_count,
                  "campaign_id": campaign_id, "campaign": campaign.get("campaign"),
                  "public_count": public_count})
        return self._surface(values)

    def _surface(self, current):
        s = self.state
        # TOTAL/CAMP Welfords remain in the canonical PHOTONS row; the bounded
        # rolling ring is instead stored in config.PHOTONS_RECOVERY as another
        # component of the same atomically committed resurrection image.
        checkpoint = copy.deepcopy(s)
        return {
            "schema": TEMPERATURE_STATS_SCHEMA,
            "observed": current,
            "sensor_units": dict(SENSOR_UNITS),
            "windows": {"60": self._last_60_seconds(),
                        "600": self.short.summarize(),
                        **{str(span): self._minute_surface(span)
                           for span in TEMPERATURE_WINDOWS if span > SHORT_LIMIT}},
            "total": {name: {**_surface(p, name),
                             "complete": (s["total_complete"]
                                          and p["n"] == s["total_seconds"])}
                      for name, p in s["total"].items()},
            "camp": ({name: {**_surface(p, name),
                             "complete": (s["campaign_complete"]
                                          and p["n"] == s["camp_seconds"])}
                      for name, p in s["camp"].items()} if s["campaign_id"] is not None else None),
            "gap_count": s["gap_count"],
            "checkpoint": checkpoint,
        }

# ======================================================================
# PHOTONS: Checkpoint store and recovery operations
# ======================================================================

PHOTONS_SINGLETON_KEY = checkpoint_io.HEAD
PHOTONS_CHECKPOINT_CAMPAIGN_TYPE = "LANTERN"


def _payload(value):
    return json.loads(value) if isinstance(value, str) else copy.deepcopy(value)


def _literal(checkpoint):
    """Read the installed representation once; never write it again.

    Old firmware delta signatures were JSON serialized inside a JSON string.
    Old temperature rings were binary compressed inside a JSON string. Neither
    transformation defines the statistical state. Unwrap both without changing
    any retained endpoints, integer sums, or Welford accumulator values.
    """
    # A DB read already owns its rings. Detach the top level even when no
    # conversion is needed: binding an embedded legacy image to its canonical
    # row in place would create a circular reference.
    saved = dict(checkpoint)
    signature = saved.get("last_delta_signature")
    if isinstance(signature, str):
        saved["last_delta_signature"] = json.loads(signature)
    rolling = saved.get("temperature_rolling")
    if rolling is not None and "image" in rolling:
        saved["temperature_rolling"] = _read_legacy_rolling(rolling)
    return saved


def source_row(checkpoint):
    """Materialize a database-row view from the singleton, without database IO."""
    canonical = copy.deepcopy(checkpoint["canonical"])
    campaign = canonical.get("campaign") or {}
    return {
        "id": checkpoint["durable_source_detail_id"],
        "ts": canonical["published_at_utc"],
        "campaign": campaign.get("campaign"),
        "viable": True,
        "payload": canonical,
        "sequence": canonical["sequence"],
        "pps_count": canonical.get("pps_count"),
        # Private transport between the source selector and projection. It is
        # not embedded in canonical PHOTONS and cannot form a recursive image.
        "_recovery_checkpoint": checkpoint,
    }


def _identity(canonical):
    stats = canonical["photons"]["stats"]
    return canonical["sequence"], stats["reset_count"], stats["update_count"]


class CheckpointStore:
    def __init__(self, open_db):
        self.open_db = open_db
        self._writer = checkpoint_io.Writer()

    _read = staticmethod(checkpoint_io.read)

    def _put(self, cur, saved):
        # Control transitions are always full checkpoints.
        self._writer.put(cur, saved)

    def read(self, *, lock=False):
        with self.open_db(row_dict=True) as conn:
            saved = self._read(conn.cursor(), lock=lock)
        return None if saved is None else _literal(saved)

    def load_source(self):
        """One current-state read on every normal restart, independent of campaign.

        The installed pre-holistic writer did not record its database owner ID.
        Its first upgrade must bind the newest LANTERN observation, once, while
        holding the singleton lock. This is one bounded head read, not a search
        for a convenient older row, and never statistical replay. A mismatch is
        an integrity failure; do not fall back, reset, or manufacture history.
        Subsequent writers retain the canonical observation directly, so this
        migration branch is never part of normal recovery.
        """
        with self.open_db(row_dict=True) as conn:
            cur = conn.cursor()
            saved = self._read(cur, lock=True)
            if saved is not None and "canonical" in saved:
                return source_row(_literal(saved))
            if saved is not None and "durable_source_detail_id" in saved:
                cur.execute(
                    "SELECT id, ts, campaign, viable, payload, sequence, pps_count "
                    "FROM campaign_detail WHERE id = %s AND campaign_type = %s",
                    (saved["durable_source_detail_id"], PHOTONS_CHECKPOINT_CAMPAIGN_TYPE),
                )
            else:
                cur.execute(
                    "SELECT id, ts, campaign, viable, payload, sequence, pps_count "
                    "FROM campaign_detail WHERE campaign_type = %s "
                    "ORDER BY id DESC LIMIT 1", (PHOTONS_CHECKPOINT_CAMPAIGN_TYPE,),
                )
            row = cur.fetchone()
            if row is None:
                if saved is not None:
                    raise RuntimeError("PHOTONS checkpoint has no durable owner")
                return None
            canonical = _payload(row["payload"])
            if saved is None:
                # Sole bridge for the older embedded-checkpoint implementation.
                # A nonempty modern database without its singleton is not empty.
                saved = canonical["ppb_restore_checkpoint"]
            saved = _literal(saved)
            stats = canonical["photons"]["stats"]
            if (stats["reset_count"] != saved["reset_count"] or
                    stats["update_count"] != saved["update_count"] or
                    stats["lap_count"] != saved["current"]["lap_count"] or
                    stats["total_lap_gnss_ns"] != saved["current"]["total_lap_gnss_ns"]):
                raise RuntimeError("PHOTONS legacy checkpoint and its newest observation disagree")
            saved["durable_source_detail_id"] = row["id"]
            saved["canonical"] = canonical
            self._put(cur, saved)
            logging.info("[photons/state] bound legacy checkpoint to detail_id=%d; "
                         "all retained continuation preserved", row["id"])
            return source_row(saved)

    def write(self, cur, checkpoint, temperature_rolling=None, *,
              canonical=None, source_detail_id=None, normalization_state=None,
              lap_scatter=None):
        """Called in the SAME transaction as the canonical row INSERT.

        All arguments are immutable snapshots captured by the single state
        owner. Never read live calculators here: this worker may be behind them.
        The operation journal is current control state, merged under the same
        row lock, rather than a stale queued copy of an earlier control phase.
        """
        prior = checkpoint_io.lock_head(cur)
        # The persistence worker owns these detached images. Only copy what
        # the writer mutates. Keep the unmodified item intact across retries.
        saved = (_literal(checkpoint) if isinstance(checkpoint.get("last_delta_signature"), str)
                 or "image" in (checkpoint.get("temperature_rolling") or {})
                 else dict(checkpoint))
        if canonical is not None:
            saved["canonical"] = canonical
            saved["durable_source_detail_id"] = source_detail_id
            saved["normalization_state"] = normalization_state
            if lap_scatter is not None:
                saved["lap_scatter"] = lap_scatter
            else:
                saved.pop("lap_scatter", None)
        if temperature_rolling is not None:
            # The minute sidecar must be written even on an incremental second.
            image = dict(temperature_rolling)
            if "minutes" in image:
                image["minutes"] = [dict(m) if "detail" in m else m for m in image["minutes"]]
            saved["temperature_rolling"] = image
            _store_minute_edges(cur, image)
        if prior is not None:
            for key in ("restore_operation", "last_restore"):
                saved.pop(key, None)
                if key in prior:
                    saved[key] = copy.deepcopy(prior[key])
        operation = saved.get("restore_operation")
        if canonical is not None and operation is not None and operation["proof"] is None:
            recovery = canonical["photons"]["recovery"]
            source = operation["source"]
            sequence, reset_count, update_count = _identity(canonical)
            if (recovery["generation"] == operation["generation"] and
                    sequence > source["sequence"] and
                    reset_count == source["reset_count"] and
                    update_count > source["update_count"] and
                    sequence - source["sequence"] == update_count - source["update_count"]):
                operation["proof"] = {
                    "detail_id": source_detail_id, "sequence": sequence,
                    "reset_count": reset_count, "update_count": update_count,
                    "generation": operation["generation"],
                    "published_at_utc": canonical["published_at_utc"],
                }
        self._writer.put(cur, saved, prior)

    def begin_restore(self, source, generation):
        """Commit source ownership BEFORE any mutating Teensy recovery command."""
        with self.open_db(row_dict=True) as conn:
            cur = conn.cursor()
            saved = self._read(cur, lock=True)
            if saved["durable_source_detail_id"] != source["db_detail_id"]:
                raise RuntimeError("PHOTONS restore source advanced during staging admission")
            saved["restore_operation"] = {
                "generation": generation,
                "source": {"detail_id": source["db_detail_id"],
                           "sequence": source["sequence"],
                           "reset_count": source["reset_count"],
                           "update_count": source["update_count"]},
                "proof": None,
            }
            self._put(cur, saved)

    def acknowledge_restore(self, generation):
        """Call only AFTER Teensy acknowledges the durable proof.

        A crash before this write leaves a harmless recorded operation; the next
        process can repeat the acknowledgement. Queued observation writers read
        this control field under its lock, so cannot resurrect an acknowledged
        operation from an older in-memory copy.
        """
        with self.open_db(row_dict=True) as conn:
            cur = conn.cursor()
            saved = self._read(cur, lock=True)
            operation = saved.get("restore_operation") if saved is not None else None
            if operation is not None and operation["generation"] == generation:
                saved["last_restore"] = saved.pop("restore_operation")
                self._put(cur, saved)

    def find_proof(self, generation, sequence, update_count):
        """Read the journal's named proof row; an interrupted observer may miss N+1."""
        saved = self.read()
        if saved is None:
            return None
        operation = saved.get("restore_operation") or saved.get("last_restore")
        proof = None
        if operation is not None and operation["generation"] == generation:
            proof = operation["proof"]
        canonical = saved.get("canonical")
        if proof is None and canonical is not None:
            stats = canonical["photons"]["stats"]
            recovery = canonical["photons"]["recovery"]
            if (recovery["generation"] == generation and recovery["proof_advanced"]
                    and canonical["sequence"] >= sequence
                    and stats["update_count"] >= update_count):
                return {"detail_id": saved["durable_source_detail_id"],
                        "canonical": copy.deepcopy(canonical)}
        if proof is None:
            return None
        if saved["durable_source_detail_id"] == proof["detail_id"]:
            return {"detail_id": proof["detail_id"], "canonical": copy.deepcopy(canonical)}
        with self.open_db(row_dict=True) as conn:
            cur = conn.cursor()
            cur.execute("SELECT payload FROM campaign_detail WHERE id = %s AND campaign_type = %s",
                        (proof["detail_id"], PHOTONS_CHECKPOINT_CAMPAIGN_TYPE))
            row = cur.fetchone()
        if row is None:
            raise RuntimeError("PHOTONS journal's durable proof row was removed")
        return {"detail_id": proof["detail_id"], "canonical": _payload(row["payload"])}

    def original_source_id(self, sequence, reset_count, update_count):
        saved = self.read()
        for key in ("restore_operation", "last_restore"):
            operation = saved.get(key)
            if operation is not None:
                source = operation["source"]
                if (source["sequence"], source["reset_count"], source["update_count"]) == (
                        sequence, reset_count, update_count):
                    return source["detail_id"]
        if _identity(saved["canonical"]) == (sequence, reset_count, update_count):
            return saved["durable_source_detail_id"]
        raise RuntimeError("PHOTONS restore source ID was not retained by the legacy writer")


def live_campaign_cursor(source):
    """Only a witnessed campaign row is a cursor for a surviving producer.

    A zero-count pending START belongs to dead-producer desired state, not to
    a live producer's already committed private campaign boundary.
    """
    if source is not None and (source.get("campaign_restore") or {}).get("public_count", 0) > 0:
        return source
    return None


def prepare_source(row, active_master, *, restore_schema_version=1):
    """Project our committed state onto the existing Teensy restore command.

    This is a translation of owned fields, not schema validation or a search
    for a row that passes a test. Physical acquisition ancestry is not revived:
    pending shots and detector seeds must be reacquired, exactly as in CLOCKS.
    Empty populations are state too, including a campaign waiting for race 1.
    """
    _flight_witness(row["payload"])
    state = copy.deepcopy(row["payload"])
    instrument = state["photons"]
    stats = instrument["stats"]
    science = instrument["science"]
    accepted, excluded = science["accepted"], science["excluded"]
    sequence, reset_count, update_count = _identity(state)
    pending = int(science["seed_pending"])
    args = {
        "restore_schema_version": restore_schema_version,
        "source_sequence": sequence,
        "source_publish_count": state["publish_count"],
        "source_reset_count": reset_count,
        "source_update_count": update_count,
        "stats_lap_count": stats["lap_count"],
        "stats_total_lap_gnss_ns": stats["total_lap_gnss_ns"],
        "custody_lap_count": stats["custody_lap_count"],
        "custody_total_lap_gnss_ns": stats["custody_total_lap_gnss_ns"],
        "accepted_count": accepted["count"],
        "excluded_count": excluded["count"],
        "dropped_pending_seed_count": pending,
        "campaign_active": active_master is not None,
    }
    if "requested_laps_per_second" in instrument["race"]:
        args["requested_laps_per_second"] = instrument["race"]["requested_laps_per_second"]
    for name in ("projection_invalid", "seed_disagreement", "raw_cycle_excursion", "isr_delay"):
        args[name] = science["exclusion_reasons"][name]
    for prefix, population in (
            ("accepted_projected", accepted["projected_lap_ns"]),
            ("accepted_raw", accepted["raw_cycles"]),
            ("excluded_raw", excluded["raw_cycles"]),
            ("excluded_projected", excluded["projected_lap_ns"])):
        args[prefix + "_n"] = population["n"]
        for name in ("mean", "m2", "min", "max"):
            # The firmware's decimal parser consumes text, without a binary
            # transport format. Seventeen significant digits round-trip float64.
            value = population[name] if population["n"] else 0.0
            args[prefix + "_" + name] = format(float(value), ".17g")
    campaign_restore = None
    if active_master is not None:
        campaign = state.get("campaign") or {}
        if campaign.get("campaign_id") == active_master["campaign_id"]:
            campaign_stats = campaign["stats"]
            start = campaign["start_after_sequence"]
            public_count = campaign["public_count"]
            laps = campaign_stats["lap_count"]
            duration = campaign_stats["total_lap_gnss_ns"]
        else:
            # START/FLASH_CUT intent was committed to campaign_master but no new
            # public row crossed durability before power was lost. Install that
            # campaign at the saved global boundary with zero observed laps;
            # never reuse a preceding campaign's population or reset the system.
            start, public_count, laps, duration = sequence, 0, 0, 0
        campaign_restore = {
            "campaign": active_master["campaign"],
            "campaign_id": active_master["campaign_id"],
            "start_after_sequence": start, "public_count": public_count,
            "lap_count": laps, "total_lap_gnss_ns": duration,
            "origin_lap_count": stats["custody_lap_count"] - laps,
            "origin_total_lap_gnss_ns": stats["custody_total_lap_gnss_ns"] - duration,
        }
        args["campaign"] = campaign_restore["campaign"]
        for name in ("origin_lap_count", "origin_total_lap_gnss_ns", "start_after_sequence",
                     "public_count", "lap_count", "total_lap_gnss_ns"):
            args["campaign_" + name] = campaign_restore[name]
    return {
        "canonical": state, "db_detail_id": row["id"], "db_ts": str(row["ts"]),
        "sequence": sequence, "publish_count": state["publish_count"],
        "reset_count": reset_count, "update_count": update_count,
        "lap_count": stats["lap_count"], "total_lap_gnss_ns": stats["total_lap_gnss_ns"],
        "custody_lap_count": stats["custody_lap_count"],
        "custody_total_lap_gnss_ns": stats["custody_total_lap_gnss_ns"],
        "welford_grand_ratio_diagnostic": None,
        "restore_args": args, "campaign_restore": campaign_restore,
        "pending_seed_dropped": pending,
    }


def slot_positions(runtime, history):
    """Human-readable producer ring positions; null means an unobserved entry."""
    slots = runtime.get(history + "_slots", runtime[history + "_history"])
    return [None if endpoint is None else endpoint["sequence"] for endpoint in slots]


def restored_slots(saved, history):
    """Reinstate ring position, including holes, without losing retained entries."""
    values = saved[history + "_history"]
    positions = saved.get(history + "_slots")
    if positions is None:
        # The legacy gap implementation retained only a suffix. Missing prefix
        # positions are unknown, not zero-valued physical endpoints.
        return ([None] * (saved["expected_" + history + "_count"] - len(values))
                + copy.deepcopy(values))
    endpoints = {item["sequence"]: item for item in values}
    return [None if position is None else copy.deepcopy(endpoints[position])
            for position in positions]


def retain_gap_history(runtime, delta, second_capacity, minute_capacity):
    """CLOCKS-style retention, extended to explicitly retained missing positions.

    A Pi outage does not erase old producer endpoints. Each unseen SECOND adds
    one unknown position; only unseen minute boundaries add unknown MINUTEs.
    Normal bounded-ring eviction still applies. In particular a short outage
    within one minute leaves every long-window endpoint intact. A later live
    export replaces unknown positions with actual producer testimony.
    """
    from collections import deque
    missing = {
        "second": delta["update_count"] - runtime["last_update_count"] - 1,
        "minute": delta["last_minute_key"] - runtime["last_minute_key"]
                  - int(delta["minute_append_valid"]),
    }
    for history, capacity in (("second", second_capacity), ("minute", minute_capacity)):
        key = history + "_slots"
        if key not in runtime:
            values = list(runtime[history + "_history"])
            prefix = runtime["expected_" + history + "_count"] - len(values)
            runtime[key] = deque([None] * prefix + copy.deepcopy(values), maxlen=capacity)
        runtime[key].extend([None] * min(capacity, max(0, missing[history])))
        runtime[history + "_history"] = deque(
            (copy.deepcopy(item) for item in runtime[key] if item is not None),
            maxlen=capacity,
        )


def append_retained_slot(runtime, history, endpoint, capacity):
    """Advance both the known endpoints and their original ring positions."""
    from collections import deque
    key = history + "_slots"
    if key in runtime:
        runtime[key].append(copy.deepcopy(endpoint))
        runtime[history + "_history"] = deque(
            (copy.deepcopy(item) for item in runtime[key] if item is not None),
            maxlen=capacity,
        )

# ======================================================================
# PHOTONS: One Pi-owned transaction across the calculations
# ======================================================================

class AnalysisState:
    def __init__(self):
        self.normalizer = Normalizer()
        self.stability = StabilityAccumulator()
        self.temperature = TemperatureAccumulator()
        self.lap_scatter = LapScatter()

    def reset(self):
        self.normalizer.restore(None)
        self.stability.reset()
        self.temperature.reset()
        self.lap_scatter.reset()

    def restore(self, canonical, checkpoint):
        """Restore the complete Pi part before authorizing the next observation."""
        self.stability.restore(canonical)
        self.temperature.restore(canonical, rolling_checkpoint=(
            checkpoint.get("temperature_rolling") if checkpoint is not None else None))
        self.normalizer.restore(
            checkpoint.get("normalization_state") if checkpoint is not None else None)
        self.lap_scatter.restore(canonical, (checkpoint or {}).get("lap_scatter"))

    def memory(self):
        """Single-use savepoint for rejected input or provisional LAP replacement."""
        # StabilityAccumulator.ingest already detaches _state before changing
        # it. ThermalHistory updates its sensor map in place. Keep the original
        # component objects on rollback so the state worker's aliases survive.
        return (copy.deepcopy(vars(self.normalizer)), vars(self.stability).copy(),
                self.temperature.rollback_image(), self.lap_scatter.rollback_image())

    def rollback(self, saved):
        # Keep the object identities used by the core's single-owner aliases.
        self.normalizer.__dict__.clear()
        self.normalizer.__dict__.update(saved[0])
        self._restore_populations(saved)

    def _restore_populations(self, saved):
        for component, state in zip((self.stability, self.temperature, self.lap_scatter), saved[1:]):
            component.__dict__.clear()
            component.__dict__.update(state)

    def populations(self, row, timing):
        """Admit all populations before allowing any live actuator operation."""
        phase = "nor12r_" if "nor12" in row else ""
        if row["photons"]["stats"]["acquisition_id"] == NOR11_ACQUISITION_ID:
            # Historical long-pulse replay only, never a live QFI4 fallback.
            campaign = row.get("campaign")
            legacy = campaign and campaign.get("lap_model") != nor12r.B_MODEL
            row["nor12r"] = nor12r.result(row) if legacy else nor12r.fixed_result(row)
        else:
            row["nor12r"] = nor12r.raw_result(row)
        self._accumulate(row, timing, phase)

    def _accumulate(self, row, timing, phase):
        prepared = self.temperature.preflight(row)
        _cadence_mark(timing, phase + "temperature_preflight")
        row["stability"] = self.stability.ingest(row)
        _cadence_mark(timing, phase + "stability")
        row["temperature_stats"] = self.temperature.ingest(row, prepared=prepared)
        _cadence_mark(timing, phase + "temperature_ingest")
        row["lap_scatter"] = self.lap_scatter.ingest(row)
        row["nor12r"]["lap_buckets"] = self.lap_scatter.corrected_buckets(row)
        _cadence_mark(timing, phase + "lap_scatter")

    def finish_live(self, row, saved, timing, calibration):
        """Select the Pi LAP once, after admission and before sealing any totals."""
        # Calibration observes the untouched RAW witness, with the campaign
        # and pin already attached. No actuator, update or SQL runs on replay.
        campaign = row.get("campaign")
        use15 = (_nor15_enabled if campaign is None else
                 campaign.get("lap_model") == nor15.NOR15_MODEL)
        if use15:
            nor15.apply(row)
        else:
            rise341 = (_uses_rise_only(campaign) and row["laser_dac"].get("threshold_mv") == 341
                       and (campaign is None or "rise_drive" in campaign["nor14_pin"]))
            if rise341:
                calibration.apply(row, rise341=True)
            else:
                calibration.apply(row)
            # The fragment's owner, including a closing campaign, selects LAP.
            # Old pins without a lap_policy retain their original calibration.
            lookup_row = row
            if _uses_rise_only(campaign):
                if campaign is not None:
                    # save_lookup verifies the exact frozen calibration object.
                    # Keep that private view while publishing the rise-only copy.
                    lookup_row = row.copy()
                nor12r.select_rise_only(row, rise341=rise341)
        if campaign is None or campaign.get("lap_model") in nor12r.PAIRED_MODELS:
            # A live QFI4 row owns one population. Discard the provisional
            # admission, including RAW scatter, before counting these pairs.
            self._restore_populations(saved)
            row["nor12r"] = nor12r.q_result(row, model=nor15.NOR15_MODEL if use15 else None)
            self._accumulate(row, timing, "nor14q_")
        thermal, scatter = self.finish_nor12r(row, saved, timing)
        if not use15:
            calibration.save_lookup(lookup_row, scatter)
        return thermal, scatter

    def finish_nor12r(self, row, saved, timing):
        # Admission precedes the one live controller call. Replace the provisional
        # observation from its savepoint even when the true B correction is zero.
        # No replay of the normalizer, firmware proofs, campaign cursor or DAC.
        schema = row["nor12r"]["schema"]
        if (schema, (row.get("nor12") or {}).get("status")) in (
                (nor12r.B_SCHEMA, "FIXED"), (nor12r.SCHEMA, "LIMIT LOW")):
            self._restore_populations(saved)
            self.populations(row, timing)
        if row.get("campaign"):
            _finish_nor12r_campaign(row)
        # Snapshot here, before handing this exact row to the persistence queue.
        return self.temperature.rolling_checkpoint(), self.lap_scatter.checkpoint()

# ---------------------------------------------------------------------
# Contract
# ---------------------------------------------------------------------

SUBSYSTEM = "PHOTONS"
PHOTONS_FRAGMENT_TOPIC = "PHOTONS_FRAGMENT"
PHOTONS_TOPIC = "PHOTONS"

# PHOTONS is the always-on optical instrument.  LANTERN is the optional
# campaign interpretation layered over that stream.  Pre-Phase-4 rows used the
# provisional PHOTONS campaign_type and remain valid historical bring-up data;
# new generalized campaign_detail rows use LANTERN, matching CLOCKS/TEMPEST.
CAMPAIGN_TYPE_PHOTONS = "PHOTONS"  # legacy pre-Phase-4 detail type
CAMPAIGN_TYPE_LANTERN = "LANTERN"
LANTERN_CAMPAIGN_SCHEMA = "LANTERN_CAMPAIGN_V1"
LANTERN_FRAGMENT_SCHEMA = "LANTERN_FRAGMENT_V1"
LANTERN_MASTER_SCHEMA = "LANTERN_CAMPAIGN_MASTER_V1"
LANTERN_REPORT_SCHEMA = "LANTERN_REPORT_V1"

# Canonical Pi-side instrument schema and accepted firmware source schemas.
PHOTONS_SCHEMA = "PHOTONS_V1"
PHOTONS_BRINGUP_SCHEMA = "PHOTONS_BRINGUP_REPORT_V4"
PHOTONS_FRAGMENT_SCHEMA = "PHOTONS_FRAGMENT_V1"
PHOTONS_INSTRUMENT_SCHEMA = "PHOTONS_INSTRUMENT_V1"
PHOTONS_SCIENCE_SCHEMA = "PHOTONS_SCIENCE_V2"
PHOTONS_STATS_SCHEMA = "PHOTONS_INSTRUMENT_STATS_V1"
PHOTONS_RACE_SCHEMA = "PHOTONS_RACE_V1"
# Historical return-driven rows retain their zero cadence geometry. New
# TIMEPOP_CADENCE_V1 rows carry a configurable independent launch interval.
PHOTONS_RACE_CADENCE_HZ = 0
PHOTONS_RACE_CADENCE_NS = 0
PHOTONS_CADENCE_MIN_NS = 10000
PHOTONS_CADENCE_MAX_NS = 1000000000
PHOTONS_RACE_PULSE_NS = 200
PHOTONS_RACE_LAUNCH_SURROGATE = "DRV200_MOD_HIGH_EDGE_OBSERVED"
PHOTONS_RACE_FLIGHT_INTERPRETATION = "OBSERVED_DWT_ENDPOINTS"
PHOTONS_RACE_SEED_HISTORY = 8
PHOTONS_RACE_SEED_QUORUM = 3
PHOTONS_EMPTY_HEARTBEAT_LEGACY_LAUNCH_SURROGATE = "LD_ON_FALLING_EDGE"
PHOTONS_LAP_SEMANTICS = "MEAN_LAP_NS_V1"
PHOTONS_LEGACY_PPB_SEMANTICS = "LAP_BASELINE_NS_OFFSET_V1"
# Freeze at START. Keep 60_sec as the historical default for untagged campaigns.
LANTERN_LAP_BOOKEND_WINDOW = "10_min"

PHOTONS_RECOVERY_SCHEMA_VERSION = 1
PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS = 4
PHOTONS_RECOVERY_60_SEC_SECONDS = 60
PHOTONS_RECOVERY_10_MIN_SECONDS = 10 * 60
PHOTONS_RECOVERY_60_MIN_SECONDS = 60 * 60
PHOTONS_RECOVERY_8_HOUR_SECONDS = 8 * 60 * 60
PHOTONS_RECOVERY_24_HOUR_SECONDS = 24 * 60 * 60
PHOTONS_RECOVERY_SECOND_CAPACITY = PHOTONS_RECOVERY_10_MIN_SECONDS + 1
PHOTONS_RECOVERY_MINUTE_CAPACITY = 24 * 60 + 2
PHOTONS_RECOVERY_PROOF_TIMEOUT_S = 180.0
PHOTONS_RECOVERY_VERIFY_TOLERANCE = 1.0e-6
# Cross-representation corroboration only.  Integer N/T and an incrementally
# accumulated Welford mean are mathematically equivalent but do not share the
# same floating-point path.  A large divergence is worth surfacing to the
# operator, but it must never silently choose an older durable ancestor.
PHOTONS_WELFORD_GRAND_RATIO_DIAGNOSTIC_NS = 0.1

# CLOCKS-parity checkpoint testimony. Firmware publishes one compact delta/proof
# per second; Pi PHOTONS persists the literal bounded recovery custody it actually
# observed.  A gap may leave that image temporarily incomplete.  Held restore may
# stage the exact retained suffix (plus exact epoch-origin testimony when useful),
# but PostgreSQL history is never replayed and unseen endpoints are never invented.
PHOTONS_PPB_FIRMWARE_DELTA_SCHEMA = "PHOTONS_PPB_CHECKPOINT_DELTA_V1"
PHOTONS_PPB_PI_CHECKPOINT_SCHEMA = "PI_PHOTONS_PPB_RESTORE_CHECKPOINT_V1"
PHOTONS_RECOVERY_CONFIG_KEY = PHOTONS_SINGLETON_KEY
PHOTONS_RECOVERY_SNAPSHOT_SCHEMA = "PI_PHOTONS_RECOVERY_SNAPSHOT_V1"
PHOTONS_RECOVERY_DESIRED_STATE_SCHEMA = "PI_PHOTONS_RECOVERY_DESIRED_STATE_V1"
PHOTONS_RECOVERY_RECEIPT_SCHEMA = "PI_PHOTONS_RECOVERY_RECEIPT_V1"

TEENSY_CAMPAIGN_START_ACCEPTED_STATUSES = {"start_requested", "flash_cut_requested"}
TEENSY_CAMPAIGN_STOP_ACCEPTED_STATUSES = {"stop_requested"}

# Ingress remains a fast in-memory handoff. Persistence carries much larger
# recovery images: its compressed RAM budget spills to private disk storage.
# Neither path silently discards observations when PostgreSQL falls behind.
PHOTONS_INGRESS_QUEUE_MAXSIZE = 0
PHOTONS_STATE_RETRY_S = 0.25
PHOTONS_PERSIST_RETRY_S = 0.25

# Application-level startup infrastructure admission.  Keep PHOTONS_FRAGMENT
# ingress open while these facts mature, but do not perform durable recovery or
# issue Teensy commands until SYSTEM has proved both planes usable.
STARTUP_INFRASTRUCTURE_REQUIRED = (
    "PI.SYSTEM.POSTGRES",
    "PI.PUBSUB.TEENSY_RPC",
)
STARTUP_INFRASTRUCTURE_POLL_S = 0.5
STARTUP_INFRASTRUCTURE_QUIET_GRACE_S = 5.0
STARTUP_INFRASTRUCTURE_STATUS_LOG_INTERVAL_S = 30.0

# A healthy always-on producer emits PHOTONS_FRAGMENT at 1 Hz.  After a new Pi
# observer or transport generation is admitted, give that canonical stream a
# bounded opportunity to prove survival before issuing any Teensy-side recovery
# RPC.  A newborn PHOTONS producer is intentionally held/silent, so timeout is not
# failure: it is permission to enter the existing firmware recovery court.
PHOTONS_SURVIVAL_FRAGMENT_TIMEOUT_S = 5.0

# Runtime producer-lifetime reconciliation.  PUBSUB transport generation is an
# infrastructure boundary, not by itself proof that the Teensy rebooted.  PHOTONS
# first waits for post-boundary PHOTONS_FRAGMENT descent.  A surviving producer is
# released untouched; only a producer not proved healthy by the stream enters the
# firmware recovery surface and, if newborn/held, exact-N+1 resurrection.
PHOTONS_RUNTIME_RECOVERY_POLL_S = 0.25
PHOTONS_RUNTIME_RECOVERY_BARRIER_LOG_S = 30.0

# Worker-owned queue control. Once a Phase-2 worker starts, no other thread may
# remove entries from its data queue. Recovery/maintenance request retirement
# from the owner and wait for an explicit acknowledgement instead.
PHOTONS_QUEUE_OWNER_WAIT_LOG_S = 30.0
PHOTONS_QUEUE_OWNER_CONTROL_TIMEOUT_S = 180.0

# SYSTEM owns these platform/context objects.  PHOTONS copies them transitively
# and does not derive replacement values or reinterpret their scientific meaning.
SYSTEM_CONTEXT_FIELDS = (
    "pi",
    "network",
    "environment",
    "rtd",
    "temperature",
    "location",
    "gnss",
    "power",
)


# ---------------------------------------------------------------------
# Live state
# ---------------------------------------------------------------------

# One ordered owner, one save/restore transaction, independent of campaign.
_analysis = AnalysisState()
_normalizer = _analysis.normalizer
_stability = _analysis.stability
_temperature_stats = _analysis.temperature
_temperature_target = TemperatureTarget("PHOTONS")
_checkpoint_store = CheckpointStore(open_db)

_state_lock = threading.Lock()
_calibration = Automatic(open_db)
_nor15_enabled = False
_nor14_rise = False  # Ambient preference, independent of recovered LAP rows.
_NOR14_RISE_PATH = ZPNET_ROOT.parent / ".local/state/zpnet/photons-nor14-rise"

_campaign_lock = threading.Lock()
_recovery_lock = threading.RLock()
_subsystem_lifecycle_lock = threading.RLock()
_subsystem_lifecycle_known = threading.Event()
_subsystem_enabled = threading.Event()
# Publication and persistence have independent owners. Database writes/retries
# must not hold the state worker's lock. A boundary needing both owners takes
# _maintenance_lock first, then _persistence_lock. Destructive bulk maintenance
# also uses the existing owner-quiescence handshakes before changing storage.
_maintenance_lock = threading.RLock()
_persistence_lock = threading.RLock()

# Bounded process-local diagnostics only: never part of canonical measurements,
# persistence items, rollback state or recovery authority. REPORT copies only
# these small completed records; no diagnostic lock spans scientific work.
_cadence_started_ns = time.monotonic_ns()
_cadence_lock = threading.Lock()
_cadence_samples = deque(maxlen=120)
_cadence_sample_count = 0
# The state worker alone owns these counters. Collections on another thread
# are not charged as its GC work; thread CPU vs elapsed time exposes waiting.
_cadence_state_thread_id = None
_cadence_gc_started_ns = 0
_cadence_gc_totals = [(0, 0, 0), (0, 0, 0), (0, 0, 0)]


def _cadence_gc_callback(phase, info):
    global _cadence_gc_started_ns
    if threading.get_ident() != _cadence_state_thread_id:
        return
    if phase == "start":
        _cadence_gc_started_ns = time.monotonic_ns()
    else:
        elapsed = time.monotonic_ns() - _cadence_gc_started_ns
        generation = info["generation"]
        count, duration, collected = _cadence_gc_totals[generation]
        _cadence_gc_totals[generation] = (count + 1, duration + elapsed,
                                        collected + info["collected"])


def _cadence_mark(timing, name):
    now = time.monotonic_ns()
    cpu = time.thread_time_ns()
    # Read existing scalar tuples before allocating diagnostic containers. GC
    # triggered by the instrumentation itself then belongs to the next span,
    # just as its elapsed time does. No locks, logging or object-graph inspection
    # execute in the collector callback, and GC policy is never changed.
    g0, g1, g2 = _cadence_gc_totals
    timing["stages_ms"][name] = (now - timing["last_ns"]) / 1_000_000
    timing["stage_cpu_ms"][name] = (cpu - timing["last_cpu_ns"]) / 1_000_000
    previous = timing["last_gc"]
    current = (g0, g1, g2)
    timing["stage_gc"][name] = {
        "collections": [new[0] - old[0] for old, new in zip(previous, current)],
        "elapsed_ms": [(new[1] - old[1]) / 1_000_000 for old, new in zip(previous, current)],
        "collected": [new[2] - old[2] for old, new in zip(previous, current)],
    }
    timing["last_ns"] = now
    timing["last_cpu_ns"] = cpu
    timing["last_gc"] = current
    return now


def _record_cadence(timing, photons, ingress_monotonic,
                    publish_started_ns, publish_returned_ns):
    global _cadence_sample_count
    stats = photons["photons"]["stats"]
    sample = {
        "sequence": photons["sequence"],
        "reset_count": stats["reset_count"],
        "update_count": stats["update_count"],
        "publish_started_monotonic_ns": publish_started_ns,
        "publish_returned_monotonic_ns": publish_returned_ns,
        "ingress_to_publish_ms": (publish_started_ns / 1_000_000_000 -
                                  ingress_monotonic) * 1000,
        "state_total_ms": (timing["last_ns"] - timing["started_ns"]) / 1_000_000,
        "stages_ms": timing["stages_ms"],
        "stage_cpu_ms": timing["stage_cpu_ms"],
        "stage_gc": timing["stage_gc"],
    }
    with _cadence_lock:
        _cadence_sample_count += 1
        sample["sample_id"] = _cadence_sample_count
        _cadence_samples.append(sample)


def _cadence_report():
    with _cadence_lock:
        report = {"started_monotonic_ns": _cadence_started_ns,
                  "capacity": _cadence_samples.maxlen,
                  "sample_count": _cadence_sample_count,
                  "samples": list(_cadence_samples)}
    # Completed samples are never mutated. Copy after releasing the lock so
    # REPORT serialization cannot hold up the state owner's diagnostic append.
    report["samples"] = copy.deepcopy(report["samples"])
    report["runtime"] = {"python": sys.version.split()[0],
                         "gc_enabled": gc.isenabled(),
                         "gc_thresholds": list(gc.get_threshold()),
                         "gc_scope": "STATE_WORKER_THREAD"}
    return report

_fragment_queue: queue.Queue[Payload] = queue.Queue(maxsize=PHOTONS_INGRESS_QUEUE_MAXSIZE)
_persist_queue = PersistenceQueue()
_state_worker_started = threading.Event()
_persistence_worker_started = threading.Event()
_campaign_control_ready = threading.Event()
_recovery_proof_durable = threading.Event()

# Data queues remain permanently single-consumer after worker ownership begins.
# These scalar control handoffs ask the owner to retire its own queued values;
# requesters never remove entries from somebody else's queue.
_state_queue_retire_control_lock = threading.Lock()
_state_queue_retire_requested = threading.Event()
_state_queue_retire_completed = threading.Event()
_state_queue_retire_reason = ""
_state_queue_retire_result = 0

_persist_queue_retire_control_lock = threading.Lock()
_persist_queue_retire_requested = threading.Event()
_persist_queue_retire_completed = threading.Event()
_persist_queue_retire_reason = ""
_persist_queue_retire_result = 0

# Destructive maintenance first quiesces both queue owners. Owners continue to
# service retirement control while held, but they do not consume ordinary data.
_maintenance_control_lock = threading.Lock()
_maintenance_queue_hold = threading.Event()
_state_worker_maintenance_quiescent = threading.Event()
_persistence_worker_maintenance_quiescent = threading.Event()

_latest_fragment: Optional[Payload] = None
_latest_fragment_received_monotonic: Optional[float] = None
_latest_fragment_received_utc: Optional[str] = None
_latest_photons: Optional[Payload] = None

# One active Pi lifecycle plus any STOP-requested lifecycle whose firmware-authored
# final fragment has not yet crossed the state worker.  Teensy owns the actual
# recording boundaries; these structures contribute only durable Pi provenance.
_active_campaign: Optional[Dict[str, Any]] = None
_closing_campaigns: List[Dict[str, Any]] = []

_fragments_received = 0
_fragments_queued = 0
_fragments_processed = 0
_photons_published = 0
_rows_persisted = 0
_fragments_rejected = 0
_disabled_ingress_dropped = 0
_ingress_queue_depth_max = 0
_persist_queue_depth_max = 0
_system_report_retry_count = 0
_persistence_retry_count = 0
_startup_infrastructure_wait_count = 0
_startup_infrastructure_wait_seconds_last = 0.0
_last_startup_infrastructure_wait: Optional[Dict[str, Any]] = None
_campaign_start_count = 0
_campaign_stop_count = 0
_stale_campaign_retire_count = 0
_stats_reset_requests = 0
_stats_reset_success = 0
_stats_reset_failures = 0
# Operator STATS_RESET is control-plane asynchronous.  A short worker owns only
# producer-side arming so the command RPC can return immediately.  Completion is
# witnessed by the normal ordered persistence path when it commits canonical row 1
# of the requested firmware statistics epoch.
_stats_reset_control_lock = threading.Lock()
_stats_reset_in_progress = threading.Event()
_stats_reset_pending: Optional[Dict[str, Any]] = None
_report_photons_requests = 0
_report_stats_requests = 0
_clear_count = 0
_delete_count = 0
_truncate_count = 0
_flash_cut_count = 0
_inject_problem_requests = 0
_inject_problem_failures = 0
_last_maintenance: Optional[Dict[str, Any]] = None
_last_campaign_transition: Optional[Dict[str, Any]] = None
_last_structural_rejection: Optional[Dict[str, Any]] = None
_last_system_report_failure: Optional[Dict[str, Any]] = None
_last_persistence_failure: Optional[Dict[str, Any]] = None
_recovery_proof_expected: Optional[Dict[str, Any]] = None
_recovery_proof_persisted: Optional[Dict[str, Any]] = None
# LIVE_PRODUCER_ADOPT temporarily owns rolling-custody reconciliation while
# the ordinary state worker catches the retained restart backlog.  Healthy startup
# does not query/export producer rings: any Pi observation gap remains explicit and
# the literal checkpoint warms forward from ordinary PHOTONS_FRAGMENT deltas.  This
# is transaction ownership, not a validity flag: outside this narrow startup court,
# producer-declared rolling custody loss remains an immediate HARD_FAILURE.
_startup_live_adopt_custody_active = threading.Event()
_recovery_status: Dict[str, Any] = {
    "schema": "PHOTONS_PI_RECOVERY_V1",
    "state": "NOT_STARTED",
    "enabled": True,
}
_recovery_attempt_count = 0
_recovery_restore_count = 0
_recovery_partial_history_restore_count = 0
_recovery_live_adopt_count = 0
_recovery_cold_start_count = 0
_recovery_failure_count = 0

_runtime_recovery_hold = threading.Event()
_runtime_recovery_monitor_started = threading.Event()
_runtime_recovery_generation = 0
_runtime_recovery_count = 0
_runtime_recovery_surviving_reattach_count = 0
_runtime_recovery_failure_count = 0
_runtime_recovery_rows_retired = 0
_runtime_recovery_last: Optional[Dict[str, Any]] = None

_ppb_checkpoint_lock = threading.RLock()
_ppb_checkpoint_changed = threading.Condition(_ppb_checkpoint_lock)
_ppb_checkpoint_runtime: Optional[Dict[str, Any]] = None
_ppb_checkpoint_rows_verified = 0
_ppb_checkpoint_recoverable_rows = 0
_ppb_checkpoint_warming_rows = 0
_ppb_checkpoint_gap_count = 0
_ppb_checkpoint_ingest_failure_count = 0
_ppb_checkpoint_last_ingest_failure: Optional[Dict[str, Any]] = None
_ppb_checkpoint_reacquire_requested = threading.Event()
_ppb_checkpoint_reacquire_worker_started = threading.Event()
_ppb_checkpoint_reacquire_request_count = 0
_ppb_checkpoint_reacquire_success_count = 0
_ppb_checkpoint_reacquire_failure_count = 0
_ppb_checkpoint_reacquire_last_result: Optional[Dict[str, Any]] = None
_ppb_checkpoint_reacquire_last_failure: Optional[Dict[str, Any]] = None

OPERATIONAL_STATE_SCHEMA = "PI_SUBSYSTEM_OPERATIONAL_STATE_V1"
OPERATIONAL_STATE_STARTING = "STARTING"
OPERATIONAL_STATE_DISABLED = "DISABLED"
OPERATIONAL_STATE_RECOVERING = "RECOVERING"
OPERATIONAL_STATE_RUNNING = "RUNNING"
OPERATIONAL_STATE_HARD_FAILURE = "HARD_FAILURE"

_operational_state_lock = threading.Lock()
_operational_state: Dict[str, Any] = {
    "schema": OPERATIONAL_STATE_SCHEMA,
    "subsystem": "PHOTONS",
    "state": OPERATIONAL_STATE_STARTING,
    "entered_at_utc": None,
    "reason": "process_initialization",
    "source": "RUN",
    "details": {},
}
_hard_failure_event = threading.Event()
_hard_failure_lock = threading.Lock()
_hard_failure_entries = 0
_hard_failure_ingress_dropped = 0
_hard_failure_state_dropped = 0
_hard_failure_persistence_dropped = 0
_last_hard_failure: Optional[Dict[str, Any]] = None

# One general operator repair lane.  It may use read-only live-producer
# reacquisition, an implicit STATS_RESET, or full Phase-5 recovery as needed.
_repair_lock = threading.Lock()
_repair_event = threading.Event()
_repair_requests = 0
_repair_success = 0
_repair_failures = 0
_last_repair: Optional[Dict[str, Any]] = None



# ---------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------

def _utc_now_z() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _operational_state_snapshot() -> Dict[str, Any]:
    with _operational_state_lock:
        return copy.deepcopy(_operational_state)


def _hard_failure_active() -> bool:
    return _hard_failure_event.is_set()


def _repair_active() -> bool:
    return _repair_event.is_set()


def _servo_ready():
    # No lifecycle/state locks under the command lock. Maintenance first
    # closes admission, then disarms before it takes ownership of the stream.
    return (_subsystem_lifecycle_known.is_set() and _subsystem_enabled.is_set()
            and _campaign_control_ready.is_set()
            and _operational_state["state"] == OPERATIONAL_STATE_RUNNING
            and not (_runtime_recovery_hold.is_set() or _maintenance_queue_hold.is_set()
                     or _stats_reset_in_progress.is_set() or _repair_active() or _hard_failure_active()))


_servo = High1Servo(_laser_dac, _servo_ready, lambda: _latest_fragment_received_monotonic,
                    hold_path=ZPNET_ROOT.parent / ".local/state/zpnet/photons-nor12-hold")


def _subsystem_lifecycle_surface() -> Dict[str, Any]:
    return {
        "known": _subsystem_lifecycle_known.is_set(),
        "enabled": _subsystem_enabled.is_set(),
    }


def _set_operational_state(
    state: str,
    *,
    reason: Optional[str] = None,
    source: Optional[str] = None,
    details: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Publish one process-local PHOTONS lifecycle state; HARD_FAILURE is latched."""
    global _operational_state

    normalized = str(state or "").strip().upper()
    if normalized not in {
        OPERATIONAL_STATE_STARTING,
        OPERATIONAL_STATE_DISABLED,
        OPERATIONAL_STATE_RECOVERING,
        OPERATIONAL_STATE_RUNNING,
        OPERATIONAL_STATE_HARD_FAILURE,
    }:
        raise ValueError(f"unsupported PHOTONS operational state {state!r}")

    with _operational_state_lock:
        if (
            str(_operational_state.get("state") or "") == OPERATIONAL_STATE_HARD_FAILURE
            and normalized != OPERATIONAL_STATE_HARD_FAILURE
        ):
            return copy.deepcopy(_operational_state)
        _operational_state = {
            "schema": OPERATIONAL_STATE_SCHEMA,
            "subsystem": "PHOTONS",
            "state": normalized,
            "entered_at_utc": _utc_now_z(),
            "reason": str(reason or ""),
            "source": str(source or ""),
            "details": copy.deepcopy(details or {}),
        }
        return copy.deepcopy(_operational_state)


def _enter_hard_failure(
    reason: str,
    details: Dict[str, Any],
    *,
    source: str,
) -> Dict[str, Any]:
    """Latch PHOTONS inert without exiting so systemd cannot erase the failure."""
    global _hard_failure_entries
    global _last_hard_failure
    global _recovery_status

    with _hard_failure_lock:
        if _hard_failure_active():
            return _operational_state_snapshot()

        context = {
            "fragment_queue_depth": _fragment_queue.qsize(),
            "persist_queue_depth": _persist_queue.qsize(),
            "state_worker_started": _state_worker_started.is_set(),
            "persistence_worker_started": _persistence_worker_started.is_set(),
            "campaign_control_ready": _campaign_control_ready.is_set(),
            "latest_fragment_sequence": (
                _latest_fragment.get("sequence")
                if isinstance(_latest_fragment, dict)
                else None
            ),
            "latest_photons_sequence": (
                _latest_photons.get("sequence")
                if isinstance(_latest_photons, dict)
                else None
            ),
        }
        failure_details = {
            "failure": copy.deepcopy(details or {}),
            "context": context,
            "action": (
                "PHOTONS is latched in HARD_FAILURE. No new canonical/persistent testimony "
                "or campaign mutation will occur. Read-only reports remain available."
            ),
        }

        _hard_failure_event.set()
        _servo.suspend("HARD FAILURE")
        _campaign_control_ready.clear()
        _hard_failure_entries += 1
        snapshot = _set_operational_state(
            OPERATIONAL_STATE_HARD_FAILURE,
            reason=reason,
            source=source,
            details=failure_details,
        )
        _last_hard_failure = copy.deepcopy(snapshot)
        with _recovery_lock:
            _recovery_status = {
                "schema": "PHOTONS_PI_RECOVERY_V1",
                "enabled": True,
                "state": OPERATIONAL_STATE_HARD_FAILURE,
                "updated_at_utc": _utc_now_z(),
                "error": str(reason),
                "hard_failure": copy.deepcopy(snapshot),
            }
        logging.critical(
            "🛑 [photons] HARD_FAILURE LATCHED: reason=%s source=%s; "
            "queues fragment=%d persistence=%d, latest fragment=%s latest canonical=%s. "
            "Optical persistence and campaign mutation are stopped; read-only reports remain available.",
            reason,
            source,
            int(context["fragment_queue_depth"]),
            int(context["persist_queue_depth"]),
            context.get("latest_fragment_sequence"),
            context.get("latest_photons_sequence"),
        )
        return snapshot


def _require_dict(value: Any, path: str) -> Dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f"{path} must be an object")
    return value


def _require_int(value: Any, path: str, *, minimum: int = 0) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(f"{path} must be an integer >= {minimum}; got {value!r}")
    return int(value)


def _require_u32(value: Any, path: str) -> int:
    out = _require_int(value, path)
    if out > 0xFFFFFFFF:
        raise ValueError(f"{path} must fit uint32; got {value!r}")
    return out


def _require_bool(value: Any, path: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{path} must be boolean; got {value!r}")
    return bool(value)


def _require_float(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{path} must be numeric; got {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{path} must be finite; got {value!r}")
    return out


def _validate_recovery_welford(value: Any, path: str) -> Dict[str, Any]:
    obj = _require_dict(value, path)
    n = _require_int(obj.get("n"), f"{path}.n")
    mean = _require_float(obj.get("mean"), f"{path}.mean")
    m2 = _require_float(obj.get("m2"), f"{path}.m2")
    min_value = _require_float(obj.get("min"), f"{path}.min")
    max_value = _require_float(obj.get("max"), f"{path}.max")
    if n == 0:
        if any(value != 0.0 for value in (mean, m2, min_value, max_value)):
            raise ValueError(f"{path} empty Welford must publish zero values")
    elif m2 < 0.0 or min_value > max_value or not (min_value <= mean <= max_value):
        raise ValueError(f"{path} Welford geometry is invalid")
    return {
        "n": n,
        "mean": mean,
        "m2": m2,
        "min": min_value,
        "max": max_value,
    }


def _welford_equivalent(a: Dict[str, Any], b: Dict[str, Any]) -> bool:
    if int(a["n"]) != int(b["n"]):
        return False
    return all(
        abs(float(a[key]) - float(b[key])) <= PHOTONS_RECOVERY_VERIFY_TOLERANCE
        for key in ("mean", "m2", "min", "max")
    )


def _welford_grand_ratio_diagnostic(
    *, welford_mean_ns: float, ratio_mean_ns: float,
) -> Dict[str, Any]:
    """Quantify Welford-vs-N/T drift without granting it custody authority."""
    delta_ns = float(welford_mean_ns) - float(ratio_mean_ns)
    return {
        "schema": "PHOTONS_WELFORD_GRAND_RATIO_DIAGNOSTIC_V1",
        "welford_mean_ns": float(welford_mean_ns),
        "grand_ratio_mean_ns": float(ratio_mean_ns),
        "delta_ns": delta_ns,
        "abs_delta_ns": abs(delta_ns),
        "diagnostic_limit_ns": float(PHOTONS_WELFORD_GRAND_RATIO_DIAGNOSTIC_NS),
        "notable": abs(delta_ns) > PHOTONS_WELFORD_GRAND_RATIO_DIAGNOSTIC_NS,
        "recovery_authority_effect": "NONE_DIAGNOSTIC_ONLY",
    }


def _request_teensy_subsystem_command(
    command: str,
    *,
    accepted_statuses: set[str],
    args: Optional[dict] = None,
) -> Dict[str, Any]:
    """Delegate ENABLE/DISABLE to the firmware and require its physical verdict."""
    kwargs: Dict[str, Any] = {
        "machine": "TEENSY",
        "subsystem": SUBSYSTEM,
        "command": command,
    }
    if args:
        kwargs["args"] = copy.deepcopy(args)
    response = send_command(**kwargs)
    payload = response.get("payload") if isinstance(response, dict) else None
    status = str(payload.get("status") or "") if isinstance(payload, dict) else ""
    if (
        not isinstance(response, dict)
        or not response.get("success")
        or not isinstance(payload, dict)
        or status not in accepted_statuses
    ):
        raise RuntimeError(
            f"Teensy PHOTONS.{command} rejected: status={status!r} response={response!r}"
        )
    return copy.deepcopy(payload)


def _request_teensy_campaign_command(
    command: str,
    *,
    campaign: Optional[str] = None,
    accepted_statuses: set[str],
) -> Dict[str, Any]:
    """Send one PHOTONS lifecycle command and require an explicit firmware verdict."""
    args = {"campaign": campaign} if campaign is not None else None
    if args is None:
        response = send_command(
            machine="TEENSY",
            subsystem=SUBSYSTEM,
            command=command,
        )
    else:
        response = send_command(
            machine="TEENSY",
            subsystem=SUBSYSTEM,
            command=command,
            args=args,
        )
    payload = response.get("payload") if isinstance(response, dict) else None
    status = str(payload.get("status") or "") if isinstance(payload, dict) else ""
    if (
        not isinstance(response, dict)
        or not response.get("success")
        or not isinstance(payload, dict)
        or status not in accepted_statuses
    ):
        raise RuntimeError(
            f"Teensy PHOTONS.{command} rejected: status={status!r} response={response!r}"
        )
    return response


def _validate_firmware_campaign(
    fragment: Payload,
    sequence: int,
) -> Optional[Dict[str, Any]]:
    """Validate optional Teensy-authored LANTERN_FRAGMENT_V1 testimony."""
    raw = fragment.get("campaign")
    if raw is None:
        return None
    campaign = _require_dict(raw, "PHOTONS_FRAGMENT.campaign")
    if campaign.get("schema") != LANTERN_FRAGMENT_SCHEMA:
        raise ValueError(
            f"unsupported PHOTONS campaign schema {campaign.get('schema')!r}"
        )

    name = str(campaign.get("campaign") or "").strip()
    if not name:
        raise ValueError("PHOTONS_FRAGMENT.campaign.campaign is required")

    start_after = _require_int(
        campaign.get("start_after_sequence"),
        "PHOTONS_FRAGMENT.campaign.start_after_sequence",
        minimum=1,
    )
    if start_after >= sequence:
        raise ValueError(
            "PHOTONS campaign boundary is not strictly before its public row: "
            f"start_after_sequence={start_after} sequence={sequence}"
        )

    public_count = _require_int(
        campaign.get("public_count"),
        "PHOTONS_FRAGMENT.campaign.public_count",
        minimum=1,
    )
    expected_public_count = sequence - start_after
    if public_count != expected_public_count:
        raise ValueError(
            "PHOTONS campaign public-count/boundary arithmetic mismatch: "
            f"public_count={public_count} expected={expected_public_count} "
            f"sequence={sequence} start_after_sequence={start_after}"
        )
    final = campaign.get("final")
    if not isinstance(final, bool):
        raise ValueError("PHOTONS_FRAGMENT.campaign.final must be boolean")

    stop_after = campaign.get("stop_after_sequence")
    if final:
        stop_after = _require_int(
            stop_after,
            "PHOTONS_FRAGMENT.campaign.stop_after_sequence",
            minimum=1,
        )
        if stop_after != sequence:
            raise ValueError(
                "final PHOTONS campaign row must own its STOP boundary: "
                f"stop_after_sequence={stop_after} sequence={sequence}"
            )
    elif stop_after is not None:
        raise ValueError(
            "non-final PHOTONS campaign row must not publish stop_after_sequence"
        )

    stats = _require_dict(campaign.get("stats"), "PHOTONS_FRAGMENT.campaign.stats")
    lap_count = _require_int(
        stats.get("lap_count"),
        "PHOTONS_FRAGMENT.campaign.stats.lap_count",
    )
    total_ns = _require_int(
        stats.get("total_lap_gnss_ns"),
        "PHOTONS_FRAGMENT.campaign.stats.total_lap_gnss_ns",
    )
    instrument = _require_dict(fragment.get("photons"), "PHOTONS_FRAGMENT.photons")
    instrument_stats = _require_dict(
        instrument.get("stats"), "PHOTONS_FRAGMENT.photons.stats"
    )
    custody_lap_count = _require_int(
        instrument_stats.get("custody_lap_count"),
        "PHOTONS_FRAGMENT.photons.stats.custody_lap_count",
    )
    custody_total_ns = _require_int(
        instrument_stats.get("custody_total_lap_gnss_ns"),
        "PHOTONS_FRAGMENT.photons.stats.custody_total_lap_gnss_ns",
    )
    if lap_count > custody_lap_count or total_ns > custody_total_ns:
        raise ValueError(
            "PHOTONS campaign population exceeds monotonic instrument custody: "
            f"campaign_n={lap_count} custody_n={custody_lap_count} "
            f"campaign_total={total_ns} custody_total={custody_total_ns}"
        )

    if lap_count == 0:
        if total_ns != 0:
            raise ValueError("zero-lap PHOTONS campaign has nonzero total_lap_gnss_ns")
        if stats.get("sample_count") is not None or stats.get("mean_lap_ns") is not None:
            raise ValueError("zero-lap PHOTONS campaign must not publish lap mean testimony")
    else:
        if total_ns == 0:
            raise ValueError("nonempty PHOTONS campaign has zero total_lap_gnss_ns")
        sample_count = _require_int(
            stats.get("sample_count"),
            "PHOTONS_FRAGMENT.campaign.stats.sample_count",
            minimum=1,
        )
        if sample_count != lap_count:
            raise ValueError(
                "PHOTONS campaign sample-count mismatch: "
                f"lap_count={lap_count} sample_count={sample_count}"
            )
        mean_lap_ns = _require_float(
            stats.get("mean_lap_ns"), "PHOTONS_FRAGMENT.campaign.stats.mean_lap_ns"
        )
        if abs(mean_lap_ns - total_ns / lap_count) > PHOTONS_RECOVERY_VERIFY_TOLERANCE:
            raise ValueError("PHOTONS campaign mean does not close with N/T")

    return copy.deepcopy(campaign)


def _fetch_system_report() -> Dict[str, Any]:
    """Pull SYSTEM context and bound its observation time by the RPC round trip."""
    started = time.monotonic()
    started_utc = time.time()
    response = send_command(
        machine="PI",
        subsystem="SYSTEM",
        command="REPORT",
        retries=1,
        retry_delay_s=0.0,
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    if not isinstance(response, dict) or not response.get("success") or not isinstance(payload, dict):
        raise RuntimeError(f"SYSTEM.REPORT unavailable: {response!r}")
    result = copy.deepcopy(payload)
    elapsed = time.monotonic() - started
    result["_pi_context_timing"] = {
        "monotonic": started + elapsed / 2,
        "context_at_utc": datetime.fromtimestamp(started_utc + elapsed / 2, timezone.utc).isoformat(),
        "round_trip_ms": elapsed * 1000,
    }
    return result


class _AcquisitionRestartRequired(RuntimeError):
    """A producer calibration/acquisition cutover requires matching held firmware."""


def _acquisition_epoch_migration() -> Optional[Dict[str, Any]]:
    """Retire incompatible producer calibration/acquisition ancestry once."""
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute("""
            SELECT id, payload #> '{photons,stats,acquisition_id}' AS acquisition_id
            FROM campaign_detail
            WHERE campaign_type = %s AND payload #>> '{photons,source}' = %s
            ORDER BY id DESC LIMIT 1
        """, (CAMPAIGN_TYPE_LANTERN, "PD200T_REAL_RACE"))
        row = cur.fetchone()
    if row is None or row["acquisition_id"] == ACQUISITION_ID:
        return None
    return {
        "schema": "PHOTONS_ACQUISITION_EPOCH_MIGRATION_V1",
        "from_acquisition_id": row["acquisition_id"],
        "acquisition_id": ACQUISITION_ID,
        "previous_detail_id": int(row["id"]),
        "to_source": "PD200T_REAL_RACE",
        "historical_detail_rows_preserved": _count_current_lantern_details(),
        "producer_action": "COLD_START_NEW_ACQUISITION_EPOCH",
    }


def _close_lantern_for_acquisition(active_master, migration) -> None:
    """Close old corrected acquisition custody only after startup proves a held producer.

    A reflashed producer cannot author the old campaign's final fragment. Record
    its last durable boundary as interrupted; never fabricate a physical STOP.
    """
    campaign = str(active_master["campaign"])
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute("""
            SELECT id, ts FROM campaign_detail
            WHERE campaign_type = %s AND campaign = %s
            ORDER BY id DESC LIMIT 1
        """, (CAMPAIGN_TYPE_LANTERN, campaign))
        last = cur.fetchone()
        closure = {
            "stopped_at": last["ts"].isoformat() if last else active_master["started_at"],
            "interrupted_at": _utc_now_z(),
            "stop_reason": "ACQUISITION_EPOCH_CUTOVER",
            "stop_boundary_pending": False,
            "stop_boundary_contract": "LAST_DURABLE_ROW_AFTER_PRODUCER_REBOOT",
            "acquisition_cutover": dict(
                migration, last_campaign_detail_id=int(last["id"]) if last else None,
            ),
        }
        cur.execute("""
            UPDATE campaign_master
            SET active = false, payload = payload || %s::jsonb
            WHERE id = %s AND campaign_type = %s AND campaign = %s AND active = true
        """, (json.dumps(closure), int(active_master["campaign_id"]),
              CAMPAIGN_TYPE_LANTERN, campaign))
        if cur.rowcount != 1:
            raise RuntimeError("acquisition cutover did not close exactly one active LANTERN master")
    logging.warning(
        "[photons/acquisition] closed interrupted campaign '%s' at durable detail=%s; history preserved",
        campaign, int(last["id"]) if last else None,
    )


def _read_startup_system_feature(name: str) -> Dict[str, Any]:
    """Read one SYSTEM readiness leaf without hiding malformed successful testimony."""
    try:
        response = send_command(
            machine="PI",
            subsystem="SYSTEM",
            command="GET_FEATURE",
            args={"name": name},
            retries=1,
            retry_delay_s=0.0,
        )
    except Exception as exc:
        return {
            "name": name,
            "known": False,
            "status": "UNAVAILABLE",
            "detail": f"SYSTEM.GET_FEATURE unavailable: {exc}",
        }

    if not isinstance(response, dict):
        raise RuntimeError(
            f"SYSTEM.GET_FEATURE {name} returned malformed response: {response!r}"
        )
    if not response.get("success"):
        return {
            "name": name,
            "known": False,
            "status": "UNAVAILABLE",
            "detail": str(response.get("message") or "SYSTEM.GET_FEATURE unavailable"),
        }

    payload = response.get("payload")
    if not isinstance(payload, dict):
        raise RuntimeError(
            f"SYSTEM.GET_FEATURE {name} returned no payload: {response!r}"
        )
    observed_name = str(payload.get("name") or "").strip().upper()
    if observed_name != name:
        raise RuntimeError(
            f"SYSTEM.GET_FEATURE identity mismatch: requested={name} observed={observed_name!r}"
        )
    known = payload.get("known")
    if not isinstance(known, bool):
        raise RuntimeError(
            f"SYSTEM.GET_FEATURE {name} payload.known must be boolean: {payload!r}"
        )
    status = str(payload.get("status") or "").strip().upper()
    if not status:
        raise RuntimeError(
            f"SYSTEM.GET_FEATURE {name} omitted status: {payload!r}"
        )

    result: Dict[str, Any] = {
        "name": name,
        "known": known,
        "status": status,
    }
    for key in ("age_s", "ttl_s", "expired", "generation"):
        if key in payload:
            result[key] = copy.deepcopy(payload.get(key))

    if name == "PI.PUBSUB.TEENSY_RPC" and known and status == "NOMINAL":
        if payload.get("expired") is not False:
            raise RuntimeError(
                "PI.PUBSUB.TEENSY_RPC is NOMINAL without an unexpired lease: "
                f"{payload!r}"
            )
        generation = payload.get("generation")
        if isinstance(generation, bool) or not isinstance(generation, int) or generation <= 0:
            raise RuntimeError(
                "PI.PUBSUB.TEENSY_RPC is NOMINAL without a positive transport generation: "
                f"{payload!r}"
            )

    return result


def _wait_for_startup_infrastructure() -> Dict[str, Any]:
    """Wait for PostgreSQL and semantic Teensy RPC before Phase-5 recovery."""
    global _startup_infrastructure_wait_count
    global _startup_infrastructure_wait_seconds_last
    global _last_startup_infrastructure_wait

    started = time.monotonic()
    last_log_at = started
    last_signature: Optional[Tuple[Tuple[str, str, bool], ...]] = None
    logged_wait = False
    checks = 0
    with _state_lock:
        _startup_infrastructure_wait_count += 1

    while True:
        checks += 1
        observed = [
            _read_startup_system_feature(name)
            for name in STARTUP_INFRASTRUCTURE_REQUIRED
        ]
        blockers = [
            item for item in observed
            if not item.get("known") or item.get("status") != "NOMINAL"
        ]
        now = time.monotonic()
        waited = now - started
        snapshot = {
            "ts_utc": _utc_now_z(),
            "status": "NOMINAL" if not blockers else "WAITING",
            "checks": int(checks),
            "waited_s": round(float(waited), 3),
            "required": copy.deepcopy(observed),
            "blockers": copy.deepcopy(blockers),
        }
        with _state_lock:
            _last_startup_infrastructure_wait = copy.deepcopy(snapshot)

        if not blockers:
            with _state_lock:
                _startup_infrastructure_wait_seconds_last = float(waited)
            if logged_wait:
                logging.info(
                    "✅ [photons/startup] infrastructure admitted after %.1fs: "
                    "PI.SYSTEM.POSTGRES=NOMINAL PI.PUBSUB.TEENSY_RPC=NOMINAL",
                    waited,
                )
            return copy.deepcopy(snapshot)

        signature = tuple(
            (
                str(item.get("name") or "?"),
                str(item.get("status") or "UNAVAILABLE"),
                bool(item.get("known")),
            )
            for item in blockers
        )
        should_log = bool(
            waited >= STARTUP_INFRASTRUCTURE_QUIET_GRACE_S
            and (
                not logged_wait
                or signature != last_signature
                or now - last_log_at >= STARTUP_INFRASTRUCTURE_STATUS_LOG_INTERVAL_S
            )
        )
        if should_log:
            detail = ", ".join(
                f"{item.get('name')}={item.get('status')}"
                + ("" if item.get("known") else "(unknown)")
                for item in blockers
            )
            logging.info(
                "⏳ [photons/startup] waiting for application infrastructure "
                "(%.1fs): %s",
                waited,
                detail,
            )
            logged_wait = True
            last_log_at = now
            last_signature = signature

        time.sleep(STARTUP_INFRASTRUCTURE_POLL_S)


def _validate_race_geometry(race: Dict[str, Any], path: str) -> None:
    hz = _require_int(race.get("cadence_hz"), f"{path}.cadence_hz")
    ns = _require_int(race.get("cadence_ns"), f"{path}.cadence_ns")
    pulse = _require_int(race.get("pulse_ns"), f"{path}.pulse_ns", minimum=1)
    if race.get("accounting") == "TIMEPOP_CADENCE_V1":
        # Firmware reports its configured pulse; the Pi does not own a second
        # copy of the commissioning setting. It must fit every legal cadence.
        if pulse >= PHOTONS_CADENCE_MIN_NS:
            raise ValueError(f"{path}: pulse width exceeds cadence budget: {pulse}")
        if not PHOTONS_CADENCE_MIN_NS <= ns <= PHOTONS_CADENCE_MAX_NS:
            raise ValueError(f"{path}: cadence interval out of range: {ns}")
        if hz != 1000000000 // ns:
            raise ValueError(f"{path}: cadence Hz/ns disagree")
    elif pulse != PHOTONS_RACE_PULSE_NS:
        raise ValueError(f"{path}: unexpected historical pulse width {pulse}")
    elif (hz, ns) != (PHOTONS_RACE_CADENCE_HZ, PHOTONS_RACE_CADENCE_NS):
        raise ValueError(f"{path}: historical return-driven cadence must be zero")


def _validate_race_capture_gate(race: Dict[str, Any], path: str) -> None:
    """Validate rejected-edge testimony separately from flight accounting."""
    fields = ("spurious_count_total", "spurious_this_fragment")
    reasons = ("early", "duplicate", "late", "unarmed")
    reason_fields = tuple(f"spurious_{reason}_{suffix}" for reason in reasons
                          for suffix in ("count_total", "this_fragment"))
    bounds = ("capture_min_ns", "capture_max_ns",
              "capture_min_cycles", "capture_max_cycles")
    if "capture_gate" not in race:
        if any(field in race for field in fields + reason_fields + bounds):
            raise ValueError(f"{path}: spurious counts are missing their capture gate contract")
        return  # Historical rows predate capture gating; do not invent zeroes.
    if race["capture_gate"] not in ("TOTAL_MEAN_6SD_V1", "EXPLICIT_WINDOW_V1"):
        raise ValueError(f"{path}: unknown capture gate contract")
    total = _require_int(race.get(fields[0]), f"{path}.{fields[0]}")
    fragment = _require_int(race.get(fields[1]), f"{path}.{fields[1]}")
    if total > 0xFFFFFFFFFFFFFFFF or fragment > total:
        raise ValueError(f"{path}: impossible spurious edge counts")
    if race["capture_gate"] == "EXPLICIT_WINDOW_V1":
        low_ns, high_ns, low_cycles, high_cycles = (
            _require_int(race.get(field), f"{path}.{field}", minimum=1)
            for field in bounds)
        if not (low_ns < high_ns <= 0xFFFFFFFF and
                low_cycles <= high_cycles <= 0x7FFFFFFF):
            raise ValueError(f"{path}: impossible acquisition window bounds")
        reason_total = reason_fragment = 0
        for reason in reasons:
            total_key = f"spurious_{reason}_count_total"
            fragment_key = f"spurious_{reason}_this_fragment"
            rt = _require_int(race.get(total_key), f"{path}.{total_key}")
            rf = _require_int(race.get(fragment_key), f"{path}.{fragment_key}")
            if rt > 0xFFFFFFFFFFFFFFFF or rf > rt:
                raise ValueError(f"{path}: impossible {reason} edge counts")
            reason_total += rt
            reason_fragment += rf
        if (reason_total, reason_fragment) != (total, fragment):
            raise ValueError(f"{path}: spurious reason counts do not close")
    elif any(field in race for field in reason_fields + bounds):
        raise ValueError(f"{path}: explicit window fields under a historical gate contract")
    # A shot can reject many edges and still complete or be MISSED. These counts
    # never enter attempts = completed + missed + pending or the flight Welford.


def _validate_race_relaunch_accounting(race: Dict[str, Any], path: str) -> None:
    """Prove accounting under the producer-authored historical or cadence contract."""
    attempts = _require_int(race.get("attempt_count_total"), f"{path}.attempt_count_total")
    completed = _require_int(race.get("completed_count_total"), f"{path}.completed_count_total")
    attempts_fragment = _require_int(race.get("attempts_this_fragment"), f"{path}.attempts_this_fragment")
    completed_fragment = _require_int(race.get("completed_this_fragment"), f"{path}.completed_this_fragment")
    if attempts_fragment > attempts or completed_fragment > completed:
        raise ValueError(f"{path}: fragment race counts exceed lifetime counts")

    if race.get("accounting") == "TIMEPOP_CADENCE_V1":
        _validate_race_geometry(race, path)
        missed = _require_int(race.get("missed_count_total"), f"{path}.missed_count_total")
        missed_fragment = _require_int(race.get("missed_this_fragment"), f"{path}.missed_this_fragment")
        pending = _require_int(race.get("pending_return_count"), f"{path}.pending_return_count")
        previous = _require_int(race.get("pending_return_count_previous"), f"{path}.pending_return_count_previous")
        if pending > 1 or previous > 1 or missed_fragment > missed:
            raise ValueError(f"{path}: impossible pending/missed counts")
        if attempts != completed + missed + pending:
            raise ValueError(f"{path}: lifetime launch/return/missed/pending accounting does not close")
        if previous + attempts_fragment != completed_fragment + missed_fragment + pending:
            raise ValueError(f"{path}: fragment launch/return/missed/pending accounting does not close")
        if pending and not _require_bool(race.get("active"), f"{path}.active"):
            raise ValueError(f"{path}: stopped cadence has a pending return")
        ticks = _require_int(race.get("cadence_tick_count_total"), f"{path}.cadence_tick_count_total")
        ticks_fragment = _require_int(race.get("cadence_ticks_this_fragment"), f"{path}.cadence_ticks_this_fragment")
        if ticks != attempts or ticks_fragment != attempts_fragment:
            raise ValueError(f"{path}: measured cadence launch counts disagree")
        for field in (
            "pending_relaunch_count", "pending_relaunch_count_previous",
            "holdoff_ns", "holdoff_cycles", "holdoff_launches_total",
            "holdoff_last_cycles", "holdoff_min_cycles", "holdoff_max_cycles",
        ):
            if _require_int(race.get(field), f"{path}.{field}") != 0:
                raise ValueError(f"{path}: retired return-driven field {field} is nonzero")
        _require_int(race.get("holdoff_edges_total"), f"{path}.holdoff_edges_total")
        return

    if "accounting" not in race:
        # Historical immediate-relaunch producers had no pending successor.
        # A partial new contract must not be mistaken for that historical shape.
        if any(key.startswith("holdoff_") or key.startswith("pending_relaunch_") for key in race):
            raise ValueError(f"{path}: holdoff testimony is missing its accounting contract")
        if completed != attempts or completed_fragment != attempts_fragment:
            raise ValueError(f"{path}: immediate return/relaunch accounting does not close")
        return

    if race["accounting"] != "RETURN_HOLDOFF_V1":
        raise ValueError(f"{path}: unknown race accounting contract")
    pending = _require_int(race.get("pending_relaunch_count"), f"{path}.pending_relaunch_count")
    previous = _require_int(race.get("pending_relaunch_count_previous"), f"{path}.pending_relaunch_count_previous")
    if pending > 1 or previous > 1:
        raise ValueError(f"{path}: more than one successor is pending")
    if completed != attempts + pending:
        raise ValueError(f"{path}: lifetime return/relaunch/pending accounting does not close")
    if previous + completed_fragment != attempts_fragment + pending:
        raise ValueError(f"{path}: fragment return/relaunch/pending accounting does not close")
    if pending and not _require_bool(race.get("active"), f"{path}.active"):
        raise ValueError(f"{path}: inactive race engine has a pending successor")

    _require_int(race.get("holdoff_ns"), f"{path}.holdoff_ns", minimum=1)
    minimum_cycles = _require_u32(race.get("holdoff_cycles"), f"{path}.holdoff_cycles")
    if minimum_cycles == 0:
        raise ValueError(f"{path}: holdoff cycle threshold is zero")
    launches = _require_int(race.get("holdoff_launches_total"), f"{path}.holdoff_launches_total")
    _require_int(race.get("holdoff_edges_total"), f"{path}.holdoff_edges_total")
    last = _require_u32(race.get("holdoff_last_cycles"), f"{path}.holdoff_last_cycles")
    low = _require_u32(race.get("holdoff_min_cycles"), f"{path}.holdoff_min_cycles")
    high = _require_u32(race.get("holdoff_max_cycles"), f"{path}.holdoff_max_cycles")
    if launches != attempts:
        raise ValueError(f"{path}: holdoff launch witness differs from physical successor count")
    if launches == 0:
        if (last, low, high) != (0, 0, 0):
            raise ValueError(f"{path}: holdoff durations exist before the first successor")
    elif not minimum_cycles <= low <= last <= high:
        raise ValueError(f"{path}: observed holdoff violates its minimum or extrema")


def _validate_photons_fragment(fragment: Payload) -> Tuple[int, int, Optional[int], Dict[str, Any]]:
    """Prove structural/accounting coherence without re-authoring optical science."""
    fragment = _require_dict(fragment, "PHOTONS_FRAGMENT")
    if fragment.get("schema") != PHOTONS_FRAGMENT_SCHEMA:
        raise ValueError(
            f"unsupported PHOTONS_FRAGMENT schema {fragment.get('schema')!r}"
        )

    sequence = _require_int(fragment.get("sequence"), "PHOTONS_FRAGMENT.sequence", minimum=1)
    publish_count = _require_int(
        fragment.get("publish_count"), "PHOTONS_FRAGMENT.publish_count", minimum=0
    )

    instrument = _require_dict(fragment.get("photons"), "PHOTONS_FRAGMENT.photons")
    if instrument.get("schema") != PHOTONS_INSTRUMENT_SCHEMA:
        raise ValueError(
            f"unsupported PHOTONS instrument schema {instrument.get('schema')!r}"
        )

    science = _require_dict(instrument.get("science"), "photons.science")
    stats = _require_dict(instrument.get("stats"), "photons.stats")
    projection = _require_dict(instrument.get("projection"), "photons.projection")
    raw_cycles = _require_dict(instrument.get("raw_cycles"), "photons.raw_cycles")
    race = _require_dict(instrument.get("race"), "photons.race")
    interrupt = _require_dict(instrument.get("interrupt"), "photons.interrupt")
    accepted = _require_dict(science.get("accepted"), "photons.science.accepted")
    excluded = _require_dict(science.get("excluded"), "photons.science.excluded")
    reasons = _require_dict(
        science.get("exclusion_reasons"), "photons.science.exclusion_reasons"
    )
    # Apply the same sufficient-state contract at live admission and recovery.
    # A malformed accumulator must fail before it becomes durable ancestry.
    accepted_raw = _validate_recovery_welford(
        accepted.get("raw_cycles"), "photons.science.accepted.raw_cycles"
    )
    accepted_projected = _validate_recovery_welford(
        accepted.get("projected_lap_ns"),
        "photons.science.accepted.projected_lap_ns",
    )
    excluded_raw = _validate_recovery_welford(
        excluded.get("raw_cycles"), "photons.science.excluded.raw_cycles"
    )
    excluded_projected = _validate_recovery_welford(
        excluded.get("projected_lap_ns"),
        "photons.science.excluded.projected_lap_ns",
    )
    stats_lap_time = _validate_recovery_welford(stats.get("lap_time"), "photons.stats.lap_time")
    recovery = _require_dict(instrument.get("recovery"), "photons.recovery")

    if science.get("schema") != PHOTONS_SCIENCE_SCHEMA:
        raise ValueError(f"unsupported PHOTONS science schema {science.get('schema')!r}")
    if stats.get("schema") != PHOTONS_STATS_SCHEMA:
        raise ValueError(f"unsupported PHOTONS stats schema {stats.get('schema')!r}")
    if stats.get("acquisition_id") != ACQUISITION_ID:
        raise ValueError("PHOTONS acquisition identity does not match this Pi build")
    if stats.get("lap_semantics") != PHOTONS_LAP_SEMANTICS:
        raise ValueError(
            f"unsupported PHOTONS lap semantics {stats.get('lap_semantics')!r}"
        )

    # Real-race transport court.  The recurring 1 kHz source is physical testimony,
    # not a second science authority: completed races feed the existing raw/projection/
    # Welford court below.  Prove only the producer-authored geometry/accounting here.
    if instrument.get("source") != "PD200T_REAL_RACE":
        raise ValueError(
            f"unsupported PHOTONS physical source {instrument.get('source')!r}"
        )
    if race.get("schema") != PHOTONS_RACE_SCHEMA:
        raise ValueError(f"unsupported PHOTONS race schema {race.get('schema')!r}")
    _require_bool(race.get("active"), "photons.race.active")

    _validate_race_geometry(race, "photons.race")
    if race.get("launch_surrogate") != PHOTONS_RACE_LAUNCH_SURROGATE:
        raise ValueError(
            f"unsupported PHOTONS launch surrogate {race.get('launch_surrogate')!r}"
        )
    if race.get("flight_interpretation") != PHOTONS_RACE_FLIGHT_INTERPRETATION:
        raise ValueError(
            f"unsupported PHOTONS flight interpretation {race.get('flight_interpretation')!r}"
        )

    # process_interrupt counters are lifetime forensic testimony. Firmware
    # snapshots injury-counter origins when fresh physical ancestry begins and
    # publishes the unsigned uint32 deltas used by the rolling-custody court.
    # Prove that arithmetic here rather than trusting a derived validity flag.
    if not _require_bool(
        interrupt.get("ancestry_baseline_valid"),
        "photons.interrupt.ancestry_baseline_valid",
    ):
        raise ValueError("PHOTONS interrupt ancestry baseline is not established")
    callback_missing_lifetime = _require_u32(
        interrupt.get("callback_missing_count"),
        "photons.interrupt.callback_missing_count",
    )
    callback_missing_origin = _require_u32(
        interrupt.get("callback_missing_count_origin"),
        "photons.interrupt.callback_missing_count_origin",
    )
    callback_missing_since = _require_u32(
        interrupt.get("callback_missing_count_since_ancestry"),
        "photons.interrupt.callback_missing_count_since_ancestry",
    )
    inactive_lifetime = _require_u32(
        interrupt.get("inactive_edge_count"),
        "photons.interrupt.inactive_edge_count",
    )
    inactive_origin = _require_u32(
        interrupt.get("inactive_edge_count_origin"),
        "photons.interrupt.inactive_edge_count_origin",
    )
    inactive_since = _require_u32(
        interrupt.get("inactive_edge_count_since_ancestry"),
        "photons.interrupt.inactive_edge_count_since_ancestry",
    )
    if ((callback_missing_lifetime - callback_missing_origin) & 0xFFFFFFFF) != callback_missing_since:
        raise ValueError("PHOTONS callback-missing ancestry delta does not close")
    if ((inactive_lifetime - inactive_origin) & 0xFFFFFFFF) != inactive_since:
        raise ValueError("PHOTONS inactive-edge ancestry delta does not close")
    endpoint_admitted = _require_bool(
        stats.get("rolling_ppb_endpoint_admitted"),
        "photons.stats.rolling_ppb_endpoint_admitted",
    )
    if endpoint_admitted and (callback_missing_since != 0 or inactive_since != 0):
        raise ValueError(
            "PHOTONS rolling endpoint admitted despite post-ancestry interrupt injury"
        )

    race_cadence_ticks_total = _require_int(
        race.get("cadence_tick_count_total"), "photons.race.cadence_tick_count_total"
    )
    race_cadence_ticks_fragment = _require_int(
        race.get("cadence_ticks_this_fragment"), "photons.race.cadence_ticks_this_fragment"
    )

    # Cadence producers count launches, missing returns, and opportunities
    # skipped to protect the PPS/OCXO quiet windows. A quiet skip is not a shot.
    # Historical rows keep the retired scheduler fields at zero.
    retired_scheduler_fields = {
        "cadence_tick_count_total": race_cadence_ticks_total,
        "cadence_ticks_this_fragment": race_cadence_ticks_fragment,
        "missed_count_total": _require_int(
            race.get("missed_count_total"), "photons.race.missed_count_total"
        ),
        "missed_this_fragment": _require_int(
            race.get("missed_this_fragment"), "photons.race.missed_this_fragment"
        ),
        "skipped_not_quiet_total": _require_int(
            race.get("skipped_not_quiet_total"), "photons.race.skipped_not_quiet_total"
        ),
        "skipped_not_quiet_this_fragment": _require_int(
            race.get("skipped_not_quiet_this_fragment"),
            "photons.race.skipped_not_quiet_this_fragment",
        ),
        "skipped_projection_total": _require_int(
            race.get("skipped_projection_total"), "photons.race.skipped_projection_total"
        ),
        "skipped_projection_this_fragment": _require_int(
            race.get("skipped_projection_this_fragment"),
            "photons.race.skipped_projection_this_fragment",
        ),
        "skipped_backpressure_total": _require_int(
            race.get("skipped_backpressure_total"),
            "photons.race.skipped_backpressure_total",
        ),
        "skipped_backpressure_this_fragment": _require_int(
            race.get("skipped_backpressure_this_fragment"),
            "photons.race.skipped_backpressure_this_fragment",
        ),
        "invalid_endpoint_total": _require_int(
            race.get("invalid_endpoint_total"), "photons.race.invalid_endpoint_total"
        ),
        "invalid_endpoint_this_fragment": _require_int(
            race.get("invalid_endpoint_this_fragment"),
            "photons.race.invalid_endpoint_this_fragment",
        ),
        "enqueue_failure_total": _require_int(
            race.get("enqueue_failure_total"), "photons.race.enqueue_failure_total"
        ),
        "enqueue_failure_this_fragment": _require_int(
            race.get("enqueue_failure_this_fragment"),
            "photons.race.enqueue_failure_this_fragment",
        ),
    }
    if race.get("accounting") == "TIMEPOP_CADENCE_V1":
        for field in (
            "cadence_tick_count_total", "cadence_ticks_this_fragment",
            "missed_count_total", "missed_this_fragment",
            "skipped_not_quiet_total", "skipped_not_quiet_this_fragment",
        ):
            del retired_scheduler_fields[field]
    nonzero_retired = {
        key: value for key, value in retired_scheduler_fields.items() if value != 0
    }
    if nonzero_retired:
        raise ValueError(
            "PHOTONS autonomous race published nonzero retired scheduler testimony: "
            f"{nonzero_retired!r}"
        )

    _validate_race_capture_gate(race, "photons.race")
    _validate_race_relaunch_accounting(race, "photons.race")

    rejected_isr_delay_total = _require_int(
        race.get("rejected_isr_delay_total"), "photons.race.rejected_isr_delay_total"
    )
    rejected_isr_delay_fragment = _require_int(
        race.get("rejected_isr_delay_this_fragment"),
        "photons.race.rejected_isr_delay_this_fragment",
    )
    rejected_delay_causes = {
        "qtimer1": _require_int(
            race.get("rejected_qtimer1_total"), "photons.race.rejected_qtimer1_total"
        ),
        "ocxo1": _require_int(
            race.get("rejected_ocxo1_total"), "photons.race.rejected_ocxo1_total"
        ),
        "ocxo2": _require_int(
            race.get("rejected_ocxo2_total"), "photons.race.rejected_ocxo2_total"
        ),
        "pps": _require_int(
            race.get("rejected_pps_total"), "photons.race.rejected_pps_total"
        ),
        "continuation": _require_int(
            race.get("rejected_continuation_total"),
            "photons.race.rejected_continuation_total",
        ),
        "unknown": _require_int(
            race.get("rejected_unknown_total"), "photons.race.rejected_unknown_total"
        ),
    }
    if rejected_isr_delay_total != sum(rejected_delay_causes.values()):
        raise ValueError(
            "PHOTONS ISR-delay rejection cause ledger does not close: "
            f"total={rejected_isr_delay_total} causes={rejected_delay_causes!r}"
        )
    if rejected_isr_delay_fragment > rejected_isr_delay_total:
        raise ValueError("PHOTONS fragment ISR-delay rejection count exceeds lifetime count")

    rejected_excursion_total = _require_int(
        race.get("rejected_excursion_total"), "photons.race.rejected_excursion_total"
    )
    rejected_excursion_fragment = _require_int(
        race.get("rejected_excursion_this_fragment"),
        "photons.race.rejected_excursion_this_fragment",
    )
    if rejected_excursion_fragment > rejected_excursion_total:
        raise ValueError("PHOTONS fragment excursion rejection count exceeds lifetime count")

    reference_valid = _require_bool(
        race.get("reference_valid"), "photons.race.reference_valid"
    )
    reference_cycles = _require_int(
        race.get("reference_cycles"), "photons.race.reference_cycles"
    )
    reference_gate_cycles = _require_int(
        race.get("reference_gate_cycles"), "photons.race.reference_gate_cycles"
    )
    seed_count = _require_int(race.get("seed_count"), "photons.race.seed_count")
    if seed_count > PHOTONS_RACE_SEED_HISTORY:
        raise ValueError(
            f"PHOTONS race seed_count exceeds history capacity: {seed_count}"
        )
    if reference_valid:
        if (
            seed_count < PHOTONS_RACE_SEED_QUORUM
            or reference_cycles <= 0
            or reference_gate_cycles <= 0
        ):
            raise ValueError("PHOTONS locked race reference lacks seed/reference geometry")
    elif reference_cycles != 0 or reference_gate_cycles != 0:
        raise ValueError("PHOTONS unlocked race reference publishes nonzero geometry")

    race_flight = _validate_recovery_welford(
        race.get("flight_ns"), "photons.race.flight_ns"
    )
    raw_laps_fragment = _require_int(
        raw_cycles.get("laps_this_fragment"), "photons.raw_cycles.laps_this_fragment"
    )
    projected_laps_fragment = _require_int(
        instrument.get("projected_laps_this_fragment"),
        "photons.projected_laps_this_fragment",
    )
    accepted_fragment = _require_int(
        accepted.get("count_this_fragment"), "photons.science.accepted.count_this_fragment"
    )
    excluded_fragment = _require_int(
        excluded.get("count_this_fragment"), "photons.science.excluded.count_this_fragment"
    )
    if raw_laps_fragment != accepted_fragment + excluded_fragment:
        raise ValueError(
            "PHOTONS autonomous race batch/raw accounting does not close: "
            f"raw_laps={raw_laps_fragment} accepted={accepted_fragment} "
            f"excluded={excluded_fragment}"
        )
    if projected_laps_fragment != accepted_fragment:
        raise ValueError(
            "PHOTONS autonomous race accepted/projection accounting does not close: "
            f"projected={projected_laps_fragment} accepted={accepted_fragment}"
        )
    if int(race_flight["n"]) != projected_laps_fragment:
        raise ValueError(
            "PHOTONS race-flight/projection mismatch: "
            f"race_flight_n={race_flight['n']} projected={projected_laps_fragment}"
        )
    candidate_count = _require_int(
        science.get("candidate_count"), "photons.science.candidate_count"
    )
    accepted_count = _require_int(accepted.get("count"), "photons.science.accepted.count")
    excluded_count = _require_int(excluded.get("count"), "photons.science.excluded.count")
    seed_pending = science.get("seed_pending")
    if not isinstance(seed_pending, bool):
        raise ValueError("photons.science.seed_pending must be boolean")
    pending_count = 1 if seed_pending else 0

    if candidate_count != accepted_count + excluded_count + pending_count:
        raise ValueError(
            "PHOTONS science accounting mismatch: "
            f"candidate_count={candidate_count} accepted={accepted_count} "
            f"excluded={excluded_count} pending={pending_count}"
        )

    accepted_raw_n = _require_int(
        accepted_raw.get("n"), "photons.science.accepted.raw_cycles.n"
    )
    accepted_projected_n = _require_int(
        accepted_projected.get("n"), "photons.science.accepted.projected_lap_ns.n"
    )
    stats_reset_count = _require_int(
        stats.get("reset_count"), "photons.stats.reset_count"
    )
    stats_update_count = _require_int(
        stats.get("update_count"), "photons.stats.update_count", minimum=1
    )
    custody_lap_count = _require_int(
        stats.get("custody_lap_count"), "photons.stats.custody_lap_count"
    )
    custody_total_ns = _require_int(
        stats.get("custody_total_lap_gnss_ns"),
        "photons.stats.custody_total_lap_gnss_ns",
    )
    stats_lap_count = _require_int(stats.get("lap_count"), "photons.stats.lap_count")
    stats_total_ns = _require_int(
        stats.get("total_lap_gnss_ns"), "photons.stats.total_lap_gnss_ns"
    )
    stats_lap_n = _require_int(stats_lap_time.get("n"), "photons.stats.lap_time.n")
    if stats_lap_count > custody_lap_count or stats_total_ns > custody_total_ns:
        raise ValueError(
            "PHOTONS resettable statistics exceed monotonic custody: "
            f"reset_count={stats_reset_count} update_count={stats_update_count} "
            f"stats_n={stats_lap_count} custody_n={custody_lap_count} "
            f"stats_total={stats_total_ns} custody_total={custody_total_ns}"
        )
    accepted_witnesses = {
        accepted_count, accepted_raw_n, accepted_projected_n, stats_lap_count, stats_lap_n
    }
    if len(accepted_witnesses) != 1:
        raise ValueError(
            "PHOTONS accepted-population mismatch: "
            f"count={accepted_count} raw_n={accepted_raw_n} projected_n={accepted_projected_n} "
            f"stats_lap_count={stats_lap_count} stats_lap_n={stats_lap_n}"
        )

    excluded_raw_n = _require_int(
        excluded_raw.get("n"), "photons.science.excluded.raw_cycles.n"
    )
    excluded_projected_n = _require_int(
        excluded_projected.get("n"), "photons.science.excluded.projected_lap_ns.n"
    )
    if excluded_raw_n != excluded_count:
        raise ValueError(
            "PHOTONS excluded raw-population mismatch: "
            f"count={excluded_count} raw_n={excluded_raw_n}"
        )
    if excluded_projected_n > excluded_count:
        raise ValueError(
            "PHOTONS excluded projected population exceeds excluded count: "
            f"projected_n={excluded_projected_n} excluded={excluded_count}"
        )

    lifetime_reason_counts: Dict[str, int] = {}
    for name, value in reasons.items():
        if name.endswith("_this_fragment"):
            continue
        lifetime_reason_counts[name] = _require_int(
            value, f"photons.science.exclusion_reasons.{name}"
        )
    if not lifetime_reason_counts:
        raise ValueError("photons.science.exclusion_reasons has no lifetime reason counters")
    reason_total = sum(lifetime_reason_counts.values())
    if excluded_count != reason_total:
        raise ValueError(
            "PHOTONS exclusion-reason accounting mismatch: "
            f"excluded={excluded_count} reason_total={reason_total} "
            f"reasons={lifetime_reason_counts}"
        )

    projection_invalid = lifetime_reason_counts.get("projection_invalid")
    if projection_invalid is None:
        raise ValueError(
            "photons.science.exclusion_reasons missing projection_invalid counter"
        )

    attempts = _require_int(projection.get("attempt_count"), "photons.projection.attempt_count")
    successes = _require_int(projection.get("success_count"), "photons.projection.success_count")
    rejects = _require_int(projection.get("reject_count"), "photons.projection.reject_count")
    if attempts != successes + rejects:
        raise ValueError(
            "PHOTONS projection accounting mismatch: "
            f"attempts={attempts} success={successes} reject={rejects}"
        )
    preprojection_exclusions = (
        lifetime_reason_counts.get("seed_disagreement", 0)
        + lifetime_reason_counts.get("raw_cycle_excursion", 0)
        + lifetime_reason_counts.get("isr_delay", 0)
    )
    if candidate_count != attempts + preprojection_exclusions:
        raise ValueError(
            "PHOTONS candidate/projection custody mismatch: "
            f"candidate_count={candidate_count} projection_attempts={attempts} "
            f"preprojection_exclusions={preprojection_exclusions}"
        )
    if rejects != projection_invalid:
        raise ValueError(
            "PHOTONS projection-reject reason mismatch: "
            f"projection.reject_count={rejects} projection_invalid={projection_invalid}"
        )
    if successes != accepted_count + excluded_projected_n + pending_count:
        raise ValueError(
            "PHOTONS projected-population mismatch: "
            f"success={successes} accepted={accepted_count} "
            f"excluded_projected={excluded_projected_n} pending={pending_count}"
        )

    recovery_restored = _require_bool(
        recovery.get("restored"), "photons.recovery.restored"
    )
    recovery_pending = _require_bool(
        recovery.get("proof_pending"), "photons.recovery.proof_pending"
    )
    recovery_advanced = _require_bool(
        recovery.get("proof_advanced"), "photons.recovery.proof_advanced"
    )
    recovery_committed = _require_bool(
        recovery.get("proof_committed"), "photons.recovery.proof_committed"
    )
    fresh_ancestry = _require_bool(
        recovery.get("fresh_physical_ancestry"),
        "photons.recovery.fresh_physical_ancestry",
    )
    if not fresh_ancestry:
        raise ValueError("published PHOTONS fragment lacks fresh physical ancestry")
    for field in (
        "raw_lap_ring_restored",
        "partial_lap_restored",
        "pending_seed_restored",
        "predictor_restored",
        "in_flight_train_restored",
    ):
        if _require_bool(recovery.get(field), f"photons.recovery.{field}"):
            raise ValueError(f"PHOTONS recovery illegally restored {field}")
    if recovery_pending and recovery_committed:
        raise ValueError("PHOTONS recovery proof cannot be pending and committed")
    if recovery_advanced and not recovery_restored:
        raise ValueError("cold PHOTONS lineage cannot claim restored proof advance")

    if recovery_restored:
        generation = _require_int(
            recovery.get("generation"), "photons.recovery.generation", minimum=1
        )
        source_sequence = _require_int(
            recovery.get("source_sequence"),
            "photons.recovery.source_sequence",
            minimum=1,
        )
        source_reset = _require_int(
            recovery.get("source_reset_count"),
            "photons.recovery.source_reset_count",
        )
        source_update = _require_int(
            recovery.get("source_update_count"),
            "photons.recovery.source_update_count",
            minimum=1,
        )
        source_laps = _require_int(
            recovery.get("source_lap_count"),
            "photons.recovery.source_lap_count",
            minimum=1,
        )
        source_total = _require_int(
            recovery.get("source_total_lap_gnss_ns"),
            "photons.recovery.source_total_lap_gnss_ns",
            minimum=1,
        )
        if (source_laps == 0) != (source_total == 0):
            raise ValueError("PHOTONS recovery source count/total mismatch")
        source_custody_laps = _require_int(
            recovery.get("source_custody_lap_count"),
            "photons.recovery.source_custody_lap_count",
            minimum=source_laps,
        )
        source_custody_total = _require_int(
            recovery.get("source_custody_total_lap_gnss_ns"),
            "photons.recovery.source_custody_total_lap_gnss_ns",
            minimum=source_total,
        )
        accepted_delta = _require_int(
            recovery.get("accepted_lap_delta"),
            "photons.recovery.accepted_lap_delta",
        )
        custody_delta = _require_int(
            recovery.get("custody_lap_delta"),
            "photons.recovery.custody_lap_delta",
        )
        if sequence <= source_sequence or stats_reset_count < source_reset:
            raise ValueError(
                "post-restore PHOTONS chronology regressed behind source: "
                f"generation={generation} sequence={sequence}/{source_sequence} "
                f"reset={stats_reset_count}/{source_reset}"
            )

        if (
            custody_lap_count < source_custody_laps
            or custody_total_ns < source_custody_total
            or custody_delta != custody_lap_count - source_custody_laps
        ):
            raise ValueError("PHOTONS recovery custody testimony does not close")

        if stats_reset_count == source_reset:
            if stats_update_count <= source_update:
                raise ValueError(
                    "post-restore PHOTONS statistical chronology did not advance "
                    "within recovered epoch: "
                    f"generation={generation} reset={stats_reset_count} "
                    f"update={stats_update_count}/{source_update}"
                )
            if (
                stats_lap_count < source_laps
                or stats_total_ns < source_total
                or accepted_delta != stats_lap_count - source_laps
                or accepted_delta != custody_delta
            ):
                raise ValueError(
                    "PHOTONS same-epoch recovery source/delta testimony does not close"
                )
        else:
            # STATS_RESET starts a new resettable statistical epoch.  The old
            # recovery-source stats/update coordinates remain provenance only;
            # monotonic accepted-lap custody is the cross-epoch recovery witness.
            if accepted_delta != custody_delta:
                raise ValueError(
                    "PHOTONS cross-epoch recovery accepted/custody delta mismatch"
                )

        # proof_advanced is recovery-chronology testimony, not a claim that this
        # particular one-second row happened to accept a lap.  A lawful N+1 row
        # may contain zero accepted laps.  Once the proof is committed it remains
        # true across later STATS_RESET epochs as durable recovery provenance.
        expected_advanced = bool(
            recovery_committed
            or (
                stats_reset_count == source_reset
                and sequence > source_sequence
                and stats_update_count > source_update
            )
        )
        if recovery_advanced != expected_advanced:
            raise ValueError("PHOTONS recovery proof_advanced chronology verdict is inconsistent")

    pps_count_raw = projection.get("last_pps_sequence")
    pps_count = _require_int(
        pps_count_raw, "photons.projection.last_pps_sequence", minimum=0
    )
    return sequence, publish_count, (pps_count if pps_count > 0 else None), instrument


# ---------------------------------------------------------------------
# Literal Pi Better-Buckets recovery checkpoint
# ---------------------------------------------------------------------

def _ppb_zero_endpoint() -> Dict[str, Any]:
    return {
        "sequence": 0,
        "lap_count": 0,
        "total_lap_gnss_ns": 0,
    }


def _ppb_minute_key(sequence: int) -> int:
    return ((int(sequence) - 1) // 60) + 1 if sequence > 0 else 0


def _ppb_endpoint_from_payload(value: Any, *, path: str) -> Dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f"{path} must be an endpoint object")
    endpoint = {
        "sequence": _require_int(value.get("sequence"), f"{path}.sequence"),
        "lap_count": _require_int(value.get("lap_count"), f"{path}.lap_count"),
        "total_lap_gnss_ns": _require_int(
            value.get("total_lap_gnss_ns"), f"{path}.total_lap_gnss_ns"
        ),
    }
    if (endpoint["lap_count"] == 0) != (endpoint["total_lap_gnss_ns"] == 0):
        raise ValueError(f"{path} has inconsistent zero N/T")
    return endpoint


def _ppb_endpoints_equal(a: Any, b: Any) -> bool:
    if not isinstance(a, dict) or not isinstance(b, dict):
        return False
    try:
        return bool(
            int(a["sequence"]) == int(b["sequence"])
            and int(a["lap_count"]) == int(b["lap_count"])
            and int(a["total_lap_gnss_ns"]) == int(b["total_lap_gnss_ns"])
        )
    except (KeyError, TypeError, ValueError):
        return False


def _lap_value_from_endpoints(
    current: Dict[str, Any], anchor: Dict[str, Any]
) -> Dict[str, Any]:
    lap_count = int(current["lap_count"]) - int(anchor["lap_count"])
    total_ns = int(current["total_lap_gnss_ns"]) - int(anchor["total_lap_gnss_ns"])
    if int(current["sequence"]) <= int(anchor["sequence"]) or lap_count <= 0 or total_ns <= 0:
        raise ValueError(
            "Better-Buckets proof has invalid endpoint chronology/population: "
            f"lap_count={lap_count} total_ns={total_ns}"
        )
    return {"sample_count": lap_count, "mean_lap_ns": total_ns / lap_count}


def _lap_bookend(row, window, *, raw=False):
    """Campaign's frozen window, with the original RAW bookend still available."""
    if window not in ("60_sec", "10_min", "60_min"):
        raise ValueError(f"unsupported LANTERN bookend window: {window!r}")
    if window == "60_sec" and "lap_60s_ns" in row:
        return row["lap_60s_ns"]  # Pre-bucket historic durable row.
    source = row["photons"]["stats"] if raw or "nor12r" not in row else row["nor12r"]
    bucket = source["lap_buckets"].get(window) or {}
    return bucket.get("mean_lap_ns")


def _missed_hour_anchor(checkpoint, end_sequence):
    """Mirror the firmware minute ring at the START cut, not at the later receipt."""
    target = max(0, end_sequence - PHOTONS_RECOVERY_60_MIN_SECONDS)
    history = checkpoint["minute_history"]
    if not target:
        # A young instrument can use the actual epoch origin, never a later substitute.
        return next((e for e in history if e["sequence"] == 0), None)
    first = _ppb_minute_key(target)
    minutes = [e for e in history if e["sequence"] <= end_sequence
               and _ppb_minute_key(e["sequence"]) >= first]
    # One retained endpoint per minute key. Do not shorten the hour over a hole.
    if len(minutes) != _ppb_minute_key(end_sequence) - first + 1:
        return None
    return next((e for e in minutes if e["sequence"] >= target), None)


def _missed_start_lap(checkpoint, end_sequence, window, scatter=None, *, q_bookend=False):
    """Recover the START mean over the campaign's original window."""
    if window == "60_min":
        start = _missed_hour_anchor(checkpoint, end_sequence)
        end = next((e for e in reversed(checkpoint["second_history"])
                    if e["sequence"] == end_sequence), None)
        if start is None or end is None:
            return None
    else:
        seconds = {"60_sec": PHOTONS_RECOVERY_60_SEC_SECONDS,
                   "10_min": PHOTONS_RECOVERY_10_MIN_SECONDS}[window]
        target = max(0, end_sequence - seconds)
        endpoints = [e for e in checkpoint["second_history"]
                     if target <= e["sequence"] <= end_sequence]
        if not endpoints:
            return None
        start, end = endpoints[0], endpoints[-1]
        if (start["sequence"] != target or end["sequence"] != end_sequence
                or (target and len(endpoints) != end_sequence - target + 1)):
            return None
    if end["lap_count"] == start["lap_count"]:
        return None
    bucket = _lap_value_from_endpoints(end, start)
    if scatter is not None:
        if scatter.is_q:
            q = scatter.q_bucket_between(start["sequence"], end_sequence)
            return q if q_bookend else q["mean_lap_ns"]
        if scatter.is_b:
            return scatter.b_mean_between(start["sequence"], end_sequence)
        # The last observed prefix remains constant through the unobserved gap.
        delta = scatter.correction_between(start["sequence"], end_sequence)
        return bucket["mean_lap_ns"] + delta / (1_000_000 * bucket["sample_count"])
    return bucket["mean_lap_ns"]


def _validate_firmware_ppb_checkpoint_delta(stats: Dict[str, Any]) -> Dict[str, Any]:
    """Validate one row-local PHOTONS checkpoint proof without mutating Pi state."""
    stats = _require_dict(stats, "photons.stats")
    raw = _require_dict(
        stats.get("rolling_ppb_checkpoint"),
        "photons.stats.rolling_ppb_checkpoint",
    )
    if raw.get("schema") != PHOTONS_PPB_FIRMWARE_DELTA_SCHEMA:
        raise ValueError(
            "unsupported PHOTONS Better-Buckets checkpoint schema "
            f"{raw.get('schema')!r}"
        )

    if stats.get("acquisition_id") != ACQUISITION_ID:
        raise ValueError("PHOTONS acquisition identity does not match this Pi build")
    if stats.get("lap_semantics") != PHOTONS_LAP_SEMANTICS:
        raise ValueError(
            f"unsupported PHOTONS Better-Buckets semantics {stats.get('lap_semantics')!r}"
        )

    reset_count = _require_int(stats.get("reset_count"), "photons.stats.reset_count")
    update_count = _require_int(
        stats.get("update_count"), "photons.stats.update_count", minimum=1
    )
    current_sequence = _require_int(
        stats.get("rolling_ppb_current_sequence"),
        "photons.stats.rolling_ppb_current_sequence",
    )
    endpoint_admitted = _require_bool(
        stats.get("rolling_ppb_endpoint_admitted"),
        "photons.stats.rolling_ppb_endpoint_admitted",
    )
    interval_advanced = _require_bool(
        stats.get("rolling_ppb_interval_advanced"),
        "photons.stats.rolling_ppb_interval_advanced",
    )
    stats_lap_count = _require_int(
        stats.get("lap_count"), "photons.stats.lap_count"
    )
    stats_total_ns = _require_int(
        stats.get("total_lap_gnss_ns"), "photons.stats.total_lap_gnss_ns"
    )

    valid = _require_bool(raw.get("valid"), "rolling_ppb_checkpoint.valid")
    if valid != endpoint_admitted:
        raise ValueError(
            "PHOTONS checkpoint validity disagrees with endpoint admission: "
            f"checkpoint={valid} admitted={endpoint_admitted}"
        )
    if interval_advanced and not endpoint_admitted:
        raise ValueError("PHOTONS rolling interval advanced on an excluded endpoint")

    rolling_sequence = _require_int(
        raw.get("rolling_sequence"), "rolling_ppb_checkpoint.rolling_sequence"
    )
    second_count = _require_int(
        raw.get("second_count"), "rolling_ppb_checkpoint.second_count"
    )
    minute_count = _require_int(
        raw.get("minute_count"), "rolling_ppb_checkpoint.minute_count"
    )
    last_minute_key = _require_int(
        raw.get("last_minute_key"), "rolling_ppb_checkpoint.last_minute_key"
    )
    if second_count > PHOTONS_RECOVERY_SECOND_CAPACITY:
        raise ValueError(f"PHOTONS checkpoint second_count out of range: {second_count}")
    if minute_count > PHOTONS_RECOVERY_MINUTE_CAPACITY:
        raise ValueError(f"PHOTONS checkpoint minute_count out of range: {minute_count}")

    origin_valid = _require_bool(
        raw.get("origin_valid"), "rolling_ppb_checkpoint.origin_valid"
    )
    second_append_valid = _require_bool(
        raw.get("second_append_valid"),
        "rolling_ppb_checkpoint.second_append_valid",
    )
    minute_append_valid = _require_bool(
        raw.get("minute_append_valid"),
        "rolling_ppb_checkpoint.minute_append_valid",
    )

    proof: Dict[str, Any] = {}
    proof_checks = 0
    buckets = _require_dict(stats.get("lap_buckets"), "photons.stats.lap_buckets")
    windows = (
        ("60_sec", PHOTONS_RECOVERY_60_SEC_SECONDS),
        ("10_min", PHOTONS_RECOVERY_10_MIN_SECONDS),
        ("60_min", PHOTONS_RECOVERY_60_MIN_SECONDS),
        ("8_hour", PHOTONS_RECOVERY_8_HOUR_SECONDS),
        ("24_hour", PHOTONS_RECOVERY_24_HOUR_SECONDS),
    )

    if not valid:
        if (
            rolling_sequence != 0
            or current_sequence != 0
            or second_count != 0
            or minute_count != 0
            or last_minute_key != 0
            or origin_valid
            or second_append_valid
            or minute_append_valid
        ):
            raise ValueError("invalid PHOTONS checkpoint publishes nonempty custody")
        for key, _seconds in windows:
            node = _require_dict(raw.get(key), f"rolling_ppb_checkpoint.{key}")
            if _require_bool(node.get("valid"), f"rolling_ppb_checkpoint.{key}.valid"):
                raise ValueError(f"invalid PHOTONS checkpoint publishes {key} proof")
            sample_count = _require_int(
                node.get("sample_count"),
                f"rolling_ppb_checkpoint.{key}.sample_count",
            )
            if sample_count != 0 or buckets.get(key) is not None:
                raise ValueError(f"invalid PHOTONS checkpoint publishes {key} population")
            proof[key] = {"valid": False, "sample_count": 0, "anchor": None}
        return {
            "schema": PHOTONS_PPB_FIRMWARE_DELTA_SCHEMA,
            "valid": False,
            "reset_count": reset_count,
            "update_count": update_count,
            "rolling_sequence": 0,
            "second_count": 0,
            "minute_count": 0,
            "last_minute_key": 0,
            "origin_valid": False,
            "origin": _ppb_zero_endpoint(),
            "current": _ppb_zero_endpoint(),
            "second_append_valid": False,
            "second_append": None,
            "minute_append_valid": False,
            "minute_append": None,
            "interval_advanced": False,
            "proof": proof,
            "proof_checks": 0,
        }

    if rolling_sequence != update_count or current_sequence != update_count:
        raise ValueError(
            "PHOTONS checkpoint chronology mismatch: "
            f"update={update_count} stats_current={current_sequence} "
            f"checkpoint={rolling_sequence}"
        )
    if second_count <= 0 or minute_count <= 0 or not origin_valid:
        raise ValueError("valid PHOTONS checkpoint lacks ring/origin custody")
    if last_minute_key != _ppb_minute_key(rolling_sequence):
        raise ValueError(
            "PHOTONS checkpoint minute-key mismatch: "
            f"sequence={rolling_sequence} key={last_minute_key}"
        )

    current = _ppb_endpoint_from_payload(
        raw.get("current"), path="rolling_ppb_checkpoint.current"
    )
    origin = _ppb_endpoint_from_payload(
        raw.get("origin"), path="rolling_ppb_checkpoint.origin"
    )
    if current["sequence"] != rolling_sequence:
        raise ValueError("PHOTONS checkpoint current endpoint identity mismatch")
    if (
        current["lap_count"] != stats_lap_count
        or current["total_lap_gnss_ns"] != stats_total_ns
    ):
        raise ValueError("PHOTONS checkpoint current endpoint disagrees with stats N/T")
    if origin != _ppb_zero_endpoint():
        raise ValueError("PHOTONS checkpoint statistical origin is not exact zero")

    if not second_append_valid:
        raise ValueError("valid PHOTONS checkpoint lacks second append testimony")
    second_append = _ppb_endpoint_from_payload(
        raw.get("second_append"), path="rolling_ppb_checkpoint.second_append"
    )
    if not _ppb_endpoints_equal(second_append, current):
        raise ValueError("PHOTONS second append is not the current endpoint")

    minute_append = None
    if minute_append_valid:
        minute_append = _ppb_endpoint_from_payload(
            raw.get("minute_append"), path="rolling_ppb_checkpoint.minute_append"
        )
        if not _ppb_endpoints_equal(minute_append, current):
            raise ValueError("PHOTONS minute append is not the current endpoint")

    for key, _seconds in windows:
        node = _require_dict(raw.get(key), f"rolling_ppb_checkpoint.{key}")
        node_valid = _require_bool(
            node.get("valid"), f"rolling_ppb_checkpoint.{key}.valid"
        )
        sample_count = _require_int(
            node.get("sample_count"),
            f"rolling_ppb_checkpoint.{key}.sample_count",
        )
        recorded = buckets.get(key)
        if not node_valid:
            if sample_count != 0 or recorded is not None:
                raise ValueError(
                    f"PHOTONS {key} availability disagrees with checkpoint proof"
                )
            proof[key] = {"valid": False, "sample_count": 0, "anchor": None}
            continue

        if sample_count <= 0:
            raise ValueError(f"PHOTONS {key} checkpoint proof has zero population")
        anchor = _ppb_endpoint_from_payload(
            node.get("anchor"), path=f"rolling_ppb_checkpoint.{key}.anchor"
        )
        computed = _lap_value_from_endpoints(current, anchor)
        if computed["sample_count"] != sample_count:
            raise ValueError(
                f"PHOTONS {key} proof N mismatch: "
                f"published={sample_count} endpoint={computed['sample_count']}"
            )
        recorded = _require_dict(recorded, f"photons.stats.lap_buckets.{key}")
        recorded_n = _require_int(
            recorded.get("sample_count"),
            f"photons.stats.lap_buckets.{key}.sample_count",
            minimum=1,
        )
        recorded_mean = _require_float(
            recorded.get("mean_lap_ns"), f"photons.stats.lap_buckets.{key}.mean_lap_ns"
        )
        if recorded_n != sample_count:
            raise ValueError(f"PHOTONS {key} bucket/proof N mismatch")
        delta_ns = computed["mean_lap_ns"] - recorded_mean
        if abs(delta_ns) > PHOTONS_RECOVERY_VERIFY_TOLERANCE:
            raise ValueError(
                "PHOTONS Better-Buckets row-local mean proof mismatch: "
                f"window={key} computed={computed['mean_lap_ns']:.9f} "
                f"recorded={recorded_mean:.9f} delta={delta_ns:.9f}"
            )
        proof[key] = {
            "valid": True,
            "sample_count": sample_count,
            "anchor": anchor,
            "computed_mean_lap_ns": round(computed["mean_lap_ns"], 9),
            "recorded_mean_lap_ns": round(recorded_mean, 9),
            "delta_ns": round(delta_ns, 9),
        }
        proof_checks += 1

    return {
        "schema": PHOTONS_PPB_FIRMWARE_DELTA_SCHEMA,
        "valid": True,
        "reset_count": reset_count,
        "update_count": update_count,
        "rolling_sequence": rolling_sequence,
        "second_count": second_count,
        "minute_count": minute_count,
        "last_minute_key": last_minute_key,
        "origin_valid": True,
        "origin": origin,
        "current": current,
        "second_append_valid": True,
        "second_append": second_append,
        "minute_append_valid": minute_append_valid,
        "minute_append": minute_append,
        "interval_advanced": interval_advanced,
        "proof": proof,
        "proof_checks": proof_checks,
    }


def _ppb_checkpoint_delta_signature(delta: Dict[str, Any]) -> Dict[str, Any]:
    stable = {
        key: delta.get(key)
        for key in (
            "schema",
            "valid",
            "reset_count",
            "update_count",
            "rolling_sequence",
            "second_count",
            "minute_count",
            "last_minute_key",
            "origin_valid",
            "origin",
            "current",
            "second_append_valid",
            "second_append",
            "minute_append_valid",
            "minute_append",
            "interval_advanced",
            "proof",
        )
    }
    return copy.deepcopy(stable)


def _ppb_checkpoint_new_runtime(
    *,
    reason: str,
    seed_source: str = "FIRMWARE_APPENDS",
    gap_count: int = 0,
    last_gap: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    return {
        "reset_count": None,
        "last_update_count": None,
        "last_delta_signature": None,
        "rolling_sequence": 0,
        "current_sequence": 0,
        "expected_second_count": 0,
        "expected_minute_count": 0,
        "last_minute_key": 0,
        "origin_valid": False,
        "origin": _ppb_zero_endpoint(),
        "current": _ppb_zero_endpoint(),
        "second_history": deque(maxlen=PHOTONS_RECOVERY_SECOND_CAPACITY),
        "minute_history": deque(maxlen=PHOTONS_RECOVERY_MINUTE_CAPACITY),
        "contiguous_from_update_count": None,
        "gap_count": int(gap_count),
        "last_gap": copy.deepcopy(last_gap),
        "status_reason": str(reason),
        "seed_source": str(seed_source),
        "seed_source_db_detail_id": None,
        "proof_checks": 0,
        "rolling_custody_lost": False,
    }


def _ppb_checkpoint_runtime_ensure_locked() -> Dict[str, Any]:
    global _ppb_checkpoint_runtime
    if _ppb_checkpoint_runtime is None:
        _ppb_checkpoint_runtime = _ppb_checkpoint_new_runtime(
            reason="NO_CHECKPOINT_SEED"
        )
    return _ppb_checkpoint_runtime


def _ppb_checkpoint_snapshot_locked(runtime: Dict[str, Any]) -> Dict[str, Any]:
    # Detach every mutable field here. The state owner can transfer this image
    # directly to ordered persistence without copying the complete rings again.
    second_history = [copy.deepcopy(value) for value in runtime["second_history"]]
    minute_history = [copy.deepcopy(value) for value in runtime["minute_history"]]
    expected_second = int(runtime.get("expected_second_count") or 0)
    expected_minute = int(runtime.get("expected_minute_count") or 0)
    rolling_sequence = int(runtime.get("rolling_sequence") or 0)
    current_sequence = int(runtime.get("current_sequence") or 0)
    current = copy.deepcopy(runtime.get("current") or _ppb_zero_endpoint())

    # Complete producer history establishes custody even before the first race.
    # Recoverable science additionally requires a measured cumulative population.
    history_complete = bool(
        not runtime.get("rolling_custody_lost")
        and current_sequence > 0
        and runtime.get("origin_valid")
        and len(second_history) == expected_second
        and len(minute_history) == expected_minute
        and bool(second_history)
        and _ppb_endpoints_equal(second_history[-1], current)
        and int(runtime.get("last_minute_key") or 0)
        == _ppb_minute_key(current_sequence)
        and bool(minute_history)
        and _ppb_minute_key(int(minute_history[-1]["sequence"]))
        == int(runtime.get("last_minute_key") or 0)
    )
    complete = bool(
        history_complete
        and int(current.get("lap_count") or 0) > 0
        and int(current.get("total_lap_gnss_ns") or 0) > 0
    )

    if complete:
        status = "RECOVERABLE"
    elif (
        history_complete
        and int(current.get("lap_count") or 0) == 0
        and int(current.get("total_lap_gnss_ns") or 0) == 0
    ):
        status = "WAITING_FOR_FIRST_RACE"
    elif runtime.get("rolling_custody_lost"):
        status = "ROLLING_CUSTODY_LOST"
    elif runtime.get("last_gap"):
        status = "WARMING_AFTER_OBSERVATION_GAP"
    else:
        status = "WARMING_FOR_COMPLETE_FIRMWARE_HISTORY"

    return {
        "schema": PHOTONS_PPB_PI_CHECKPOINT_SCHEMA,
        "source_schema": PHOTONS_PPB_FIRMWARE_DELTA_SCHEMA,
        "valid": True,
        "recoverable": complete,
        "status": status,
        "status_reason": runtime.get("status_reason"),
        "reset_count": runtime.get("reset_count"),
        "update_count": runtime.get("last_update_count"),
        "rolling_sequence": rolling_sequence,
        "current_sequence": current_sequence,
        "last_minute_key": int(runtime.get("last_minute_key") or 0),
        "origin_valid": bool(runtime.get("origin_valid")),
        "origin": copy.deepcopy(runtime.get("origin") or _ppb_zero_endpoint()),
        "current": current,
        "expected_second_count": expected_second,
        "expected_minute_count": expected_minute,
        "second_count": len(second_history),
        "minute_count": len(minute_history),
        "second_history": second_history,
        "minute_history": minute_history,
        "second_slots": slot_positions(runtime, "second"),
        "minute_slots": slot_positions(runtime, "minute"),
        "contiguous_from_update_count": runtime.get(
            "contiguous_from_update_count"
        ),
        "gap_count": int(runtime.get("gap_count") or 0),
        "last_gap": copy.deepcopy(runtime.get("last_gap")),
        "seed_source": runtime.get("seed_source"),
        "seed_source_db_detail_id": runtime.get("seed_source_db_detail_id"),
        "last_delta_signature": copy.deepcopy(runtime.get("last_delta_signature")),
        "proof_checks": int(runtime.get("proof_checks") or 0),
    }


def _ppb_checkpoint_history_anchor_locked(
    runtime: Dict[str, Any], window_seconds: int, *, exact_second_history: bool
) -> Optional[Dict[str, Any]]:
    """Return the same bounded-ring anchor the firmware Better-Buckets court used."""
    current = runtime.get("current")
    if not isinstance(current, dict):
        return None
    current_sequence = int(current.get("sequence") or 0)
    if current_sequence <= 0:
        return None

    # The statistical epoch origin is separate testimony.  It is a lawful rolling
    # anchor only when it is literally present in the bounded producer ring.  This
    # matters after recovery of a truthful suffix: origin may remain sequence 0
    # while the oldest retained 24-hour minute endpoint is much newer.
    target = max(0, current_sequence - int(window_seconds))
    history = (
        runtime["second_history"]
        if exact_second_history
        else runtime["minute_history"]
    )
    for endpoint in history:
        sequence = int(endpoint.get("sequence") or 0)
        if target <= sequence < current_sequence:
            return endpoint
    return None


def _ppb_checkpoint_assert_history_matches_proof_locked(
    runtime: Dict[str, Any], delta: Dict[str, Any]
) -> None:
    for key, seconds, exact in (
        ("60_sec", PHOTONS_RECOVERY_60_SEC_SECONDS, True),
        ("10_min", PHOTONS_RECOVERY_10_MIN_SECONDS, True),
        ("60_min", PHOTONS_RECOVERY_60_MIN_SECONDS, False),
        ("8_hour", PHOTONS_RECOVERY_8_HOUR_SECONDS, False),
        ("24_hour", PHOTONS_RECOVERY_24_HOUR_SECONDS, False),
    ):
        proof = (delta.get("proof") or {}).get(key)
        if not isinstance(proof, dict) or not proof.get("valid"):
            continue
        actual_anchor = _ppb_checkpoint_history_anchor_locked(
            runtime, seconds, exact_second_history=exact
        )
        if not _ppb_endpoints_equal(proof.get("anchor"), actual_anchor):
            raise RuntimeError(
                "Pi PHOTONS checkpoint ring disagrees with producer proof: "
                f"window={key} expected={proof.get('anchor')!r} "
                f"actual={actual_anchor!r}"
            )


def _ppb_checkpoint_ingest(stats: Dict[str, Any]) -> Dict[str, Any]:
    """Fold one verified producer delta into the literal Pi recovery ledger."""
    global _ppb_checkpoint_runtime
    global _ppb_checkpoint_rows_verified
    global _ppb_checkpoint_recoverable_rows
    global _ppb_checkpoint_warming_rows
    global _ppb_checkpoint_gap_count
    global _ppb_checkpoint_reacquire_request_count

    delta = _validate_firmware_ppb_checkpoint_delta(stats)
    signature = _ppb_checkpoint_delta_signature(delta)
    reset_count = int(delta["reset_count"])
    update_count = int(delta["update_count"])

    with _ppb_checkpoint_lock:
        runtime = _ppb_checkpoint_runtime_ensure_locked()
        previous_reset = runtime.get("reset_count")
        previous_update = runtime.get("last_update_count")

        if previous_reset is not None and int(previous_reset) != reset_count:
            gap = {
                "reason": "STATISTICS_EPOCH_REPLACED",
                "previous_reset_count": int(previous_reset),
                "previous_update_count": int(previous_update or 0),
                "observed_reset_count": reset_count,
                "observed_update_count": update_count,
            }
            _ppb_checkpoint_runtime = _ppb_checkpoint_new_runtime(
                reason="STATISTICS_EPOCH_REPLACED",
                gap_count=int(runtime.get("gap_count") or 0),
                last_gap=gap,
            )
            runtime = _ppb_checkpoint_runtime
            previous_update = None

        if previous_update is not None and update_count == int(previous_update):
            previous_signature = runtime.get("last_delta_signature")
            if isinstance(previous_signature, str):
                previous_signature = json.loads(previous_signature)
            if previous_signature is not None and previous_signature != signature:
                raise RuntimeError(
                    "duplicate PHOTONS checkpoint identity changed producer testimony: "
                    f"reset={reset_count} update={update_count}"
                )
            runtime["last_delta_signature"] = signature
            runtime["proof_checks"] = int(delta.get("proof_checks") or 0)
            _ppb_checkpoint_rows_verified += 1
            return _ppb_checkpoint_snapshot_locked(runtime)

        if (
            previous_update is not None
            and update_count == int(previous_update) + 1
            and delta["valid"]
            and int(runtime.get("current_sequence") or 0) > 0
        ):
            previous_current = _require_dict(
                runtime.get("current"), "Pi checkpoint previous current"
            )
            current = delta["current"]
            if int(current["sequence"]) != int(previous_current["sequence"]) + 1:
                raise RuntimeError(
                    "adjacent PHOTONS checkpoint update has nonadjacent endpoint identity"
                )
            delta_laps = int(current["lap_count"]) - int(
                previous_current["lap_count"]
            )
            delta_ns = int(current["total_lap_gnss_ns"]) - int(
                previous_current["total_lap_gnss_ns"]
            )
            if delta_laps < 0 or delta_ns < 0:
                raise RuntimeError("adjacent PHOTONS checkpoint cumulative state regressed")
            if (delta_laps == 0) != (delta_ns == 0):
                raise RuntimeError("adjacent PHOTONS checkpoint delta N/T does not close")
            if bool(delta["interval_advanced"]) != bool(delta_laps > 0):
                raise RuntimeError(
                    "PHOTONS interval_advanced disagrees with cumulative endpoint delta"
                )

        if previous_update is not None and update_count != int(previous_update) + 1:
            gap = {
                "reason": "PI_OBSERVATION_GAP",
                "expected_update_count": int(previous_update) + 1,
                "observed_update_count": update_count,
                "missing_rows": max(0, update_count - int(previous_update) - 1),
            }
            if delta["valid"]:
                retain_gap_history(
                    runtime, delta, PHOTONS_RECOVERY_SECOND_CAPACITY,
                    PHOTONS_RECOVERY_MINUTE_CAPACITY,
                )
            runtime["gap_count"] = int(runtime.get("gap_count") or 0) + 1
            runtime["last_gap"] = gap
            runtime["contiguous_from_update_count"] = update_count
            _ppb_checkpoint_gap_count += 1

            # Preserve every still-retained endpoint and explicitly account for
            # unobserved ring positions. Reacquire holes from a surviving
            # producer, not by waiting another day or replaying PostgreSQL.
            if _campaign_control_ready.is_set():
                _ppb_checkpoint_reacquire_request_count += 1
                _ppb_checkpoint_reacquire_requested.set()

        if not delta["valid"]:
            gap = {
                "reason": "ROLLING_CUSTODY_LOST",
                "reset_count": reset_count,
                "update_count": update_count,
            }
            _ppb_checkpoint_runtime = _ppb_checkpoint_new_runtime(
                reason="ROLLING_CUSTODY_LOST",
                gap_count=int(runtime.get("gap_count") or 0) + 1,
                last_gap=gap,
            )
            runtime = _ppb_checkpoint_runtime
            runtime["reset_count"] = reset_count
            runtime["last_update_count"] = update_count
            runtime["last_delta_signature"] = signature
            runtime["rolling_sequence"] = update_count
            runtime["rolling_custody_lost"] = True
            _ppb_checkpoint_rows_verified += 1
            _ppb_checkpoint_warming_rows += 1
            _ppb_checkpoint_gap_count += 1
            return _ppb_checkpoint_snapshot_locked(runtime)

        if (
            int(delta["second_count"]) < len(runtime["second_history"])
            or int(delta["minute_count"]) < len(runtime["minute_history"])
        ):
            replacement = {
                "reason": "PRODUCER_RING_REPLACED",
                "previous_second_count": len(runtime["second_history"]),
                "previous_minute_count": len(runtime["minute_history"]),
                "observed_second_count": int(delta["second_count"]),
                "observed_minute_count": int(delta["minute_count"]),
                "observed_update_count": update_count,
            }
            _ppb_checkpoint_runtime = _ppb_checkpoint_new_runtime(
                reason="PRODUCER_RING_REPLACED",
                gap_count=int(runtime.get("gap_count") or 0),
                last_gap=replacement,
            )
            runtime = _ppb_checkpoint_runtime

        if runtime.get("contiguous_from_update_count") is None:
            runtime["contiguous_from_update_count"] = update_count

        # A fresh statistical epoch includes exact zero in both producer rings.
        if (
            not runtime["second_history"]
            and update_count == 1
            and int(delta["second_count"]) == 2
        ):
            runtime["second_history"].append(copy.deepcopy(delta["origin"]))
        if (
            not runtime["minute_history"]
            and update_count == 1
            and int(delta["minute_count"]) == 2
        ):
            runtime["minute_history"].append(copy.deepcopy(delta["origin"]))

        second_endpoint = copy.deepcopy(delta["second_append"])
        if runtime["second_history"] and int(second_endpoint["sequence"]) <= int(
            runtime["second_history"][-1]["sequence"]
        ):
            raise RuntimeError("PHOTONS second append is not newer than Pi ledger tail")
        runtime["second_history"].append(second_endpoint)
        append_retained_slot(runtime, "second", second_endpoint,
                             PHOTONS_RECOVERY_SECOND_CAPACITY)

        if delta["minute_append_valid"]:
            minute_endpoint = copy.deepcopy(delta["minute_append"])
            if runtime["minute_history"] and int(minute_endpoint["sequence"]) <= int(
                runtime["minute_history"][-1]["sequence"]
            ):
                raise RuntimeError(
                    "PHOTONS minute append is not newer than Pi ledger tail"
                )
            runtime["minute_history"].append(minute_endpoint)
            append_retained_slot(runtime, "minute", minute_endpoint,
                                 PHOTONS_RECOVERY_MINUTE_CAPACITY)

        runtime["reset_count"] = reset_count
        runtime["last_update_count"] = update_count
        runtime["last_delta_signature"] = signature
        runtime["rolling_sequence"] = update_count
        runtime["current_sequence"] = int(delta["rolling_sequence"])
        runtime["expected_second_count"] = int(delta["second_count"])
        runtime["expected_minute_count"] = int(delta["minute_count"])
        runtime["last_minute_key"] = int(delta["last_minute_key"])
        runtime["origin_valid"] = bool(delta["origin_valid"])
        runtime["origin"] = copy.deepcopy(delta["origin"])
        runtime["current"] = copy.deepcopy(delta["current"])
        runtime["proof_checks"] = int(delta.get("proof_checks") or 0)
        runtime["rolling_custody_lost"] = False

        if len(runtime["second_history"]) > int(delta["second_count"]):
            raise RuntimeError("Pi PHOTONS second history exceeds producer ring count")
        if len(runtime["minute_history"]) > int(delta["minute_count"]):
            raise RuntimeError("Pi PHOTONS minute history exceeds producer ring count")

        snapshot = _ppb_checkpoint_snapshot_locked(runtime)
        if snapshot["recoverable"]:
            _ppb_checkpoint_assert_history_matches_proof_locked(runtime, delta)
            runtime["status_reason"] = "COMPLETE_PRODUCER_RING_CUSTODY"
            _ppb_checkpoint_recoverable_rows += 1
        else:
            runtime["status_reason"] = (
                "WAITING_FOR_FIRST_RACE"
                if snapshot["status"] == "WAITING_FOR_FIRST_RACE"
                else "WAITING_FOR_UNSEEN_PRODUCER_HISTORY"
            )
            _ppb_checkpoint_warming_rows += 1
        _ppb_checkpoint_rows_verified += 1
        # Only status_reason changed after this independent image was built.
        # Keep the proof check above; reuse its snapshot with the final reason.
        snapshot["status_reason"] = runtime["status_reason"]
        return snapshot


def _normalize_saved_ppb_checkpoint(value: Any) -> Dict[str, Any]:
    if not isinstance(value, dict) or value.get("schema") != PHOTONS_PPB_PI_CHECKPOINT_SCHEMA:
        raise ValueError("canonical PHOTONS row lacks the Pi Better-Buckets checkpoint")
    if not _require_bool(value.get("valid"), "ppb_restore_checkpoint.valid"):
        raise ValueError("saved Pi PHOTONS checkpoint is not valid")

    reset_count = _require_int(
        value.get("reset_count"), "ppb_restore_checkpoint.reset_count"
    )
    update_count = _require_int(
        value.get("update_count"), "ppb_restore_checkpoint.update_count", minimum=1
    )
    rolling_sequence = _require_int(
        value.get("rolling_sequence"), "ppb_restore_checkpoint.rolling_sequence"
    )
    current_sequence = _require_int(
        value.get("current_sequence"), "ppb_restore_checkpoint.current_sequence"
    )
    expected_second = _require_int(
        value.get("expected_second_count"),
        "ppb_restore_checkpoint.expected_second_count",
    )
    expected_minute = _require_int(
        value.get("expected_minute_count"),
        "ppb_restore_checkpoint.expected_minute_count",
    )
    last_minute_key = _require_int(
        value.get("last_minute_key"), "ppb_restore_checkpoint.last_minute_key"
    )
    if rolling_sequence != update_count or current_sequence > rolling_sequence:
        raise ValueError("saved Pi PHOTONS checkpoint chronology is invalid")
    if expected_second > PHOTONS_RECOVERY_SECOND_CAPACITY:
        raise ValueError("saved Pi PHOTONS second ring count is invalid")
    if expected_minute > PHOTONS_RECOVERY_MINUTE_CAPACITY:
        raise ValueError("saved Pi PHOTONS minute ring count is invalid")

    origin_valid = _require_bool(
        value.get("origin_valid"), "ppb_restore_checkpoint.origin_valid"
    )
    origin = _ppb_endpoint_from_payload(
        value.get("origin"), path="ppb_restore_checkpoint.origin"
    )
    current = _ppb_endpoint_from_payload(
        value.get("current"), path="ppb_restore_checkpoint.current"
    )
    if current["sequence"] != current_sequence:
        raise ValueError("saved Pi PHOTONS current endpoint identity is invalid")
    if origin_valid and origin != _ppb_zero_endpoint():
        raise ValueError("saved Pi PHOTONS origin is not exact zero")

    def history(name: str, capacity: int) -> List[Dict[str, Any]]:
        raw = value.get(name)
        if not isinstance(raw, list) or len(raw) > capacity:
            raise ValueError(f"saved Pi PHOTONS {name} is invalid")
        out: List[Dict[str, Any]] = []
        previous: Optional[Dict[str, Any]] = None
        for index, node in enumerate(raw):
            endpoint = _ppb_endpoint_from_payload(
                node, path=f"ppb_restore_checkpoint.{name}[{index}]"
            )
            if previous is not None and (
                endpoint["sequence"] <= previous["sequence"]
                or endpoint["lap_count"] < previous["lap_count"]
                or endpoint["total_lap_gnss_ns"]
                < previous["total_lap_gnss_ns"]
            ):
                raise ValueError(f"saved Pi PHOTONS {name} chronology regresses")
            if endpoint["sequence"] > current_sequence:
                raise ValueError(f"saved Pi PHOTONS {name} extends beyond current")
            out.append(endpoint)
            previous = endpoint
        return out

    second_history = history("second_history", PHOTONS_RECOVERY_SECOND_CAPACITY)
    minute_history = history("minute_history", PHOTONS_RECOVERY_MINUTE_CAPACITY)
    published_second_count = _require_int(
        value.get("second_count"), "ppb_restore_checkpoint.second_count"
    )
    published_minute_count = _require_int(
        value.get("minute_count"), "ppb_restore_checkpoint.minute_count"
    )
    if published_second_count != len(second_history):
        raise ValueError("saved Pi PHOTONS second_count disagrees with literal history")
    if published_minute_count != len(minute_history):
        raise ValueError("saved Pi PHOTONS minute_count disagrees with literal history")
    if len(second_history) > expected_second or len(minute_history) > expected_minute:
        raise ValueError("saved Pi PHOTONS histories exceed producer counts")

    runtime = _ppb_checkpoint_new_runtime(
        reason=str(value.get("status_reason") or "SAVED_CHECKPOINT"),
        seed_source=str(value.get("seed_source") or "DURABLE_CHECKPOINT"),
        gap_count=_require_int(value.get("gap_count"), "ppb_restore_checkpoint.gap_count"),
        last_gap=(
            copy.deepcopy(value.get("last_gap"))
            if isinstance(value.get("last_gap"), dict)
            else None
        ),
    )
    runtime["reset_count"] = reset_count
    runtime["last_update_count"] = update_count
    runtime["last_delta_signature"] = value.get("last_delta_signature")
    runtime["rolling_sequence"] = rolling_sequence
    runtime["current_sequence"] = current_sequence
    runtime["expected_second_count"] = expected_second
    runtime["expected_minute_count"] = expected_minute
    runtime["last_minute_key"] = last_minute_key
    runtime["origin_valid"] = origin_valid
    runtime["origin"] = origin
    runtime["current"] = current
    runtime["second_history"].extend(copy.deepcopy(second_history))
    runtime["minute_history"].extend(copy.deepcopy(minute_history))
    runtime["second_slots"] = deque(restored_slots(value, "second"),
                                    maxlen=PHOTONS_RECOVERY_SECOND_CAPACITY)
    runtime["minute_slots"] = deque(restored_slots(value, "minute"),
                                    maxlen=PHOTONS_RECOVERY_MINUTE_CAPACITY)
    runtime["contiguous_from_update_count"] = value.get(
        "contiguous_from_update_count"
    )
    runtime["seed_source_db_detail_id"] = value.get("seed_source_db_detail_id")
    runtime["proof_checks"] = _require_int(
        value.get("proof_checks"), "ppb_restore_checkpoint.proof_checks"
    )
    runtime["rolling_custody_lost"] = str(value.get("status") or "") == "ROLLING_CUSTODY_LOST"
    normalized = _ppb_checkpoint_snapshot_locked(runtime)
    if _require_bool(value.get("recoverable"), "ppb_restore_checkpoint.recoverable") != bool(
        normalized["recoverable"]
    ):
        raise ValueError("saved Pi PHOTONS recoverable flag disagrees with history")
    return normalized


def _write_photons_recovery_config(
    cur: Any, checkpoint: Dict[str, Any], temperature_rolling: Optional[Dict[str, Any]] = None,
    *, canonical=None, source_detail_id=None, normalization_state=None, lap_scatter=None,
) -> None:
    """Commit the complete literal continuation with its exact observation owner."""
    _checkpoint_store.write(
        cur, checkpoint, temperature_rolling, canonical=canonical,
        source_detail_id=source_detail_id, normalization_state=normalization_state,
        lap_scatter=lap_scatter,
    )


def _read_photons_recovery_config(*, lock=False) -> Optional[Dict[str, Any]]:
    """Read one current-state singleton without losing Pi-owned extensions."""
    return _checkpoint_store.read(lock=lock)


def _retire_orphaned_photons_recovery_config_if_domain_empty() -> Dict[str, Any]:
    """Retire stale singleton custody only when the durable LANTERN domain is empty.

    The singleton is continuation state for canonical PHOTONS rows, not an
    independent history source.  If every LANTERN master/detail has been removed,
    a leftover config.PHOTONS_RECOVERY row has no durable owner and must not
    influence the new database epoch.

    Startup needs an emptiness verdict, not historical cardinality.  Use bounded
    existence probes so a large campaign_detail table cannot turn recovery
    classification into a full-history scan.

    Any surviving LANTERN master or detail keeps the ordinary fail-closed recovery
    courts intact.
    """
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT
                (
                    SELECT id
                    FROM campaign_master
                    WHERE campaign_type = %s
                    ORDER BY id DESC
                    LIMIT 1
                ) AS master_id,
                (
                    SELECT id
                    FROM campaign_detail
                    WHERE campaign_type = %s
                    ORDER BY id DESC
                    LIMIT 1
                ) AS detail_id
            """,
            (CAMPAIGN_TYPE_LANTERN, CAMPAIGN_TYPE_LANTERN),
        )
        row = cur.fetchone()
        if not isinstance(row, dict):
            raise RuntimeError("PHOTONS empty-domain court returned no existence row")

        master_present = row.get("master_id") is not None
        detail_present = row.get("detail_id") is not None
        if master_present or detail_present:
            return {
                "domain_empty": False,
                "master_present": master_present,
                "detail_present": detail_present,
                "recovery_config_deleted": False,
            }

        cur.execute(
            "DELETE FROM config WHERE config_key = %s",
            (PHOTONS_RECOVERY_CONFIG_KEY,),
        )
        deleted = int(cur.rowcount or 0)
        cur.execute("DELETE FROM config WHERE config_key = %s", (checkpoint_io.BASE,))
        if deleted > 1:
            raise RuntimeError(
                f"config.{PHOTONS_RECOVERY_CONFIG_KEY} is not a singleton: rows={deleted}"
            )

    return {
        "domain_empty": True,
        "master_present": False,
        "detail_present": False,
        "recovery_config_deleted": bool(deleted),
    }


def _photons_checkpoint_receipt_summary(
    checkpoint: Optional[Dict[str, Any]],
) -> Dict[str, Any]:
    """Report literal source coordinates and ring counts, not a fingerprint."""
    if checkpoint is None:
        return {"source": "NOT_RETAINED_BY_LEGACY_WRITER"}
    saved = checkpoint
    return {
        "schema": saved.get("schema"),
        "source_detail_id": saved.get("durable_source_detail_id"),
        "reset_count": int(saved["reset_count"]),
        "update_count": int(saved["update_count"]),
        "current_sequence": int(saved["current_sequence"]),
        "recoverable": bool(saved.get("recoverable")),
        "status": str(saved.get("status") or ""),
        "second_count": int(saved.get("second_count") or 0),
        "expected_second_count": int(saved.get("expected_second_count") or 0),
        "minute_count": int(saved.get("minute_count") or 0),
        "expected_minute_count": int(saved.get("expected_minute_count") or 0),
        "gap_count": int(saved.get("gap_count") or 0),
    }


def _find_photons_recovery_source_detail_id(
    *,
    boundary_detail_id: int,
    source_sequence: int,
    source_reset_count: int,
    source_update_count: int,
) -> int:
    """Use the source ID committed before RECOVERY_BEGIN, without history SQL."""
    return _checkpoint_store.original_source_id(
        source_sequence, source_reset_count, source_update_count,
    )


def _record_photons_recovery_receipt(
    *,
    proof: Dict[str, Any],
    recovery_mode: str,
    generation: int,
    source: Optional[Dict[str, Any]],
    source_identity: Optional[Dict[str, Any]] = None,
    source_checkpoint: Optional[Dict[str, Any]] = None,
    history: Optional[Dict[str, Any]] = None,
    producer_mutated: bool,
) -> Dict[str, Any]:
    """Attach one immutable Pi receipt to the durable PHOTONS recovery proof row."""
    boundary_id = _require_int(proof.get("detail_id"), "PHOTONS receipt proof.detail_id", minimum=1)
    boundary_sequence_expected = _require_int(
        proof.get("sequence"), "PHOTONS receipt proof.sequence", minimum=1
    )
    boundary_reset_expected = _require_int(
        proof.get("reset_count"), "PHOTONS receipt proof.reset_count"
    )
    boundary_update_expected = _require_int(
        proof.get("update_count"), "PHOTONS receipt proof.update_count", minimum=1
    )

    if source is not None:
        source_id = _require_int(source.get("db_detail_id"), "PHOTONS receipt source.detail_id", minimum=1)
        source_sequence = _require_int(source.get("sequence"), "PHOTONS receipt source.sequence", minimum=1)
        source_reset = _require_int(source.get("reset_count"), "PHOTONS receipt source.reset_count")
        source_update = _require_int(source.get("update_count"), "PHOTONS receipt source.update_count", minimum=1)
        if source_checkpoint is None:
            candidate = source.get("ppb_restore_checkpoint")
            source_checkpoint = candidate if isinstance(candidate, dict) else None
    else:
        identity = _require_dict(source_identity, "PHOTONS receipt source_identity")
        source_sequence = _require_int(identity.get("source_sequence"), "PHOTONS receipt source_sequence", minimum=1)
        source_reset = _require_int(identity.get("source_reset_count"), "PHOTONS receipt source_reset_count")
        source_update = _require_int(identity.get("source_update_count"), "PHOTONS receipt source_update_count", minimum=1)
        source_id = _find_photons_recovery_source_detail_id(
            boundary_detail_id=boundary_id,
            source_sequence=source_sequence,
            source_reset_count=source_reset,
            source_update_count=source_update,
        )

    mode = str(recovery_mode).strip().upper()
    # A fresh restore proves N+1. A Pi that itself restarted during that
    # handshake may first durably observe a later, real descendant. Preserve
    # that distinction; do not hunt for or manufacture a missing first row.
    exact_n_plus_1 = mode == "HELD_RESTORE"
    checkpoint_summary = _photons_checkpoint_receipt_summary(source_checkpoint)
    if source_checkpoint is not None and (
        int(checkpoint_summary["reset_count"]) != source_reset
        or int(checkpoint_summary["update_count"]) != source_update
    ):
        raise RuntimeError("PHOTONS recovery receipt checkpoint chronology disagrees with source")

    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            "SELECT payload FROM campaign_detail WHERE id = %s AND campaign_type = %s FOR UPDATE",
            (boundary_id, CAMPAIGN_TYPE_LANTERN),
        )
        row = cur.fetchone()
        if row is None:
            raise RuntimeError(
                f"PHOTONS recovery receipt boundary detail_id={boundary_id} is missing"
            )
        boundary = row["payload"]
        if isinstance(boundary, str):
            boundary = json.loads(boundary)
        if not isinstance(boundary, dict) or boundary.get("schema") != PHOTONS_SCHEMA:
            raise RuntimeError("PHOTONS recovery receipt boundary is not PHOTONS_V1")
        instrument = _require_dict(boundary.get("photons"), "PHOTONS receipt boundary.photons")
        stats = _require_dict(instrument.get("stats"), "PHOTONS receipt boundary.stats")
        recovery = _require_dict(instrument.get("recovery"), "PHOTONS receipt boundary.recovery")
        boundary_sequence = _require_int(boundary.get("sequence"), "PHOTONS receipt boundary.sequence", minimum=1)
        boundary_reset = _require_int(stats.get("reset_count"), "PHOTONS receipt boundary.reset_count")
        boundary_update = _require_int(stats.get("update_count"), "PHOTONS receipt boundary.update_count", minimum=1)
        if (
            boundary_sequence != boundary_sequence_expected
            or boundary_reset != boundary_reset_expected
            or boundary_update != boundary_update_expected
        ):
            raise RuntimeError("PHOTONS recovery receipt proof identity changed after durability")
        if _require_int(recovery.get("generation"), "PHOTONS receipt generation") != int(generation):
            raise RuntimeError("PHOTONS recovery receipt generation disagrees with proof row")
        if _require_bool(recovery.get("fresh_physical_ancestry"), "PHOTONS receipt fresh ancestry") is not True:
            raise RuntimeError("PHOTONS recovery receipt boundary lacks fresh physical ancestry")
        if exact_n_plus_1 and not (
            boundary_sequence == source_sequence + 1
            and boundary_reset == source_reset
            and boundary_update == source_update + 1
        ):
            raise RuntimeError(
                "PHOTONS recovery receipt boundary is not exact source N+1: "
                f"source={source_sequence}/{source_reset}/{source_update} "
                f"boundary={boundary_sequence}/{boundary_reset}/{boundary_update}"
            )
        if not exact_n_plus_1 and not (
            boundary_sequence > source_sequence
            and boundary_reset == source_reset
            and boundary_update > source_update
        ):
            raise RuntimeError("PHOTONS live-adopt receipt boundary is not a monotonic descendant")

        history_receipt: Optional[Dict[str, Any]] = None
        if isinstance(history, dict):
            history_receipt = {
                "scope": history.get("history_scope"),
                "truncated": bool(history.get("history_truncated")),
                "staged_second_count": int(history.get("staged_second_count") or 0),
                "staged_minute_count": int(history.get("staged_minute_count") or 0),
                "surrendered_second_endpoints": int(
                    history.get("surrendered_second_endpoints") or 0
                ),
                "surrendered_minute_endpoints": int(
                    history.get("surrendered_minute_endpoints") or 0
                ),
                "second_origin_promoted": bool(history.get("second_origin_promoted")),
                "minute_origin_promoted": bool(history.get("minute_origin_promoted")),
                "second_current_promoted": bool(history.get("second_current_promoted")),
                "minute_current_promoted": bool(history.get("minute_current_promoted")),
            }

        campaign = boundary.get("campaign")
        campaign_receipt = None
        if isinstance(campaign, dict):
            campaign_receipt = {
                "campaign": str(campaign.get("campaign") or ""),
                "public_count": _require_int(
                    campaign.get("public_count"),
                    "PHOTONS receipt campaign.public_count",
                    minimum=1,
                ),
                "start_after_sequence": _require_int(
                    campaign.get("start_after_sequence"),
                    "PHOTONS receipt campaign.start_after_sequence",
                    minimum=1,
                ),
            }

        receipt: Dict[str, Any] = {
            "schema": PHOTONS_RECOVERY_RECEIPT_SCHEMA,
            "subsystem": "PHOTONS",
            "recorded_at_utc": _utc_now_z(),
            "recovery_mode": mode,
            "generation": int(generation),
            "producer_mutated": bool(producer_mutated),
            "source": {
                "detail_id": int(source_id),
                "sequence": int(source_sequence),
                "reset_count": int(source_reset),
                "update_count": int(source_update),
            },
            "checkpoint": checkpoint_summary,
            "boundary": {
                "detail_id": int(boundary_id),
                "sequence": int(boundary_sequence),
                "reset_count": int(boundary_reset),
                "update_count": int(boundary_update),
            },
            "proof": {
                "contract": (
                    "EXACT_SOURCE_N_PLUS_1" if exact_n_plus_1 else "MONOTONIC_LIVE_DESCENDANT"
                ),
                "durable": True,
                "fresh_physical_ancestry": True,
            },
        }
        if history_receipt is not None:
            receipt["history"] = history_receipt
        if campaign_receipt is not None:
            receipt["campaign"] = campaign_receipt

        existing = boundary.get("recovery_receipt")
        if existing is not None:
            if not isinstance(existing, dict):
                raise RuntimeError("PHOTONS recovery boundary has malformed recovery_receipt")
            existing_mode = str(existing.get("recovery_mode") or "").strip().upper()
            mode_compatible = bool(
                existing_mode == mode
                or (mode == "PENDING_RESTORE_PROOF" and existing_mode == "HELD_RESTORE")
            )
            same_identity = bool(
                existing.get("schema") == PHOTONS_RECOVERY_RECEIPT_SCHEMA
                and _require_int(
                    _require_dict(existing.get("source"), "existing PHOTONS receipt source").get("detail_id"),
                    "existing PHOTONS receipt source.detail_id",
                    minimum=1,
                ) == source_id
                and _require_int(
                    _require_dict(existing.get("boundary"), "existing PHOTONS receipt boundary").get("detail_id"),
                    "existing PHOTONS receipt boundary.detail_id",
                    minimum=1,
                ) == boundary_id
                and mode_compatible
            )
            if not same_identity:
                raise RuntimeError(
                    f"PHOTONS recovery boundary detail_id={boundary_id} already has a different receipt"
                )
            return copy.deepcopy(existing)

        cur.execute(
            """
            UPDATE campaign_detail
            SET payload = jsonb_set(payload, '{recovery_receipt}', %s::jsonb, true)
            WHERE id = %s AND campaign_type = %s
            """,
            (json.dumps(receipt, separators=(",", ":")), boundary_id, CAMPAIGN_TYPE_LANTERN),
        )
        if cur.rowcount != 1:
            raise RuntimeError(
                f"PHOTONS recovery receipt did not decorate exactly one boundary row: {boundary_id}"
            )

    logging.info(
        "🧾 [photons/recovery] durable recovery receipt recorded: mode=%s source_id=%d "
        "boundary_id=%d",
        mode,
        int(source_id),
        int(boundary_id),
    )
    return receipt


def _photons_recovery_source_row(
    checkpoint: Dict[str, Any],
) -> Optional[Dict[str, Any]]:
    """Return the singleton's exact owner; never rediscover it by JSON statistics."""
    if "canonical" in checkpoint:
        campaign = checkpoint["canonical"].get("campaign") or {}
        return {"id": checkpoint["durable_source_detail_id"],
                "campaign": campaign.get("campaign")}
    row = _checkpoint_store.load_source()
    return None if row is None else {"id": row["id"], "campaign": row["campaign"]}


def _checkpoint_matches_photons_state(
    checkpoint: Dict[str, Any], photons: Dict[str, Any]
) -> bool:
    instrument = photons.get("photons") if isinstance(photons, dict) else None
    stats = instrument.get("stats") if isinstance(instrument, dict) else None
    current = checkpoint.get("current") if isinstance(checkpoint, dict) else None
    if not isinstance(stats, dict) or not isinstance(current, dict):
        return False
    return bool(
        _require_int(stats.get("reset_count"), "PHOTONS.stats.reset_count")
        == _require_int(checkpoint.get("reset_count"), "PHOTONS recovery reset_count")
        and _require_int(stats.get("update_count"), "PHOTONS.stats.update_count", minimum=1)
        == _require_int(checkpoint.get("update_count"), "PHOTONS recovery update_count", minimum=1)
        and _require_int(stats.get("rolling_ppb_current_sequence"), "PHOTONS.stats.rolling_ppb_current_sequence", minimum=1)
        == _require_int(checkpoint.get("current_sequence"), "PHOTONS recovery current_sequence", minimum=1)
        and _require_int(stats.get("lap_count"), "PHOTONS.stats.lap_count")
        == _require_int(current.get("lap_count"), "PHOTONS recovery current.lap_count")
        and _require_int(stats.get("total_lap_gnss_ns"), "PHOTONS.stats.total_lap_gnss_ns")
        == _require_int(current.get("total_lap_gnss_ns"), "PHOTONS recovery current.total_lap_gnss_ns")
    )


def _checkpoint_matches_photons_source(
    checkpoint: Dict[str, Any], source: Dict[str, Any]
) -> bool:
    current = checkpoint.get("current") if isinstance(checkpoint, dict) else None
    if not isinstance(current, dict):
        return False
    return bool(
        _require_int(checkpoint.get("reset_count"), "PHOTONS recovery reset_count")
        == int(source["reset_count"])
        and _require_int(checkpoint.get("update_count"), "PHOTONS recovery update_count", minimum=1)
        == int(source["update_count"])
        and _require_int(current.get("sequence"), "PHOTONS recovery current.sequence", minimum=1)
        == int(source["update_count"])
        and _require_int(current.get("lap_count"), "PHOTONS recovery current.lap_count")
        == int(source["lap_count"])
        and _require_int(current.get("total_lap_gnss_ns"), "PHOTONS recovery current.total_lap_gnss_ns")
        == int(source["total_lap_gnss_ns"])
    )


def _recovery_checkpoint_for_selected_row(
    row: Dict[str, Any], source: Dict[str, Any]
) -> Dict[str, Any]:
    """Use the exact checkpoint loaded with this source, not a newer second read."""
    if "_recovery_checkpoint" in row:
        # The row owns the detached DB image until the snapshot takes it.
        return row["_recovery_checkpoint"]
    checkpoint = _read_photons_recovery_config()
    if checkpoint is None:
        payload = row.get("payload")
        if isinstance(payload, str):
            payload = json.loads(payload)
        payload = _require_dict(payload, "legacy PHOTONS campaign_detail.payload")
        legacy = payload.get("ppb_restore_checkpoint")
        if not isinstance(legacy, dict):
            raise RuntimeError(
                f"config.{PHOTONS_RECOVERY_CONFIG_KEY} is missing and selected "
                f"detail_id={int(row['id'])} has no legacy embedded checkpoint"
            )
        checkpoint = _normalize_saved_ppb_checkpoint(legacy)
        if not _checkpoint_matches_photons_source(checkpoint, source):
            raise RuntimeError(
                "legacy PHOTONS checkpoint does not match selected durable source"
            )
        with open_db(row_dict=True) as conn:
            _write_photons_recovery_config(conn.cursor(), checkpoint)
        logging.warning(
            "📦 [photons/ppb] migrated legacy embedded Better-Buckets checkpoint "
            "from detail_id=%d to config.%s",
            int(row["id"]),
            PHOTONS_RECOVERY_CONFIG_KEY,
        )
    if not _checkpoint_matches_photons_source(checkpoint, source):
        raise RuntimeError(
            f"config.{PHOTONS_RECOVERY_CONFIG_KEY} does not match selected "
            f"detail_id={int(row['id'])}"
        )
    return checkpoint


def _literal_recovery_history_from_source(source: Dict[str, Any]) -> Dict[str, Any]:
    """Return the exact durable PHOTONS history that may lawfully be staged.

    Aggregate N/T, Welfords, exclusions, chronology, and monotonic custody come
    from the selected canonical row. Better-Buckets history comes from the exact
    config.PHOTONS_RECOVERY singleton paired to that row's statistics identity.

    A complete checkpoint restores the complete bounded producer rings.  A
    structurally valid checkpoint that is merely warming after an observation
    gap may instead restore only exact retained testimony.  The bounded-ring
    representation may promote the separately durable epoch origin and/or exact
    current cumulative endpoint when retained ring entries are absent.  Those
    facts are producer-authored already; no unseen intermediate endpoint is
    synthesized.  Missing older ring ancestry is explicitly surrendered, while
    contradictory rolling lineage still fails.
    """
    raw = source.get("ppb_restore_checkpoint")
    saved = _normalize_saved_ppb_checkpoint(raw)

    current = _require_dict(saved.get("current"), "saved PHOTONS checkpoint current")
    expected = {
        "reset_count": int(source["reset_count"]),
        "update_count": int(source["update_count"]),
        "sequence": int(source["update_count"]),
        "lap_count": int(source["lap_count"]),
        "total_lap_gnss_ns": int(source["total_lap_gnss_ns"]),
    }
    observed = {
        "reset_count": int(saved["reset_count"]),
        "update_count": int(saved["update_count"]),
        "sequence": int(current.get("sequence") or 0),
        "lap_count": int(current.get("lap_count") or 0),
        "total_lap_gnss_ns": int(current.get("total_lap_gnss_ns") or 0),
    }
    if observed != expected:
        raise RuntimeError(
            "durable PHOTONS literal checkpoint does not close against its source row: "
            f"expected={expected!r} observed={observed!r}"
        )

    checkpoint_status = str(saved.get("status") or "")
    # A complete beacon ring has no science yet, but needs no suffix promotion
    # and must not be reported as truncated merely for having zero population.
    complete = bool(saved.get("recoverable")) or checkpoint_status == "WAITING_FOR_FIRST_RACE"
    if not complete and checkpoint_status not in {
        "WARMING_AFTER_OBSERVATION_GAP",
        "WARMING_FOR_COMPLETE_FIRMWARE_HISTORY",
    }:
        raise RuntimeError(
            "selected durable PHOTONS checkpoint cannot support literal-suffix restore: "
            f"detail_id={source.get('db_detail_id')} status={checkpoint_status!r} "
            f"second={saved.get('second_count')}/{saved.get('expected_second_count')} "
            f"minute={saved.get('minute_count')}/{saved.get('expected_minute_count')}"
        )

    second_history = copy.deepcopy(list(saved.get("second_history") or []))
    minute_history = copy.deepcopy(list(saved.get("minute_history") or []))
    expected_second = int(saved.get("expected_second_count") or 0)
    expected_minute = int(saved.get("expected_minute_count") or 0)
    source_update_count = int(source["update_count"])
    origin = copy.deepcopy(saved.get("origin") or _ppb_zero_endpoint())
    second_origin_promoted = False
    minute_origin_promoted = False
    second_current_promoted = False
    minute_current_promoted = False

    # The exact epoch origin is producer-authored testimony carried separately
    # from the bounded rings.  When the statistical epoch is younger than a
    # window, target_sequence is zero and the origin is the only truthful anchor.
    # Promote that already-durable fact into a partial restore image when useful;
    # this is not reconstruction of any unseen intermediate endpoint.
    if not complete:
        if (
            source_update_count <= PHOTONS_RECOVERY_10_MIN_SECONDS
            and (not second_history or int(second_history[0]["sequence"]) != 0)
            and len(second_history) < expected_second
        ):
            second_history.insert(0, copy.deepcopy(origin))
            second_origin_promoted = True
        if (
            source_update_count <= PHOTONS_RECOVERY_24_HOUR_SECONDS
            and (not minute_history or int(minute_history[0]["sequence"]) != 0)
            and len(minute_history) < expected_minute
        ):
            minute_history.insert(0, copy.deepcopy(origin))
            minute_origin_promoted = True

        # RECOVERY_COMMIT requires SECOND history to terminate at the aggregate
        # source endpoint.  ``current`` is already exact producer-authored
        # checkpoint testimony, so promoting it into a sparse/empty staged ring
        # changes representation only; it does not reconstruct any unseen row.
        if not second_history or not _ppb_endpoints_equal(second_history[-1], current):
            if len(second_history) >= expected_second:
                raise RuntimeError(
                    "PHOTONS literal SECOND history has no capacity for exact current endpoint"
                )
            if second_history and int(second_history[-1]["sequence"]) >= int(current["sequence"]):
                raise RuntimeError(
                    "PHOTONS literal SECOND history does not precede exact current endpoint"
                )
            second_history.append(copy.deepcopy(current))
            second_current_promoted = True

        # Firmware also requires at least one MINUTE endpoint.  If Pi retained no
        # minute-ring entry (or only promoted the exact epoch origin above), the
        # exact current cumulative endpoint is a lawful minimal new ring image.
        # Future minute history then warms forward from testimony we actually own.
        if not minute_history or (
            minute_origin_promoted
            and len(minute_history) == 1
            and _ppb_endpoints_equal(minute_history[0], origin)
        ):
            if len(minute_history) >= expected_minute:
                raise RuntimeError(
                    "PHOTONS literal MINUTE history has no capacity for exact current endpoint"
                )
            minute_history.append(copy.deepcopy(current))
            minute_current_promoted = True

    if not second_history or not minute_history:
        raise RuntimeError(
            "durable PHOTONS checkpoint has no literal Better-Buckets history to stage"
        )
    if not _ppb_endpoints_equal(second_history[-1], current):
        raise RuntimeError("PHOTONS literal second-history tail is not the source endpoint")

    if len(second_history) > expected_second or len(minute_history) > expected_minute:
        raise RuntimeError(
            "PHOTONS literal restore image exceeds the source producer ring counts"
        )
    missing_second = max(0, expected_second - len(second_history))
    missing_minute = max(0, expected_minute - len(minute_history))
    history_truncated = not complete
    if complete and (missing_second or missing_minute):
        raise RuntimeError("recoverable PHOTONS checkpoint unexpectedly lacks literal ring entries")

    if complete:
        history_scope = "COMPLETE_PRODUCER_RING"
    elif (second_current_promoted or minute_current_promoted) and (
        second_origin_promoted or minute_origin_promoted
    ):
        history_scope = "LITERAL_SUFFIX_WITH_EXACT_BOUNDARY_TESTIMONY"
    elif second_current_promoted or minute_current_promoted:
        history_scope = "LITERAL_SUFFIX_WITH_EXACT_CURRENT"
    elif second_origin_promoted or minute_origin_promoted:
        history_scope = "LITERAL_SUFFIX_WITH_EXACT_EPOCH_ORIGIN"
    else:
        history_scope = "LITERAL_SUFFIX_ONLY"

    return {
        "schema": "PHOTONS_LITERAL_PPB_RESTORE_V1",
        "authority": "DURABLE_LITERAL_CHECKPOINT",
        "history_scope": history_scope,
        "history_truncated": history_truncated,
        "source_db_detail_id": int(source["db_detail_id"]),
        "source_reset_count": int(source["reset_count"]),
        "source_update_count": int(source["update_count"]),
        "checkpoint_status": checkpoint_status,
        "checkpoint_seed_source": saved.get("seed_source"),
        "gap_count": int(saved.get("gap_count") or 0),
        "source_expected_second_count": expected_second,
        "source_expected_minute_count": expected_minute,
        "staged_second_count": len(second_history),
        "staged_minute_count": len(minute_history),
        "surrendered_second_endpoints": missing_second,
        "surrendered_minute_endpoints": missing_minute,
        "second_origin_promoted": second_origin_promoted,
        "minute_origin_promoted": minute_origin_promoted,
        "second_current_promoted": second_current_promoted,
        "minute_current_promoted": minute_current_promoted,
        "second_history": second_history,
        "minute_history": minute_history,
    }


def _restore_ppb_checkpoint_runtime(
    checkpoint: Dict[str, Any],
    *,
    source_db_detail_id: Optional[int],
    reason: str = "RESTORED_FROM_DURABLE_PHOTONS",
    seed_source: str = "DURABLE_PI_CHECKPOINT",
) -> Dict[str, Any]:
    global _ppb_checkpoint_runtime
    saved = _normalize_saved_ppb_checkpoint(checkpoint)
    with _ppb_checkpoint_lock:
        runtime = _ppb_checkpoint_new_runtime(
            reason=str(reason),
            seed_source=str(seed_source),
            gap_count=int(saved.get("gap_count") or 0),
            last_gap=(
                saved.get("last_gap")
                if isinstance(saved.get("last_gap"), dict)
                else None
            ),
        )
        runtime["reset_count"] = int(saved["reset_count"])
        runtime["last_update_count"] = int(saved["update_count"])
        runtime["last_delta_signature"] = saved.get("last_delta_signature")
        runtime["rolling_sequence"] = int(saved["rolling_sequence"])
        runtime["current_sequence"] = int(saved["current_sequence"])
        runtime["expected_second_count"] = int(saved["expected_second_count"])
        runtime["expected_minute_count"] = int(saved["expected_minute_count"])
        runtime["last_minute_key"] = int(saved["last_minute_key"])
        runtime["origin_valid"] = bool(saved["origin_valid"])
        runtime["origin"] = copy.deepcopy(saved["origin"])
        runtime["current"] = copy.deepcopy(saved["current"])
        runtime["second_history"].extend(copy.deepcopy(saved["second_history"]))
        runtime["minute_history"].extend(copy.deepcopy(saved["minute_history"]))
        runtime["second_slots"] = deque(restored_slots(saved, "second"),
                                        maxlen=PHOTONS_RECOVERY_SECOND_CAPACITY)
        runtime["minute_slots"] = deque(restored_slots(saved, "minute"),
                                        maxlen=PHOTONS_RECOVERY_MINUTE_CAPACITY)
        runtime["contiguous_from_update_count"] = saved.get(
            "contiguous_from_update_count"
        )
        runtime["seed_source_db_detail_id"] = (
            int(source_db_detail_id) if source_db_detail_id is not None else None
        )
        runtime["proof_checks"] = int(saved.get("proof_checks") or 0)
        runtime["rolling_custody_lost"] = saved.get("status") == "ROLLING_CUSTODY_LOST"
        _ppb_checkpoint_runtime = runtime
        return _ppb_checkpoint_snapshot_locked(runtime)


def _adopt_held_restore_checkpoint_runtime(
    *,
    source: Dict[str, Any],
    literal_history: Dict[str, Any],
) -> Dict[str, Any]:
    """Mirror the exact Better-Buckets rings just committed into a newborn producer.

    Before RECOVERY_COMMIT, Pi runtime describes the durable source producer,
    including that producer's advertised ring counts.  A literal-suffix held
    restore intentionally creates a new producer whose bounded rings contain only
    the endpoints actually staged.  After firmware accepts the commit, rebase the
    Pi's expected ring sizes to that exact installed image before workers consume
    the first N+1 row.

    This does not heal the historical observation gap.  ``last_gap`` and the
    retained suffix remain evidence; only the new producer's ring geometry is
    updated to the state we just proved and installed.
    """
    global _ppb_checkpoint_runtime

    second_history = copy.deepcopy(list(literal_history.get("second_history") or []))
    minute_history = copy.deepcopy(list(literal_history.get("minute_history") or []))
    if not second_history or not minute_history:
        raise RuntimeError("held PHOTONS restore committed without literal ring history")

    with _ppb_checkpoint_lock:
        runtime = _ppb_checkpoint_runtime_ensure_locked()
        current = _require_dict(runtime.get("current"), "held restore Pi checkpoint current")
        expected_identity = {
            "reset_count": int(source["reset_count"]),
            "update_count": int(source["update_count"]),
            "sequence": int(source["update_count"]),
            "lap_count": int(source["lap_count"]),
            "total_lap_gnss_ns": int(source["total_lap_gnss_ns"]),
        }
        observed_identity = {
            "reset_count": int(runtime.get("reset_count") or 0),
            "update_count": int(runtime.get("last_update_count") or 0),
            "sequence": int(current.get("sequence") or 0),
            "lap_count": int(current.get("lap_count") or 0),
            "total_lap_gnss_ns": int(current.get("total_lap_gnss_ns") or 0),
        }
        if observed_identity != expected_identity:
            raise RuntimeError(
                "Pi PHOTONS checkpoint changed while held restore was staged: "
                f"expected={expected_identity!r} observed={observed_identity!r}"
            )
        source_second_history = list(runtime["second_history"])
        source_minute_history = list(runtime["minute_history"])
        expected_origin = copy.deepcopy(runtime.get("origin") or _ppb_zero_endpoint())

        def staged_history_matches_source(
            staged_values: List[Dict[str, Any]],
            source_values: List[Dict[str, Any]],
            *,
            origin_promoted: bool,
            current_promoted: bool,
        ) -> bool:
            expected_values = copy.deepcopy(source_values)
            if origin_promoted and (
                not expected_values
                or not _ppb_endpoints_equal(expected_values[0], expected_origin)
            ):
                expected_values.insert(0, copy.deepcopy(expected_origin))
            if current_promoted and (
                not expected_values
                or not _ppb_endpoints_equal(expected_values[-1], current)
            ):
                expected_values.append(copy.deepcopy(current))
            return staged_values == expected_values

        if not staged_history_matches_source(
            second_history,
            source_second_history,
            origin_promoted=bool(literal_history.get("second_origin_promoted")),
            current_promoted=bool(literal_history.get("second_current_promoted")),
        ):
            raise RuntimeError("Pi PHOTONS second history changed while held restore was staged")
        if not staged_history_matches_source(
            minute_history,
            source_minute_history,
            origin_promoted=bool(literal_history.get("minute_origin_promoted")),
            current_promoted=bool(literal_history.get("minute_current_promoted")),
        ):
            raise RuntimeError("Pi PHOTONS minute history changed while held restore was staged")

        runtime["second_history"].clear()
        runtime["second_history"].extend(copy.deepcopy(second_history))
        runtime["minute_history"].clear()
        runtime["minute_history"].extend(copy.deepcopy(minute_history))
        runtime["expected_second_count"] = len(second_history)
        runtime["expected_minute_count"] = len(minute_history)
        # A newborn owns exactly the literal entries just installed. Unknown
        # positions from its predecessor are not fabricated firmware endpoints.
        runtime["second_slots"] = deque(copy.deepcopy(second_history),
                                        maxlen=PHOTONS_RECOVERY_SECOND_CAPACITY)
        runtime["minute_slots"] = deque(copy.deepcopy(minute_history),
                                        maxlen=PHOTONS_RECOVERY_MINUTE_CAPACITY)
        runtime["seed_source"] = (
            "DURABLE_LITERAL_SUFFIX_HELD_RESTORE"
            if literal_history.get("history_truncated")
            else "DURABLE_COMPLETE_HELD_RESTORE"
        )
        runtime["status_reason"] = (
            "HELD_RESTORE_LITERAL_SUFFIX_INSTALLED"
            if literal_history.get("history_truncated")
            else "HELD_RESTORE_COMPLETE_RING_INSTALLED"
        )
        runtime["seed_source_db_detail_id"] = int(source["db_detail_id"])
        runtime["rolling_custody_lost"] = False
        _ppb_checkpoint_runtime = runtime
        return _ppb_checkpoint_snapshot_locked(runtime)


def _ppb_checkpoint_report_surface() -> Dict[str, Any]:
    with _ppb_checkpoint_lock:
        if _ppb_checkpoint_runtime is None:
            checkpoint = None
        else:
            checkpoint = _ppb_checkpoint_snapshot_locked(_ppb_checkpoint_runtime)
        return {
            "checkpoint": checkpoint,
            "rows_verified": _ppb_checkpoint_rows_verified,
            "recoverable_rows": _ppb_checkpoint_recoverable_rows,
            "warming_rows": _ppb_checkpoint_warming_rows,
            "gap_count": _ppb_checkpoint_gap_count,
            "ingest_failure_count": _ppb_checkpoint_ingest_failure_count,
            "last_ingest_failure": copy.deepcopy(_ppb_checkpoint_last_ingest_failure),
            "live_reacquire_requested": _ppb_checkpoint_reacquire_requested.is_set(),
            "live_reacquire_worker_started": _ppb_checkpoint_reacquire_worker_started.is_set(),
            "live_reacquire_request_count": _ppb_checkpoint_reacquire_request_count,
            "live_reacquire_success_count": _ppb_checkpoint_reacquire_success_count,
            "live_reacquire_failure_count": _ppb_checkpoint_reacquire_failure_count,
            "live_reacquire_last_result": copy.deepcopy(
                _ppb_checkpoint_reacquire_last_result
            ),
            "live_reacquire_last_failure": copy.deepcopy(
                _ppb_checkpoint_reacquire_last_failure
            ),
        }


def _restore_photons_pi_state(snapshot):
    """One recovery entry point for all Pi populations and the current readout."""
    global _latest_photons
    canonical = snapshot.canonical if snapshot is not None else None
    checkpoint = snapshot.ppb_restore_checkpoint if snapshot is not None else None
    _analysis.restore(canonical, checkpoint)
    _calibration.restore_lookup(canonical, (checkpoint or {}).get("lap_scatter"))
    with _state_lock:
        _latest_photons = copy.deepcopy(canonical)


def _ppb_rollback_image(runtime):
    """Detach both histories and both optional gap-slot rings for rollback.

    Producer endpoints are flat dictionaries of three integers. Copy every
    dictionary, preserve None holes and maxlen, and deep-copy all other state
    (including the nested proof). No shared mutable endpoints with live state.
    """
    if runtime is None:
        return None
    saved = {}
    for key, value in runtime.items():
        if key in ("second_history", "minute_history", "second_slots", "minute_slots"):
            saved[key] = deque((None if e is None else e.copy() for e in value),
                               maxlen=value.maxlen)
        else:
            saved[key] = copy.deepcopy(value)
    return saved


def _state_transaction_savepoint(timing):
    # Called with the existing maintenance lock held by the state owner.
    with _ppb_checkpoint_lock, _campaign_lock:
        _cadence_mark(timing, "savepoint_locks")
        analysis = _analysis.memory()
        _cadence_mark(timing, "savepoint_analysis_copy")
        ppb = _ppb_rollback_image(_ppb_checkpoint_runtime)
        _cadence_mark(timing, "savepoint_ppb_copy")
        active = copy.deepcopy(_active_campaign)
        closing = copy.deepcopy(_closing_campaigns)
        _cadence_mark(timing, "savepoint_campaign_copy")
        return analysis, ppb, active, closing


def _state_transaction_rollback(saved):
    global _ppb_checkpoint_runtime, _active_campaign, _closing_campaigns
    with _ppb_checkpoint_lock, _campaign_lock:
        _analysis.rollback(saved[0])
        _ppb_checkpoint_runtime = saved[1]
        _active_campaign, _closing_campaigns = saved[2], saved[3]


def _active_lantern_has_committed_state(master, saved):
    if master is None:
        return False
    if saved is not None and "canonical" in saved:
        campaign = saved["canonical"].get("campaign") or {}
        return (campaign.get("campaign_id") == master["campaign_id"]
                and campaign.get("public_count", 0) > 0)
    # Only the pre-holistic first-upgrade path needs this legacy head probe.
    return _lantern_campaign_has_details(master["campaign"])


def _complete_live_checkpoint():
    """Do not call recovery complete while producer-ring custody is warming.

    Ordinary gap-free reuse costs no producer RPC. Missing positions are fetched
    read-only from the survivor, then the controller waits for their aligned
    observation + whole checkpoint to cross the normal persistence transaction.
    Neither this controller nor the export worker writes a competing snapshot.
    """
    with _ppb_checkpoint_lock:
        current = _ppb_checkpoint_snapshot_locked(_ppb_checkpoint_runtime_ensure_locked())
    if (current["status"] in {"RECOVERABLE", "WAITING_FOR_FIRST_RACE"} and
            current["second_count"] == current["expected_second_count"] and
            current["minute_count"] == current["expected_minute_count"]):
        result = {"refreshed": False, "teensy_rpc_used": False,
                  "basis": "RETAINED_PRODUCER_ENDPOINTS",
                  "reset_count": current["reset_count"], "update_count": current["update_count"]}
    else:
        result = _refresh_ppb_checkpoint_from_live_photons()
        result["teensy_rpc_used"] = True
    deadline = time.monotonic() + PHOTONS_RECOVERY_PROOF_TIMEOUT_S
    while time.monotonic() < deadline:
        saved = _read_photons_recovery_config()
        if saved is not None:
            if saved["reset_count"] != result["reset_count"]:
                raise RuntimeError("PHOTONS epoch changed during live checkpoint completion")
            if (saved["status"] in {"RECOVERABLE", "WAITING_FOR_FIRST_RACE"} and
                    saved["update_count"] >= result["update_count"] and
                    saved["second_count"] == saved["expected_second_count"] and
                    saved["minute_count"] == saved["expected_minute_count"]):
                return {**result, "durable_source_detail_id": saved["durable_source_detail_id"],
                        "durable_update_count": saved["update_count"],
                        "status": saved["status"], "recoverable": saved["recoverable"],
                        "second_count": saved["second_count"],
                        "minute_count": saved["minute_count"]}
        if _hard_failure_active():
            raise RuntimeError("PHOTONS failed before whole live checkpoint reached durability")
        time.sleep(0.05)
    raise RuntimeError("PHOTONS whole live checkpoint did not reach durability")


def _pd_out_statistics(instrument):
    """Interpret each fragment independently; never alter recovery or correction."""
    pd = instrument.get("pd_out") or {}
    scale = 3300.0 / 4095.0  # nominal reference, not an ADC calibration
    # A diagnostic problem belongs to that channel alone. Preserve the wire
    # evidence for the independent voltage witness, not a fabricated 0 mV.
    try:
        high = (_pd_sample_moments(pd["sample_count"], pd["high_sum_counts"],
                                   pd["high_sum_squares_counts"], scale) if pd else None)
    except (KeyError, ValueError) as exc:
        logging.warning("[photons/adc] HIGH moments unavailable: %s", exc)
        high = None
    try:
        low = _pd_low_statistics(pd)
    except (KeyError, ValueError, TypeError) as exc:
        logging.warning("[photons/adc] LOW moments unavailable: %s", exc)
        low = None
    return {
        "schema": "PI_PD_OUT_STATISTICS_V1",
        "fragment_elapsed_ms": instrument["fragment_elapsed_ms"],
        "voltage_units": "mV", "reference": "NOMINAL_3300_MV",
        "se_policy": "SD_DIV_SQRT_N_IID_ONLY_NOT_CALIBRATION_OR_DRIFT_UNCERTAINTY",
        "high": high, "low": low,
    }


def _make_photons(
    fragment: Payload, system_context: Dict[str, Any], timing
) -> Tuple[Payload, Dict[str, Any]]:
    """Form canonical PHOTONS_V1 from firmware testimony + authoritative SYSTEM context."""
    global _ppb_checkpoint_runtime
    global _ppb_checkpoint_ingest_failure_count
    global _ppb_checkpoint_last_ingest_failure

    sequence, publish_count, pps_count, instrument = _validate_photons_fragment(fragment)
    system_context = _require_dict(system_context, "SYSTEM.REPORT.payload")
    _cadence_mark(timing, "fragment_validation")

    state: Payload = {
        "schema": PHOTONS_SCHEMA,
        "source_schema": fragment.get("schema"),
        "sequence": sequence,
        "publish_count": publish_count,
        "pps_count": pps_count,
        "published_at_utc": _utc_now_z(),
    }

    ingress = fragment["_pi_ingress"]
    context_timing = system_context["_pi_context_timing"]
    state["context_timing"] = {
        "fragment_received_at_utc": ingress["utc"],
        "context_at_utc": context_timing["context_at_utc"],
        "context_after_ingress_ms": (context_timing["monotonic"] - ingress["monotonic"]) * 1000,
        "round_trip_ms": context_timing["round_trip_ms"],
        "alignment": "SYSTEM_RPC_MIDPOINT_V1",
    }

    # SYSTEM-owned source payloads remain transitive and structurally intact.
    # Missing optional objects remain explicit empty objects; PHOTONS does not
    # synthesize replacement environmental, GNSS, power, or platform testimony.
    for field in SYSTEM_CONTEXT_FIELDS:
        value = system_context.get(field)
        state[field] = copy.deepcopy(value) if isinstance(value, dict) else {}

    # Preserve the existing PHOTONS_V1 thermal-report witness path while SYSTEM
    # groups all three environmental devices under their physical locations.
    state["receiver"] = copy.deepcopy(system_context["environment"]["pd"])
    state["temperature_monitor"] = live_temperature(
        _instantaneous_pd(state), _pd_settings()
    )

    # Keep raw acquisition and recovery testimony intact. Pi interpretation
    # lives in measurement, independently of the firmware accumulators.
    state["photons"] = copy.deepcopy(instrument)
    state["pd_out_statistics"] = _pd_out_statistics(instrument)
    # Pi observation at receipt, never a claim about every race in this fragment.
    # Recovery probes are not ingress and have no corresponding DAC snapshot.
    if "_pi_laser_dac" in fragment:
        state["laser_dac"] = {
            **copy.deepcopy(fragment["_pi_laser_dac"]),
            "observation_at_utc": ingress["utc"],
            "alignment": "PI_STATE_AT_FRAGMENT_RECEIPT_NOT_RACE_AUTHORITY",
        }
    stats = _require_dict(instrument.get("stats"), "PHOTONS_FRAGMENT.photons.stats")

    _cadence_mark(timing, "canonical_context_copy")

    # Reject a mismatched witness before advancing the Pi's rolling checkpoint.
    firmware = instrument["voltage_normalization"]
    state["normalization"] = {
        "schema": firmware["schema"],
        "normalization_id": firmware["model_id"],
        "application": firmware["application"],
        "voltage_source": firmware["voltage_source"],
        **{key: firmware[key] for key in voltage_coefficient_fields(firmware["model_id"])},
    }
    state["measurement"] = _normalizer.measure(state)
    state["nor14_alpha"] = nor14_alpha.preview(instrument, DEFAULT_SEED)
    _cadence_mark(timing, "normalization")

    # Fold the producer-authored Better-Buckets delta before publication. The
    # complete literal recovery image is private continuation state committed to
    # config.PHOTONS_RECOVERY; canonical PHOTONS never transports the bounded ring.
    with _ppb_checkpoint_lock:
        _cadence_mark(timing, "ppb_lock")
        checkpoint_before = _ppb_rollback_image(_ppb_checkpoint_runtime)
        _cadence_mark(timing, "ppb_rollback_copy")
        try:
            checkpoint = _ppb_checkpoint_ingest(stats)
            _ppb_checkpoint_changed.notify_all()
            _cadence_mark(timing, "ppb_ingest_snapshot")
        except Exception as exc:
            _ppb_checkpoint_runtime = checkpoint_before
            _ppb_checkpoint_ingest_failure_count += 1
            failure = {
                "schema": "PHOTONS_PPB_CHECKPOINT_INGEST_ERROR_V1",
                "at_utc": _utc_now_z(),
                "sequence": sequence,
                "reset_count": stats.get("reset_count"),
                "update_count": stats.get("update_count"),
                "error": str(exc),
                "failure_count": _ppb_checkpoint_ingest_failure_count,
                "canonical_row_rejected": True,
            }
            _ppb_checkpoint_last_ingest_failure = copy.deepcopy(failure)
            logging.exception(
                "💥 [photons/ppb-checkpoint] literal checkpoint ingest failed; "
                "rejecting canonical PHOTONS row"
            )
            raise
    return state, checkpoint


# ---------------------------------------------------------------------
# Phase 5 durable recovery court
# ---------------------------------------------------------------------

def _recovery_status_set(state: str, **details: Any) -> None:
    global _recovery_status
    with _recovery_lock:
        current = dict(_recovery_status)
        current.update(details)
        current["schema"] = "PHOTONS_PI_RECOVERY_V1"
        current["enabled"] = True
        current["state"] = str(state)
        current["updated_at_utc"] = _utc_now_z()
        _recovery_status = current


def _new_recovery_generation() -> int:
    generation = int(time.monotonic_ns() & 0xFFFFFFFF)
    return generation if generation != 0 else 1


def _load_active_lantern_master() -> Optional[Dict[str, Any]]:
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT
                master.id,
                master.campaign,
                master.ts,
                master.payload
            FROM campaign_master AS master
            WHERE master.campaign_type = %s
              AND master.active = true
            ORDER BY master.ts DESC, master.id DESC
            LIMIT 2
            """,
            (CAMPAIGN_TYPE_LANTERN,),
        )
        rows = cur.fetchall()

    if len(rows) > 1:
        raise RuntimeError("multiple active LANTERN campaign masters")
    if not rows:
        return None

    row = rows[0]
    payload = row["payload"]
    if isinstance(payload, str):
        payload = json.loads(payload)
    payload = _require_dict(payload, "active LANTERN campaign_master.payload")
    started_at = payload.get("started_at")
    if not started_at:
        raise RuntimeError("active LANTERN campaign master lacks started_at")

    out: Dict[str, Any] = {
        "campaign": str(row["campaign"]),
        "campaign_id": int(row["id"]),
        "started_at": str(started_at),
        "master_payload": copy.deepcopy(payload),
    }
    return out


def _lantern_campaign_has_details(campaign_name: str) -> bool:
    """Return whether this campaign owns any durable detail without counting history."""
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT id
            FROM campaign_detail
            WHERE campaign_type = %s
              AND campaign = %s
            ORDER BY id DESC
            LIMIT 1
            """,
            (CAMPAIGN_TYPE_LANTERN, campaign_name),
        )
        row = cur.fetchone()
    if row is None:
        return False
    if not isinstance(row, dict) or row.get("id") is None:
        raise RuntimeError("PHOTONS campaign-detail existence court returned malformed testimony")
    return True


def _count_lantern_campaign_details(campaign_name: str) -> int:
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT COUNT(*) AS count
            FROM campaign_detail
            WHERE campaign_type = %s
              AND campaign = %s
            """,
            (CAMPAIGN_TYPE_LANTERN, campaign_name),
        )
        row = cur.fetchone()
    return int(row["count"] if row else 0)


def _recovery_welford_args(prefix: str, state: Dict[str, Any]) -> Dict[str, Any]:
    return {
        f"{prefix}_n": int(state["n"]),
        f"{prefix}_mean": format(float(state["mean"]), ".17g"),
        f"{prefix}_m2": format(float(state["m2"]), ".17g"),
        f"{prefix}_min": format(float(state["min"]), ".17g"),
        f"{prefix}_max": format(float(state["max"]), ".17g"),
    }


def _canonical_recovery_state_from_row(
    row: Dict[str, Any],
    *,
    active_master: Optional[Dict[str, Any]],
    require_active_campaign: bool,
) -> Dict[str, Any]:
    if not bool(row.get("viable")):
        raise ValueError("campaign_detail.viable is false")

    payload = row.get("payload")
    if isinstance(payload, str):
        payload = json.loads(payload)
    state = copy.deepcopy(_require_dict(payload, "campaign_detail.payload"))
    if state.get("schema") != PHOTONS_SCHEMA:
        raise ValueError(f"unsupported canonical schema {state.get('schema')!r}")

    sequence = _require_int(state.get("sequence"), "PHOTONS.sequence", minimum=1)
    publish_count = _require_int(
        state.get("publish_count"), "PHOTONS.publish_count", minimum=1
    )
    db_sequence = row.get("sequence")
    if db_sequence is not None and _require_int(
        db_sequence, "campaign_detail.sequence", minimum=1
    ) != sequence:
        raise ValueError("campaign_detail sequence does not match canonical payload")
    instrument = _require_dict(state.get("photons"), "PHOTONS.photons")
    if instrument.get("stats", {}).get("acquisition_id") != ACQUISITION_ID:
        raise ValueError("PHOTONS restore source belongs to a different acquisition epoch")
    if instrument.get("schema") != PHOTONS_INSTRUMENT_SCHEMA:
        raise ValueError("canonical PHOTONS instrument schema mismatch")

    # Measurement-source migration is a hard scientific boundary.  Emulator-era
    # PHOTONS rows are valid historical evidence, but they may never be resurrected
    # as ancestors of the physical autonomous return-driven race population.  The operator must make
    # the one-time STOP/CLEAR + producer reboot cut before this firmware generation.
    # Refuse legacy durable ancestry rather than silently mixing synthetic laps with
    # real optical flights.
    if instrument.get("source") != "PD200T_REAL_RACE":
        raise ValueError(
            "durable PHOTONS source predates the real-race measurement epoch; "
            "STOP/CLEAR the legacy LANTERN domain and reboot the producer before "
            "starting PD200T_REAL_RACE"
        )
    race = _require_dict(instrument.get("race"), "PHOTONS.photons.race")
    if race.get("schema") != PHOTONS_RACE_SCHEMA:
        raise ValueError("durable PHOTONS race schema mismatch")
    _validate_race_relaunch_accounting(race, "PHOTONS.photons.race")
    _validate_race_geometry(race, "PHOTONS.photons.race")
    if (
        race.get("launch_surrogate") != PHOTONS_RACE_LAUNCH_SURROGATE
        or race.get("flight_interpretation") != PHOTONS_RACE_FLIGHT_INTERPRETATION
    ):
        raise ValueError("durable PHOTONS race launch/interpretation contract changed")

    if _require_bool(instrument.get("snapshot_ok"), "PHOTONS.photons.snapshot_ok") is not True:
        raise ValueError("canonical PHOTONS snapshot is not coherent")
    # Top-level instrument.valid is live measurement-readiness testimony, not
    # durable recovery authority.  In particular, the exact N+1 row after a
    # hard restore may truthfully publish valid=false while the fresh projection
    # anchor is still reacquiring.  Preserve/type-check that testimony here, but
    # let the explicit stats, custody, Better-Buckets, chronology, and physical-
    # ancestry courts below decide whether the row is resurrection-capable.
    _require_bool(instrument.get("valid"), "PHOTONS.photons.valid")

    stats = _require_dict(instrument.get("stats"), "PHOTONS.photons.stats")
    science = _require_dict(instrument.get("science"), "PHOTONS.photons.science")
    projection = _require_dict(
        instrument.get("projection"), "PHOTONS.photons.projection"
    )
    if stats.get("schema") != PHOTONS_STATS_SCHEMA:
        raise ValueError("canonical PHOTONS stats schema mismatch")
    if science.get("schema") != PHOTONS_SCIENCE_SCHEMA:
        raise ValueError("canonical PHOTONS science schema mismatch")
    if _require_bool(stats.get("valid"), "PHOTONS.photons.stats.valid") is not True:
        raise ValueError("canonical PHOTONS statistics are invalid")

    recovery = instrument.get("recovery")
    if recovery is not None:
        recovery = _require_dict(recovery, "PHOTONS.photons.recovery")
        if not _require_bool(
            recovery.get("fresh_physical_ancestry"),
            "PHOTONS.photons.recovery.fresh_physical_ancestry",
        ):
            raise ValueError("durable PHOTONS row lacks fresh physical ancestry")
        for field in (
            "raw_lap_ring_restored",
            "partial_lap_restored",
            "pending_seed_restored",
            "predictor_restored",
            "in_flight_train_restored",
        ):
            if _require_bool(
                recovery.get(field), f"PHOTONS.photons.recovery.{field}"
            ):
                raise ValueError(f"durable PHOTONS row illegally restored {field}")

    reset_count = _require_int(
        stats.get("reset_count"), "PHOTONS.photons.stats.reset_count"
    )
    update_count = _require_int(
        stats.get("update_count"), "PHOTONS.photons.stats.update_count", minimum=1
    )
    lap_count = _require_int(
        stats.get("lap_count"), "PHOTONS.photons.stats.lap_count", minimum=1
    )
    total_ns = _require_int(
        stats.get("total_lap_gnss_ns"),
        "PHOTONS.photons.stats.total_lap_gnss_ns",
        minimum=1,
    )
    custody_lap_count = _require_int(
        stats.get("custody_lap_count"),
        "PHOTONS.photons.stats.custody_lap_count",
        minimum=lap_count,
    )
    custody_total_ns = _require_int(
        stats.get("custody_total_lap_gnss_ns"),
        "PHOTONS.photons.stats.custody_total_lap_gnss_ns",
        minimum=total_ns,
    )
    recorded_mean = _require_float(
        stats.get("mean_lap_ns"), "PHOTONS.photons.stats.mean_lap_ns"
    )
    ratio_mean = float(total_ns) / float(lap_count)
    if abs(recorded_mean - ratio_mean) > PHOTONS_RECOVERY_VERIFY_TOLERANCE:
        raise ValueError("canonical PHOTONS mean does not close with N/T")

    stats_lap = _validate_recovery_welford(
        stats.get("lap_time"), "PHOTONS.photons.stats.lap_time"
    )
    accepted = _require_dict(science.get("accepted"), "PHOTONS.science.accepted")
    excluded = _require_dict(science.get("excluded"), "PHOTONS.science.excluded")
    accepted_count = _require_int(
        accepted.get("count"), "PHOTONS.science.accepted.count", minimum=1
    )
    excluded_count = _require_int(
        excluded.get("count"), "PHOTONS.science.excluded.count"
    )
    accepted_raw = _validate_recovery_welford(
        accepted.get("raw_cycles"), "PHOTONS.science.accepted.raw_cycles"
    )
    accepted_projected = _validate_recovery_welford(
        accepted.get("projected_lap_ns"),
        "PHOTONS.science.accepted.projected_lap_ns",
    )
    excluded_raw = _validate_recovery_welford(
        excluded.get("raw_cycles"), "PHOTONS.science.excluded.raw_cycles"
    )
    excluded_projected = _validate_recovery_welford(
        excluded.get("projected_lap_ns"),
        "PHOTONS.science.excluded.projected_lap_ns",
    )
    if not _welford_equivalent(stats_lap, accepted_projected):
        raise ValueError("stats and accepted projected-lap Welfords differ")
    if (
        accepted_count != lap_count
        or accepted_raw["n"] != accepted_count
        or accepted_projected["n"] != accepted_count
        or excluded_raw["n"] != excluded_count
        or excluded_projected["n"] > excluded_count
    ):
        raise ValueError("canonical PHOTONS Welford population accounting fails")

    # N/T is exact integer sufficient state followed by one division.  The Welford
    # mean reaches the same mathematical quantity through millions of incremental
    # floating-point updates.  Their tiny numerical drift is corroborating evidence,
    # not a lawful reason to discard newer durable ancestry.
    welford_grand_ratio = _welford_grand_ratio_diagnostic(
        welford_mean_ns=float(accepted_projected["mean"]),
        ratio_mean_ns=ratio_mean,
    )

    seed_pending = _require_bool(
        science.get("seed_pending"), "PHOTONS.science.seed_pending"
    )
    pending_count = 1 if seed_pending else 0
    candidate_count = _require_int(
        science.get("candidate_count"), "PHOTONS.science.candidate_count"
    )
    if candidate_count != accepted_count + excluded_count + pending_count:
        raise ValueError("canonical PHOTONS candidate accounting fails")

    reasons = _require_dict(
        science.get("exclusion_reasons"), "PHOTONS.science.exclusion_reasons"
    )
    projection_invalid = _require_int(
        reasons.get("projection_invalid"), "PHOTONS.reasons.projection_invalid"
    )
    seed_disagreement = _require_int(
        reasons.get("seed_disagreement"), "PHOTONS.reasons.seed_disagreement"
    )
    raw_cycle_excursion = _require_int(
        reasons.get("raw_cycle_excursion"), "PHOTONS.reasons.raw_cycle_excursion"
    )
    isr_delay = _require_int(
        reasons.get("isr_delay"), "PHOTONS.reasons.isr_delay"
    )
    if (
        projection_invalid
        + seed_disagreement
        + raw_cycle_excursion
        + isr_delay
        != excluded_count
    ):
        raise ValueError("canonical PHOTONS exclusion reasons do not close")

    attempts = _require_int(
        projection.get("attempt_count"), "PHOTONS.projection.attempt_count"
    )
    successes = _require_int(
        projection.get("success_count"), "PHOTONS.projection.success_count"
    )
    rejects = _require_int(
        projection.get("reject_count"), "PHOTONS.projection.reject_count"
    )
    # Apply the same custody identities as live PHOTONS_FRAGMENT admission:
    # raw exclusions never entered projection and cannot be projection successes.
    preprojection_exclusions = seed_disagreement + raw_cycle_excursion + isr_delay
    if (
        candidate_count != attempts + preprojection_exclusions
        or attempts != successes + rejects
        or rejects != projection_invalid
        or successes != accepted_count + excluded_projected["n"] + pending_count
    ):
        raise ValueError("canonical PHOTONS projection accounting fails")

    current_sequence = _require_int(
        stats.get("rolling_ppb_current_sequence"),
        "PHOTONS.stats.rolling_ppb_current_sequence",
        minimum=1,
    )
    endpoint_admitted = _require_bool(
        stats.get("rolling_ppb_endpoint_admitted"),
        "PHOTONS.stats.rolling_ppb_endpoint_admitted",
    )
    if not endpoint_admitted or current_sequence != update_count:
        raise ValueError("canonical PHOTONS row is not a lawful PPB endpoint")

    if stats.get("lap_semantics") == PHOTONS_LAP_SEMANTICS:
        total_bucket = _require_dict(
            _require_dict(stats.get("lap_buckets"), "PHOTONS.stats.lap_buckets").get("total"),
            "PHOTONS.stats.lap_buckets.total",
        )
        total_bucket_n = _require_int(total_bucket.get("sample_count"), "TOTAL.sample_count")
        total_mean = _require_float(total_bucket.get("mean_lap_ns"), "TOTAL.mean_lap_ns")
        if total_bucket_n != lap_count or abs(total_mean - ratio_mean) > PHOTONS_RECOVERY_VERIFY_TOLERANCE:
            raise ValueError("canonical PHOTONS TOTAL mean does not close with N/T")
    elif stats.get("lap_semantics") is not None:
        raise ValueError(f"unsupported durable PHOTONS lap semantics {stats.get('lap_semantics')!r}")
    else:
        standard_lap_ps = _require_int(
            stats.get("standard_lap_ps"), "PHOTONS.photons.stats.standard_lap_ps", minimum=1
        )
        # The operator reference is not physical ancestry. Legacy durable rows may
        # predate femtosecond baseline testimony; their whole-ps mirror remains enough
        # to verify their own historical PPB while recovery restores only raw N/T.
        source_lap_baseline_fs = (
            _require_int(stats.get("lap_baseline_fs"), "PHOTONS.photons.stats.lap_baseline_fs", minimum=1)
            if stats.get("lap_baseline_fs") is not None
            else standard_lap_ps * 1000
        )

        total_bucket = _require_dict(
            _require_dict(stats.get("ppb_buckets"), "PHOTONS.stats.ppb_buckets").get("total"),
            "PHOTONS.stats.ppb_buckets.total",
        )
        total_bucket_n = _require_int(
            total_bucket.get("sample_count"), "PHOTONS.stats.ppb_buckets.total.sample_count"
        )
        total_bucket_ppb = _require_float(
            total_bucket.get("ppb"), "PHOTONS.stats.ppb_buckets.total.ppb"
        )
        source_ppb_semantics = stats.get("ppb_semantics")
        if source_ppb_semantics is None:
            # Pre-normalization durable rows used conventional fractional-lap PPB.
            # Their N/T and endpoint rings remain valid physical custody, so prove
            # the historical derived value under its own semantics and then restore
            # only the baseline-independent sufficient state.
            expected_total_ppb = (
                ((ratio_mean * 1_000_000.0) / float(source_lap_baseline_fs)) - 1.0
            ) * 1.0e9
        elif source_ppb_semantics == PHOTONS_LEGACY_PPB_SEMANTICS:
            expected_total_ppb = ratio_mean - (float(source_lap_baseline_fs) / 1_000_000.0)
        else:
            raise ValueError(
                f"unsupported durable PHOTONS PPB semantics {source_ppb_semantics!r}"
            )
        if total_bucket_n != lap_count or abs(total_bucket_ppb - expected_total_ppb) > PHOTONS_RECOVERY_VERIFY_TOLERANCE:
            raise ValueError("canonical PHOTONS TOTAL PPB does not close")

    campaign_restore: Optional[Dict[str, Any]] = None
    campaign = state.get("campaign")
    durable_campaign = str(row.get("campaign") or "")
    canonical_campaign = (
        str(campaign.get("campaign") or "") if isinstance(campaign, dict) else ""
    )
    if durable_campaign != canonical_campaign:
        raise ValueError("campaign_detail label does not match canonical campaign")
    if require_active_campaign:
        if active_master is None:
            raise ValueError("active campaign recovery requested without campaign master")
        campaign = _require_dict(campaign, "PHOTONS.campaign")
        if str(campaign.get("campaign") or "") != active_master["campaign"]:
            raise ValueError("canonical PHOTONS campaign does not match active master")
        campaign_id = _require_int(
            campaign.get("campaign_id"), "PHOTONS.campaign.campaign_id", minimum=1
        )
        if campaign_id != int(active_master["campaign_id"]):
            raise ValueError("canonical PHOTONS campaign ID does not match active master")
        if _require_bool(campaign.get("final"), "PHOTONS.campaign.final"):
            raise ValueError("active LANTERN recovery source is already final")
        start_after = _require_int(
            campaign.get("start_after_sequence"),
            "PHOTONS.campaign.start_after_sequence",
            minimum=1,
        )
        public_count = _require_int(
            campaign.get("public_count"), "PHOTONS.campaign.public_count", minimum=1
        )
        if start_after >= sequence:
            raise ValueError("active LANTERN start boundary is not before source row")
        campaign_stats = _require_dict(
            campaign.get("stats"), "PHOTONS.campaign.stats"
        )
        campaign_laps = _require_int(
            campaign_stats.get("lap_count"), "PHOTONS.campaign.stats.lap_count", minimum=1
        )
        campaign_total = _require_int(
            campaign_stats.get("total_lap_gnss_ns"),
            "PHOTONS.campaign.stats.total_lap_gnss_ns",
            minimum=1,
        )
        sample_count = _require_int(
            campaign_stats.get("sample_count"),
            "PHOTONS.campaign.stats.sample_count",
            minimum=1,
        )
        if sample_count != campaign_laps or campaign_laps > custody_lap_count or campaign_total > custody_total_ns:
            raise ValueError("active LANTERN campaign population is invalid")
        campaign_restore = {
            "campaign": active_master["campaign"],
            "campaign_id": int(active_master["campaign_id"]),
            "start_after_sequence": start_after,
            "public_count": public_count,
            "lap_count": campaign_laps,
            "total_lap_gnss_ns": campaign_total,
            "origin_lap_count": custody_lap_count - campaign_laps,
            "origin_total_lap_gnss_ns": custody_total_ns - campaign_total,
        }

    restore_args: Dict[str, Any] = {
        "restore_schema_version": PHOTONS_RECOVERY_SCHEMA_VERSION,
        "source_sequence": sequence,
        "source_publish_count": publish_count,
        "source_reset_count": reset_count,
        "source_update_count": update_count,
        "stats_lap_count": lap_count,
        "stats_total_lap_gnss_ns": total_ns,
        "custody_lap_count": custody_lap_count,
        "custody_total_lap_gnss_ns": custody_total_ns,
        "accepted_count": accepted_count,
        "excluded_count": excluded_count,
        "projection_invalid": projection_invalid,
        "seed_disagreement": seed_disagreement,
        "raw_cycle_excursion": raw_cycle_excursion,
        "isr_delay": isr_delay,
        "dropped_pending_seed_count": pending_count,
        "campaign_active": campaign_restore is not None,
    }
    restore_args.update(_recovery_welford_args("accepted_projected", accepted_projected))
    restore_args.update(_recovery_welford_args("accepted_raw", accepted_raw))
    restore_args.update(_recovery_welford_args("excluded_raw", excluded_raw))
    restore_args.update(_recovery_welford_args("excluded_projected", excluded_projected))
    if campaign_restore is not None:
        restore_args.update(
            {
                "campaign": campaign_restore["campaign"],
                "campaign_origin_lap_count": campaign_restore["origin_lap_count"],
                "campaign_origin_total_lap_gnss_ns": campaign_restore[
                    "origin_total_lap_gnss_ns"
                ],
                "campaign_start_after_sequence": campaign_restore[
                    "start_after_sequence"
                ],
                "campaign_public_count": campaign_restore["public_count"],
                "campaign_lap_count": campaign_restore["lap_count"],
                "campaign_total_lap_gnss_ns": campaign_restore[
                    "total_lap_gnss_ns"
                ],
            }
        )

    return {
        "canonical": state,
        "db_detail_id": int(row["id"]),
        "db_ts": str(row.get("ts") or ""),
        "sequence": sequence,
        "publish_count": publish_count,
        "reset_count": reset_count,
        "update_count": update_count,
        "lap_count": lap_count,
        "total_lap_gnss_ns": total_ns,
        "custody_lap_count": custody_lap_count,
        "custody_total_lap_gnss_ns": custody_total_ns,
        "welford_grand_ratio_diagnostic": welford_grand_ratio,
        "restore_args": restore_args,
        "campaign_restore": campaign_restore,
        "pending_seed_dropped": pending_count,
    }


@dataclass(frozen=True)
class _PhotonsRecoverySnapshot:
    """One explicit PHOTONS resurrection image at a durable one-second boundary.

    This object deliberately binds the canonical PHOTONS_V1 observation to the
    exact config.PHOTONS_RECOVERY singleton that owns its bounded Better-Buckets
    continuation state. ``prepared_restore`` is the existing validated projection
    consumed by the current executor; keeping it inside this object makes the
    canonical row + sidecar the one named recovery authority without changing the
    durable representation or recovery behavior in this step.
    """

    schema: str
    source_detail_id: int
    source_sequence: int
    source_campaign: Optional[str]
    canonical: Dict[str, Any]
    ppb_restore_checkpoint: Dict[str, Any]
    campaign: Optional[Dict[str, Any]]
    prepared_restore: Dict[str, Any]

    def restore_source(self) -> Dict[str, Any]:
        source = copy.deepcopy(self.prepared_restore)
        source["ppb_restore_checkpoint"] = copy.deepcopy(
            self.ppb_restore_checkpoint
        )
        return source


def _photons_recovery_snapshot_from_row(
    row: Dict[str, Any],
    *,
    active_master: Optional[Dict[str, Any]],
    require_active_campaign: bool,
) -> _PhotonsRecoverySnapshot:
    """Bind one canonical PHOTONS row to its exact singleton recovery sidecar."""
    source = prepare_source(
        row, active_master, restore_schema_version=PHOTONS_RECOVERY_SCHEMA_VERSION,
    )
    checkpoint = _recovery_checkpoint_for_selected_row(row, source)
    if not _checkpoint_matches_photons_source(checkpoint, source):
        raise RuntimeError(
            f"config.{PHOTONS_RECOVERY_CONFIG_KEY} does not own selected "
            f"detail_id={int(source['db_detail_id'])}"
        )

    canonical = _require_dict(source.get("canonical"), "PHOTONS recovery canonical")
    campaign_raw = canonical.get("campaign")
    if campaign_raw is not None and not isinstance(campaign_raw, dict):
        raise RuntimeError(
            f"PHOTONS recovery source detail_id={int(source['db_detail_id'])} "
            "has malformed campaign decoration"
        )
    source_campaign_raw = row.get("campaign")
    source_campaign = (
        str(source_campaign_raw) if source_campaign_raw is not None else None
    )

    return _PhotonsRecoverySnapshot(
        schema=PHOTONS_RECOVERY_SNAPSHOT_SCHEMA,
        source_detail_id=int(source["db_detail_id"]),
        source_sequence=int(source["sequence"]),
        source_campaign=source_campaign,
        canonical=copy.deepcopy(canonical),
        ppb_restore_checkpoint=checkpoint,
        campaign=copy.deepcopy(campaign_raw) if isinstance(campaign_raw, dict) else None,
        prepared_restore=copy.deepcopy(source),
    )


def _project_photons_recovery_snapshot(
    snapshot: _PhotonsRecoverySnapshot,
    now: datetime,
) -> Dict[str, Any]:
    """Purely translate one durable PHOTONS snapshot to desired state at ``now``.

    PHOTONS has no lawful elapsed-time synthesis for unobserved optical laps.
    Therefore the producer restoration image is intentionally identity-translated:
    aggregate statistics, custody counters, Welfords, LANTERN coordinates, and the
    literal Better-Buckets sidecar remain exactly as captured.  ``now`` names the
    requested convergence instant but does not manufacture physical ancestry.
    """
    if not isinstance(snapshot, _PhotonsRecoverySnapshot):
        raise TypeError("PHOTONS recovery projection requires _PhotonsRecoverySnapshot")
    if not isinstance(now, datetime) or now.tzinfo is None:
        raise ValueError("PHOTONS recovery projection requires timezone-aware now")

    now_utc = now.astimezone(timezone.utc)
    source = snapshot.restore_source()
    restore_args = source.get("restore_args")
    if not isinstance(restore_args, dict):
        raise ValueError("PHOTONS recovery snapshot lacks producer restore_args")

    return {
        "schema": PHOTONS_RECOVERY_DESIRED_STATE_SCHEMA,
        "source_snapshot_schema": snapshot.schema,
        "source_detail_id": int(snapshot.source_detail_id),
        "source_sequence": int(snapshot.source_sequence),
        "source_campaign": snapshot.source_campaign,
        "projected_at_utc": now_utc.isoformat().replace("+00:00", "Z"),
        "time_translation": "IDENTITY_NO_UNOBSERVED_OPTICAL_ANCESTRY",
        "restore_source": source,
        "producer_restore_args": copy.deepcopy(restore_args),
        "campaign": copy.deepcopy(snapshot.campaign),
        # restore_source() already detached the complete checkpoint from the
        # read-only snapshot. Both projected views describe that same copy.
        "ppb_restore_checkpoint": source["ppb_restore_checkpoint"],
    }


def _load_newest_empty_photons_heartbeat_state(
    *,
    active_master: Optional[Dict[str, Any]],
    require_active_campaign: bool,
) -> Optional[Dict[str, Any]]:
    """Recognize only a durable zero-race/zero-science heartbeat epoch.

    This is not a resurrection source and never authorizes fallback to older
    scientific history. It exists solely to distinguish a truthful empty heartbeat
    from corrupted newest ancestry. Any race attempt, candidate, accepted/excluded
    observation, custody, active campaign, restored lineage, or malformed field
    makes the row ineligible for this classification.
    """
    if active_master is not None or require_active_campaign:
        return None

    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT id, ts, campaign, viable, payload, sequence, pps_count
            FROM campaign_detail
            WHERE campaign_type = %s
              AND payload #>> '{photons,source}' = %s
            ORDER BY id DESC
            LIMIT 1
            """,
            (CAMPAIGN_TYPE_LANTERN, "PD200T_REAL_RACE"),
        )
        row = cur.fetchone()
    if row is None:
        return None

    try:
        if not bool(row.get("viable")) or row.get("campaign") not in (None, ""):
            return None
        state = row.get("payload")
        if isinstance(state, str):
            state = json.loads(state)
        state = _require_dict(state, "empty-heartbeat campaign_detail.payload")
        if state.get("schema") != PHOTONS_SCHEMA:
            return None

        sequence = _require_int(
            state.get("sequence"), "empty-heartbeat PHOTONS.sequence", minimum=1
        )
        instrument = _require_dict(
            state.get("photons"), "empty-heartbeat PHOTONS.photons"
        )
        if (
            instrument.get("schema") != PHOTONS_INSTRUMENT_SCHEMA
            or instrument.get("source") != "PD200T_REAL_RACE"
            or _require_bool(
                instrument.get("snapshot_ok"),
                "empty-heartbeat PHOTONS.photons.snapshot_ok",
            ) is not True
            or _require_bool(
                instrument.get("valid"),
                "empty-heartbeat PHOTONS.photons.valid",
            ) is not False
        ):
            return None
        if state.get("campaign") is not None:
            return None

        race = _require_dict(
            instrument.get("race"), "empty-heartbeat PHOTONS.photons.race"
        )
        if race.get("schema") != PHOTONS_RACE_SCHEMA:
            return None
        if "accounting" in race or any(
            key.startswith("holdoff_") or key.startswith("pending_relaunch_") for key in race
        ):
            _validate_race_relaunch_accounting(race, "empty-heartbeat PHOTONS.photons.race")
        _validate_race_geometry(race, "empty-heartbeat PHOTONS.photons.race")
        if (
            race.get("launch_surrogate") not in {
                PHOTONS_RACE_LAUNCH_SURROGATE,
                PHOTONS_EMPTY_HEARTBEAT_LEGACY_LAUNCH_SURROGATE,
            }
            or race.get("flight_interpretation") != PHOTONS_RACE_FLIGHT_INTERPRETATION
        ):
            return None

        for field in (
            "cadence_tick_count_total",
            "attempt_count_total",
            "completed_count_total",
            "missed_count_total",
            "skipped_not_quiet_total",
            "skipped_projection_total",
            "invalid_endpoint_total",
            "enqueue_failure_total",
        ):
            if _require_int(
                race.get(field), f"empty-heartbeat PHOTONS.photons.race.{field}"
            ) != 0:
                return None
        if _require_int(
            race.get("skipped_backpressure_total", 0),
            "empty-heartbeat PHOTONS.photons.race.skipped_backpressure_total",
        ) != 0:
            return None

        stats = _require_dict(
            instrument.get("stats"), "empty-heartbeat PHOTONS.photons.stats"
        )
        science = _require_dict(
            instrument.get("science"), "empty-heartbeat PHOTONS.photons.science"
        )
        projection = _require_dict(
            instrument.get("projection"), "empty-heartbeat PHOTONS.photons.projection"
        )
        recovery = _require_dict(
            instrument.get("recovery"), "empty-heartbeat PHOTONS.photons.recovery"
        )
        if (
            stats.get("schema") != PHOTONS_STATS_SCHEMA
            or science.get("schema") != PHOTONS_SCIENCE_SCHEMA
            or _require_bool(
                stats.get("valid"), "empty-heartbeat PHOTONS.photons.stats.valid"
            ) is not False
            or _require_bool(
                recovery.get("restored"),
                "empty-heartbeat PHOTONS.photons.recovery.restored",
            ) is not False
            or _require_bool(
                recovery.get("fresh_physical_ancestry"),
                "empty-heartbeat PHOTONS.photons.recovery.fresh_physical_ancestry",
            ) is not True
        ):
            return None

        zero_stats = (
            _require_int(
                stats.get("lap_count"),
                "empty-heartbeat PHOTONS.photons.stats.lap_count",
            ),
            _require_int(
                stats.get("total_lap_gnss_ns"),
                "empty-heartbeat PHOTONS.photons.stats.total_lap_gnss_ns",
            ),
            _require_int(
                stats.get("custody_lap_count"),
                "empty-heartbeat PHOTONS.photons.stats.custody_lap_count",
            ),
            _require_int(
                stats.get("custody_total_lap_gnss_ns"),
                "empty-heartbeat PHOTONS.photons.stats.custody_total_lap_gnss_ns",
            ),
        )
        if any(zero_stats):
            return None

        lap_welford = _validate_recovery_welford(
            stats.get("lap_time"), "empty-heartbeat PHOTONS.photons.stats.lap_time"
        )
        accepted = _require_dict(
            science.get("accepted"), "empty-heartbeat PHOTONS.photons.science.accepted"
        )
        excluded = _require_dict(
            science.get("excluded"), "empty-heartbeat PHOTONS.photons.science.excluded"
        )
        if (
            _require_int(
                science.get("candidate_count"),
                "empty-heartbeat PHOTONS.photons.science.candidate_count",
            ) != 0
            or _require_bool(
                science.get("seed_pending"),
                "empty-heartbeat PHOTONS.photons.science.seed_pending",
            )
            or _require_int(
                accepted.get("count"),
                "empty-heartbeat PHOTONS.photons.science.accepted.count",
            ) != 0
            or _require_int(
                excluded.get("count"),
                "empty-heartbeat PHOTONS.photons.science.excluded.count",
            ) != 0
            or _require_int(
                projection.get("attempt_count"),
                "empty-heartbeat PHOTONS.photons.projection.attempt_count",
            ) != 0
            or int(lap_welford["n"]) != 0
        ):
            return None
        for population_name, population in (
            ("accepted", accepted),
            ("excluded", excluded),
        ):
            for welford_name in ("raw_cycles", "projected_lap_ns"):
                w = _validate_recovery_welford(
                    population.get(welford_name),
                    f"empty-heartbeat PHOTONS.photons.science.{population_name}.{welford_name}",
                )
                if int(w["n"]) != 0:
                    return None

        reset_count = _require_int(
            stats.get("reset_count"),
            "empty-heartbeat PHOTONS.photons.stats.reset_count",
        )
        update_count = _require_int(
            stats.get("update_count"),
            "empty-heartbeat PHOTONS.photons.stats.update_count",
            minimum=1,
        )
    except Exception:
        return None

    return {
        "schema": "PHOTONS_EMPTY_HEARTBEAT_EPOCH_V1",
        "detail_id": int(row["id"]),
        "sequence": int(sequence),
        "reset_count": int(reset_count),
        "update_count": int(update_count),
        "from_source": "PD200T_REAL_RACE_EMPTY_HEARTBEAT",
        "to_source": "PD200T_REAL_RACE",
        "producer_action": "COLD_START_EMPTY_HEARTBEAT_EPOCH",
        "historical_detail_rows_preserved": 0,
    }


def _load_newest_recovery_or_empty_heartbeat(
    *,
    active_master: Optional[Dict[str, Any]],
    require_active_campaign: bool,
    saved_state: Optional[Dict[str, Any]] = None,
) -> Tuple[
    Optional[_PhotonsRecoverySnapshot],
    List[Dict[str, Any]],
    int,
    Optional[Dict[str, Any]],
]:
    """Zero races do not make existing temperature/chronology state disposable."""
    snapshot, skipped, rows_scanned = _load_newest_recoverable_photons_state(
        active_master=active_master, require_active_campaign=require_active_campaign,
        saved_state=saved_state,
    )
    return snapshot, skipped, rows_scanned, None


def _load_newest_recoverable_photons_state(
    *,
    active_master: Optional[Dict[str, Any]],
    require_active_campaign: bool,
    saved_state: Optional[Dict[str, Any]] = None,
) -> Tuple[Optional[_PhotonsRecoverySnapshot], List[Dict[str, Any]], int]:
    """Read the complete current state, without a campaign/history predicate."""
    # Pass the same committed image from classification to projection.
    # Empty and legacy installations still need load_source's locked lookup.
    row = (source_row(saved_state) if saved_state is not None and "canonical" in saved_state
           else _checkpoint_store.load_source())
    if row is None:
        return None, [], 0

    try:
        snapshot = _photons_recovery_snapshot_from_row(
            row,
            active_master=active_master,
            require_active_campaign=require_active_campaign,
        )
    except Exception as exc:
        rejection = {"id": int(row["id"]), "reason": str(exc)}
        raise RuntimeError(
            "newest durable PHOTONS row failed recovery authority; refusing "
            "silent fallback to older scientific history: "
            f"{rejection!r}"
        ) from exc

    diagnostic = snapshot.prepared_restore.get("welford_grand_ratio_diagnostic")
    if isinstance(diagnostic, dict):
        log = logging.warning if diagnostic.get("notable") else logging.info
        log(
            "%s [photons/recovery] selected newest durable source id=%d update=%d "
            "Welford/grand-ratio drift=%.9f ns limit=%.6f ns; "
            "diagnostic only, authority unchanged",
            "⚠️" if diagnostic.get("notable") else "🧮",
            int(snapshot.source_detail_id),
            int(snapshot.prepared_restore["update_count"]),
            float(diagnostic.get("delta_ns") or 0.0),
            float(diagnostic.get("diagnostic_limit_ns") or 0.0),
        )
    return snapshot, [], 1


# ---------------------------------------------------------------------
# Phase 5 startup orchestration + durable proof custody
# ---------------------------------------------------------------------

def _count_current_lantern_details() -> int:
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            "SELECT COUNT(*) AS count FROM campaign_detail WHERE campaign_type = %s",
            (CAMPAIGN_TYPE_LANTERN,),
        )
        row = cur.fetchone()
    return int(row["count"] if row else 0)


def _current_real_race_has_details() -> bool:
    """Return whether any durable row belongs to the current physical source epoch."""
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT id
            FROM campaign_detail
            WHERE campaign_type = %s
              AND payload #>> '{photons,source}' = %s
            ORDER BY id DESC
            LIMIT 1
            """,
            (CAMPAIGN_TYPE_LANTERN, "PD200T_REAL_RACE"),
        )
        row = cur.fetchone()
    if row is None:
        return False
    if not isinstance(row, dict) or row.get("id") is None:
        raise RuntimeError("PHOTONS real-race existence court returned malformed testimony")
    return True


def _retire_legacy_recovery_for_real_race_epoch(
    *, legacy_detail_count: int
) -> Dict[str, Any]:
    """Cut incompatible continuation custody while preserving historical rows."""
    if legacy_detail_count <= 0:
        raise RuntimeError("real-race source migration requires legacy durable history")

    with open_db() as conn:
        cur = conn.cursor()
        cur.execute(
            "DELETE FROM config WHERE config_key = %s",
            (PHOTONS_RECOVERY_CONFIG_KEY,),
        )
        deleted = int(cur.rowcount or 0)
        cur.execute("DELETE FROM config WHERE config_key = %s", (checkpoint_io.BASE,))
        if deleted > 1:
            raise RuntimeError(
                f"config.{PHOTONS_RECOVERY_CONFIG_KEY} is not a singleton: rows={deleted}"
            )

    migration = {
        "schema": "PHOTONS_SOURCE_EPOCH_MIGRATION_V1",
        "from_source": "LEGACY_EMULATOR_OR_PRE_RACE",
        "to_source": "PD200T_REAL_RACE",
        "historical_detail_rows_preserved": int(legacy_detail_count),
        "legacy_recovery_config_deleted": bool(deleted),
        "producer_action": "COLD_START_NEW_MEASUREMENT_EPOCH",
    }
    logging.warning(
        "🔬 [photons/recovery] source epoch migration: preserving %d historical "
        "LANTERN detail row(s), retiring legacy config.%s=%s, and cold-starting "
        "PD200T_REAL_RACE; no synthetic statistics will enter the new population",
        int(legacy_detail_count),
        PHOTONS_RECOVERY_CONFIG_KEY,
        bool(deleted),
    )
    return migration


def _send_teensy_recovery_command(
    command: str,
    *,
    args: Optional[Dict[str, Any]] = None,
    accepted_statuses: set[str],
) -> Dict[str, Any]:
    if command in {"RECOVERY_COMMIT", "RECOVERY_COLD_START"}:
        args = dict(args or {}, acquisition_id=ACQUISITION_ID)
    if args is None:
        response = send_command(
            machine="TEENSY",
            subsystem=SUBSYSTEM,
            command=command,
        )
    else:
        response = send_command(
            machine="TEENSY",
            subsystem=SUBSYSTEM,
            command=command,
            args=args,
        )
    payload = response.get("payload") if isinstance(response, dict) else None
    status = str(payload.get("status") or "") if isinstance(payload, dict) else ""
    if (
        not isinstance(response, dict)
        or not response.get("success")
        or not isinstance(payload, dict)
        or status not in accepted_statuses
    ):
        raise RuntimeError(
            f"Teensy PHOTONS.{command} rejected: status={status!r} response={response!r}"
        )
    return copy.deepcopy(payload)


def _fetch_teensy_recovery_report() -> Dict[str, Any]:
    response = send_command(
        machine="TEENSY",
        subsystem=SUBSYSTEM,
        command="REPORT_RECOVERY",
        retries=1,
        retry_delay_s=0.0,
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    if not isinstance(response, dict) or not response.get("success") or not isinstance(payload, dict):
        raise RuntimeError(f"Teensy PHOTONS.REPORT_RECOVERY unavailable: {response!r}")
    if payload.get("acquisition_id") != ACQUISITION_ID:
        raise _AcquisitionRestartRequired("PHOTONS requires the matching Teensy PHOTONS firmware")
    if payload.get("schema") != "PHOTONS_RECOVERY_REPORT_V1":
        raise RuntimeError(
            f"unsupported Teensy PHOTONS recovery schema {payload.get('schema')!r}"
        )
    if _require_int(
        payload.get("restore_schema_version"),
        "PHOTONS.REPORT_RECOVERY.restore_schema_version",
    ) != PHOTONS_RECOVERY_SCHEMA_VERSION:
        raise RuntimeError("Teensy PHOTONS recovery schema version mismatch")
    _require_bool(
        payload.get("enabled"),
        "PHOTONS.REPORT_RECOVERY.enabled",
    )
    publication_started = _require_bool(
        payload.get("publication_started"),
        "PHOTONS.REPORT_RECOVERY.publication_started",
    )
    if payload.get("lap_semantics") != PHOTONS_LAP_SEMANTICS:
        raise RuntimeError("Teensy PHOTONS recovery requires MEAN_LAP_NS_V1 firmware")
    for field in (
        "staging_active",
        "restored",
        "proof_pending",
        "proof_committed",
        "proof_advanced_published",
        "fresh_physical_ancestry",
        "raw_lap_ring_restored",
        "partial_lap_restored",
        "pending_seed_restored",
        "predictor_restored",
        "in_flight_train_restored",
    ):
        _require_bool(payload.get(field), f"PHOTONS.REPORT_RECOVERY.{field}")
    for field in (
        "raw_lap_ring_restored",
        "partial_lap_restored",
        "pending_seed_restored",
        "predictor_restored",
        "in_flight_train_restored",
    ):
        if payload[field]:
            raise RuntimeError(f"Teensy recovery illegally restored {field}")
    for field in (
        "generation",
        "source_sequence",
        "source_publish_count",
        "source_reset_count",
        "source_update_count",
        "proof_sequence",
        "proof_update_count",
        "fragment_sequence",
        "publish_count",
        "stats_reset_count",
        "stats_update_count",
        "campaign_public_count",
    ):
        _require_int(payload.get(field), f"PHOTONS.REPORT_RECOVERY.{field}")
    for field in (
        "source_lap_count",
        "source_total_lap_gnss_ns",
        "source_custody_lap_count",
        "source_custody_total_lap_gnss_ns",
        "stats_lap_count",
        "stats_total_lap_gnss_ns",
        "custody_lap_count",
        "custody_total_lap_gnss_ns",
    ):
        _require_int(payload.get(field), f"PHOTONS.REPORT_RECOVERY.{field}")
    if publication_started and not payload["fresh_physical_ancestry"]:
        raise RuntimeError("live PHOTONS recovery report lacks fresh physical ancestry")
    return copy.deepcopy(payload)


def _fetch_teensy_bringup_report() -> Optional[Dict[str, Any]]:
    """Return explicit PHOTONS bring-up testimony, or None for a live broad report."""
    response = send_command(
        machine="TEENSY",
        subsystem=SUBSYSTEM,
        command="REPORT",
        retries=1,
        retry_delay_s=0.0,
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    if not isinstance(response, dict) or not response.get("success") or not isinstance(payload, dict):
        raise RuntimeError(f"Teensy PHOTONS.REPORT unavailable: {response!r}")
    if payload.get("schema") == "PHOTONS_REPORT_V3":
        return None
    if payload.get("schema") != PHOTONS_BRINGUP_SCHEMA:
        raise RuntimeError(
            f"unsupported Teensy PHOTONS bring-up schema {payload.get('schema')!r}; "
            f"expected {PHOTONS_BRINGUP_SCHEMA}"
        )

    if _require_bool(payload.get("initialized"), "PHOTONS.REPORT.initialized") is not True:
        raise RuntimeError("PHOTONS bring-up report says firmware is not initialized")
    if _require_bool(
        payload.get("interrupt_subscribed"),
        "PHOTONS.REPORT.interrupt_subscribed",
    ) is not True:
        raise RuntimeError("PHOTONS bring-up report lacks detector subscription")
    _require_bool(payload.get("interrupt_active"), "PHOTONS.REPORT.interrupt_active")
    if _require_bool(
        payload.get("publication_started"),
        "PHOTONS.REPORT.publication_started",
    ) is not False:
        raise RuntimeError("PHOTONS bring-up report unexpectedly has publication active")
    if _require_bool(
        payload.get("race_engine_active"),
        "PHOTONS.REPORT.race_engine_active",
    ) is not False:
        raise RuntimeError("PHOTONS bring-up report unexpectedly has race engine active")
    # V4 describes the non-inverting TC4427 -> DRV200 modulation path. Firmware
    # owns only modulation; external DRV200 bias is deliberately outside this court.
    # Therefore startup safety is proved by active-HIGH semantics plus an idle LOW,
    # not by the retired EV5491 coarse-source / active-low gate contract.
    if _require_bool(
        payload.get("laser_mod_active_high"),
        "PHOTONS.REPORT.laser_mod_active_high",
    ) is not True:
        raise RuntimeError("PHOTONS bring-up report says DRV200 modulation is not active-HIGH")
    if _require_int(
        payload.get("laser_mod_level"),
        "PHOTONS.REPORT.laser_mod_level",
    ) != 0:
        raise RuntimeError("PHOTONS bring-up report says DRV200 modulation is not idle LOW")
    if _require_bool(
        payload.get("laser_mod_active"),
        "PHOTONS.REPORT.laser_mod_active",
    ) is not False:
        raise RuntimeError("PHOTONS bring-up report says DRV200 modulation is active")
    _require_bool(payload.get("laser_emitting"), "PHOTONS.REPORT.laser_emitting")
    _require_u32(payload.get("interrupt_irq_count"), "PHOTONS.REPORT.interrupt_irq_count")
    _require_u32(
        payload.get("interrupt_callback_count"),
        "PHOTONS.REPORT.interrupt_callback_count",
    )
    _require_u32(
        payload.get("interrupt_inactive_edge_count"),
        "PHOTONS.REPORT.interrupt_inactive_edge_count",
    )
    return copy.deepcopy(payload)


def _fetch_teensy_photons_report() -> Dict[str, Any]:
    response = send_command(
        machine="TEENSY",
        subsystem=SUBSYSTEM,
        command="REPORT",
        retries=1,
        retry_delay_s=0.0,
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    if not isinstance(response, dict) or not response.get("success") or not isinstance(payload, dict):
        raise RuntimeError(f"Teensy PHOTONS.REPORT unavailable: {response!r}")
    if payload.get("schema") != "PHOTONS_REPORT_V3":
        raise RuntimeError(
            f"unsupported Teensy PHOTONS broad-report schema {payload.get('schema')!r}; "
            "PD200T_REAL_RACE firmware is required"
        )
    _validate_race_geometry({
        "accounting": payload.get("race_accounting"),
        "cadence_hz": payload.get("race_cadence_hz"),
        "cadence_ns": payload.get("race_cadence_ns", PHOTONS_RACE_CADENCE_NS),
        "pulse_ns": payload.get("race_pulse_ns"),
    }, "PHOTONS.REPORT")
    if payload.get("race_launch_surrogate") != PHOTONS_RACE_LAUNCH_SURROGATE:
        raise RuntimeError("Teensy PHOTONS launch surrogate does not match Pi contract")
    _require_bool(payload.get("race_engine_active"), "PHOTONS.REPORT.race_engine_active")
    if payload.get("lap_semantics") != PHOTONS_LAP_SEMANTICS:
        raise RuntimeError("Teensy PHOTONS report requires MEAN_LAP_NS_V1 firmware")
    return copy.deepcopy(payload)


def _ppb_export_endpoint_from_payload(
    payload: Dict[str, Any], prefix: str
) -> Dict[str, Any]:
    endpoint = {
        "sequence": _require_int(
            payload.get(f"{prefix}_sequence"),
            f"PHOTONS.PPB_EXPORT.{prefix}_sequence",
        ),
        "lap_count": _require_int(
            payload.get(f"{prefix}_lap_count"),
            f"PHOTONS.PPB_EXPORT.{prefix}_lap_count",
        ),
        "total_lap_gnss_ns": _require_int(
            payload.get(f"{prefix}_total_lap_gnss_ns"),
            f"PHOTONS.PPB_EXPORT.{prefix}_total_lap_gnss_ns",
        ),
    }
    if (endpoint["lap_count"] == 0) != (endpoint["total_lap_gnss_ns"] == 0):
        raise RuntimeError(
            f"PHOTONS Better-Buckets export {prefix} has inconsistent zero N/T"
        )
    return endpoint


def _fetch_teensy_ppb_export_meta() -> Dict[str, Any]:
    response = send_command(
        machine="TEENSY",
        subsystem=SUBSYSTEM,
        command="PPB_EXPORT_META",
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    payload = payload if isinstance(payload, dict) else {}
    if (
        not isinstance(response, dict)
        or not response.get("success")
        or payload.get("status") != "ppb_export_ready"
        or payload.get("schema") != "PHOTONS_PPB_FULL_RING_EXPORT_V1"
        or payload.get("read_only") is not True
    ):
        raise RuntimeError(f"Teensy PHOTONS Better-Buckets export META failed: {response!r}")

    meta: Dict[str, Any] = dict(payload)
    for key in (
        "reset_count",
        "update_count",
        "current_sequence",
        "second_count",
        "minute_count",
        "second_oldest_sequence",
        "second_newest_sequence",
        "minute_oldest_sequence",
        "minute_newest_sequence",
        "last_minute_key",
        "chunk_max_endpoints",
    ):
        meta[key] = _require_int(
            payload.get(key), f"PHOTONS.PPB_EXPORT_META.{key}"
        )

    if payload.get("lap_semantics") != PHOTONS_LAP_SEMANTICS:
        raise RuntimeError("Teensy PHOTONS endpoint export requires MEAN_LAP_NS_V1 firmware")
    if meta["update_count"] <= 0 or meta["current_sequence"] != meta["update_count"]:
        raise RuntimeError("PHOTONS Better-Buckets export current chronology is invalid")
    if not (0 < meta["second_count"] <= PHOTONS_RECOVERY_SECOND_CAPACITY):
        raise RuntimeError("PHOTONS Better-Buckets export second_count is invalid")
    if not (0 < meta["minute_count"] <= PHOTONS_RECOVERY_MINUTE_CAPACITY):
        raise RuntimeError("PHOTONS Better-Buckets export minute_count is invalid")
    if meta["second_newest_sequence"] < meta["second_oldest_sequence"]:
        raise RuntimeError("PHOTONS SECOND export bounds are invalid")
    if meta["minute_newest_sequence"] < meta["minute_oldest_sequence"]:
        raise RuntimeError("PHOTONS MINUTE export bounds are invalid")
    if meta["second_newest_sequence"] != meta["current_sequence"]:
        raise RuntimeError("PHOTONS SECOND export tail is not the current endpoint")
    if _ppb_minute_key(meta["minute_newest_sequence"]) != meta["last_minute_key"]:
        raise RuntimeError("PHOTONS MINUTE export tail does not close its minute key")

    meta["origin_valid"] = _require_bool(
        payload.get("origin_valid"), "PHOTONS.PPB_EXPORT_META.origin_valid"
    )
    if not meta["origin_valid"]:
        raise RuntimeError("PHOTONS Better-Buckets export lacks the statistical origin")
    meta["current"] = _ppb_export_endpoint_from_payload(payload, "current")
    meta["origin"] = _ppb_export_endpoint_from_payload(payload, "origin")
    if int(meta["current"]["sequence"]) != meta["current_sequence"]:
        raise RuntimeError("PHOTONS Better-Buckets export current identity mismatch")
    if meta["origin"] != _ppb_zero_endpoint():
        raise RuntimeError("PHOTONS Better-Buckets export origin is not exact zero")
    meta["chunk_max_endpoints"] = max(
        1,
        min(PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS, int(meta["chunk_max_endpoints"])),
    )
    return meta


def _fetch_teensy_ppb_export_page(
    *,
    history: str,
    reset_count: int,
    before_sequence: int,
    count: int,
) -> List[Dict[str, Any]]:
    response = send_command(
        machine="TEENSY",
        subsystem=SUBSYSTEM,
        command="PPB_EXPORT_CHUNK",
        args={
            "history": history,
            "reset_count": int(reset_count),
            "before_sequence": int(before_sequence),
            "count": int(count),
        },
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    payload = payload if isinstance(payload, dict) else {}
    if (
        not isinstance(response, dict)
        or not response.get("success")
        or payload.get("status") != "ppb_export_chunk"
        or payload.get("schema") != "PHOTONS_PPB_FULL_RING_EXPORT_V1"
        or str(payload.get("history") or "") != history
    ):
        raise RuntimeError(
            f"Teensy PHOTONS Better-Buckets export {history} chunk failed: {response!r}"
        )
    if _require_int(
        payload.get("reset_count"), "PHOTONS.PPB_EXPORT_CHUNK.reset_count"
    ) != int(reset_count):
        raise RuntimeError("PHOTONS Better-Buckets export chunk reset identity changed")
    if _require_int(
        payload.get("before_sequence"),
        "PHOTONS.PPB_EXPORT_CHUNK.before_sequence",
    ) != int(before_sequence):
        raise RuntimeError("PHOTONS Better-Buckets export chunk cursor echo changed")
    returned = _require_int(
        payload.get("count"), "PHOTONS.PPB_EXPORT_CHUNK.count"
    )
    if returned > int(count):
        raise RuntimeError("PHOTONS Better-Buckets export returned an oversized chunk")

    out: List[Dict[str, Any]] = []
    previous = int(before_sequence) if int(before_sequence) > 0 else None
    for index in range(returned):
        endpoint = _ppb_export_endpoint_from_payload(payload, f"e{index}")
        sequence = int(endpoint["sequence"])
        if previous is not None and sequence >= previous:
            raise RuntimeError(
                "PHOTONS Better-Buckets export chunk is not strictly newest-to-oldest"
            )
        previous = sequence
        out.append(endpoint)
    return out


def _ppb_export_collect_history(
    *,
    meta: Dict[str, Any],
    history: str,
    existing: List[Dict[str, Any]],
) -> Tuple[List[Dict[str, Any]], bool]:
    """Collect one live producer ring without freezing PHOTONS.

    Exact endpoints learned during a moving-window miss remain lawful facts and
    seed the next META attempt.  A Pi observation gap is therefore repaired by
    reacquiring producer custody, never by inventing the publications it missed.
    """
    if history == "SECOND":
        expected = int(meta["second_count"])
        oldest = int(meta["second_oldest_sequence"])
        newest = int(meta["second_newest_sequence"])
    elif history == "MINUTE":
        expected = int(meta["minute_count"])
        oldest = int(meta["minute_oldest_sequence"])
        newest = int(meta["minute_newest_sequence"])
    else:
        raise ValueError(f"unsupported PHOTONS Better-Buckets history {history!r}")

    if expected <= 0 or newest < oldest:
        raise RuntimeError(f"PHOTONS {history} export has invalid ring geometry")

    collected: Dict[int, Dict[str, Any]] = {}
    for endpoint in existing:
        if not isinstance(endpoint, dict):
            continue
        sequence = endpoint.get("sequence")
        if isinstance(sequence, bool) or not isinstance(sequence, int):
            continue
        if not (oldest <= int(sequence) <= newest):
            continue
        prior = collected.get(int(sequence))
        if prior is not None and not _ppb_endpoints_equal(prior, endpoint):
            raise RuntimeError(
                f"PHOTONS {history} existing endpoint identity changed at {sequence}"
            )
        collected[int(sequence)] = copy.deepcopy(endpoint)

    before_sequence = 0
    chunk_size = int(meta["chunk_max_endpoints"])
    while len(collected) < expected:
        page = _fetch_teensy_ppb_export_page(
            history=history,
            reset_count=int(meta["reset_count"]),
            before_sequence=before_sequence,
            count=chunk_size,
        )
        if not page:
            break
        for endpoint in page:
            sequence = int(endpoint["sequence"])
            if sequence < oldest:
                continue
            if sequence > newest:
                # PHOTONS remains live while Pi pages.  A newer endpoint than
                # this META window is expected transport-time motion, not a
                # contradiction; leave it for the next META rendezvous.
                continue
            prior = collected.get(sequence)
            if prior is not None and not _ppb_endpoints_equal(prior, endpoint):
                raise RuntimeError(
                    f"PHOTONS {history} producer endpoint changed at sequence={sequence}"
                )
            collected[sequence] = copy.deepcopy(endpoint)
        before_sequence = int(page[-1]["sequence"])
        if before_sequence == oldest:
            break

    ordered = [collected[key] for key in sorted(collected)]
    complete = bool(
        len(ordered) == expected
        and int(ordered[0]["sequence"]) == oldest
        and int(ordered[-1]["sequence"]) == newest
    )
    return ordered, complete


_ppb_live_export_lock = threading.Lock()


def _refresh_ppb_checkpoint_from_live_photons() -> Dict[str, Any]:
    with _ppb_live_export_lock:
        return _refresh_ppb_checkpoint_from_live_photons_owned()


def _wait_for_ppb_export_locked(meta, deadline):
    """Hold one stable export fixed while ordered Pi ingestion advances to it."""
    target = meta["update_count"]
    announced = False
    while True:
        runtime = _ppb_checkpoint_runtime_ensure_locked()
        reset = runtime["reset_count"]
        update = runtime["last_update_count"]
        if reset is not None and reset != meta["reset_count"]:
            raise RuntimeError(
                f"PHOTONS epoch changed during rendezvous: pi={reset} export={meta['reset_count']}"
            )
        if update is None or update >= target:
            # The caller still checks exact identity; overshoot needs a new export.
            return _ppb_checkpoint_snapshot_locked(runtime)
        if _hard_failure_active() and not _repair_active():
            raise RuntimeError("PHOTONS failed while waiting for live checkpoint")
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError(
                f"PHOTONS pinned export timed out: reset={reset} pi={update} target={target}"
            )
        if not announced:
            logging.info(
                "[photons/ppb] pinned stable export: reset=%s pi=%d target=%d lag=%d",
                reset, update, target, target - update,
            )
            announced = True
        # Release the checkpoint RLock while waiting. Ingestion can replace the
        # runtime on a gap, so re-read it on every wake, not just its counter.
        _ppb_checkpoint_changed.wait(timeout=min(remaining, 1.0))


def _refresh_ppb_checkpoint_from_live_photons_owned() -> Dict[str, Any]:
    """Reacquire exact Better-Buckets rings from a proved surviving PHOTONS producer."""
    started = time.monotonic()
    attempts = 0
    max_attempts = 60
    learned_second_history: List[Dict[str, Any]] = []
    learned_minute_history: List[Dict[str, Any]] = []

    while attempts < max_attempts:
        attempts += 1
        meta = _fetch_teensy_ppb_export_meta()
        with _ppb_checkpoint_lock:
            runtime = _ppb_checkpoint_runtime_ensure_locked()
            runtime_snapshot = _ppb_checkpoint_snapshot_locked(runtime)

        if runtime_snapshot.get("reset_count") not in (None, meta["reset_count"]):
            raise RuntimeError(
                "proved PHOTONS export reset_count disagrees with Pi checkpoint: "
                f"pi={runtime_snapshot.get('reset_count')} teensy={meta['reset_count']}"
            )

        second_history, second_complete = _ppb_export_collect_history(
            meta=meta,
            history="SECOND",
            existing=(
                list(runtime_snapshot.get("second_history") or [])
                + learned_second_history
            ),
        )
        learned_second_history = copy.deepcopy(second_history)
        if not second_complete:
            logging.info(
                "⏳ [photons/ppb] live SECOND window moved during paging; "
                "retaining %d exact endpoints and retrying META (attempt=%d/%d)",
                len(second_history),
                attempts,
                max_attempts,
            )
            time.sleep(0.05)
            continue

        minute_history, minute_complete = _ppb_export_collect_history(
            meta=meta,
            history="MINUTE",
            existing=(
                list(runtime_snapshot.get("minute_history") or [])
                + learned_minute_history
            ),
        )
        learned_minute_history = copy.deepcopy(minute_history)
        if not minute_complete:
            logging.info(
                "⏳ [photons/ppb] live MINUTE window moved during paging; "
                "retaining %d exact endpoints and retrying META (attempt=%d/%d)",
                len(minute_history),
                attempts,
                max_attempts,
            )
            time.sleep(0.05)
            continue

        final_meta = _fetch_teensy_ppb_export_meta()
        stable_meta = all(
            final_meta.get(key) == meta.get(key)
            for key in (
                "reset_count",
                "update_count",
                "current_sequence",
                "second_count",
                "minute_count",
                "second_oldest_sequence",
                "second_newest_sequence",
                "minute_oldest_sequence",
                "minute_newest_sequence",
                "last_minute_key",
                "origin_valid",
            )
        ) and _ppb_endpoints_equal(final_meta.get("current"), meta.get("current"))
        if not stable_meta:
            logging.info(
                "[photons/ppb] META moved during export: update=%s -> %s (attempt=%d/%d)",
                meta["update_count"], final_meta["update_count"], attempts, max_attempts,
            )
            time.sleep(0.05)
            continue

        retry_rendezvous = False
        with _ppb_checkpoint_changed:
            live_snapshot = _wait_for_ppb_export_locked(
                meta, started + PHOTONS_RECOVERY_PROOF_TIMEOUT_S
            )
            if (
                live_snapshot.get("reset_count") != meta["reset_count"]
                or live_snapshot.get("update_count") != meta["update_count"]
            ):
                retry_rendezvous = True
            else:
                if (
                    int(live_snapshot.get("current_sequence") or 0)
                    != int(meta["current_sequence"])
                    or not _ppb_endpoints_equal(
                        live_snapshot.get("current"), meta["current"]
                    )
                ):
                    raise RuntimeError(
                        "proved PHOTONS export current endpoint disagrees with Pi live testimony"
                    )
                if (
                    int(live_snapshot.get("expected_second_count") or 0)
                    != int(meta["second_count"])
                    or int(live_snapshot.get("expected_minute_count") or 0)
                    != int(meta["minute_count"])
                    or int(live_snapshot.get("last_minute_key") or 0)
                    != int(meta["last_minute_key"])
                ):
                    raise RuntimeError(
                        "proved PHOTONS export ring geometry disagrees with Pi live testimony"
                    )

                # Empty beacon rings are real history, but do not yet contain
                # science to recover. The normalizer still proves ring custody;
                # zero population alone must never excuse incomplete history.
                waiting_for_first_race = (
                    int(meta["current"]["lap_count"]) == 0
                    and int(meta["current"]["total_lap_gnss_ns"]) == 0
                )
                candidate = {
                    "schema": PHOTONS_PPB_PI_CHECKPOINT_SCHEMA,
                    "source_schema": PHOTONS_PPB_FIRMWARE_DELTA_SCHEMA,
                    "valid": True,
                    "recoverable": not waiting_for_first_race,
                    "status": (
                        "WAITING_FOR_FIRST_RACE"
                        if waiting_for_first_race else "RECOVERABLE"
                    ),
                    "status_reason": "FULL_RING_REACQUIRED_FROM_LIVE_PHOTONS",
                    "reset_count": int(meta["reset_count"]),
                    "update_count": int(meta["update_count"]),
                    "rolling_sequence": int(meta["update_count"]),
                    "current_sequence": int(meta["current_sequence"]),
                    "last_minute_key": int(meta["last_minute_key"]),
                    "origin_valid": bool(meta["origin_valid"]),
                    "origin": copy.deepcopy(meta["origin"]),
                    "current": copy.deepcopy(meta["current"]),
                    "expected_second_count": int(meta["second_count"]),
                    "expected_minute_count": int(meta["minute_count"]),
                    "second_count": len(second_history),
                    "minute_count": len(minute_history),
                    "second_history": copy.deepcopy(second_history),
                    "minute_history": copy.deepcopy(minute_history),
                    "contiguous_from_update_count": int(second_history[0]["sequence"]),
                    "gap_count": int(live_snapshot.get("gap_count") or 0),
                    "last_gap": copy.deepcopy(live_snapshot.get("last_gap")),
                    "seed_source": "TEENSY_PHOTONS_FULL_RING_EXPORT",
                    "seed_source_db_detail_id": None,
                    "last_delta_signature": None,
                    "proof_checks": 0,
                }
                normalized = _normalize_saved_ppb_checkpoint(candidate)
                if (
                    not normalized.get("recoverable")
                    and normalized.get("status") != "WAITING_FOR_FIRST_RACE"
                ):
                    raise RuntimeError(
                        "proved PHOTONS full-ring export did not establish complete ring custody"
                    )
                refreshed = _restore_ppb_checkpoint_runtime(
                    normalized,
                    source_db_detail_id=None,
                    reason="FULL_RING_REACQUIRED_FROM_LIVE_PHOTONS",
                    seed_source="TEENSY_PHOTONS_FULL_RING_EXPORT",
                )

        if retry_rendezvous:
            logging.info(
                "[photons/ppb] live rendezvous pending: Pi reset/update=%s/%s "
                "export=%s/%s (attempt=%d/%d)",
                live_snapshot.get("reset_count"), live_snapshot.get("update_count"),
                meta["reset_count"], meta["update_count"], attempts, max_attempts,
            )
            time.sleep(0.2)
            continue

        result = {
            "refreshed": True,
            "recoverable": bool(refreshed["recoverable"]),
            "status": str(refreshed["status"]),
            "basis": "TEENSY_PHOTONS_FULL_RING_EXPORT",
            "reset_count": int(meta["reset_count"]),
            "update_count": int(meta["update_count"]),
            "current_sequence": int(meta["current_sequence"]),
            "second_count": len(second_history),
            "minute_count": len(minute_history),
            "attempts": attempts,
            "waited_s": round(time.monotonic() - started, 3),
            "prior_recoverable": bool(runtime_snapshot.get("recoverable")),
            "prior_status": runtime_snapshot.get("status"),
            "gap_count": int(refreshed.get("gap_count") or 0),
        }
        logging.info(
            "📦 [photons/ppb] surviving producer full-ring custody reacquired: "
            "reset=%d update=%d second=%d/%d minute=%d/%d attempts=%d in %.3fs",
            int(meta["reset_count"]),
            int(meta["update_count"]),
            len(second_history),
            int(meta["second_count"]),
            len(minute_history),
            int(meta["minute_count"]),
            attempts,
            float(result["waited_s"]),
        )
        return result

    raise RuntimeError(
        "proved PHOTONS Better-Buckets export could not reach an exact live rendezvous "
        f"after {attempts} attempts in {time.monotonic() - started:.3f}s"
    )


def _request_incomplete_ppb_reacquisition(reason: str) -> None:
    """Complete Pi custody AFTER a surviving producer passes its recovery court.

    The zero-RPC survivor path deliberately uses PHOTONS_FRAGMENT testimony to
    admit the producer, not PPB_EXPORT during startup. The first new fragment may
    expose a gap from an extended Pi outage, however. That gap occurs while
    _campaign_control_ready is still clear, so _ppb_checkpoint_ingest correctly
    declines to start asynchronous producer RPCs. Historically we never revisited
    this decision after opening RUNNING. The saved minute ring then contained only
    the post-outage suffix: a later Teensy reset could restore the cumulative
    populations but would surrender much of the 24-hour Better-Buckets history.

    This handoff checks the CURRENT Pi ring against the firmware-authored count
    reported on its ordinary PHOTONS_FRAGMENT deltas, after startup is complete.
    A partial Pi ring schedules the existing read-only, proof-checked full-ring
    export on its dedicated worker. The worker does not mutate the Teensy, and
    its result becomes durable only when ordered PHOTONS persistence commits an
    aligned one-second canonical record plus config.PHOTONS_RECOVERY.

    Never synthesize endpoints or relax failure courts. A truly reset producer
    cannot return history that no longer exists; this is a forward repair of Pi
    custody while the surviving instrument still possesses that history.
    """
    global _ppb_checkpoint_reacquire_request_count

    if not _campaign_control_ready.is_set() or _hard_failure_active():
        return
    with _ppb_checkpoint_lock:
        checkpoint = _ppb_checkpoint_snapshot_locked(
            _ppb_checkpoint_runtime_ensure_locked()
        )
        missing_second = max(
            0, int(checkpoint["expected_second_count"]) - int(checkpoint["second_count"])
        )
        missing_minute = max(
            0, int(checkpoint["expected_minute_count"]) - int(checkpoint["minute_count"])
        )
        if not (missing_second or missing_minute):
            return
        _ppb_checkpoint_reacquire_request_count += 1
        _ppb_checkpoint_reacquire_requested.set()
    logging.warning(
        "🧭 [photons/ppb] %s: surviving producer has %d second and %d minute "
        "endpoint(s) missing from Pi checkpoint; requesting verified full-ring "
        "reacquisition after recovery (no firmware mutation)",
        reason, missing_second, missing_minute,
    )


def _ppb_checkpoint_reacquire_loop() -> None:
    """Repair Pi Better-Buckets custody from the surviving producer after a live gap."""
    global _ppb_checkpoint_reacquire_success_count
    global _ppb_checkpoint_reacquire_failure_count
    global _ppb_checkpoint_reacquire_last_result
    global _ppb_checkpoint_reacquire_last_failure

    _ppb_checkpoint_reacquire_worker_started.set()
    logging.info("🚀 [photons/ppb] live Better-Buckets reacquisition worker started")

    while True:
        _ppb_checkpoint_reacquire_requested.wait()
        if _subsystem_lifecycle_known.is_set() and not _subsystem_enabled.is_set():
            _ppb_checkpoint_reacquire_requested.clear()
            continue

        # Clear before beginning, not after success.  If another observation gap
        # occurs while this export is in flight, that newer request remains set
        # and forces another exact producer rendezvous on the next loop.
        _ppb_checkpoint_reacquire_requested.clear()
        if _hard_failure_active():
            continue

        try:
            result = _refresh_ppb_checkpoint_from_live_photons()
        except Exception as exc:
            failure = {
                "failed_at_utc": _utc_now_z(),
                "error": str(exc),
            }
            with _ppb_checkpoint_lock:
                _ppb_checkpoint_reacquire_failure_count += 1
                _ppb_checkpoint_reacquire_last_failure = copy.deepcopy(failure)
            logging.exception(
                "⚠️ [photons/ppb] live Better-Buckets reacquisition failed; retrying"
            )
            if (
                not _hard_failure_active()
                and not (
                    _subsystem_lifecycle_known.is_set()
                    and not _subsystem_enabled.is_set()
                )
            ):
                _ppb_checkpoint_reacquire_requested.set()
                time.sleep(PHOTONS_STATE_RETRY_S)
            continue

        if result.get("status") == "WAITING_FOR_FIRST_RACE":
            # There is no scientific checkpoint to wait for yet. Keep the exact
            # in-memory beacon history; ordinary ingestion/persistence will carry
            # the first measured population when it arrives. Do not clear a newer
            # request or count this as a durable scientific recovery.
            with _ppb_checkpoint_lock:
                _ppb_checkpoint_reacquire_last_result = copy.deepcopy(result)
                _ppb_checkpoint_reacquire_last_failure = None
            logging.info(
                "📡 [photons/ppb] complete beacon history reacquired; waiting for "
                "first race: reset=%d update=%d second=%d minute=%d",
                int(result["reset_count"]),
                int(result["update_count"]),
                int(result["second_count"]),
                int(result["minute_count"]),
            )
            continue

        # The in-memory ring is repaired first.  Do not call that repair durable
        # until the ordinary ordered persistence worker has crossed a canonical row
        # carrying a recoverable checkpoint from this repaired ancestry.  This keeps
        # config.PHOTONS_RECOVERY paired to campaign_detail through the existing
        # transaction and prevents an older queued partial snapshot from overwriting
        # a separately-written repair.
        repaired_reset = int(result["reset_count"])
        repaired_update = int(result["update_count"])
        durable_checkpoint: Optional[Dict[str, Any]] = None
        superseded = False
        lock_timeout_reported = False
        while (
            not _hard_failure_active()
            and not (
                _subsystem_lifecycle_known.is_set()
                and not _subsystem_enabled.is_set()
            )
        ):
            if _ppb_checkpoint_reacquire_requested.is_set():
                superseded = True
                break
            try:
                durable = _read_photons_recovery_config()
            except LockNotAvailable as exc:
                # The live export already succeeded. Retry the confirmation
                # read without exporting again or relaxing the durable proof.
                if not lock_timeout_reported:
                    with _ppb_checkpoint_lock:
                        _ppb_checkpoint_reacquire_failure_count += 1
                        _ppb_checkpoint_reacquire_last_failure = {
                            "failed_at_utc": _utc_now_z(),
                            "error": str(exc),
                            "stage": "DURABLE_CONFIRMATION",
                        }
                    logging.warning(
                        "⚠️ [photons/ppb] durable checkpoint read hit a lock timeout; "
                        "retrying confirmation: reset=%d update=%d",
                        repaired_reset, repaired_update,
                    )
                    lock_timeout_reported = True
                time.sleep(PHOTONS_STATE_RETRY_S)
                continue
            lock_timeout_reported = False
            if durable is not None:
                durable_reset = int(durable["reset_count"])
                durable_update = int(durable["update_count"])
                if durable_reset > repaired_reset:
                    # A newer statistical epoch superseded this repair.  Its own
                    # checkpoint ancestry is authoritative; never write backward.
                    superseded = True
                    break
                if durable_reset < repaired_reset:
                    # Ordered persistence has not crossed this statistical epoch yet.
                    time.sleep(PHOTONS_PERSIST_RETRY_S)
                    continue
                if durable_update >= repaired_update and durable.get("recoverable"):
                    durable_checkpoint = durable
                    break
            time.sleep(PHOTONS_PERSIST_RETRY_S)

        if superseded or durable_checkpoint is None:
            continue

        result = {
            **result,
            "durable_update_count": int(durable_checkpoint["update_count"]),
            "durable_status": str(durable_checkpoint.get("status") or ""),
        }
        with _ppb_checkpoint_lock:
            _ppb_checkpoint_reacquire_success_count += 1
            _ppb_checkpoint_reacquire_last_result = copy.deepcopy(result)
            _ppb_checkpoint_reacquire_last_failure = None
        logging.info(
            "✅ [photons/ppb] Better-Buckets custody repaired after a Pi observation gap: "
            "reset=%d producer update=%d durable update=%d; second=%d minute=%d; "
            "exact live rendezvous took %d attempt(s) in %.3fs",
            int(result["reset_count"]),
            int(result["update_count"]),
            int(result["durable_update_count"]),
            int(result["second_count"]),
            int(result["minute_count"]),
            int(result["attempts"]),
            float(result["waited_s"]),
        )


def _rehydrate_pi_campaign(
    active_master: Optional[Dict[str, Any]],
    *,
    source: Optional[Dict[str, Any]],
    live_report: Optional[Dict[str, Any]],
    allow_first_public_count_splice: bool,
) -> None:
    global _active_campaign, _nor15_enabled
    global _closing_campaigns

    with _campaign_lock:
        _closing_campaigns = []
        if active_master is None:
            _active_campaign = None
            return

        master_payload = _require_dict(
            active_master.get("master_payload"), "active campaign master payload"
        )
        start_after: Optional[int] = None
        public_count = 0
        if source is not None and isinstance(source.get("campaign_restore"), dict):
            campaign_restore = source["campaign_restore"]
            start_after = int(campaign_restore["start_after_sequence"])
            public_count = int(campaign_restore["public_count"])
        elif live_report is not None:
            state = str(live_report.get("campaign_state") or "").upper()
            if state == "ACTIVE":
                name = str(live_report.get("campaign") or "")
                if name != active_master["campaign"]:
                    raise RuntimeError(
                        "live Teensy LANTERN campaign does not match active master: "
                        f"teensy={name!r} db={active_master['campaign']!r}"
                    )
                start_after_raw = _require_int(
                    live_report.get("campaign_start_after_sequence"),
                    "PHOTONS.REPORT.campaign_start_after_sequence",
                    minimum=1,
                )
                public_count = _require_int(
                    live_report.get("campaign_public_count"),
                    "PHOTONS.REPORT.campaign_public_count",
                )
                start_after = int(start_after_raw)
            elif state == "START_PENDING":
                name = str(live_report.get("campaign") or "")
                if name != active_master["campaign"]:
                    raise RuntimeError("live pending LANTERN campaign name mismatch")
            elif state != "STOPPED":
                raise RuntimeError(
                    f"cannot reattach Pi ownership during Teensy campaign state {state!r}"
                )
        else:
            report = master_payload.get("report")
            report = report if isinstance(report, dict) else {}
            raw_start = master_payload.get("start_after_sequence")
            if raw_start is None:
                raw_start = report.get("start_after_sequence")
            if raw_start is not None:
                start_after = _require_int(
                    raw_start, "active campaign durable start_after_sequence", minimum=1
                )
            raw_public = master_payload.get("firmware_public_count")
            if raw_public is None:
                raw_public = report.get("campaign_public_count")
            if raw_public is not None:
                public_count = _require_int(
                    raw_public, "active campaign durable public_count"
                )

        # The canonical row owns the Pi population at a restored cursor.
        # A pending hot cut can still point at the prior campaign's row.
        saved = ((source or {}).get("canonical") or {}).get("campaign") or {}
        if (saved.get("lap_model") in nor12r.PAIRED_MODELS
                and saved["campaign_id"] == active_master["campaign_id"]
                and saved["public_count"] == public_count):
            master_payload = saved
        window: Dict[str, Any] = {
            "campaign": active_master["campaign"],
            "campaign_id": int(active_master["campaign_id"]),
            "started_at": active_master["started_at"],
            "start_after_sequence": start_after,
            "firmware_public_count": public_count,
            "lap_bookend_window": master_payload.get("lap_bookend_window", "60_sec"),
            "mean_lap_ns": _master_campaign_mean_lap(master_payload),
        }
        # Adopt once on upgrade. Subsequent recovery must use this exact pin.
        if master_payload.get("nor14_pin") is not None:
            window["nor14_pin"] = master_payload["nor14_pin"]
            if master_payload.get("lap_model") != nor15.NOR15_MODEL:
                _calibration.restore_pin(window["nor14_pin"])
        elif master_payload.get("lap_model") in nor12r.PAIRED_MODELS:
            # A damaged Q pin must remain visible as a calibration fault.
            window["nor14_pin"] = None
        else:
            window["nor14_pin"] = _calibration.pin()
        for key in ("start_lap_ns", "start_altitude_m", "temperature_monitor",
                    "raw_start_lap_ns", "nor12r_adjustment_fs", "lap_model", "nor13b_population",
                    "nor14_population", "nor14_start"):
            if key in master_payload:
                window[key] = master_payload[key]
        if allow_first_public_count_splice:
            window["restart_public_count_splice_pending"] = True
        if window.get("lap_model") == nor15.NOR15_MODEL:
            _nor15_enabled = True
        _active_campaign = window


def _validate_live_teensy_against_durable_source(
    report: Dict[str, Any],
    source: Optional[Dict[str, Any]],
) -> Dict[str, int]:
    floor = {
        "sequence": _require_int(
            report.get("fragment_sequence"),
            "PHOTONS.REPORT_RECOVERY.fragment_sequence",
        ),
        "publish_count": _require_int(
            report.get("publish_count"), "PHOTONS.REPORT_RECOVERY.publish_count"
        ),
        "reset_count": _require_int(
            report.get("stats_reset_count"),
            "PHOTONS.REPORT_RECOVERY.stats_reset_count",
        ),
        "update_count": _require_int(
            report.get("stats_update_count"),
            "PHOTONS.REPORT_RECOVERY.stats_update_count",
        ),
        "lap_count": _require_int(
            report.get("stats_lap_count"),
            "PHOTONS.REPORT_RECOVERY.stats_lap_count",
        ),
        "total_lap_gnss_ns": _require_int(
            report.get("stats_total_lap_gnss_ns"),
            "PHOTONS.REPORT_RECOVERY.stats_total_lap_gnss_ns",
        ),
        "custody_lap_count": _require_int(
            report.get("custody_lap_count"),
            "PHOTONS.REPORT_RECOVERY.custody_lap_count",
        ),
        "custody_total_lap_gnss_ns": _require_int(
            report.get("custody_total_lap_gnss_ns"),
            "PHOTONS.REPORT_RECOVERY.custody_total_lap_gnss_ns",
        ),
    }
    if source is None:
        return floor
    if (
        floor["sequence"] < int(source["sequence"])
        or floor["publish_count"] < int(source["publish_count"])
        or floor["reset_count"] != int(source["reset_count"])
        or floor["update_count"] < int(source["update_count"])
        or floor["lap_count"] < int(source["lap_count"])
        or floor["total_lap_gnss_ns"] < int(source["total_lap_gnss_ns"])
        or floor["custody_lap_count"] < int(source["custody_lap_count"])
        or floor["custody_total_lap_gnss_ns"]
        < int(source["custody_total_lap_gnss_ns"])
    ):
        raise RuntimeError(
            "live Teensy PHOTONS state is not descended from the newest durable source"
        )
    return floor


def _wait_for_current_session_photons_fragment(
    *,
    ingress_barrier_monotonic: float,
    timeout_s: float = PHOTONS_SURVIVAL_FRAGMENT_TIMEOUT_S,
) -> Tuple[Optional[Payload], Optional[float], Optional[str]]:
    """Return one fragment that entered PHOTONS after the current session barrier.

    PUBSUB may deliver a retained pre-flash tail into a newly started process.
    Survival therefore depends on the timestamp captured in on_photons_fragment(),
    never on when a later worker happens to consume the queued row.  Timeout is a
    classification result, not an error: newborn PHOTONS is intentionally silent.
    """
    deadline = time.monotonic() + float(timeout_s)
    while True:
        with _state_lock:
            fragment = copy.deepcopy(_latest_fragment)
            received_monotonic = _latest_fragment_received_monotonic
            received_utc = _latest_fragment_received_utc
        if (
            isinstance(fragment, dict)
            and received_monotonic is not None
            and float(received_monotonic) > float(ingress_barrier_monotonic)
        ):
            age_s = max(0.0, time.monotonic() - float(received_monotonic))
            return fragment, age_s, received_utc
        if time.monotonic() >= deadline:
            return None, None, None
        time.sleep(0.05)


def _live_fragment_recovery_witness(
    fragment: Payload,
    *,
    source: Optional[Dict[str, Any]],
    active_master: Optional[Dict[str, Any]],
    active_detail_present: bool,
) -> Dict[str, Any]:
    """Project the normal PHOTONS_FRAGMENT into a zero-RPC survival witness."""
    sequence, publish_count, _pps_count, instrument = _validate_photons_fragment(fragment)
    stats = _require_dict(instrument.get("stats"), "PHOTONS_FRAGMENT.photons.stats")
    recovery = _require_dict(
        instrument.get("recovery"), "PHOTONS_FRAGMENT.photons.recovery"
    )
    race = _require_dict(
        instrument.get("race"), "PHOTONS_FRAGMENT.photons.race"
    )
    race_engine_active = _require_bool(
        race.get("active"), "PHOTONS_FRAGMENT.photons.race.active"
    )

    report_like = {
        "fragment_sequence": int(sequence),
        "publish_count": int(publish_count),
        "stats_reset_count": _require_int(
            stats.get("reset_count"), "PHOTONS_FRAGMENT.photons.stats.reset_count"
        ),
        "stats_update_count": _require_int(
            stats.get("update_count"),
            "PHOTONS_FRAGMENT.photons.stats.update_count",
            minimum=1,
        ),
        "stats_lap_count": _require_int(
            stats.get("lap_count"), "PHOTONS_FRAGMENT.photons.stats.lap_count"
        ),
        "stats_total_lap_gnss_ns": _require_int(
            stats.get("total_lap_gnss_ns"),
            "PHOTONS_FRAGMENT.photons.stats.total_lap_gnss_ns",
        ),
        "custody_lap_count": _require_int(
            stats.get("custody_lap_count"),
            "PHOTONS_FRAGMENT.photons.stats.custody_lap_count",
        ),
        "custody_total_lap_gnss_ns": _require_int(
            stats.get("custody_total_lap_gnss_ns"),
            "PHOTONS_FRAGMENT.photons.stats.custody_total_lap_gnss_ns",
        ),
    }
    floor = _validate_live_teensy_against_durable_source(report_like, source)

    proof_pending = _require_bool(
        recovery.get("proof_pending"), "PHOTONS_FRAGMENT.photons.recovery.proof_pending"
    )
    recovery_generation_raw = recovery.get("generation")
    recovery_generation = (
        int(recovery_generation_raw)
        if isinstance(recovery_generation_raw, int)
        and not isinstance(recovery_generation_raw, bool)
        and recovery_generation_raw >= 0
        else 0
    )

    raw_campaign = fragment.get("campaign")
    live_campaign: Dict[str, Any] = {
        "campaign_state": "STOPPED",
        "campaign": "",
        "campaign_public_count": 0,
    }
    if isinstance(raw_campaign, dict):
        campaign = _validate_firmware_campaign(fragment, int(sequence))
        if not isinstance(campaign, dict):
            raise RuntimeError("PHOTONS fragment campaign disappeared during validation")
        live_campaign = {
            "campaign_state": ("STOPPED" if bool(campaign.get("final")) else "ACTIVE"),
            "campaign": str(campaign.get("campaign") or ""),
            "campaign_start_after_sequence": _require_int(
                campaign.get("start_after_sequence"),
                "PHOTONS_FRAGMENT.campaign.start_after_sequence",
                minimum=1,
            ),
            "campaign_public_count": _require_int(
                campaign.get("public_count"),
                "PHOTONS_FRAGMENT.campaign.public_count",
                minimum=1,
            ),
        }
    elif active_master is not None and not active_detail_present:
        master_payload = _require_dict(
            active_master.get("master_payload"), "active LANTERN campaign_master.payload"
        )
        if bool(master_payload.get("start_boundary_pending")):
            live_campaign = {
                "campaign_state": "START_PENDING",
                "campaign": str(active_master.get("campaign") or ""),
                "campaign_public_count": 0,
            }

    return {
        "source": "PHOTONS_FRAGMENT",
        "floor": floor,
        "campaign_report": live_campaign,
        "proof_pending": bool(proof_pending),
        "producer_recovery_generation": int(recovery_generation),
        "recovery_restored": bool(recovery.get("restored")),
        "recovery_proof_committed": bool(recovery.get("proof_committed")),
        "race_engine_active": bool(race_engine_active),
        "fresh_physical_ancestry": True,
    }


def _recovery_proof_matches(
    photons: Dict[str, Any], expected: Dict[str, Any]
) -> bool:
    instrument = photons.get("photons")
    if not isinstance(instrument, dict):
        return False
    stats = instrument.get("stats")
    recovery = instrument.get("recovery")
    if not isinstance(stats, dict) or not isinstance(recovery, dict):
        return False
    try:
        sequence = _require_int(photons.get("sequence"), "proof sequence", minimum=1)
        update_count = _require_int(
            stats.get("update_count"), "proof update_count", minimum=1
        )
        reset_count = _require_int(stats.get("reset_count"), "proof reset_count")
        lap_count = _require_int(stats.get("lap_count"), "proof lap_count")
        total_ns = _require_int(
            stats.get("total_lap_gnss_ns"), "proof total_lap_gnss_ns"
        )
        custody_laps = _require_int(
            stats.get("custody_lap_count"), "proof custody_lap_count"
        )
        custody_total = _require_int(
            stats.get("custody_total_lap_gnss_ns"),
            "proof custody_total_lap_gnss_ns",
        )
        fresh = _require_bool(
            recovery.get("fresh_physical_ancestry"), "proof fresh_physical_ancestry"
        )
    except Exception:
        return False
    if not fresh:
        return False

    mode = str(expected["mode"])
    if mode in {"HELD_RESTORE", "FIRMWARE_PENDING_PROOF"}:
        try:
            if not _require_bool(recovery.get("restored"), "proof restored"):
                return False
            if not _require_bool(recovery.get("proof_advanced"), "proof advanced"):
                return False
            if _require_int(recovery.get("generation"), "proof generation") != int(
                expected["generation"]
            ):
                return False
            for field in (
                "source_reset_count",
                "source_sequence",
                "source_update_count",
                "source_lap_count",
                "source_total_lap_gnss_ns",
                "source_custody_lap_count",
                "source_custody_total_lap_gnss_ns",
            ):
                if _require_int(recovery.get(field), f"proof {field}") != int(
                    expected[field]
                ):
                    return False
        except Exception:
            return False
        exact_sequence = expected.get("exact_sequence")
        exact_update = expected.get("exact_update_count")
        if exact_sequence is not None and sequence != int(exact_sequence):
            return False
        if exact_update is not None and update_count != int(exact_update):
            return False
        return (
            reset_count == int(expected["source_reset_count"])
            and sequence > int(expected["source_sequence"])
            and update_count > int(expected["source_update_count"])
            and sequence - int(expected["source_sequence"])
                == update_count - int(expected["source_update_count"])
            and (mode == "FIRMWARE_PENDING_PROOF" or
                 sequence == int(expected["source_sequence"]) + 1)
            and lap_count >= int(expected["source_lap_count"])
            and total_ns >= int(expected["source_total_lap_gnss_ns"])
            and custody_laps >= int(expected["source_custody_lap_count"])
            and custody_total >= int(expected["source_custody_total_lap_gnss_ns"])
        )

    if mode == "LIVE_PRODUCER_ADOPT":
        # PHOTONS_FRAGMENT is the instrument heartbeat, not evidence that a race
        # occurred. A healthy descendant must advance publication/update chronology,
        # while cumulative scientific N/T and custody may lawfully remain unchanged
        # for arbitrarily many zero-race seconds.
        return (
            reset_count == int(expected["reset_count"])
            and sequence > int(expected["sequence"])
            and update_count > int(expected["update_count"])
            and lap_count >= int(expected["lap_count"])
            and total_ns >= int(expected["total_lap_gnss_ns"])
            and custody_laps >= int(expected["custody_lap_count"])
            and custody_total >= int(expected["custody_total_lap_gnss_ns"])
        )

    if mode == "COLD_START":
        try:
            restored = _require_bool(recovery.get("restored"), "cold proof restored")
            generation = _require_int(recovery.get("generation"), "cold proof generation")
        except Exception:
            return False
        # The first durable row of an empty cold-start epoch is allowed to contain
        # zero races. Structural validation has already proved N/T and custody
        # accounting; durability proof requires fresh ancestry plus advancing
        # heartbeat chronology, not a manufactured optical observation.
        return (
            not restored
            and generation == int(expected["generation"])
            and update_count >= 1
        )

    raise RuntimeError(f"unknown PHOTONS recovery proof mode {mode!r}")


def _arm_recovery_proof(expected: Dict[str, Any]) -> None:
    global _recovery_proof_expected
    global _recovery_proof_persisted
    with _recovery_lock:
        _recovery_proof_expected = copy.deepcopy(expected)
        _recovery_proof_persisted = None
        _recovery_proof_durable.clear()


def _clear_recovery_proof_custody() -> None:
    """Forget only process-local proof expectation after an invalidated producer generation."""
    global _recovery_proof_expected
    global _recovery_proof_persisted
    with _recovery_lock:
        _recovery_proof_expected = None
        _recovery_proof_persisted = None
        _recovery_proof_durable.clear()


def _note_recovery_proof_persisted(
    photons: Dict[str, Any], detail_id: int
) -> None:
    global _recovery_proof_persisted
    with _recovery_lock:
        expected = copy.deepcopy(_recovery_proof_expected)
        if expected is None or _recovery_proof_durable.is_set():
            return
        if not _recovery_proof_matches(photons, expected):
            return
        instrument = _require_dict(photons.get("photons"), "persisted proof photons")
        stats = _require_dict(instrument.get("stats"), "persisted proof stats")
        recovery = _require_dict(instrument.get("recovery"), "persisted proof recovery")
        _recovery_proof_persisted = {
            "detail_id": int(detail_id),
            "persisted_at_utc": _utc_now_z(),
            "sequence": int(photons["sequence"]),
            "reset_count": int(stats["reset_count"]),
            "update_count": int(stats["update_count"]),
            "lap_count": int(stats["lap_count"]),
            "total_lap_gnss_ns": int(stats["total_lap_gnss_ns"]),
            "custody_lap_count": int(stats["custody_lap_count"]),
            "custody_total_lap_gnss_ns": int(
                stats["custody_total_lap_gnss_ns"]
            ),
            "generation": int(recovery.get("generation") or 0),
            "mode": expected["mode"],
        }
        _recovery_proof_durable.set()


def _find_durable_firmware_proof(
    *, generation: int, sequence: int, update_count: int
) -> Optional[Dict[str, Any]]:
    """Resume an interrupted ACK by its saved row ID, never by a history search."""
    return _checkpoint_store.find_proof(generation, sequence, update_count)


def _wait_for_recovery_proof() -> Dict[str, Any]:
    """Wait for durable proof only; this operation cannot mutate the producer."""
    if not _recovery_proof_durable.wait(timeout=PHOTONS_RECOVERY_PROOF_TIMEOUT_S):
        with _recovery_lock:
            expected = copy.deepcopy(_recovery_proof_expected)
        raise RuntimeError(
            "timed out waiting for a durable advancing PHOTONS recovery proof: "
            f"expected={expected!r}"
        )
    with _recovery_lock:
        proof = copy.deepcopy(_recovery_proof_persisted)
    if not isinstance(proof, dict):
        raise RuntimeError("PHOTONS recovery proof event has no persisted identity")
    return proof


def _acknowledge_recovery_proof(proof: Dict[str, Any]) -> None:
    """Commit a prior producer restore proof; never called by live reuse."""
    _send_teensy_recovery_command(
        "RECOVERY_PROOF_ACK",
        args={
            "generation": int(proof["generation"]),
            "sequence": int(proof["sequence"]),
            "update_count": int(proof["update_count"]),
        },
        accepted_statuses={"recovery_proof_committed"},
    )
    _checkpoint_store.acknowledge_restore(int(proof["generation"]))


def _stage_recovery_history(
    *, generation: int, history: Dict[str, Any]
) -> Dict[str, Any]:
    second_history = list(history["second_history"])
    minute_history = list(history["minute_history"])
    _send_teensy_recovery_command(
        "RECOVERY_BEGIN",
        args={
            "restore_schema_version": PHOTONS_RECOVERY_SCHEMA_VERSION,
            "generation": generation,
            "second_count": len(second_history),
            "minute_count": len(minute_history),
        },
        accepted_statuses={"recovery_staging"},
    )
    chunk_count = 0
    for history_name, endpoints in (
        ("SECOND", second_history),
        ("MINUTE", minute_history),
    ):
        for offset in range(0, len(endpoints), PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS):
            chunk = endpoints[
                offset : offset + PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS
            ]
            args: Dict[str, Any] = {
                "generation": generation,
                "history": history_name,
                "count": len(chunk),
            }
            for index, endpoint in enumerate(chunk):
                args[f"e{index}_sequence"] = int(endpoint["sequence"])
                args[f"e{index}_lap_count"] = int(endpoint["lap_count"])
                args[f"e{index}_total_lap_gnss_ns"] = int(
                    endpoint["total_lap_gnss_ns"]
                )
            _send_teensy_recovery_command(
                "RECOVERY_CHUNK",
                args=args,
                accepted_statuses={"recovery_chunk_accepted"},
            )
            chunk_count += 1
    return {
        "second_count": len(second_history),
        "minute_count": len(minute_history),
        "chunk_count": chunk_count,
    }


def _best_effort_recovery_abort() -> None:
    try:
        _send_teensy_recovery_command(
            "RECOVERY_ABORT",
            accepted_statuses={"recovery_aborted"},
        )
    except Exception:
        logging.exception("⚠️ [photons] unable to abort held PHOTONS recovery staging")


def _mark_active_campaign_recovered(
    active_master: Optional[Dict[str, Any]],
    *,
    mode: str,
    generation: int,
    source: Optional[Dict[str, Any]],
    proof: Dict[str, Any],
) -> None:
    if active_master is None:
        return
    payload = {
        "restart_recovery_enabled": True,
        "recovered_at": _utc_now_z(),
        "recovery_mode": mode,
        "recovery_generation": generation,
        "recovery_source_detail_id": (
            int(source["db_detail_id"]) if source is not None else None
        ),
        "recovery_proof_detail_id": int(proof["detail_id"]),
        "recovery_proof_sequence": int(proof["sequence"]),
        "recovery_proof_update_count": int(proof["update_count"]),
        "physical_ancestry_restored": False,
    }
    with open_db() as conn:
        cur = conn.cursor()
        cur.execute(
            """
            UPDATE campaign_master
            SET payload = payload || %s::jsonb
            WHERE id = %s
              AND campaign_type = %s
              AND campaign = %s
              AND active = true
            """,
            (
                json.dumps(payload, separators=(",", ":")),
                int(active_master["campaign_id"]),
                CAMPAIGN_TYPE_LANTERN,
                active_master["campaign"],
            ),
        )
        if cur.rowcount != 1:
            raise RuntimeError("active LANTERN recovery metadata did not update exactly once")


def _adopt_live_lantern_state(
    active_master: Optional[Dict[str, Any]],
    *,
    live_report: Dict[str, Any],
    durable_cursor_source: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Adopt the surviving producer's current LANTERN state without mutating it.

    Producer campaign state is newer than the durable snapshot once producer
    continuity has been proved.  This function mutates only Pi-owned custody:
    process-local campaign state and, when the producer is already STOPPED, the
    stale active campaign_master flag.  It never sends a Teensy command.
    """
    global _active_campaign
    global _closing_campaigns

    state = str(live_report.get("campaign_state") or "").strip().upper()
    campaign = str(live_report.get("campaign") or "").strip()

    if active_master is None:
        if state != "STOPPED" or campaign:
            raise RuntimeError(
                "surviving PHOTONS producer owns a LANTERN campaign but PostgreSQL "
                "has no active campaign master"
            )
        _rehydrate_pi_campaign(
            None,
            source=None,
            live_report=live_report,
            allow_first_public_count_splice=False,
        )
        return {
            "state": "STOPPED",
            "campaign": None,
            "active_master": False,
            "master_mutated": False,
        }

    durable_campaign = str(active_master["campaign"])
    if state in {"ACTIVE", "START_PENDING"}:
        if campaign != durable_campaign:
            raise RuntimeError(
                "surviving PHOTONS producer campaign identity disagrees with active "
                f"master: producer={campaign!r} durable={durable_campaign!r}"
            )
        # The live report proves present producer ownership and the current physical
        # floor.  It is not, however, the Pi observation cursor: PUBSUB may already
        # hold an exact ordered prefix between the newest durable row and that live
        # floor.  Seed campaign chronology from the durable predecessor when one is
        # available so those queued producer-authored rows cross the ordinary strict
        # monotonic court in order.  If some publications truly were not observed,
        # the existing first-row splice records that forward gap explicitly.
        cursor_source: Optional[Dict[str, Any]] = None
        cursor_authority = "LIVE_PRODUCER_REPORT"
        if state == "ACTIVE" and isinstance(durable_cursor_source, dict):
            campaign_restore = durable_cursor_source.get("campaign_restore")
            if isinstance(campaign_restore, dict):
                source_campaign = str(campaign_restore.get("campaign") or "").strip()
                if source_campaign != durable_campaign:
                    raise RuntimeError(
                        "durable PHOTONS campaign cursor disagrees with active master: "
                        f"source={source_campaign!r} durable={durable_campaign!r}"
                    )
                source_start_after = _require_int(
                    campaign_restore.get("start_after_sequence"),
                    "durable PHOTONS campaign cursor start_after_sequence",
                    minimum=1,
                )
                source_public_count = _require_int(
                    campaign_restore.get("public_count"),
                    "durable PHOTONS campaign cursor public_count",
                    minimum=1,
                )
                live_start_after = _require_int(
                    live_report.get("campaign_start_after_sequence"),
                    "live PHOTONS campaign start_after_sequence",
                    minimum=1,
                )
                live_public_count = _require_int(
                    live_report.get("campaign_public_count"),
                    "live PHOTONS campaign public_count",
                    minimum=1,
                )
                if live_start_after != source_start_after:
                    raise RuntimeError(
                        "surviving PHOTONS campaign boundary disagrees with durable cursor: "
                        f"live={live_start_after} durable={source_start_after} "
                        f"campaign={durable_campaign!r}"
                    )
                if live_public_count < source_public_count:
                    raise RuntimeError(
                        "surviving PHOTONS campaign public-count regressed behind durable cursor: "
                        f"live={live_public_count} durable={source_public_count} "
                        f"campaign={durable_campaign!r}"
                    )
                cursor_source = durable_cursor_source
                cursor_authority = "DURABLE_RECOVERY_SOURCE"

        _rehydrate_pi_campaign(
            active_master,
            source=cursor_source,
            live_report=live_report,
            allow_first_public_count_splice=True,
        )
        return {
            "state": state,
            "campaign": campaign,
            "active_master": True,
            "master_mutated": False,
            "campaign_cursor_authority": cursor_authority,
            "campaign_cursor_source_detail_id": (
                int(durable_cursor_source["db_detail_id"])
                if cursor_source is not None
                else None
            ),
        }

    if state != "STOPPED":
        raise RuntimeError(
            f"surviving PHOTONS producer is in non-adoptable campaign state {state!r}"
        )
    if campaign and campaign != durable_campaign:
        raise RuntimeError(
            "stopped surviving PHOTONS producer retains a different campaign "
            f"identity: producer={campaign!r} durable={durable_campaign!r}"
        )

    adopted_at = _utc_now_z()
    with open_db() as conn:
        cur = conn.cursor()
        cur.execute(
            """
            UPDATE campaign_master
            SET active = false,
                payload = payload || jsonb_build_object(
                    'stopped_at', to_jsonb(%s::text),
                    'producer_state_adopted_at', to_jsonb(%s::text),
                    'producer_state_adoption', to_jsonb(%s::text)
                )
            WHERE id = %s
              AND campaign_type = %s
              AND campaign = %s
              AND active = true
            """,
            (
                adopted_at,
                adopted_at,
                "SURVIVING_PRODUCER_STOPPED",
                int(active_master["campaign_id"]),
                CAMPAIGN_TYPE_LANTERN,
                durable_campaign,
            ),
        )
        if cur.rowcount != 1:
            raise RuntimeError(
                "surviving PHOTONS STOPPED adoption did not retire exactly one "
                "active LANTERN campaign master"
            )

    with _campaign_lock:
        _active_campaign = None
        _closing_campaigns = []

    return {
        "state": "STOPPED",
        "campaign": durable_campaign,
        "active_master": False,
        "master_mutated": True,
        "adopted_at_utc": adopted_at,
    }


def _startup_finish_pending_recovery_proof(
    *,
    active_master: Optional[Dict[str, Any]],
    source: Optional[Dict[str, Any]],
    recovery_report: Dict[str, Any],
    broad_report: Dict[str, Any],
    skipped: List[Dict[str, Any]],
    rows_scanned: int,
) -> Dict[str, Any]:
    """Finish a previously committed restore; this is not producer reuse."""

    if not bool(recovery_report.get("proof_pending")):
        raise RuntimeError("pending PHOTONS recovery-proof continuation is not pending")
    if source is None:
        raise RuntimeError("pending PHOTONS recovery proof has no durable source")

    broad = _fetch_teensy_photons_report()
    floor = _validate_live_teensy_against_durable_source(recovery_report, source)
    generation = int(recovery_report["generation"])
    expected = {
        "mode": "FIRMWARE_PENDING_PROOF",
        "generation": generation,
        "source_sequence": int(recovery_report["source_sequence"]),
        "source_reset_count": int(recovery_report["source_reset_count"]),
        "source_update_count": int(recovery_report["source_update_count"]),
        "source_lap_count": int(recovery_report["source_lap_count"]),
        "source_total_lap_gnss_ns": int(
            recovery_report["source_total_lap_gnss_ns"]
        ),
        "source_custody_lap_count": int(
            recovery_report["source_custody_lap_count"]
        ),
        "source_custody_total_lap_gnss_ns": int(
            recovery_report["source_custody_total_lap_gnss_ns"]
        ),
    }
    _arm_recovery_proof(expected)

    if bool(recovery_report.get("proof_advanced_published")):
        durable = _find_durable_firmware_proof(
            generation=generation,
            sequence=int(recovery_report["proof_sequence"]),
            update_count=int(recovery_report["proof_update_count"]),
        )
        if durable is not None:
            _note_recovery_proof_persisted(
                durable["canonical"], int(durable["detail_id"])
            )

    preserved = _fragment_queue.qsize()
    if preserved:
        logging.info(
            "📥 [photons/recovery] preserving %d queued PHOTONS_FRAGMENT rows "
            "while completing prior restore proof",
            preserved,
        )
    campaign_adoption = _adopt_live_lantern_state(
        active_master,
        live_report=broad,
        durable_cursor_source=live_campaign_cursor(source),
    )
    _start_workers()
    proof = _wait_for_recovery_proof()
    recovery_receipt = _record_photons_recovery_receipt(
        proof=proof,
        recovery_mode="PENDING_RESTORE_PROOF",
        generation=generation,
        source=None,
        source_identity=recovery_report,
        source_checkpoint=None,
        history=None,
        producer_mutated=True,
    )
    _acknowledge_recovery_proof(proof)
    ppb_live_refresh = _complete_live_checkpoint()

    if campaign_adoption["active_master"]:
        _mark_active_campaign_recovered(
            active_master,
            mode="PENDING_RESTORE_PROOF",
            generation=generation,
            source=source,
            proof=proof,
        )

    result = {
        "mode": "PENDING_RESTORE_PROOF",
        "generation": generation,
        "source_detail_id": int(source["db_detail_id"]),
        "source_rows_scanned": rows_scanned,
        "damaged_rows_skipped": copy.deepcopy(skipped),
        "ingress_rows_preserved_at_worker_start": preserved,
        "live_floor": floor,
        "proof": proof,
        "recovery_receipt": copy.deepcopy(recovery_receipt),
        "ppb_live_refresh": ppb_live_refresh,
        "campaign_adoption": campaign_adoption,
        "producer_reuse": False,
        "producer_mutated": True,
        "producer_mutation": "RECOVERY_PROOF_ACK_ONLY",
    }
    _recovery_status_set("COMPLETE", **result)
    return result


def _startup_held_restore(
    *,
    active_master: Optional[Dict[str, Any]],
    source: Dict[str, Any],
    literal_history: Dict[str, Any],
    skipped: List[Dict[str, Any]],
    rows_scanned: int,
) -> Dict[str, Any]:
    global _recovery_restore_count
    global _recovery_partial_history_restore_count
    generation = _new_recovery_generation()
    history_truncated = bool(literal_history.get("history_truncated"))

    # RECOVERY_COMMIT is the complete dead-producer desired-state cutover.  If a
    # durable active LANTERN exists, its firmware state must already be inside the
    # same producer restore image; a later recovery-specific START is forbidden.
    campaign_restore = source.get("campaign_restore")
    restore_args = source.get("restore_args")
    if not isinstance(restore_args, dict):
        raise RuntimeError("PHOTONS held restore source lacks producer restore_args")
    if active_master is not None:
        if not isinstance(campaign_restore, dict):
            raise RuntimeError(
                "active LANTERN is absent from PHOTONS RECOVERY_COMMIT desired state"
            )
        if restore_args.get("campaign_active") is not True:
            raise RuntimeError(
                "active LANTERN restore source does not set campaign_active=true"
            )
        if str(restore_args.get("campaign") or "") != str(active_master["campaign"]):
            raise RuntimeError(
                "PHOTONS RECOVERY_COMMIT campaign identity disagrees with active master"
            )
    elif campaign_restore is not None or restore_args.get("campaign_active") is not False:
        raise RuntimeError(
            "PHOTONS held restore carries campaign state without an active LANTERN master"
        )
    # HELD_RESTORE replaces physical ancestry rather than pretending the Pi saw
    # every firmware publication during restart/reacquisition.  The first
    # post-restore campaign row may therefore be a lawful forward splice from
    # the durable public_count.  _validate_firmware_campaign() independently
    # proves that the row still closes exactly against sequence-start_after.
    _rehydrate_pi_campaign(
        active_master,
        source=source,
        live_report=None,
        allow_first_public_count_splice=True,
    )
    drained = _retire_fragment_queue_via_owner("HELD_RESTORE")
    expected = {
        "mode": "HELD_RESTORE",
        "generation": generation,
        "source_sequence": int(source["sequence"]),
        "source_reset_count": int(source["reset_count"]),
        "source_update_count": int(source["update_count"]),
        "source_lap_count": int(source["lap_count"]),
        "source_total_lap_gnss_ns": int(source["total_lap_gnss_ns"]),
        "source_custody_lap_count": int(source["custody_lap_count"]),
        "source_custody_total_lap_gnss_ns": int(
            source["custody_total_lap_gnss_ns"]
        ),
        "exact_sequence": int(source["sequence"]) + 1,
        "exact_update_count": int(source["update_count"]) + 1,
    }
    _arm_recovery_proof(expected)
    _recovery_status_set(
        "STAGING_HELD_RESTORE",
        mode="HELD_RESTORE",
        generation=generation,
        source_detail_id=int(source["db_detail_id"]),
        source_sequence=int(source["sequence"]),
        source_update_count=int(source["update_count"]),
        damaged_rows_skipped=copy.deepcopy(skipped),
        source_rows_scanned=rows_scanned,
        ingress_rows_drained=drained,
        ppb_restore_authority={
            "schema": literal_history.get("schema"),
            "authority": literal_history.get("authority"),
            "history_scope": literal_history.get("history_scope"),
            "history_truncated": history_truncated,
            "source_db_detail_id": literal_history.get("source_db_detail_id"),
            "source_update_count": literal_history.get("source_update_count"),
            "checkpoint_status": literal_history.get("checkpoint_status"),
            "checkpoint_seed_source": literal_history.get("checkpoint_seed_source"),
            "gap_count": literal_history.get("gap_count"),
            "source_expected_second_count": literal_history.get(
                "source_expected_second_count"
            ),
            "source_expected_minute_count": literal_history.get(
                "source_expected_minute_count"
            ),
            "staged_second_count": len(literal_history.get("second_history") or []),
            "staged_minute_count": len(literal_history.get("minute_history") or []),
            "surrendered_second_endpoints": literal_history.get(
                "surrendered_second_endpoints"
            ),
            "surrendered_minute_endpoints": literal_history.get(
                "surrendered_minute_endpoints"
            ),
            "second_origin_promoted": literal_history.get("second_origin_promoted"),
            "minute_origin_promoted": literal_history.get("minute_origin_promoted"),
            "second_current_promoted": literal_history.get("second_current_promoted"),
            "minute_current_promoted": literal_history.get("minute_current_promoted"),
        },
        exact_successor={
            "sequence": int(source["sequence"]) + 1,
            "update_count": int(source["update_count"]) + 1,
        },
    )
    _checkpoint_store.begin_restore(source, generation)
    try:
        staged = _stage_recovery_history(generation=generation, history=literal_history)
        commit_args = copy.deepcopy(restore_args)
        commit_args["generation"] = generation
        commit = _send_teensy_recovery_command(
            "RECOVERY_COMMIT",
            args=commit_args,
            accepted_statuses={"recovery_committed"},
        )
        if _require_bool(
            commit.get("publication_started"),
            "PHOTONS.RECOVERY_COMMIT.publication_started",
        ) is not True:
            raise RuntimeError("PHOTONS RECOVERY_COMMIT did not start the heartbeat publisher")
        if _require_bool(
            commit.get("race_engine_active"),
            "PHOTONS.RECOVERY_COMMIT.race_engine_active",
        ) is not False:
            raise RuntimeError("PHOTONS RECOVERY_COMMIT unexpectedly started the race engine")
    except Exception:
        _best_effort_recovery_abort()
        raise

    # RECOVERY_COMMIT is the producer-side cutover.  If the durable source held
    # only a literal suffix, firmware now owns exactly that shorter bounded ring.
    # Mirror the installed geometry before releasing queued N+1 testimony to the
    # workers; otherwise Pi would still expect unseen entries from the dead
    # producer and would manufacture another observation-gap diagnosis.
    checkpoint_after_commit = _adopt_held_restore_checkpoint_runtime(
        source=source,
        literal_history=literal_history,
    )
    if _runtime_recovery_hold.is_set():
        _runtime_recovery_hold.clear()
        logging.info(
            "♻️ [photons/ambient restore] producer cutover committed; releasing "
            "new-lifetime PHOTONS_FRAGMENT testimony for exact N+1 proof"
        )
    if history_truncated:
        logging.warning(
            "🧾 [photons/recovery] held restore preserved exact aggregate ancestry "
            "while surrendering unseen Better-Buckets history: source_detail=%d "
            "staged_second=%d/%d staged_minute=%d/%d surrendered_second=%d "
            "surrendered_minute=%d promoted(origin_second=%s origin_minute=%s "
            "current_second=%s current_minute=%s)",
            int(source["db_detail_id"]),
            int(literal_history.get("staged_second_count") or 0),
            int(literal_history.get("source_expected_second_count") or 0),
            int(literal_history.get("staged_minute_count") or 0),
            int(literal_history.get("source_expected_minute_count") or 0),
            int(literal_history.get("surrendered_second_endpoints") or 0),
            int(literal_history.get("surrendered_minute_endpoints") or 0),
            bool(literal_history.get("second_origin_promoted")),
            bool(literal_history.get("minute_origin_promoted")),
            bool(literal_history.get("second_current_promoted")),
            bool(literal_history.get("minute_current_promoted")),
        )

    _start_workers()
    _recovery_status_set(
        "WAITING_FOR_DURABLE_PROOF",
        mode="HELD_RESTORE",
        generation=generation,
        source_detail_id=int(source["db_detail_id"]),
        staged=staged,
        firmware_commit=commit,
        ppb_history_scope=literal_history.get("history_scope"),
        ppb_history_truncated=history_truncated,
        ppb_checkpoint_after_commit=checkpoint_after_commit,
    )
    proof = _wait_for_recovery_proof()
    recovery_receipt = _record_photons_recovery_receipt(
        proof=proof,
        recovery_mode="HELD_RESTORE",
        generation=generation,
        source=source,
        source_checkpoint=source.get("ppb_restore_checkpoint"),
        history=literal_history,
        producer_mutated=True,
    )
    _acknowledge_recovery_proof(proof)
    _mark_active_campaign_recovered(
        active_master,
        mode="HELD_RESTORE",
        generation=generation,
        source=source,
        proof=proof,
    )
    campaign_restored_in_commit = bool(active_master is not None)
    with _state_lock:
        _recovery_restore_count += 1
        if history_truncated:
            _recovery_partial_history_restore_count += 1
    result = {
        "mode": "HELD_RESTORE",
        "generation": generation,
        "source_detail_id": int(source["db_detail_id"]),
        "source_sequence": int(source["sequence"]),
        "source_update_count": int(source["update_count"]),
        "pending_seed_dropped": int(source["pending_seed_dropped"]),
        "ppb_restore_authority": "DURABLE_LITERAL_CHECKPOINT",
        "ppb_history_scope": literal_history.get("history_scope"),
        "ppb_history_truncated": history_truncated,
        "surrendered_second_endpoints": int(
            literal_history.get("surrendered_second_endpoints") or 0
        ),
        "surrendered_minute_endpoints": int(
            literal_history.get("surrendered_minute_endpoints") or 0
        ),
        "proof_contract": "EXACT_SOURCE_N_PLUS_1",
        "proof": proof,
        "recovery_receipt": copy.deepcopy(recovery_receipt),
        "campaign_restored_in_commit": campaign_restored_in_commit,
        "staged": staged,
        "producer_mutated": True,
    }
    _recovery_status_set("COMPLETE", **result)
    return result



def _startup_cold_start(
    *,
    active_master: Optional[Dict[str, Any]],
    rows_seen: int,
    source_epoch_migration: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Create a fresh producer epoch without inventing continuity across sources."""
    global _recovery_cold_start_count
    global _ppb_checkpoint_runtime

    migration = copy.deepcopy(source_epoch_migration)
    if rows_seen != 0 and not isinstance(migration, dict):
        raise RuntimeError("cold PHOTONS start was requested despite durable LANTERN rows")
    if isinstance(migration, dict):
        if active_master is not None:
            raise RuntimeError("PHOTONS cold-start epoch cutover requires LANTERN STOPPED")
        if migration.get("to_source") != "PD200T_REAL_RACE":
            raise RuntimeError("unsupported PHOTONS cold-start epoch target")
        if int(migration.get("historical_detail_rows_preserved") or 0) != int(rows_seen):
            raise RuntimeError("PHOTONS cold-start epoch row accounting changed")

    generation = _new_recovery_generation()
    _rehydrate_pi_campaign(
        None,
        source=None,
        live_report=None,
        allow_first_public_count_splice=False,
    )
    drained = _retire_fragment_queue_via_owner("COLD_START")
    # The authorized fresh epoch reuses reset/update identities from zero. Drop
    # the previous epoch's Pi ledger before firmware can publish its first row.
    _analysis.reset()
    with _ppb_checkpoint_lock:
        _ppb_checkpoint_runtime = _ppb_checkpoint_new_runtime(reason="COLD_START")
    _arm_recovery_proof({
        "mode": "COLD_START",
        "generation": generation,
        "source_epoch_migration": migration,
    })
    _recovery_status_set(
        "COLD_STARTING",
        mode="COLD_START",
        generation=generation,
        ingress_rows_drained=drained,
        source_epoch_migration=migration,
    )
    cold = _send_teensy_recovery_command(
        "RECOVERY_COLD_START",
        args={"generation": generation},
        accepted_statuses={"recovery_cold_start_committed"},
    )
    if _require_bool(
        cold.get("publication_started"),
        "PHOTONS.RECOVERY_COLD_START.publication_started",
    ) is not True:
        raise RuntimeError("PHOTONS RECOVERY_COLD_START did not start the heartbeat publisher")
    if _require_bool(
        cold.get("race_engine_active"),
        "PHOTONS.RECOVERY_COLD_START.race_engine_active",
    ) is not False:
        raise RuntimeError("PHOTONS RECOVERY_COLD_START unexpectedly started the race engine")
    if _runtime_recovery_hold.is_set():
        _runtime_recovery_hold.clear()
        logging.info(
            "♻️ [photons/ambient restore] cold producer cutover committed; releasing "
            "new-lifetime PHOTONS_FRAGMENT testimony for first durable proof"
        )
    _start_workers()
    proof = _wait_for_recovery_proof()
    live = _fetch_teensy_photons_report()
    campaign_adoption = _adopt_live_lantern_state(
        active_master,
        live_report=live,
    )

    with _state_lock:
        _recovery_cold_start_count += 1
    result = {
        "mode": "COLD_START",
        "generation": generation,
        "firmware": cold,
        "proof": proof,
        "campaign_adoption": campaign_adoption,
        "source_epoch_migration": migration,
        "producer_mutated": True,
    }
    _recovery_status_set("COMPLETE", **result)
    return result



def _startup_adopt_live_producer(
    *,
    active_master: Optional[Dict[str, Any]],
    source: Optional[Dict[str, Any]],
    live_witness: Dict[str, Any],
    transport_generation: int,
    skipped: List[Dict[str, Any]],
    rows_scanned: int,
) -> Dict[str, Any]:
    """Adopt a survivor without mutation, completing any missing ring custody."""
    global _recovery_live_adopt_count

    if bool(live_witness.get("proof_pending")):
        raise RuntimeError(
            "pending restored-producer proof is not eligible for zero-RPC reuse"
        )
    floor = _require_dict(live_witness.get("floor"), "live PHOTONS floor")
    live_report = _require_dict(
        live_witness.get("campaign_report"), "live PHOTONS campaign report"
    )

    campaign_adoption = _adopt_live_lantern_state(
        active_master,
        live_report=live_report,
        durable_cursor_source=live_campaign_cursor(source),
    )

    expected = {"mode": "LIVE_PRODUCER_ADOPT", **floor}
    _arm_recovery_proof(expected)

    preserved = _fragment_queue.qsize()
    if preserved:
        logging.info(
            "📥 [photons/recovery] preserving %d queued PHOTONS_FRAGMENT rows "
            "during zero-RPC producer adoption",
            preserved,
        )
    _startup_live_adopt_custody_active.set()
    try:
        _start_workers()
        proof = _wait_for_recovery_proof()
        ppb_live_refresh = _complete_live_checkpoint()
    finally:
        _startup_live_adopt_custody_active.clear()

    producer_generation = int(live_witness.get("producer_recovery_generation") or 0)
    recovery_generation = producer_generation or int(transport_generation)
    if campaign_adoption["active_master"]:
        _mark_active_campaign_recovered(
            active_master,
            mode="LIVE_PRODUCER_ADOPT",
            generation=recovery_generation,
            source=source,
            proof=proof,
        )

    with _state_lock:
        _recovery_live_adopt_count += 1
    result = {
        "mode": "LIVE_PRODUCER_ADOPT",
        "generation": recovery_generation,
        "producer_recovery_generation": producer_generation,
        "transport_generation": int(transport_generation),
        "source_detail_id": (
            int(source["db_detail_id"]) if isinstance(source, dict) else None
        ),
        "durable_resurrection_source_available": isinstance(source, dict),
        "source_rows_scanned": rows_scanned,
        "damaged_rows_skipped": copy.deepcopy(skipped),
        "ingress_rows_drained": 0,
        "ingress_rows_preserved_at_worker_start": preserved,
        "live_floor": copy.deepcopy(floor),
        "proof": proof,
        "ppb_live_refresh": ppb_live_refresh,
        "campaign_adoption": campaign_adoption,
        "producer_reuse": True,
        "producer_mutated": False,
        "producer_mutation_commands": [],
        "teensy_rpc_used": (bool(ppb_live_refresh["teensy_rpc_used"])
                            or live_witness.get("source") == "REPORT_RECOVERY"),
        "survival_witness_source": live_witness.get("source", "PHOTONS_FRAGMENT"),
    }
    _recovery_status_set("COMPLETE", **result)
    logging.info(
        "✅ [photons/recovery] surviving producer adopted with complete durable "
        "state: sequence=%s update=%s campaign=%s/%s",
        floor.get("sequence"),
        floor.get("update_count"),
        live_report.get("campaign") or "NONE",
        live_report.get("campaign_state") or "STOPPED",
    )
    return result



def _finish_empty_lantern_campaign_at_startup() -> None:
    """Start an empty database epoch at an ambient boundary of the live producer."""
    report = _fetch_teensy_recovery_report()
    if not report["publication_started"] or report["proof_pending"]:
        return

    deadline = time.monotonic() + PHOTONS_RECOVERY_PROOF_TIMEOUT_S
    requested = None
    while report["campaign_state"] != "STOPPED":
        state, name = report["campaign_state"], report["campaign"]
        if state == "ACTIVE" and name and requested != name:
            logging.warning("[photons/startup] empty LANTERN history; ending orphan campaign %r", name)
            _request_teensy_campaign_command(
                "STOP", accepted_statuses=TEENSY_CAMPAIGN_STOP_ACCEPTED_STATUSES
            )
            requested = name
        elif state not in {"ACTIVE", "START_PENDING", "FLASH_CUT_PENDING", "STOP_PENDING"} or not name:
            raise RuntimeError(f"Unexpected orphan LANTERN state: {state!r}, campaign={name!r}")
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Orphan LANTERN campaign {name!r} did not reach STOPPED")
        time.sleep(PHOTONS_RUNTIME_RECOVERY_POLL_S)
        report = _fetch_teensy_recovery_report()
        if not report["publication_started"] or report["proof_pending"]:
            raise RuntimeError("PHOTONS producer changed during orphan campaign stop")

    if report["campaign"]:
        raise RuntimeError("Stopped PHOTONS producer still reports a campaign name")
    # Before the workers start, startup owns this FIFO. Consume through one
    # verified ambient heartbeat so a delayed final row cannot reach persistence.
    # Subsequent rows stay queued for the ordinary adoption and durable proof.
    boundary = report["fragment_sequence"]
    retired = 0
    while time.monotonic() < deadline:
        try:
            row = _fragment_queue.get(timeout=max(0, deadline - time.monotonic()))
        except queue.Empty:
            break
        retired += 1
        if row["sequence"] > boundary:
            _validate_photons_fragment(row)
            if row.get("campaign") is not None:
                raise RuntimeError("New LANTERN campaign appeared after the empty-history boundary")
            logging.info("[photons/startup] empty LANTERN epoch admitted after ambient "
                         "sequence=%d; retired %d startup rows through this boundary",
                         row["sequence"], retired)
            return
    raise RuntimeError("PHOTONS did not publish an ambient heartbeat after the empty-history boundary")


def _perform_phase5_recovery(
    *,
    transport_generation: Optional[int] = None,
    survival_ingress_barrier_monotonic: Optional[float] = None,
) -> Dict[str, Any]:
    global _recovery_attempt_count
    global _recovery_failure_count

    with _state_lock:
        _recovery_attempt_count += 1
    _recovery_status_set("CLASSIFYING")
    try:
        # Classify the producer using read-only testimony. A live producer must
        # never receive a restore mutation merely because the Pi restarted.
        load_started = time.monotonic()
        saved_state = _read_photons_recovery_config(lock=True)
        empty_domain = ({"domain_empty": False}
                        if saved_state is not None and "canonical" in saved_state else
                        _retire_orphaned_photons_recovery_config_if_domain_empty())
        if empty_domain.get("domain_empty"):
            logging.warning(
                "🧹 [photons/recovery] durable LANTERN domain is empty "
                "(campaign_master=0 campaign_detail=0); retired orphaned config.%s=%s "
                "and classifying startup as a fresh PHOTONS durability epoch",
                PHOTONS_RECOVERY_CONFIG_KEY,
                bool(empty_domain.get("recovery_config_deleted")),
            )

        active_master = _load_active_lantern_master()
        migration = (None if saved_state is not None and "canonical" in saved_state
                     and saved_state["canonical"]["photons"]["stats"]["acquisition_id"] == ACQUISITION_ID
                     else _acquisition_epoch_migration())
        if migration is not None:
            report = _fetch_teensy_recovery_report()
            if (report["publication_started"] or report["staging_active"]
                    or report.get("acquisition_id") != ACQUISITION_ID):
                # Corrected sufficient statistics cannot cross a producer
                # calibration/acquisition change. Require a fresh held producer.
                raise _AcquisitionRestartRequired(
                    "PHOTONS calibration/acquisition changed; flash matching Teensy firmware to establish a new epoch"
                )
            bringup = _fetch_teensy_bringup_report()
            if bringup is None:
                raise RuntimeError("PHOTONS acquisition cutover lacks held-producer bringup testimony")
            _startup_activate_detector_for_heartbeat(bringup)
            if active_master is not None:
                _close_lantern_for_acquisition(active_master, migration)
            logging.warning("[photons/acquisition] new producer calibration/acquisition epoch: %s", migration)
            return _startup_cold_start(
                active_master=None,
                rows_seen=migration["historical_detail_rows_preserved"],
                source_epoch_migration=migration,
            )
        active_detail_present = _active_lantern_has_committed_state(active_master, saved_state)
        require_active_campaign = active_master is not None and active_detail_present
        snapshot, skipped, rows_scanned, empty_heartbeat_epoch = (
            _load_newest_recovery_or_empty_heartbeat(
                active_master=active_master,
                require_active_campaign=require_active_campaign,
                saved_state=saved_state,
            )
        )

        # Exact historical cardinality is irrelevant when the newest authoritative
        # real-race snapshot already exists.  Keep those full scans off the normal
        # restart path; perform them only for the one-time legacy source migration
        # where the preserved-row count itself becomes durable testimony.
        active_detail_count: Optional[int] = None
        total_detail_count: Optional[int] = None
        real_race_detail_count: Optional[int] = None
        if snapshot is None:
            if empty_heartbeat_epoch is None and _current_real_race_has_details():
                raise RuntimeError(
                    "durable PD200T_REAL_RACE history exists but no row satisfies the recovery court: "
                    f"rows_scanned={rows_scanned} skipped={skipped!r}"
                )
            total_detail_count = _count_current_lantern_details()
            if empty_heartbeat_epoch is not None:
                empty_heartbeat_epoch["historical_detail_rows_preserved"] = int(
                    total_detail_count
                )
            active_detail_count = (
                _count_lantern_campaign_details(active_master["campaign"])
                if active_master is not None
                else 0
            )
            real_race_detail_count = (
                1 if empty_heartbeat_epoch is not None else 0
            )
        desired_state = (
            _project_photons_recovery_snapshot(
                snapshot, datetime.now(timezone.utc)
            )
            if snapshot is not None
            else None
        )
        source = (
            desired_state["restore_source"]
            if isinstance(desired_state, dict)
            else None
        )
        source_epoch_migration: Optional[Dict[str, Any]] = None
        legacy_source_migration_required = False
        if (
            snapshot is None
            and empty_heartbeat_epoch is None
            and int(total_detail_count or 0) != 0
        ):
            if active_master is not None:
                raise RuntimeError(
                    "legacy LANTERN campaign is still active during PD200T_REAL_RACE source "
                    "migration; STOP it before deploying the real-race producer"
                )
            legacy_source_migration_required = True

        # Restore the Pi-only stability accumulator from exactly the canonical
        # observation already selected by the producer's Phase-5 recovery court.
        # Its full checkpoint was committed in the SAME campaign_detail row as
        # the one-second measurement, so no independently advancing cursor exists.
        # Old pre-stability rows start with explicitly partial history; never
        # reconstruct or invent unseen measurements during startup.
        _restore_photons_pi_state(snapshot)

        if snapshot is not None:
            # Seed Pi-owned literal custody before either live adoption or held
            # resurrection.  This is local/durable state only; no Teensy command.
            _restore_ppb_checkpoint_runtime(
                snapshot.ppb_restore_checkpoint,
                source_db_detail_id=int(snapshot.source_detail_id),
            )
            elapsed = time.monotonic() - load_started
            log = logging.warning if elapsed >= 5.0 else logging.info
            log("[photons/recovery] Pi checkpoint loaded in %.3fs detail=%d sequence=%d",
                elapsed, snapshot.source_detail_id, snapshot.source_sequence)

        # CLOCKS parity: a healthy surviving producer proves itself through the
        # normal canonical stream.  Only a fragment that physically entered this
        # PHOTONS process after the caller's current transport/session barrier may
        # authorize zero-RPC reuse.  Newborn PHOTONS is intentionally silent, so a
        # bounded timeout simply falls through to the existing firmware court.
        if (
            transport_generation is not None
            and survival_ingress_barrier_monotonic is not None
        ):
            if (empty_domain["domain_empty"] and active_master is None
                    and total_detail_count == 0 and not _state_worker_started.is_set()):
                _finish_empty_lantern_campaign_at_startup()
            live_fragment, live_age_s, live_received_utc = (
                _wait_for_current_session_photons_fragment(
                    ingress_barrier_monotonic=float(
                        survival_ingress_barrier_monotonic
                    )
                )
            )
            if live_fragment is not None:
                try:
                    live_witness = _live_fragment_recovery_witness(
                        live_fragment,
                        source=source,
                        active_master=active_master,
                        active_detail_present=bool(active_detail_present),
                    )
                except Exception as exc:
                    logging.info(
                        "🧭 [photons/recovery] current-session PHOTONS_FRAGMENT did "
                        "not prove durable producer continuity; entering firmware "
                        "recovery court: %s",
                        exc,
                    )
                else:
                    if not live_witness.get("proof_pending"):
                        classification = {
                            "active_campaign": (
                                active_master["campaign"] if active_master else None
                            ),
                            "active_campaign_detail_present": bool(active_detail_present),
                            "historical_count_scan_performed": snapshot is None,
                            "active_campaign_detail_count": active_detail_count,
                            "total_detail_count": total_detail_count,
                            "real_race_detail_count": real_race_detail_count,
                            "source_epoch_migration": None,
                            "source_detail_id": (
                                int(snapshot.source_detail_id)
                                if snapshot is not None
                                else (
                                    int(empty_heartbeat_epoch["detail_id"])
                                    if empty_heartbeat_epoch is not None
                                    else None
                                )
                            ),
                            "desired_state_schema": (
                                desired_state.get("schema")
                                if isinstance(desired_state, dict)
                                else None
                            ),
                            "time_translation": (
                                desired_state.get("time_translation")
                                if isinstance(desired_state, dict)
                                else None
                            ),
                            "source_welford_grand_ratio_diagnostic": (
                                copy.deepcopy(source.get("welford_grand_ratio_diagnostic"))
                                if isinstance(source, dict)
                                else None
                            ),
                            "damaged_rows_skipped": copy.deepcopy(skipped),
                            "rows_scanned": rows_scanned,
                            "teensy_publication_started": True,
                            "teensy_race_engine_active": bool(
                                live_witness.get("race_engine_active")
                            ),
                            "survival_witness_source": "PHOTONS_FRAGMENT",
                            "survival_witness_received_at_utc": live_received_utc,
                            "survival_witness_age_s": (
                                None
                                if live_age_s is None
                                else round(float(live_age_s), 3)
                            ),
                            "teensy_rpc_used": False,
                        }
                        _recovery_status_set("CLASSIFIED", **classification)
                        return _startup_adopt_live_producer(
                            active_master=active_master,
                            source=source,
                            live_witness=live_witness,
                            transport_generation=int(transport_generation),
                            skipped=skipped,
                            rows_scanned=rows_scanned,
                        )
                    logging.info(
                        "🧭 [photons/recovery] current-session PHOTONS_FRAGMENT "
                        "shows an incomplete recovery proof; healthy zero-RPC "
                        "adoption is unavailable and the firmware recovery court owns it"
                    )
            else:
                logging.info(
                    "🧭 [photons/recovery] no current-session PHOTONS_FRAGMENT arrived "
                    "within %.1fs; newborn/held producer remains possible, entering "
                    "firmware recovery court",
                    float(PHOTONS_SURVIVAL_FRAGMENT_TIMEOUT_S),
                )

        # No current-session canonical descendant proved a healthy producer.  The
        # existing REPORT_RECOVERY path now classifies only the held/newborn,
        # pending-proof, or otherwise ambiguous cases.
        detector_activation: Optional[Dict[str, Any]] = None
        report = _fetch_teensy_recovery_report()
        if not report["publication_started"]:
            if report["staging_active"]:
                _best_effort_recovery_abort()
                report = _fetch_teensy_recovery_report()
            if report["staging_active"]:
                raise RuntimeError("Teensy PHOTONS recovery staging remains active")

            # Detector activation is boot-local physical custody. Every held
            # producer resurrection path (HELD_RESTORE or COLD_START) requires
            # that lane to be live before recovery mutates producer state. Prove
            # the compact commissioning envelope first; never infer safety from
            # the recovery report alone.
            bringup = _fetch_teensy_bringup_report()
            if bringup is None:
                raise RuntimeError(
                    f"held PHOTONS producer lacks {PHOTONS_BRINGUP_SCHEMA} before recovery"
                )
            detector_activation = _startup_activate_detector_for_heartbeat(bringup)
            logging.info(
                "[photons/recovery] held producer detector prerequisite proved: "
                "changed=%s active=%s laser_mod_level=%s active_high=%s",
                bool(detector_activation.get("changed")),
                bool(detector_activation.get("interrupt_active")),
                detector_activation.get("laser_mod_level"),
                detector_activation.get("laser_mod_active_high"),
            )

            # The read-only court plus explicit detector proof now establish the
            # held-producer prerequisite envelope for RECOVERY_BEGIN or
            # RECOVERY_COLD_START. Refresh testimony after detector activation.
            report = _fetch_teensy_recovery_report()

        if report["staging_active"]:
            raise RuntimeError("Teensy PHOTONS recovery staging remains active")

        # Broad PHOTONS.REPORT is not part of held/newborn classification.
        # REPORT_RECOVERY has already proved publication is stopped, and a durable
        # source can proceed directly into HELD_RESTORE without constructing the
        # large operational report on the Teensy.  Keep the broad report only for
        # branches that still require its live campaign/race-engine testimony.
        broad_preflight: Optional[Dict[str, Any]] = None
        if report["publication_started"] or legacy_source_migration_required:
            broad_preflight = _fetch_teensy_photons_report()

        if legacy_source_migration_required:
            if report["publication_started"] and report["restored"]:
                raise RuntimeError(
                    "live PD200T_REAL_RACE producer carries restored legacy PHOTONS ancestry; "
                    "reboot the Teensy before source-epoch migration"
                )
            source_epoch_migration = _retire_legacy_recovery_for_real_race_epoch(
                legacy_detail_count=int(total_detail_count or 0)
            )

        classification = {
            "active_campaign": active_master["campaign"] if active_master else None,
            "active_campaign_detail_present": bool(active_detail_present),
            "historical_count_scan_performed": snapshot is None,
            "active_campaign_detail_count": active_detail_count,
            "total_detail_count": total_detail_count,
            "real_race_detail_count": real_race_detail_count,
            "source_epoch_migration": copy.deepcopy(source_epoch_migration),
            "empty_heartbeat_epoch": copy.deepcopy(empty_heartbeat_epoch),
            "source_detail_id": (
                int(snapshot.source_detail_id) if snapshot is not None else None
            ),
            "desired_state_schema": (
                desired_state.get("schema") if isinstance(desired_state, dict) else None
            ),
            "time_translation": (
                desired_state.get("time_translation")
                if isinstance(desired_state, dict)
                else None
            ),
            "source_welford_grand_ratio_diagnostic": (
                copy.deepcopy(source.get("welford_grand_ratio_diagnostic"))
                if source is not None
                else None
            ),
            "damaged_rows_skipped": copy.deepcopy(skipped),
            "rows_scanned": rows_scanned,
            "teensy_publication_started": bool(report["publication_started"]),
            "teensy_race_engine_active": (
                bool(broad_preflight["race_engine_active"])
                if isinstance(broad_preflight, dict)
                else None
            ),
            "broad_preflight_used": isinstance(broad_preflight, dict),
            "detector_activation": copy.deepcopy(detector_activation),
        }
        _recovery_status_set("CLASSIFIED", **classification)

        if report["publication_started"] and report["proof_pending"]:
            if not isinstance(broad_preflight, dict):
                raise RuntimeError("live pending PHOTONS recovery lacks broad preflight testimony")
            return _startup_finish_pending_recovery_proof(
                active_master=active_master,
                source=source,
                recovery_report=report,
                broad_report=broad_preflight,
                skipped=skipped,
                rows_scanned=rows_scanned,
            )
        if report["publication_started"]:
            if not isinstance(broad_preflight, dict):
                raise RuntimeError("live PHOTONS recovery lacks broad preflight testimony")
            # The report fallback uses the same non-mutating adoption contract
            # as a current-session fragment; do not call it with retired keywords.
            witness = {
                "floor": _validate_live_teensy_against_durable_source(report, source),
                "campaign_report": broad_preflight,
                "proof_pending": False,
                "producer_recovery_generation": report["generation"],
                "source": "REPORT_RECOVERY",
            }
            return _startup_adopt_live_producer(
                active_master=active_master, source=source, live_witness=witness,
                transport_generation=int(transport_generation or _runtime_teensy_rpc_generation() or 0),
                skipped=skipped, rows_scanned=rows_scanned,
            )
        if source is None:
            return _startup_cold_start(
                active_master=active_master,
                rows_seen=int(total_detail_count or 0),
                source_epoch_migration=(
                    source_epoch_migration
                    if source_epoch_migration is not None
                    else empty_heartbeat_epoch
                ),
            )
        literal_history = _literal_recovery_history_from_source(source)
        return _startup_held_restore(
            active_master=active_master,
            source=source,
            literal_history=literal_history,
            skipped=skipped,
            rows_scanned=rows_scanned,
        )
    except _AcquisitionRestartRequired:
        # Expected deployment boundary; the startup owner waits and reclassifies.
        # Do not count this as corrupt durable history or a scientific failure.
        raise
    except Exception as exc:
        with _state_lock:
            _recovery_failure_count += 1
        _recovery_status_set("FAILED", error=str(exc))
        logging.exception("💥 [photons] Phase 5 durable recovery failed")
        raise


# ---------------------------------------------------------------------
# LANTERN campaign decoration + campaign_master read model
# ---------------------------------------------------------------------

def _latest_canonical_photons_snapshot() -> Dict[str, Any]:
    """Return the latest canonical PHOTONS observation or fail campaign admission."""
    with _state_lock:
        photons = copy.deepcopy(_latest_photons)
    if not isinstance(photons, dict):
        raise RuntimeError("PHOTONS canonical heartbeat is not available yet")
    if photons.get("schema") != PHOTONS_SCHEMA:
        raise RuntimeError(
            f"latest PHOTONS heartbeat has unexpected schema {photons.get('schema')!r}"
        )
    return photons


def _campaign_public_decoration(window: Dict[str, Any]) -> Dict[str, Any]:
    """Return Pi-owned durable identity/provenance for one LANTERN lifecycle."""
    out: Dict[str, Any] = {
        "schema": LANTERN_CAMPAIGN_SCHEMA,
        "campaign_type": CAMPAIGN_TYPE_LANTERN,
        "campaign": window["campaign"],
        "campaign_id": int(window["campaign_id"]),
        "started_at": window["started_at"],
        "lap_bookend_window": window.get("lap_bookend_window", "60_sec"),
        "mean_lap_ns": window.get("mean_lap_ns"),
    }
    if window.get("stopped_at"):
        out["stopped_at"] = str(window["stopped_at"])
    for key in ("start_lap_ns", "start_altitude_m", "end_lap_ns", "end_altitude_m",
                "temperature_monitor", "raw_start_lap_ns", "nor12r_adjustment_fs",
                "lap_model", "nor13b_population", "nor14_pin", "nor14_population", "nor14_start"):
        if key in window:
            out[key] = window[key]
    start_after = window.get("start_after_sequence")
    if start_after is not None:
        out["start_after_sequence"] = int(start_after)
    stop_after = window.get("stop_after_sequence")
    if stop_after is not None:
        out["stop_after_sequence"] = int(stop_after)
    flash_cut_from = window.get("flash_cut_from")
    if flash_cut_from:
        out["flash_cut_from"] = str(flash_cut_from)
    restart_gap = window.get("restart_public_count_gap")
    if restart_gap is not None:
        out["restart_public_count_gap"] = int(restart_gap)
    observation_gap = window.get("public_count_observation_gap")
    if observation_gap is not None:
        out["public_count_observation_gap"] = int(observation_gap)
    return out


def _campaign_decoration_from_firmware(
    firmware_campaign: Dict[str, Any],
    checkpoint: Dict[str, Any],
    photons: Payload,
) -> Dict[str, Any]:
    """Merge Teensy-authored boundary/science with Pi-owned durable provenance."""
    global _closing_campaigns

    name = str(firmware_campaign["campaign"])
    start_after = int(firmware_campaign["start_after_sequence"])
    public_count = int(firmware_campaign["public_count"])
    final = bool(firmware_campaign["final"])

    with _campaign_lock:
        window: Optional[Dict[str, Any]] = None
        if _active_campaign is not None and _active_campaign.get("campaign") == name:
            window = _active_campaign
        if window is None:
            for candidate in _closing_campaigns:
                if candidate.get("campaign") == name:
                    window = candidate
                    break
        if window is None:
            raise ValueError(
                f"Teensy published LANTERN campaign {name!r} with no Pi lifecycle owner"
            )

        known_start_after = window.get("start_after_sequence")
        if known_start_after is None:
            window["start_after_sequence"] = start_after
        elif int(known_start_after) != start_after:
            raise ValueError(
                "Pi/Teensy LANTERN START boundary mismatch: "
                f"pi={known_start_after} teensy={start_after} campaign={name!r}"
            )

        previous_public_count = int(window.get("firmware_public_count") or 0)
        splice_pending = bool(window.get("restart_public_count_splice_pending"))
        if public_count <= previous_public_count:
            raise ValueError(
                "PHOTONS campaign public-count failed to advance: "
                f"previous={previous_public_count} current={public_count} campaign={name!r}"
            )

        public_gap = public_count - previous_public_count - 1
        window.pop("public_count_observation_gap", None)
        if public_gap > 0:
            if splice_pending:
                window["restart_public_count_gap"] = public_gap
            else:
                # The firmware boundary court already proved public_count ==
                # sequence-start_after_sequence.  A forward jump therefore means
                # Pi did not receive one or more physical campaign rows; preserve
                # that missing testimony as an explicit observation gap instead of
                # rejecting every descendant forever.
                window["public_count_observation_gap"] = public_gap
        if splice_pending:
            window.pop("restart_public_count_splice_pending", None)
        window["firmware_public_count"] = public_count

        bookend_window = window.get("lap_bookend_window", "60_sec")
        if "start_lap_ns" not in window:
            # START commits on the preceding private (or old campaign's final)
            # row. Use that observation even across a subsequent STATS_RESET.
            with _state_lock:
                predecessor = _latest_photons or {}
            is_q = window.get("lap_model") in nor12r.PAIRED_MODELS
            prior = predecessor.get("nor12r", {})
            same_axis = (prior.get("model") == window.get("lap_model")
                         and (prior.get("policy") == nor12r.RISE_ONLY) == _uses_rise_only(window))
            if predecessor.get("sequence") == start_after:
                window["start_lap_ns"] = _lap_bookend(predecessor, bookend_window)
                window["raw_start_lap_ns"] = _lap_bookend(predecessor, bookend_window, raw=True)
                if is_q:
                    # A hot cut between q and HIGH1 cannot share an anchor.
                    window["nor14_start"] = (prior["lap_buckets"].get(bookend_window)
                                             if same_axis and prior.get("schema") == nor12r.Q_SCHEMA else None)
                window["start_altitude_m"] = predecessor["gnss"].get("altitude_m")
                if "temperature_monitor" in window:
                    monitor = window["temperature_monitor"]
                    monitor["start_c"] = (_instantaneous_pd(predecessor)
                                          if monitor.get("source") == OPTICAL_TEMPERATURE_SOURCE
                                          else _instantaneous_rtd(predecessor))
            else:
                # A delayed first public row may still have both exact anchors.
                boundary_update = checkpoint["update_count"] - public_count
                window["raw_start_lap_ns"] = _missed_start_lap(
                    checkpoint, boundary_update, bookend_window
                )
                window["start_lap_ns"] = window["raw_start_lap_ns"]
                same_epoch = ("nor12r" in predecessor and predecessor["photons"]["stats"]["reset_count"]
                              == photons["photons"]["stats"]["reset_count"])
                if is_q:
                    window["nor14_start"] = None
                    if same_axis and same_epoch and _analysis.lap_scatter.is_q:
                        window["nor14_start"] = _missed_start_lap(
                            checkpoint, boundary_update, bookend_window, _analysis.lap_scatter,
                            q_bookend=True)
                elif window.get("lap_model") != nor12r.RAW_MODEL and same_epoch:
                    window["start_lap_ns"] = _missed_start_lap(
                        checkpoint, boundary_update, bookend_window, _analysis.lap_scatter
                    )
                elif window.get("lap_model") == "NOR13-B":
                    window["start_lap_ns"] = None  # No B prefix at this cut; never substitute RAW.
                window["start_altitude_m"] = None
            if is_q:
                window["start_lap_ns"] = (window["nor14_start"] or {}).get("mean_lap_ns")
            if (window.get("lap_model") == "NOR13-B"
                    and predecessor.get("nor12r", {}).get("model") != "NOR13-B"):
                window["start_lap_ns"] = None  # Never anchor B to a prior model across a gap.

        if "temperature_monitor" in window:
            window["temperature_monitor"] = next_campaign_temperature(
                window["temperature_monitor"], _campaign_temperature_observation(
                    window["temperature_monitor"], photons["temperature_monitor"])
            )

        if final:
            stop_after = int(firmware_campaign["stop_after_sequence"])
            window["stop_after_sequence"] = stop_after
            window["end_lap_ns"] = _lap_bookend(photons, bookend_window)
            window["end_altitude_m"] = photons["gnss"].get("altitude_m")
            window["firmware_final_seen"] = True

        # The firmware divides the campaign's total flight time by its accepted race count.
        window["mean_lap_ns"] = firmware_campaign["stats"].get("mean_lap_ns")
        out = _campaign_public_decoration(window)
        out["source_schema"] = firmware_campaign["schema"]
        out["public_count"] = public_count
        out["final"] = final
        out["stats"] = copy.deepcopy(firmware_campaign.get("stats") or {})
        window.pop("public_count_observation_gap", None)

        if final:
            closing_id = int(window["campaign_id"])
            _closing_campaigns = [
                candidate
                for candidate in _closing_campaigns
                if int(candidate["campaign_id"]) != closing_id
            ]

        return out


def _q_campaign_population(campaign, lap):
    """Accumulate only observed pairs. Keep both integer totals across recovery."""
    old = campaign.get("nor14_population", {})
    applied = lap["source"] == "APPLIED"
    n = lap["n"]
    value = n * round(lap["lap_ns"] * 1_000_000) if n else 0
    count = old.get("sample_count", 0) + n
    total = old.get("sum_fs", 0) + value
    pure = old.get("applied_sample_count", 0) + (n if applied else 0)
    pure_total = old.get("applied_sum_fs", 0) + (value if applied else 0)
    seconds = {key: old.get(key, 0) for key in
               ("applied_seconds", "interpolated_seconds", "clamped_seconds", "provisional_seconds",
                "fixed_seconds", "unavailable_seconds")}
    seconds[lap["source"].lower() + "_seconds"] += 1
    return {
        "sample_count": count, "sum_fs": total, "span_seconds": campaign["public_count"],
        "mean_lap_ns": total / (1_000_000 * count) if count else None,
        "applied_sample_count": pure, "applied_sum_fs": pure_total,
        "applied_revision": (campaign.get("nor14_pin") or {}).get("revision") if pure else None,
        "applied_mean_lap_ns": pure_total / (1_000_000 * pure) if pure else None,
        **seconds, "missing_seconds": campaign["public_count"] - sum(seconds.values()),
    }


def _finish_nor12r_campaign(row):
    """One race-weighted Pi population, independent of instrument STATS_RESET."""
    campaign = row["campaign"]
    raw = campaign["stats"]
    campaign.setdefault("raw_start_lap_ns", campaign.get("start_lap_ns"))
    if row["nor12r"]["schema"] == nor12r.RAW_SCHEMA:
        # The producer already supplied the race-weighted mean and bookends.
        # Do not reconstruct missed observations or accumulate a Pi offset.
        if campaign["final"]:
            campaign["raw_end_lap_ns"] = campaign["end_lap_ns"]
        return
    if row["nor12r"]["schema"] == nor12r.Q_SCHEMA:
        key = "nor14_population"
        campaign[key] = _q_campaign_population(campaign, row["nor12r"])
        campaign["mean_lap_ns"] = campaign[key]["mean_lap_ns"]
        campaign["raw_mean_lap_ns"] = raw.get("mean_lap_ns")
        campaign["nor14_latest"] = row["nor12r"]["lap_buckets"].get(campaign["lap_bookend_window"])
        if campaign["final"]:
            campaign["nor14_end"] = campaign["nor14_latest"]
    elif row["nor12r"]["schema"] == nor12r.B_SCHEMA:
        # Missing crossings and missed Pi seconds stay in the firmware record
        # only. Use the same femtosecond quantization as B's rolling means.
        prior = campaign.get("nor13b_population", {"races": 0, "sum_fs": 0})
        races, total = prior["races"], prior["sum_fs"]
        lap = row["nor12r"]["lap_ns"]
        if lap is not None:
            n = row["photons"]["race"]["flight_ns"]["n"]
            races += n
            total += n * round(lap * 1_000_000)
        key = "nor13b_population"
        campaign[key] = {"races": races, "sum_fs": total}
        campaign["mean_lap_ns"] = total / (1_000_000 * races) if races else None
    else:
        key = "nor12r_adjustment_fs"
        campaign[key] = campaign.get(key, 0) + nor12r.race_adjustment_fs(row)
        if raw["lap_count"]:
            campaign["mean_lap_ns"] = raw["mean_lap_ns"] + campaign[key] / (1_000_000 * raw["lap_count"])
    if campaign["final"]:
        campaign["raw_end_lap_ns"] = _lap_bookend(row, campaign["lap_bookend_window"], raw=True)
        campaign["end_lap_ns"] = _lap_bookend(row, campaign["lap_bookend_window"])
        return
    with _campaign_lock:
        for window in (_active_campaign, *_closing_campaigns):
            if window and window["campaign_id"] == campaign["campaign_id"]:
                window[key] = campaign[key]
                window["mean_lap_ns"] = campaign["mean_lap_ns"]
                return
        raise RuntimeError("PHOTONS campaign lost its lifecycle owner")


def _lantern_report_from_photons(photons: Payload) -> Dict[str, Any]:
    """Build the campaign_master latest read model without recomputing science."""
    campaign = _require_dict(photons.get("campaign"), "PHOTONS.campaign")
    instrument = _require_dict(photons.get("photons"), "PHOTONS.photons")
    science = instrument.get("science")
    science = science if isinstance(science, dict) else {}
    accepted = science.get("accepted")
    accepted = accepted if isinstance(accepted, dict) else {}
    excluded = science.get("excluded")
    excluded = excluded if isinstance(excluded, dict) else {}
    stats = instrument.get("stats")
    stats = stats if isinstance(stats, dict) else {}
    race = instrument.get("race")
    race = race if isinstance(race, dict) else {}
    campaign_stats = campaign.get("stats")
    campaign_stats = campaign_stats if isinstance(campaign_stats, dict) else {}

    return {
        "schema": LANTERN_REPORT_SCHEMA,
        "campaign_type": CAMPAIGN_TYPE_LANTERN,
        "campaign": campaign.get("campaign"),
        "campaign_id": campaign.get("campaign_id"),
        "sequence": photons.get("sequence"),
        "pps_count": photons.get("pps_count"),
        "published_at_utc": photons.get("published_at_utc"),
        "instrument_source": instrument.get("source"),
        "campaign_public_count": campaign.get("public_count"),
        "campaign_final": campaign.get("final"),
        "campaign_stats": copy.deepcopy(campaign_stats),
        # These are exact firmware cumulative/read-model facts, not Pi-authored
        # campaign-local statistics.
        "candidate_count": science.get("candidate_count"),
        "accepted_count": accepted.get("count"),
        "excluded_count": excluded.get("count"),
        "instrument_stats": copy.deepcopy(stats),
        "race": copy.deepcopy(race),
        "location": copy.deepcopy(photons.get("location") or {}),
        "environment": copy.deepcopy(photons.get("environment") or {}),
        "receiver": copy.deepcopy(photons.get("receiver") or {}),
        "rtd": copy.deepcopy(photons.get("rtd") or {}),
        "temperature": copy.deepcopy(photons.get("temperature") or {}),
        **{key: copy.deepcopy(photons[key]) for key in ("servo", "nor12", "nor12r", "nor14_alpha", "nor14_calibration")
           if key in photons},
        **({"normalization": copy.deepcopy(photons["normalization"])}
           if "normalization" in photons else {}),
        "measurement": copy.deepcopy(photons["measurement"]),
        # The canonical detail record remains the ONLY checkpoint authority.
        # Campaign master publishes sensor means/coverage for display only.
        "temperature_stats": {
            key: copy.deepcopy(value)
            for key, value in photons["temperature_stats"].items()
            if key != "checkpoint"
        },
        # Campaign master is a compact read model, not another checkpoint
        # authority. The full checkpoint lives only in its canonical detail row.
        "stability": {
            k: copy.deepcopy(v)
            for k, v in photons["stability"].items() if k != "checkpoint"
        },
    }


def _persist_photons(
    photons: Payload, checkpoint: Dict[str, Any],
    temperature_rolling: Dict[str, Any], normalization_state: Dict[str, Any],
    *, lap_scatter: Optional[Dict[str, Any]] = None,
    db_session: Optional[DatabaseWorkerSession] = None,
) -> int:
    """Persist one canonical PHOTONS row and advance the LANTERN read model.

    ``viable`` remains structural: individual firmware lap exclusions never make
    the one-second batch non-viable.  campaign_master is only a latest read model;
    campaign_detail remains the durable observation history.
    """
    if not _checkpoint_matches_photons_state(checkpoint, photons):
        raise RuntimeError(
            "PHOTONS recovery checkpoint identity does not match canonical observation"
        )
    # All three representations belong to exactly ONE producer observation.
    # Never accept a temperature ring from a later queued observation merely
    # because it happens to be the most recently computed in the state worker.
    stats = _require_dict(photons["photons"]["stats"], "PHOTONS stats")
    cumulative = _require_dict(photons["temperature_stats"]["checkpoint"],
                               "PHOTONS temperature checkpoint")
    if (temperature_rolling["sequence"] != photons["sequence"]
            or temperature_rolling["update_count"] != stats["update_count"]
            or temperature_rolling["reset_count"] != stats["reset_count"]
            or cumulative["sequence"] != photons["sequence"]
            or cumulative["reset_count"] != stats["reset_count"]):
        raise RuntimeError("PHOTONS temperature/firmware recovery identity mismatch")
    # Pre-upgrade staged observations contain neither scatter surface nor image.
    # Newly produced observations must carry both at the same cursor.
    if ("lap_scatter" in photons) != (lap_scatter is not None):
        raise RuntimeError("PHOTONS LAP scatter publication/checkpoint mismatch")
    if lap_scatter is not None and lap_scatter["identity"] != lap_scatter_identity(photons):
        raise RuntimeError("PHOTONS LAP scatter recovery identity mismatch")
    sequence = photons["sequence"]
    pps_count = photons.get("pps_count")
    campaign = photons.get("campaign")
    campaign = campaign if isinstance(campaign, dict) else None
    campaign_name = (
        str(campaign.get("campaign") or "").strip()
        if campaign is not None
        else ""
    )
    campaign_id = (
        _require_int(campaign.get("campaign_id"), "PHOTONS.campaign.campaign_id", minimum=1)
        if campaign is not None
        else None
    )

    photons_for_storage = photons
    with _recovery_lock:
        expected = copy.deepcopy(_recovery_proof_expected)
        proof_already_durable = _recovery_proof_durable.is_set()
    if (
        expected is not None
        and expected.get("mode") == "COLD_START"
        and expected.get("source_epoch_migration") is not None
        and not proof_already_durable
        and _recovery_proof_matches(photons, expected)
    ):
        photons_for_storage = copy.deepcopy(photons)
        photons_for_storage["epoch_cutover"] = {
            "schema": "PHOTONS_EPOCH_CUTOVER_V1",
            "generation": int(expected["generation"]),
            "new_sequence": int(sequence),
            "source_epoch_migration": copy.deepcopy(expected["source_epoch_migration"]),
        }

    detail_id = 0
    with (db_session.open() if db_session is not None else open_db(row_dict=True)) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            INSERT INTO campaign_detail (
                ts,
                campaign_type,
                campaign,
                viable,
                payload,
                sequence,
                pps_count
            )
            VALUES (
                %s,
                %s,
                %s,
                %s,
                %s::jsonb,
                %s,
                %s
            )
            RETURNING id
            """,
            (
                datetime.now(timezone.utc),
                CAMPAIGN_TYPE_LANTERN,
                campaign_name or None,
                True,
                json.dumps(photons_for_storage, separators=(",", ":")),
                sequence,
                pps_count,
            ),
        )
        inserted = cur.fetchone()
        if not isinstance(inserted, dict) or inserted.get("id") is None:
            raise RuntimeError("PHOTONS campaign_detail insert returned no durable id")
        detail_id = int(inserted["id"])

        if campaign is not None:
            report = _lantern_report_from_photons(photons)
            boundary_payload: Dict[str, Any] = {
                "start_after_sequence": _require_int(
                    campaign.get("start_after_sequence"),
                    "PHOTONS.campaign.start_after_sequence",
                    minimum=1,
                ),
                "firmware_public_count": _require_int(
                    campaign.get("public_count"),
                    "PHOTONS.campaign.public_count",
                    minimum=1,
                ),
                "boundary_contract": "TEENSY_AUTHORED_PUBLISHED_FRAGMENT_BOUNDARY",
                "start_boundary_pending": False,
                "flash_cut_pending": False,
                "lap_bookend_window": campaign.get("lap_bookend_window", "60_sec"),
                "latest_lap_ns": _lap_bookend(
                    photons, campaign.get("lap_bookend_window", "60_sec")
                ),
                "latest_altitude_m": photons["gnss"].get("altitude_m"),
                "mean_lap_ns": campaign.get("mean_lap_ns", report["campaign_stats"].get("mean_lap_ns")),
                "start_lap_ns": campaign.get("start_lap_ns"),
                "start_altitude_m": campaign.get("start_altitude_m"),
            }
            if "nor14_pin" in campaign:
                boundary_payload["nor14_pin"] = campaign["nor14_pin"]
            if "nor12r" in photons:
                boundary_payload.update(
                    raw_latest_lap_ns=_lap_bookend(photons, campaign["lap_bookend_window"], raw=True),
                    raw_start_lap_ns=campaign["raw_start_lap_ns"],
                )
                for key in ("lap_model", "nor13b_population", "nor12r_adjustment_fs",
                            "nor14_population", "nor14_start", "nor14_latest", "nor14_end",
                            "raw_mean_lap_ns"):
                    if key in campaign:
                        boundary_payload[key] = campaign[key]
                if campaign["final"]:
                    boundary_payload["raw_end_lap_ns"] = campaign["raw_end_lap_ns"]
            if "temperature_monitor" in campaign:
                boundary_payload["temperature_monitor"] = campaign["temperature_monitor"]
            if campaign.get("final") is True:
                boundary_payload["end_lap_ns"] = campaign.get("end_lap_ns")
                boundary_payload["end_altitude_m"] = campaign.get("end_altitude_m")
                boundary_payload["stop_after_sequence"] = _require_int(
                    campaign.get("stop_after_sequence"),
                    "PHOTONS.campaign.stop_after_sequence",
                    minimum=1,
                )
                boundary_payload["stop_boundary_pending"] = False
                if campaign.get("stopped_at"):
                    boundary_payload["stopped_at"] = str(campaign["stopped_at"])

            cur.execute(
                """
                UPDATE campaign_master
                SET payload = jsonb_set(
                    payload,
                    '{report}',
                    %s::jsonb,
                    true
                ) || %s::jsonb
                WHERE id = %s
                  AND campaign_type = %s
                  AND campaign = %s
                """,
                (
                    json.dumps(report, separators=(",", ":")),
                    json.dumps(boundary_payload, separators=(",", ":")),
                    int(campaign_id),
                    CAMPAIGN_TYPE_LANTERN,
                    campaign_name,
                ),
            )
            if cur.rowcount != 1:
                raise RuntimeError(
                    "persisted LANTERN-labeled PHOTONS row has no matching campaign_master "
                    f"id={campaign_id} campaign={campaign_name!r}"
                )

            if campaign.get("final") is True:
                cur.execute(
                    """
                    UPDATE campaign_master
                    SET active = false
                    WHERE id = %s
                      AND campaign_type = %s
                      AND campaign = %s
                    """,
                    (int(campaign_id), CAMPAIGN_TYPE_LANTERN, campaign_name),
                )
                if cur.rowcount != 1:
                    raise RuntimeError(
                        "final LANTERN firmware row did not close exactly one campaign_master"
                    )

        # Commit the recovery head, any new base and sealed minute detail
        # in the same transaction as the canonical measurement and Welfords.
        _write_photons_recovery_config(
            cur, checkpoint, temperature_rolling,
            canonical=photons_for_storage, source_detail_id=detail_id,
            normalization_state=normalization_state, lap_scatter=lap_scatter,
        )

    # Crossing the open_db context is the irreversible durability boundary.
    # Return the committed identity to the worker; post-commit recovery-proof
    # adjudication must never cause this scientific row to be inserted again.
    return detail_id


# ---------------------------------------------------------------------
# PHOTONS_FRAGMENT ingress + Phase-2 workers
# ---------------------------------------------------------------------

def _note_ingress_queue_depth() -> None:
    global _ingress_queue_depth_max
    depth = _fragment_queue.qsize()
    with _state_lock:
        if depth > _ingress_queue_depth_max:
            _ingress_queue_depth_max = depth


def _note_persist_queue_depth() -> None:
    global _persist_queue_depth_max
    depth = _persist_queue.qsize()
    with _state_lock:
        if depth > _persist_queue_depth_max:
            _persist_queue_depth_max = depth


def _wait_for_queue_owner_event(event: threading.Event, *, owner: str, reason: str) -> None:
    started = time.monotonic()
    last_log = started
    while not event.wait(timeout=0.05):
        now = time.monotonic()
        waited = now - started
        if waited >= PHOTONS_QUEUE_OWNER_CONTROL_TIMEOUT_S:
            raise RuntimeError(
                f"PHOTONS {owner} queue owner did not acknowledge control "
                f"reason={reason!r} within {waited:.1f}s"
            )
        if now - last_log >= PHOTONS_QUEUE_OWNER_WAIT_LOG_S:
            logging.info(
                "⏳ [photons/queue-owner] waiting for %s owner control reason=%s waited_s=%.1f",
                owner,
                reason,
                waited,
            )
            last_log = now


def _state_worker_service_fragment_retirement() -> bool:
    global _state_queue_retire_reason
    global _state_queue_retire_result
    if not _state_queue_retire_requested.is_set():
        return False
    reason = str(_state_queue_retire_reason or "unspecified")
    retired = _drain_queue(_fragment_queue)
    _state_queue_retire_result = int(retired)
    _state_queue_retire_reason = ""
    _state_queue_retire_requested.clear()
    _state_queue_retire_completed.set()
    logging.info(
        "🧹 [photons/queue-owner] state worker retired %d ingress row(s) reason=%s",
        retired,
        reason,
    )
    return True


def _persistence_worker_service_retirement() -> bool:
    global _persist_queue_retire_reason
    global _persist_queue_retire_result
    if not _persist_queue_retire_requested.is_set():
        return False
    reason = str(_persist_queue_retire_reason or "unspecified")
    retired = _drain_queue(_persist_queue)
    _persist_queue_retire_result = int(retired)
    _persist_queue_retire_reason = ""
    _persist_queue_retire_requested.clear()
    _persist_queue_retire_completed.set()
    logging.info(
        "🧹 [photons/queue-owner] persistence worker retired %d row(s) reason=%s",
        retired,
        reason,
    )
    return True


def _retire_fragment_queue_via_owner(reason: str) -> int:
    global _state_queue_retire_reason
    global _state_queue_retire_result
    reason = str(reason or "unspecified")
    if not _state_worker_started.is_set():
        # Before _state_loop() starts, startup still owns the queue.
        return _drain_queue(_fragment_queue)
    with _state_queue_retire_control_lock:
        _state_queue_retire_completed.clear()
        _state_queue_retire_result = 0
        _state_queue_retire_reason = reason
        _state_queue_retire_requested.set()
        _wait_for_queue_owner_event(
            _state_queue_retire_completed, owner="state", reason=reason
        )
        return int(_state_queue_retire_result)


def _retire_persist_queue_via_owner(reason: str) -> int:
    global _persist_queue_retire_reason
    global _persist_queue_retire_result
    reason = str(reason or "unspecified")
    if not _persistence_worker_started.is_set():
        # Before _persistence_loop() starts, startup still owns the queue.
        return _drain_queue(_persist_queue)
    with _persist_queue_retire_control_lock:
        _persist_queue_retire_completed.clear()
        _persist_queue_retire_result = 0
        _persist_queue_retire_reason = reason
        _persist_queue_retire_requested.set()
        _wait_for_queue_owner_event(
            _persist_queue_retire_completed, owner="persistence", reason=reason
        )
        return int(_persist_queue_retire_result)


def _enter_maintenance_queue_hold(reason: str) -> None:
    reason = str(reason or "maintenance")
    _maintenance_queue_hold.set()
    _servo.suspend(reason)
    try:
        if _state_worker_started.is_set():
            _wait_for_queue_owner_event(
                _state_worker_maintenance_quiescent, owner="state-quiesce", reason=reason
            )
        if _persistence_worker_started.is_set():
            _wait_for_queue_owner_event(
                _persistence_worker_maintenance_quiescent,
                owner="persistence-quiesce",
                reason=reason,
            )
    except Exception:
        _maintenance_queue_hold.clear()
        raise


def _leave_maintenance_queue_hold() -> None:
    _maintenance_queue_hold.clear()


def on_photons_fragment(fragment: Payload) -> None:
    """PUBSUB fast path: copy one firmware fragment into the ingress queue."""
    global _latest_fragment
    global _latest_fragment_received_monotonic, _latest_fragment_received_utc
    global _fragments_received
    global _fragments_queued
    global _hard_failure_ingress_dropped
    global _disabled_ingress_dropped

    # Before lifecycle classification, preserve a possibly surviving producer's
    # prefix. Once DISABLED is authoritative, any fragment is stale testimony
    # and must not provoke Pi recovery or persistence.
    if _subsystem_lifecycle_known.is_set() and not _subsystem_enabled.is_set():
        with _state_lock:
            _disabled_ingress_dropped += 1
        return

    if _hard_failure_active() and not _repair_active():
        with _state_lock:
            _hard_failure_ingress_dropped += 1
        return

    copied = copy.deepcopy(fragment)
    ingress_monotonic = time.monotonic()
    ingress_utc = _utc_now_z()
    copied["_pi_ingress"] = {"monotonic": ingress_monotonic, "utc": ingress_utc}
    copied["_pi_laser_dac"] = _laser_dac.snapshot()
    with _state_lock:
        _fragments_received += 1
        _latest_fragment = copied
        _latest_fragment_received_monotonic = ingress_monotonic
        _latest_fragment_received_utc = ingress_utc

    # Keep PUBSUB ingress independent of persistence disk I/O. REPORT exposes
    # both queue depths and the persistence payload RAM/disk footprint.
    _fragment_queue.put_nowait(copied)
    with _state_lock:
        _fragments_queued += 1
    _note_ingress_queue_depth()


def _state_loop() -> None:
    """Attach SYSTEM context, validate, publish, then hand each row to persistence."""
    global _latest_photons
    global _fragments_processed
    global _fragments_rejected
    global _photons_published
    global _system_report_retry_count
    global _last_structural_rejection
    global _last_system_report_failure
    global _hard_failure_state_dropped
    global _cadence_state_thread_id

    _cadence_state_thread_id = threading.get_ident()
    gc.callbacks.append(_cadence_gc_callback)
    rtd_grace = nor15.RtdGrace()
    _state_worker_started.set()
    logging.info("🚀 [photons] canonical PHOTONS_V1 state worker started")

    while True:
        _state_worker_service_fragment_retirement()
        if _maintenance_queue_hold.is_set():
            _state_worker_maintenance_quiescent.set()
            time.sleep(0.01)
            continue
        _state_worker_maintenance_quiescent.clear()

        fragment = None
        if _runtime_recovery_hold.is_set():
            time.sleep(0.01)
            continue
        state_lock_requested_ns = time.monotonic_ns()
        state_lock_requested_cpu_ns = time.thread_time_ns()
        state_gc0, state_gc1, state_gc2 = _cadence_gc_totals
        with _maintenance_lock:
            # Recovery may have set its hold while we waited for this lock.
            # Do not enqueue another canonical row after its drain boundary.
            if _runtime_recovery_hold.is_set():
                continue
            try:
                fragment = _fragment_queue.get_nowait()
            except queue.Empty:
                pass
            if fragment is None:
                pass
            elif _hard_failure_active() and not _repair_active():
                with _state_lock:
                    _hard_failure_state_dropped += 1
            else:
                with _state_lock:
                    _fragments_processed += 1

                timing = {
                    "started_ns": state_lock_requested_ns,
                    "last_ns": state_lock_requested_ns,
                    "last_cpu_ns": state_lock_requested_cpu_ns,
                    "last_gc": (state_gc0, state_gc1, state_gc2),
                    "stages_ms": {}, "stage_cpu_ms": {}, "stage_gc": {},
                }
                # Lock acquisition and dequeue are one measured span here;
                # this also includes the processed-counter lock and setup.
                _cadence_mark(timing, "state_lock_dequeue")
                system_failure_logged = False
                while True:
                    if _hard_failure_active() and not _repair_active():
                        break
                    try:
                        system_context = _fetch_system_report()
                        break
                    except Exception as exc:
                        failure = {
                            "failed_at_utc": _utc_now_z(),
                            "sequence": fragment.get("sequence") if isinstance(fragment, dict) else None,
                            "reason": str(exc),
                        }
                        with _state_lock:
                            _system_report_retry_count += 1
                            _last_system_report_failure = failure
                        if not system_failure_logged:
                            logging.exception(
                                "⚠️ [photons] SYSTEM.REPORT unavailable for PHOTONS sequence=%s; retrying",
                                failure["sequence"],
                            )
                            system_failure_logged = True
                        time.sleep(PHOTONS_STATE_RETRY_S)

                if _hard_failure_active() and not _repair_active():
                    with _state_lock:
                        _hard_failure_state_dropped += 1
                    continue

                _cadence_mark(timing, "system_report")
                savepoint = _state_transaction_savepoint(timing)
                _cadence_mark(timing, "savepoint_complete")
                try:
                    photons, ppb_restore_checkpoint = _make_photons(
                        fragment, system_context, timing
                    )
                    _cadence_mark(timing, "canonical_complete")

                    # Producer-declared rolling custody loss is not an ordinary
                    # science exclusion.  The current row cannot carry durable
                    # resurrection authority, and an active LANTERN campaign has
                    # also missed physical optical observations.  Stop before
                    # publishing or persisting this row so the newest durable
                    # campaign_detail remains the last trustworthy predecessor.
                    checkpoint = ppb_restore_checkpoint
                    if checkpoint.get("status") == "ROLLING_CUSTODY_LOST":
                        instrument = _require_dict(
                            photons.get("photons"), "PHOTONS.photons"
                        )
                        stats = _require_dict(
                            instrument.get("stats"), "PHOTONS.photons.stats"
                        )
                        projection = _require_dict(
                            instrument.get("projection"),
                            "PHOTONS.photons.projection",
                        )
                        interrupt = _require_dict(
                            instrument.get("interrupt"),
                            "PHOTONS.photons.interrupt",
                        )
                        failure = {
                            "sequence": photons.get("sequence"),
                            "reset_count": stats.get("reset_count"),
                            "update_count": stats.get("update_count"),
                            "lap_count": stats.get("lap_count"),
                            "raw_lap_ring_overflow_count": projection.get(
                                "queue_overflow_count"
                            ),
                            "interrupt_callback_missing_count": interrupt.get(
                                "callback_missing_count"
                            ),
                            "interrupt_callback_missing_count_origin": interrupt.get(
                                "callback_missing_count_origin"
                            ),
                            "interrupt_callback_missing_count_since_ancestry": interrupt.get(
                                "callback_missing_count_since_ancestry"
                            ),
                            "interrupt_inactive_edge_count": interrupt.get(
                                "inactive_edge_count"
                            ),
                            "interrupt_inactive_edge_count_origin": interrupt.get(
                                "inactive_edge_count_origin"
                            ),
                            "interrupt_inactive_edge_count_since_ancestry": interrupt.get(
                                "inactive_edge_count_since_ancestry"
                            ),
                            "checkpoint_status": checkpoint.get("status"),
                            "checkpoint_last_gap": copy.deepcopy(
                                checkpoint.get("last_gap")
                            ),
                        }
                        if _startup_live_adopt_custody_active.is_set():
                            logging.warning(
                                "🧭 [photons/recovery] retained startup row sequence=%s "
                                "reported rolling custody loss during LIVE_PRODUCER_ADOPT; "
                                "quarantining this row while exact surviving-producer "
                                "Better-Buckets reacquisition owns custody resolution: %s",
                                photons.get("sequence"),
                                failure,
                            )
                            continue
                        _enter_hard_failure(
                            "producer_rolling_custody_lost",
                            failure,
                            source="PHOTONS_FRAGMENT_CUSTODY",
                        )
                        continue

                    firmware_campaign = _validate_firmware_campaign(
                        fragment, int(photons["sequence"])
                    )
                    if firmware_campaign is not None:
                        photons["campaign"] = _campaign_decoration_from_firmware(
                            firmware_campaign, ppb_restore_checkpoint, photons
                        )
                    # The state worker is the exclusive statistics owner. This
                    # is attached BEFORE publication and BEFORE the ordered
                    # persistence transaction. Restart always resumes from the
                    # exact last committed measurement + its checkpoint.
                    _cadence_mark(timing, "campaign")
                    _analysis.populations(photons, timing)
                    normalization_state = _normalizer.checkpoint()
                    _cadence_mark(timing, "normalization_snapshot")
                except Exception as exc:
                    _state_transaction_rollback(savepoint)
                    rejection = {
                        "rejected_at_utc": _utc_now_z(),
                        "reason": str(exc),
                        "schema": fragment.get("schema") if isinstance(fragment, dict) else None,
                        "sequence": fragment.get("sequence") if isinstance(fragment, dict) else None,
                    }
                    with _state_lock:
                        _fragments_rejected += 1
                        _last_structural_rejection = rejection
                    logging.exception(
                        "💥 [photons] rejected PHOTONS fragment sequence=%s schema=%s: %s",
                        rejection.get("sequence"),
                        rejection.get("schema") or "unknown",
                        rejection.get("reason") or "structural/accounting court failure",
                    )
                    # Rejected testimony never reaches Postgres. Preserve its
                    # received values and types without coercion or repair.
                    # Chunk the representation to avoid oversized journal lines;
                    # concatenate parts in order to recover the full fragment.
                    raw_fragment = repr(fragment)
                    chunk_size = 1024
                    part_count = (len(raw_fragment) + chunk_size - 1) // chunk_size
                    for offset in range(0, len(raw_fragment), chunk_size):
                        logging.error(
                            "[photons/rejected-fragment] sequence=%s part=%d/%d raw=%s",
                            rejection.get("sequence"),
                            offset // chunk_size + 1,
                            part_count,
                            raw_fragment[offset:offset + chunk_size],
                        )
                    continue

                # Act only on a fully admitted live row, outside rollback and
                # never during replay. Keep the ingress DAC witness untouched.
                photons["servo"] = _servo.step(photons, fragment["_pi_ingress"]["monotonic"])
                try:
                    _cadence_mark(timing, "servo")
                    temperature_rolling, lap_scatter = _analysis.finish_live(
                        photons, savepoint[0], timing, _calibration
                    )
                    _cadence_mark(timing, "temperature_snapshot")
                except Exception as exc:
                    # Never re-dispatch a live decision or publish partial timing.
                    _enter_hard_failure(
                        "pi_lap_publication_failed",
                        {"sequence": photons["sequence"], "error": str(exc)},
                        source="PHOTONS_PI_LAP",
                    )
                    logging.exception("[photons] Pi LAP publication failed")
                    continue

                # An advisory failure cannot discard an already admitted timing observation.
                try:
                    context_ms = system_context["_pi_context_timing"]["monotonic"] * 1000
                    witness = rtd_grace.observe(photons, context_ms, time.monotonic() * 1000)
                    photons["science_ready"] = nor15.readiness(photons, rtd_witness=witness)
                except Exception:
                    logging.exception("[photons] readiness unavailable")
                    photons["science_ready"] = dict(status="HOLD", blockers=["UNAVAILABLE"], checks={})

                with _state_lock:
                    _cadence_mark(timing, "latest_state_lock")
                    _latest_photons = copy.deepcopy(photons)

                publish_started_ns = _cadence_mark(timing, "latest_state_copy")
                publish(PHOTONS_TOPIC, photons)
                publish_returned_ns = _cadence_mark(timing, "publish_call")
                with _state_lock:
                    _photons_published += 1
                _cadence_mark(timing, "publication_counter")

                persist_item = {
                    "photons": photons,
                    # Queue serialization detaches this observation and all
                    # checkpoint contents before put_nowait returns.
                    # Already detached under the checkpoint lock. Transfer
                    # ownership exactly as for the temperature/normalizer images;
                    # the state worker never mutates this checkpoint after enqueue.
                    "ppb_restore_checkpoint": ppb_restore_checkpoint,
                    "temperature_rolling_checkpoint": temperature_rolling,
                    "normalization_state": normalization_state,
                    "lap_scatter": lap_scatter,
                }
                _cadence_mark(timing, "persistence_item_copy")
                try:
                    _prepare_queued_minute_edges(temperature_rolling)
                    _persist_queue.put_nowait(persist_item)
                except Exception as exc:
                    # A staging failure is a custody failure, never permission
                    # to drop a row silently or retain unlimited expanded images.
                    _enter_hard_failure(
                        "persistence_staging_failed",
                        {"sequence": photons["sequence"], "error": str(exc)},
                        source="PHOTONS_PERSISTENCE_STORAGE",
                    )
                    logging.exception("[photons] persistence staging failed")
                    del persist_item
                    continue
                del persist_item
                _note_persist_queue_depth()
                _cadence_mark(timing, "persistence_enqueue")
                _record_cadence(timing, photons, fragment["_pi_ingress"]["monotonic"],
                                publish_started_ns, publish_returned_ns)


        if fragment is None:
            time.sleep(0.01)


def _persistence_loop() -> None:
    """Persist canonical PHOTONS rows in order, retrying transient DB failures."""
    # The worker alone owns this connection. Each row still commits before its
    # recovery proof is advanced; reuse changes connection cost, not custody.
    with DatabaseWorkerSession(row_dict=True) as db_session:
        _persistence_loop_with_session(db_session)


def _persistence_loop_with_session(db_session: DatabaseWorkerSession) -> None:
    global _rows_persisted
    global _persistence_retry_count
    global _last_persistence_failure
    global _hard_failure_persistence_dropped

    _persistence_worker_started.set()
    logging.info("🚀 [photons] ordered PHOTONS persistence worker started")

    while True:
        _persistence_worker_service_retirement()
        if _maintenance_queue_hold.is_set():
            db_session.close()
            _persistence_worker_maintenance_quiescent.set()
            time.sleep(0.01)
            continue
        _persistence_worker_maintenance_quiescent.clear()

        persist_item = None
        photons = None
        checkpoint = None
        temperature_rolling = None
        with _persistence_lock:
            try:
                persist_item = _persist_queue.get_nowait()
            except queue.Empty:
                pass
            except Exception as exc:
                # The queue retains the unread head. Keep the owner alive so
                # explicit maintenance retirement remains available.
                _enter_hard_failure(
                    "persistence_staging_read_failed", {"error": str(exc)},
                    source="PHOTONS_PERSISTENCE_STORAGE",
                )
                time.sleep(PHOTONS_PERSIST_RETRY_S)
                continue
            if persist_item is not None:
                photons = _require_dict(persist_item.get("photons"), "PHOTONS persistence item")
                checkpoint = _require_dict(
                    persist_item.get("ppb_restore_checkpoint"),
                    "PHOTONS persistence recovery checkpoint",
                )
                temperature_rolling = _require_dict(
                    persist_item.get("temperature_rolling_checkpoint"),
                    "PHOTONS temperature rolling recovery image",
                )
            if photons is None:
                pass
            elif _hard_failure_active() and not _repair_active():
                with _state_lock:
                    _hard_failure_persistence_dropped += 1
            else:
                failure_logged = False
                contention = DatabaseContentionRetry(
                    f"PHOTONS persistence sequence={photons['sequence']}"
                )
                while True:
                    try:
                        detail_id = _persist_photons(
                            photons, checkpoint, temperature_rolling,
                            persist_item["normalization_state"],
                            lap_scatter=persist_item.get("lap_scatter"),
                            db_session=db_session,
                        )
                        with _state_lock:
                            _rows_persisted += 1
                    except Exception as exc:
                        if _hard_failure_active() and not _repair_active():
                            with _state_lock:
                                _hard_failure_persistence_dropped += 1
                            break
                        failure = {
                            "failed_at_utc": _utc_now_z(),
                            "sequence": photons.get("sequence") if isinstance(photons, dict) else None,
                            "pps_count": photons.get("pps_count") if isinstance(photons, dict) else None,
                            "reason": str(exc),
                        }
                        with _state_lock:
                            _persistence_retry_count += 1
                            _last_persistence_failure = failure
                        if isinstance(exc, ForeignKeyViolation):
                            # A missing campaign parent is broken custody, not
                            # transient DB contention. In particular, a shared
                            # TRUNCATE can remove a still-owned campaign. Retrying
                            # forever holds _persistence_lock and prevents the
                            # owner from acknowledging maintenance quiescence.
                            # Do not recreate the parent or claim this row durable.
                            logging.exception(
                                "[photons] persistence foreign-key violation; "
                                "latching HARD_FAILURE instead of retrying"
                            )
                            _enter_hard_failure(
                                "persistence_foreign_key_violation",
                                failure,
                                source="PHOTONS_PERSISTENCE",
                            )
                            with _state_lock:
                                _hard_failure_persistence_dropped += 1
                            break
                        if contention.retry(exc):
                            continue
                        if not failure_logged:
                            logging.exception(
                                "⚠️ [photons] LANTERN campaign_detail persistence failed for PHOTONS sequence=%s; retrying",
                                failure["sequence"],
                            )
                            failure_logged = True
                        time.sleep(PHOTONS_PERSIST_RETRY_S)
                        continue

                    # The campaign_detail row is already committed.  Recovery-proof
                    # adjudication is a separate custody stage: if its contract is
                    # internally inconsistent, fail hard rather than retrying the
                    # INSERT and manufacturing duplicate durable testimony.
                    try:
                        _note_recovery_proof_persisted(photons, detail_id)
                    except Exception as exc:
                        _enter_hard_failure(
                            "post_commit_recovery_proof_adjudication_failed",
                            {
                                "detail_id": int(detail_id),
                                "sequence": photons.get("sequence"),
                                "pps_count": photons.get("pps_count"),
                                "error": str(exc),
                            },
                            source="PHOTONS_PERSISTENCE_PROOF",
                        )

                    # STATS_RESET completion belongs to this same custody path.  The
                    # returned detail_id proves this exact canonical row is already
                    # durable; do not race the writer with a side-channel DB poll.
                    _note_stats_reset_persisted(photons, detail_id)
                    _calibration.committed(photons, detail_id)
                    break


        if photons is None:
            time.sleep(0.01)



def _runtime_teensy_rpc_generation() -> Optional[int]:
    """Return one currently proved PUBSUB->Teensy RPC generation, or None."""
    feature = _read_startup_system_feature("PI.PUBSUB.TEENSY_RPC")
    if not feature.get("known") or str(feature.get("status") or "") != "NOMINAL":
        return None
    if feature.get("expired") is not False:
        return None
    generation = feature.get("generation")
    if isinstance(generation, bool) or not isinstance(generation, int) or generation <= 0:
        raise RuntimeError(
            f"PI.PUBSUB.TEENSY_RPC has malformed runtime generation: {feature!r}"
        )
    return int(generation)


def _wait_for_runtime_recovery_persistence_boundary() -> Dict[str, Any]:
    """Prove every pre-boundary canonical row has crossed ordered durability."""
    started = time.monotonic()
    last_log = started
    while True:
        if _hard_failure_active():
            raise RuntimeError("PHOTONS entered HARD_FAILURE before ambient persistence barrier")
        if _persist_queue.empty():
            # Finish an in-flight state row first; it may still enqueue its
            # checkpoint. Then cross the writer's commit/proof boundary, even
            # if it has already removed the last item from the queue.
            with _maintenance_lock, _persistence_lock:
                if _persist_queue.empty():
                    return {
                        "waited_s": round(time.monotonic() - started, 3),
                        "persist_queue_depth": 0,
                    }
        now = time.monotonic()
        if now - last_log >= PHOTONS_RUNTIME_RECOVERY_BARRIER_LOG_S:
            logging.info(
                "⏳ [photons/ambient restore] waiting for pre-boundary persistence "
                "custody queue_depth=%d waited_s=%.1f",
                _persist_queue.qsize(),
                now - started,
            )
            last_log = now
        time.sleep(0.05)


def _runtime_reconcile_teensy_generation(previous_generation: int,
                                         observed_generation: int) -> None:
    """Classify one RPC generation boundary and resurrect only a newborn producer."""
    global _runtime_recovery_generation
    global _runtime_recovery_count
    global _runtime_recovery_surviving_reattach_count
    global _runtime_recovery_failure_count
    global _runtime_recovery_rows_retired
    global _runtime_recovery_last

    _runtime_recovery_hold.set()
    _campaign_control_ready.clear()
    _servo.suspend("RECOVERY")
    _set_operational_state(
        OPERATIONAL_STATE_RECOVERING,
        reason="teensy_rpc_generation_changed",
        source="RUNTIME_GENERATION_MONITOR",
        details={
            "previous_generation": int(previous_generation),
            "observed_generation": int(observed_generation),
        },
    )
    with _state_lock:
        _runtime_recovery_count += 1

    logging.error(
        "🧭 [photons/ambient restore] Teensy RPC generation changed %d -> %d; "
        "suspending canonical authorship until producer continuity is classified",
        int(previous_generation),
        int(observed_generation),
    )

    try:
        barrier = _wait_for_runtime_recovery_persistence_boundary()

        # The new transport generation is not producer-lifetime proof.  Arm a fresh
        # ingress boundary and let the normal 1 Hz stream speak first.  The current
        # Pi process retains its campaign/checkpoint custody, so a lawful descendant
        # can simply release the hold with zero Teensy RPC.
        survival_barrier = time.monotonic()
        active_master = _load_active_lantern_master()
        saved_state = _read_photons_recovery_config(lock=True)
        active_detail_present = _active_lantern_has_committed_state(active_master, saved_state)
        snapshot, _skipped, _rows_scanned, _empty_heartbeat_epoch = (
            _load_newest_recovery_or_empty_heartbeat(
                active_master=active_master,
                saved_state=saved_state,
                require_active_campaign=bool(
                    active_master is not None and active_detail_present
                ),
            )
        )
        source = snapshot.restore_source() if snapshot is not None else None
        live_fragment, live_age_s, live_received_utc = (
            _wait_for_current_session_photons_fragment(
                ingress_barrier_monotonic=survival_barrier
            )
        )
        live_witness = None
        if live_fragment is not None:
            try:
                live_witness = _live_fragment_recovery_witness(
                    live_fragment,
                    source=source,
                    active_master=active_master,
                    active_detail_present=bool(active_detail_present),
                )
            except Exception as exc:
                logging.info(
                    "🧭 [photons/ambient restore] post-generation PHOTONS_FRAGMENT "
                    "did not prove surviving producer continuity: %s",
                    exc,
                )

        if live_witness is not None and not live_witness.get("proof_pending"):
            _runtime_recovery_hold.clear()
            ppb_live_refresh = _complete_live_checkpoint()
            _campaign_control_ready.set()
            _runtime_recovery_generation = int(observed_generation)
            with _state_lock:
                _runtime_recovery_surviving_reattach_count += 1
                _runtime_recovery_last = {
                    "mode": "SURVIVING_PRODUCER_REATTACH",
                    "previous_generation": int(previous_generation),
                    "observed_generation": int(observed_generation),
                    "persistence_barrier": copy.deepcopy(barrier),
                    "survival_witness_source": "PHOTONS_FRAGMENT",
                    "survival_witness_received_at_utc": live_received_utc,
                    "survival_witness_age_s": (
                        None
                        if live_age_s is None
                        else round(float(live_age_s), 3)
                    ),
                    "survival_floor": copy.deepcopy(live_witness.get("floor")),
                    "producer_mutated": False,
                    "teensy_rpc_used": bool(ppb_live_refresh["teensy_rpc_used"]),
                    "ppb_live_refresh": copy.deepcopy(ppb_live_refresh),
                    "completed_at_utc": _utc_now_z(),
                }
            _set_operational_state(
                OPERATIONAL_STATE_RUNNING,
                reason="surviving_producer_reattached",
                source="RUNTIME_GENERATION_MONITOR",
                details=copy.deepcopy(_runtime_recovery_last),
            )
            _request_incomplete_ppb_reacquisition(
                "RUNTIME_SURVIVING_PRODUCER_REATTACH"
            )
            logging.info(
                "✅ [photons/ambient restore] transport generation=%d reattached to "
                "the surviving PHOTONS producer from PHOTONS_FRAGMENT with zero Teensy RPC",
                int(observed_generation),
            )
            return

        # The stream did not prove a healthy survivor.  REPORT_RECOVERY is now a
        # fallback court for the newborn/held or otherwise ambiguous case only.
        report = _fetch_teensy_recovery_report()
        if not bool(report.get("enabled")):
            # Honor an explicit DISABLE observed after a transport change.
            # Ambient recovery must not override the operator or mistake silence
            # for an enabled producer awaiting detector activation and restore.
            _subsystem_lifecycle_known.set()
            _subsystem_enabled.clear()
            _campaign_control_ready.clear()
            _runtime_recovery_hold.set()
            _ppb_checkpoint_reacquire_requested.clear()
            _clear_recovery_proof_custody()
            _runtime_recovery_generation = int(observed_generation)
            with _state_lock:
                _runtime_recovery_last = {
                    "mode": "FIRMWARE_DISABLED",
                    "previous_generation": int(previous_generation),
                    "observed_generation": int(observed_generation),
                    "persistence_barrier": copy.deepcopy(barrier),
                    "producer_mutated": False,
                    "completed_at_utc": _utc_now_z(),
                }
            _recovery_status_set(
                "DISABLED", reason="firmware_disabled_after_transport_change"
            )
            _set_operational_state(
                OPERATIONAL_STATE_DISABLED,
                reason="firmware_disabled_after_transport_change",
                source="RUNTIME_GENERATION_MONITOR",
                details=copy.deepcopy(_runtime_recovery_last),
            )
            logging.info(
                "⏹️ [photons/ambient restore] firmware is DISABLED on generation=%d; "
                "waiting for explicit PHOTONS.ENABLE",
                int(observed_generation),
            )
            return
        if bool(report.get("publication_started")) and live_fragment is None:
            # No canonical row was observed in the bounded window, but firmware says
            # publication survived. Preserve the prior non-mutating behavior rather
            # than inventing producer death from transport silence alone.
            _runtime_recovery_hold.clear()
            _campaign_control_ready.set()
            _runtime_recovery_generation = int(observed_generation)
            with _state_lock:
                _runtime_recovery_surviving_reattach_count += 1
                _runtime_recovery_last = {
                    "mode": "SURVIVING_PRODUCER_REATTACH_FALLBACK_REPORT",
                    "previous_generation": int(previous_generation),
                    "observed_generation": int(observed_generation),
                    "persistence_barrier": copy.deepcopy(barrier),
                    "producer_mutated": False,
                    "teensy_rpc_used": True,
                    "completed_at_utc": _utc_now_z(),
                }
            _set_operational_state(
                OPERATIONAL_STATE_RUNNING,
                reason="surviving_producer_reattached_fallback_report",
                source="RUNTIME_GENERATION_MONITOR",
                details=copy.deepcopy(_runtime_recovery_last),
            )
            return

        # A newborn Teensy is intentionally silent: firmware publication remains
        # held until this Pi supplies one explicit recovery verdict.
        # Retire any queued prefix that never crossed the canonical/durable court.
        retired = _retire_fragment_queue_via_owner("AMBIENT_PRODUCER_RESURRECTION")
        with _state_lock:
            _runtime_recovery_rows_retired += int(retired)
        logging.error(
            "🧭 [photons/ambient restore] generation=%d is a newborn held producer; "
            "retired %d uncustodied ingress row(s) and restoring from the newest "
            "durable PHOTONS boundary",
            int(observed_generation),
            int(retired),
        )

        recovery = _perform_phase5_recovery()
        current_generation = _runtime_teensy_rpc_generation()
        if current_generation != int(observed_generation):
            raise RuntimeError(
                "Teensy RPC generation changed again before PHOTONS ambient recovery completed: "
                f"expected={observed_generation} observed={current_generation}"
            )

        _runtime_recovery_hold.clear()
        _campaign_control_ready.set()
        _runtime_recovery_generation = int(observed_generation)
        with _state_lock:
            _runtime_recovery_last = {
                "mode": "AMBIENT_PRODUCER_RESURRECTION",
                "previous_generation": int(previous_generation),
                "observed_generation": int(observed_generation),
                "persistence_barrier": copy.deepcopy(barrier),
                "retired_ingress_rows": int(retired),
                "recovery": copy.deepcopy(recovery),
                "producer_mutated": bool(recovery.get("producer_mutated", True)),
                "completed_at_utc": _utc_now_z(),
            }
        _set_operational_state(
            OPERATIONAL_STATE_RUNNING,
            reason="ambient_producer_resurrection_complete",
            source="RUNTIME_GENERATION_MONITOR",
            details=copy.deepcopy(_runtime_recovery_last),
        )
        proof = recovery.get("proof") if isinstance(recovery.get("proof"), dict) else {}
        logging.info(
            "✅ [photons/ambient restore] producer resurrection complete on generation=%d: "
            "mode=%s source_detail=%s source_update=%s -> durable proof update=%s",
            int(observed_generation),
            recovery.get("mode") or "unknown",
            recovery.get("source_detail_id") or "none",
            recovery.get("source_update_count") or "n/a",
            proof.get("update_count") or "n/a",
        )
    except Exception:
        with _state_lock:
            _runtime_recovery_failure_count += 1
        raise


def _runtime_teensy_generation_monitor_step() -> None:
    """Classify one transport observation under exclusive lifecycle ownership."""
    global _runtime_recovery_generation

    # ENABLE/DISABLE own the same lock across their physical and durable cutover.
    # Re-read both lifecycle and generation after acquiring it: an observation
    # made before a waiting operator transition cannot authorize a second restore.
    with _subsystem_lifecycle_lock:
        if _hard_failure_active():
            return

        # DISABLE is an operator-authored lifecycle boundary, not an outage.
        # Keep the transport generation baseline current, but never launch
        # ambient producer recovery while PHOTONS is deliberately defeated.
        if _subsystem_lifecycle_known.is_set() and not _subsystem_enabled.is_set():
            try:
                observed = _runtime_teensy_rpc_generation()
            except Exception:
                observed = None
            if observed is not None:
                _runtime_recovery_generation = int(observed)
            return

        try:
            observed = _runtime_teensy_rpc_generation()
        except Exception:
            logging.exception("⚠️ [photons/ambient restore] runtime RPC-generation read failed")
            return
        if observed is None or observed == _runtime_recovery_generation:
            return

        previous = int(_runtime_recovery_generation)
        target = int(observed)
        try:
            _runtime_reconcile_teensy_generation(previous, target)
        except Exception as exc:
            # A second transport loss while recovery is in flight invalidates the
            # attempt but is not a scientific contradiction.  Keep authorship held
            # and wait for the next proved generation.  A failure on the still-live
            # target generation is semantic and therefore terminal.
            try:
                current = _runtime_teensy_rpc_generation()
            except Exception:
                current = None
            if current is None or current != target:
                logging.warning(
                    "⚠️ [photons/ambient restore] recovery on generation=%d was "
                    "invalidated by another transport boundary: %s; awaiting reattach",
                    target,
                    exc,
                )
                return
            _enter_hard_failure(
                "ambient_producer_recovery_failed",
                {
                    "previous_generation": previous,
                    "observed_generation": target,
                    "error": str(exc),
                    "recovery": _recovery_report_surface(),
                },
                source="PHOTONS_RUNTIME_RECOVERY",
            )


def _runtime_teensy_generation_monitor_loop() -> None:
    """Reconcile proved PUBSUB generation changes without replaying RPC intent."""
    _runtime_recovery_monitor_started.set()
    logging.info(
        "🚀 [photons] Teensy producer-lifetime monitor started generation=%d",
        int(_runtime_recovery_generation),
    )
    # Queue health is independent of optical amplitude and campaign state.
    next_warning = 0.0
    backlog_reported = False
    while True:
        _runtime_teensy_generation_monitor_step()
        now = time.monotonic()
        ingress, persistence = _fragment_queue.qsize(), _persist_queue.qsize()
        delayed = ingress >= 10 or persistence >= 60
        if delayed and now >= next_warning:
            logging.warning("[photons/backlog] ingress=%d persistence=%d; historical rows retained",
                            ingress, persistence)
            next_warning = now + 60.0
            backlog_reported = True
        elif not delayed and backlog_reported:
            logging.info("[photons/backlog] queues recovered ingress=%d persistence=%d",
                         ingress, persistence)
            backlog_reported = False
        time.sleep(PHOTONS_RUNTIME_RECOVERY_POLL_S)


def _start_runtime_teensy_generation_monitor(initial_generation: int) -> None:
    global _runtime_recovery_generation
    if initial_generation <= 0:
        raise RuntimeError("PHOTONS runtime generation monitor requires positive generation")
    _runtime_recovery_generation = int(initial_generation)
    if _runtime_recovery_monitor_started.is_set():
        return
    threading.Thread(
        target=_runtime_teensy_generation_monitor_loop,
        daemon=True,
        name="photons-teensy-generation",
    ).start()

def _start_workers() -> None:
    if not _state_worker_started.is_set():
        threading.Thread(
            target=_state_loop,
            daemon=True,
            name="photons-state",
        ).start()
    if not _persistence_worker_started.is_set():
        threading.Thread(
            target=_persistence_loop,
            daemon=True,
            name="photons-persistence",
        ).start()
    if not _ppb_checkpoint_reacquire_worker_started.is_set():
        threading.Thread(
            target=_ppb_checkpoint_reacquire_loop,
            daemon=True,
            name="photons-ppb-reacquire",
        ).start()


def on_publication(topic: str, payload: Payload) -> None:
    """Execute one publication that PUBSUB already routed to PI:PHOTONS."""
    if topic != PHOTONS_FRAGMENT_TOPIC:
        raise RuntimeError(f"PI:PHOTONS received unexpected static route topic {topic!r}")
    on_photons_fragment(payload)


# ---------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------

def _campaign_control_gate(command: str) -> Optional[Dict[str, Any]]:
    if _hard_failure_active():
        return {
            "success": False,
            "message": f"{command} unavailable while PHOTONS is latched in HARD_FAILURE",
            "payload": {"operational_state": _operational_state_snapshot()},
        }
    if _subsystem_lifecycle_known.is_set() and not _subsystem_enabled.is_set():
        return {
            "success": False,
            "message": f"{command} unavailable while PHOTONS is DISABLED",
            "payload": {"subsystem": _subsystem_lifecycle_surface()},
        }
    if _campaign_control_ready.is_set():
        return None
    return {
        "success": False,
        "message": f"{command} unavailable while LANTERN startup classification is in progress",
    }


def cmd_enable(args: Optional[dict]) -> Dict[str, Any]:
    """Admit PHOTONS physically, then complete the existing durable recovery court."""
    with _subsystem_lifecycle_lock:
        if _hard_failure_active():
            return {
                "success": False,
                "message": "PHOTONS ENABLE refused while subsystem is latched in HARD_FAILURE",
                "payload": {"operational_state": _operational_state_snapshot()},
            }

        _wait_for_startup_infrastructure()
        try:
            report = _fetch_teensy_recovery_report()
        except Exception as exc:
            return {"success": False, "message": f"PHOTONS ENABLE preflight failed: {exc}"}

        if (
            bool(report.get("enabled"))
            and report["publication_started"] is True
            and report["proof_committed"] is True
            and report["proof_pending"] is False
            and _subsystem_enabled.is_set()
            and _operational_state_snapshot().get("state") == OPERATIONAL_STATE_RUNNING
            and _campaign_control_ready.is_set()
        ):
            return {
                "success": True,
                "message": "PHOTONS is already ENABLED",
                "payload": {
                    "status": "already_enabled",
                    "subsystem": _subsystem_lifecycle_surface(),
                    "operational_state": _operational_state_snapshot(),
                },
            }

        # Firmware owns the configured laps/second; no-argument ENABLE must
        # preserve that setting rather than overwrite it with a Pi default.
        enable_args = copy.deepcopy(args or {})
        try:
            firmware_enable = (
                {"status": "already_enabled", **copy.deepcopy(report)}
                if bool(report.get("enabled"))
                else _request_teensy_subsystem_command(
                    "ENABLE",
                    accepted_statuses={"enabled", "already_enabled"},
                    args=enable_args,
                )
            )
        except Exception as exc:
            return {"success": False, "message": f"PHOTONS ENABLE failed: {exc}"}

        _subsystem_lifecycle_known.set()
        _subsystem_enabled.set()
        _campaign_control_ready.clear()
        _runtime_recovery_hold.set()
        _ppb_checkpoint_reacquire_requested.clear()
        _clear_recovery_proof_custody()
        _set_operational_state(
            OPERATIONAL_STATE_RECOVERING,
            reason="operator_enable",
            source="PHOTONS.ENABLE",
            details={"firmware": copy.deepcopy(firmware_enable)},
        )

        try:
            # A previous DISABLE may have interrupted Pi cleanup after firmware
            # was already quiescent. Retire stale process-local rows before the
            # recovery court can admit new producer testimony.
            _enter_maintenance_queue_hold("ENABLE")
            try:
                _retire_fragment_queue_via_owner("ENABLE_CUTOVER")
                _retire_persist_queue_via_owner("ENABLE_CUTOVER")
            finally:
                _leave_maintenance_queue_hold()

            _runtime_recovery_hold.clear()
            recovery, initial_generation = _startup_phase5_recovery_with_generation_retry(
                operator_enable_args=enable_args
            )
            if recovery.get("mode") == "COMMISSIONING_HOLD":
                raise RuntimeError(
                    "PHOTONS recovery remained in COMMISSIONING_HOLD after ENABLE"
                )
        except Exception as exc:
            # Fail closed. ENABLE never leaves a half-admitted optical producer.
            try:
                _request_teensy_subsystem_command(
                    "DISABLE", accepted_statuses={"disabled", "already_disabled"}
                )
            except Exception:
                logging.exception(
                    "⚠️ [photons] ENABLE rollback could not prove Teensy DISABLE"
                )
            _subsystem_enabled.clear()
            _subsystem_lifecycle_known.set()
            _campaign_control_ready.clear()
            _runtime_recovery_hold.set()
            _clear_recovery_proof_custody()
            _recovery_status_set("DISABLED", reason="enable_failed", error=str(exc))
            _set_operational_state(
                OPERATIONAL_STATE_DISABLED,
                reason="enable_failed_closed",
                source="PHOTONS.ENABLE",
                details={"error": str(exc)},
            )
            return {
                "success": False,
                "message": f"PHOTONS ENABLE failed closed: {exc}",
                "payload": {
                    "status": "disabled",
                    "subsystem": _subsystem_lifecycle_surface(),
                    "operational_state": _operational_state_snapshot(),
                },
            }

        _campaign_control_ready.set()
        _runtime_recovery_hold.clear()
        _set_operational_state(
            OPERATIONAL_STATE_RUNNING,
            reason="operator_enable_complete",
            source="PHOTONS.ENABLE",
        )
        if recovery.get("mode") == "LIVE_PRODUCER_ADOPT":
            _request_incomplete_ppb_reacquisition(
                "OPERATOR_ENABLE_SURVIVING_PRODUCER"
            )
        _start_runtime_teensy_generation_monitor(initial_generation)
        return {
            "success": True,
            "message": "PHOTONS ENABLED",
            "payload": {
                "status": "enabled",
                "firmware": copy.deepcopy(firmware_enable),
                "recovery": copy.deepcopy(recovery),
                "subsystem": _subsystem_lifecycle_surface(),
                "operational_state": _operational_state_snapshot(),
            },
        }


def cmd_disable(_: Optional[dict]) -> Dict[str, Any]:
    """Defeat PHOTONS without pretending the system-level boundary is campaign STOP."""
    with _subsystem_lifecycle_lock:
        if _repair_active():
            return {
                "success": False,
                "message": "PHOTONS DISABLE refused while REPAIR owns producer recovery",
            }
        if not _hard_failure_active():
            with _campaign_lock:
                start_boundary_pending = (
                    _active_campaign is not None
                    and _active_campaign.get("start_after_sequence") is None
                )
                if start_boundary_pending or _closing_campaigns:
                    return {
                        "success": False,
                        "message": (
                            "PHOTONS DISABLE refused while a campaign boundary is pending; "
                            "wait for the START/STOP/flash-cut boundary to settle"
                        ),
                    }

        prior_hold = _runtime_recovery_hold.is_set()
        prior_campaign_ready = _campaign_control_ready.is_set()
        _campaign_control_ready.clear()
        _runtime_recovery_hold.set()

        _enter_maintenance_queue_hold("DISABLE")
        try:
            try:
                firmware = _request_teensy_subsystem_command(
                    "DISABLE", accepted_statuses={"disabled", "already_disabled"}
                )
            except Exception as exc:
                if not prior_hold:
                    _runtime_recovery_hold.clear()
                if prior_campaign_ready:
                    _campaign_control_ready.set()
                return {"success": False, "message": f"PHOTONS DISABLE failed: {exc}"}

            # Firmware acceptance is the subsystem cutover.  Publish that fact
            # to the Pi before administrative queue cleanup so a cleanup error
            # can never resurrect ambient recovery against a physically disabled
            # producer.
            _subsystem_enabled.clear()
            _subsystem_lifecycle_known.set()
            _campaign_control_ready.clear()
            _runtime_recovery_hold.set()
            _ppb_checkpoint_reacquire_requested.clear()
            _clear_recovery_proof_custody()

            ingress_retired = 0
            persistence_retired = 0
            retirement_error: Optional[str] = None
            try:
                ingress_retired = _retire_fragment_queue_via_owner("DISABLE")
                persistence_retired = _retire_persist_queue_via_owner("DISABLE")
            except Exception as exc:
                retirement_error = str(exc)
                logging.exception(
                    "⚠️ [photons] DISABLE completed in firmware but Pi queue retirement failed"
                )
        finally:
            _leave_maintenance_queue_hold()

        _recovery_status_set(
            "DISABLED",
            reason="operator_disable",
            fragment_ingress_retired=int(ingress_retired),
            pending_persistence_retired=int(persistence_retired),
            queue_retirement_error=retirement_error,
        )
        _set_operational_state(
            OPERATIONAL_STATE_DISABLED,
            reason="operator_disable",
            source="PHOTONS.DISABLE",
            details={
                "firmware": copy.deepcopy(firmware),
                "fragment_ingress_retired": int(ingress_retired),
                "pending_persistence_retired": int(persistence_retired),
                "queue_retirement_error": retirement_error,
                "campaign_state_preserved": True,
            },
        )
        return {
            "success": True,
            "message": (
                "PHOTONS DISABLED"
                + ("; Pi queue cleanup reported a warning" if retirement_error else "")
            ),
            "payload": {
                "status": "disabled",
                "firmware": copy.deepcopy(firmware),
                "fragment_ingress_retired": int(ingress_retired),
                "pending_persistence_retired": int(persistence_retired),
                "queue_retirement_error": retirement_error,
                "campaign_state_preserved": True,
                "subsystem": _subsystem_lifecycle_surface(),
                "operational_state": _operational_state_snapshot(),
            },
        }


def _uses_rise_only(campaign):
    if campaign is None:
        return _nor14_rise
    return (campaign.get("lap_model") in (nor12r.Q_MODEL, nor12r.HIGH1_MODEL)
            and (campaign.get("nor14_pin") or {}).get("lap_policy") == nor12r.RISE_ONLY)


def cmd_start(args: Optional[dict]) -> dict:
    """START a cold LANTERN campaign or hot-cut the active campaign."""
    global _active_campaign
    global _closing_campaigns
    global _campaign_start_count
    global _flash_cut_count
    global _last_campaign_transition

    busy = _campaign_control_gate("START")
    if busy is not None:
        return busy

    campaign_name = str((args or {}).get("campaign") or "").strip()
    if not campaign_name:
        return {"success": False, "message": "START requires 'campaign' argument"}

    try:
        latest_photons = _latest_canonical_photons_snapshot()
    except Exception as exc:
        return {"success": False, "message": str(exc)}

    # Preserve the QFI4 acquisition check. Optical coverage is reported
    # separately and cannot prevent collecting a RAW control measurement.
    latest_lap = latest_photons.get("nor12r", {})
    use15 = latest_lap.get("model") == nor15.NOR15_MODEL
    if use15 and latest_lap.get("lap_ns") is None:
        return dict(success=False, message="NOR15 unavailable: " + latest_lap["reason"])
    if latest_lap.get("schema") == nor12r.Q_SCHEMA:
        raw = latest_lap["raw_ns"]
        anchor = _lap_bookend(latest_photons, LANTERN_LAP_BOOKEND_WINDOW, raw=True)
    elif latest_lap.get("schema") == nor12r.RAW_SCHEMA:
        raw = latest_lap["lap_ns"]
        anchor = _lap_bookend(latest_photons, LANTERN_LAP_BOOKEND_WINDOW)
    else:
        return {"success": False, "message": "Wait for the new RAW acquisition before START"}
    if raw is None or anchor is None:
        return {"success": False, "message": "Wait for a current RAW LAP before START"}

    with _campaign_lock:
        rise = _uses_rise_only(_active_campaign)
        if rise != (latest_lap.get("policy") == nor12r.RISE_ONLY):
            return dict(success=False, message="Wait for the selected NOR14_RISE mode to publish")
        if rise and (latest_lap.get("schema") != nor12r.Q_SCHEMA
                     or latest_lap.get("lap_ns") is None
                     or _lap_bookend(latest_photons, LANTERN_LAP_BOOKEND_WINDOW) is None):
            return dict(success=False, message="Wait for a measured RISE_ONLY LAP and bookend")
        if use15 != _nor15_enabled:
            return dict(success=False, message="Wait for the selected LAP model to publish")
        if not _current_drive_receipt(latest_photons):
            return dict(success=False, message="Wait for a fragment with the current drive and comparator")
        if _closing_campaigns:
            return {
                "success": False,
                "message": "Previous LANTERN STOP/Flash Cut is still awaiting its final firmware row",
            }

        previous = copy.deepcopy(_active_campaign) if _active_campaign is not None else None
        flash_cut = previous is not None
        if flash_cut and str(previous.get("campaign") or "") == campaign_name:
            return {
                "success": False,
                "message": f"Campaign '{campaign_name}' is already active — choose a new name",
            }

        pin = nor15.pin(latest_photons["laser_dac"]) if use15 else _calibration.pin()
        if rise:
            axis = nor12r.HIGH1_MODEL if pin.get("sensor") == "high1" else nor12r.Q_MODEL
            if use15 or latest_lap.get("model") != axis or pin.get("error"):
                return dict(success=False, message="Wait for a matching RISE_ONLY calibration")
            # Keep the calibration policy and revision available for recovery.
            pin = dict(pin, lap_policy=nor12r.RISE_ONLY)
            drive = latest_photons["laser_dac"]
            if drive.get("threshold_mv") == 341:
                pin.update(rise_drive=drive["mode"], rise_target_q=drive.get("servo_target_q"))
        threshold = latest_photons["laser_dac"]["threshold_mv"]
        if pin.setdefault("threshold_mv", threshold) != threshold:
            return dict(success=False, message="Select a calibration matching the current comparator before START")
        if not rise and threshold == 341:
            # A stopped servo can already have a matching MANUAL receipt
            # while the selected NOR14 curve has no usable LAP.
            if latest_lap.get("lap_ns") is None:
                return dict(success=False, message="Wait for a measured 341 mV LAP before START")
            # A hot cut may pin a newer committed fit than the closing LAP.
            if latest_photons["laser_dac"]["mode"] == "SERVO_Q" and (
                    pin.get("error") or not pin["revision"] or pin["sensor"] not in nor12r.NOR14_MODELS
                    or latest_lap.get("model") != nor12r.NOR14_MODELS[pin["sensor"]]
                    or latest_lap.get("profile") != pin["profile"]
                    or latest_lap.get("application") != "APPLIED" or latest_lap.get("quality") == "PRIOR"
                    or _lap_bookend(latest_photons, LANTERN_LAP_BOOKEND_WINDOW) is None):
                return dict(success=False, message="Wait for a learned 341 mV NOR14 LAP and bookend before START")
        started_at = _utc_now_z()
        start_location = copy.deepcopy(latest_photons.get("location") or {})
        temperature_monitor = new_campaign_temperature(None, _pd_settings())

        try:
            with open_db(row_dict=True) as conn:
                cur = conn.cursor()
                if not flash_cut:
                    cur.execute(
                        """
                        SELECT id, campaign
                        FROM campaign_master
                        WHERE campaign_type = %s
                          AND active = true
                        ORDER BY ts DESC, id DESC
                        LIMIT 1
                        """,
                        (CAMPAIGN_TYPE_LANTERN,),
                    )
                    active = cur.fetchone()
                    if active is not None:
                        return {
                            "success": False,
                            "message": (
                                f"Database already has active LANTERN campaign "
                                f"'{active['campaign']}' (id={active['id']})"
                            ),
                        }

                cur.execute(
                    """
                    SELECT id, active
                    FROM campaign_master
                    WHERE campaign_type = %s
                      AND campaign = %s
                    ORDER BY ts DESC, id DESC
                    LIMIT 1
                    """,
                    (CAMPAIGN_TYPE_LANTERN, campaign_name),
                )
                existing = cur.fetchone()
                if existing is not None:
                    return {
                        "success": False,
                        "message": (
                            f"Campaign '{campaign_name}' already exists "
                            f"(id={existing['id']}); DELETE it first or choose a new name"
                        ),
                    }

                if flash_cut:
                    cur.execute(
                        """
                        UPDATE campaign_master
                        SET active = false,
                            payload = payload || jsonb_build_object(
                                'stopped_at', to_jsonb(%s::text),
                                'stop_boundary_pending', to_jsonb(true),
                                'stop_boundary_contract',
                                    to_jsonb('TEENSY_FINAL_PUBLISHED_CAMPAIGN_FRAGMENT'::text),
                                'flash_cut_to', to_jsonb(%s::text)
                            )
                        WHERE id = %s
                          AND campaign_type = %s
                          AND campaign = %s
                          AND active = true
                        """,
                        (
                            started_at,
                            campaign_name,
                            int(previous["campaign_id"]),
                            CAMPAIGN_TYPE_LANTERN,
                            previous["campaign"],
                        ),
                    )
                    if cur.rowcount != 1:
                        raise RuntimeError("hot START did not retire exactly one active LANTERN master")

                master_payload = {
                    "schema": LANTERN_MASTER_SCHEMA,
                    "campaign_type": CAMPAIGN_TYPE_LANTERN,
                    "nor14_pin": pin,
                    "started_at": started_at,
                    "boundary_contract": "TEENSY_AUTHORED_PUBLISHED_FRAGMENT_BOUNDARY",
                    "start_boundary_pending": True,
                    "lap_bookend_window": LANTERN_LAP_BOOKEND_WINDOW,
                    "lap_model": (nor15.NOR15_MODEL if use15 else
                                  nor12r.HIGH1_MODEL if pin.get("sensor") == "high1" else nor12r.Q_MODEL),
                    "instrument_always_on": True,
                    "starts_physical_measurement": False,
                    "location": start_location,
                    "temperature_monitor": temperature_monitor,
                }
                if flash_cut:
                    master_payload.update({
                        "flash_cut_from": previous["campaign"],
                        "flash_cut_pending": True,
                        "flash_cut_armed_at": started_at,
                        "flash_cut_preserves_instrument_statistics": True,
                    })

                cur.execute(
                    """
                    INSERT INTO campaign_master (
                        campaign_type,
                        campaign,
                        active,
                        payload
                    )
                    VALUES (%s, %s, true, %s::jsonb)
                    RETURNING id
                    """,
                    (
                        CAMPAIGN_TYPE_LANTERN,
                        campaign_name,
                        json.dumps(master_payload, separators=(",", ":")),
                    ),
                )
                created = cur.fetchone()
                if created is None:
                    raise RuntimeError("LANTERN campaign_master insert returned no id")
                campaign_id = int(created["id"])
        except Exception as exc:
            logging.exception("❌ [photons] LANTERN START database preparation failed")
            return {"success": False, "message": str(exc)}

        closing: Optional[Dict[str, Any]] = None
        if flash_cut:
            closing = copy.deepcopy(previous)
            closing["stopped_at"] = started_at
            closing["stop_boundary_pending"] = True
            closing["flash_cut_to"] = campaign_name
            _closing_campaigns.append(closing)

        _active_campaign = {
            "nor14_pin": master_payload["nor14_pin"],
            "campaign": campaign_name,
            "campaign_id": campaign_id,
            "started_at": started_at,
            "start_after_sequence": None,
            "firmware_public_count": 0,
            "lap_bookend_window": master_payload["lap_bookend_window"],
            "lap_model": master_payload["lap_model"],
            "temperature_monitor": temperature_monitor,
            **({"flash_cut_from": previous["campaign"]} if flash_cut else {}),
        }

        try:
            teensy_response = _request_teensy_campaign_command(
                "START",
                campaign=campaign_name,
                accepted_statuses=TEENSY_CAMPAIGN_START_ACCEPTED_STATUSES,
            )
        except Exception as exc:
            # Firmware did not accept the boundary. Restore the Pi lifecycle and DB
            # atomically enough that no false campaign ownership remains visible.
            _active_campaign = previous
            if closing is not None:
                closing_id = int(closing["campaign_id"])
                _closing_campaigns = [
                    item for item in _closing_campaigns
                    if int(item["campaign_id"]) != closing_id
                ]
            try:
                with open_db() as conn:
                    cur = conn.cursor()
                    cur.execute(
                        """
                        DELETE FROM campaign_master
                        WHERE id = %s
                          AND campaign_type = %s
                          AND campaign = %s
                        """,
                        (campaign_id, CAMPAIGN_TYPE_LANTERN, campaign_name),
                    )
                    if flash_cut:
                        cur.execute(
                            """
                            UPDATE campaign_master
                            SET active = true,
                                payload = payload
                                    - 'stopped_at'
                                    - 'stop_boundary_pending'
                                    - 'stop_boundary_contract'
                                    - 'flash_cut_to'
                            WHERE id = %s
                              AND campaign_type = %s
                              AND campaign = %s
                            """,
                            (
                                int(previous["campaign_id"]),
                                CAMPAIGN_TYPE_LANTERN,
                                previous["campaign"],
                            ),
                        )
            except Exception:
                logging.exception(
                    "💥 [photons] failed to roll back LANTERN DB after Teensy START rejection"
                )
            logging.exception("❌ [photons] Teensy PHOTONS.START failed")
            return {"success": False, "message": str(exc)}

    teensy_payload = (
        teensy_response.get("payload")
        if isinstance(teensy_response.get("payload"), dict)
        else {}
    )
    transition = {
        "action": "FLASH_CUT" if flash_cut else "START",
        "at_utc": started_at,
        "campaign": campaign_name,
        "campaign_id": campaign_id,
        "previous_campaign": previous.get("campaign") if flash_cut else None,
        "boundary_pending": True,
        "teensy_status": teensy_payload.get("status"),
    }
    with _state_lock:
        _campaign_start_count += 1
        if flash_cut:
            _flash_cut_count += 1
        _last_campaign_transition = copy.deepcopy(transition)

    logging.info(
        "%s [photons] LANTERN %s campaign='%s' id=%d armed on Teensy; boundary pending",
        "⚡" if flash_cut else "▶️",
        "FLASH_CUT" if flash_cut else "START",
        campaign_name,
        campaign_id,
    )
    return {
        "success": True,
        "message": "OK",
        "payload": {
            "campaign_type": CAMPAIGN_TYPE_LANTERN,
            "campaign": campaign_name,
            "campaign_id": campaign_id,
            "nor14_pin": master_payload["nor14_pin"],
            "lap_model": master_payload["lap_model"],
            "flash_cut": flash_cut,
            "previous_campaign": previous.get("campaign") if flash_cut else None,
            "boundary_pending": True,
            "teensy_status": teensy_payload.get("status"),
            "instrument_always_on": True,
            "physical_measurement_changed": False,
            "instrument_statistics_preserved": True,
        },
    }


def cmd_flash_cut(args: Optional[dict]) -> dict:
    """Explicit CLOCKS-parity hot cut; START on an active campaign uses the same path."""
    busy = _campaign_control_gate("FLASH_CUT")
    if busy is not None:
        return busy
    with _campaign_lock:
        if _active_campaign is None:
            return {"success": False, "message": "FLASH_CUT requires an active LANTERN campaign"}
        if _closing_campaigns:
            return {
                "success": False,
                "message": "FLASH_CUT unavailable while a prior final boundary is pending",
            }
    return cmd_start(args)


def cmd_stop(_: Optional[dict]) -> dict:
    """STOP after one final Teensy-authored LANTERN fragment."""
    global _active_campaign
    global _closing_campaigns
    global _campaign_stop_count
    global _last_campaign_transition

    busy = _campaign_control_gate("STOP")
    if busy is not None:
        return busy

    with _campaign_lock:
        if _closing_campaigns:
            return {
                "success": False,
                "message": "STOP unavailable while a prior LANTERN final/Flash Cut boundary is pending",
            }
        if _active_campaign is None:
            return {"success": False, "message": "No active LANTERN campaign"}

        closing = copy.deepcopy(_active_campaign)
        stopped_at = _utc_now_z()
        closing["stopped_at"] = stopped_at
        closing["stop_boundary_pending"] = True

        try:
            teensy_response = _request_teensy_campaign_command(
                "STOP",
                accepted_statuses=TEENSY_CAMPAIGN_STOP_ACCEPTED_STATUSES,
            )
        except Exception as exc:
            logging.exception("❌ [photons] Teensy PHOTONS.STOP failed")
            return {"success": False, "message": str(exc)}

        # Firmware now owns the pending final boundary.  Move the Pi lifecycle to
        # the closing set before releasing the lock so the ordered state worker can
        # attach durable identity to that final firmware row.
        _closing_campaigns.append(closing)
        _active_campaign = None

        try:
            with open_db() as conn:
                cur = conn.cursor()
                cur.execute(
                    """
                    UPDATE campaign_master
                    SET active = false,
                        payload = payload || jsonb_build_object(
                            'stopped_at', to_jsonb(%s::text),
                            'stop_boundary_pending', to_jsonb(true),
                            'stop_boundary_contract',
                                to_jsonb('TEENSY_FINAL_PUBLISHED_CAMPAIGN_FRAGMENT'::text)
                        )
                    WHERE id = %s
                      AND campaign_type = %s
                      AND campaign = %s
                      AND active = true
                    """,
                    (
                        stopped_at,
                        int(closing["campaign_id"]),
                        CAMPAIGN_TYPE_LANTERN,
                        closing["campaign"],
                    ),
                )
                if cur.rowcount != 1:
                    raise RuntimeError(
                        "active LANTERN campaign_master was not stopped exactly once"
                    )
        except Exception as exc:
            # The physical STOP has already been accepted.  Keep the closing
            # lifecycle in memory so the final firmware row remains attributable;
            # persistence of that row will also force the master inactive.
            logging.exception(
                "⚠️ [photons] LANTERN STOP DB update failed after firmware accepted STOP; "
                "final campaign-row persistence will converge the master"
            )
            db_transition_error = str(exc)
        else:
            db_transition_error = None

    teensy_payload = (
        teensy_response.get("payload")
        if isinstance(teensy_response.get("payload"), dict)
        else {}
    )
    transition = {
        "action": "STOP",
        "at_utc": stopped_at,
        "campaign": closing["campaign"],
        "campaign_id": int(closing["campaign_id"]),
        "stop_boundary_pending": True,
        "teensy_status": teensy_payload.get("status"),
        "database_transition_error": db_transition_error,
    }
    with _state_lock:
        _campaign_stop_count += 1
        _last_campaign_transition = copy.deepcopy(transition)

    logging.info(
        "⏹️ [photons] LANTERN STOP campaign='%s' id=%d armed on Teensy; "
        "final firmware boundary pending",
        closing["campaign"],
        int(closing["campaign_id"]),
    )
    return {
        "success": True,
        "message": "OK",
        "payload": {
            "campaign_type": CAMPAIGN_TYPE_LANTERN,
            "campaign": closing["campaign"],
            "campaign_id": int(closing["campaign_id"]),
            "stop_boundary_pending": True,
            "teensy_status": teensy_payload.get("status"),
            "database_transition_error": db_transition_error,
            "instrument_always_on": True,
            "physical_measurement_changed": False,
        },
    }


def _pending_persist_campaign_names() -> set[str]:
    """Return campaign names already canonicalized but not yet persisted."""
    return _persist_queue.campaign_names()


def _drain_queue(q: queue.Queue) -> int:
    """Owner-internal drain; use the owner handoff after worker custody begins."""
    if isinstance(q, PersistenceQueue):
        return q.discard_pending()
    drained = 0
    while True:
        try:
            q.get_nowait()
        except queue.Empty:
            break
        drained += 1
    return drained


def _maintenance_requires_stopped(command: str) -> Optional[Dict[str, Any]]:
    busy = _campaign_control_gate(command)
    if busy is not None:
        return busy
    with _campaign_lock:
        if _active_campaign is not None:
            return {
                "success": False,
                "message": f"{command} requires LANTERN STOP; active campaign is '{_active_campaign['campaign']}'",
            }
        if _closing_campaigns:
            return {
                "success": False,
                "message": f"{command} unavailable while a final LANTERN firmware row is pending",
            }
    return None


def cmd_clear(_: Optional[dict]) -> Dict[str, Any]:
    """Delete all current LANTERN masters/details at one worker-serialized boundary."""
    global _clear_count
    global _last_maintenance

    busy = _maintenance_requires_stopped("CLEAR")
    if busy is not None:
        return busy

    with _maintenance_control_lock:
        _enter_maintenance_queue_hold("CLEAR")
        try:
            try:
                with _maintenance_lock:
                    with open_db() as conn:
                        cur = conn.cursor()
                        cur.execute(
                            "DELETE FROM campaign_detail WHERE campaign_type = %s",
                            (CAMPAIGN_TYPE_LANTERN,),
                        )
                        detail_count = int(cur.rowcount or 0)
                        cur.execute(
                            "DELETE FROM campaign_master WHERE campaign_type = %s",
                            (CAMPAIGN_TYPE_LANTERN,),
                        )
                        master_count = int(cur.rowcount or 0)
                        cur.execute(
                            "DELETE FROM config WHERE config_key IN (%s, %s)",
                            (PHOTONS_RECOVERY_CONFIG_KEY, checkpoint_io.BASE),
                        )
                    ingress_drained = _retire_fragment_queue_via_owner(
                        "CLEAR_POST_DB_CUTOVER"
                    )
                    persist_drained = _retire_persist_queue_via_owner(
                        "CLEAR_POST_DB_CUTOVER"
                    )
            except Exception as exc:
                logging.exception("❌ [photons] CLEAR failed")
                return {"success": False, "message": str(exc)}
        finally:
            _leave_maintenance_queue_hold()

    result = {
        "action": "CLEAR",
        "at_utc": _utc_now_z(),
        "campaign_type": CAMPAIGN_TYPE_LANTERN,
        "campaign_details_deleted": detail_count,
        "campaign_master_deleted": master_count,
        "fragment_ingress_drained": ingress_drained,
        "pending_persistence_drained": persist_drained,
        "legacy_photons_rows_retained": True,
        "instrument_measurement_continues": True,
    }
    with _state_lock:
        _clear_count += 1
        _last_maintenance = copy.deepcopy(result)
    logging.warning(
        "🗑️ [photons] LANTERN history cleared: %d detail row(s), %d campaign master row(s); "
        "%d queued ingress and %d pending persistence item(s) drained. "
        "The optical instrument continues measuring.",
        int(detail_count),
        int(master_count),
        int(ingress_drained),
        int(persist_drained),
    )
    return {"success": True, "message": "OK", "payload": result}


def cmd_delete(args: Optional[dict]) -> Dict[str, Any]:
    """Delete one stopped LANTERN campaign and its associated details."""
    global _delete_count
    global _last_maintenance

    campaign_name = str((args or {}).get("campaign") or "").strip()
    if not campaign_name:
        return {"success": False, "message": "DELETE requires 'campaign' argument"}

    busy = _campaign_control_gate("DELETE")
    if busy is not None:
        return busy
    with _campaign_lock:
        if _active_campaign is not None and _active_campaign.get("campaign") == campaign_name:
            return {"success": False, "message": f"Campaign '{campaign_name}' is active — STOP it first"}
        if any(item.get("campaign") == campaign_name for item in _closing_campaigns):
            return {"success": False, "message": f"Campaign '{campaign_name}' final firmware row is still pending"}

    with _maintenance_lock, _persistence_lock:
        if campaign_name in _pending_persist_campaign_names():
            return {
                "success": False,
                "message": f"Campaign '{campaign_name}' still has ordered persistence pending; retry shortly",
            }
        # The writer may have committed the final campaign row while DELETE
        # waited. Inspect recovery ownership only after crossing its boundary.
        recovery_checkpoint = _read_photons_recovery_config()
        if recovery_checkpoint is not None:
            recovery_source = _photons_recovery_source_row(recovery_checkpoint)
            if recovery_source is None:
                return {
                    "success": False,
                    "message": (
                        f"config.{PHOTONS_RECOVERY_CONFIG_KEY} has no matching durable "
                        "PHOTONS source; refusing campaign deletion"
                    ),
                }
            if str(recovery_source.get("campaign") or "") == campaign_name:
                return {
                    "success": False,
                    "message": (
                        f"Campaign '{campaign_name}' still owns current PHOTONS recovery "
                        "custody — retry after the next ambient PHOTONS row"
                    ),
                }

        try:
            with open_db(row_dict=True) as conn:
                cur = conn.cursor()
                cur.execute(
                    "DELETE FROM campaign_detail WHERE campaign_type = %s AND campaign = %s",
                    (CAMPAIGN_TYPE_LANTERN, campaign_name),
                )
                detail_count = int(cur.rowcount or 0)
                cur.execute(
                    "DELETE FROM campaign_master WHERE campaign_type = %s AND campaign = %s",
                    (CAMPAIGN_TYPE_LANTERN, campaign_name),
                )
                master_count = int(cur.rowcount or 0)
        except Exception as exc:
            logging.exception("❌ [photons] DELETE failed for campaign '%s'", campaign_name)
            return {"success": False, "message": str(exc)}

    if master_count == 0:
        return {"success": False, "message": f"No LANTERN campaign named '{campaign_name}'"}

    server_args = {"campaign_type": CAMPAIGN_TYPE_LANTERN, "campaign": campaign_name}
    try:
        server_resp = send_command(
            machine="SERVER", subsystem="SYSTEM", command="DELETE_CAMPAIGN", args=server_args
        )
    except Exception as exc:
        server_resp = {"success": False, "message": str(exc)}

    result = {
        "action": "DELETE",
        "at_utc": _utc_now_z(),
        "campaign_type": CAMPAIGN_TYPE_LANTERN,
        "campaign": campaign_name,
        "campaign_master_deleted": master_count,
        "campaign_details_deleted": detail_count,
        "server_delete_success": bool(server_resp.get("success")) if isinstance(server_resp, dict) else False,
    }
    with _state_lock:
        _delete_count += 1
        _last_maintenance = copy.deepcopy(result)
    return {"success": True, "message": "OK", "payload": result}


def cmd_truncate(args: Optional[dict]) -> Dict[str, Any]:
    """Destructively truncate all campaign history, regardless of subsystem type."""
    global _truncate_count
    global _last_maintenance

    busy = _maintenance_requires_stopped("TRUNCATE")
    if busy is not None:
        return busy

    with _maintenance_control_lock:
        _enter_maintenance_queue_hold("TRUNCATE")
        try:
            try:
                with _maintenance_lock:
                    with open_db() as conn:
                        cur = conn.cursor()
                        tables = truncate_campaign_tables(cur, (args or {}).get("lock_timeout", "30s"))
                        cur.execute(
                            "DELETE FROM config WHERE config_key IN (%s, %s, %s)",
                            ("CLOCKS_RECOVERY", PHOTONS_RECOVERY_CONFIG_KEY, checkpoint_io.BASE),
                        )
                    ingress_drained = _retire_fragment_queue_via_owner(
                        "TRUNCATE_POST_DB_CUTOVER"
                    )
                    persist_drained = _retire_persist_queue_via_owner(
                        "TRUNCATE_POST_DB_CUTOVER"
                    )
            except Exception as exc:
                logging.exception("❌ [photons] TRUNCATE failed")
                return {"success": False, "message": str(exc)}
        finally:
            _leave_maintenance_queue_hold()

    server_args = {
        "source": "PHOTONS.TRUNCATE",
        "postgres_tables_truncated": tables,
        "postgres_identity_restarted": True,
        "ambient_campaign_details_retained": False,
    }
    try:
        server_resp = send_command(
            machine="SERVER", subsystem="SYSTEM", command="TRUNCATE", args=server_args
        )
    except Exception as exc:
        logging.exception("⚠️ [photons] SERVER.SYSTEM.TRUNCATE failed after local cutover")
        server_resp = {"success": False, "message": str(exc)}

    result = {
        "action": "TRUNCATE",
        "at_utc": _utc_now_z(),
        "tables_truncated": tables,
        "identity_restarted": True,
        "ambient_campaign_details_retained": False,
        "fragment_ingress_drained": ingress_drained,
        "pending_persistence_drained": persist_drained,
        "server_truncate_success": bool(server_resp.get("success")) if isinstance(server_resp, dict) else False,
        "server_truncate_message": server_resp.get("message") if isinstance(server_resp, dict) else None,
    }
    with _state_lock:
        _truncate_count += 1
        _last_maintenance = copy.deepcopy(result)
    logging.warning(
        "🧨 [photons] LANTERN database epoch truncated and identities restarted; "
        "%d queued ingress and %d pending persistence item(s) drained; "
        "server truncate success=%s",
        int(ingress_drained),
        int(persist_drained),
        bool(result["server_truncate_success"]),
    )
    return {"success": True, "message": "OK", "payload": result}


def _master_campaign_mean_lap(payload):
    if "mean_lap_ns" in payload:
        return payload["mean_lap_ns"]
    # Older campaign masters already stored this producer population inside the report.
    return ((payload.get("report") or {}).get("campaign_stats") or {}).get("mean_lap_ns")


def cmd_list_campaigns(args: Optional[dict]) -> Dict[str, Any]:
    """List LANTERN campaign masters and optical recording summaries."""
    selection = "ORDER BY master.ts ASC, master.id ASC"
    if (args or {}).get("latest_closed") is True:
        selection = ("AND NOT master.active AND master.payload ? 'end_lap_ns' "
                     "ORDER BY master.ts DESC, master.id DESC LIMIT 1")
    try:
        with open_db(row_dict=True) as conn:
            cur = conn.cursor()
            cur.execute(
                """
                SELECT
                    master.id,
                    master.campaign_type,
                    master.campaign,
                    master.active,
                    master.ts,
                    master.payload
                FROM campaign_master AS master
                WHERE master.campaign_type = %s
                """ + selection,
                (CAMPAIGN_TYPE_LANTERN,),
            )
            rows = cur.fetchall()
    except Exception as exc:
        logging.exception("❌ [photons] LIST_CAMPAIGNS query failed")
        return {"success": False, "message": str(exc)}

    campaigns: List[Dict[str, Any]] = []
    for row in rows:
        payload = row["payload"]
        if isinstance(payload, str):
            payload = json.loads(payload)
        payload = payload if isinstance(payload, dict) else {}
        report = payload.get("report")
        report = report if isinstance(report, dict) else {}
        instrument_stats = report.get("instrument_stats")
        instrument_stats = instrument_stats if isinstance(instrument_stats, dict) else {}
        race = report.get("race")
        race = race if isinstance(race, dict) else {}
        race_flight = race.get("flight_ns")
        race_flight = race_flight if isinstance(race_flight, dict) else {}
        lap = report.get("nor12r") or {}
        q = payload.get("lap_model") in nor12r.Q_MODELS
        latest_mean = instrument_stats.get("mean_lap_ns")
        if q:
            total = (lap.get("lap_buckets") or {}).get("total") or {}
            latest_mean = total.get("mean_lap_ns")

        campaigns.append(
            {
                "campaign_id": int(row["id"]),
                "campaign_type": row["campaign_type"],
                "campaign": row["campaign"],
                "active": bool(row["active"]),
                "started_at": payload.get("started_at"),
                "stopped_at": payload.get("stopped_at"),
                "start_altitude_m": payload.get("start_altitude_m"),
                "end_altitude_m": payload.get("end_altitude_m"),
                "start_lap_ns": payload.get("start_lap_ns"),
                "end_lap_ns": payload.get("end_lap_ns"),
                "latest_lap_ns": payload.get("latest_lap_ns"),
                "latest_altitude_m": payload.get("latest_altitude_m"),
                "temperature_monitor": payload.get("temperature_monitor"),
                "mean_lap_ns": _master_campaign_mean_lap(payload),
                **({
                    "lap_model": report["nor12r"].get("model", "NOR12R"),
                    "raw_start_lap_ns": payload.get("raw_start_lap_ns"),
                    "raw_latest_lap_ns": payload.get("raw_latest_lap_ns"),
                    "raw_end_lap_ns": payload.get("raw_end_lap_ns"),
                    "raw_mean_lap_ns": report["campaign_stats"].get("mean_lap_ns"),
                } if "nor12r" in report else {}),
                **({
                    "lap_model": payload["lap_model"],
                    "nor14_pin": payload.get("nor14_pin"),
                    "nor14_population": payload.get("nor14_population"),
                    "nor14_start": payload.get("nor14_start"),
                    "nor14_latest": payload.get("nor14_latest"),
                    "nor14_end": payload.get("nor14_end"),
                    "latest_raw_mean_lap_ns": instrument_stats.get("mean_lap_ns"),
                    "latest_lap_1s_ns": lap.get("lap_ns"),
                    "latest_raw_lap_1s_ns": lap.get("raw_ns"),
                    "latest_high1_lap_1s_ns": ((report.get("nor14_calibration") or {})
                                               .get("high1", {}).get("lap_ns")),
                    "latest_lap_source": lap.get("source"),
                    "latest_lap_reason": lap.get("reason"),
                    "latest_fall_weight": lap.get("fall_weight"),
                } if q else {}),
                "lap_bookend_window": payload.get("lap_bookend_window", "60_sec"),
                "interrupted_at": payload.get("interrupted_at"),
                "interruption_reason": payload.get("interruption_reason"),
                "start_after_sequence": payload.get("start_after_sequence"),
                "stop_after_sequence": payload.get("stop_after_sequence"),
                "location": payload.get("location"),
                "latest_sequence": report.get("sequence"),
                "latest_pps_count": report.get("pps_count"),
                "latest_accepted_count": report.get("accepted_count"),
                "latest_excluded_count": report.get("excluded_count"),
                # mean_flight_ns is the cumulative accepted population.  The
                # race_* values are the exact producer-authored latest 1 s batch.
                "latest_mean_flight_ns": instrument_stats.get("mean_flight_ns"),
                "latest_race_cadence_ticks": race.get("cadence_ticks_this_fragment"),
                "latest_race_attempts": race.get("attempts_this_fragment"),
                "latest_race_completed": race.get("completed_this_fragment"),
                "latest_race_missed": race.get("missed_this_fragment"),
                "latest_race_flight_mean_ns": race_flight.get("mean"),
                "latest_race_flight_stderr_ns": race_flight.get("stderr"),
                # Legacy field remains during the lap->race naming migration.
                "latest_mean_lap_ns": latest_mean,
            }
        )

    return {
        "success": True,
        "message": "OK",
        "payload": {
            "campaign_type": CAMPAIGN_TYPE_LANTERN,
            "count": len(campaigns),
            "campaigns": campaigns,
        },
    }


def _stats_reset_campaign_identity(state: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    campaign = state.get("campaign")
    if campaign is None:
        return None
    campaign = _require_dict(campaign, "PHOTONS.campaign")
    return {
        "campaign": str(campaign.get("campaign") or ""),
        "campaign_id": _require_int(
            campaign.get("campaign_id"), "PHOTONS.campaign.campaign_id", minimum=1
        ),
        "start_after_sequence": _require_int(
            campaign.get("start_after_sequence"),
            "PHOTONS.campaign.start_after_sequence",
            minimum=1,
        ),
    }


def _stats_epoch_snapshot_from_state(state: Dict[str, Any]) -> Dict[str, Any]:
    state = _require_dict(state, "PHOTONS")
    if state.get("schema") != PHOTONS_SCHEMA:
        raise ValueError(f"unsupported PHOTONS schema {state.get('schema')!r}")

    instrument = _require_dict(state.get("photons"), "PHOTONS.photons")
    stats = _require_dict(instrument.get("stats"), "PHOTONS.photons.stats")
    return {
        "sequence": _require_int(state.get("sequence"), "PHOTONS.sequence", minimum=1),
        "publish_count": _require_int(
            state.get("publish_count"), "PHOTONS.publish_count", minimum=1
        ),
        "reset_count": _require_int(
            stats.get("reset_count"), "PHOTONS.photons.stats.reset_count"
        ),
        "update_count": _require_int(
            stats.get("update_count"),
            "PHOTONS.photons.stats.update_count",
            minimum=1,
        ),
        "lap_count": _require_int(
            stats.get("lap_count"), "PHOTONS.photons.stats.lap_count"
        ),
        "total_lap_gnss_ns": _require_int(
            stats.get("total_lap_gnss_ns"),
            "PHOTONS.photons.stats.total_lap_gnss_ns",
        ),
        "custody_lap_count": _require_int(
            stats.get("custody_lap_count"),
            "PHOTONS.photons.stats.custody_lap_count",
        ),
        "custody_total_lap_gnss_ns": _require_int(
            stats.get("custody_total_lap_gnss_ns"),
            "PHOTONS.photons.stats.custody_total_lap_gnss_ns",
        ),
        "campaign": _stats_reset_campaign_identity(state),
    }


def _latest_stats_epoch() -> Dict[str, Any]:
    with _state_lock:
        latest = copy.deepcopy(_latest_photons)
    if not isinstance(latest, dict):
        raise RuntimeError("PHOTONS canonical heartbeat is unavailable")
    return _stats_epoch_snapshot_from_state(latest)


def _stats_reset_birth_court(
    state: Dict[str, Any],
    *,
    before: Dict[str, Any],
    expected_reset_count: int,
) -> Dict[str, Any]:
    """Prove that one canonical PHOTONS row is row 1 of the requested stats epoch."""
    state = copy.deepcopy(_require_dict(state, "PHOTONS stats-reset birth row"))
    snapshot = _stats_epoch_snapshot_from_state(state)
    if snapshot["reset_count"] != expected_reset_count:
        raise ValueError(
            "PHOTONS STATS_RESET birth row has wrong reset_count: "
            f"expected={expected_reset_count} observed={snapshot['reset_count']}"
        )
    if snapshot["update_count"] != 1:
        raise ValueError(
            "PHOTONS STATS_RESET birth row is not update_count=1: "
            f"observed={snapshot['update_count']}"
        )
    if snapshot["sequence"] <= int(before["sequence"]):
        raise ValueError(
            "PHOTONS physical publication chronology did not advance across STATS_RESET"
        )
    if snapshot["custody_lap_count"] < int(before["custody_lap_count"]):
        raise ValueError("PHOTONS STATS_RESET regressed monotonic accepted-lap custody")
    if snapshot["custody_total_lap_gnss_ns"] < int(
        before["custody_total_lap_gnss_ns"]
    ):
        raise ValueError("PHOTONS STATS_RESET regressed monotonic lap-time custody")
    if snapshot["campaign"] != before.get("campaign"):
        raise ValueError(
            "PHOTONS STATS_RESET changed LANTERN identity/origin: "
            f"before={before.get('campaign')!r} after={snapshot['campaign']!r}"
        )

    instrument = _require_dict(state.get("photons"), "PHOTONS.photons")
    if _require_bool(instrument.get("snapshot_ok"), "PHOTONS.photons.snapshot_ok") is not True:
        raise ValueError("PHOTONS STATS_RESET birth row is not a coherent snapshot")
    if _require_bool(instrument.get("valid"), "PHOTONS.photons.valid") is not True:
        raise ValueError("PHOTONS STATS_RESET birth row is not instrument-valid")

    stats = _require_dict(instrument.get("stats"), "PHOTONS.photons.stats")
    science = _require_dict(instrument.get("science"), "PHOTONS.photons.science")
    projection = _require_dict(
        instrument.get("projection"), "PHOTONS.photons.projection"
    )
    raw_cycles = _require_dict(
        instrument.get("raw_cycles"), "PHOTONS.photons.raw_cycles"
    )
    accepted = _require_dict(science.get("accepted"), "PHOTONS.science.accepted")
    excluded = _require_dict(science.get("excluded"), "PHOTONS.science.excluded")
    reasons = _require_dict(
        science.get("exclusion_reasons"), "PHOTONS.science.exclusion_reasons"
    )

    lap_welford = _validate_recovery_welford(
        stats.get("lap_time"), "PHOTONS.stats.lap_time"
    )
    accepted_raw = _validate_recovery_welford(
        accepted.get("raw_cycles"), "PHOTONS.science.accepted.raw_cycles"
    )
    accepted_projected = _validate_recovery_welford(
        accepted.get("projected_lap_ns"),
        "PHOTONS.science.accepted.projected_lap_ns",
    )
    excluded_raw = _validate_recovery_welford(
        excluded.get("raw_cycles"), "PHOTONS.science.excluded.raw_cycles"
    )
    excluded_projected = _validate_recovery_welford(
        excluded.get("projected_lap_ns"),
        "PHOTONS.science.excluded.projected_lap_ns",
    )

    lap_count = int(snapshot["lap_count"])
    total_ns = int(snapshot["total_lap_gnss_ns"])
    accepted_count = _require_int(
        accepted.get("count"), "PHOTONS.science.accepted.count"
    )
    excluded_count = _require_int(
        excluded.get("count"), "PHOTONS.science.excluded.count"
    )
    pending_count = 1 if _require_bool(
        science.get("seed_pending"), "PHOTONS.science.seed_pending"
    ) else 0
    candidate_count = _require_int(
        science.get("candidate_count"), "PHOTONS.science.candidate_count"
    )

    accepted_populations = {
        lap_count,
        lap_welford["n"],
        accepted_count,
        accepted_raw["n"],
        accepted_projected["n"],
    }
    if len(accepted_populations) != 1:
        raise ValueError(
            "PHOTONS STATS_RESET birth accepted populations disagree: "
            f"{sorted(accepted_populations)!r}"
        )
    if not _welford_equivalent(lap_welford, accepted_projected):
        raise ValueError(
            "PHOTONS STATS_RESET birth lap/accepted-projected Welfords differ"
        )
    if excluded_raw["n"] != excluded_count:
        raise ValueError(
            "PHOTONS STATS_RESET birth excluded raw Welford population disagrees"
        )
    if excluded_projected["n"] > excluded_count:
        raise ValueError(
            "PHOTONS STATS_RESET birth excluded projected population exceeds exclusions"
        )
    if candidate_count != accepted_count + excluded_count + pending_count:
        raise ValueError("PHOTONS STATS_RESET birth candidate accounting does not close")

    completed_laps = _require_int(
        raw_cycles.get("completed_lap_count"),
        "PHOTONS.raw_cycles.completed_lap_count",
    )
    attempts = _require_int(
        projection.get("attempt_count"), "PHOTONS.projection.attempt_count"
    )
    successes = _require_int(
        projection.get("success_count"), "PHOTONS.projection.success_count"
    )
    rejects = _require_int(
        projection.get("reject_count"), "PHOTONS.projection.reject_count"
    )
    if completed_laps != candidate_count:
        raise ValueError(
            "PHOTONS STATS_RESET birth raw population does not start at epoch origin"
        )
    if attempts != successes + rejects:
        raise ValueError("PHOTONS STATS_RESET birth projection accounting does not close")

    reason_counts = {
        name: _require_int(value, f"PHOTONS.science.exclusion_reasons.{name}")
        for name, value in reasons.items()
        if not name.endswith("_this_fragment")
    }
    if sum(reason_counts.values()) != excluded_count:
        raise ValueError(
            "PHOTONS STATS_RESET birth exclusion-reason population does not close"
        )
    if rejects != reason_counts.get("projection_invalid", 0):
        raise ValueError(
            "PHOTONS STATS_RESET birth projection rejects disagree with reason custody"
        )

    # Match live admission and canonical recovery: raw exclusions never
    # entered projection, including in the first row of a new stats epoch.
    preprojection_exclusions = (
        reason_counts["seed_disagreement"]
        + reason_counts["raw_cycle_excursion"]
        + reason_counts["isr_delay"]
    )
    if candidate_count != attempts + preprojection_exclusions:
        raise ValueError(
            "PHOTONS STATS_RESET birth candidate/projection custody does not close"
        )
    if successes != accepted_count + excluded_projected["n"] + pending_count:
        raise ValueError(
            "PHOTONS STATS_RESET birth projected populations do not close"
        )

    welford_grand_ratio: Optional[Dict[str, Any]] = None
    if lap_count == 0:
        if total_ns != 0:
            raise ValueError("PHOTONS STATS_RESET birth has zero N with nonzero total")
    else:
        if total_ns == 0:
            raise ValueError("PHOTONS STATS_RESET birth has nonzero N with zero total")
        ratio_mean = float(total_ns) / float(lap_count)
        welford_grand_ratio = _welford_grand_ratio_diagnostic(
            welford_mean_ns=float(lap_welford["mean"]),
            ratio_mean_ns=ratio_mean,
        )

    current_sequence = _require_int(
        stats.get("rolling_ppb_current_sequence"),
        "PHOTONS.stats.rolling_ppb_current_sequence",
        minimum=1,
    )
    admitted = _require_bool(
        stats.get("rolling_ppb_endpoint_admitted"),
        "PHOTONS.stats.rolling_ppb_endpoint_admitted",
    )
    if current_sequence != 1 or not admitted:
        raise ValueError(
            "PHOTONS STATS_RESET birth did not establish Better-Buckets endpoint 1"
        )

    buckets = _require_dict(stats.get("lap_buckets"), "PHOTONS.stats.lap_buckets")
    if lap_count == 0:
        if any(isinstance(buckets.get(name), dict) for name in PPB_BUCKET_NAMES):
            raise ValueError("PHOTONS STATS_RESET empty birth published nonempty lap bucket")
        bucket_proof: Dict[str, Any] = {}
    else:
        bucket_proof = {}
        for name in PPB_BUCKET_NAMES:
            bucket = _require_dict(
                buckets.get(name), f"PHOTONS.stats.lap_buckets.{name}"
            )
            bucket_n = _require_int(
                bucket.get("sample_count"),
                f"PHOTONS.stats.lap_buckets.{name}.sample_count",
                minimum=1,
            )
            bucket_mean = _require_float(
                bucket.get("mean_lap_ns"), f"PHOTONS.stats.lap_buckets.{name}.mean_lap_ns"
            )
            if bucket_n != lap_count:
                raise ValueError(
                    f"PHOTONS STATS_RESET birth {name} N={bucket_n} != lap_count={lap_count}"
                )
            if abs(bucket_mean - ratio_mean) > PHOTONS_RECOVERY_VERIFY_TOLERANCE:
                raise ValueError(
                    "PHOTONS STATS_RESET birth Better-Buckets do not share epoch origin"
                )
            bucket_proof[name] = {"sample_count": bucket_n, "mean_lap_ns": bucket_mean}

    return {
        **snapshot,
        "candidate_count": candidate_count,
        "accepted_count": accepted_count,
        "excluded_count": excluded_count,
        "pending_seed_count": pending_count,
        "projection_attempt_count": attempts,
        "projection_reject_count": rejects,
        "reason_counts": reason_counts,
        "welford_grand_ratio_diagnostic": copy.deepcopy(welford_grand_ratio),
        "lap_buckets": bucket_proof,
        "custody_lap_delta_from_before": (
            int(snapshot["custody_lap_count"]) - int(before["custody_lap_count"])
        ),
        "custody_total_delta_from_before": (
            int(snapshot["custody_total_lap_gnss_ns"])
            - int(before["custody_total_lap_gnss_ns"])
        ),
    }


PPB_BUCKET_NAMES = ("60_sec", "10_min", "60_min", "8_hour", "24_hour", "total")


def _fetch_teensy_stats_reset_report() -> Dict[str, Any]:
    """Return the authoritative firmware STATS_RESET chronology surface."""
    response = send_command(
        machine="TEENSY",
        subsystem=SUBSYSTEM,
        command="REPORT_STATS",
        retries=1,
        retry_delay_s=0.0,
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    if not isinstance(response, dict) or not response.get("success") or not isinstance(payload, dict):
        raise RuntimeError(f"Teensy PHOTONS.REPORT_STATS failed: {response!r}")
    return copy.deepcopy(payload)


def _recovery_report_surface() -> Dict[str, Any]:
    with _recovery_lock:
        payload = {
            "status": copy.deepcopy(_recovery_status),
            "proof_expected": copy.deepcopy(_recovery_proof_expected),
            "proof_persisted": copy.deepcopy(_recovery_proof_persisted),
            "proof_durable": _recovery_proof_durable.is_set(),
        }
    with _state_lock:
        payload.update(
            {
                "attempt_count": _recovery_attempt_count,
                "restore_count": _recovery_restore_count,
                "partial_history_restore_count": _recovery_partial_history_restore_count,
                "live_adopt_count": _recovery_live_adopt_count,
                "cold_start_count": _recovery_cold_start_count,
                "failure_count": _recovery_failure_count,
                "runtime_generation_monitor_started": _runtime_recovery_monitor_started.is_set(),
                "runtime_generation": _runtime_recovery_generation,
                "runtime_recovery_hold": _runtime_recovery_hold.is_set(),
                "runtime_recovery_count": _runtime_recovery_count,
                "runtime_surviving_reattach_count": _runtime_recovery_surviving_reattach_count,
                "runtime_failure_count": _runtime_recovery_failure_count,
                "runtime_rows_retired": _runtime_recovery_rows_retired,
                "runtime_last": copy.deepcopy(_runtime_recovery_last),
            }
        )
    return payload


def _pi_report_surface() -> Dict[str, Any]:
    with _state_lock:
        latest = copy.deepcopy(_latest_photons)
        state = {
            "subsystem": _subsystem_lifecycle_surface(),
            "fragments_received": _fragments_received,
            "fragments_processed": _fragments_processed,
            "fragments_rejected": _fragments_rejected,
            "disabled_ingress_dropped": _disabled_ingress_dropped,
            "photons_published": _photons_published,
            "rows_persisted": _rows_persisted,
            "ingress_queue_depth": _fragment_queue.qsize(),
            "persist_queue_depth": _persist_queue.qsize(),
            "latest_sequence": latest.get("sequence") if isinstance(latest, dict) else None,
            "lap": (latest or {}).get("nor12r"),
            "lap_scatter": (latest or {}).get("lap_scatter"),
            "high1": ((latest or {}).get("nor14_calibration") or {}).get("high1"),
            "operational_state": _operational_state_snapshot(),
            "hard_failure_entries": _hard_failure_entries,
            "hard_failure_ingress_dropped": _hard_failure_ingress_dropped,
            "hard_failure_state_dropped": _hard_failure_state_dropped,
            "hard_failure_persistence_dropped": _hard_failure_persistence_dropped,
            "last_hard_failure": copy.deepcopy(_last_hard_failure),
            "repair": {
                **copy.deepcopy(_last_repair or {}),
                "active": _repair_active(),
                "requests": _repair_requests,
                "success_count": _repair_success,
                "failure_count": _repair_failures,
            },
        }
    with _campaign_lock:
        state["lantern"] = {
            "active": _active_campaign is not None,
            "active_campaign": copy.deepcopy(_active_campaign),
            "closing_campaigns": copy.deepcopy(_closing_campaigns),
        }
    state["recovery"] = _recovery_report_surface()
    state["ppb_checkpoint"] = _ppb_checkpoint_report_surface()
    return state


def _combined_teensy_report(teensy_command: str, *, report_name: str) -> Dict[str, Any]:
    try:
        response = send_command(
            machine="TEENSY",
            subsystem=SUBSYSTEM,
            command=teensy_command,
        )
    except Exception as exc:
        return {
            "success": False,
            "message": f"Teensy PHOTONS.{teensy_command} failed: {exc}",
            "payload": {"report": report_name, "pi": _pi_report_surface()},
        }
    payload = response.get("payload") if isinstance(response, dict) else None
    if not isinstance(response, dict) or not response.get("success") or not isinstance(payload, dict):
        return {
            "success": False,
            "message": f"Teensy PHOTONS.{teensy_command} returned malformed response",
            "payload": {"report": report_name, "teensy_response": response, "pi": _pi_report_surface()},
        }
    return {
        "success": True,
        "message": "OK",
        "payload": {
            "report": report_name,
            "teensy": copy.deepcopy(payload),
            "pi": _pi_report_surface(),
        },
    }


def cmd_report_photons(_: Optional[dict]) -> Dict[str, Any]:
    global _report_photons_requests
    with _state_lock:
        _report_photons_requests += 1
    teensy_command = (
        "REPORT"
        if _subsystem_lifecycle_known.is_set() and not _subsystem_enabled.is_set()
        else "REPORT_PHOTONS"
    )
    return _combined_teensy_report(
        teensy_command, report_name="PHOTONS_SYSTEM_INSTRUMENT"
    )


def cmd_report_histogram(_: Optional[dict]) -> Dict[str, Any]:
    """Read the always-on, boot-local histogram without resetting acquisition."""
    response = _combined_teensy_report(
        "REPORT_HISTOGRAM", report_name="PHOTONS_RAW_CYCLE_HISTOGRAM"
    )
    if not response["success"]:
        return response
    histogram = _require_dict(response["payload"]["teensy"], "histogram")
    if histogram.get("schema") != "PHOTONS_HISTOGRAM_V1":
        raise ValueError("unsupported PHOTONS histogram schema")
    if histogram.get("scope") != "FIRMWARE_BOOT":
        raise ValueError("unsupported PHOTONS histogram lifetime")
    state = histogram.get("state")
    if state not in ("ACQUIRING", "ACCUMULATING"):
        raise ValueError("unknown PHOTONS histogram acquisition state")
    if histogram.get("bin_count") != 64 or histogram.get("bin_width_cycles") != 1:
        raise ValueError("PHOTONS histogram requires 64 one-cycle bins")
    if histogram.get("seed_target") != 65:
        raise ValueError("unexpected histogram seed target")
    seeds = _require_int(histogram.get("seed_count"), "histogram.seed_count")
    if seeds > 65:
        raise ValueError("histogram seed count exceeds target")
    warmup = _require_int(histogram.get("warmup_returns"), "histogram.warmup_returns")
    origin = None
    if state == "ACCUMULATING":
        origin = _require_u32(histogram.get("origin_cycles"), "histogram.origin_cycles")
        midpoint = _require_u32(histogram.get("midpoint_cycles"), "histogram.midpoint_cycles")
        if seeds != 65 or origin == 0 or midpoint != origin + 32 or origin + 63 > 0xFFFFFFFF:
            raise ValueError("inconsistent histogram acquisition coordinates")
    elif "origin_cycles" in histogram or "midpoint_cycles" in histogram:
        raise ValueError("histogram coordinates exist before acquisition")
    accounted = warmup + (seeds if state == "ACQUIRING" else 0)
    for name in ("unattributed", "delayed"):
        population = _require_dict(histogram.get(name), f"histogram.{name}")
        bins = _require_dict(population.get("bins"), f"histogram.{name}.bins")
        if set(bins) != {f"b{i:02d}" for i in range(64)}:
            raise ValueError(f"histogram.{name}: missing or extra buckets")
        counts = [_require_int(bins[f"b{i:02d}"], f"histogram.{name}.b{i:02d}")
                  for i in range(64)]
        under = _require_int(population.get("underflow"), f"histogram.{name}.underflow")
        over = _require_int(population.get("overflow"), f"histogram.{name}.overflow")
        acquisition = _require_int(population.get("acquisition_unbinned"),
                                   f"histogram.{name}.acquisition_unbinned")
        binned = sum(counts)
        if state == "ACQUIRING" and binned + under + over != 0:
            raise ValueError("histogram buckets populated before acquisition")
        classified = binned + under + over
        population["classified_count"] = classified
        population["total_count"] = classified + acquisition
        population["in_window_count"] = binned
        # Empty populations have no defined percentage; preserve that explicitly.
        population["bucket_percent"] = {
            f"b{i:02d}": (100.0 * count / classified if classified else None)
            for i, count in enumerate(counts)
        }
        accounted += classified + acquisition
    histogram["accounted_returns"] = accounted
    histogram["bucket_coordinate_rule"] = "bNN = origin_cycles + NN (raw DWT cycles)"
    histogram["percentage_denominator"] = "classified_count, including underflow and overflow"
    histogram["persistence"] = "LIVE_TEENSY_RAM; cleared by firmware reboot; preserved by campaigns and stats_reset"
    return response


def cmd_report_stats(_: Optional[dict]) -> Dict[str, Any]:
    global _report_stats_requests
    with _state_lock:
        _report_stats_requests += 1
    return _combined_teensy_report("REPORT_STATS", report_name="PHOTONS_SYSTEM_STATS")


def _stats_reset_terminal_failure(
    *,
    requested_at: str,
    stage: str,
    error: str,
    details: Optional[Dict[str, Any]] = None,
) -> None:
    """Close one asynchronous reset request as a proved terminal failure."""
    global _stats_reset_pending
    global _stats_reset_failures
    global _last_maintenance

    with _stats_reset_control_lock:
        pending = copy.deepcopy(_stats_reset_pending)
        if not isinstance(pending, dict) or pending.get("requested_at_utc") != requested_at:
            return
        failure = {
            "action": "STATS_RESET",
            "requested_at_utc": requested_at,
            "completed_at_utc": _utc_now_z(),
            "success": False,
            "stage": str(stage),
            "scope": "SYSTEMWIDE_PHOTONS_STATISTICS",
            "before": copy.deepcopy(pending.get("before")),
            "expected_reset_count": pending.get("expected_reset_count"),
            "teensy_before": copy.deepcopy(pending.get("teensy_before")),
            "teensy_request": copy.deepcopy(pending.get("teensy_request")),
            "error": str(error),
        }
        if details:
            failure.update(copy.deepcopy(details))
        _stats_reset_pending = None
        _stats_reset_in_progress.clear()

    with _state_lock:
        _stats_reset_failures += 1
        _last_maintenance = copy.deepcopy(failure)
    logging.error(
        "💥 [photons] asynchronous STATS_RESET failed during %s: %s "
        "(expected reset_count=%s)",
        failure.get("stage") or "unknown stage",
        failure.get("error") or "unspecified failure",
        failure.get("expected_reset_count"),
    )


def _stats_reset_arm_worker(requested_at: str, before: Dict[str, Any]) -> None:
    """Arm one firmware reset; normal ordered persistence proves its completion."""
    global _stats_reset_pending
    global _stats_reset_requests
    global _last_maintenance

    try:
        teensy_before = _fetch_teensy_stats_reset_report()
        firmware_before_reset_count = _require_int(
            teensy_before.get("reset_count"), "REPORT_STATS.reset_count"
        )
        reset_pending_before = _require_bool(
            teensy_before.get("reset_pending"), "REPORT_STATS.reset_pending"
        )
        if firmware_before_reset_count != int(before["reset_count"]):
            raise RuntimeError(
                "Pi/Teensy PHOTONS statistics epoch disagrees before STATS_RESET: "
                f"pi={before['reset_count']} teensy={firmware_before_reset_count}"
            )
        if reset_pending_before:
            raise RuntimeError("Teensy PHOTONS already has a STATS_RESET boundary pending")

        expected_reset_count = int(before["reset_count"]) + 1
        pending = {
            "action": "STATS_RESET",
            "requested_at_utc": requested_at,
            "success": None,
            "status": "statistics_reset_arming",
            "asynchronous": True,
            "scope": "SYSTEMWIDE_PHOTONS_STATISTICS",
            "before": copy.deepcopy(before),
            "expected_reset_count": expected_reset_count,
            "teensy_before": copy.deepcopy(teensy_before),
            "teensy_request": None,
            "completion_authority": "ORDERED_CANONICAL_PERSISTENCE",
            "completion_report": "PHOTONS_INFO.last_maintenance",
        }

        # Install the expected epoch before sending the producer command.  Hold this
        # lock through the tiny RPC so an exceptionally fast row-1 persistence cannot
        # adjudicate an incompletely armed transaction.
        with _stats_reset_control_lock:
            if not _stats_reset_in_progress.is_set():
                raise RuntimeError("PHOTONS STATS_RESET lost command custody before producer arming")
            _stats_reset_pending = copy.deepcopy(pending)
            with _state_lock:
                _stats_reset_requests += 1

            teensy_response = send_command(
                machine="TEENSY",
                subsystem=SUBSYSTEM,
                command="STATS_RESET",
            )
            teensy_payload = (
                teensy_response.get("payload") if isinstance(teensy_response, dict) else None
            )
            if (
                not isinstance(teensy_response, dict)
                or not teensy_response.get("success")
                or not isinstance(teensy_payload, dict)
            ):
                raise RuntimeError(f"Teensy PHOTONS.STATS_RESET rejected: {teensy_response!r}")
            if str(teensy_payload.get("status") or "") != "instrument_statistics_reset_requested":
                raise RuntimeError(
                    f"Teensy PHOTONS.STATS_RESET returned unexpected status: {teensy_payload!r}"
                )
            if _require_bool(teensy_payload.get("reset"), "STATS_RESET.reset") is not True:
                raise RuntimeError(
                    "Teensy PHOTONS.STATS_RESET did not acquire a fresh reset boundary"
                )
            if _require_bool(
                teensy_payload.get("reset_pending"), "STATS_RESET.reset_pending"
            ) is not True:
                raise RuntimeError("Teensy PHOTONS.STATS_RESET did not arm reset_pending")
            if str(teensy_payload.get("boundary") or "") != (
                "AFTER_NEXT_SUCCESSFULLY_PUBLISHED_FRAGMENT"
            ):
                raise RuntimeError(
                    f"Teensy PHOTONS.STATS_RESET returned unexpected boundary: {teensy_payload!r}"
                )

            pending["status"] = "statistics_reset_armed"
            pending["teensy_request"] = copy.deepcopy(teensy_payload)
            _stats_reset_pending = copy.deepcopy(pending)

        with _state_lock:
            _last_maintenance = copy.deepcopy(pending)
        logging.info(
            "📊 [photons] STATS_RESET armed asynchronously; awaiting durable row 1 "
            "for reset_count=%d",
            expected_reset_count,
        )
    except Exception as exc:
        # If failure occurred before the pending object was installed, install the
        # minimum request identity so the common terminal court can close custody.
        with _stats_reset_control_lock:
            if _stats_reset_in_progress.is_set() and _stats_reset_pending is None:
                _stats_reset_pending = {
                    "action": "STATS_RESET",
                    "requested_at_utc": requested_at,
                    "before": copy.deepcopy(before),
                    "expected_reset_count": int(before["reset_count"]) + 1,
                }
        _stats_reset_terminal_failure(
            requested_at=requested_at,
            stage="ARM_RESET_BOUNDARY",
            error=str(exc),
        )
        logging.exception("💥 [photons] asynchronous STATS_RESET producer arming failed")


def _note_stats_reset_persisted(photons: Dict[str, Any], detail_id: int) -> None:
    """Close STATS_RESET only when ordered persistence commits the exact birth row."""
    global _stats_reset_pending
    global _stats_reset_success
    global _stats_reset_failures
    global _last_maintenance

    if not _stats_reset_in_progress.is_set():
        return

    with _stats_reset_control_lock:
        pending = copy.deepcopy(_stats_reset_pending)
        if not isinstance(pending, dict):
            return
        if str(pending.get("status") or "") != "statistics_reset_armed":
            return

        requested_at = str(pending["requested_at_utc"])
        before = _require_dict(pending.get("before"), "pending STATS_RESET.before")
        expected_reset_count = _require_int(
            pending.get("expected_reset_count"), "pending STATS_RESET.expected_reset_count"
        )
        snapshot = _stats_epoch_snapshot_from_state(photons)

        # Rows already in flight before the firmware boundary remain valid old-epoch
        # testimony.  They do not complete or fail this request.
        if snapshot["reset_count"] < expected_reset_count:
            return

        if snapshot["reset_count"] > expected_reset_count:
            failure_reason = (
                "PHOTONS statistics skipped past requested reset epoch before durable birth: "
                f"expected={expected_reset_count} observed={snapshot['reset_count']}"
            )
        elif snapshot["update_count"] != 1:
            failure_reason = (
                "PHOTONS ordered persistence entered the requested reset epoch without "
                "durable update_count=1: "
                f"reset_count={expected_reset_count} observed_update={snapshot['update_count']}"
            )
        else:
            failure_reason = None

        if failure_reason is not None:
            failure = {
                "action": "STATS_RESET",
                "requested_at_utc": requested_at,
                "completed_at_utc": _utc_now_z(),
                "success": False,
                "stage": "PROVE_DURABLE_EPOCH_BIRTH",
                "scope": "SYSTEMWIDE_PHOTONS_STATISTICS",
                "before": copy.deepcopy(before),
                "expected_reset_count": expected_reset_count,
                "observed_durable_detail_id": int(detail_id),
                "observed_durable": copy.deepcopy(snapshot),
                "teensy_before": copy.deepcopy(pending.get("teensy_before")),
                "teensy_request": copy.deepcopy(pending.get("teensy_request")),
                "error": failure_reason,
            }
            _stats_reset_pending = None
            _stats_reset_in_progress.clear()
            with _state_lock:
                _stats_reset_failures += 1
                _last_maintenance = copy.deepcopy(failure)
            logging.error(
                "💥 [photons] STATS_RESET reached firmware but durable row-1 proof failed: "
                "%s (expected reset_count=%s observed detail_id=%s)",
                failure.get("error") or "unspecified proof failure",
                failure.get("expected_reset_count"),
                failure.get("observed_durable_detail_id"),
            )
            return

        try:
            birth = _stats_reset_birth_court(
                photons,
                before=before,
                expected_reset_count=expected_reset_count,
            )
            durable_birth = {"detail_id": int(detail_id), **birth}
            after = _latest_stats_epoch()
            if after["reset_count"] != expected_reset_count or after["update_count"] < 1:
                raise RuntimeError(
                    "latest PHOTONS state is not descended from the durable STATS_RESET birth row"
                )
            if after["sequence"] < durable_birth["sequence"]:
                raise RuntimeError("latest PHOTONS physical sequence regressed behind durable row 1")
            if after["campaign"] != before.get("campaign"):
                raise RuntimeError("latest PHOTONS LANTERN identity/origin changed across STATS_RESET")
            if after["custody_lap_count"] < durable_birth["custody_lap_count"]:
                raise RuntimeError("latest PHOTONS custody regressed behind durable row 1")
            if (
                after["custody_total_lap_gnss_ns"]
                < durable_birth["custody_total_lap_gnss_ns"]
            ):
                raise RuntimeError("latest PHOTONS custody total regressed behind durable row 1")
        except Exception as exc:
            failure = {
                "action": "STATS_RESET",
                "requested_at_utc": requested_at,
                "completed_at_utc": _utc_now_z(),
                "success": False,
                "stage": "VERIFY_DURABLE_EPOCH_BIRTH",
                "scope": "SYSTEMWIDE_PHOTONS_STATISTICS",
                "before": copy.deepcopy(before),
                "expected_reset_count": expected_reset_count,
                "durable_detail_id": int(detail_id),
                "teensy_before": copy.deepcopy(pending.get("teensy_before")),
                "teensy_request": copy.deepcopy(pending.get("teensy_request")),
                "error": str(exc),
            }
            _stats_reset_pending = None
            _stats_reset_in_progress.clear()
            with _state_lock:
                _stats_reset_failures += 1
                _last_maintenance = copy.deepcopy(failure)
            logging.exception("💥 [photons] STATS_RESET durable birth verification failed")
            return

        result = {
            "action": "STATS_RESET",
            "requested_at_utc": requested_at,
            "completed_at_utc": _utc_now_z(),
            "success": True,
            "scope": "SYSTEMWIDE_PHOTONS_STATISTICS",
            "completion_authority": "ORDERED_CANONICAL_PERSISTENCE",
            "before": copy.deepcopy(before),
            "epoch_birth": durable_birth,
            "after": after,
            "teensy_before": copy.deepcopy(pending.get("teensy_before")),
            "teensy_request": copy.deepcopy(pending.get("teensy_request")),
            "campaign_unchanged": True,
            "physical_measurement_unchanged": True,
            "physical_sequence_preserved": True,
            "monotonic_custody_preserved": True,
            "first_durable_update_count": 1,
        }
        _stats_reset_pending = None
        _stats_reset_in_progress.clear()

    with _state_lock:
        _stats_reset_success += 1
        _last_maintenance = copy.deepcopy(result)
    logging.warning(
        "📊 [photons] STATS_RESET proved by ordered persistence reset_count=%d "
        "detail_id=%d sequence=%d N=%d",
        expected_reset_count,
        int(durable_birth["detail_id"]),
        int(durable_birth["sequence"]),
        int(durable_birth["lap_count"]),
    )


def cmd_stats_reset(_: Optional[dict]) -> Dict[str, Any]:
    """Accept one PHOTONS statistics reset and return before proof completion."""
    global _last_maintenance

    busy = _campaign_control_gate("STATS_RESET")
    if busy is not None:
        return busy
    with _campaign_lock:
        if _closing_campaigns or (
            _active_campaign is not None
            and _active_campaign.get("start_after_sequence") is None
        ):
            return {
                "success": False,
                "message": "STATS_RESET unavailable while a LANTERN boundary transition is pending",
            }

    # This is local-only and cheap; reject a command that cannot even name the
    # current canonical epoch before acquiring asynchronous reset custody.
    try:
        before = _latest_stats_epoch()
    except Exception as exc:
        return {"success": False, "message": str(exc)}

    with _stats_reset_control_lock:
        if _stats_reset_in_progress.is_set():
            return {
                "success": True,
                "message": "PHOTONS STATS_RESET is already in progress",
                "payload": {
                    "status": "statistics_reset_in_progress",
                    "asynchronous": True,
                    "before": before,
                },
            }

        requested_at = _utc_now_z()
        accepted = {
            "action": "STATS_RESET",
            "requested_at_utc": requested_at,
            "success": None,
            "status": "statistics_reset_requested",
            "asynchronous": True,
            "scope": "SYSTEMWIDE_PHOTONS_STATISTICS",
            "before": before,
            "completion_authority": "ORDERED_CANONICAL_PERSISTENCE",
            "completion_report": "PHOTONS_INFO.last_maintenance",
        }
        _stats_reset_in_progress.set()
        _servo.suspend("STATS RESET")
        with _state_lock:
            _last_maintenance = copy.deepcopy(accepted)
        threading.Thread(
            target=_stats_reset_arm_worker,
            args=(requested_at, copy.deepcopy(before)),
            daemon=True,
            name="photons-stats-reset-arm",
        ).start()

    return {"success": True, "message": "OK", "payload": accepted}

def cmd_inject_problem(args: Optional[dict]) -> Dict[str, Any]:
    """Pass one diagnostic science-court injection request to Teensy PHOTONS."""
    global _inject_problem_requests
    global _inject_problem_failures
    with _state_lock:
        _inject_problem_requests += 1
    try:
        response = send_command(
            machine="TEENSY",
            subsystem=SUBSYSTEM,
            command="INJECT_PROBLEM",
            args=args or {},
        )
    except Exception as exc:
        with _state_lock:
            _inject_problem_failures += 1
        return {"success": False, "message": f"Teensy PHOTONS.INJECT_PROBLEM failed: {exc}"}
    if not isinstance(response, dict) or not response.get("success"):
        with _state_lock:
            _inject_problem_failures += 1
        return {
            "success": False,
            "message": "Teensy PHOTONS.INJECT_PROBLEM rejected",
            "payload": {"teensy": response},
        }
    return response


def cmd_report_recovery(_: Optional[dict]) -> Dict[str, Any]:
    response = _combined_teensy_report(
        "REPORT_RECOVERY", report_name="PHOTONS_SYSTEM_RECOVERY"
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    if isinstance(payload, dict):
        payload["laser_dac"] = _laser_dac.snapshot()
        payload["recovery"] = _recovery_report_surface()
    return response


def cmd_photons_info(_: Optional[dict]) -> Dict[str, Any]:
    with _state_lock:
        payload = {
            "schema": "PHOTONS_INFO_V1",
            "operational_state": _operational_state_snapshot(),
            "subsystem": _subsystem_lifecycle_surface(),
            "instrument_always_on": False,
            "teensy_science_authority": True,
            "pi_campaign_lifecycle_authority": True,
            "state_worker_started": _state_worker_started.is_set(),
            "persistence_worker_started": _persistence_worker_started.is_set(),
            "campaign_control_ready": _campaign_control_ready.is_set(),
            "startup_infrastructure_wait_count": _startup_infrastructure_wait_count,
            "startup_infrastructure_wait_seconds_last": _startup_infrastructure_wait_seconds_last,
            "startup_infrastructure": copy.deepcopy(_last_startup_infrastructure_wait),
            "fragments_received": _fragments_received,
            "fragments_processed": _fragments_processed,
            "fragments_rejected": _fragments_rejected,
            "disabled_ingress_dropped": _disabled_ingress_dropped,
            "rows_persisted": _rows_persisted,
            "ingress_queue_depth": _fragment_queue.qsize(),
            "persist_queue_depth": _persist_queue.qsize(),
            "persistence_storage": _persist_queue.snapshot(),
            "stats_reset_requests": _stats_reset_requests,
            "stats_reset_success": _stats_reset_success,
            "stats_reset_failures": _stats_reset_failures,
            "stats_reset_in_progress": _stats_reset_in_progress.is_set(),
            "report_photons_requests": _report_photons_requests,
            "report_stats_requests": _report_stats_requests,
            "clear_count": _clear_count,
            "delete_count": _delete_count,
            "truncate_count": _truncate_count,
            "flash_cut_count": _flash_cut_count,
            "inject_problem_requests": _inject_problem_requests,
            "inject_problem_failures": _inject_problem_failures,
            "hard_failure_entries": _hard_failure_entries,
            "hard_failure_ingress_dropped": _hard_failure_ingress_dropped,
            "hard_failure_state_dropped": _hard_failure_state_dropped,
            "hard_failure_persistence_dropped": _hard_failure_persistence_dropped,
            "last_hard_failure": copy.deepcopy(_last_hard_failure),
            "repair": {
                **copy.deepcopy(_last_repair or {}),
                "active": _repair_active(),
                "requests": _repair_requests,
                "success_count": _repair_success,
                "failure_count": _repair_failures,
            },
            "last_maintenance": copy.deepcopy(_last_maintenance),
            "last_campaign_transition": copy.deepcopy(_last_campaign_transition),
            "last_structural_rejection": copy.deepcopy(_last_structural_rejection),
        }
    payload["laser_dac"] = _laser_dac.snapshot()
    payload["recovery"] = _recovery_report_surface()
    with _campaign_lock:
        payload["lantern"] = {
            "active": _active_campaign is not None,
            "active_campaign": copy.deepcopy(_active_campaign),
            "closing_campaigns": copy.deepcopy(_closing_campaigns),
            "restart_recovery_enabled": True,
        }
    return {"success": True, "message": "OK", "payload": payload}


def cmd_report(_: Optional[dict]) -> dict:
    with _state_lock:
        payload = {
            "schema": "PHOTONS_REPORT_V5",
            "operational_state": _operational_state_snapshot(),
            "subsystem": _subsystem_lifecycle_surface(),
            "fragments_received": _fragments_received,
            "fragments_queued": _fragments_queued,
            "fragments_processed": _fragments_processed,
            "fragments_rejected": _fragments_rejected,
            "disabled_ingress_dropped": _disabled_ingress_dropped,
            "photons_published": _photons_published,
            "rows_persisted": _rows_persisted,
            "ingress_queue_depth": _fragment_queue.qsize(),
            "ingress_queue_depth_max": _ingress_queue_depth_max,
            "persist_queue_depth": _persist_queue.qsize(),
            "persistence_storage": _persist_queue.snapshot(),
            "persist_queue_depth_max": _persist_queue_depth_max,
            "system_report_retry_count": _system_report_retry_count,
            "persistence_retry_count": _persistence_retry_count,
            "startup_infrastructure_wait_count": _startup_infrastructure_wait_count,
            "startup_infrastructure_wait_seconds_last": _startup_infrastructure_wait_seconds_last,
            "startup_infrastructure": copy.deepcopy(_last_startup_infrastructure_wait),
            "state_worker_started": _state_worker_started.is_set(),
            "persistence_worker_started": _persistence_worker_started.is_set(),
            "campaign_control_ready": _campaign_control_ready.is_set(),
            "campaign_start_count": _campaign_start_count,
            "campaign_stop_count": _campaign_stop_count,
            "stale_campaign_retire_count": _stale_campaign_retire_count,
            "stats_reset_requests": _stats_reset_requests,
            "stats_reset_success": _stats_reset_success,
            "stats_reset_failures": _stats_reset_failures,
            "report_photons_requests": _report_photons_requests,
            "report_stats_requests": _report_stats_requests,
            "clear_count": _clear_count,
            "delete_count": _delete_count,
            "truncate_count": _truncate_count,
            "flash_cut_count": _flash_cut_count,
            "inject_problem_requests": _inject_problem_requests,
            "inject_problem_failures": _inject_problem_failures,
            "last_maintenance": copy.deepcopy(_last_maintenance),
            "last_campaign_transition": copy.deepcopy(_last_campaign_transition),
            "last_structural_rejection": copy.deepcopy(_last_structural_rejection),
            "last_system_report_failure": copy.deepcopy(_last_system_report_failure),
            "last_persistence_failure": copy.deepcopy(_last_persistence_failure),
            "repair": {
                **copy.deepcopy(_last_repair or {}),
                "active": _repair_active(),
                "requests": _repair_requests,
                "success_count": _repair_success,
                "failure_count": _repair_failures,
            },
            "latest_fragment": copy.deepcopy(_latest_fragment),
            "latest_photons": copy.deepcopy(_latest_photons),
        }

    payload["cadence_timing"] = _cadence_report()
    payload["laser_dac"] = _laser_dac.snapshot()
    payload["recovery"] = _recovery_report_surface()
    with _campaign_lock:
        payload["lantern"] = {
            "campaign_type": CAMPAIGN_TYPE_LANTERN,
            "active": _active_campaign is not None,
            "active_campaign": (
                _campaign_public_decoration(_active_campaign)
                if _active_campaign is not None
                else None
            ),
            "closing_window_count": len(_closing_campaigns),
            "closing_windows": [
                _campaign_public_decoration(window)
                for window in _closing_campaigns
            ],
            "instrument_always_on": True,
            "campaign_changes_physical_measurement": False,
            "restart_recovery_enabled": True,
        }

    return {
        "success": True,
        "message": "OK",
        "payload": payload,
    }


def _release_after_repair(*, reason: str, details: Dict[str, Any]) -> Dict[str, Any]:
    """Clear a proved PHOTONS wedge and reopen ordinary canonical authorship."""
    global _operational_state
    global _last_hard_failure

    now_utc = _utc_now_z()
    with _hard_failure_lock:
        _hard_failure_event.clear()
        _last_hard_failure = None
        with _operational_state_lock:
            _operational_state = {
                "schema": OPERATIONAL_STATE_SCHEMA,
                "subsystem": "PHOTONS",
                "state": OPERATIONAL_STATE_RUNNING,
                "entered_at_utc": now_utc,
                "reason": str(reason),
                "source": "PHOTONS.REPAIR",
                "details": copy.deepcopy(details),
            }
            snapshot = copy.deepcopy(_operational_state)
    _runtime_recovery_hold.clear()
    _campaign_control_ready.set()
    return snapshot


def _repair_stats_reset_sync() -> Dict[str, Any]:
    """Run the existing ordered PHOTONS STATS_RESET contract and wait for its proof."""
    global _last_maintenance

    before = _latest_stats_epoch()
    requested_at = _utc_now_z()
    with _stats_reset_control_lock:
        if _stats_reset_in_progress.is_set():
            raise RuntimeError("PHOTONS STATS_RESET is already in progress")
        _stats_reset_in_progress.set()
        with _state_lock:
            _last_maintenance = {
                "action": "STATS_RESET",
                "requested_at_utc": requested_at,
                "success": None,
                "status": "statistics_reset_requested_by_repair",
                "source": "PHOTONS.REPAIR",
                "before": copy.deepcopy(before),
            }
    _stats_reset_arm_worker(requested_at, copy.deepcopy(before))

    deadline = time.monotonic() + PHOTONS_RECOVERY_PROOF_TIMEOUT_S
    while _stats_reset_in_progress.is_set():
        if time.monotonic() >= deadline:
            raise RuntimeError(
                f"PHOTONS.REPAIR STATS_RESET did not reach durable row 1 within {PHOTONS_RECOVERY_PROOF_TIMEOUT_S:.1f}s"
            )
        time.sleep(PHOTONS_PERSIST_RETRY_S)

    with _state_lock:
        result = copy.deepcopy(_last_maintenance or {})
    if result.get("action") != "STATS_RESET" or result.get("success") is not True:
        raise RuntimeError(f"PHOTONS.REPAIR implicit STATS_RESET failed: {result!r}")
    return result


def _repair_worker(*, trigger_state: Dict[str, Any], record: Dict[str, Any]) -> None:
    """Repair known PHOTONS wedges, escalating only when a narrower remedy fails."""
    global _repair_success, _repair_failures, _last_repair

    attempts: List[Dict[str, Any]] = []
    try:
        record["phase"] = "CLASSIFYING_LIVE_PRODUCER"
        with _state_lock:
            _last_repair = copy.deepcopy(record)

        _clear_recovery_proof_custody()
        _runtime_recovery_hold.clear()
        report = _fetch_teensy_recovery_report()
        record["producer_publication_started"] = bool(report.get("publication_started"))

        repaired_by = None
        repair_result: Dict[str, Any] = {}
        trigger_reason = str(trigger_state.get("reason") or "")
        force_stats_reset = trigger_reason == "producer_rolling_custody_lost"
        force_phase5 = trigger_reason in {
            "post_commit_recovery_proof_adjudication_failed",
            "ambient_producer_recovery_failed",
            "phase5_startup_recovery_failed",
        }

        if report.get("publication_started") and force_stats_reset:
            # Producer itself declared its rolling statistics custody unusable.
            # A read-only export cannot cure producer-authored invalidity; start a
            # new resettable statistics epoch while preserving physical lap custody.
            record["phase"] = "RESETTING_STATISTICS"
            with _state_lock:
                _last_repair = copy.deepcopy(record)
            stats_reset = _repair_stats_reset_sync()
            attempts.append({"strategy": "IMPLICIT_STATS_RESET", "success": True})
            repaired_by = "IMPLICIT_STATS_RESET"
            repair_result = {"stats_reset": stats_reset}
        elif force_phase5 or not report.get("publication_started"):
            # Recovery/proof wedges belong to the existing Phase-5 court. It will
            # decide live adoption, held resurrection, or cold start from current
            # producer testimony and durable custody.
            record["phase"] = "PHASE5_RECOVERY"
            with _state_lock:
                _last_repair = copy.deepcopy(record)
            recovery = _perform_phase5_recovery()
            attempts.append({"strategy": "PHASE5_RECOVERY", "success": True})
            repaired_by = "PHASE5_RECOVERY"
            repair_result = {"recovery": recovery}
        else:
            # Generic nonterminal wedge: first try the least destructive remedy,
            # exact live-producer ring reacquisition. Escalate to STATS_RESET only
            # if the producer cannot supply coherent bounded custody.
            try:
                record["phase"] = "REACQUIRING_LIVE_CUSTODY"
                with _state_lock:
                    _last_repair = copy.deepcopy(record)
                reacquired = _refresh_ppb_checkpoint_from_live_photons()
                attempts.append({"strategy": "LIVE_RING_REACQUIRE", "success": True})
                repaired_by = "LIVE_RING_REACQUIRE"
                repair_result = {"live_ring_reacquire": reacquired}
            except Exception as reacquire_exc:
                attempts.append({
                    "strategy": "LIVE_RING_REACQUIRE",
                    "success": False,
                    "error": str(reacquire_exc),
                })
                record["phase"] = "RESETTING_STATISTICS"
                with _state_lock:
                    _last_repair = copy.deepcopy(record)
                stats_reset = _repair_stats_reset_sync()
                attempts.append({"strategy": "IMPLICIT_STATS_RESET", "success": True})
                repaired_by = "IMPLICIT_STATS_RESET"
                repair_result = {"stats_reset": stats_reset}

        release_details = {
            "repaired_by": repaired_by,
            "attempts": copy.deepcopy(attempts),
            **copy.deepcopy(repair_result),
        }
        operational_state = _release_after_repair(
            reason="operator_repair_complete",
            details=release_details,
        )
        record.update({
            "phase": "SUCCEEDED",
            "completed_at_utc": _utc_now_z(),
            "success": True,
            "repaired_by": repaired_by,
            "attempts": copy.deepcopy(attempts),
            "result": copy.deepcopy(repair_result),
            "operational_state": operational_state,
            "next_action": "PHOTONS is usable now.",
        })
        with _state_lock:
            _repair_success += 1
            _last_repair = copy.deepcopy(record)
        logging.critical("🧯 [photons] REPAIR completed using %s", repaired_by)
    except Exception as exc:
        record.update({
            "phase": "FAILED",
            "completed_at_utc": _utc_now_z(),
            "success": False,
            "error": str(exc),
            "attempts": copy.deepcopy(attempts),
        })
        with _state_lock:
            _repair_failures += 1
            _last_repair = copy.deepcopy(record)
        if not _hard_failure_active():
            _enter_hard_failure(
                "operator_repair_failed",
                {"error": str(exc), "attempts": copy.deepcopy(attempts)},
                source="PHOTONS.REPAIR",
            )
        logging.exception("🛑 [photons] REPAIR failed; PHOTONS remains fail-closed")
    finally:
        _repair_event.clear()


def cmd_repair(_: Optional[dict]) -> Dict[str, Any]:
    """Diagnose and repair known PHOTONS wedges without operator mode arguments."""
    global _repair_requests, _repair_failures, _last_repair

    state = _operational_state_snapshot()
    state_name = str(state.get("state") or "").strip().upper()
    if _subsystem_lifecycle_known.is_set() and not _subsystem_enabled.is_set():
        return {
            "success": True,
            "message": "PHOTONS is deliberately DISABLED; no repair attempted",
            "payload": {
                "action": "NO_ACTION_DISABLED",
                "operational_state": state,
                "subsystem": _subsystem_lifecycle_surface(),
            },
        }
    if (
        state_name == OPERATIONAL_STATE_RUNNING
        and _campaign_control_ready.is_set()
        and not _hard_failure_active()
        and not _runtime_recovery_hold.is_set()
    ):
        checkpoint = _ppb_checkpoint_report_surface().get("checkpoint")
        return {
            "success": True,
            "message": "PHOTONS is already RUNNING; no repair required",
            "payload": {
                "action": "NO_ACTION_HEALTHY",
                "operational_state": state,
                "campaign_control_ready": True,
                "checkpoint_recoverable": (
                    bool(checkpoint.get("recoverable")) if isinstance(checkpoint, dict) else None
                ),
                "checkpoint_status": (
                    checkpoint.get("status") if isinstance(checkpoint, dict) else None
                ),
            },
        }

    with _repair_lock:
        if _repair_active():
            with _state_lock:
                current = copy.deepcopy(_last_repair or {})
            return {
                "success": True,
                "message": "PHOTONS REPAIR is already in progress",
                "payload": current,
            }
        if _stats_reset_in_progress.is_set():
            return {
                "success": False,
                "message": "PHOTONS REPAIR deferred while an explicit STATS_RESET owns the statistics boundary",
            }

        requested_at = _utc_now_z()
        record = {
            "schema": "PI_PHOTONS_REPAIR_V1",
            "requested_at_utc": requested_at,
            "phase": "IN_PROGRESS",
            "success": None,
            "trigger_state": state_name,
            "trigger_reason": state.get("reason"),
            "operator_arguments_required": False,
            "implicit_statistics_reset_allowed": True,
            "repair_policy": "LIVE_REACQUIRE_THEN_STATS_RESET_OR_PHASE5",
            "next_action": "Wait for PHOTONS.REPORT.repair.success=true.",
        }
        with _state_lock:
            _repair_requests += 1
            _last_repair = copy.deepcopy(record)
        _repair_event.set()
        _servo.suspend("REPAIR")
        try:
            threading.Thread(
                target=_repair_worker,
                kwargs={"trigger_state": copy.deepcopy(state), "record": record},
                daemon=True,
                name="photons-repair",
            ).start()
        except Exception as exc:
            _repair_event.clear()
            record.update({
                "phase": "FAILED_TO_START",
                "completed_at_utc": _utc_now_z(),
                "success": False,
                "error": str(exc),
            })
            with _state_lock:
                _repair_failures += 1
                _last_repair = copy.deepcopy(record)
            return {
                "success": False,
                "message": f"PHOTONS REPAIR could not start repair worker: {exc}",
                "payload": record,
            }

    return {
        "success": True,
        "message": "PHOTONS REPAIR accepted",
        "payload": copy.deepcopy(record),
    }


def cmd_servo_start(args: Optional[dict]) -> Dict[str, Any]:
    args = args or {}
    if set(args) - {"mode", "target_q"}:
        return dict(success=False, message="Use SERVO_START or SERVO_START mode=Q target_q=0.640")
    try:
        mode = str(args.get("mode", "HIGH1")).upper()
        with _campaign_lock:
            if mode == "Q" and (_active_campaign is not None or _closing_campaigns):
                return dict(success=False, message="Stop LANTERN and wait for STOP to close")
            if mode == "Q" and _servo.threshold_mv == 341:
                if _nor15_enabled:
                    raise ValueError("Stop NOR15 before 341 mV SERVO-Q")
                if not _nor14_rise:
                    target = _calibration.require_nor14_341()
                    if float(args.get("target_q", target)) != target:
                        raise ValueError(f"Selected 341 mV NOR14 profile requires target_q={target:.3f}")
                    if not _NOR14_RISE_PATH.exists():
                        _save_photons_setting(_NOR14_RISE_PATH, "0")
                    args = dict(args, target_q=target)
            payload = _servo.start(mode, args.get("target_q")) if args else _servo.start()
        return {"success": True, "message": "SERVO enabled", "payload": payload}
    except Exception as exc:
        return {"success": False, "message": str(exc), "payload": _servo.info()}


def cmd_servo_stop(_: Optional[dict]) -> Dict[str, Any]:
    try:
        return {"success": True, "message": "SERVO off; DAC unchanged", "payload": _servo.stop()}
    except OSError as exc:
        return {"success": False, "message": str(exc), "payload": _servo.info()}


def cmd_servo_info(_: Optional[dict]) -> Dict[str, Any]:
    return {"success": True, "message": "OK", "payload": _servo.info()}


def cmd_set_comparator(args: Optional[dict]) -> Dict[str, Any]:
    """Record the physical PD200T setting for subsequent ingress receipts."""
    if not args or set(args) != {"threshold_mv"}:
        return dict(success=False, message="SET_COMPARATOR requires threshold_mv=<mV>")
    busy = _campaign_control_gate("SET_COMPARATOR")
    if busy is not None:
        return busy
    with _campaign_lock:
        if _active_campaign is not None or _closing_campaigns:
            return dict(success=False, message="SET_COMPARATOR requires no active or closing LANTERN campaign")
        if _nor15_enabled:
            return dict(success=False, message="Use NOR15_STOP before changing the comparator.")
        try:
            payload = _servo.set_threshold(args["threshold_mv"])
        except (TypeError, ValueError, OverflowError, OSError) as exc:
            return dict(success=False, message=str(exc))
    return dict(success=True, message="Comparator setting recorded. Hardware unchanged.", payload=payload)


def cmd_servo_target(args: Optional[dict]) -> Dict[str, Any]:
    if args and set(args) == {"target_q"}:
        with _campaign_lock:
            if _active_campaign is not None or _closing_campaigns:
                return dict(success=False, message="Stop LANTERN and wait for STOP to close")
            try:
                if (_servo.threshold_mv == 341 and not _nor14_rise
                        and float(args["target_q"]) != _calibration.require_nor14_341()):
                    raise ValueError("Select NOR14_RISE enable=1 before changing the 341 mV NOR14 target")
                return dict(success=True, message="Q target saved",
                            payload=_servo.retarget_q(args["target_q"]))
            except (TypeError, ValueError, OverflowError, OSError) as exc:
                return dict(success=False, message=str(exc), payload=_servo.info())
    if not args or set(args) != {"target_mv"}:
        return dict(success=False, message="SERVO_TARGET requires target_mv=<mV> or target_q=<fraction>")
    try:
        return dict(success=True, message="HIGH1 target saved", payload=_servo.retarget(args["target_mv"]))
    except (TypeError, ValueError, OverflowError, OSError) as exc:
        return dict(success=False, message=str(exc), payload=_servo.info())


def _alpha_report_locked():
    row = _latest_photons or {}
    return {
        "scope": "CANONICAL" if (row.get("nor12r") or {}).get("model") in nor12r.PAIRED_MODELS else "PREVIEW_ONLY",
        "lap": copy.deepcopy(row.get("nor12r")),
        "seed": DEFAULT_SEED,
        "latest_sequence": row.get("sequence"),
        "latest_raw_ns": (row.get("nor12r") or {}).get("raw_ns"),
        "latest": copy.deepcopy(row.get("nor14_alpha")),
        "calibration": copy.deepcopy(row.get("nor14_calibration")),
    }


def cmd_nor14_alpha_info(args: Optional[dict]) -> Dict[str, Any]:
    if args:
        return {"success": False, "message": "NOR14_ALPHA_INFO takes no arguments"}
    with _state_lock:
        return {"success": True, "message": "OK", "payload": _alpha_report_locked()}


def cmd_nor14_cal_info(args: Optional[dict]) -> Dict[str, Any]:
    try:
        payload = _calibration.info(args)
        if not args:
            with _state_lock:
                lap = (_latest_photons or {}).get("nor12r")
                if not lap or lap.get("profile") in (None, payload.get("profile")):
                    payload["lap"] = copy.deepcopy(lap)
                    if lap and lap.get("policy") == nor12r.RISE_ONLY:
                        trial = copy.deepcopy(_latest_photons["nor14_calibration"])
                        payload.update(mode=trial["mode"], policy=trial["policy"], seed=trial["seed"],
                                       latest=trial, gate=trial["gate"])
        return dict(success=True, message="OK", payload=payload)
    except Exception as exc:
        return dict(success=False, message=str(exc))


def cmd_nor14_cal_backfill(args: Optional[dict]) -> Dict[str, Any]:
    """Preview retained provisional discoveries or commit that exact plan."""
    busy = _campaign_control_gate("NOR14_CAL_BACKFILL")
    if busy is not None:
        return busy
    try:
        with _campaign_lock:
            if _active_campaign is not None or _closing_campaigns:
                return dict(success=False,
                            message="NOR14 backfill requires no active or closing LANTERN campaign")
            payload = _calibration.backfill(args)
        if args and "apply" in args:
            logging.info("[photons/nor14] backfill %s revision %s q=%d HIGH1=%d",
                         payload["state"], payload["result_revision"],
                         len(payload["q"]), len(payload["high1"]))
        return dict(success=True, message=payload["state"], payload=payload)
    except Exception as exc:
        return dict(success=False, message=str(exc))


def cmd_nor14_cal_reset(args: Optional[dict]) -> Dict[str, Any]:
    """Reset only ambient NOR14 learning, preserving immutable revisions."""
    if args:
        return dict(success=False, message="NOR14_CAL_RESET takes no arguments")
    return _change_calibration("NOR14_CAL_RESET", _calibration.reset)


def cmd_set_calibration(args: Optional[dict]) -> Dict[str, Any]:
    return _change_calibration("SET_CALIBRATION", lambda row: _calibration.select(row, args or {}))


def _current_drive_receipt(row):
    """Do not bind a new selection to the last fragment before a command."""
    observed = row.get("laser_dac") or {}
    if observed.get("threshold_mv") is None:
        return False  # A restored pre-upgrade checkpoint cannot authorize a new selection.
    live = _laser_dac.snapshot()
    keys = ("state", "threshold_mv", "mode", "servo_target_mv", "servo_target_q")
    if observed["mode"] not in ("SERVO", "SERVO_Q"):
        keys += ("commanded_code",)
    return all(observed.get(k) == live.get(k) for k in keys)


def _change_calibration(command, change):
    busy = _campaign_control_gate(command)
    if busy is not None:
        return busy
    try:
        row = _latest_canonical_photons_snapshot()
        # Stored canonical LAP may already be normalized. Calibration binds
        # against the original measurement, just as it does in finish_live.
        row["nor12r"] = nor12r.raw_result(row)
        with _campaign_lock:
            if _active_campaign is not None or _closing_campaigns:
                return dict(success=False,
                            message=f"{command} requires no active or closing LANTERN campaign")
            if _nor15_enabled:
                return dict(success=False, message="Use NOR15_STOP before selecting a NOR14 profile")
            if _servo.owns_rise_drive and not _nor14_rise:
                return dict(success=False, message="Select NOR14_RISE enable=1 before changing the 341 mV NOR14 profile")
            if not _current_drive_receipt(row):
                return dict(success=False, message="Wait for a fragment with the current drive and comparator")
            payload = change(row)
        logging.info("[photons/nor14] %s %s", command, payload)
        message = "NOR14 calibration reset" if command == "NOR14_CAL_RESET" else "NOR14 calibration selected"
        return dict(success=True, message=message, payload=payload)
    except Exception as exc:
        return dict(success=False, message=str(exc))


def cmd_dac_info(_: Optional[dict]) -> Dict[str, Any]:
    with _servo.lock:
        try:
            payload = _laser_dac.readback()
        except Exception as exc:
            _servo.fault("DAC")
            return {"success": False, "message": str(exc),
                    "payload": _laser_dac.snapshot()}
    return {"success": True, "message": "OK", "payload": payload}


def cmd_set_dac(args: Optional[dict]) -> Dict[str, Any]:
    try:
        code = requested_code(args)
    except (ValueError, TypeError, OverflowError) as exc:
        return {"success": False, "message": str(exc)}
    try:
        with _servo.lock:
            _servo.stop("MANUAL")
            try:
                payload = _laser_dac.set_code(code)
            except Exception:
                _servo.fault("DAC")
                raise
    except Exception as exc:
        logging.exception("[photons/dac] explicit laser DAC command failed")
        return {"success": False, "message": str(exc),
                "payload": _laser_dac.snapshot()}
    logging.info("[photons/dac] manual code=%d DAC volts=%.6f", code,
                 payload["commanded_dac_v"])
    return {"success": True, "message": "OK", "payload": payload}


def cmd_temperature_target(args: Optional[dict]) -> Dict[str, Any]:
    """Set or query the BME PD reference for reporting and campaign statistics."""
    try:
        settings = _temperature_target.configure(args or {})
    except ValueError as exc:
        return {"success": False, "message": str(exc)}
    return {"success": True, "message": "OK", "payload": settings}


def _startup_photons_dac():
    # The command socket opens before PostgreSQL. Respect any intervening
    # operator stop. RISE_ONLY allows a new target while commissioning.
    with _campaign_lock, _servo.lock:
        if _servo.owns_rise_drive and not _nor14_rise:
            try:
                target = _calibration.require_nor14_341()
                if _servo.target_q != target:
                    raise ValueError(f"Saved Q {_servo.target_q} differs from profile target {target}")
            except ValueError as exc:
                logging.error("[photons/drive] cannot restore NOR14 SERVO-Q: %s", exc)
                _servo.fault("CONTROL")
        _servo.startup_dac()


def _restore_nor14_rise():
    global _nor14_rise
    try:
        value = _NOR14_RISE_PATH.read_text().strip()
    except FileNotFoundError:
        value = None  # Default AUTO is not an explicit 341 mV NOR14 selection.
    if value not in (None, "0", "1"):
        raise ValueError(f"Expected 0 or 1 in {_NOR14_RISE_PATH}")
    _nor14_rise = value == "1"
    return value


def cmd_nor14_rise(args):
    """Switch only ambient paired LAP. The last published row records actual use."""
    global _nor14_rise
    if args:
        if set(args) != {"enable"} or str(args["enable"]) not in ("0", "1"):
            return dict(success=False, message="Use NOR14_RISE enable=1 or enable=0")
        busy = _campaign_control_gate("NOR14_RISE")
        if busy is not None:
            return busy
        with _campaign_lock:
            if _active_campaign is not None or _closing_campaigns:
                return dict(success=False, message="Stop LANTERN and wait for STOP to close")
            if _nor15_enabled and str(args["enable"]) == "1":
                return dict(success=False, message="Stop NOR15 before selecting NOR14_RISE")
            value = str(args["enable"])
            if value == "0" and _servo.owns_rise_drive:
                try:
                    row = _latest_canonical_photons_snapshot()
                    if _nor15_enabled or not _current_drive_receipt(row):
                        raise ValueError("Wait for a current 341 mV SERVO-Q observation")
                    row["nor12r"] = nor12r.raw_result(row)
                    _calibration.require_nor14_341(row)
                except (RuntimeError, ValueError) as exc:
                    return dict(success=False, message=str(exc))
            try:
                _save_photons_setting(_NOR14_RISE_PATH, value)
            except OSError as exc:
                return dict(success=False, message=f"Cannot save NOR14_RISE: {exc}")
            _nor14_rise = value == "1"
    with _state_lock:
        row = _latest_photons or {}
        lap = row.get("nor12r") or {}
        return dict(success=True, message="Persistent setting. Changes apply on the next fragment.",
                    payload=dict(requested=_nor14_rise, published=lap.get("policy") == nor12r.RISE_ONLY,
                                 sequence=row.get("sequence"), reason=lap.get("reason"),
                                 fall_weight=lap.get("fall_weight"), lap_ns=lap.get("lap_ns"),
                                 rise_ns=(row.get("nor14_alpha") or {}).get("rise_ns")))


def _select_nor15(enabled, args):
    global _nor15_enabled
    busy = _campaign_control_gate("NOR15")
    if busy is not None:
        return busy
    with _campaign_lock:
        if _active_campaign is not None or _closing_campaigns:
            return dict(success=False, message="Stop LANTERN and wait for STOP to close")
        if enabled:
            if _nor14_rise:
                return dict(success=False, message="Disable NOR14_RISE before selecting NOR15")
            dac = _laser_dac.snapshot()
            threshold = nor15.pin(dac)["threshold_mv"]
            if dac.get("threshold_mv") != threshold:
                return dict(success=False, message="NOR15 requires 375 mV or legacy 349 mV")
            try:
                confirmed = float((args or {}).get("threshold_mv"))
            except (TypeError, ValueError, OverflowError):
                confirmed = None
            if confirmed != threshold:
                return dict(success=False, message=f"Confirm physical comparator with threshold_mv={threshold:g}")
            if not nor15.drive_ok(dac):
                return dict(success=False, message="NOR15 requires manual DAC code 48496, HIGH1 at 349 mV or SERVO-Q at 375 mV")
        _nor15_enabled = enabled
        return dict(success=True, message="Selection applies on next fragment. DAC unchanged.",
                    payload=dict(enabled=enabled, pin=nor15.pin(dac) if enabled else None))


COMMANDS = {
    "NOR14_RISE": cmd_nor14_rise,
    "NOR15_START": lambda args: _select_nor15(True, args),
    "NOR15_STOP": lambda args: _select_nor15(False, args),
    "TEMPERATURE_TARGET": cmd_temperature_target,
    "SET_COMPARATOR": cmd_set_comparator,
    "SERVO_START": cmd_servo_start,
    "SERVO_STOP": cmd_servo_stop,
    "SERVO_INFO": cmd_servo_info,
    "SERVO_TARGET": cmd_servo_target,
    # Historical sweep clients can query/stop. Never let an old fixed-drive
    # resume command silently start a moving actuator.
    "NOR12_START": lambda _: dict(success=False, message="Use SET_DAC volts=1.75 for fixed drive or SERVO_START"),
    "NOR12_STOP": cmd_servo_stop,
    "NOR12_INFO": cmd_servo_info,
    "NOR14_ALPHA_INFO": cmd_nor14_alpha_info,
    "NOR14_CAL_INFO": cmd_nor14_cal_info,
    "NOR14_CAL_BACKFILL": cmd_nor14_cal_backfill,
    "NOR14_CAL_RESET": cmd_nor14_cal_reset,
    "SET_CALIBRATION": cmd_set_calibration,
    "SET_DAC": cmd_set_dac,
    "DAC_INFO": cmd_dac_info,
    "ENABLE": cmd_enable,
    "DISABLE": cmd_disable,
    "START": cmd_start,
    "FLASH_CUT": cmd_flash_cut,
    "STOP": cmd_stop,
    "REPORT": cmd_report,
    "REPORT_PHOTONS": cmd_report_photons,
    "REPORT_STATS": cmd_report_stats,
    "REPORT_HISTOGRAM": cmd_report_histogram,
    "REPORT_RECOVERY": cmd_report_recovery,
    "STATS_RESET": cmd_stats_reset,
    "REPAIR": cmd_repair,
    "CLEAR": cmd_clear,
    "DELETE": cmd_delete,
    "TRUNCATE": cmd_truncate,
    "INJECT_PROBLEM": cmd_inject_problem,
    "LIST_CAMPAIGNS": cmd_list_campaigns,
    "PHOTONS_INFO": cmd_photons_info,
}

_HARD_FAILURE_READ_ONLY_COMMANDS = {
    "DAC_INFO",
    "SERVO_INFO", "NOR12_INFO",
    "NOR14_ALPHA_INFO",
    "NOR14_CAL_INFO",
    "REPORT_HISTOGRAM",
    "REPORT",
    "REPORT_PHOTONS",
    "REPORT_STATS",
    "REPORT_RECOVERY",
    "LIST_CAMPAIGNS",
    "PHOTONS_INFO",
}


_STATS_RESET_ALLOWED_COMMANDS = _HARD_FAILURE_READ_ONLY_COMMANDS | {
    "NOR14_CAL_STOP", "STATS_RESET", "REPAIR", "NOR12_STOP", "SERVO_STOP",
}


def _stats_reset_guard_command(
    command: str,
    handler,
):
    def guarded(args: Optional[dict]) -> Dict[str, Any]:
        if _stats_reset_in_progress.is_set() and command not in _STATS_RESET_ALLOWED_COMMANDS:
            return {
                "success": False,
                "message": (
                    f"PHOTONS.{command} refused while asynchronous STATS_RESET owns "
                    "the statistics epoch boundary"
                ),
                "payload": {
                    "stats_reset_in_progress": True,
                    "last_maintenance": copy.deepcopy(_last_maintenance or {}),
                },
            }
        return handler(args)

    return guarded


def _hard_failure_guard_command(
    command: str,
    handler,
):
    def guarded(args: Optional[dict]) -> Dict[str, Any]:
        if (
            _hard_failure_active()
            and command not in _HARD_FAILURE_READ_ONLY_COMMANDS
            and command not in {"NOR14_CAL_STOP", "REPAIR", "DISABLE", "NOR12_STOP", "SERVO_STOP"}
        ):
            return {
                "success": False,
                "message": f"PHOTONS.{command} refused: subsystem is latched in HARD_FAILURE",
                "payload": {"operational_state": _operational_state_snapshot()},
            }
        return handler(args)

    return guarded


COMMANDS = {
    name: _hard_failure_guard_command(
        name, _stats_reset_guard_command(name, handler)
    )
    for name, handler in COMMANDS.items()
}


# ---------------------------------------------------------------------
# Entrypoint
# ---------------------------------------------------------------------

def _startup_activate_detector_for_heartbeat(
    bringup: Dict[str, Any],
) -> Dict[str, Any]:
    """Make only the already-proved safe PD200T detector lane live."""
    # The caller has admitted the V4 modulation-idle report. Preserve an already-
    # active detector without another physical RPC; DRV200 bias is not Pi custody.
    if _require_bool(
        bringup.get("interrupt_active"),
        "PHOTONS commissioning bringup.interrupt_active",
    ):
        return {
            "changed": False,
            "status": "detector_already_active",
            "interrupt_subscribed": True,
            "interrupt_active": True,
            "laser_mod_level": bringup["laser_mod_level"],
            "laser_mod_active_high": bringup["laser_mod_active_high"],
            "publication_started": False,
            "race_engine_active": False,
        }

    response = send_command(
        machine="TEENSY",
        subsystem=SUBSYSTEM,
        command="DETECTOR_ACTIVATE",
    )
    payload = response.get("payload") if isinstance(response, dict) else None
    if (
        not isinstance(response, dict)
        or not response.get("success")
        or not isinstance(payload, dict)
        or payload.get("status") != "detector_activated"
    ):
        raise RuntimeError(
            f"Teensy PHOTONS.DETECTOR_ACTIVATE failed during heartbeat cutover: {response!r}"
        )
    if (
        _require_bool(
            payload.get("interrupt_subscribed"),
            "PHOTONS.DETECTOR_ACTIVATE.interrupt_subscribed",
        ) is not True
        or _require_bool(
            payload.get("interrupt_active"),
            "PHOTONS.DETECTOR_ACTIVATE.interrupt_active",
        ) is not True
        or _require_int(
            payload.get("laser_mod_level"),
            "PHOTONS.DETECTOR_ACTIVATE.laser_mod_level",
        ) != 0
        or _require_bool(
            payload.get("laser_mod_active_high"),
            "PHOTONS.DETECTOR_ACTIVATE.laser_mod_active_high",
        ) is not True
        or _require_bool(
            payload.get("publication_started"),
            "PHOTONS.DETECTOR_ACTIVATE.publication_started",
        ) is not False
        or _require_bool(
            payload.get("race_engine_active"),
            "PHOTONS.DETECTOR_ACTIVATE.race_engine_active",
        ) is not False
    ):
        raise RuntimeError(
            "PHOTONS detector activation violated the commissioning safety envelope"
        )
    return {"changed": True, **copy.deepcopy(payload)}


def _known_m2_publication_failure_cutover_source() -> Dict[str, Any]:
    """Authorize only the operator-requested retirement of incident row 2164036.

    This is a one-time epoch break, not reconstruction of the missing statistic.
    A newer row or different evidence requires a separate recovery decision.
    """
    with open_db(row_dict=True) as conn:
        cur = conn.cursor()
        cur.execute(
            """
            SELECT id, sequence, payload
            FROM campaign_detail
            WHERE campaign_type = %s
              AND payload #>> '{photons,source}' = %s
            ORDER BY id DESC
            LIMIT 1
            """,
            (CAMPAIGN_TYPE_LANTERN, "PD200T_REAL_RACE"),
        )
        row = cur.fetchone()
    if row is None or int(row["id"]) != 2164036 or int(row["sequence"]) != 53668:
        raise RuntimeError("one-time PHOTONS M2 cutover does not match newest incident row 2164036/53668")
    payload = row["payload"]
    if isinstance(payload, str):
        payload = json.loads(payload)
    payload = _require_dict(payload, "M2 cutover source payload")
    instrument = _require_dict(payload.get("photons"), "M2 cutover source photons")
    science = _require_dict(instrument.get("science"), "M2 cutover source science")
    excluded = _require_dict(science.get("excluded"), "M2 cutover source excluded")
    raw = _require_dict(excluded.get("raw_cycles"), "M2 cutover source raw_cycles")
    if (
        payload.get("schema") != PHOTONS_SCHEMA
        or _require_int(excluded.get("count"), "M2 cutover excluded.count") != 185644232
        or _require_int(raw.get("n"), "M2 cutover raw.n") != 185644232
        or "m2" not in raw
        or raw["m2"] is not None
        or _require_float(raw.get("max"), "M2 cutover raw.max") != 2940389674.0
    ):
        raise RuntimeError("one-time PHOTONS M2 cutover source evidence differs from the reported incident")
    return {
        "source_detail_id": int(row["id"]),
        "source_sequence": int(row["sequence"]),
        "excluded_raw_cycles": copy.deepcopy(raw),
        "authorization": "OPERATOR_REQUESTED_INCIDENT_2164036_EPOCH_RESTART",
        "authorized_at_utc": _utc_now_z(),
        "old_statistics_restored": False,
    }


def _startup_commissioning_empty_heartbeat_cutover(
    *,
    attempt_generation: int,
    failure: Exception,
    bringup: Dict[str, Any],
) -> Optional[Dict[str, Any]]:
    """Cut known non-resurrectable commissioning ancestry into a new empty epoch."""
    failure_text = str(failure)

    # Commissioning cutovers are deliberately narrow.  Preserve arbitrary recovery
    # contradictions as a hold, but recognize the already-defined boundaries:
    # pre-heartbeat invalid statistics and the exact retired 1 kHz / 91 us race
    # geometry replaced by LANTERN V1.0's return-driven 200 ns race.
    cutover_reason: Optional[str] = None
    incident_source: Optional[Dict[str, Any]] = None
    from_epoch = "UNRECOVERABLE_PD200T_REAL_RACE_HISTORY"
    if "canonical PHOTONS statistics are invalid" in failure_text:
        cutover_reason = "INVALID_PRE_HEARTBEAT_STATISTICS"
    elif (
        "durable PHOTONS race geometry does not match this firmware epoch: "
        "durable=(1000, 1000000, 91000)"
    ) in failure_text:
        cutover_reason = "LANTERN_V1_RETURN_DRIVEN_RACE_EPOCH"
        from_epoch = "PD200T_REAL_RACE_1KHZ_91US"
    elif (
        "newest durable PHOTONS row failed recovery authority" in failure_text
        and "PHOTONS.science.excluded.raw_cycles.m2 must be numeric; got None" in failure_text
    ):
        incident_source = _known_m2_publication_failure_cutover_source()
        cutover_reason = "OPERATOR_AUTHORIZED_M2_PUBLICATION_RANGE_EPOCH_BREAK"
        from_epoch = "PD200T_REAL_RACE_FIXED_DECIMAL_M2_INCIDENT_2164036"
    else:
        return None

    active_master = _load_active_lantern_master()
    if active_master is not None:
        logging.warning(
            "🧪 [photons/startup] commissioning heartbeat cutover refused because "
            "LANTERN campaign '%s' is active; preserving the explicit hold",
            active_master.get("campaign"),
        )
        return None

    historical_rows = _count_current_lantern_details()
    detector = _startup_activate_detector_for_heartbeat(bringup)

    current_generation = _runtime_teensy_rpc_generation()
    if current_generation != int(attempt_generation):
        raise RuntimeError(
            "Teensy transport generation changed during PHOTONS commissioning "
            f"heartbeat cutover: expected={attempt_generation} observed={current_generation}"
        )

    migration = {
        "schema": "PHOTONS_COMMISSIONING_EMPTY_HEARTBEAT_CUTOVER_V1",
        "from_source": from_epoch,
        "to_source": "PD200T_REAL_RACE",
        "cutover_reason": cutover_reason,
        "historical_detail_rows_preserved": int(historical_rows),
        "producer_action": "COLD_START_EMPTY_HEARTBEAT_EPOCH",
        "blocked_recovery_error": failure_text,
    }
    if incident_source is not None:
        migration["incident_source"] = incident_source
    logging.warning(
        "🫀 [photons/startup] safe commissioning producer has no active LANTERN; "
        "preserving %d historical PHOTONS row(s), activating detector=%s, and "
        "cold-starting a new 1 Hz empty-heartbeat epoch with race engine held",
        int(historical_rows),
        bool(detector.get("changed")),
    )
    result = _startup_cold_start(
        active_master=None,
        rows_seen=int(historical_rows),
        source_epoch_migration=migration,
    )
    result["commissioning_heartbeat_cutover"] = {
        "detector": copy.deepcopy(detector),
        "historical_detail_rows_preserved": int(historical_rows),
        "blocked_recovery_error": failure_text,
    }
    return result


def _wait_for_acquisition_restart() -> None:
    """Keep reports alive until the operator supplies a fresh, held producer."""
    _campaign_control_ready.clear()
    _runtime_recovery_hold.set()
    _clear_recovery_proof_custody()
    retired = 0
    last_log_at = None
    started = time.monotonic()
    while True:
        # These queued rows belong to the superseded acquisition epoch. The existing
        # cutover already retires them; do it while waiting so an unattended
        # deployment cannot grow an unbounded queue. Durable rows are untouched.
        retired += _retire_fragment_queue_via_owner("ACQUISITION_RESTART_WAIT")
        report = None
        error = None
        try:
            report = _fetch_teensy_recovery_report()
        except Exception as exc:
            # USB/RPC can disappear during the requested reboot. This waiting
            # state admits no science; full recovery validation runs again below.
            error = str(exc)
        if (report is not None and report["enabled"]
                and not report["publication_started"]
                and not report["staging_active"]
                and report.get("acquisition_id") == ACQUISITION_ID):
            _recovery_status_set(
                "CLASSIFYING", action_required=None, error=None,
                ingress_rows_retired=retired,
            )
            return
        now = time.monotonic()
        _recovery_status_set(
            "WAITING_FOR_ACQUISITION_REBOOT",
            acquisition_id=ACQUISITION_ID,
            observed_acquisition_id=(report or {}).get("acquisition_id"),
            action_required="Flash matching Teensy firmware; PHOTONS will retry automatically",
            ingress_rows_retired=retired,
            waited_s=round(now - started, 3),
            error=error,
        )
        if last_log_at is None or now - last_log_at >= STARTUP_INFRASTRUCTURE_STATUS_LOG_INTERVAL_S:
            logging.warning(
                "[photons/startup] acquisition changed; waiting for matching Teensy firmware "
                "without HARD_FAILURE (%.1fs, %d old-acquisition ingress rows retired). "
                "Flash matching firmware; recovery will resume automatically.",
                now - started, retired,
            )
            last_log_at = now
        time.sleep(1.0)


def _startup_lifecycle_report():
    """Allow a Pi-first deployment to reach the existing firmware cutover wait."""
    while True:
        try:
            return _fetch_teensy_recovery_report()
        except _AcquisitionRestartRequired:
            _wait_for_acquisition_restart()
            _wait_for_startup_infrastructure()


def _startup_phase5_recovery_with_generation_retry(
    *, operator_enable_args: Optional[Dict[str, Any]] = None,
) -> Tuple[Dict[str, Any], int]:
    """Run Phase 5 against one proved Teensy transport generation at a time.

    A generation change is infrastructure invalidation, not a PHOTONS scientific
    contradiction. Discard only process-local proof expectation, wait for the
    replacement RPC lease, and classify again. Surviving producers are read-only;
    aggregate installation belongs only to the held/newborn restore branch. Any
    failure while the same generation remains proved is still terminal.
    """
    while True:
        attempt_generation = _runtime_teensy_rpc_generation()
        if attempt_generation is None:
            _wait_for_startup_infrastructure()
            continue

        survival_barrier = time.monotonic()
        logging.info(
            "🧭 [photons/startup] armed current-session PHOTONS_FRAGMENT survival "
            "barrier on transport generation=%d; healthy producer reuse will issue zero Teensy RPC",
            int(attempt_generation),
        )
        try:
            if operator_enable_args is not None:
                # Only an in-flight operator ENABLE owns physical admission on a
                # replacement Teensy lifetime. Ordinary startup/live adoption must
                # preserve disabled firmware and its zero-RPC survivor path.
                lifecycle_report = _fetch_teensy_recovery_report()
                if not bool(lifecycle_report.get("enabled")):
                    _request_teensy_subsystem_command(
                        "ENABLE",
                        accepted_statuses={"enabled", "already_enabled"},
                        args=copy.deepcopy(operator_enable_args),
                    )
            recovery = _perform_phase5_recovery(
                transport_generation=int(attempt_generation),
                survival_ingress_barrier_monotonic=survival_barrier,
            )
        except _AcquisitionRestartRequired:
            _wait_for_acquisition_restart()
            _wait_for_startup_infrastructure()
            # Reread both durable history and the transport generation. Do not
            # reuse the previous producer's recovery or campaign testimony.
            continue
        except Exception as exc:
            current_generation = _runtime_teensy_rpc_generation()
            if (
                current_generation is not None
                and int(current_generation) == int(attempt_generation)
            ):
                # During bounded optical bring-up the firmware deliberately keeps
                # publication and the race engine stopped. An old durable science
                # row may therefore fail the production recovery court while the
                # live producer is still in an explicitly safe commissioning state.
                # Preserve the recovery failure as testimony, but do not misclassify
                # that intentional hold as a subsystem HARD_FAILURE.
                bringup = _fetch_teensy_bringup_report()
                if bringup is not None:
                    cutover = _startup_commissioning_empty_heartbeat_cutover(
                        attempt_generation=int(attempt_generation),
                        failure=exc,
                        bringup=bringup,
                    )
                    if cutover is not None:
                        return cutover, int(attempt_generation)

                    _campaign_control_ready.clear()
                    _runtime_recovery_hold.clear()
                    _clear_recovery_proof_custody()
                    result = {
                        "mode": "COMMISSIONING_HOLD",
                        "producer_mutated": False,
                        "transport_generation": int(attempt_generation),
                        "blocked_recovery_error": str(exc),
                        "bringup_report": copy.deepcopy(bringup),
                    }
                    _recovery_status_set("COMMISSIONING_HOLD", **result)
                    logging.warning(
                        "🧪 [photons/startup] explicit PHOTONS bring-up hold is active "
                        "on transport generation=%d; preserving Phase-5 recovery failure "
                        "without latching HARD_FAILURE: %s",
                        int(attempt_generation),
                        exc,
                    )
                    return result, int(attempt_generation)
                raise

            _campaign_control_ready.clear()
            _runtime_recovery_hold.clear()
            _clear_recovery_proof_custody()
            _recovery_status_set(
                "WAITING_FOR_REATTACH",
                invalidated_generation=int(attempt_generation),
                observed_generation=(
                    int(current_generation)
                    if current_generation is not None
                    else None
                ),
                error=str(exc),
            )
            logging.warning(
                "⚠️ [photons/live restore] startup recovery on Teensy RPC "
                "generation=%d was invalidated by a transport boundary: %s; "
                "waiting for a proved replacement generation and reclassifying",
                int(attempt_generation),
                exc,
            )
            _wait_for_startup_infrastructure()
            continue

        current_generation = _runtime_teensy_rpc_generation()
        if (
            current_generation is not None
            and int(current_generation) == int(attempt_generation)
        ):
            return recovery, int(current_generation)

        # Phase 5 may have crossed durability immediately before the USB/producer
        # boundary. That completed transaction remains historical truth, but it
        # cannot authorize RUNNING against a different current Teensy lifetime.
        _campaign_control_ready.clear()
        _runtime_recovery_hold.clear()
        _clear_recovery_proof_custody()
        _recovery_status_set(
            "WAITING_FOR_REATTACH",
            invalidated_generation=int(attempt_generation),
            observed_generation=(
                int(current_generation)
                if current_generation is not None
                else None
            ),
            completed_attempt=True,
        )
        logging.warning(
            "⚠️ [photons/live restore] Phase 5 completed on Teensy RPC generation=%d "
            "but that generation was no longer current before RUNNING admission; "
            "reclassifying the replacement producer",
            int(attempt_generation),
        )
        _wait_for_startup_infrastructure()


def _terminate(signum, frame):
    raise SystemExit(0)


def run() -> None:
    signal.signal(signal.SIGTERM, _terminate)
    try:
        _run()
    finally:
        _campaign_control_ready.clear()
        _servo.suspend("SHUTDOWN")
        _calibration.close()


def _run() -> None:
    setup_logging()
    _hard_failure_event.clear()
    _repair_event.clear()
    _set_operational_state(
        OPERATIONAL_STATE_STARTING,
        reason="process_start",
        source="RUN",
    )
    _campaign_control_ready.clear()
    _recovery_proof_durable.clear()
    _startup_live_adopt_custody_active.clear()
    _ppb_checkpoint_reacquire_requested.clear()
    _runtime_recovery_hold.clear()
    _subsystem_lifecycle_known.clear()
    _subsystem_enabled.clear()

    logging.info(
        "[photons] starting canonical PHOTONS_V1 with Phase-3 literal durable recovery, "
        "authoritative SYSTEM context, ordered state/persistence workers, and "
        "Pi-owned LANTERN provenance ingress=%s publication=%s campaign_type=%s",
        PHOTONS_FRAGMENT_TOPIC,
        PHOTONS_TOPIC,
        CAMPAIGN_TYPE_LANTERN,
    )

    # Commands may arrive before DAC adoption. Read any durable stop first.
    saved_rise = _restore_nor14_rise()
    _servo.restore_hold(rise_only=_nor14_rise and not _nor15_enabled,
                        nor14_341=saved_rise == "0" and not _nor15_enabled)
    server_setup(
        subsystem=SUBSYSTEM,
        commands=COMMANDS,
        publication_handler=on_publication,
        blocking=False,
    )

    # Preserve the complete surviving-producer prefix while infrastructure comes
    # back after a Pi boot.  The command/publication surface is already open and
    # PHOTONS_FRAGMENT ingress is unbounded, but durable reads and Teensy commands
    # are forbidden until SYSTEM proves both application planes NOMINAL.
    _wait_for_startup_infrastructure()

    _temperature_target.load()
    _calibration.startup()

    # Adopt an existing DAC setting before recovery may need returning photons.
    # A DAC fault remains observable and needs an explicit SET_DAC to recover.
    _startup_photons_dac()

    # ENABLE/DISABLE is a system-level authority boundary. A normal Teensy boot
    # initializes PHOTONS enabled; a Pi-only restart may find an explicit DISABLE.
    # Mirror that state rather than treating intentional silence as a failure.
    try:
        lifecycle_report = _startup_lifecycle_report()
    except Exception as exc:
        _enter_hard_failure(
            "startup_lifecycle_preflight_failed",
            {"error": str(exc)},
            source="PHOTONS_LIFECYCLE",
        )
        logging.info(
            "🏁 [photons] entering main loop operational_state=%s",
            _operational_state_snapshot().get("state"),
        )
        while True:
            time.sleep(3600)

    _subsystem_lifecycle_known.set()
    if not bool(lifecycle_report.get("enabled")):
        _subsystem_enabled.clear()
        _campaign_control_ready.clear()
        _runtime_recovery_hold.set()
        _recovery_status_set("DISABLED", reason="firmware_disabled")
        _set_operational_state(
            OPERATIONAL_STATE_DISABLED,
            reason="firmware_disabled",
            source="RUN",
            details={"firmware": copy.deepcopy(lifecycle_report)},
        )
        logging.info(
            "⏹️ [photons] firmware is DISABLED; suppressing startup recovery "
            "until explicit PHOTONS.ENABLE"
        )
        logging.info(
            "🏁 [photons] entering main loop operational_state=%s",
            _operational_state_snapshot().get("state"),
        )
        while True:
            time.sleep(3600)

    _subsystem_enabled.set()

    # An already-enabled Teensy (for example after a Pi-only service restart)
    # retains the existing Phase-5 continuity court.
    # Firmware remains held until the Pi delivers one explicit recovery verdict:
    # aggregate restore (with complete rings or an exact literal suffix), live
    # reattachment, or scientifically empty cold start.
    _set_operational_state(
        OPERATIONAL_STATE_RECOVERING,
        reason="phase5_startup_recovery",
        source="RUN",
    )
    try:
        recovery, initial_generation = _startup_phase5_recovery_with_generation_retry()
    except Exception as exc:
        _enter_hard_failure(
            "phase5_startup_recovery_failed",
            {
                "error": str(exc),
                "recovery": _recovery_report_surface(),
            },
            source="PHOTONS_PHASE5_RECOVERY",
        )
    else:
        if recovery.get("mode") == "COMMISSIONING_HOLD":
            # Bring-up is a deliberate non-operational lifecycle: keep the Pi service
            # alive and observable, but do not open campaign mutation or start the
            # production producer-lifetime monitor while PHOTONS_FRAGMENT is
            # intentionally held. The matching firmware now decouples the 1 Hz
            # publisher from race production; this fallback remains only for a held
            # state whose durable history is not provably an empty heartbeat epoch.
            _campaign_control_ready.clear()
            _set_operational_state(
                OPERATIONAL_STATE_RECOVERING,
                reason="commissioning_hold",
                source=PHOTONS_BRINGUP_SCHEMA,
                details=copy.deepcopy(recovery),
            )
            logging.warning(
                "🧪 [photons] commissioning hold admitted without HARD_FAILURE: "
                "publication=false race_engine=false detector_active=%s "
                "laser_mod_level=%s active_high=%s",
                bool((recovery.get("bringup_report") or {}).get("interrupt_active")),
                (recovery.get("bringup_report") or {}).get("laser_mod_level"),
                (recovery.get("bringup_report") or {}).get("laser_mod_active_high"),
            )
        else:
            # START/STOP/maintenance control opens only after an advancing
            # post-restart row has crossed the complete ordered persistence transaction
            # on the same transport generation that was classified.
            _campaign_control_ready.set()
            _set_operational_state(
                OPERATIONAL_STATE_RUNNING,
                reason="phase5_recovery_complete",
                source="RUN",
            )
            if recovery.get("mode") == "LIVE_PRODUCER_ADOPT":
                _request_incomplete_ppb_reacquisition(
                    "STARTUP_SURVIVING_PRODUCER"
                )
            proof = recovery.get("proof") if isinstance(recovery.get("proof"), dict) else {}
            _start_runtime_teensy_generation_monitor(initial_generation)
            logging.info(
                "✅ [photons] startup recovery complete: mode=%s producer_mutated=%s; "
                "source detail=%s update=%s -> durable proof update=%s; "
                "Better-Buckets history=%s%s; campaign_restored=%s",
                recovery.get("mode") or "unknown",
                recovery["producer_mutated"],
                recovery.get("source_detail_id") or "none",
                recovery.get("source_update_count") or "n/a",
                proof.get("update_count") or "n/a",
                recovery.get("ppb_history_scope") or "not applicable",
                " (truncated)" if recovery.get("ppb_history_truncated") else "",
                bool(recovery.get("campaign_restored_in_commit")),
            )

    logging.info(
        "🏁 [photons] entering main loop operational_state=%s",
        _operational_state_snapshot().get("state"),
    )
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    run()
