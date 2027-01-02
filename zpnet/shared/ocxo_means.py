"""Trailing means of firmware-measured OCXO intervals at completed GNSS seconds."""

from collections import deque
from dataclasses import dataclass
from datetime import datetime
from typing import Optional

WINDOWS = (("60_sec", 60), ("10_min", 600), ("60_min", 3600), ("8_hour", 28800), ("24_hour", 86400))
LANES = ("ocxo1", "ocxo2")


class IntervalWindow:
    def __init__(self, seconds):
        self.seconds = seconds
        self.rows = deque()
        self.sums = [0, 0]
        self.counts = [0, 0]

    def append(self, row):
        second, *samples = row
        while self.rows and self.rows[0][0] <= second - self.seconds:
            _, *old = self.rows.popleft()
            for i, ns in enumerate(old):
                if ns is not None:
                    self.sums[i] -= ns
                    self.counts[i] -= 1
        if any(ns is not None for ns in samples):
            self.rows.append(row)
            for i, ns in enumerate(samples):
                if ns is not None:
                    self.sums[i] += ns
                    self.counts[i] += 1


class IntervalHistory:
    def __init__(self):
        self.windows = {key: IntervalWindow(seconds) for key, seconds in WINDOWS}
        self.second = None
        self.sequence = None
        self.segment = None

    @classmethod
    def from_archive(cls, rows):
        # Walk the original PPS placement rule once. Only the last day is
        # needed to populate the five independent rolling windows.
        history = cls()
        windows = history.windows
        history.windows = {"24_hour": windows["24_hour"]}
        for row in rows:
            history.observe(*row[1:6])
        history.windows = windows
        day = windows["24_hour"].rows
        for key, length in WINDOWS[:-1]:
            window = windows[key]
            for row in day:
                if row[0] > history.second - length:
                    window.append(row)
        return history

    def append(self, second, sequence, one, two):
        # Archive rows already carry their assigned PPS second. A duplicate
        # cannot contribute twice, including at the archive/live handoff.
        if self.second is not None and second <= self.second:
            return
        row = (second, one, two)
        for window in self.windows.values():
            window.append(row)
        self.second, self.sequence = second, sequence

    def observe(self, utc, sequence, one, two, segment=None):
        if segment is not None:
            if self.segment is not None and segment != self.segment:
                self.sequence = None
            self.segment = segment
        if self.sequence is None:
            second = max(utc, self.second + 1) if self.second is not None else utc
        elif sequence <= self.sequence:
            return
        else:
            # Place the measured second on the PPS timeline. Missing PPS rows
            # advance the window, but never add a measurement.
            second = self.second + sequence - self.sequence
        self.append(second, sequence, one, two)

    def results(self):
        means, coverage = {}, {}
        for key, window in self.windows.items():
            coverage[key] = dict(zip(LANES, window.counts))
            lanes = {lane: window.sums[i] / window.counts[i]
                     for i, lane in enumerate(LANES) if window.counts[i]}
            if lanes:
                means[key] = lanes
        return means, coverage


@dataclass
class OcxoSource:
    survived: bool
    last: dict
    segment: Optional[int]
    history: Optional[IntervalHistory] = None


class RecoveredOcxoMeans:
    def __init__(self):
        self.history = IntervalHistory()
        self.source = None
        self.restored = False
        self.last = {}
        self.pending = deque(maxlen=86401)

    def publish(self, state, source, startup=False, ingress_utc=None):
        clocks = state["clocks"]
        samples = tuple(clocks.get(lane + "_interval_ns") for lane in LANES)
        if any(ns is not None and (type(ns) is not int or ns <= 0) for ns in samples):
            raise ValueError("Malformed OCXO interval in CLOCKS_FRAGMENT")
        at = ingress_utc or state["published_at_utc"]
        utc = int(datetime.fromisoformat(at.replace("Z", "+00:00")).timestamp())
        point = (utc, int(state["sequence"]), *samples)

        if source is not None and source is not self.source:
            if not source.survived:
                self.pending.clear()
                self.history = IntervalHistory()
            self.source = source
            self.last = {key: dict(value) for key, value in source.last.items()}
            self.restored = False
        if source is not None and not self.restored and source.history is not None:
            self.history = source.history
            if not source.survived:
                self.history.sequence = None
            elif self.history.segment is not None:
                source.segment = self.history.segment
            if source.segment is None:
                source.segment = 0
            for early in self.pending:
                self.history.observe(*early, segment=source.segment)
            self.pending.clear()
            self.restored = True

        waiting = (source is None and startup) or (source is not None and not self.restored)
        if waiting:
            self.pending.append(point)
        elif self.pending:
            self.pending.clear()
        segment = source.segment if source is not None else (None if startup else 0)
        self.history.observe(*point, segment=segment)
        if segment is not None:
            clocks["ocxo_segment"] = segment
        clocks["ocxo_sample_second"] = self.history.second
        means, coverage = ({}, {}) if waiting else self.history.results()
        clocks["ocxo_mean_ns"] = means
        clocks["ocxo_measured_seconds"] = coverage
        for key, lanes in means.items():
            self.last.setdefault(key, {}).update(lanes, at=at)
        clocks["ocxo_last_measured"] = {
            key: dict(value) for key, value in self.last.items()
            if any(lane in value and lane not in means.get(key, {}) for lane in LANES)}
