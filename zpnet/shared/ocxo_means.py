"""Full-span OCXO nanoseconds per GNSS second at completed PPS endpoints."""

from array import array
from dataclasses import dataclass
import logging


# Four unsigned 64-bit words per PPS, about 2.64 MiB for a full day.
HISTORY_SIZE = 86_401
WINDOWS = (("60_sec", 60), ("10_min", 600), ("60_min", 3600), ("24_hour", 86_400))


class OcxoMeans:
    def __init__(self):
        self.history = array("Q")
        self.epoch = None
        self.sequence = 0

    def observe(self, clocks, archived=None):
        faces = clocks["clockfaces"]
        sequence = int(faces["pps_sequence"])
        epoch = clocks["stats"]["reset_count"]
        if not self.history or epoch != self.epoch or sequence < self.sequence:
            self.history = array("Q", [0]) * (4 * HISTORY_SIZE)
        self.epoch, self.sequence = epoch, sequence
        slot = 4 * (sequence % HISTORY_SIZE)
        gnss = int(faces["gnss_ns"])
        ocxo1 = int(faces["ocxo1_ns"])
        ocxo2 = int(faces["ocxo2_ns"])
        self.history[slot:slot + 4] = array("Q", (sequence + 1, gnss, ocxo1, ocxo2))
        means = {}
        for window, seconds in WINDOWS:
            anchor_sequence = sequence - seconds
            anchor = 4 * (anchor_sequence % HISTORY_SIZE)
            if anchor_sequence < 0:
                continue
            if self.history[anchor] == anchor_sequence + 1:
                prior = self.history[anchor + 1:anchor + 4]
            else:
                prior = (archived or {}).get(anchor_sequence)
            if prior is not None and gnss - prior[0] == seconds * 1_000_000_000:
                means[window] = {
                    "ocxo1": (ocxo1 - prior[1]) / seconds,
                    "ocxo2": (ocxo2 - prior[2]) / seconds,
                }
        return means


@dataclass(frozen=True)
class OcxoSource:
    detail_id: int
    epoch: int
    sequence: int
    survived: bool
    after_id: int
    last: dict
    anchors: dict


class RecoveredOcxoMeans:
    def __init__(self, submit):
        self.submit = submit
        self.live = OcxoMeans()
        self.source = None
        self.last = {}
        self.archive = {}
        self.pending = None
        self.next_read = 0
        self.floor = 0

    def publish(self, state, source):
        clocks = state["clocks"]
        seq = int(clocks["clockfaces"]["pps_sequence"])
        epoch = int(clocks["stats"]["reset_count"])
        if source is not self.source:
            self.source = source
            self.last = dict(source.last)
            self.floor = source.after_id if source.survived else source.detail_id
            if not source.survived:
                self.live = OcxoMeans()
            self.archive = dict(source.anchors) if source.survived else {}
            if self.pending:
                self.pending.cancel()
            self.pending = None
            self.next_read = 0

        if self.pending and self.pending.done():
            try:
                self.archive.update(self.pending.result())
            except Exception:
                logging.exception("[clocks] reading durable OCXO endpoints; retrying")
                self.next_read = seq + 2
            self.pending = None

        eligible = (source and source.survived and source.epoch == epoch
                    and source.sequence <= seq <= source.sequence + 86400)
        if eligible and self.pending is None and seq >= self.next_read:
            self.archive = {k: v for k, v in self.archive.items()
                            if any(0 <= k - (seq - n) <= 31 for _, n in WINDOWS)}
            self.pending = self.submit(source, seq)
            self.next_read = seq + 16
        live = self.live.observe(clocks, self.archive if eligible else None)
        clocks["ocxo_mean_ns"] = live
        clocks["ocxo_history_after_id"] = self.floor
        for key, values in live.items():
            self.last[key] = dict(values, at=state["published_at_utc"])
        clocks["ocxo_last_measured"] = {k: v for k, v in self.last.items() if k not in live}
