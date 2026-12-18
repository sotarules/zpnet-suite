"""zt photons_rollback_test — offline rollback, retry and local savepoint timing."""
import copy
from datetime import datetime, timedelta, timezone
from pathlib import Path
from statistics import median
import sys
from time import perf_counter_ns
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_high1_restore_test import current_row
from tests.photons_nor12r_test import buckets, sample
from tests.photons_nor13b_test import fixed
from zpnet.processes.photons import core


def observation(seq):
    row = current_row(seq, 0 if seq == 601 else 854, race_cycles=3085 + seq % 5)
    stamp = (datetime(2026, 12, 17, tzinfo=timezone.utc) + timedelta(seconds=seq)).isoformat()
    row["published_at_utc"] = stamp
    row["context_timing"].update(context_at_utc=stamp, fragment_received_at_utc=stamp)
    row["photons"]["recovery"] = dict(generation=7)
    stats = row["photons"]["stats"]
    stats["lap_buckets"] = {}
    if seq >= 87009:
        stats.update(reset_count=8, update_count=seq - 87008)
    if seq == 602:
        del row["campaign"]
    elif seq >= 603:
        row["campaign"].update(campaign="Night", campaign_id=13, public_count=seq - 602)
    value = 30 + (seq % 31) / 37
    if seq != 600:
        row["rtd"] = dict(temperature_c=value, raw_temperature_c=value, status="OK",
                          sample_sequence=seq, sampled_at_ms32=seq * 1000, age_ms=75)
    row["environment"] = {name: dict(temperature_c=value, raw_temperature_c=value,
                                    pressure_hpa=1011.5, status="OK", sampled_at_utc=stamp,
                                    age_ms=75) for name in ("pi", "pd", "out")}
    return row


def ingest(state, seq):
    row = observation(seq)
    row["measurement"] = state.normalizer.measure(row)
    state.populations(row, None)
    return row


def owners(state):
    return state.normalizer, state.stability, state.temperature, state.lap_scatter


def benchmark(state):
    # Same warm history and collector policy. Keep timing out of the pass criteria.
    def original():
        return copy.deepcopy(tuple(vars(component) for component in owners(state)))

    elapsed = {"original": [], "new": []}
    for i in range(21):
        order = (("original", original), ("new", state.memory))
        for name, save in (order if i % 2 else reversed(order)):
            start = perf_counter_ns()
            image = save()
            elapsed[name].append((perf_counter_ns() - start) / 1e6)
            del image
    print(f"Analysis savepoint, {len(state.temperature.second_tail)} seconds, "
          f"{len(state.temperature.minutes)} sealed minutes, 21 trials, median ms: "
          f"original={median(elapsed['original']):.3f} new={median(elapsed['new']):.3f}",
          flush=True)


class Rollback(unittest.TestCase):
    def same(self, actual, expected):
        self.assertEqual(actual.normalizer.checkpoint(), expected.normalizer.checkpoint())
        self.assertEqual(actual.stability.checkpoint(), expected.stability.checkpoint())
        self.assertEqual(vars(actual.temperature), vars(expected.temperature))
        # _Window dataclass equality only compares its declared duration.
        self.assertEqual(vars(actual.temperature.short), vars(expected.temperature.short))
        for name in ("minutes", "second_tail"):
            self.assertEqual(getattr(actual.temperature, name).maxlen,
                             getattr(expected.temperature, name).maxlen)
        self.assertEqual(vars(actual.lap_scatter), vars(expected.lap_scatter))
        if expected.lap_scatter.identity:
            self.assertEqual(actual.lap_scatter.checkpoint(), expected.lap_scatter.checkpoint())

    def test_reject_retry_and_continue(self):
        state = core.AnalysisState()
        aliases = owners(state)
        with patch.multiple(core, _analysis=state, _ppb_checkpoint_runtime=None,
                            _active_campaign=None, _closing_campaigns=[],
                            _cadence_mark=lambda *args: None):
            for seq in (*range(1, 660), 725, 726, 87007, 87008, 87009, 87010):
                if seq not in (1, 60, 600, 601, 602, 603, 725, 87007, 87009):
                    ingest(state, seq)
                    continue
                # Uninterrupted control. Fail the live path after all four
                # calculators advance, including on minute seals and expiry.
                control = copy.deepcopy(state)
                saved = core._state_transaction_savepoint(None)
                with patch.object(core.LapScatter, "corrected_buckets", side_effect=RuntimeError("cut")):
                    with self.assertRaisesRegex(RuntimeError, "cut"):
                        ingest(state, seq)
                core._state_transaction_rollback(saved)
                self.assertEqual(owners(state), aliases)
                self.same(state, control)
                self.assertEqual(ingest(state, seq), ingest(control, seq))
                self.same(state, control)
                if seq == 601:
                    # Check the optimization without a CPU-speed threshold.
                    _, _, temp, scatter = state.memory()
                    rings = ((temp["short"].entries, state.temperature.short.entries),
                             (temp["second_tail"], state.temperature.second_tail),
                             (temp["minutes"], state.temperature.minutes))
                    for saved_ring, live in rings:
                        self.assertIsNot(saved_ring, live)
                        self.assertIs(saved_ring[0], live[0])
                    for key in ("seconds", "minutes"):
                        live = getattr(state.lap_scatter, key)
                        self.assertIsNot(scatter[key], live)
                        self.assertIs(scatter[key][601], live[601])
                    benchmark(state)

    def test_interrupted_seal_after_restart(self):
        with patch.object(core, "_cadence_mark", lambda *args: None):
            control = core.AnalysisState()
            for seq in range(1, 120):
                row = ingest(control, seq)
            state = core.AnalysisState()
            state.restore(row, dict(temperature_rolling=control.temperature.rolling_checkpoint(),
                                    lap_scatter=control.lap_scatter.checkpoint(),
                                    normalization_state=control.normalizer.checkpoint()))
            saved = state.memory()
            with patch.object(core, "_minute_digest", side_effect=RuntimeError("seal")):
                with self.assertRaisesRegex(RuntimeError, "seal"):
                    ingest(state, 120)
            state.rollback(saved)
            self.same(state, control)
            for seq in (120, 121):
                self.assertEqual(ingest(state, seq), ingest(control, seq))
                self.same(state, control)

    def test_provisional_replacement(self):
        # Compare the two-pass historical paths with one final decision
        # applied once, across a minute seal and the following observation.
        with patch.object(core, "_cadence_mark", lambda *args: None):
            for build in (sample, fixed):
                state, counts = core.AnalysisState(), {}
                for seq in range(1, 62):
                    row = build(seq)
                    counts[seq] = 800
                    buckets(row, counts)
                    if build is sample:
                        row["campaign"] = dict(campaign="Prior", campaign_id=41, public_count=seq,
                                               final=True, lap_bookend_window="60_min", end_lap_ns=5150.,
                                               stats=dict(lap_count=800*seq, mean_lap_ns=5150.))
                    if seq < 60:
                        state.populations(row, None)
                        continue
                    control, expected = copy.deepcopy(state), copy.deepcopy(row)
                    control.populations(expected, None)
                    if "campaign" in expected:
                        core._finish_nor12r_campaign(expected)
                    saved = state.memory()
                    decision = row.pop("nor12")
                    state.populations(row, None)
                    row["nor12"] = decision
                    thermal, scatter = state.finish_nor12r(row, saved, None)
                    self.assertEqual(row, expected)
                    self.same(state, control)
                    self.assertEqual(thermal, control.temperature.rolling_checkpoint())
                    self.assertEqual(scatter, control.lap_scatter.checkpoint())


if __name__ == "__main__":
    unittest.main(verbosity=2)
