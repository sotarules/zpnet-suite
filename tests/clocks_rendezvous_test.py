"""Offline regression for live CLOCKS checkpoint pickup; no transport or DB."""
import threading
import time
import unittest
from unittest.mock import patch

from zpnet.processes.clocks import core


def endpoint(n):
    return dict(core._ppb_zero_endpoint(), rolling_sequence=n, interval_count=n,
                reference_ns=n * 1_000_000_000)


def runtime(n):
    r = core._ppb_checkpoint_new_runtime(reason="TEST")
    r.update(reset_count=0, last_update_count=n, rolling_sequence=n,
             current_sequence=n, current=endpoint(n), origin_valid=True,
             expected_second_count=n, expected_minute_count=1, last_minute_key=1)
    r["second_history"].append(endpoint(n))
    return r


def meta(n):
    return dict(reset_count=0, update_count=n, current_sequence=n,
                current=endpoint(n), origin=endpoint(0), origin_valid=True,
                second_count=n, minute_count=1, last_minute_key=1,
                second_oldest_sequence=1, second_newest_sequence=n,
                minute_oldest_sequence=1, minute_newest_sequence=1,
                chunk_max_endpoints=16)


class Rendezvous(unittest.TestCase):
    def setUp(self):
        for name, value in [
            ("_ppb_checkpoint_runtime", runtime(4)),
            ("_diag", {}),
            ("HOLISTIC_RESTORE_TIMEOUT_S", 2.0),
            ("_fetch_teensy_ppb_export_page",
             lambda **kw: [endpoint(i) for i in range(10 if kw["history"] == "SECOND" else 1, 0, -1)]),
        ]:
            p = patch.object(core, name, value)
            p.start()
            self.addCleanup(p.stop)

    def test_fixed_lag(self):
        # The worker can only acquire this lock if the exporter releases it.
        cond = core._ppb_checkpoint_changed
        waiting = threading.Event()
        original = cond.wait

        def signal(**kwargs):
            waiting.set()
            return original(**kwargs)

        def advance():
            if waiting.wait(2):
                for n in range(5, 9):
                    with cond:
                        core._ppb_checkpoint_runtime = runtime(n)
                        cond.notify_all()

        worker = threading.Thread(target=advance)
        with patch.object(cond, "wait", signal), patch.object(
            core, "_fetch_teensy_ppb_export_meta", side_effect=[meta(8), meta(8)]
        ) as fetch:
            worker.start()
            try:
                result = core._refresh_ppb_checkpoint_from_proved_alpha()
            finally:
                worker.join(3)
        self.assertFalse(worker.is_alive())
        self.assertEqual(fetch.call_count, 2)
        self.assertTrue(core._ppb_checkpoint_snapshot_locked(core._ppb_checkpoint_runtime)["recoverable"])
        self.assertEqual(result["update_count"], 8)
        self.assertEqual(len(core._ppb_checkpoint_runtime["second_history"]), 8)

    def test_passed_target_refetches(self):
        with patch.object(core, "_fetch_teensy_ppb_export_meta",
                          side_effect=[meta(3), meta(3), meta(4), meta(4)]):
            result = core._refresh_ppb_checkpoint_from_proved_alpha()
        self.assertEqual((result["attempts"], result["update_count"]), (2, 4))

    def test_moving_meta(self):
        with patch.object(core, "_fetch_teensy_ppb_export_meta",
                          side_effect=[meta(3), meta(4), meta(4), meta(4)]):
            result = core._refresh_ppb_checkpoint_from_proved_alpha()
        self.assertEqual(result["attempts"], 2)

    def test_excluded_update(self):
        # No new endpoint for update 5; the latest admitted endpoint is 4.
        core._ppb_checkpoint_runtime.update(last_update_count=5, rolling_sequence=5)
        with patch.object(core, "_fetch_teensy_ppb_export_meta",
                          return_value=dict(meta(4), update_count=5)):
            result = core._refresh_ppb_checkpoint_from_proved_alpha()
        self.assertEqual((result["update_count"], result["current_sequence"]), (5, 4))

    def test_timeout_and_epoch(self):
        with core._ppb_checkpoint_changed:
            with self.assertRaisesRegex(RuntimeError, "timed out"):
                core._wait_for_ppb_export_locked(meta(8), time.monotonic() - 1)
            with self.assertRaisesRegex(RuntimeError, "epoch changed"):
                core._wait_for_ppb_export_locked(dict(meta(8), reset_count=1), time.monotonic())
        self.assertEqual(core._ppb_checkpoint_runtime["last_update_count"], 4)

    def test_conflicting_endpoint(self):
        core._ppb_checkpoint_runtime["current"] = dict(endpoint(4), ocxo1_error_ns=1)
        with patch.object(core, "_fetch_teensy_ppb_export_meta", return_value=meta(4)):
            with self.assertRaisesRegex(RuntimeError, "current endpoint"):
                core._refresh_ppb_checkpoint_from_proved_alpha()


if __name__ == "__main__":
    unittest.main(verbosity=2)
