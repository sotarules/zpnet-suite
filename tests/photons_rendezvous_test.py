"""Offline regression for live PHOTONS checkpoint pickup; no transport or DB."""
import threading
import time
import unittest
from unittest.mock import patch

from zpnet.processes.photons import core


def endpoint(n):
    return dict(sequence=n, lap_count=n, total_lap_gnss_ns=n * 5100)


def runtime(n):
    r = core._ppb_checkpoint_new_runtime(reason="TEST")
    r.update(reset_count=0, last_update_count=n, rolling_sequence=n,
             current_sequence=n, current=endpoint(n), origin_valid=True,
             expected_second_count=n + 1, expected_minute_count=2, last_minute_key=1)
    r["second_history"].append(endpoint(n))
    return r


def meta(n):
    return dict(reset_count=0, update_count=n, current_sequence=n,
                current=endpoint(n), origin=endpoint(0), origin_valid=True,
                second_count=n + 1, minute_count=2, last_minute_key=1,
                second_oldest_sequence=0, second_newest_sequence=n,
                minute_oldest_sequence=0, minute_newest_sequence=1,
                chunk_max_endpoints=16)


class Rendezvous(unittest.TestCase):
    def setUp(self):
        for name, value in [
            ("_ppb_checkpoint_runtime", runtime(4)),
            ("PHOTONS_RECOVERY_PROOF_TIMEOUT_S", 2.0),
            ("_fetch_teensy_ppb_export_page",
             lambda **kw: [endpoint(i) for i in range(10 if kw["history"] == "SECOND" else 1, -1, -1)]),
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
                result = core._refresh_ppb_checkpoint_from_live_photons()
            finally:
                worker.join(3)
        self.assertFalse(worker.is_alive())
        self.assertEqual(fetch.call_count, 2)
        self.assertTrue(result["recoverable"])
        self.assertEqual(result["update_count"], 8)
        self.assertEqual(len(core._ppb_checkpoint_runtime["second_history"]), 9)

    def test_passed_target_refetches(self):
        with patch.object(core, "_fetch_teensy_ppb_export_meta",
                          side_effect=[meta(3), meta(3), meta(4), meta(4)]):
            result = core._refresh_ppb_checkpoint_from_live_photons()
        self.assertEqual((result["attempts"], result["update_count"]), (2, 4))

    def test_moving_export_and_durability(self):
        # Discard moving META. A same-epoch saved row behind the target cannot
        # complete startup, even if its rings are complete.
        saved = dict(reset_count=0, status="RECOVERABLE", recoverable=True,
                     second_count=5, expected_second_count=5, minute_count=2,
                     expected_minute_count=2, durable_source_detail_id=123)
        with patch.object(core, "_fetch_teensy_ppb_export_meta",
                          side_effect=[meta(3), meta(4), meta(4), meta(4)]), patch.object(
            core, "_read_photons_recovery_config",
            side_effect=[dict(saved, update_count=3), dict(saved, update_count=4)]
        ) as read:
            result = core._complete_live_checkpoint()
        self.assertEqual(result["attempts"], 2)
        self.assertEqual(read.call_count, 2)
        self.assertEqual(result["durable_update_count"], 4)

    def test_timeout_and_epoch(self):
        with core._ppb_checkpoint_changed:
            with self.assertRaisesRegex(RuntimeError, "timed out"):
                core._wait_for_ppb_export_locked(meta(8), time.monotonic() - 1)
            with self.assertRaisesRegex(RuntimeError, "epoch changed"):
                core._wait_for_ppb_export_locked(dict(meta(8), reset_count=1), time.monotonic())
        self.assertEqual(core._ppb_checkpoint_runtime["last_update_count"], 4)

    def test_disagreements_still_fatal(self):
        for field, value, message in [
            ("current", dict(endpoint(4), lap_count=5), "current endpoint"),
            ("expected_second_count", 3, "ring geometry"),
        ]:
            with self.subTest(field=field), patch.object(
                core, "_fetch_teensy_ppb_export_meta", return_value=meta(4)
            ):
                core._ppb_checkpoint_runtime = dict(runtime(4), **{field: value})
                with self.assertRaisesRegex(RuntimeError, message):
                    core._refresh_ppb_checkpoint_from_live_photons()


if __name__ == "__main__":
    unittest.main(verbosity=2)
