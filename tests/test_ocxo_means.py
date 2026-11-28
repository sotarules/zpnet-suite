from concurrent.futures import Future
import unittest

from zpnet.shared.ocxo_means import OcxoMeans, OcxoSource, RecoveredOcxoMeans, WINDOWS
from zpnet.shared.display_format import ocxo_window_text


def endpoint(sequence, o1_error=0, o2_error=0, epoch=17):
    # Beyond binary64's exact integer range, as restored clockfaces can be.
    gnss = 10**16 + sequence * 10**9
    return {"stats": {"reset_count": epoch}, "clockfaces": {
        "pps_sequence": sequence, "gnss_ns": gnss,
        "ocxo1_ns": gnss + o1_error, "ocxo2_ns": gnss + o2_error,
    }}


class TestOcxoMeans(unittest.TestCase):
    def test_full_span_with_missing_interior_rows(self):
        means = OcxoMeans()
        self.assertEqual(means.observe(endpoint(14571)), {})
        means.observe(endpoint(15111, 190, -4))
        windows = means.observe(endpoint(15171, 199, -7))
        self.assertEqual(windows["60_sec"]["ocxo1"], 60_000_000_009 / 60)
        self.assertEqual(windows["60_sec"]["ocxo2"], 59_999_999_997 / 60)
        self.assertEqual(windows["10_min"]["ocxo1"], 600_000_000_199 / 600)
        self.assertEqual(windows["10_min"]["ocxo2"], 599_999_999_993 / 600)

    def test_hour_and_day_use_exact_endpoints_after_ring_wrap(self):
        means = OcxoMeans()
        for pps in range(1, 86403):
            windows = means.observe(endpoint(pps, pps * 2, -pps))
            if pps in (3600, 86400):
                self.assertNotIn("60_min" if pps == 3600 else "24_hour", windows)
        for key in ("60_sec", "10_min", "60_min", "24_hour"):
            self.assertEqual(windows[key], {"ocxo1": 1_000_000_002, "ocxo2": 999_999_999})
        self.assertEqual(means.observe(endpoint(86403, epoch=18)), {})

    def test_epoch_restart_and_missing_anchor(self):
        means = OcxoMeans()
        means.observe(endpoint(1))
        self.assertEqual(means.observe(endpoint(62)), {})
        self.assertEqual(means.observe(endpoint(601, epoch=18)), {})
        self.assertEqual(means.observe(endpoint(1, epoch=18)), {})


class TestRecovery(unittest.TestCase):
    def setUp(self):
        self.requests = []
        self.reader = RecoveredOcxoMeans(self.submit)
        self.seq = 90000
        self.rows = {}
        for _, n in WINDOWS:
            for i in range(3):
                s = self.seq + i - n
                faces = endpoint(s, s, -s)["clockfaces"]
                self.rows[s] = tuple(faces[k] for k in ("gnss_ns", "ocxo1_ns", "ocxo2_ns"))
        self.source = OcxoSource(102000, 17, self.seq, True, 0, {}, self.rows)

    def submit(self, source, seq):
        future = Future()
        self.requests.append(future)
        return future

    def publish(self, seq, source, **kw):
        state = {"clocks": endpoint(seq, seq, -seq, **kw), "published_at_utc": str(seq)}
        self.reader.publish(state, source)
        return state["clocks"]

    def test_first_live_row_after_pi_restart(self):
        result = self.publish(self.seq + 1, self.source)
        self.assertEqual(len(result["ocxo_mean_ns"]), 4)
        for mean in result["ocxo_mean_ns"].values():
            self.assertEqual(mean, {"ocxo1": 1000000001, "ocxo2": 999999999})
        self.assertEqual(result["ocxo_last_measured"], {})

    def test_missing_or_wrong_gnss_endpoint_does_not_enter_live_mean(self):
        missing = self.seq + 1 - 600
        self.rows[missing] = (0, 0, 0)
        del self.rows[self.seq + 1 - 60]
        result = self.publish(self.seq + 1, self.source)
        self.assertEqual(set(result["ocxo_mean_ns"]), {"60_min", "24_hour"})

    def test_physical_loss_and_second_restart_keep_last_separate(self):
        live = self.publish(self.seq + 1, self.source)["ocxo_mean_ns"]
        last = {k: dict(v, at="before failure") for k, v in live.items()}
        cold = OcxoSource(102001, 17, self.seq + 1, False, 0, last, self.rows)
        new = self.publish(1, cold)
        self.assertEqual(new["ocxo_mean_ns"], {})
        self.assertEqual(new["ocxo_last_measured"], last)
        self.assertEqual(new["ocxo_history_after_id"], cold.detail_id)
        self.assertTrue(self.requests[0].cancelled())
        self.assertTrue(ocxo_window_text(None, last["24_hour"], "ocxo1").endswith(" LAST"))
        new = self.publish(61, cold)
        self.assertEqual(set(new["ocxo_mean_ns"]), {"60_sec"})
        self.assertNotIn("60_sec", new["ocxo_last_measured"])
        self.reader = RecoveredOcxoMeans(self.submit)
        resumed = OcxoSource(102062, 17, 61, True, cold.detail_id,
                             dict(last), {})
        new = self.publish(62, resumed)
        self.assertEqual(new["ocxo_last_measured"]["24_hour"], last["24_hour"])
        self.assertEqual(new["ocxo_history_after_id"], cold.detail_id)

    def test_epoch_change_disables_archive(self):
        self.publish(self.seq + 1, self.source)
        new = self.publish(self.seq + 2, self.source, epoch=18)
        self.assertEqual(new["ocxo_mean_ns"], {})
        self.assertEqual(len(new["ocxo_last_measured"]), 4)


if __name__ == "__main__":
    unittest.main()
