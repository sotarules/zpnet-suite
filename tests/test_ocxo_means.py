from datetime import datetime, timezone
import unittest

from zpnet.shared.display_format import ocxo_window_text
from zpnet.shared.ocxo_means import IntervalHistory, OcxoSource, RecoveredOcxoMeans, WINDOWS

NS = 1_000_000_000


def publish(reader, seq, one=None, two=None, *, source=None, utc=None, startup=False):
    at = datetime.fromtimestamp(utc if utc is not None else seq, timezone.utc).isoformat()
    clocks = {"clockfaces": {"ocxo1_ns": seq * 60, "ocxo2_ns": seq * 70}}
    if one is not None:
        clocks["ocxo1_interval_ns"] = one
    if two is not None:
        clocks["ocxo2_interval_ns"] = two
    state = {"clocks": clocks, "sequence": seq, "published_at_utc": at}
    reader.publish(state, source, startup=startup)
    return clocks


class TestOcxoIntervals(unittest.TestCase):
    def test_integer_samples_and_independent_coverage(self):
        reader = RecoveredOcxoMeans()
        publish(reader, 1, NS-1, NS+3)
        c = publish(reader, 2, NS, None)
        for key, _ in WINDOWS:
            self.assertEqual(c["ocxo_mean_ns"][key], {"ocxo1": NS-0.5, "ocxo2": NS+3})
            self.assertEqual(c["ocxo_measured_seconds"][key], {"ocxo1": 2, "ocxo2": 1})

    def test_legacy_faces_and_missing_seconds_never_supply_samples(self):
        r = RecoveredOcxoMeans()
        self.assertEqual(publish(r, 1)["ocxo_mean_ns"], {})
        publish(r, 10, NS+8, NS)
        c = publish(r, 110, NS, NS)
        self.assertEqual(c["ocxo_measured_seconds"]["60_sec"]["ocxo1"], 1)
        self.assertEqual(c["ocxo_measured_seconds"]["10_min"]["ocxo1"], 2)
        self.assertEqual(c["ocxo_mean_ns"]["10_min"]["ocxo1"], NS+4)

    def test_archive_and_live_roll_exactly_one_second_each_window(self):
        h = IntervalHistory()
        # Physical sequence places rows on the PPS timeline despite host jitter.
        for n in range(86403):
            h.observe(n + n%2, n, NS+n, NS-n, 5)
        source = OcxoSource(True, {}, 5, h)
        c = publish(RecoveredOcxoMeans(), 86403, NS+86403, NS-86403, source=source)
        for key, length in WINDOWS:
            self.assertEqual(c["ocxo_measured_seconds"][key], {"ocxo1":length, "ocxo2":length})
            self.assertEqual(c["ocxo_mean_ns"][key]["ocxo1"], NS+86403-(length-1)/2)
            self.assertEqual(len(h.windows[key].rows), length)

    def test_surviving_producer_uses_durable_tail_and_deduplicates_pending(self):
        h = IntervalHistory()
        for seq in range(7001):
            h.observe(seq, seq, NS+seq, None, 17)
        source = OcxoSource(True, {}, 17)
        r = RecoveredOcxoMeans()
        publish(r, 7000, NS+7000, startup=True)
        waiting = publish(r, 7001, NS+7001, source=source)
        self.assertEqual(waiting["ocxo_mean_ns"], {})
        source.history = h
        c = publish(r, 7002, NS+7002, source=source)
        self.assertEqual(c["ocxo_measured_seconds"]["24_hour"]["ocxo1"], 7003)
        self.assertEqual(c["ocxo_mean_ns"]["60_min"]["ocxo1"], NS+7002-3599/2)
        twice = publish(r, 7002, NS+7002, source=source)
        self.assertEqual(twice["ocxo_measured_seconds"], c["ocxo_measured_seconds"])

    def test_reflash_and_second_restart_use_firmware_sample_on_first_available_row(self):
        h = IntervalHistory()
        h.observe(100, 100, NS+4, NS+3, 1)
        h.observe(101, 101, NS+5, NS+3, 1)
        source = OcxoSource(False, {}, 802, h)
        r = RecoveredOcxoMeans()
        publish(r, 1, NS+999, startup=True)
        c = publish(r, 1, None, NS-3, utc=301, source=source)
        self.assertEqual(c["ocxo_measured_seconds"]["60_sec"], {"ocxo1":0,"ocxo2":1})
        self.assertEqual(c["ocxo_mean_ns"]["10_min"], {"ocxo1":NS+4.5,"ocxo2":NS+1})
        warm = OcxoSource(True, {}, 802, h)
        c = publish(RecoveredOcxoMeans(), 2, NS, NS, utc=302, source=warm)
        self.assertEqual(c["ocxo_measured_seconds"]["24_hour"], {"ocxo1":3,"ocxo2":4})

    def test_archive_ages_lanes_out_and_displays_last_independently(self):
        r = RecoveredOcxoMeans()
        publish(r, 1, NS, NS+1)
        c = publish(r, 62, NS-2)
        live, last = c["ocxo_mean_ns"]["60_sec"], c["ocxo_last_measured"]["60_sec"]
        self.assertEqual(ocxo_window_text(live,last,"ocxo2"),"1,000,000,001.000 (+1.000) LAST")
        self.assertEqual(ocxo_window_text(live,last,"ocxo1"),"999,999,998.000 (-2.000)")
        self.assertEqual(publish(r, 90000)["ocxo_mean_ns"], {})

    def test_archive_reuses_sequence_after_cold_boot_and_ignores_warm_duplicate(self):
        h = IntervalHistory()
        for p in [(300,5,NS,None,1), (301,6,NS,None,None),
                  (302,6,NS,None,1), (430,6,NS+3,None,8)]:
            h.observe(*p)
        self.assertEqual(h.second, 430)
        self.assertEqual(h.results()[0]["10_min"]["ocxo1"], NS+1)
        self.assertEqual(h.results()[1]["10_min"]["ocxo1"], 3)

    def test_published_rows_are_frozen_while_persistence_lags(self):
        reader = RecoveredOcxoMeans()
        publish(reader, 1, NS, NS+1)
        early = publish(reader, 62, NS-2)
        publish(reader, 63, NS+100)
        self.assertEqual(early["ocxo_last_measured"]["60_sec"]["ocxo1"], NS-2)
        self.assertEqual(early["ocxo_mean_ns"]["60_sec"], {"ocxo1": NS-2})

    def test_survivor_with_unknown_segment_adopts_saved_clock(self):
        history = IntervalHistory()
        history.observe(100, 7, NS+4, NS, 27)
        source = OcxoSource(True, {}, None, history)
        row = publish(RecoveredOcxoMeans(), 7, NS+4, NS, utc=101, source=source)
        self.assertEqual(row["ocxo_segment"], 27)
        self.assertEqual(row["ocxo_measured_seconds"]["24_hour"]["ocxo1"], 1)

    def test_malformed_sample_is_never_rounded_or_treated_as_measured(self):
        for value in [0,-1,True,NS+0.5,"1000000000"]:
            with self.assertRaises(ValueError):
                publish(RecoveredOcxoMeans(), 1, value)


if __name__ == "__main__":
    unittest.main()
