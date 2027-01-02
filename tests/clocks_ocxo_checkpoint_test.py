"""Offline CLOCKS interval recovery tests. No hardware or database required."""
import logging
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.shared import ocxo_checkpoint as cp
from zpnet.shared.ocxo_means import IntervalHistory


class Checkpoints(unittest.TestCase):
    def setUp(self):
        self.rows = {}
        self.add(1, 2000)
        self.cache = {cp.CUT: {"through": 4000}}
        self.reads = []
        self.db = Mock()
        self.db.execute.side_effect = self.select_anchor
        storage = patch.multiple(cp, _read=lambda db, key: self.cache.get(key),
                                 _write=lambda db, key, image: self.cache.update({key: image}))
        storage.start()
        self.addCleanup(storage.stop)

    def add(self, first, last):
        for i in range(first, last + 1):
            # Sparse IDs, duplicate PPS, sequence gaps, a segment reset,
            # archive time independent of the assigned sample second.
            seq = (i if i < 1500 else i - 1500) + i // 101
            self.rows[i*2] = (i*2, i - i % 5, seq if i % 37 else seq-1,
                              None if i % 7 == 0 else 10**9+i,
                              None if i % 9 == 0 else 10**9-i, int(i >= 1500), i)

    def select_anchor(self, sql, args):
        row = self.rows.get(args[0])
        result = Mock()
        result.fetchone.return_value = (row[2], row[-1]) if row else None
        return result

    def check(self, *, since=0, cutoff=0, ceiling=None, bounds=(), materialize=True):
        expected = [r for k, r in self.rows.items() if r[-1] >= since and k > cutoff
                    and (ceiling is None or k <= ceiling)
                    and not any(a < k < b for a, b in zip(bounds[::2], bounds[1::2]))]

        def archive(after):
            self.reads.append(after)
            return [r for r in expected if r[0] > after]

        rows = cp.refresh(self.db, archive, since, cutoff, bounds, ceiling, materialize=materialize)
        if not materialize:
            self.assertIsNone(rows)
            return
        self.assertEqual(rows, expected)
        slow = IntervalHistory()
        for r in expected:
            slow.observe(*r[1:6])
        warm = IntervalHistory.from_archive(rows)
        self.assertEqual((warm.second, warm.sequence, warm.segment), (slow.second, slow.sequence, slow.segment))
        for h in (slow, warm):
            h.observe(3000, 1, 999999997, None, 9876)
        self.assertEqual((warm.second, warm.sequence, warm.segment), (slow.second, slow.sequence, slow.segment))
        self.assertEqual(warm.results(), slow.results())
        for key, window in slow.windows.items():
            self.assertEqual(warm.windows[key].rows, window.rows)

    def test_tail_and_rollover(self):
        self.check()
        base = self.cache[cp.BASE]
        self.add(2001, 2004)
        self.check(materialize=False)
        self.assertEqual(self.reads, [0, 3999])
        self.assertIs(self.cache[cp.BASE], base)
        self.check()
        self.add(2005, 2904)
        self.check(materialize=False)
        self.assertIsNot(self.cache[cp.BASE], base)
        self.check()

    def test_earlier_ceiling_and_authority(self):
        self.check()
        head = self.cache[cp.HEAD]
        self.check(ceiling=1000)
        self.assertIs(self.cache[cp.HEAD], head)
        self.check(cutoff=100, bounds=(300, 600))
        self.assertEqual(self.reads[-1], 3999)
        self.check()
        self.assertEqual(self.reads[-1], 0)

    def test_rewind_replaces_base_and_both_missing_lanes(self):
        self.check()
        for key in (300, 3980, 4000):
            r = self.rows[key]
            self.rows[key] = (*r[:3], None, None, *r[5:])
        self.cache[cp.CUT]["rewind"] = 300
        self.check()
        self.assertEqual(self.reads[-1], 299)
        self.assertNotIn("rewind", self.cache[cp.CUT])
        self.check()

    def test_corruption_and_missing_anchor(self):
        self.check()
        for key in (cp.HEAD, cp.BASE):
            self.cache[key]["digest"] = "broken"
            with self.assertLogs(level=logging.WARNING):
                self.check()
            self.assertEqual(self.reads[-1], 0)
        self.rows.pop(4000)
        self.check()
        self.assertEqual(self.reads[-1], 0)

    def test_host_time_and_missing_samples(self):
        self.check(since=100)
        self.check(since=501)
        self.assertEqual(self.reads[-1], 3999)
        self.check(since=500)
        self.assertEqual(self.reads[-1], 0)
        self.check(since=3000)


if __name__ == "__main__":
    unittest.main()
