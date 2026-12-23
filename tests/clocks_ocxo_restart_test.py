"""zt clocks_ocxo_restart_test -v — offline CLOCKS history restart regressions."""
from contextlib import nullcontext
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, Mock, patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from zpnet.processes.clocks import core
from zpnet.shared.ocxo_means import IntervalHistory


class OcxoRestartTest(unittest.TestCase):
    def read(self, rows, ceiling=None):
        db, cursor = Mock(), MagicMock()
        db.cursor.return_value = nullcontext(cursor)
        cursor.__iter__.return_value = iter(rows)
        with patch.object(core, "open_db", return_value=nullcontext(db)), \
             patch.object(core, "_alpha_lineage_cutoff_detail_id", return_value=99), \
             patch.object(core, "_read_clocks_restore_superseded_ranges", return_value=[(101, 104)]), \
             patch.object(core.time, "time", return_value=200000):
            history = core._read_ocxo_history(ceiling)
        db.cursor.assert_called_once_with(name="ocxo_samples")
        sql, args = cursor.execute.call_args.args
        self.assertNotIn("ORDER BY", sql.upper())
        self.assertEqual(cursor.itersize, 256)
        self.assertEqual(args, (113599, 99) + (() if ceiling is None else (ceiling,)) + (101, 104))
        return history

    def test_replays_detail_order_across_fetches_and_sequence_reset(self):
        rows = []
        for n in range(603):
            # Three segments, a backwards host timestamp, and independent gaps.
            rows.append((104 + n, 120000 + n - (5 if n == 300 else 0),
                         n % 300, 999999990 + n if n % 7 else None,
                         1000000000 - n if n % 9 else None, 1 + n // 300))
        expected = IntervalHistory()
        for row in rows:
            expected.observe(*row[1:])
        actual = self.read(rows[1::2] + rows[::2], ceiling=706)
        self.assertEqual(actual.results(), expected.results())
        for key, window in expected.windows.items():
            self.assertEqual(actual.windows[key].rows, window.rows)
        self.assertEqual((actual.second, actual.sequence, actual.segment), (120602, 2, 3))

    def test_surviving_producer_keeps_first_row_for_duplicate_pps(self):
        history = self.read([(106, 120001, 800, 5, 6, 7), (105, 120002, 800, 3, 4, 7)])
        self.assertEqual(history.results()[0]["60_sec"], {"ocxo1": 3, "ocxo2": 4})
        self.assertEqual(history.second, 120002)

    def test_no_samples_does_not_invent_measurements(self):
        self.assertEqual(self.read([]).results(), IntervalHistory().results())


if __name__ == "__main__":
    unittest.main()
