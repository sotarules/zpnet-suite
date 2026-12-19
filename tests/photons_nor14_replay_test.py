"""zt photons_nor14_replay_test — stationary HIGH1 replay, without a database."""
from contextlib import redirect_stdout
from io import StringIO
from itertools import islice
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14 as report
from tests import photons_nor14_calibration_test as fixtures


def rows():
    """Two cycles with HIGH1 falling as temperature rises."""
    for seq, t in enumerate(fixtures.CalibrationTest.ramp() * 2, 1):
        x = fixtures.row(seq, t)
        x.update(id=seq, schema="PHOTONS_V1")
        fixtures.set_high1(x, 380 - (t - 30) * 10)
        yield x


def projected():
    for x in rows():
        x.update(timing=x["context_timing"], pd=x["environment"]["pd"], name="Field")
        yield x


class Replay(unittest.TestCase):
    def test_report(self):
        out = StringIO()
        with redirect_stdout(out), patch.object(report.sd, "scan", return_value=projected()) as scan:
            self.assertEqual(report.main(["zt", "Field", "--high1", "--seq-start", "1",
                                          "--seq-end", "2400", "--fast"]), 0)
        self.assertEqual(scan.call_args.kwargs["projection"], report.projection(1, 2400, high1=True))
        for label in ("PD C", "HIGH1 mV", "WARM", "COOL", "ASC", "DESC", "temperature_ps", "high1_ps"):
            self.assertIn(label, out.getvalue())
        self.assertRegex(out.getvalue(), r"Matched complete minutes [1-9]")

    def test_gap_and_settings(self):
        data = list(islice(projected(), 105))
        del data[51]
        with redirect_stdout(StringIO()):
            self.assertEqual(report.replay_high1(data)["blocks"], 0)
        data[-1]["laser_dac"]["write_count"] += 1
        with self.assertRaisesRegex(ValueError, "settings"):
            report.replay_high1(data)

    def test_independent_coverage(self):
        data = list(projected())
        for x in data:
            if x["sequence"] > 900:
                x["pd"]["stale"] = True
        with redirect_stdout(StringIO()):
            info = report.replay_high1(data)
        self.assertEqual(info["received_seconds"]["SENSOR"], 1500)
        self.assertGreater(info["received_seconds"]["high1"]["APPLIED"], 0)
        self.assertEqual(info["comparison"]["n"], 0)
        self.assertEqual(info["comparison_seconds"]["n"], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
