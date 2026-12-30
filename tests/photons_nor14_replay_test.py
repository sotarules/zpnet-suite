"""zt photons_nor14_replay_test — stationary q and HIGH1 replay, without a database."""
from contextlib import redirect_stderr, redirect_stdout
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
from zpnet.shared.photons_voltage import RAW500_ACQUISITION_ID


def rows():
    """Two cycles with the entire waveform moving through a fixed threshold."""
    for seq, t in enumerate(fixtures.CalibrationTest.ramp() * 2, 1):
        x = fixtures.row(seq, t)
        x.update(id=seq, schema="PHOTONS_V1")
        fixtures.set_high1(x, 380 - (t - 30) * 10)
        fixtures.set_low1(x, 230 - (t - 30) * 10)
        yield x


def projected():
    for x in rows():
        yield dict(name="Field", **{k: x[k] for k in ("id", "sequence", "schema", "campaign",
                                                       "nor12r", "laser_dac", "photons")})


class Replay(unittest.TestCase):
    def test_saved_coefficients(self):
        cal = fixtures.cal

        def node(*values):
            weight = cal.moments()
            for value in values:
                cal.add(weight, value)
            return dict(weight=weight, last_wf=values[-1], error_ps=cal.moments(),
                        last_campaign="Field", last_sequence=60)

        model = cal.initial("q", fixtures.row(1), .33)
        model["revision"] = 7
        model["curves"]["ASC"] = {"55": node(.33, .35), "54": node(.31)}
        model["curves"]["DESC"]["55"] = node(.32)
        model["high1"]["curves"]["ASC"]["378"] = node(.32)
        model["high1"]["curves"]["DESC"]["378"] = node(.34, .32, .36)
        out = StringIO()
        with patch("zpnet.shared.db.open_db") as connect, patch.object(report.sd, "scan") as scan, \
                redirect_stdout(out):
            db = connect.return_value.__enter__.return_value
            db.execute.return_value.fetchone.side_effect = [({"profile": "Peninsula1"},), (model,)]
            self.assertEqual(report.main(["zt", "--coefficients"]), 0)
            scan.assert_not_called()
            setup, _, query = db.execute.call_args_list
            self.assertEqual(setup.args, ("SET TRANSACTION READ ONLY",))
            self.assertEqual(query.args[1], ("ClosedQH1FI",))
        self.assertIn("Peninsula1  revision 7", out.getvalue())
        self.assertIn("CLAMPED q ASC below 0.270 through 0.250  wF 0.310000", out.getvalue())
        self.assertIn("CLAMPED HIGH1 mV DESC above 378.0 through 382.0  wF 0.340000", out.getvalue())
        self.assertEqual(out.getvalue().count("ASC-DESC mean"), 2)
        self.assertLessEqual(max(map(len, out.getvalue().splitlines())), 130)
        rows = [s.split() for s in out.getvalue().splitlines() if s.strip()[:1].isdigit()]
        self.assertEqual(rows, [
            "0.270 0.310000 1 0.310000 n/a n/a --- 0 --- --- --- --- ---".split(),
            "0.275 0.340000 2 0.350000 0.014142 0.010000 0.320000 1 0.320000 n/a n/a +0.020000 +0.030000".split(),
            "378.0 0.320000 1 0.320000 n/a n/a 0.340000 3 0.360000 0.020000 0.011547 -0.020000 -0.040000".split()])

    def test_saved_v3_coefficients(self):
        cal = fixtures.cal
        model = cal.initial("q", fixtures.row(1), .33)
        model.update(schema=cal.Q_MEAN_SCHEMA, revision=3)
        model["settings"].update(acquisition_id=RAW500_ACQUISITION_ID, pulse_ns=500)
        del model["settings"]["edge_schema"]
        model["curves"]["DESC"]["55"] = dict(weight=dict(n=2, mean=.34, m2=.0002),
            error_ps=cal.moments(), last_campaign="Field", last_sequence=180)
        with patch("zpnet.shared.db.open_db") as connect, redirect_stdout(StringIO()) as out:
            db = connect.return_value.__enter__.return_value
            db.execute.return_value.fetchone.return_value = (model,)
            self.assertEqual(report.main(["zt", "--coefficients", "ClosedQH1"]), 0)
        cells = next(s.split() for s in out.getvalue().splitlines() if s.strip().startswith("0.275"))
        self.assertEqual(cells, "0.275 --- 0 --- --- --- 0.340000 2 --- 0.014142 0.010000 --- ---".split())
        self.assertIn("No learned nodes yet.", out.getvalue())

    def test_coefficient_options(self):
        args = ["zt", "--coefficients", "ClosedQH1"]
        for extra in (["Field"], ["--q"], ["--seq-start", "0"], ["--compare"], ["--fast"]):
            with self.subTest(extra=extra), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                report.main(args + extra)
        legacy = dict(schema=fixtures.cal.SCHEMA, sensor="pd")
        with patch("zpnet.shared.db.open_db") as connect:
            db = connect.return_value.__enter__.return_value
            for row, message in ((None, "unknown profile"), ((legacy,), "temperature profile")):
                db.execute.return_value.fetchone.return_value = row
                with redirect_stderr(StringIO()) as err:
                    self.assertEqual(report.main(args), 1)
                self.assertIn(message, err.getvalue())

    def test_report(self):
        out = StringIO()
        with redirect_stdout(out), patch.object(report.sd, "scan", return_value=projected()) as scan:
            self.assertEqual(report.main(["zt", "Field", "--q", "--seq-start", "1",
                                          "--seq-end", "2400", "--fast"]), 0)
        self.assertEqual(scan.call_args.kwargs["projection"], report.projection(1, 2400, high1=True))
        for label in ("Precision baseline only", "q = (270 mV - LOW1)", "HIGH1 mV", "Pooled coefficient history", "Pooled wF",
                      "SE = SD/sqrt(visits)", "q_ps", "high1_ps", "0.275"):
            self.assertIn(label, out.getvalue())
        self.assertNotIn("temperature_ps", out.getvalue())
        self.assertRegex(out.getvalue(), r"Matched complete minutes [1-9]")

    def test_missing_first_pass_levels(self):
        # Leave holes on the first ramp. Score the second pass before it fills them.
        with redirect_stdout(StringIO()) as out:
            info = report.replay_q(r for r in projected() if not 240 <= r["sequence"] <= 360)
        counts = info["received_seconds"]
        self.assertRegex(out.getvalue(), r"INTERPOLATED q [1-9]\d*  HIGH1 [1-9]\d*")
        for axis in (counts, counts["high1"]):
            self.assertGreater(info["comparison_seconds"]["n"], axis["APPLIED"])

    def test_replay_uses_firmware_raw_on_q_rows(self):
        def canonical():
            for row in projected():
                pi = row["nor12r"]
                row["photons"]["race"]["flight_ns"]["mean"] = pi["raw_ns"]
                pi.update(model="NOR14-QFI", adjustment_ns=-12., lap_ns=pi["raw_ns"]-12.,
                          source=("APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL", "FIXED")[row["sequence"] % 5])
                yield row

        with redirect_stdout(StringIO()):
            old = report.replay_q(projected())
            new = report.replay_q(canonical())
        for k in ("revision", "scores", "comparison", "comparison_seconds"):
            self.assertEqual(old[k], new[k])

    def test_replay_threshold_belongs_to_the_capture(self):
        data = list(islice(projected(), 60))
        for row in data:
            row["nor12r"]["model"] = "NOR15"
        with redirect_stdout(StringIO()) as out:
            report.replay_q(data)
        self.assertIn("q = (349 mV", out.getvalue())
        for row in data:
            row["nor12r"]["model"] = "NOR14-QFI"
            row["laser_dac"]["threshold_mv"] = 375.25
        with redirect_stdout(StringIO()) as out:
            report.replay_q(data)
        self.assertIn("q = (375.25 mV", out.getvalue())
        data[-1]["laser_dac"]["threshold_mv"] = 375
        with self.assertRaisesRegex(ValueError, "settings changed"):
            report.replay_q(data)

    def test_historical_capture_replay(self):
        data = list(islice(projected(), 120))
        for row in data:
            ph = row["photons"]
            ph["race"].update(pulse_ns=500)
            ph["stats"]["acquisition_id"] = RAW500_ACQUISITION_ID
            ph["nor14"].update(schema="NOR14_GPIO_BRACKET_V1", low_first=0, timeout=0, wide=0)
            row["nor12r"]["model"] = "NOR14-Q"
        with redirect_stdout(StringIO()) as out:
            self.assertEqual(report.replay_q(data)["blocks"], 2)
        self.assertIn("NOR14_GPIO_BRACKET_V1  MOD 500 ns", out.getvalue())
        data[0]["nor12r"]["model"] = "NOR14-QFI"
        with self.assertRaisesRegex(ValueError, "acquisition disagree"):
            report.replay_q(data)

    def test_alias_and_options(self):
        out = StringIO()
        with redirect_stdout(out), patch.object(report.sd, "scan", return_value=projected()):
            self.assertEqual(report.main(["zt", "Field", "--high1", "--fall-weight", ".31"]), 0)
        self.assertIn("seed 0.31", out.getvalue())
        self.assertIn("q_ps", out.getvalue())
        for extra in (["--sensor", "pd"], ["--sensor", "rtd"], ["--compare"],
                      ["--block", "120"], ["--deadband", "0.005"]):
            with self.subTest(extra=extra), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                report.main(["zt", "Field", "--q", *extra])

    def test_gap_and_settings(self):
        data = list(islice(projected(), 105))
        del data[51]
        with redirect_stdout(StringIO()):
            self.assertEqual(report.replay_q(data)["blocks"], 0)
        data[-1]["laser_dac"]["write_count"] += 1
        with self.assertRaisesRegex(ValueError, "settings"):
            report.replay_q(data)

    def test_independent_coverage(self):
        data = list(projected())
        for x in data:
            if x["sequence"] > 900:
                del x["photons"]["pd_out"]["low1_mv"]
            elif x["sequence"] == 900:
                fixtures.set_low1(x, 275)
        # Clamping can supply matches even on the first pass. Once LOW1
        # disappears only HIGH1 can keep predicting.
        with redirect_stdout(StringIO()):
            before = report.replay_q(data[:900])
        with redirect_stdout(StringIO()) as out:
            info = report.replay_q(data)
        self.assertIn("q ADC 1500  q THRESHOLD 1", out.getvalue())
        self.assertRegex(out.getvalue(), r"CLAMPED q [1-9]\d*  HIGH1 [1-9]\d*")
        self.assertEqual(info["received_seconds"]["ADC"], 1500)
        self.assertGreater(info["received_seconds"]["high1"]["APPLIED"], 0)
        for key in ("comparison", "comparison_seconds"):
            self.assertGreater(before[key]["n"], 0)
            self.assertEqual(info[key], before[key])


if __name__ == "__main__":
    unittest.main(verbosity=2)
