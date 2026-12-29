"""Run offline with zt photons_fixed_test -v."""
import csv
from pathlib import Path
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO

if __package__:
    from . import photons_fixed as f
else:
    import photons_fixed as f


def row(i):
    return dict(sequence=i, utc=str(i), step=1, phase="measure", dac_code=32768,
                profile="test", revision=17015, dac_v=1.25, pd_c=30, rtd_c=30,
                high_mv=400, low_mv=280, input=800, pairs=800, delta_ns=-10,
                raw_ns=5170, local_lap_ns=5140, wf=.5, b_ns=1)


class FixedTest(unittest.TestCase):
    def test_invert_and_preserve_test_shift(self):
        p = f.point(row(0), 5141)
        self.assertEqual(p, (3, -10, 400))
        m = f.fit([p]*10)
        self.assertEqual(m[("constant", 0)], .3)
        shifted = f.point(dict(row(0), local_lap_ns=5140.4), 5141)
        for e in f.predict(m, shifted).values():
            self.assertAlmostEqual(e, 400)

    def test_no_crossover_partial_pairs_or_extrapolation(self):
        for change in (dict(delta_ns=.9), dict(pairs=799), dict(high_mv=None),
                       dict(wf=None), dict(local_lap_ns=None)):
            self.assertIsNone(f.point(dict(row(1), **change), 5141))
        m = f.fit([(3, -10, 400)]*10 + [(4, -20, 420)]*9)
        self.assertEqual(set(f.predict(m, (4, -20, 420))), {"constant"})

    def test_lines_preserve_shift_and_limit_support(self):
        for name, axis in (("Dlin", 1), ("Hlin", 2)):
            def sample(d, h):
                x = d if axis == 1 else h-400
                return (-d*(.42+.003*x), d, h)
            rows = [sample(-10+i/10, 400+i) for i in range(20)]
            lines = f.fit_lines(rows+[None])
            y, d, h = sample(-9.25, 409.5)
            self.assertAlmostEqual(f.predict_lines(lines, (y+.4, d, h))[name], 400)
            self.assertEqual(f.predict_lines(lines, sample(-5, 425)), {})
            self.assertEqual(f.fit_lines(rows[:9]), {})
            self.assertEqual(f.fit_lines([rows[0]]*20), {})

    def test_live_snapshot(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(StringIO()) as output:
            path = Path(folder)/"live.csv"
            with path.open("w", newline="") as out:
                w = csv.DictWriter(out, fieldnames=row(0))
                w.writeheader()
                w.writerow(dict(row(0), phase="settle"))
                out.flush()
                self.assertEqual(f.read(path, live=True), ([], []))
                w.writerows(row(i) for i in range(1, 3901))
                out.flush()
                a, b = f.read(path, live=True)
                self.assertEqual((len(a), len(b)), (3300, 0))
                w.writerows(row(i) for i in range(3901, 3961))
                out.write("3961,partial")
            train, test = f.read(path, live=True)
            self.assertEqual(train, a)
            self.assertEqual((test[0]["sequence"], len(test)), (3901, 60))
            f.report(train, test, 5141, minutes=True)
            self.assertIn("Test minute means", output.getvalue())

    def test_no_packing(self):
        self.assertEqual(list(f.blocks([1]*59+[None]+[2]*60+[3]*59, 60)), [2])

    def test_split_and_boundaries(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(StringIO()):
            path = Path(folder)/"thermal.csv"
            def write(rows):
                with path.open("w", newline="") as out:
                    w = csv.DictWriter(out, fieldnames=row(0))
                    w.writeheader()
                    w.writerows(rows)
            rows = [row(i) for i in range(1800)]
            write(rows)
            a, b = f.read(path)
            self.assertEqual((a[-1]["sequence"], b[0]["sequence"]), (599,1200))
            f.report(a,b,5141)
            write(rows[:900] + rows[901:])
            with self.assertRaisesRegex(ValueError, "gap"):
                f.read(path)
            rows[-1].update(step=2,dac_code=45875)
            write(rows)
            with self.assertRaisesRegex(ValueError, "fixed DAC"):
                f.read(path,[1,2])


if __name__ == "__main__":
    unittest.main()
