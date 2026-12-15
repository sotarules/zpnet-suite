import io
import unittest
from contextlib import redirect_stdout
from tests import photons_nor_h_qt as qt


def sample(i):
    p = 30+i/100
    r = 29+(i%5)/50
    return qt.Sample(i, 5150, 5145, 5143+.7*p-.2*r, p, r, 359, 224, 3)


class ThermalReplay(unittest.TestCase):
    def test_two_probes(self):
        ms = list(map(sample, range(40)))
        a,b = qt.fit(ms[:20], 0, "BOTH")
        self.assertAlmostEqual(a, 700)
        self.assertAlmostEqual(b, -200)
        with redirect_stdout(io.StringIO()):
            v = qt.score(ms[:20], ms, 20, [0,2])
        self.assertLess(max(map(abs, v["Q-BOTH@0"])), 1e-6)
        self.assertEqual(len(v["RAW"]), 38)

    def test_lag_and_frozen_fit(self):
        ms = list(map(sample, range(40)))
        data = [m._replace(q=5000+.4*ms[max(0,i-2)].rtd) for i,m in enumerate(ms)]
        self.assertAlmostEqual(qt.fit(data[:20],2,"RTD")[1],400)
        data[-1] = data[-1]._replace(q=data[-1].q+.123)
        with redirect_stdout(io.StringIO()):
            v = qt.score(data[:20],data,20,[0,2])
        self.assertAlmostEqual(v["Q-RTD@2"][-1],123,places=5)

    def test_stale_minutes_split_and_constant_probe(self):
        run = [sample(i)._replace(rtd=None if 60 <= i < 73 else 29.) for i in range(240)]
        with redirect_stdout(io.StringIO()):
            ms = qt.blocks([run])
        self.assertEqual([m.seq for m in ms], [120,180])
        self.assertIsNone(qt.fit(ms,0,"BOTH"))
        self.assertIsNone(qt.fit(ms,0,"RTD"))
        self.assertIsNotNone(qt.fit(ms,0,"PD"))

    def test_witness_cannot_change_temperature_fit(self):
        ms = [sample(i) for i in range(40)]
        ms = [m._replace(raw=5150+2*m.pd+2*m.rtd) for m in ms]
        shifted = [m._replace(high=i, low=i-2, linear=i*i, q=2*i) for i,m in enumerate(ms)]
        with redirect_stdout(io.StringIO()):
            a,b = [qt.score(data[:20], data, 20, [0]) for data in (ms, shifted)]
        for k in ("T-PD@0","T-RTD@0","T-AVG@0","T-BOTH@0"):
            self.assertEqual(a[k], b[k])
        for k in ("T-AVG@0","T-BOTH@0"):
            self.assertLess(max(map(abs,a[k])),1e-6)
