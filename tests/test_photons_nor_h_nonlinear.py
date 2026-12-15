"""Run from repository root: python3 -m unittest tests.test_photons_nor_h_nonlinear"""
import unittest
import math
import io
from contextlib import redirect_stdout
from unittest.mock import patch
from tests import photons_nor_h_nonlinear as n
from tests.test_photons_nor_h_timescale import row, NOR_H_MODELS


def samples(count):
    history = []
    for i in range(count):
        rec = row(i, NOR_H_MODELS[10])
        p = rec["p"]
        w = p["norm"]
        adc = p["pd_out"]
        code = round(427 + 20*math.cos(i/245))
        high = code*3300/4095
        adc.update(high_sum_counts=8*code, high_sum_squares_counts=8*code**2, high1_mv=high)
        history = [high]+history[:9]
        mv = n.mean(history)
        w.update(high_mv=high, high10_seconds=len(history), high10_mv=mv,
                 adjustment_ns=n.t.K*(mv-n.t.REF))
        w.update({f"high1_lag{lag}_mv":v for lag,v in enumerate(history[1:],1)})
        x = (mv-345)/10
        raw = 5144 - 3*x + .7*x**2 - .15*x**3
        p["raw"]["mean"] = w["raw_flight_ns"]["mean"] = raw
        p["race"]["mean"] = w["published_flight_ns"]["mean"] = raw+w["adjustment_ns"]
        p["lo"] = high-135+math.sin(i/128)
        p["pd"]["raw_temperature_c"] = 30+math.sin(i/410)
        p["rtd"] = dict(p["pd"])
        yield rec


class TestReplay(unittest.TestCase):
    def test_cli(self):
        with patch.object(n.t, "campaign_rows", side_effect=lambda *a,**k:samples(2700)):
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(n.main(["bench","--fast"]),0)
                self.assertEqual(n.main(["bench","--validate","other"]),0)
            self.assertEqual(out.getvalue().count("Cubic "),6)
            self.assertIn("LogRC",out.getvalue())

    def test_curve(self):
        runs, counts, _ = n.read(samples(2700),300)
        self.assertEqual(counts["H10_verified"],2691)
        blocks = n.minutes(runs)
        terms = ["H","H2","H3"]
        fit = n.fit(blocks[:22],terms,300)
        for a,b in zip(fit,[-3,.7,-.15]):
            self.assertAlmostEqual(a,b)
        test = blocks[23:]
        stats = n.score(test,[n.lag_pairs(test,i) for i in (1,10,60)],dict(zip(terms,fit)),300)
        self.assertLess(stats[1],1e-6)
        self.assertIsNone(stats[4])

    def test_gaps(self):
        data = list(samples(300))
        data[80]["p"]["lo"] = 301
        data[120]["p"]["lo"] = None
        del data[170]
        runs,counts,_ = n.read(data,300)
        self.assertEqual([r[0].seq for r in runs],[9,90,180])
        self.assertEqual(counts["threshold_fail"],1)
        self.assertEqual(sum(s.low is None for r in runs for s in r),10)
        self.assertEqual(len(n.lag_pairs(n.minutes(runs),1)),1)
        self.assertIsNone(n.solve([[1,2,3],[2,4,6]]))



class TestHybrids(unittest.TestCase):
    fits = {"LogRC":{"RC":12.88}, "QuadDelta":{"H":-3, "H2":.22, "D":1.12}}

    @staticmethod
    def point(h, d=135):
        return n.Second(5144,h,h-d,30,30,0,1)

    def test_all_joins_and_unchanged_high_side(self):
        models = n.hybrids(self.fits,300,135)
        self.assertEqual(len(models),15)
        for model in models.values():
            j = model.join
            for d in (132,135,147):
                for edge in (j-5,j,j+5):
                    left = model.predict(self.point(edge-1e-7,d))
                    right = model.predict(self.point(edge+1e-7,d))
                    self.assertAlmostEqual(left,right,places=6)
                for h in (j+5,387,420):
                    self.assertEqual(model.predict(self.point(h,d)), -n.t.K*(h-n.t.REF))
                if model.family != "H10QB":
                    self.assertEqual(model.predict(self.point(j,d)), -n.t.K*(j-n.t.REF))
                else:
                    for h in (j-5,j+5):
                        a,b,c = [model.predict(self.point(h+e,d)) for e in (-1e-5,0,1e-5)]
                        self.assertAlmostEqual((b-a)/1e-5,(c-b)/1e-5,places=4)

    def test_low_side_matches_unrestricted_differences(self):
        for model in n.hybrids(self.fits,300,135).values():
            a,b = self.point(331,134),self.point(347,137)
            def original(s):
                f = n.features(s,300)
                return sum(c*f[k] for k,c in model.coeff.items())
            self.assertAlmostEqual(model.predict(a)-model.predict(b),original(a)-original(b))

    def test_band_boundaries_and_bias(self):
        from dataclasses import replace
        blocks = n.minutes([[self.point(h) for h in (349.99,350,354.99,355) for _ in range(60)]])
        self.assertEqual(list(map(n.band_key,blocks)),[345,350,350,355])
        blocks[3] = replace(blocks[3],run=1)
        with redirect_stdout(io.StringIO()) as out:
            n.band_report(blocks,blocks,{"RAW":([1,2,3,200],[1,2,4,8])},True)
        values = [line.split()[1:] for line in out.getvalue().splitlines() if line.startswith("RAW ")]
        self.assertEqual(values,[["1000.0","707.1","0.0"],["-1000.0","500.0","0.0"],["1.0","3.0","8.0"]])

    def test_reuse_training_and_legacy_low(self):
        def data(name,*args,**kw):
            for rec in samples(1030):
                if name=="legacy":
                    rec["p"]["lo"]=None
                yield rec
        with patch.object(n.t,"campaign_rows",side_effect=data) as reader:
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(n.main(["bench","--validate","A","--validate","legacy","--bands","off"]),0)
            self.assertEqual([c.args[0] for c in reader.call_args_list],["bench","A","legacy"])
            self.assertEqual(out.getvalue().count("H10QB@375"),1)
            self.assertIn("Missing LOW1",out.getvalue())


if __name__ == "__main__":
    unittest.main()
