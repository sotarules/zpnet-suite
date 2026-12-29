"""Offline checks for zt lantern_reversal. No Pi, database or campaign required."""
from contextlib import redirect_stdout
from datetime import datetime, timedelta, timezone
from io import StringIO
from types import SimpleNamespace
import unittest

if __package__:
    from . import lantern_reversal as study
else:
    import lantern_reversal as study


def point(sec, **changes):
    stamp = datetime(2026, 12, 22, 19, 0, tzinfo=study.PACIFIC) + timedelta(seconds=sec)
    fields = dict(id=sec, sequence=90+sec, stamp=stamp, sec=sec, upd=4000+sec, epoch="7",
                  acq="QFI4", model="NOR14-QFI", profile="Peninsula1", rev="3",
                  source="APPLIED", reason="APPLIED", evidence="DIRECT", alt=1168,
                  mph=0, pd_c=33.5, high=370., low=220., threshold=270., q=1/3,
                  rl=5144., fl=5143., wf=.2, b=-.1, n=800, lap=5143.7, raw=5144.01,
                  minute=5143.65, ten=5143.79, hour=5143.8, pairs=2800000,
                  span=3550, hrev="MIXED", bme_pd=33., bme_pi=31., bme_out=17.,
                  rtd_c=32., pd_hpa=1000., out_hpa=999., pd_lag=.01, dac_v=1.75)
    fields.update(changes)
    return SimpleNamespace(**fields)


class Reversal(unittest.TestCase):
    def test_apply_each_weight_before_averaging_and_preserve_raw(self):
        a = point(1, n=1)
        b = point(2, n=3, fl=5146., wf=.5, b=0., lap=5145.)
        v = study.optics([a, b])
        self.assertAlmostEqual(v.wd, 700.)
        self.assertNotAlmostEqual(v.wd, 1000*v.wf*v.d)
        self.assertAlmostEqual(v.b, -25.)
        self.assertAlmostEqual(v.adj, 675.)
        self.assertAlmostEqual(v.raw_adj, 665.)
        self.assertAlmostEqual(v.rl + v.adj/1000, v.lap)

    def test_turnover_can_reverse_sign_with_no_upward_input(self):
        # A below-mean cohort leaves. The arriving pairs equal the previous mean.
        prior = point(1, pairs=100, hour=5143.8)
        depart = point(2, mph=15., n=20, lap=5143.8, pairs=100, hour=5143.9)
        inc, out = study.turnover(prior, [depart])
        self.assertAlmostEqual(inc, 0.)
        self.assertAlmostEqual(out, 100.)
        self.assertLess(prior.hour - 5143.85, 0)
        self.assertGreater(depart.hour - 5143.85, 0)

    def test_new_pairs_only_and_unavailable_second(self):
        prior = point(1, pairs=100, hour=5143.8)
        a = point(2, n=25, lap=5143.7000004)
        b = point(3, n=0, lap=None, wf=None, b=None, hour=5143.78, pairs=125)
        inc, out = study.turnover(prior, [a, b])
        self.assertAlmostEqual(inc, -20.)
        self.assertEqual(out, 0.)
        self.assertEqual(study.optics([a, b]).used, 1)
        self.assertIsNone(study.optics([b]).lap)

    def test_never_span_gap_reset_or_revision_change(self):
        rows = [point(1), point(2), point(4), point(5, epoch="8"),
                point(6, epoch="8", rev="4")]
        parts = list(study.blocks(rows, 60))
        self.assertEqual([mark for _, _, mark in parts], ["", "BREAK", "BREAK", "CHANGE"])
        self.assertIsNone(parts[1][0])
        self.assertIsNone(parts[2][0])
        self.assertEqual(study.turnover(*parts[1][:2]), (None, None))
        self.assertEqual([len(x[1]) for x in study.blocks(rows[:2], 1)], [1, 1])

    def test_pacific_time_and_midnight(self):
        args = SimpleNamespace(start=study.clock("23:59"), stop=study.clock("00:01"),
                               campaign="Lorentz3")
        self.assertTrue(study.selected(study.clock("00:00:30"), args.start, args.stop))
        self.assertFalse(study.selected(study.clock("19:00"), args.start, args.stop))
        self.assertEqual(point(1).stamp.astimezone(timezone.utc).hour, 3)

    def test_use_saved_start_and_hour_not_first_row_or_target(self):
        args = SimpleNamespace(campaign="Example", every=60, detail=True, environment=False)
        meta = dict(nor14_pin=dict(profile="Peninsula1", revision=3), start_lap_ns=5143.85)
        rows = [point(1), point(2, mph=43, hour=5143.9)]
        with redirect_stdout(StringIO()) as out:
            study.report(args, meta, rows, 0)
        text = out.getvalue()
        self.assertIn("dLAP -50.000 ps", text)
        self.assertIn("dLAP +50.000 ps", text)
        self.assertIn("19:00:02*", text)
        self.assertIn("43.0", text)
        self.assertIn("-310.00", text)
        self.assertIn("0.000000 ps", text)

    def test_environment_matches_optical_population_and_dac_bounds(self):
        a = point(1, n=1, bme_pd=30., high=350., low=200., dac_v=1.70)
        b = point(2, n=3, bme_pd=34., high=340., low=195., dac_v=1.75)
        c = point(3, n=0, bme_pd=90., dac_v=1.85)
        fields = {k: v for k, v, _ in study.environmental_fields([a, b, c])}
        self.assertEqual(fields["BME_PD"], 33.)
        self.assertEqual(fields["H-L_mV"], 146.25)
        self.assertEqual(fields["DACmin"], 1.70)
        self.assertEqual(fields["DACmax"], 1.75)

    def test_missing_environment_does_not_remove_optics(self):
        a = point(1, rtd_c=None)
        b = point(2)
        fields = {k: v for k, v, _ in study.environmental_fields([a, b])}
        self.assertIsNone(fields["RTD_C"])
        self.assertEqual(fields["BME_PD"], 33.)
        self.assertEqual(study.optics([a, b]).used, 2)
        empty = study.environmental_fields([point(3, n=0)])
        self.assertTrue(all(v is None for _, v, _ in empty))

    def test_environment_report(self):
        args = SimpleNamespace(campaign="Example", every=60, detail=False, environment=True)
        meta = dict(nor14_pin=dict(profile="Peninsula1", revision=3), start_lap_ns=5143.85)
        with redirect_stdout(StringIO()) as out:
            study.report(args, meta, [point(1)], 0)
        self.assertIn("BME_PD", out.getvalue())
        self.assertIn("33.000", out.getvalue())
        self.assertIn("1.750000", out.getvalue())

    def test_tempest_uses_separate_starts(self):
        args = SimpleNamespace(campaign="Example", every=60)
        meta = dict(start_ppb=dict(ocxo1=-8.5, ocxo2=-10.5))
        with redirect_stdout(StringIO()) as out:
            study.clock_report(args, meta, [point(1, one=-6., two=-11.25)], 0)
        self.assertIn("+2.500000", out.getvalue())
        self.assertIn("-0.750000", out.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
