"""Synthetic voltage/altitude evidence, independent of flight acquisition."""
from argparse import Namespace
from contextlib import redirect_stdout
from dataclasses import replace
from datetime import datetime, timezone
from io import StringIO
from unittest import TestCase
from unittest.mock import patch

from tests import photons_voltage_altitude as report


def args(**changes):
    return Namespace(**{"dac_v": None, "dac_tolerance": .0001, "temp_range": None, **changes})


def row(seq=1, **changes):
    p = dict(time=datetime.fromtimestamp(seq, timezone.utc).isoformat(), sequence=seq,
             reset=0, acquisition=7, snapshot_ok=True, high_sample=1,
             altitude=0.0, gnss_fresh=True, gnss_mode="NAV",
             high=440 * 3300 / 4095, nh=50, high_sum=440*50,
             low=250 * 3300 / 4095, nl=50, low_sum=250*50,
             pd=dict(status="OK", age_ms=100, raw_temperature_c=32, pressure_hpa=1010),
             dac=1.780014)
    return dict(id=seq, p=dict(p, **changes))


class AltitudeReportTest(TestCase):
    def test_independent_voltage_coverage_and_no_lap_requirement(self):
        rows = [row(), row(2, low=None, nl=None, low_sum=None),
                row(3, high=None, nh=0, high_sum=0),
                row(4, gnss_fresh=False), row(5, gnss_mode="TO"),
                row(6, high=None, nh=0, low=None, nl=0), row(7, altitude=-10)]
        samples, counts = report.observations("A", rows, args())
        self.assertEqual((counts["used"], counts["HIGH1"], counts["LOW1"], counts["paired"]), (4, 3, 3, 2))
        self.assertEqual(counts["missing_stale_or_fixed_altitude"], 2)
        self.assertEqual(counts["no_voltage_samples"], 1)
        self.assertEqual(samples[-1].altitude, -10)
        self.assertIsNone(samples[1].delta)
        self.assertIsNone(samples[2].delta)

    def test_voltage_moment_disagreement_is_not_silently_accepted(self):
        with self.assertRaisesRegex(ValueError, "ADC moments"):
            report.observations("A", [row(high=1)], args())

    def test_missing_temperature_allowed_in_raw_but_not_controlled(self):
        samples, counts = report.observations("A", [row(pd={"status": "STALE"}), row(2)], args())
        self.assertEqual(counts["used"], 2)
        self.assertEqual(counts["fresh_PD"], 1)
        self.assertEqual(len(report.blocks(samples, "high", 1, 1)), 2)
        self.assertEqual(len(report.blocks(samples, "high", 1, 1, controlled=True)), 1)

    def test_filters_select_recorded_temperature_and_dac(self):
        samples, counts = report.observations("A", [row(), row(2, dac=1.74),
                                                    row(3, pd={"status": "STALE"})],
                                               args(dac_v=1.78, temp_range=[31.5, 32.5]))
        self.assertEqual(len(samples), 1)
        self.assertEqual((counts["dac_filter"], counts["temperature_filter"]), (1, 1))

    def test_partial_blocks_and_changing_dac_not_discarded(self):
        rows = [row(s, dac=1.75+s*.0001) for s in (1, 3, 9, 71, 74, 79)]
        samples, _ = report.observations("A", rows, args())
        self.assertEqual(len(report.blocks(samples, "high", 60, 3)), 2)
        self.assertEqual(len(report.blocks(samples, "high", 60, 3, controlled=True)), 2)

    def test_sequence_restart_creates_separate_groups(self):
        samples, _ = report.observations("A", [row(1), row(2), row(1), row(2, reset=1)], args())
        self.assertEqual([r.group[1] for r in samples], [0, 0, 1, 2])

    def test_controlled_fit_recovers_common_mode_slope_across_runs(self):
        samples = []
        for run, offset in (("A", 50), ("B", -200)):
            for i in range(48):
                altitude = (i%12)*200 + (1000 if run == "B" else 0)
                temp = 27 + altitude/600 + (i%4)*.21
                dac = 1.7 + altitude*.00001 + (i%5)*.003
                v = offset + 5*altitude/1000 + 8*temp + 200*dac
                samples.append(report.Sample((run, 0), 60*i, altitude, v+145, v, temp, dac, None))
        for field, expected in (("high", 5), ("low", 5), ("delta", 0)):
            data = report.blocks(samples, field, 60, 1, controlled=True)
            self.assertAlmostEqual(report.fit(data, 100, True)[0], expected, places=8)
            if field == "delta":
                self.assertIsNone(report.fit(data, 100, True)[1])
        self.assertGreater(report.fit(report.blocks(samples, "high", 60, 1), 100)[0], 10)

    def test_collinear_temperature_altitude_cannot_identify_partial_slope(self):
        samples = [report.Sample(("A", 0), 60*i, 200*i, 400+i, 250+i, 28+.2*i, 1.78, None)
                   for i in range(12)]
        data = report.blocks(samples, "high", 60, 1, controlled=True)
        self.assertIsNotNone(report.fit(data, 100))
        self.assertIsNone(report.fit(data, 100, controlled=True))
        stationary = [replace(r, altitude=0) for r in samples]
        self.assertIsNone(report.fit(report.blocks(stationary, "high", 60, 1), 100))

    def test_no_results_and_old_high_only_campaign_reporting(self):
        with patch.object(report, 'campaign_rows', return_value=iter([])), redirect_stdout(StringIO()) as buf:
            self.assertEqual(report.main(["report", "missing", "--fast"]), 2)
            self.assertIn("No usable voltage/altitude", buf.getvalue())
        with patch.object(report, 'campaign_rows', return_value=iter([row(low=None, nl=None, low_sum=None)])) as read:
            with redirect_stdout(StringIO()) as buf:
                self.assertEqual(report.main(["report", "Old", "--fast"]), 0)
                self.assertIn("Missing LOW1 does not exclude HIGH1", buf.getvalue())
                self.assertIn("insufficient independent altitude variation", buf.getvalue())
            self.assertTrue(read.call_args.kwargs["include_gnss"])
            self.assertTrue(read.call_args.kwargs["include_laser_dac"])
