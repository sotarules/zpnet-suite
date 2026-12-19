"""zt photons_metrics_alpha_test — offline PHOTONS race table and layout checks."""
import copy
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

with patch("threading.Thread.start"):
    from zpnet.metrics import core, photons_alpha, readout_blocks as metrics


def point(seq, lap=5130., count=850, weight=.33):
    rise = 5142.
    fall = rise + (lap - rise) / weight if weight else 5106.
    if not weight:
        lap = rise
    return dict(sequence=seq, photons=dict(
        stats=dict(update_count=seq, reset_count=0, acquisition_id=0x52353030),
        voltage_normalization=dict(model_id="RAW_FLIGHT_V1")),
        nor14_alpha=dict(schema="PI_PHOTONS_NOR14_ALPHA_V1", population="POST_SEED_PRE_CORE",
                         status="OK", fall_weight=weight, n=count, input=count+1,
                         rise_ns=rise, fall_ns=fall, mid_ns=(rise+fall)/2, lap_ns=lap))


def publication(seq):
    row = point(seq)
    inst = row["photons"]
    flight = dict(n=800, mean=5141., m2=0., stddev=0., stderr=0.)
    inst["stats"]["lap_semantics"] = "MEAN_LAP_NS_V1"
    inst.update(race=dict(accounting="TIMEPOP_CADENCE_V1", flight_ns=flight, missed_this_fragment=0),
                science=dict(accepted=dict(count_this_fragment=800), excluded=dict(count_this_fragment=0)),
                projected_laps_this_fragment=800)
    inst["voltage_normalization"].update(raw_flight_ns=flight, published_flight_ns=flight,
                                          reference_mv=380., adjustment_ns=0.)
    row.update(nor12=dict(enabled=True, status="FIXED"),
               nor12r=dict(schema="PI_PHOTONS_RAW_V1", model="RAW", lap_ns=5141., adjustment_ns=0.,
                           lap_buckets={"60_min": dict(sample_count=800, mean_lap_ns=5140.25)}),
               lap_scatter=dict(windows={"60_sec": dict(n=60, sd_ps=100., se_ps=12.91)}),
               campaign=dict(campaign="Night", public_count=seq, start_lap_ns=5140.,
                             lap_bookend_window="60_min", mean_lap_ns=5141.))
    return row


class AlphaMetrics(unittest.TestCase):
    def test_effective_weight_and_fixed_fallback(self):
        row = publication(11)
        row["nor14_calibration"] = dict(sensor="pd", status="APPLIED")
        row["nor14_alpha"].update(rise_ns=5142., fall_ns=5102., fall_weight=.3274203)
        header, race = photons_alpha.table(metrics._photons_rolling_rows([row]), 14)
        self.assertEqual(race.split()[6:9], ["0.327420", "850/851", "APPLIED"])
        self.assertEqual(header.index("wF"), race.index("0.327420") + 3)
        row["nor14_calibration"]["status"] = "NO_COVERAGE"
        row["nor14_alpha"]["fall_weight"] = .33
        _, race = photons_alpha.table(metrics._photons_rolling_rows([row]), 14)
        self.assertEqual(race.split()[6:9], ["0.330000", "850/851", "FIXED"])

    def test_high1_without_primary_coverage(self):
        row = publication(13)
        high = dict(status="APPLIED", fall_weight=.323, lap_ns=5130.254545)
        row["nor14_calibration"] = dict(sensor="pd", status="NO_COVERAGE", high1=high)
        rows = metrics._photons_rolling_rows([publication(12), row])
        heading, old, current = photons_alpha.table(rows, 14)
        self.assertEqual(old.split()[-2:], ["---", "---"])
        self.assertEqual(current.split()[-4:], ["FIXED", "NOMINAL", "0.323000", "5,130.254545"])
        self.assertEqual(len(heading), len(current))
        high.update(status="ADC", fall_weight=None, lap_ns=None)
        self.assertEqual(list(photons_alpha.table(rows, 14))[-1].split()[-2:], ["---", "---"])

    def test_q_and_high1_race_columns(self):
        row = publication(10)
        row["nor14_alpha"].update(rise_ns=5142., fall_ns=5102., fall_weight=.327, lap_ns=5128.92)
        high = dict(status="APPLIED", fall_weight=.34, lap_ns=5128.4)
        row["nor14_calibration"] = dict(sensor="q", status="APPLIED", high1=high)
        header, race = photons_alpha.table(metrics._photons_rolling_rows([row]), 14)
        self.assertIn("q wF", header)
        self.assertIn("HIGH1 wF", header)
        self.assertEqual(race.split()[6:9], ["0.327000", "850/851", "APPLIED"])
        self.assertEqual(race.split()[-2:], ["0.340000", "5,128.400000"])

    def test_unavailable_preview_does_not_mask_raw(self):
        for status in ("OFF", "TRANSITION", "ABSENT", "UNSUPPORTED", "INCONSISTENT", "NO_PAIRS"):
            row = publication(10)
            data = row["nor14_alpha"]
            if status == "ABSENT":
                del row["nor14_alpha"]
            elif status == "UNSUPPORTED":
                data["population"] = "OTHER"
            elif status == "INCONSISTENT":
                data["lap_ns"] = math.nan
            else:
                data.update(status=status, n=0)
            latest = metrics._photons_rolling_rows([row])[0]
            self.assertEqual((latest["raw_mean"], latest["health"]), (5141., "NOMINAL"))
            self.assertEqual(latest["alpha"]["status"], status)
            self.assertNotIn("5130", list(photons_alpha.table([latest], 14))[1].replace(",", ""))

    def test_duplicate_delivery_and_legacy_tap(self):
        tap = metrics._RollingPubSubTap("PHOTONS", max_payloads=25)
        with patch.object(tap, "start"):
            tap._receive(publication(1))
            tap._receive(publication(1))
            self.assertEqual(len(tap.history()), 1)
            legacy = publication(2)
            del legacy["nor14_alpha"], legacy["photons"]["stats"]["acquisition_id"]
            tap._receive(legacy)
            self.assertEqual(metrics._photons_rolling_rows(tap.history())[-1]["raw_mean"], 5141.)
            tap._receive(publication(3))
            self.assertEqual([r["sequence"] for r in tap.history()], [1, 2, 3])
            self.assertNotIn("_metrics_alpha_windows", tap.latest())

    def test_new_epoch_can_reuse_sequence(self):
        for field in ("reset_count", "acquisition_id", "update_count"):
            tap = metrics._RollingPubSubTap("PHOTONS", max_payloads=25)
            tap._receive(publication(10))
            changed = publication(10)
            changed["photons"]["stats"][field] += 1
            tap._receive(changed)
            with patch.object(tap, "start"):
                self.assertEqual(len(tap.history()), 2)

    def render(self, calibration=None, *, stale=False, campaign=True, count=71):
        capacity = metrics.PHOTONS_ROLLING_ROWS + metrics.NOR12_SECONDS
        tap = metrics._RollingPubSubTap("PHOTONS", max_payloads=capacity)
        with patch.object(metrics, "_PHOTONS_LIVE_TAP", tap), patch.object(tap, "start"), \
                patch.object(tap, "stale", return_value=stale), \
                patch.object(metrics, "_get_system_snapshot", return_value={}), \
                patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")), \
                patch.object(metrics.last_lantern, "get", return_value=None):
            for seq in range(1, count + 1):
                row = publication(seq)
                if not campaign:
                    del row["campaign"]
                if calibration:
                    row["nor14_calibration"] = calibration
                tap._receive(row)
            original = copy.deepcopy(row)
            tap._receive(row)
            lines = metrics.photons_detail_readout()
            self.assertEqual(row, original)
            self.assertEqual(lines, metrics.photons_detail_readout())
            return lines

    def test_raw_summary_and_live_race(self):
        lines = self.render()
        self.assertIn("NORMALIZATION: RAW", lines[0])
        self.assertIn("5,140.250000", lines[3])
        self.assertIn("100.000", lines[5])
        self.assertIn("5,140.250000", lines[-1])
        self.assertIn("+0.250000", lines[-1])
        self.assertNotIn("NOR13-A", " ".join(lines))
        header = next(s for s in lines if s.startswith("SEC "))
        latest = lines[-4]
        self.assertEqual(latest.split(), ["71", "5,141.000000", "5,142.000000", "5,105.636364",
                                          "5,123.818182", "5,130.000000", "0.330000", "850/851",
                                          "OK", "NOMINAL"])
        self.assertEqual(header.index("HEALTH"), latest.index("NOMINAL"))

    def test_calibration_never_displaces_races(self):
        for cal in (None, dict(sensor="rtd", status="NO_COVERAGE"),
                    dict(sensor="q", status="APPLIED", high1=dict(fall_weight=.34, lap_ns=5128.4))):
            with self.subTest(cal=cal):
                lines = self.render(cal)
                self.assertFalse(any(s.startswith(("NOR14-ALPHA", "q GRID", "wF GRID", "HIGH1 mV",
                                                   "MATCHED ", "NODES=", "SCORED=")) for s in lines))
                self.assertEqual([s.split()[0] for s in lines[4:7]], ["LAP", "SD", "SE"])
                self.assertEqual(lines[7], "")
                self.assertTrue(lines[8].startswith("TEMP "))
                for name in ("mV ", "HIGH1 ", "LOW1 ", "BARO hPa", "GNSS "):
                    self.assertTrue(any(s.startswith(name) for s in lines))
                # 53 terminal rows, including the two reserved for the title.
                visible = core._photons_visible_lines(lines, 51)
                self.assertEqual(visible[-3:], lines[-3:])
                header = next(i for i, s in enumerate(visible) if s.startswith("SEC "))
                self.assertIn("NOR14-ALPHA", visible[header])
                self.assertEqual([int(r.split()[0]) for r in visible[header+1:-3]], list(range(50, 72)))

    def test_short_terminals_keep_newest_race_and_spacing(self):
        lines = self.render(dict(sensor="q", status="APPLIED", high1={}))
        header = next(s for s in lines if s.startswith("SEC "))
        for height in range(16, len(lines) + 2):
            with self.subTest(height=height):
                visible = core._photons_visible_lines(lines, height)
                self.assertLessEqual(len(visible), height)
                self.assertIn(header, visible)
                self.assertIn(lines[-4], visible)
                for i, line in enumerate(visible):
                    if line.startswith(("RAW SEC", "TEMP ", "mV ", "BARO hPa", "GNSS ", "SEC ", "CAMP ")):
                        self.assertEqual(visible[i - 1], "", line)
                        self.assertTrue(visible[i - 2], line)

    def test_short_history_and_no_campaign(self):
        for count in (1, 4, 71):
            lines = self.render(campaign=False, count=count)
            header = next(i for i, s in enumerate(lines) if s.startswith("SEC "))
            self.assertEqual([int(s.split()[0]) for s in lines[header+1:]],
                             list(range(max(1, count - 24), count + 1)))

    def test_stale_feed(self):
        lines = self.render(dict(sensor="q", status="NO_COVERAGE", high1={}), stale=True)
        self.assertTrue(lines[0].endswith("STALE"))
        self.assertIn("LAST LAP", lines[-2])
        self.assertFalse(any(s.startswith(("NOR14-ALPHA", "q GRID", "HIGH1 mV")) for s in lines))


if __name__ == "__main__":
    unittest.main(verbosity=2)
