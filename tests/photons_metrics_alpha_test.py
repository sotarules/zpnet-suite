"""zt photons_metrics_alpha_test — offline display, publication and window checks."""
import copy
import math
from pathlib import Path
import statistics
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
    def test_pair_mean_and_second_scatter(self):
        history = photons_alpha.AlphaWindows()
        single = history.ingest(point(1, 5130., 100))["1_sec"]
        self.assertEqual(single, dict(mean_ns=5130., n=1, sd_ps=None, se_ps=None))
        second = history.ingest(point(2, 5132., 300))["60_sec"]
        self.assertEqual((second["mean_ns"], second["n"]), (5131.5, 2))
        self.assertAlmostEqual(second["sd_ps"], math.sqrt(2) * 1000)
        self.assertAlmostEqual(second["se_ps"], 1000)
        self.assertIsNone(history.ingest(point(2)))
        empty = point(3)
        empty["nor14_alpha"].update(status="NO_PAIRS", n=0)
        win = history.ingest(empty)
        self.assertEqual(win["60_sec"], second)
        self.assertEqual(win["1_sec"], dict(n=0, mean_ns=None, sd_ps=None, se_ps=None))
        self.assertEqual(history.ingest(point(62))["60_sec"]["n"], 1)

    def test_epochs_and_campaigns(self):
        history = photons_alpha.AlphaWindows()
        history.ingest(point(10))
        next_row = point(11)
        next_row["campaign"] = dict(campaign="New", public_count=1)
        self.assertEqual(history.ingest(next_row)["24_hour"]["n"], 2)
        self.assertEqual(history.ingest(point(12, weight=0.))["24_hour"]["n"], 1)
        self.assertEqual(history.ingest(point(13, weight=1.))["24_hour"]["n"], 1)
        for field in ("reset_count", "acquisition_id", "update_count"):
            history = photons_alpha.AlphaWindows()
            history.ingest(point(10))
            changed = point(11)
            changed["photons"]["stats"][field] += 1
            self.assertEqual(history.ingest(changed)["24_hour"]["n"], 1)
        history = photons_alpha.AlphaWindows()
        history.ingest(point(100))
        self.assertEqual(history.ingest(point(1))["24_hour"]["n"], 1)
        self.assertEqual(history.ingest(point(200000))["24_hour"]["n"], 1)
        self.assertLessEqual(len(history.seconds), 601)
        self.assertLessEqual(len(history.minutes), 1441)

    def test_window_cuts_and_precision(self):
        history = photons_alpha.AlphaWindows()
        # Cross all six cutoffs, including non-minute-aligned old edges.
        updates = (1, 2, 60, 61, 62, 57661, 57662, 82861, 82862, 85802, 85803,
                   86342, 86343, 86401, 86402)
        for i in updates:
            win = history.ingest(point(i, 5130. + (i % 7) / 1e6))
        cuts = dict(zip(("1_sec", "60_sec", "10_min", "60_min", "8_hour", "24_hour"),
                        (86401, 86342, 85802, 82861, 57661, 61)))
        for key, cut in cuts.items():
            x = [i % 7 for i in updates if i > cut]
            self.assertEqual(win[key]["n"], len(x))
            self.assertAlmostEqual(win[key]["mean_ns"], 5130 + statistics.mean(x)/1e6, places=10)
            if len(x) > 1:
                self.assertAlmostEqual(win[key]["sd_ps"], statistics.stdev(x)/1000, places=10)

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
            win = photons_alpha.AlphaWindows().ingest(row)
            self.assertIsNone(win.get("1_sec", {}).get("mean_ns"))
            latest = metrics._photons_rolling_rows([row])[0]
            self.assertEqual((latest["raw_mean"], latest["health"]), (5141., "NOMINAL"))
            self.assertEqual(latest["alpha"]["status"], status)
            self.assertNotIn("5130", list(photons_alpha.table([latest], 14))[1].replace(",", ""))

    def test_legacy_tap_keeps_raw_and_breaks_alpha_history(self):
        tap = metrics._RollingPubSubTap("PHOTONS", max_payloads=25)
        with patch.object(tap, "start"):
            tap._receive(publication(1))
            legacy = publication(2)
            del legacy["nor14_alpha"], legacy["photons"]["stats"]["acquisition_id"]
            tap._receive(legacy)
            self.assertEqual(metrics._photons_rolling_rows(tap.history())[-1]["raw_mean"], 5141.)
            self.assertEqual(tap.latest()["_metrics_alpha_windows"], {})
            tap._receive(publication(3))
            self.assertEqual(tap.latest()["_metrics_alpha_windows"]["60_sec"]["n"], 1)

    def test_live_render_and_short_terminal(self):
        tap = metrics._RollingPubSubTap("PHOTONS", max_payloads=25)
        with patch.object(metrics, "_PHOTONS_LIVE_TAP", tap), patch.object(tap, "start"), \
                patch.object(metrics, "_get_system_snapshot", return_value={}), \
                patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")):
            for seq in range(1, 71):
                tap._receive(publication(seq))
            last = publication(71)
            original = copy.deepcopy(last)
            tap._receive(last)
            tap._receive(last)
            lines = metrics.photons_detail_readout()
            self.assertEqual(last, original)
            self.assertEqual(len(tap.history()), 25)
            self.assertEqual(lines, metrics.photons_detail_readout())
            self.assertIn("NORMALIZATION: RAW", lines[0])
            self.assertIn("5,140.250000", lines[3])
            self.assertIn("100.000", lines[5])
            self.assertTrue(lines[8].startswith("NOR14-ALPHA"))
            self.assertIn("wF=0.33", lines[8])
            self.assertEqual(lines[9].split()[2:], ["5,130.000000"]*6)
            self.assertEqual(lines[10].split()[2:], ["1", "60", "71", "71", "71", "71"])
            self.assertEqual(lines[11].split()[2:4], ["---", "0.000"])
            self.assertEqual(lines[12].split()[2:4], ["---", "0.000"])
            self.assertIn("5,140.250000", lines[-1])
            self.assertIn("+0.250000", lines[-1])
            self.assertNotIn("NOR13-A", " ".join(lines))
            header, latest = lines[-24], lines[-4]
            self.assertEqual(latest.split(), ["71", "5,141.000000", "5,142.000000", "5,105.636364",
                                              "5,123.818182", "5,130.000000", "0.33", "850/851",
                                              "OK", "NOMINAL"])
            self.assertEqual(header.index("HEALTH"), latest.index("NOMINAL"))
            for h in (16, 20, 22, 28, 32, 34, 51, 60):
                visible = core._photons_visible_lines(lines, h)
                self.assertLessEqual(len(visible), h)
                self.assertIn(header, visible)
                self.assertIn(latest, visible)
                self.assertIn(lines[8], visible)
                for i, line in enumerate(visible):
                    if line.startswith(("RAW SEC", "NOR14-ALPHA", "TEMP ", "mV ",
                                        "BARO hPa", "GNSS ", "SEC ", "CAMP ")):
                        self.assertEqual(visible[i - 1], "", line)
                        self.assertTrue(visible[i - 2], line)
                if h >= 51:
                    self.assertEqual(visible[:visible.index(header)+1], lines[:lines.index(header)+1])
                    self.assertEqual(visible[-3:], lines[-3:])
                    self.assertEqual(visible, lines[:lines.index(header)+1] +
                                     lines[-(min(h, len(lines)) - lines.index(header) - 1):])
            with patch.object(tap, "stale", return_value=True):
                stale = metrics.photons_detail_readout()
                self.assertTrue(stale[0].endswith("STALE"))
                self.assertIn("STALE", stale[8])
                self.assertIn("LAST LAP", stale[-2])


if __name__ == "__main__":
    unittest.main(verbosity=2)
