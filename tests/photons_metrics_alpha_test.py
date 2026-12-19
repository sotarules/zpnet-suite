"""zt photons_metrics_alpha_test — offline display, publication and window checks."""
import copy
import math
from pathlib import Path
import statistics
import sys
import threading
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
    def test_directional_grid_and_effective_weight(self):
        def node(w, n):
            return dict(weight=dict(mean=w, n=n))

        curves = {"WARM": {"319": node(.326, 4), "320": node(.324, 3)},
                  "COOL": {"319": node(.330, 2), "320": node(.328, 1)}}
        cache = photons_alpha.CurveCache(None)
        cache.entry = (("ClosedPD", 7, "pd"), curves, 0.)
        row = publication(11)
        cal = row["nor14_calibration"] = dict(
            session="S", profile="ClosedPD", revision=7, sensor="pd", nodes=4,
            temperature_c=31.929, status="APPLIED", warm_fraction=.5)
        row["nor14_alpha"].update(rise_ns=5142., fall_ns=5102., fall_weight=.3274203)
        heading, asc, desc, info = photons_alpha.coefficient_lines(row, cache, False)
        self.assertEqual(heading.split()[2:], [
            "31.4", "31.5", "31.6", "31.7", "31.8", "[31.9]", "[32.0]", "32.1", "32.2", "32.3", "32.4"])
        for line, expected in ((asc, ["0.326000", "0.324000"]), (desc, ["0.330000", "0.328000"])):
            self.assertEqual([line[i:i+n] for i, n in line.spans], expected)
            self.assertIn("   ".join(expected), line)
            for (start, size), label in zip(line.spans, ("[31.9]", "[32.0]")):
                self.assertEqual(heading[start:start+size], label.center(8))
        self.assertEqual(heading[11:19], "31.4".center(8))
        self.assertEqual(asc[11:19], "---".center(8))
        self.assertIn("ASC=4/3   DESC=2/1   ASC-DESC=+160.0 ps", info)
        self.assertIn("BLEND ASC=50.0%", info)
        header, race = photons_alpha.table(metrics._photons_rolling_rows([row]), 14)
        self.assertEqual(race.split()[6:9], ["0.327420", "850/851", "APPLIED"])
        self.assertEqual(header.index("wF"), race.index("0.327420") + 3)
        cal.update(temperature_c=32., warm_fraction=0.)
        _, asc, desc, info = photons_alpha.coefficient_lines(row, cache, False)
        self.assertEqual((len(asc.spans), len(desc.spans)), (0, 1))
        self.assertIn("VISITS 32.0   ASC=3   DESC=1", info)
        cal.update(temperature_c=32.04, status="NO_COVERAGE")
        row["nor14_alpha"]["fall_weight"] = .33
        _, asc, desc, info = photons_alpha.coefficient_lines(row, cache, False)
        self.assertFalse(asc.spans or desc.spans)
        self.assertIn("ASC-DESC=---", info)
        _, race = photons_alpha.table(metrics._photons_rolling_rows([row]), 14)
        self.assertEqual(race.split()[6:9], ["0.330000", "850/851", "FIXED"])

    def test_cache_tracks_published_revision_without_waiting(self):
        cache = photons_alpha.CurveCache(None)
        cal = dict(profile="Closed", sensor="rtd", revision=0, nodes=0)
        self.assertEqual(cache.get(cal)[0]["WARM"], {})
        self.assertIsNone(cache.worker)
        gate = threading.Event()
        curves = dict(WARM={}, COOL={})
        def load(profile, revision):
            gate.wait(2)
            return dict(revision=revision, sensor="rtd", curves=curves)

        with patch.object(cache.store, "load", side_effect=load) as read:
            cal.update(revision=3, nodes=2)
            self.assertEqual(cache.get(cal), (None, "LOADING"))
            self.assertEqual(cache.get(cal), (None, "LOADING"))
            gate.set()
            cache.worker.join(2)
            self.assertIs(cache.get(cal)[0], curves)
            read.assert_called_once_with("Closed", 3)
            cal.update(revision=4)
            self.assertEqual(cache.get(cal), (None, "LOADING"))
            cache.worker.join(2)
            self.assertIs(cache.get(cal)[0], curves)
            read.assert_called_with("Closed", 4)
        with patch.object(cache.store, "load", side_effect=OSError), patch("logging.exception"):
            cal.update(profile="Other")
            self.assertEqual(cache.get(cal), (None, "LOADING"))
            cache.worker.join(2)
            self.assertEqual(cache.get(cal), (None, "UNAVAILABLE"))

    def test_high1_grid_and_matched_minutes(self):
        cache = photons_alpha.CurveCache(None)
        row = publication(13)
        high = dict(direction="DESC", status="APPLIED", high1_mv=380.2, asc_fraction=0.,
                    nodes=4, visits=8, weight_sd=.001, fall_weight=.323, lap_ns=5130.254545)
        cal = row["nor14_calibration"] = dict(
            session="S", profile="Closed", revision=3, sensor="pd", nodes=0,
            temperature_c=31.8, status="NO_COVERAGE", warm_fraction=1., high1=high,
            matched_seconds=95, comparison=dict(n=1, temperature_ps=dict(mean=54., sd=None), high1_ps=dict(mean=-6., sd=None)))
        curves = {leg: {str(i): dict(weight=dict(mean=w, n=2)) for i in (380, 381)}
                  for leg, w in (("ASC", .320), ("DESC", .323))}
        model = dict(revision=3, sensor="pd", curves=dict(WARM={}, COOL={}), high1=dict(curves=curves))

        def render(stale=False):
            return photons_alpha.coefficient_lines(row, cache, stale)

        with patch.object(cache.store, "load", return_value=model) as read:
            self.assertEqual(render(True), ["wF GRID   BME PD   STALE", "", "HIGH1 mV   STALE"])
            self.assertIsNone(cache.worker)
            loading = render()
            self.assertIn("LOADING", loading[1])
            self.assertIn("LOADING", loading[6])
            cache.worker.join(2)
            temp, up, down, _, blank, grid, asc, desc, info, status, score = render()
            read.assert_called_once_with("Closed", 3)
        self.assertIn("[31.8]", temp)
        self.assertEqual(blank, "")
        self.assertFalse(up.spans or down.spans or asc.spans)
        self.assertEqual([grid[i:i+n].strip() for i, n in desc.spans], ["[380]", "[381]"])
        self.assertEqual([desc[i:i+n] for i, n in desc.spans], ["0.323000"] * 2)
        self.assertIn("HIGH1=380.200mV   VISITS 380/381   ASC=2/2   DESC=2/2", info)
        self.assertIn("DESC  APPLIED  wF=0.323000  LAP=5,130.254545 ns", status)
        self.assertTrue(status.endswith("NODE wF SD=0.001000"))
        self.assertIn("MATCHED 95 SEC / 1 FULL MIN    MINUTE ERRORS    BME PD BIAS=+54.0 SD=--- ps    HIGH1 BIAS=-6.0 SD=--- ps", score)
        rows = metrics._photons_rolling_rows([publication(12), row])
        heading, old, current = photons_alpha.table(rows, 14)
        self.assertEqual(old.split()[-2:], ["---", "---"])
        self.assertEqual(current.split()[-4:], ["FIXED", "NOMINAL", "0.323000", "5,130.254545"])
        self.assertEqual(len(heading), len(current))
        cal.update(temperature_c=None, status="SENSOR")
        self.assertIn("SENSOR", render()[0])
        self.assertIn("DESC  APPLIED  wF=0.323000", render()[-2])
        high.update(high1_mv=None, status="ADC", fall_weight=None, lap_ns=None)
        self.assertIn("ADC  wF=---  LAP=--- ns", render()[-2])
        self.assertEqual(list(photons_alpha.table(rows, 14))[-1].split()[-2:], ["---", "---"])

    def test_q_and_high1_keep_independent_legs_and_scores(self):
        def curve(first, left, right):
            return {str(first+i): dict(weight=dict(mean=w, n=2)) for i, w in enumerate((left, right))}

        cache = photons_alpha.CurveCache(None)
        model = dict(revision=5, sensor="q",
                     curves=dict(ASC=curve(55, .325, .330), DESC=curve(55, .321, .326)),
                     high1=dict(curves=dict(ASC=curve(375, .32, .32), DESC=curve(375, .34, .34))))
        # Mix revisited nodes with older nodes that still use the stored mean.
        for node in (model["curves"]["ASC"]["55"], model["high1"]["curves"]["DESC"]["376"]):
            node["last_wf"] = node["weight"]["mean"]
            node["weight"]["mean"] -= .005
        row = publication(10)
        row["nor14_alpha"].update(rise_ns=5142., fall_ns=5102., fall_weight=.327, lap_ns=5128.92)
        high = dict(direction="DESC", status="APPLIED", high1_mv=375.5, asc_fraction=0.,
                    nodes=4, visits=8, weight_sd=.001, weight_se=.000707, fall_weight=.34, lap_ns=5128.4)
        cal = row["nor14_calibration"] = dict(
            mode="LEARN", session="S", profile="ClosedQ", revision=5, sensor="q",
            q=.277, status="APPLIED", direction="ASC", asc_fraction=1., nodes=4, visits=8,
            weight_sd=.002, weight_se=.001414, blocks=10, scored=3, bias_ps=11., sd_ps=15., high1=high,
            matched_seconds=127, comparison=dict(n=2, q_ps=dict(mean=3., sd=5.),
                                                 high1_ps=dict(mean=-8., sd=19.)))
        with patch.object(cache.store, "load", return_value=model) as read:
            self.assertIn("LOADING", photons_alpha.coefficient_lines(row, cache, False)[1])
            cache.worker.join(2)
            grid, up, down, info, _, grid_h, up_h, down_h, info_h, status_h, scores = (
                photons_alpha.coefficient_lines(row, cache, False))
            read.assert_called_once_with("ClosedQ", 5)
        self.assertTrue(grid.startswith("q GRID"))
        self.assertEqual([grid[i:i+n].strip() for i, n in up.spans], ["[0.275]", "[0.280]"])
        self.assertEqual([up[i:i+n] for i, n in up.spans], ["0.325000", "0.330000"])
        self.assertIn("q=0.277000   VISITS 0.275/0.280", info)
        self.assertIn("ASC-DESC=-160.0 ps", info)
        self.assertFalse(down.spans or up_h.spans)
        self.assertEqual([grid_h[i:i+n].strip() for i, n in down_h.spans], ["[375]", "[376]"])
        self.assertEqual([down_h[i:i+n] for i, n in down_h.spans], ["0.340000"] * 2)
        self.assertIn("ASC-DESC=+800.0 ps", info_h)
        self.assertIn("NODE wF SD=0.001000  MEAN SE=0.000707", status_h)
        self.assertIn("q BIAS=+3.0 SD=5.0 ps    HIGH1 BIAS=-8.0 SD=19.0 ps", scores)
        panel = metrics._photons_lap_scatter_lines(row, alpha=True)
        self.assertIn("q=0.277000 ASC  APPLIED", panel[0])
        self.assertIn("NODE wF SD=0.002000  MEAN SE=0.001414", panel[2])
        self.assertLess(len(panel[2]), 140)
        header, race = photons_alpha.table(metrics._photons_rolling_rows([row]), 14)
        self.assertIn("q wF", header)
        self.assertEqual(race.split()[6:9], ["0.327000", "850/851", "APPLIED"])
        self.assertEqual(race.split()[-2:], ["0.340000", "5,128.400000"])
        cal.update(q=.999, status="NO_COVERAGE")
        heading = photons_alpha.coefficient_lines(row, cache, False)[0]
        self.assertEqual(heading.split()[-2:], ["[0.995]", "[1.000]"])
        cal.update(q=None, status="ADC")
        lines = photons_alpha.coefficient_lines(row, cache, False)
        self.assertEqual(lines[0], "q GRID   ADC")
        self.assertIn("DESC  APPLIED  wF=0.340000", lines[-2])
        self.assertEqual(photons_alpha.coefficient_lines(row, cache, True)[0], "q GRID   STALE")

    def test_adaptive_weight_revision_fallback_and_session_boundaries(self):
        history = photons_alpha.AlphaWindows()
        history.ingest(point(1))
        def observe(seq, session="A", status="APPLIED"):
            row = point(seq, lap=5130. + seq, weight=.3 + seq / 1000)
            row["nor14_calibration"] = dict(session=session, revision=seq, status=status)
            return history.ingest(row)

        self.assertEqual(observe(2)["60_sec"]["n"], 1)
        self.assertEqual(observe(3)["60_sec"]["n"], 2)
        missed = observe(4, status="NO_COVERAGE")
        self.assertIsNone(missed["1_sec"]["mean_ns"])
        self.assertEqual(missed["60_sec"]["mean_ns"], 5132.5)
        self.assertEqual(observe(5)["60_sec"]["n"], 3)
        self.assertEqual(observe(6, session="B")["60_sec"]["n"], 1)
        self.assertEqual(history.ingest(point(7, weight=.306))["60_sec"]["n"], 1)

    def test_adaptive_panel(self):
        row = publication(7)
        cal = row["nor14_calibration"] = dict(
            mode="LEARN", profile="Shade", session="A", revision=4, sensor="pd", direction="WARM",
            status="APPLIED", temperature_c=31.5, nodes=4, visits=8, blocks=7, scored=3, weight_sd=.002,
            bias_ps=-10.5, sd_ps=43.2)
        with patch.object(metrics._PHOTONS_LIVE_TAP, "stale", return_value=False):
            lines = metrics._photons_lap_scatter_lines(row, alpha=True)
            self.assertEqual(len(lines), 5)
            self.assertIn("LEARN Shade v4  PD=31.500C WARM  APPLIED", lines[0])
            self.assertIn("NODES=4  VISITS=8", lines[1])
            self.assertIn("NODE wF SD=0.002000", lines[2])
            self.assertIn("SCORED=3", lines[3])
            self.assertIn("BIAS=-10.5 SD=43.2 PS", lines[4])
            previous = copy.deepcopy(row)
            cal.update(status="NO_SENSOR", temperature_c=None, weight_sd=None, bias_ps=None, sd_ps=None)
            self.assertIn("NO_SENSOR", metrics._photons_lap_scatter_lines(row, alpha=True)[0])
            _, used, fallback = photons_alpha.table(metrics._photons_rolling_rows([previous, row]), 14)
            self.assertEqual(used.split()[-2:], ["APPLIED", "NOMINAL"])
            self.assertEqual(fallback.split()[-2:], ["FIXED", "NOMINAL"])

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
                                              "5,123.818182", "5,130.000000", "0.330000", "850/851",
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

            fresh = publication(72)
            fresh["nor14_calibration"] = dict(
                mode="LEARN", profile="Bench", revision=1, session="S", sensor="rtd",
                status="NO_COVERAGE", direction="COOL", temperature_c=31.563, warm_fraction=0.,
                nodes=0, visits=0, blocks=2, scored=0, weight_sd=None, bias_ps=None, sd_ps=None)
            tap._receive(fresh)
            lines = metrics.photons_detail_readout()
            self.assertTrue(lines[14].startswith("wF GRID"))
            self.assertEqual(lines[16].split(), [">DESC"] + ["---"] * 11)
            self.assertIn("MAX31865=31.563C", lines[17])
            self.assertEqual((lines[13], lines[18]), ("", ""))
            for height in range(16, len(lines)):
                visible = core._photons_visible_lines(lines, height)
                self.assertLessEqual(len(visible), height)
                self.assertIn(lines[-4], visible)
                self.assertIn(header, visible)
                if height >= 21:
                    self.assertIn(lines[14], visible)
                    self.assertIn(lines[17], visible)
            with patch.object(tap, "stale", return_value=True):
                self.assertIn("STALE", metrics.photons_detail_readout()[14])
            dual = publication(73)
            dual["nor14_calibration"] = dict(fresh["nor14_calibration"], sensor="q",
                q=.28, direction="DESC", asc_fraction=0.,
                high1=dict(direction="STEADY", status="WARMUP", high1_mv=381.4, nodes=0,
                           visits=0, weight_sd=None, fall_weight=None, lap_ns=None),
                matched_seconds=0, comparison=dict(n=0, q_ps=dict(mean=None, sd=None),
                                high1_ps=dict(mean=None, sd=None)))
            tap._receive(dual)
            lines = metrics.photons_detail_readout()
            self.assertTrue(lines[14].startswith("q GRID"))
            self.assertIn("[0.280]", lines[14])
            self.assertEqual(lines[18], "")
            self.assertTrue(lines[19].startswith("HIGH1 mV"))
            for height in range(16, len(lines)):
                visible = core._photons_visible_lines(lines, height)
                self.assertLessEqual(len(visible), height)
                self.assertIn(lines[-24], visible)
                self.assertIn(lines[-4], visible)
                self.assertEqual(lines[19] in visible, lines[24] in visible)
                if height >= 22:
                    self.assertIn(lines[19], visible)
                    self.assertIn(lines[14], visible)


if __name__ == "__main__":
    unittest.main(verbosity=2)
