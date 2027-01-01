"""zt photons_metrics_alpha_test — offline PHOTONS race table and layout checks."""
import copy
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

with patch("threading.Thread.start"):
    from zpnet.metrics import core, nor14, photons_alpha, readout_blocks as metrics
    from zpnet.stats import core as stats, publisher
    from zpnet.processes.photons import nor12r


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
    def test_rise_only_background_learning_on_training_and_weights_pages(self):
        gate = dict(reason="DWELL", site="Peninsula", dwell_s=43, required_s=300, pending=False)
        auto = dict(mode="AUTO", profile="DracV_341", revision=7, blocks=3, error=None, sensor="q",
                    q_nodes=2, high1_nodes=4, q_provisional=1, high1_provisional=2)
        c = dict(mode="RISE_ONLY", gate=gate, background=auto, q=.3801, high1=dict(high1_mv=427.06))
        row = dict(nor14_calibration=c, nor12r=dict(model="NOR14-QFI", source="FIXED",
                   reason="RISE_ONLY", lap_ns=5131.486760, fall_weight=0.))

        def pages():
            training = nor14.render(row, False, None, width=72)
            weights = nor14.WeightPage().render(row, False, None, 24, width=72)
            self.assertEqual(training, weights)
            self.assertTrue(all(len(line) <= 72 for line in training))
            text = "\n".join(training)
            self.assertIn("LAP NOW  5,131.486760 ns", text)
            self.assertIn("FIXED 0.00  RISE ONLY", text)
            return text

        text = pages()
        self.assertIn("Background AUTO  DracV_341  Rev 7", text)
        self.assertIn("DWELL   Parked 43/300 s   Peninsula", text)
        self.assertIn("Session minutes 3", text)
        self.assertIn("QFI 2+1    HIGH1 4+2", text)
        self.assertIn("q 0.380100", text)
        self.assertIn("HIGH1 427.060 mV", text)
        gate.update(reason="LEARNING", pending=True)
        auto.update(status="APPLIED", lap_ns=5129., high1=dict(status="WARMUP", lap_ns=None))
        text = pages()
        self.assertIn("LEARNING", text)
        self.assertIn("QFI APPLIED    HIGH1 WARMUP", text)
        self.assertIn("held for quality checks", text)
        self.assertNotIn("Learning paused", text)
        self.assertNotIn("5,129", text)
        auto.update(sensor="high1", status="WARMUP", q_prediction=dict(status="CLAMPED", lap_ns=5129.))
        self.assertIn("QFI CLAMPED    HIGH1 WARMUP", pages())

        gate.update(reason="STORAGE_ERROR", pending=False)
        auto.update(error="Write failed", revision=None)
        self.assertIn("STORAGE_ERROR   Write failed", pages())
        gate.update(reason="RISE_ONLY")
        self.assertIn("Learning paused.", pages())
        self.assertNotIn("Background AUTO", pages())
        del c["background"]
        gate.update(reason="PROFILE_MISMATCH")
        self.assertIn("Learning paused.   PROFILE_MISMATCH", pages())

    def q_publication(self, seq, source="APPLIED", reason="APPLIED"):
        row = publication(seq)
        row["photons"]["stats"]["acquisition_id"] = 0x51464934
        row["photons"]["stats"]["lap_buckets"] = {"60_min": dict(sample_count=800, mean_lap_ns=5141.)}
        high = dict(status="APPLIED", lap_ns=5129.125, fall_weight=.35)
        predicted = source in ("APPLIED", "INTERPOLATED", "CLAMPED", "PROVISIONAL")
        row["nor14_calibration"] = dict(sensor="q", status=reason, high1=high, q=.315, direction="ASC",
                                       policy="WELFORD_MEAN", seed=.33, fixed_ns=5130., profile="ClosedQH1FI",
                                       revision=201, fall_weight=.33 if predicted else None,
                                       lap_ns=5130. if predicted else None)
        # q can also predict .33. Only the published source identifies a fallback.
        bucket = dict(mean_lap_ns=5130.25, applied_mean_lap_ns=5130.125, applied_revision=201,
                      sample_count=51000, fixed_seconds=3)
        row["campaign"].update(campaign_id=1, lap_model="NOR14-QFI", mean_lap_ns=5130.5, start_lap_ns=5130.,
                               nor14_pin=dict(revision=201),
                               nor14_start=dict(applied_mean_lap_ns=5130.0625, fixed_seconds=1,
                                                applied_revision=201),
                               nor14_population=dict(fixed_seconds=2))
        row["lap_scatter"]["windows"]["60_min"] = dict(n=60, fixed_seconds=3)
        if source == "UNAVAILABLE":
            bucket = dict(sample_count=0, mean_lap_ns=None, fixed_seconds=0, unavailable_seconds=60)
            row["nor14_alpha"].update(status="NO_PAIRS", n=0)
        row["nor12r"]["raw_ns"] = 5141.
        row["nor12r"] = nor12r.q_result(row)
        row["nor12r"]["lap_buckets"] = {"60_min": bucket}
        self.assertEqual(row["nor12r"]["source"], source)
        return row

    def test_continuous_operating_displays_hide_evidence(self):
        row = self.q_publication(1, "INTERPOLATED", "INTERPOLATED")
        row["nor14_calibration"].update(lookup="CONTINUOUS_V1", application="APPLIED")
        row["nor14_calibration"]["high1"].update(status="PROVISIONAL", application="APPLIED")
        row["nor12r"].update(lookup="CONTINUOUS_V1", application="APPLIED", quality="BRIDGE")
        with patch.object(metrics, "_get_photons_rolling_payloads", return_value=[row]), \
                patch.object(metrics, "_get_system_snapshot", return_value={}), \
                patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")), \
                patch.object(metrics._PHOTONS_LIVE_TAP, "stale", return_value=False):
            lines = metrics.photons_detail_readout()
            self.assertEqual(metrics.advisory(row), ("green", "APPLIED"))
            self.assertNotIn("APPLIED", lines[-4])
            self.assertNotIn("HIGH1", lines[-5])
            self.assertTrue(any(s.startswith("HIGH1 ") for s in lines))
            self.assertNotRegex("\n".join(lines), r"FIXED|INTERP|CLAMP|PROV|BRIDGE")
            self.assertEqual(row["nor12r"]["source"], "INTERPOLATED")

    def test_q_canonical_races_and_layout(self):
        rows = [self.q_publication(n) for n in range(1, 25)]
        rows.append(self.q_publication(25, "FIXED", "NO_COVERAGE"))
        with patch.object(metrics, "_get_photons_rolling_payloads", return_value=rows), \
                patch.object(metrics, "_get_system_snapshot", return_value={}), \
                patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")), \
                patch.object(metrics._PHOTONS_LIVE_TAP, "stale", return_value=False):
            lines = metrics.photons_detail_readout()
            self.assertIn("NORMALIZATION: NOR14-QFI", lines[0])
            self.assertNotIn("RECOVERABLE:", lines[0])
            self.assertIn("FIXED 0.33 NO_COVERAGE", lines[0])
            self.assertEqual(lines[0].tone, "amber")
            self.assertEqual(lines[3].split()[1:5], ["5,130.000000", "---", "---", "5,130.250000"])
            column = lines[3].index("LASER DRIVE")
            for i, title in enumerate(("PAIR ACQUISITION", "THERMAL STABILITY",
                                       "POPULATION", "SCIENCE READY"), 7):
                self.assertEqual(lines[i][:column], " " * column)
                self.assertEqual(lines[i].index(title), column)
            self.assertEqual(lines[11], "")
            self.assertTrue(lines[12].startswith("TEMP "))
            self.assertIn("+0.250000", lines[-1])
            self.assertEqual(lines[-1].split()[-3:], ["1/0/0/0", "3/0/0/0", "2/0/0/0"])
            self.assertEqual(lines[-4].split(),
                             ["25", "5,130.000000", "5,142.000000", "5,105.636364", "-36.363636",
                              "0.315000", "0.330000000", "-12.000000", "+0.000000", "-12.000000",
                              "850/851", "5,141.000000"])
            header = next(s for s in lines if s.startswith("SEC "))
            end = lines[2].index("1-SEC") + len("1-SEC")
            self.assertEqual(header[:end].split(), ["SEC", "LAP"])
            self.assertTrue(header[:end].endswith("LAP"))
            self.assertEqual(lines[-4][:end], lines[3][:end])
            self.assertNotRegex(header, r"HEALTH|SOURCE|REV|NOR14|PREVIEW")
            self.assertEqual(len(header), len(lines[-4]))
            for height in range(16, len(lines)):
                visible = core._photons_visible_lines(lines, height)
                self.assertIn(header, visible)
                self.assertIn(lines[-4], visible)
                self.assertLessEqual(len(visible), height)

            self.assertNotIn("MIXED REV", lines[-1])
            rows[-1]["nor12r"]["lap_buckets"]["60_min"]["applied_revision"] = "MIXED"
            lines = metrics.photons_detail_readout()
            self.assertIn("MIXED REV 1-HOUR", lines[10])
            self.assertIn("+0.250000 MIXED REV", lines[-1])
            rows[-1]["nor12r"]["lap_buckets"]["60_min"]["applied_revision"] = 200
            rows[-1]["campaign"]["nor14_start"]["applied_revision"] = 200
            lines = metrics.photons_detail_readout()
            self.assertIn("REV != PIN 1-HOUR", lines[10])
            self.assertIn("+0.250000 REV != PIN", lines[-1])
            rows.append(self.q_publication(26, "UNAVAILABLE", "NO_PAIRS"))
            lines = metrics.photons_detail_readout()
            self.assertEqual(lines[3].split()[1:7], ["---"] * 6)
            self.assertEqual(lines[-4].split(),
                             ["26", "---", "---", "---", "---", "0.315000", "---", "---", "---", "---",
                              "0/851", "5,141.000000"])
            self.assertNotIn("+0.250000", lines[-1])
            past = dict(rows[-1].pop("campaign"), lap_model="RAW", final=True, end_lap_ns=5140.)
            with patch.object(metrics.last_lantern, "get", return_value=past):
                self.assertIn("1-HOUR RAW", metrics.photons_detail_readout()[-2])

    def test_q_calculator_uses_published_inputs_per_second(self):
        def sample(seq, q, weight, b):
            row = self.q_publication(seq)
            edge = 5142. + 4. * weight
            row["nor14_alpha"].update(fall_ns=5146., mid_ns=5144., fall_weight=weight, lap_ns=edge)
            row["nor14_calibration"].update(q=q, fall_weight=weight, b_ns=b, lap_ns=edge + b, revision=200 + seq)
            row["nor12r"] = nor12r.q_result(row)
            return row

        rows = [sample(1, .347123, .25, -.125), sample(2, .330012, 0., -.35154)]
        header, first, second = photons_alpha.table(metrics._photons_rolling_rows(rows), 14)
        self.assertEqual(" ".join(header.split()),
                         "SEC LAP RL (ns) FL (ns) D=FL-RL q wF wF*D b (ns) ADJ=wF*D+b PAIRS/IN RAW LAP")
        self.assertEqual(first.split()[1:10],
                         ["5,142.875000", "5,142.000000", "5,146.000000", "+4.000000", "0.347123",
                          "0.250000000", "+1.000000", "-0.125000", "+0.875000"])
        self.assertEqual(second.split()[1:10],
                         ["5,141.648460", "5,142.000000", "5,146.000000", "+4.000000", "0.330012",
                          "0.000000000", "+0.000000", "-0.351540", "-0.351540"])

    def test_qfi_and_original_q_have_separate_race_tables(self):
        previous = self.q_publication(1)
        previous["photons"]["stats"]["acquisition_id"] = 0x52353030
        previous["nor12r"].update(model="NOR14-Q", profile="ClosedQH1")
        previous["nor14_calibration"]["profile"] = "ClosedQH1"
        previous["campaign"]["lap_model"] = "NOR14-Q"
        current = self.q_publication(2)
        # Both acquisitions use the same Pi schema and independent revision numbers.
        for first, last in ((previous, current), (current, previous)):
            rows = metrics._photons_rolling_rows([first, last])
            header, race = photons_alpha.table(rows, 14)
            self.assertEqual(rows[0]["canonical_q"]["model"], last["nor12r"]["model"])
            self.assertEqual(race.split()[0], str(last["sequence"]))
            self.assertEqual(metrics.advisory(last), ("green", "APPLIED"))

    def test_high1_publication_uses_selected_voltage_on_metrics_and_stats(self):
        old, row = self.q_publication(1), self.q_publication(2)
        row["nor14_calibration"].update(sensor="high1", q=None, high1_mv=342.125,
                                       mode="AUTO", gate=dict(reason="LEARNING"))
        row["nor12r"].update(model="NOR14-HIGH1", high1_mv=342.125, q=None, b_ns=0., crossover=False)
        row["campaign"]["lap_model"] = "NOR14-HIGH1"
        row["photons"]["pd_out"] = dict(high1_mv=342.125)
        with patch.object(metrics, "_get_photons_rolling_payloads", return_value=[old, row]), \
                patch.object(metrics, "_get_system_snapshot", return_value={}), \
                patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")), \
                patch.object(metrics._PHOTONS_LIVE_TAP, "stale", return_value=False):
            lines = metrics.photons_detail_readout()
            self.assertIn("NORMALIZATION: NOR14-HIGH1", lines[0])
            self.assertTrue(lines[2].startswith("H1 SEC"))
            self.assertTrue(any(s.startswith("HIGH1 ") and "342.125" in s for s in lines))
            self.assertIn("HIGH1 mV", lines[-5])
            self.assertEqual(lines[-4].split()[5], "342.125")
            self.assertEqual(len(lines[-5]), len(lines[-4]))
            self.assertEqual(len(metrics._photons_rolling_rows([old, row])), 1)

        cache = unittest.mock.Mock()
        cache.age_s.side_effect = {"PHOTONS": 0, "CLOCKS": None}.get
        cache.get.return_value = row
        with patch.object(stats.last_tempest, "get", return_value=None):
            frame = stats.snapshot(cache)
            panel = json.loads(publisher.public_frame(frame))["sections"][1]
            self.assertEqual(panel["rows"][0], dict(label="NOR14-HIGH1 · REV 201",
                                                    value="342.125", unit="mV"))
            self.assertEqual(panel["rows"][2]["label"], "b")
            self.assertEqual(stats.photons_section(dict(frame, lap_crossover=True))["rows"][2]["label"],
                             "b · CROSSOVER")
            # Unusable HIGH1 keeps the raw voltage visible only as instrument telemetry.
            row["nor12r"]["high1_mv"] = None
            row["nor14_calibration"]["status"] = "ADC"
            panel = stats.photons_section(stats.snapshot(cache))
            self.assertEqual(panel["badge"], "● TRAINING · HOLD")
            self.assertEqual(panel["rows"][0]["value"], "---")

    def test_interpolated_races_keep_independent_sources(self):
        q = self.q_publication(1, "INTERPOLATED", "INTERPOLATED")
        high = self.q_publication(2, "FIXED", "NO_COVERAGE")
        high["nor14_calibration"]["high1"]["status"] = "INTERPOLATED"
        header, first, second = photons_alpha.table(metrics._photons_rolling_rows([q, high]), 14)
        self.assertNotRegex(first + second, r"APPLIED|INTERPOLATED|FIXED|NO_COVERAGE")
        self.assertEqual(len(header), len(second))
        q["lap_scatter"]["windows"]["60_min"]["interpolated_seconds"] = 12
        self.assertFalse(metrics._photons_lap_scatter_lines(q)[-3].strip())

    def test_clamped_races_keep_independent_sources_and_counts(self):
        q = self.q_publication(1, "CLAMPED", "CLAMPED")
        high = self.q_publication(2, "INTERPOLATED", "INTERPOLATED")
        high["nor14_calibration"]["high1"]["status"] = "CLAMPED"
        header, first, second = photons_alpha.table(metrics._photons_rolling_rows([q, high]), 14)
        self.assertNotRegex(first + second, r"APPLIED|CLAMPED|INTERPOLATED")
        self.assertEqual(metrics.advisory(q), ("amber", "CLAMPED"))
        q["lap_scatter"]["windows"]["60_min"].update(interpolated_seconds=7, clamped_seconds=12)
        lines = metrics._photons_lap_scatter_lines(q)
        self.assertEqual([line.strip() for line in lines[3:]], [""] * 4)

    def test_provisional_races_keep_independent_sources_and_counts(self):
        q = self.q_publication(1, "PROVISIONAL", "PROVISIONAL")
        high = self.q_publication(2)
        for row in (q, high):
            del row["campaign"]
        high["nor14_calibration"]["high1"]["status"] = "PROVISIONAL"
        header, first, second = photons_alpha.table(metrics._photons_rolling_rows([q, high]), 14)
        self.assertNotRegex(first + second, r"APPLIED|PROVISIONAL")
        self.assertEqual(metrics.advisory(q), ("amber", "PROVISIONAL"))
        q["lap_scatter"]["windows"]["60_min"].update(provisional_seconds=9)
        lines = metrics._photons_lap_scatter_lines(q)
        self.assertEqual([line.strip() for line in lines[3:]], [""] * 4)

    def test_q_campaign_columns_follow_selected_bookends(self):
        live = self.q_publication(11)
        live["nor12r"]["lap_buckets"]["60_min"].update(interpolated_seconds=7, clamped_seconds=9, provisional_seconds=2)
        live["campaign"]["nor14_population"]["clamped_seconds"] = 6
        master = dict(id=1, campaign="Night", active=True, lap_bookend_window="60_min",
                      lap_model="NOR14-QFI", seconds=10, start_lap_ns=5130., end_lap_ns=5130.125,
                      mean_lap_ns=5130.25, start_fixed=1, end_fixed=6, fixed_seconds=5, interpolated_seconds=8,
                      start_clamped=2, end_clamped=4, clamped_seconds=7, start_provisional=3)
        with patch.object(metrics, "_get_photons_rolling_payloads", return_value=[live]), \
                patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=([master], None, "NOMINAL")):
            self.assertEqual(metrics.photons_campaigns_readout()[-1].split()[-5:],
                             ["5,130.500000", "NOR14-QFI", "1/0/0/0", "3/7/9/2", "2/0/6/0"])
            live["nor12r"]["lap_buckets"]["60_min"]["applied_revision"] = 200
            self.assertIn("+0.250000 MIXED REV", metrics.photons_campaigns_readout()[-1])
            live["campaign"].update(final=True, end_lap_ns=5130.5, nor14_end=dict(fixed_seconds=4))
            self.assertEqual(metrics.photons_campaigns_readout()[-1].split()[-3:], ["1/0/0/0", "4/0/0/0", "2/0/6/0"])
            self.assertNotIn("MIXED REV", metrics.photons_campaigns_readout()[-1])
            master.update(active=False, seconds=12, revision_note="REV != PIN")
            self.assertIn("+0.125000 REV != PIN", metrics.photons_campaigns_readout()[-1])
            self.assertEqual(metrics.photons_campaigns_readout()[-1].split()[-5:],
                             ["5,130.250000", "NOR14-QFI", "1/0/2/3", "6/0/4/0", "5/8/7/0"])

    def test_stats_training_gate_is_independent_of_lap_source_and_last_campaign(self):
        row = self.q_publication(30, "FIXED", "NO_COVERAGE")
        last = row.pop("campaign")
        cal = row["nor14_calibration"]
        cal.update(mode="AUTO", gate=dict(reason="DWELL", dwell_s=80, required_s=300))
        with patch.object(stats.last_tempest, "get", return_value=None), \
                patch.object(stats.last_lantern, "get", return_value=last):
            def read(age=0):
                cache = unittest.mock.Mock()
                cache.age_s.side_effect = {"PHOTONS": age, "CLOCKS": None}.get
                cache.get.return_value = row
                frame = stats.snapshot(cache)
                model = stats.display_model(frame)
                self.assertEqual(json.loads(publisher.public_frame(frame)), model)
                _, panel, lap, _ = model["sections"]
                self.assertEqual(lap["title"], "LAST LANTERN - Night")
                return panel, lap["badge"]

            panel, norm = read()
            self.assertEqual(panel["badge"], "● TRAINING · WAIT")
            self.assertEqual(panel["rows"][0], dict(label="PARKED DWELL", value="80", unit="of 300 s"))
            self.assertEqual(norm, "NORM: ● FIXED 0.33 NO_COVERAGE")
            cal["gate"].update(reason="LEARNING", pending=True)
            panel, same_norm = read()
            self.assertEqual(norm, same_norm)
            self.assertEqual(panel["badge"], "● TRAINING · ACTIVE")
            self.assertEqual(panel["rows"][0], dict(label="q · NOR14-QFI · REV 201", value="0.315000"))
            adjustment = dict(label="RAW LAP ADJ", value="-11.000000", unit="ns")
            self.assertEqual(panel["rows"][2], adjustment)
            row["nor12r"].update(q=.329102, fall_weight=.251345, quality="REPEATED")
            self.assertEqual(read()[0]["rows"], [
                dict(label="q · NOR14-QFI · REV 201", value="0.329102"),
                dict(label="wF · REPEATED", value="0.251345"),
                adjustment])
            for b, shown in ((-.123456, "-123.46"), (.000012, "+0.01"), (0., "+0.00")):
                row["nor12r"]["b_ns"] = b
                self.assertEqual(read()[0]["rows"][2], dict(label="b", value=shown, unit="ps"))
            for delta, shown in ((-1.2345678, "-1.234568"), (1.2345678, "+1.234568"), (0., "+0.000000")):
                row["nor12r"]["adjustment_ns"] = delta
                self.assertEqual(read()[0]["rows"][-1], dict(adjustment, value=shown))
            row["nor12r"]["quality"] = "PRIVATE"
            self.assertNotIn("PRIVATE", str(read()[0]))
            cal.update(status="THRESHOLD")
            self.assertEqual(read()[0]["badge"], "● TRAINING · PARTIAL")
            for gate, reason in (("MOVING", "MOVING"), ("AWAY", "OFF SITE"), ("PAIRS", "PAIR LOSS"),
                                 ("STALE_FIX", "STALE GNSS FIX"), ("STORAGE_ERROR", "STORAGE ERROR"),
                                 ("HEALTH", "RACE HEALTH"), ("ADC", "VOLTAGE MISSING")):
                cal["gate"]["reason"] = gate
                panel, _ = read()
                self.assertEqual((panel["badge"], panel["rows"][0]["label"]), ("● TRAINING · HOLD", "q · " + reason))
            cal.update(status="FAULT", error="PRIVATE")
            self.assertEqual(read()[0]["badge"], "● TRAINING · FAULT")
            panel, norm = read(5)
            self.assertEqual((panel["badge"], norm), ("● NO FEED", "NORM: ● NO DATA"))
            self.assertEqual(panel["rows"][0]["value"], "---")

    def test_stats_frozen_campaign_reports_measurement_holds(self):
        cache = unittest.mock.Mock()
        cache.age_s.side_effect = {"PHOTONS": 0, "CLOCKS": None}.get
        with patch.object(stats.last_tempest, "get", return_value=None):
            for source, reason in (("APPLIED", "APPLIED"), ("CLAMPED", "CLAMPED"),
                                   ("INTERPOLATED", "INTERPOLATED"), ("FIXED", "WARMUP"),
                                   ("UNAVAILABLE", "NO_PAIRS")):
                row = self.q_publication(30, source, reason)
                row["nor14_calibration"].update(mode="FROZEN", gate={"reason": "SCIENCE"})
                cache.get.return_value = row
                frame = stats.snapshot(cache)
                panel = stats.photons_section(frame)
                self.assertEqual(panel, json.loads(publisher.public_frame(frame))["sections"][1])
                if source == "UNAVAILABLE":
                    self.assertEqual(panel["badge"], "● NON-TRAINING · HOLD")
                    self.assertEqual(panel["rows"][0]["label"], "q · NO PAIRS")
                    self.assertEqual(panel["rows"][-1], dict(label="RAW LAP ADJ", value="---", unit="ns"))
                else:
                    self.assertEqual(panel["badge"], "● NON-TRAINING · LIVE")
                    self.assertEqual(panel["rows"][0]["label"], "q · FROZEN · REV 201")
                badge = "● CAMPAIGN · HOLD" if source == "UNAVAILABLE" else "● CAMPAIGN · LIVE"
                for gate in ("LEARNING", "DWELL", "AWAY", "STORAGE_ERROR"):
                    current = dict(frame, photons_gate=gate)
                    self.assertEqual(json.loads(publisher.public_frame(current))["sections"][1],
                                     dict(panel, badge=badge))
            row["nor14_calibration"].update(status="FAULT", revision=None)
            self.assertEqual(stats.photons_section(stats.snapshot(cache))["badge"], "● NON-TRAINING · FAULT")
            row["nor14_calibration"]["gate"]["reason"] = "AWAY"
            self.assertEqual(stats.photons_section(stats.snapshot(cache))["badge"], "● CAMPAIGN · FAULT")

    def test_q_stats_compares_sources_and_bookends(self):
        class Cache:
            def age_s(self, topic):
                return 0 if topic == "PHOTONS" else None
            def get(self, topic):
                return self.row
        cache = Cache()
        with patch.object(stats.last_tempest, "get", return_value=None):
            for source, reason, tone in (("APPLIED", "APPLIED", "green"), ("FIXED", "WARMUP", "amber"),
                                         ("INTERPOLATED", "INTERPOLATED", "amber"),
                                         ("CLAMPED", "CLAMPED", "amber"),
                                         ("UNAVAILABLE", "NO_PAIRS", "red")):
                cache.row = self.q_publication(11, source, reason)
                result = stats.snapshot(cache)
                self.assertEqual(result["lap_model"], "NOR14-QFI")
                self.assertEqual(result["lap_source"], source)
                self.assertEqual(result["lap_reason"], reason)
                self.assertEqual(result["norm_tone"], tone)
                self.assertEqual(result["lap_revision"], 201)
                self.assertEqual(result["lap_raw_1s"], "5,141.000000")
                self.assertEqual(result["lap_high1_1s"], "5,129.125000")
                if source == "UNAVAILABLE":
                    for key in ("lap_1s", "lap_adj_1s", "lap_1h", "lap_weight"):
                        self.assertIsNone(result[key])
                    self.assertIsNone(result["lantern"]["delta"])
                    self.assertIsNone(result["lantern"]["applied_delta"])
                    continue
                self.assertEqual(result["lap_1s"], "5,130.000000")
                self.assertEqual(result["lap_adj_1s"], "-11.000000")
                self.assertEqual(result["lap_fixed_seconds"]["60_min"], 3)
                self.assertEqual(result["lantern"]["delta"], "+0.250000")
                self.assertEqual(result["lantern"]["applied_delta"], "+0.062500")
                self.assertEqual(result["lantern"]["fixed_seconds"], 2)
                self.assertIsNone(result["lantern"]["revision_note"])
                cache.row["nor12r"]["lap_buckets"]["60_min"]["applied_revision"] = "MIXED"
                self.assertEqual(stats.snapshot(cache)["lap_revision_notes"]["60_min"], "MIXED REV")
                cache.row["campaign"].update(final=True, end_lap_ns=5130.5,
                    nor14_end=dict(fixed_seconds=4, applied_mean_lap_ns=5130.25, applied_revision=201))
                final = stats.snapshot(cache)["lantern"]
                self.assertEqual(final["end_fixed_seconds"], 4)
                self.assertEqual(final["delta"], "+0.500000")
                self.assertEqual(final["applied_delta"], "+0.187500")
                for start, end, note in ((201, 200, "MIXED REV"), (200, 200, "REV != PIN"),
                                         ("MIXED", "MIXED", "MIXED REV"), (None, None, None)):
                    cache.row["campaign"]["nor14_start"]["applied_revision"] = start
                    cache.row["campaign"]["nor14_end"]["applied_revision"] = end
                    final = stats.snapshot(cache)["lantern"]
                    self.assertEqual(final["pinned_revision"], 201)
                    self.assertEqual(final["revision_note"], note)
                    self.assertEqual(final["start_applied_revision"], start)
                    self.assertEqual(final["end_applied_revision"], end)
                    self.assertEqual(final["delta"], "+0.500000")
                    self.assertIsNone(final["applied_delta"])
                cache.row["nor12"].update(status="FAULT", reason="DAC")
                self.assertEqual(stats.advisory(cache.row), ("red", "FAULT: DAC"))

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
        self.assertEqual(current.split()[-5:], ["FIXED", "NOMINAL", "0.323000", "5,130.254545", "APPLIED"])
        self.assertEqual(len(heading), len(current))
        high.update(status="ADC", fall_weight=None, lap_ns=None)
        self.assertEqual(list(photons_alpha.table(rows, 14))[-1].split()[-3:], ["---", "---", "ADC"])

    def test_q_and_high1_race_columns(self):
        row = publication(10)
        row["nor14_alpha"].update(rise_ns=5142., fall_ns=5102., fall_weight=.327, lap_ns=5128.92)
        high = dict(status="INTERPOLATED", fall_weight=.34, lap_ns=5128.4)
        row["nor14_calibration"] = dict(sensor="q", status="APPLIED", high1=high)
        header, race = photons_alpha.table(metrics._photons_rolling_rows([row]), 14)
        self.assertIn("q wF", header)
        self.assertIn("HIGH1 wF", header)
        self.assertEqual(race.split()[6:9], ["0.327000", "850/851", "APPLIED"])
        self.assertEqual(race.split()[-3:], ["0.340000", "5,128.400000", "INTERPOLATED"])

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
                self.assertIn("SCIENCE READY", lines[10])
                self.assertEqual(lines[11], "")
                self.assertTrue(lines[12].startswith("TEMP "))
                for name in ("mV / Q ", "HIGH1 ", "LOW1 ", "Q ", "BARO hPa", "GNSS "):
                    self.assertTrue(any(s.startswith(name) for s in lines))
                # 53 terminal rows, including the two reserved for the title.
                visible = core._photons_visible_lines(lines, 51)
                self.assertEqual(visible[-3:], lines[-3:])
                header = next(i for i, s in enumerate(visible) if s.startswith("SEC "))
                self.assertIn("NOR14-ALPHA", visible[header])
                self.assertEqual([int(r.split()[0]) for r in visible[header+1:-3]], list(range(55, 72)))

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
