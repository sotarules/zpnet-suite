"""zt photons_nor14_reports_test. Synthetic read-only CLI and tap checks."""
from contextlib import redirect_stderr, redirect_stdout
import csv
from io import BytesIO, StringIO
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14 as report, photons_nor14_alpha as tap
from tests.photons_nor14_alpha_test import observation
from tests.photons_nor14_calibration_test import row as calibration_row
from zpnet.processes.photons import nor12r, nor14_alpha as alpha, nor14_calibration as cal
from zpnet.shared.photons_voltage import QFI4_ACQUISITION_ID


class Readiness(unittest.TestCase):
    def model(self, learned=(), rough=()):
        m = cal.initial("q", calibration_row(1), .33, pooled=True)
        m["revision"] = 128
        for k in learned:
            # A measured weight may happen to equal the fallback.
            m["curves"][cal.POOLED][str(k)] = dict(weight=dict(n=1, mean=.33, m2=0.))
        m["provisional"] = {str(k): dict(current_wf=.31) for k in rough}
        return m

    def test_default_range_one_read_only_snapshot(self):
        m = self.model(range(40, 121))
        m["reference"] = dict(lap_ns=5143.858576343927)
        m["curves"][cal.POOLED]["40"]["weight"]["n"] = 2
        with patch("zpnet.shared.db.open_db") as connect, patch.object(report.sd, "scan") as scan, \
                redirect_stdout(StringIO()) as out:
            db = connect.return_value.__enter__.return_value
            db.execute.return_value.fetchone.side_effect = [({"profile": "Peninsula2"},), (m,)]
            self.assertEqual(report.main(["zt", "--readiness"]), 0)
            scan.assert_not_called()
            setup, _, query = db.execute.call_args_list
            self.assertEqual(setup.args, ("SET TRANSACTION READ ONLY",))
            self.assertEqual(query.args[1], ("Peninsula2",))
        for text in ("revision 128  (latest saved)", "Baseline LAP 5143.858576344 ns",
                     "81 grid levels", "Repeat visits at 1",
                     "No FIXED fallback", "0.2000 < q <= 0.6000"):
            self.assertIn(text, out.getvalue())

    def test_bridge_between_two_covered_levels(self):
        m = self.model([50], [55])
        with patch("zpnet.shared.db.open_db") as connect, redirect_stdout(StringIO()) as out:
            db = connect.return_value.__enter__.return_value
            db.execute.return_value.fetchone.side_effect = [({"profile": "Peninsula2"},), (m,)]
            self.assertEqual(report.main(["zt", "--readiness", "--revision", "128",
                                          "--q-min", ".270", "--q-max", ".275"]), 0)
            self.assertEqual(db.execute.call_args.args[1], ("Peninsula2", 128))
        text = out.getvalue()
        self.assertIn("0.2700 <= q < 0.2750", text)
        self.assertIn("q = 0.2750", text)
        self.assertRegex(text, r"BRIDGE +1 +100\.00%")

    def test_clipped_off_grid_and_even_ties(self):
        m = self.model(rough=[56])
        ranges, counts = report.q_coverage(m, .27612, .28378)
        self.assertEqual(counts, {"PROVISIONAL": 1})
        self.assertEqual([r.label() for r in ranges],
                         ["0.27612 <= q < 0.2775", "0.2775 <= q <= 0.2825", "0.2825 < q <= 0.28378"])
        self.assertEqual([r.source for r in ranges], ["FIXED", "PROVISIONAL", "FIXED"])

    def test_precision_provisional_and_gap_limits(self):
        m = self.model([50, 51, 56, 62], [52])
        ranges, _ = report.q_coverage(m, .20, .60)
        self.assertEqual([(r.source, r.label()) for r in ranges], [
            ("FIXED", "0.2000 <= q < 0.2300"), ("CLAMPED", "0.2300 <= q < 0.2500"),
            ("APPLIED", "0.2500 <= q <= 0.2550"), ("PROVISIONAL", "0.2550 < q <= 0.2625"),
            ("INTERPOLATED", "0.2625 < q < 0.2800"), ("APPLIED", "q = 0.2800"),
            ("FIXED", "0.2800 < q < 0.3100"), ("APPLIED", "q = 0.3100"),
            ("CLAMPED", "0.3100 < q <= 0.3300"), ("FIXED", "0.3300 < q <= 0.6000")])

    def test_zero_pin_missing_revision_and_directional_history(self):
        with patch("zpnet.shared.db.open_db") as connect, redirect_stdout(StringIO()) as out:
            self.assertEqual(report.main(["zt", "--readiness", "--revision", "0"]), 0)
            connect.assert_not_called()
            self.assertIn("Baseline LAP unset", out.getvalue())
            self.assertRegex(out.getvalue(), r"PRIOR +81 +100\.00%")
            db = connect.return_value.__enter__.return_value
            for result, reason in ((None, "unknown profile or revision"),
                                   ((cal.initial("q", calibration_row(1), .33),), "pooled learning")):
                db.execute.return_value.fetchone.side_effect = [({"profile": "Peninsula1"},), result]
                with redirect_stderr(StringIO()) as err:
                    self.assertEqual(report.main(["zt", "--readiness", "--revision", "7"]), 1)
                    self.assertIn(reason, err.getvalue())

    def test_high1_uses_mv_coverage_unless_diagnostic_q_requested(self):
        m = cal.to_high1(self.model())
        m["high1"]["curves"][cal.POOLED]["350"] = dict(weight=dict(n=2, mean=.32))
        with patch.object(report, "load_coefficients", return_value=dict(m, profile="Field")):
            with redirect_stdout(StringIO()) as out:
                self.assertEqual(report.main(["zt", "--readiness"]), 0)
            self.assertIn("HIGH1 mV 320.0000 through 400.0000", out.getvalue())
            self.assertIn("Repeat visits at 1", out.getvalue())
            with redirect_stdout(StringIO()) as out:
                self.assertEqual(report.main(["zt", "--readiness", "--q-min", "0.2"]), 0)
            self.assertIn("Diagnostic coverage only", out.getvalue())
            self.assertIn("Repeat visits at 0", out.getvalue())

    def test_bad_arguments(self):
        for args in ("--q-min .2", "--status --revision 1", "--readiness --q-min nan",
                     "--readiness --q-max inf", "--readiness --q-min -.01", "--readiness --q-max 2",
                     "--readiness --mv-max 200", "--readiness --mv-min 300 --q-max .4",
                     "--readiness --q-min .6", "--readiness --q-max .1", "--readiness --revision -1",
                     "--readiness Field", "--readiness --fast", "--readiness --coefficients"):
            with self.subTest(args=args), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                report.main(["zt", *args.split()])


class Reports(unittest.TestCase):
    def test_drift_uses_elapsed_time_across_unmatched_intervals(self):
        matched = cal.Comparison()
        ref = dict(lap_ns=5130., raw_ns=5140.)
        for seq, h in ((100000, 0.), (101800, .5), (107200, 2.)):
            matched.score(ref, 5130.+.1*h, 5130.-.04*h, 5130., 5140.+h, seq)
        stats = matched.summary()
        self.assertEqual((stats["n"], stats["span_h"]), (3, 2.))
        self.assertAlmostEqual(stats["q_ps"]["slope_ps_hr"], 100.)
        self.assertAlmostEqual(stats["high1_ps"]["slope_ps_hr"], -40.)

    def test_status(self):
        def entry(mean):
            return dict(n=2, mean=mean, sd=2., slope_ps_hr=-4.5)

        scores = dict(n=2, span_h=0.5, raw_ps=entry(12.), fixed_ps=entry(3.),
                      q_ps=entry(-1.), high1_ps=entry(0.))
        gate = dict(reason="LEARNING", site="Peninsula", distance_m=3., speed_mph=.01,
                    dwell_s=300, required_s=300, pending=True)
        latest = dict(revision=10, direction="ALL", q=.275, threshold_mv=349.25, status="PROVISIONAL",
                      fall_weight=.315, lap_ns=5000., high1=dict(direction="ALL",
                      high1_mv=374., status="NO_COVERAGE"))
        p = dict(mode="AUTO", profile="ClosedQH1FI", revision=11, campaign=[None,0,None],
                 session="S", through_sequence=240, discovery_sequence=260,
                 policy="WELFORD_MEAN", seed=.33,
                 gate=gate, latest=latest, error=None, blocks=4, scored=3, comparison=scores,
                 scores=dict(alpha_ps=dict(n=3, mean=-1., sd=2.)),
                 comparison_seconds=dict(scores, q_ps=dict(entry(-1.), slope_ps_hr=6.5), span_h=1.2),
                 received_seconds=dict(APPLIED=180, INTERPOLATED=20, CLAMPED=7, PROVISIONAL=3, NO_COVERAGE=30,
                 high1=dict(APPLIED=120, INTERPOLATED=30, CLAMPED=11, PROVISIONAL=5, NO_COVERAGE=74)))
        with patch("zpnet.processes.processes.send_command", return_value=dict(success=True, payload=p)) as rpc, \
                patch.object(report.sd, "scan") as scan, redirect_stdout(StringIO()) as out:
            self.assertEqual(report.main(["zt"]), 0)
            rpc.assert_called_once_with(machine="PI", subsystem="PHOTONS", command="NOR14_CAL_INFO",
                                        retries=1, timeout_s=5)
            scan.assert_not_called()
        for field in ("WELFORD_MEAN", "seed 0.330000", "THRESHOLD 349.25 mV", "LEARNING", "300/300 s", "pending yes",
                      "revision 10", "0.315000", "NO_COVERAGE", "INTERPOLATED q 20  HIGH1 30",
                      "CLAMPED q 7  HIGH1 11", "PROVISIONAL q 3  HIGH1 5", "no coverage q 30  HIGH1 74",
                      "precision through seq 240", "Last PROVISIONAL update at seq 260",
                      "Eligible sources are APPLIED, INTERPOLATED, CLAMPED, PROVISIONAL",
                      "All scored q minutes  bias -1.00 ps  SD 2.00 ps  RMS 1.91 ps",
                      "matched 2 (50.0%)", "Received seconds 240", "1s 1.20 hours  60s 0.50 hours"):
            self.assertIn(field, out.getvalue())
        q = next(line.split() for line in out.getvalue().splitlines() if line.startswith("q_ps"))
        self.assertEqual(q[1:5], ["-1.00", "2.00", "1.73", "6.50"])
        self.assertEqual(q[-1], "-4.50")

    def test_high1_status_and_tap_show_the_applied_offset_without_low1(self):
        row = calibration_row(1, temp=26.)
        del row["photons"]["pd_out"]["low1_mv"]
        model = cal.initial("high1", row, .33, pooled=True)
        model["high1"]["offsets_ns"] = {"419": -.02, "420": -.02, "421": -.02}
        run = cal.Run("AUTO", "Field", model, row)
        run.decorate(row)
        run.latest = row["nor14_calibration"]
        run.note_coverage(run.latest)
        lap = row["nor12r"] = nor12r.q_result(row)
        reply = dict(success=True, payload=dict(run.info(), lap=lap))
        with patch("zpnet.processes.processes.send_command", return_value=reply), redirect_stdout(StringIO()) as out:
            self.assertEqual(report.live_status(), 0)
        text = out.getvalue()
        for field in ("NOR14-HIGH1", "Crossover YES", "b -20.00 ps", "q diagnostic",
                      "Received seconds 1", "PROVISIONAL q 0  HIGH1 1"):
            self.assertIn(field, text)
        stream = BytesIO(json.dumps(dict(type="publish", topic="PHOTONS", payload=row)).encode())
        with redirect_stdout(StringIO()) as out:
            self.assertEqual(tap.watch(stream, 1, None), 0)
        self.assertIn("NOR14-HIGH1 LAP", out.getvalue())
        self.assertIn("FL-RL ns", out.getvalue())
        self.assertIn("-20.00", out.getvalue())

    def test_fixed_status_and_rolling_coverage(self):
        hour = dict(applied_seconds=120, fixed_seconds=20, unavailable_seconds=4, missing_seconds=1,
                    mean_lap_ns=5130.02, applied_mean_lap_ns=5130.01, applied_revision="MIXED")
        lap = dict(sequence=500, revision=6, model="NOR14-Q", source="FIXED", reason="NO_COVERAGE",
                   lap_ns=5131., raw_ns=5142., fall_weight=.33, lap_buckets={"60_min": hour})
        result = dict(success=True, payload=dict(revision=7, lap=lap))
        with patch("zpnet.processes.processes.send_command", return_value=result), redirect_stdout(StringIO()) as out:
            self.assertEqual(report.live_status(), 0)
        for field in ("seq 500  revision 6  FIXED (NO_COVERAGE)", "wF 0.330000", "RAW 5142.000000",
                      "APPLIED 120 s  INTERPOLATED 0 s  CLAMPED 0 s  PROVISIONAL 0 s  FIXED 0.33 20 s  unavailable 4 s  missing 1 s",
                      "APPLIED only 5130.010000 ns  applied revision MIXED"):
            self.assertIn(field, out.getvalue())
        lap.update(model="NOR14-QFI", source="CLAMPED", reason="CLAMPED", fall_weight=.315)
        hour.update(interpolated_seconds=2, clamped_seconds=14, provisional_seconds=4, fixed_seconds=0)
        with patch("zpnet.processes.processes.send_command", return_value=result), redirect_stdout(StringIO()) as out:
            self.assertEqual(report.live_status(), 0)
        self.assertIn("NOR14-QFI  seq 500  revision 6  CLAMPED  wF 0.315000", out.getvalue())
        self.assertIn("INTERPOLATED 2 s  CLAMPED 14 s  PROVISIONAL 4 s  FIXED 0.33 0 s", out.getvalue())

    def test_campaign_coverage_and_csv(self):
        row = dict(id=1, ts="t", name="Test", sequence=1, campaign_id="7", reset="0", upd="1",
                   report_schema="PHOTONS_V1", snapshot="true", period="1000000000", acq=str(0x52353030),
                   model="RAW_FLIGHT_V1", adjustment="0", pi_model="NOR14-Q", pi_adjustment="-10",
                   pulse="500", changes="0", dac_state="CONFIGURED", dac="45875", dac_mode="NOR12",
                   writes="0", cadence="1000", target="4700", raw="5140", raw_n="3", high="370",
                   low="220", low_n="2", high_n="2", outside=None, altitude=None, elapsed_ms="1000",
                   edge=observation()["photons"]["nor14"], cps="600000000", inp="4", input_mean="5140",
                   lap_revision="6", lap_source="APPLIED", lap_reason="APPLIED", lap_ns="5130", lap_n="2",
                   lap_wf=".33", high1_status="APPLIED", high1_lap_ns="5131")
        fixed = dict(row, sequence=2, upd="2", lap_source="FIXED", lap_reason="WARMUP",
                     lap_ns="5129", high1_status="WARMUP", high1_lap_ns=None)
        missing = dict(fixed, sequence=3, upd="3", edge=None, lap_source="UNAVAILABLE",
                       lap_n="0", lap_ns=None, lap_reason="OFF")
        bridge = dict(row, sequence=4, upd="4", lap_source="INTERPOLATED", lap_reason="INTERPOLATED", lap_ns="5132")
        other = dict(row, sequence=5, upd="5", high1_status="INTERPOLATED", high1_lap_ns="5133")
        clamp = dict(other, sequence=6, upd="6", lap_source="CLAMPED", lap_reason="CLAMPED", lap_ns="5134")
        high = dict(row, sequence=7, upd="7", high1_status="CLAMPED", high1_lap_ns="5135")
        rows = (r for r in [row, fixed, missing, bridge, other, clamp, high])
        with patch.object(report.sd, "scan", return_value=rows), \
                redirect_stdout(StringIO()) as out, redirect_stderr(StringIO()) as err:
            self.assertEqual(report.main(["zt", "Test", "--csv"]), 0)
        decoded = list(csv.DictReader(StringIO(out.getvalue())))
        self.assertEqual([r["lap_source"] for r in decoded],
                         ["APPLIED", "FIXED", "INTERPOLATED", "APPLIED", "CLAMPED", "APPLIED"])
        self.assertEqual([r["high1_status"] for r in decoded[-2:]], ["INTERPOLATED", "CLAMPED"])
        self.assertIn("APPLIED 3  INTERPOLATED 1  CLAMPED 1  PROVISIONAL 0  FIXED 0.33 1", err.getvalue())
        self.assertIn("HIGH1 seconds  APPLIED 2  INTERPOLATED 2  CLAMPED 1", err.getvalue())
        self.assertIn("APPLIED only 5130.000000  INTERPOLATED only 5132.000000", err.getvalue())
        self.assertIn("CLAMPED only 5134.000000", err.getvalue())
        self.assertIn("Matched either CLAMPED 2 s  q 5132.000000 ns  HIGH1 5134.000000 ns", err.getvalue())
        self.assertIn("Matched either INTERPOLATED 2 s  q 5131.000000 ns  HIGH1 5132.000000 ns", err.getvalue())
        self.assertEqual(decoded[1]["raw_ns"], "5140.0")
        self.assertEqual(decoded[1]["lap_reason"], "WARMUP")
        self.assertIn("FIXED/WARMUP 1  UNAVAILABLE/OFF 1", err.getvalue())
        self.assertIn("Matched APPLIED 1 s  q 5130.000000 ns  HIGH1 5131.000000 ns  RAW 5140.000000 ns",
                      err.getvalue())
        tally = report.PublishedLaps()
        tally.observe(row)
        tally.observe(dict(fixed, lap_n="6"))
        self.assertEqual(tally.means("LAP"), "5129.250000")
        self.assertEqual(tally.means("APPLIED"), "5130.000000")

        rough = report.PublishedLaps()
        rough.observe(dict(high, lap_source="PROVISIONAL", lap_reason="PROVISIONAL"))
        rough.observe(dict(clamp, high1_status="PROVISIONAL"))
        with StringIO() as summary:
            rough.report("NOR14-QFI", 0, 6, summary)
            self.assertIn("PROVISIONAL only 5130.000000", summary.getvalue())
            self.assertIn("Matched either PROVISIONAL 2 s  q 5132.000000 ns  HIGH1 5134.000000 ns", summary.getvalue())
            self.assertIn("Matched either CLAMPED 0 s", summary.getvalue())

        # A model change must not pool equal revision numbers or invent a polling phase.
        fi = dict(row, sequence=2, upd="2", edge=observation(qfi=True)["photons"]["nor14"],
                  pi_model="NOR14-QFI", acq=str(QFI4_ACQUISITION_ID), pulse="4000", threshold_mv="349.25")
        with patch.object(report.sd, "scan", return_value=(x for x in [row, fi])), \
                redirect_stdout(StringIO()) as out, redirect_stderr(StringIO()) as err:
            self.assertEqual(report.main(["zt", "Test", "--csv"]), 0)
        legacy, irq = list(csv.DictReader(StringIO(out.getvalue())))
        self.assertNotEqual(legacy["segment"], irq["segment"])
        self.assertEqual((legacy["threshold_mv"], irq["threshold_mv"]), ("", "349.25"))
        self.assertIn("THRESHOLD 349.25 mV", err.getvalue())
        self.assertEqual((legacy["missing_fall"], irq["missing_fall"]), ("", "1"))
        self.assertEqual((irq["phase_gap_ns"], irq["bracket_ns"]), ("", ""))
        self.assertIn("Recorded NOR14-Q  #7", err.getvalue())
        self.assertIn("Recorded NOR14-QFI  #7", err.getvalue())
        self.assertIsNone(report.exclusion(dict(fi, pi_model="NOR14-HIGH1")))
        self.assertIsNotNone(report.exclusion(dict(row, pi_model="NOR14-HIGH1")))
        self.assertIsNotNone(report.exclusion(dict(fi, pulse="500")))
        self.assertIsNotNone(report.exclusion(dict(fi, pi_model="NOR14-Q")))
        with patch.object(report.sd, "scan", return_value=(x for x in [fi])), redirect_stdout(StringIO()) as out:
            self.assertEqual(report.main(["zt", "Test"]), 0)
        self.assertIn("RX interrupt widths", out.getvalue())
        self.assertNotIn("bracket", out.getvalue())
        self.assertNotIn("phase", out.getvalue())

    def test_high1_coefficients_display_cell_residuals_and_untapered_offsets(self):
        model = cal.initial("high1", calibration_row(1), .33, pooled=True)
        model["high1"]["offsets_ns"] = {"350": -.02}
        model["high1_residual_ps"] = {"350": dict(n=1, mean=21., m2=0.)}
        with redirect_stdout(StringIO()) as out:
            report.print_coefficients(cal.describe(model))
        self.assertIn("HIGH1 mV   b at FL=RL", out.getvalue())
        self.assertRegex(out.getvalue(), r"350[.]0 +-20[.]00")
        self.assertRegex(out.getvalue(), r"350[.]0 +1 +[+]21[.]00 +n/a")

    def test_published_high1_never_compares_itself_to_itself(self):
        row = dict(pi_model="NOR14-HIGH1", lap_source="APPLIED", lap_n=2, lap_ns=5140.,
                   high1_status="APPLIED", high1_lap_ns=5140., raw_n=3, raw=5150., edge=dict(n=2))
        tally = report.PublishedLaps()
        tally.observe(row)
        self.assertEqual(tally.seconds["APPLIED", "q"], 0)
        tally.observe(dict(row, q_status="CLAMPED", q_lap_ns=5141.))
        self.assertEqual(tally.means(("CLAMPED", "q")), "5141.000000")
        self.assertEqual(tally.means(("CLAMPED", "HIGH1")), "5140.000000")

    def test_qfi_live_and_noise(self):
        row = observation(qfi=True)
        msg = dict(type="publish", topic="PHOTONS_FRAGMENT", payload=row)
        with patch.object(report.socket, "socket") as socket, redirect_stdout(StringIO()) as out:
            tap = socket.return_value.__enter__.return_value
            tap.makefile.return_value = BytesIO(json.dumps(msg).encode())
            self.assertEqual(report.live(1), 0)
        for field in ("NOR14-QFI", "MOD 4000 ns", "F-R ns", "Paired 2/4",
                      "missing_fall=1", "delayed_fall=0", "width_outlier=0"):
            self.assertIn(field, out.getvalue())
        edge = row["photons"]["nor14"]
        sample = dict(report.moments(edge), campaign="Parked", campaign_id=1, pairs=2, inputs=4,
                      sequence=1, capture=edge["schema"], pulse_ns=4000)
        self.assertAlmostEqual(sample["rx_ns"] - sample["tx_ns"], sample["diff_ns"])
        with redirect_stdout(StringIO()) as noise:
            report.noise_report([sample, dict(sample, sequence=2)])
        self.assertIn("F-R_ps", noise.getvalue())
        for s in (out, noise):
            self.assertNotIn("phase", s.getvalue().lower())
            self.assertNotIn("bracket", s.getvalue().lower())
        with self.assertRaises(ValueError):
            report.moments(dict(edge, rx2_min=3598))

    def test_report_separates_estimates_from_learned_means(self):
        def node(x):
            return dict(q=x, high1_mv=x, weight=dict(n=1, mean=.3, sd=None, se=None))

        model = dict(curves=dict(ASC=[], DESC=[node(.385), node(.410), node(.440)]),
                     high1=dict(curves=dict(ASC=[node(359), node(361)], DESC=[])))
        with redirect_stdout(StringIO()) as out:
            report.print_coefficients(model)
        estimates = [s.strip() for s in out.getvalue().splitlines() if s.startswith("  INTERPOLATED")]
        self.assertEqual(len(estimates), 5)
        self.assertEqual(estimates[0], "INTERPOLATED q DESC 0.390  wF 0.300000  between 0.385 and 0.410")
        self.assertIn("HIGH1 mV ASC 360.0", estimates[-1])
        self.assertNotIn("0.415", out.getvalue())
        limits = [s.strip() for s in out.getvalue().splitlines() if s.startswith("  CLAMPED")]
        self.assertEqual(limits, ["CLAMPED q DESC below 0.385 through 0.365  wF 0.300000",
                                  "CLAMPED q DESC above 0.440 through 0.460  wF 0.300000",
                                  "CLAMPED HIGH1 mV ASC below 359.0 through 355.0  wF 0.300000",
                                  "CLAMPED HIGH1 mV ASC above 361.0 through 365.0  wF 0.300000"])

    def test_pooled_report(self):
        def node(key, value):
            return {key: value, "weight": dict(n=3, mean=.33, sd=.002, se=.001)}
        model = dict(curves={cal.POOLED: [node("q", .27), node("q", .28)]},
                     high1=dict(curves={cal.POOLED: [node("high1_mv", 370)]}))
        with redirect_stdout(StringIO()) as out:
            report.print_coefficients(model)
        text = out.getvalue()
        self.assertIn("Pooled coefficient history", text)
        self.assertIn("BRIDGE q 0.275", text)
        self.assertIn("HIGH1 mV endpoints 370.0", text)
        self.assertNotIn("ASC", text)
        self.assertNotIn("DESC", text)
        model["provisional"] = [dict(q=.275, current_wf=.315, last_sequence=777)]
        model["high1"]["provisional"] = [dict(high1_mv=371., current_wf=.313, last_sequence=780)]
        with redirect_stdout(StringIO()) as out:
            report.print_coefficients(model)
        updated = out.getvalue()
        self.assertIn("PROVISIONAL levels  q 1  HIGH1 1", updated)
        self.assertIn("Continuous lookup blends adjacent observations", updated)
        self.assertIn("PROVISIONAL q 0.275  wF 0.315000  visits 0  SD n/a  SE n/a  seq 777", updated)
        self.assertIn("PROVISIONAL HIGH1 mV 371.0  wF 0.313000  visits 0  SD n/a  SE n/a  seq 780", updated)
        self.assertNotIn("BRIDGE q 0.275", updated)
        for line in text.splitlines():
            if line.startswith(("q ", "HIGH1 mV ")):
                self.assertIn(line, updated)

    def test_prior_mean_quality(self):
        def node(q, n, bias, sd):
            return dict(q=q, weight=dict(n=n+1, sd=.003, se=.002),
                        mean_error_ps=dict(n=n, mean=bias, sd=sd))

        model = dict(curves=dict(ASC=[node(.27, 1, -3., None), node(.28, 2, 1., 2.)], DESC=[]),
                     high1=dict(curves=dict(ASC=[], DESC=[])))
        with redirect_stdout(StringIO()) as out:
            report.print_quality(model)
        cells = next(line.split() for line in out.getvalue().splitlines() if line.startswith("q "))
        # One hole between nodes. RMS = sqrt((9 + 2*1 + 4)/3).
        self.assertEqual(cells, ["q","ASC","0.270","0.280","1","2","2","5",
                                 "0.003000","0.002000","3","2.24"])

    def test_frozen_status(self):
        p = dict(mode="FROZEN", campaign=["Field",12,"start"], profile="ClosedQH1", revision=8,
                 session="S", received_seconds=dict(high1={}), blocks=0)
        with patch("zpnet.processes.processes.send_command", return_value=dict(success=True,payload=p)), \
                redirect_stdout(StringIO()) as out:
            self.assertEqual(report.main(["zt", "--status"]), 0)
        self.assertIn("revision 8  Field  FROZEN", out.getvalue())
        self.assertIn("pinned revision", out.getvalue())
        self.assertNotIn("Received seconds", out.getvalue())

    def test_frozen_status_separates_background_learning(self):
        p = dict(mode="FROZEN", campaign=["Field", 12, "start"], profile="Peninsula1", revision=8,
                 gate=dict(site="Peninsula", dwell_s=300, required_s=300, pending=False),
                 background=dict(profile="Peninsula2", revision=12, session="S", segment=1))
        for reason, error in (("LEARNING", None), ("STORAGE_ERROR", "write failed")):
            p["gate"].update(reason=reason)
            p["background"].update(error=error)
            with patch("zpnet.processes.processes.send_command", return_value=dict(success=True, payload=p)), \
                    redirect_stdout(StringIO()) as out:
                self.assertEqual(report.live_status(), 0)
            text = out.getvalue()
            self.assertIn("Peninsula1  revision 8  Field  FROZEN", text)
            self.assertIn("Background AUTO  Peninsula2  revision 12", text)
            self.assertIn("Learning gate  " + reason, text)
            self.assertNotIn("paused", text)
            if error:
                self.assertIn("AUTO error  write failed", text)

    def test_status_errors_and_options(self):
        with patch("zpnet.processes.processes.send_command",
                   return_value=dict(success=False, message="offline")), redirect_stderr(StringIO()) as err:
            self.assertEqual(report.main(["zt", "--status"]), 1)
            self.assertIn("offline", err.getvalue())
        reply = dict(success=True, payload=dict(site_error="Ambiguous location"))
        with patch("zpnet.processes.processes.send_command", return_value=reply), redirect_stdout(StringIO()) as out:
            self.assertEqual(report.main(["zt", "--status"]), 1)
            self.assertIn("Ambiguous location", out.getvalue())
        for args in (["name"], ["--coefficients"], ["--fast"], ["--seq-end","50"]):
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                report.main(["zt", "--status"] + args)

    def test_science_tap(self):
        row = observation()
        row["nor14_alpha"] = alpha.preview(row["photons"], .31)
        row["nor14_calibration"] = dict(mode="FROZEN", sensor="q", session="S", profile="ClosedQH1",
            revision=5, direction="ASC", q=.275, status="APPLIED", gate=dict(reason="SCIENCE"),
            high1=dict(direction="DESC", high1_mv=370., status="NO_COVERAGE"))
        stream = BytesIO(json.dumps(dict(type="publish", topic="PHOTONS", payload=row)).encode())
        with redirect_stdout(StringIO()) as out:
            self.assertEqual(tap.watch(stream, 1, None), 0)
        self.assertIn("0.310000", out.getvalue())
        self.assertIn("NO_COVERAGE", out.getvalue())
        self.assertIn("SCIENCE", out.getvalue())
        fault = row["nor14_calibration"]
        del fault["session"]
        fault.update(revision=None, status="FAULT", error="Unavailable campaign pin")
        stream = BytesIO(json.dumps(dict(type="publish", topic="PHOTONS", payload=row)).encode())
        with redirect_stdout(StringIO()) as out:
            self.assertEqual(tap.watch(stream, 1, None), 0)
        self.assertIn("Unavailable campaign pin", out.getvalue())

    def test_canonical_tap(self):
        def message(seq, source, reason):
            row = observation(seq, qfi=True)
            if source == "UNAVAILABLE":
                del row["photons"]["nor14"]
            p = row["nor14_alpha"] = alpha.preview(row["photons"], .33)
            row["nor14_calibration"] = dict(mode="AUTO", sensor="q", session="S", profile="ClosedQH1FI",
                                           revision=5, direction="ASC", q=.275, status=reason,
                                           policy="WELFORD_MEAN", fall_weight=.33, seed=.33,
                                           lap_ns=p["lap_ns"], fixed_ns=p["lap_ns"])
            row["nor12r"] = nor12r.q_result(row)
            self.assertEqual(row["nor12r"]["source"], source)
            return dict(type="publish", topic="PHOTONS", payload=row)

        rows = [message(1, "APPLIED", "APPLIED"), message(2, "FIXED", "NO_DIRECTION"),
                message(3, "UNAVAILABLE", "OFF"), message(4, "INTERPOLATED", "INTERPOLATED"),
                message(5, "CLAMPED", "CLAMPED"), message(6, "PROVISIONAL", "PROVISIONAL")]
        for msg in rows[-3:]:
            row = msg["payload"]
            row["nor14_calibration"]["high1"] = dict(direction="DESC", high1_mv=370.,
                status=row["nor12r"]["source"], fall_weight=.31, lap_ns=alpha.preview(row["photons"], .31)["lap_ns"])
        with redirect_stdout(StringIO()) as out:
            stream = BytesIO(b"".join((json.dumps(row)+"\n").encode() for row in rows))
            self.assertEqual(tap.watch(stream, len(rows), None), 0)
        _, header, applied, fixed, unavailable, bridge, clamp, rough = out.getvalue().splitlines()
        for line, msg in zip((bridge, clamp, rough), rows[-3:]):
            row = msg["payload"]
            self.assertEqual(line.count(row["nor12r"]["source"]), 2)
            self.assertIn("0.330000", line)
            self.assertIn("0.310000", line)
            row["nor14_calibration"]["high1"]["lap_ns"] += 1
            with self.assertRaisesRegex(ValueError, "HIGH1 disagrees"):
                tap.sample(row, None)
        self.assertIn("NOR14-QFI LAP", header)
        self.assertIn("APPLIED", applied)
        self.assertIn("0.330000", fixed)
        self.assertIn("FIXED/NO_DIRECTION", fixed)
        self.assertIn("UNAVAILABLE/OFF", unavailable)
        self.assertEqual(header.rindex("|"), unavailable.rindex("|"))
        row = rows[1]["payload"]
        row["nor12r"]["lap_ns"] = row["nor12r"]["raw_ns"]
        with self.assertRaisesRegex(ValueError, "NOR14-QFI disagrees"):
            tap.sample(row, None)


if __name__ == "__main__":
    unittest.main(verbosity=2)
