"""zt photons_nor13_test -- synthetic rows through the real closure checks; no DB."""
import csv
import io
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from datetime import datetime, timedelta, timezone
from hashlib import sha256
from pathlib import Path
from statistics import fmean, stdev
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import photons_nor13 as report
from photons_nor13 import witness
from zpnet.shared.photons_voltage import FROZEN_QUADRATICS


def row(seq, status="LOCKED", *, err=0., low=225., code=None, raw=5148.):
    """A projected PHOTONS row with real integer ADC moments and RAW closure."""
    stamp = (datetime(2026, 12, 15, tzinfo=timezone.utc) + timedelta(seconds=seq)).isoformat()
    n = 880
    model = witness.NOR11_MODEL
    acquisition, source = witness.VOLTAGE_MODELS[model]
    high = 540 - low - 2*err
    pd = dict(low_acquisition="PRELAUNCH_MEDIAN3_V1")
    for key, mv in (("low", low), ("high", high)):
        total = round(mv * n / witness.ADC_SCALE_MV)
        base, rem = divmod(total, n)
        pd["low_sample_count" if key == "low" else "sample_count"] = n
        pd[key+"_sum_counts"] = total
        pd[key+"_sum_squares_counts"] = n*base**2 + rem*(2*base+1)
        pd[key+"1_mv"] = total * witness.ADC_SCALE_MV / n

    def flight(x):
        return dict(n=n, mean=x, min=x-1, max=x+1, m2=n,
                    stddev=(n/(n-1))**.5, stderr=(1/(n-1))**.5)

    fw = dict(schema=witness.FIRMWARE_SCHEMA, model_id=model, voltage_source=source,
              application=witness.voltage_application(model), adc_sample_count=n,
              high_mv=pd["high1_mv"], adjustment_ns=0., raw_flight_ns=flight(raw),
              published_flight_ns=flight(raw), **FROZEN_QUADRATICS[model])
    photons = dict(snapshot_ok=True, fragment_elapsed_ms=1000, voltage_normalization=fw,
                   stats=dict(acquisition_id=acquisition, reset_count=7, update_count=seq, lap_buckets={}),
                   pd_out=pd, race=dict(flight_ns=flight(raw)),
                   core=dict(sequence=seq, retained_count=n, retained_mean_cycles=raw*.6,
                             dwt_cycles_per_second=600_000_000))
    sensors = {k: dict(status="OK", age_ms=500, raw_temperature_c=v)
               for k, v in dict(pd=32.5, out=24., pi=31., rtd=32.).items()}
    measurement = dict(authority="TEENSY.PHOTONS", status="FIRMWARE_RAW", normalization_id=model,
                       acquisition_id=acquisition, correction_ns=0., raw_flight_ns=flight(raw),
                       normalized_flight_ns=flight(raw), thermal=dict(sensors=sensors))
    if code is None:
        code = {"LIMIT LOW": 27525, "LIMIT HIGH": 47186}.get(status, 45875)
    step = 10 if status == "TRACKING" else 0
    d = dict(schema="PI_PHOTONS_NOR12_V1", sequence=seq, enabled=True, samples=5,
             mode="rolling", status=status, reason="NOR13" if status == "FIXED" else "",
             threshold_mv=270., low5_mv=low, high5_mv=high, midpoint_mv=270-err,
             error_mv=err, target_high5_mv=540-low, step_in_window=False,
             next_code=code+step, delta_v=step*2.5/65536)
    weight = min(1., max(0., (-err-.25)/.75)) if status == "LIMIT LOW" else 0.
    adj = -weight*err
    r = dict(schema="PI_PHOTONS_NOR12R_V1", sequence=seq, k_ns_per_mv=1., weight=weight,
             raw_ns=raw, adjustment_ns=adj, lap_ns=raw+adj, lap_buckets={},
             normalized_flight_ns=flight(raw+adj))
    return dict(id=1000+2*seq, campaign="Demo", report_schema="PHOTONS_V1", sequence=seq,
                receipt=stamp, published_at_utc=stamp, code=code, photons=photons,
                normalization=dict(fw, normalization_id=model), measurement=measurement,
                nor12=d, nor12r=r, lat=34., lon=-119., alt=5., fresh=True,
                pos_mode="NAV", pressure=1014.)


class Extract(unittest.TestCase):
    def report(self, rows, *opts, fail=None):
        out, err = io.StringIO(), io.StringIO()
        with patch.object(report, "campaign_rows", return_value=iter(rows)) as read, \
                redirect_stdout(out), redirect_stderr(err):
            rc = report.main(["photons_nor13", "Demo", "--fast", *opts])
        self.assertEqual(read.call_args.args[0], "Demo")
        self.assertTrue(all(read.call_args.kwargs[k] for k in
                            ("include_nor12", "include_gnss", "include_laser_dac")))
        if fail:
            self.assertNotEqual(rc, 0)
            self.assertEqual(out.getvalue(), "")
            self.assertIn(fail, err.getvalue())
            return
        self.assertEqual(rc, 0, err.getvalue())
        self.text = out.getvalue()
        self.assertTrue(self.text.endswith("# END NOR13\n"))
        lines = [line for line in self.text.splitlines() if not line.startswith("#")]
        self.assertEqual(lines[0], report.COLUMNS)
        self.data = lines[1:]
        result = list(csv.DictReader(lines))
        for record in result:
            self.assertNotIn(None, record)
            self.assertNotIn(None, record.values())
        return result

    def test_optical_moments_before_averaging_and_linear_replay(self):
        raw = [5147.8, 5148.1, 5148.3]
        errors = [-2., 3., 1.]
        lows = [205., 202., 197.]
        rows = [row(i, "FIXED", raw=t, err=e, low=l)
                for i, (t, e, l) in enumerate(zip(raw, errors, lows), 1)]
        a, = self.report(rows)
        self.assertEqual((a["mode"], a["fixed"], a["writes"]), ("fixed", "3", "0"))
        f = [1000*e/(540-2*l-2*e) for e, l in zip(errors, lows)]
        self.assertAlmostEqual(float(a["F"]), fmean(f), places=5)
        self.assertAlmostEqual(float(a["EE"]), fmean(v*v for v in errors), places=5)
        self.assertAlmostEqual(float(a["sd"]), 1000*stdev(raw), places=2)
        self.assertAlmostEqual(float(a["raceSD"]), 1000*(880/879)**.5, places=2)
        # Recover SD of (RAW - k*F) using only the exported cross-products.
        k = 11.25  # ps per part per thousand
        variance = float(a["sd"])**2 + 1.5*(
            k*k*(float(a["FF"])-float(a["F"])**2)-2*k*float(a["yF"]))
        self.assertAlmostEqual(variance**.5, stdev(1000*x-k*z for x, z in zip(raw, f)), delta=.02)

    def test_fixed_cutover_and_signed_b(self):
        rows = [row(i, "FIXED", err=e, low=200.) for i, e in enumerate((-2., -2., 3.), 1)]
        for item in rows[1:]:
            result, d = item["nor12r"], item["nor12"]
            gain = 39.89854
            adj = -gain * d["error_mv"] / (d["high5_mv"] - d["low5_mv"])
            flight = result["normalized_flight_ns"]
            for key in ("mean", "min", "max"):
                flight[key] += adj
            result.update(schema="PI_PHOTONS_NOR13B_V1", model="NOR13-B", scale_ns=gain,
                          adjustment_ns=adj, lap_ns=flight["mean"])
        old, b = self.report(rows)
        self.assertEqual((old["pi_model"], b["pi_model"], b["n"]), ("NOR12R", "NOR13-B", "2"))
        self.assertNotEqual(old["run"], b["run"])
        self.assertAlmostEqual(float(b["adj"]), -39.89854 * float(b["F"]) / 1000, delta=1e-6)
        self.assertEqual(b["raw"], old["raw"])
        rows[-1]["nor12r"]["adjustment_ns"] *= -1
        self.report(rows, fail="NOR13-B signed adjustment")

    def test_both_limits_lock_at_floor_and_legacy_raw(self):
        rows = [row(1, "LIMIT LOW", err=-.625), row(2, code=27525),
                row(3, "LIMIT HIGH", err=5.), row(4, "FIXED")]
        rows[-1]["nor12r"] = None
        a, b, c, d = self.report(rows, "--split-limits")
        self.assertEqual((a["low"], a["raw"], a["adj"]), ("1", "5148.0", "0.3125"))
        self.assertEqual((b["low"], b["lock"], b["adj"]), ("0", "1", "0"))
        self.assertEqual((c["high"], c["adj"], c["E"]), ("1", "0", "5.0"))
        self.assertEqual(d["adj"], ".")
        self.assertEqual(a["run"], b["run"])
        self.assertEqual(d["sd"], ".")

    def test_receipt_and_next_are_distinct(self):
        rows = [row(1, "TRACKING", err=.5), row(2, "SETTLING", code=45885)]
        rows[1]["nor12"]["step_in_window"] = True
        a, b = self.report(rows, "--block", "1")
        self.assertEqual((a["cmin"], a["next"], a["writes"]), ("45875", "45885", "1"))
        self.assertEqual((b["cmin"], b["step5"], b["run"]), ("45885", "1", a["run"]))

    def test_high_drive_scatter_is_not_block_drift(self):
        rows = [row(i, "FIXED", raw=5148.+i//60) for i in range(120)]
        a, = self.report(rows, "--block", "120")
        self.assertEqual((a["gt170"], a["medSD60"]), ("120", "0"))
        self.assertGreater(float(a["sd"]), 500)
        rows[0]["code"] = rows[0]["nor12"]["next_code"] = 27525
        a, = self.report(rows[:1])
        self.assertEqual((a["gt170"], a["medSD60"]), ("0", "."))

    def test_breaks_and_tails(self):
        rows = [row(i) for i in range(1, 12) if i != 4]
        rows[1]["nor12"].update(status="WARMUP", samples=2, error_mv=None)
        rows[4]["photons"]["stats"]["reset_count"] += 1
        rows[6]["photons"]["stats"]["update_count"] += 2
        rows[8]["receipt"] = rows[7]["receipt"]
        result = self.report(rows)
        self.assertEqual([a["id0"] for a in result], [str(r["id"]) for r in rows if r is not rows[1]])
        self.assertEqual(len(set(a["run"] for a in result)), 9)
        self.assertIn("excluded=1", self.text)
        a, b, c = self.report([row(i) for i in range(1, 6)], "--block", "2")
        self.assertEqual([a["n"], b["n"], c["n"]], ["2", "2", "1"])
        self.assertEqual(a["run"], c["run"])

    def test_coverage_and_motion_without_coordinates(self):
        rows = [row(i) for i in range(1, 6)]
        rows[0]["fresh"] = False
        rows[0]["alt"] = 999
        rows[1]["pos_mode"] = "TO"
        rows[2].update(lat=34.001, alt=8.)
        for r in rows[:2]:
            r["measurement"]["thermal"]["sensors"]["out"]["age_ms"] = 3001
        rows[0]["measurement"]["thermal"]["sensors"]["pd"]["status"] = "STALE"
        a, = self.report(rows)
        self.assertEqual((a["nGPS"], a["alt"], a["dAlt"]), ("3", "6.0", "3.0"))
        self.assertAlmostEqual(float(a["box"]), 111.2)
        self.assertEqual((a["out"], a["hPa"], a["pd"]), (".", ".", "32.5"))
        self.assertNotIn("34.001", self.text)
        self.assertNotIn("-119", self.text)
        detail = self.report(rows, "--block", "1")
        self.assertEqual(detail[2]["hop"], ".")
        self.assertAlmostEqual(float(detail[3]["hop"]), 111.2)
        rows[3]["photons"]["stats"]["reset_count"] += 1
        self.assertEqual(self.report(rows, "--block", "1")[3]["hop"], ".")

    def test_range_part_integrity_and_no_partial_success(self):
        rows = [row(i) for i in range(1, report.PART_SIZE+4)]
        last, = self.report(rows, "--from-id", str(rows[1]["id"]), "--block", "1",
                            "--through-id", str(rows[-2]["id"]), "--part", "2")
        self.assertEqual(last["id0"], str(rows[-2]["id"]))
        self.assertIn("part=2/2 rows=1", self.text)
        self.assertIn(sha256(self.data[0].encode()).hexdigest()[:16], self.text)
        self.report([], fail="no usable rows")
        for section, field in (("nor12r", "adjustment_ns"), ("nor12", "error_mv"),
                               ("nor12", "delta_v"), ("nor12", "target_high5_mv")):
            broken = row(2)
            broken[section][field] += 1
            self.report([row(1), broken], "--block", "1", fail="witness failed at id=1004")
        broken = row(2)
        broken["photons"]["pd_out"]["low1_mv"] += 1.
        self.report([row(1), broken], fail="LOW1")


if __name__ == "__main__":
    unittest.main(verbosity=2)
