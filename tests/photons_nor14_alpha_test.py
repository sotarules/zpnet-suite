"""zt photons_nor14_alpha_test — offline paired timing, ingress and live tap."""
import copy
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import queue
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests import photons_nor14, photons_nor14_alpha as tap
from tests.photons_high1_restore_test import current_row
from zpnet.processes.photons import core, nor14_alpha as alpha
from zpnet.shared.photons_voltage import QFI4_ACQUISITION_ID, RAW500_ACQUISITION_ID


def observation(seq=1, *, qfi=False):
    row = current_row(seq, 2, race_cycles=3090)
    ph = row["photons"]
    # Two pairs, one missing fall and one seed. The paired rise differs from RAW.
    ph["stats"]["acquisition_id"] = QFI4_ACQUISITION_ID if qfi else RAW500_ACQUISITION_ID
    ph["race"]["pulse_ns"] = 4000 if qfi else 500
    ph["core"]["input_count"] = 4
    ph.update(snapshot_ok=True, fragment_period_ns=1_000_000_000)
    ph["nor14"] = dict(
        population="POST_SEED_PRE_CORE", enabled=1, changes=0, input=4, n=2,
        cps=600_000_000, tx_outlier=0,
        r=6100, f2=11800, rr=3000**2 + 3100**2, ff4=6000**2 + 5800**2,
        rf2=3000*6000 + 3100*5800)
    if qfi:
        ph["nor14"].update(schema="NOR14_GPIO_FALL_IRQ_V1",
            missing_fall=1, delayed_fall=0, width_outlier=0,
            tx=4801, tx_sq=2400**2 + 2401**2,
            rx2_sq=4800**2 + 4402**2, rx2_min=4402, rx2_max=4800)
    else:
        ph["nor14"].update(schema="NOR14_GPIO_BRACKET_V1",
            low_first=0, timeout=1, wide=0, tx=601, tx_sq=300**2 + 301**2,
            rx2_sq=600**2 + 202**2, rx2_min=202, rx2_max=600,
            span=24, span_max=12, short_n=1, short_rx2=600, short_tx=300)
    row["nor12r"] = dict(raw_ns=5150., model="RAW", lap_ns=5150.)
    return row


class Alpha(unittest.TestCase):
    def test_falling_irq_uses_both_mod_references_once(self):
        ph = observation(qfi=True)["photons"]
        for w in (0., .33, .5, 1.):
            p = alpha.preview(ph, w)
            self.assertEqual((p["status"], p["n"], p["input"]), ("OK", 2, 4))
            self.assertAlmostEqual(p["rise_ns"], 3050 / .6)
            self.assertAlmostEqual(p["fall_ns"], 2950 / .6)
            self.assertAlmostEqual(p["lap_ns"], (3050 - w * 100) / .6)

    def test_qfi_rejects_wrong_source_and_loss_accounting(self):
        for section, key, value in (("race", "pulse_ns", 500),
                                    ("stats", "acquisition_id", RAW500_ACQUISITION_ID),
                                    ("nor14", "schema", alpha.BRACKET_SCHEMA)):
            ph = observation(qfi=True)["photons"]
            ph[section][key] = value
            self.assertEqual(alpha.preview(ph)["status"], "UNSUPPORTED")
        for field in ("missing_fall", "delayed_fall", "width_outlier", "tx_outlier", "f2"):
            ph = observation(qfi=True)["photons"]
            ph["nor14"][field] = 3
            self.assertEqual(alpha.preview(ph)["status"], "INCONSISTENT")
        ph = observation(qfi=True)["photons"]
        ph["nor14"].update(n=0, r=0, f2=0, missing_fall=4)
        self.assertEqual(alpha.preview(ph)["status"], "NO_PAIRS")
        ph["nor14"]["changes"] = 1
        self.assertEqual(alpha.preview(ph)["status"], "TRANSITION")

    def test_exact_paired_mean_and_weights(self):
        ph = observation()["photons"]
        original = copy.deepcopy(ph)
        ref = photons_nor14.moments(ph["nor14"])
        self.assertEqual(alpha.preview(ph)["lap_ns"], 5000.)
        for w in (0., .33, .5, 1.):
            p = alpha.preview(ph, w)
            self.assertEqual((p["status"], p["n"], p["input"]), ("OK", 2, 4))
            for k in ("rise_ns", "fall_ns", "mid_ns"):
                self.assertEqual(p[k], ref[k])
            self.assertAlmostEqual(p["lap_ns"], ref["rise_ns"] + w * ref["diff_ns"], places=10)
        self.assertEqual(ph, original)
        del ph["pd_out"]
        self.assertEqual(alpha.preview(ph)["lap_ns"], 5000.)

    def test_half_cycle_and_measured_clock(self):
        ph = observation()["photons"]
        cps = 599_997_259
        ph["core"].update(dwt_cycles_per_second=cps, input_count=1)
        ph["nor14"].update(n=1, input=1, timeout=0, r=3084, f2=6129, cps=cps)
        p = alpha.preview(ph)
        self.assertAlmostEqual(p["lap_ns"], (3084 + 3064.5) * .5e9 / cps, places=10)
        self.assertEqual(p["lap_ns"], p["mid_ns"])

    def test_no_carry_or_substitution(self):
        cases = [
            ("OFF", None), ("OFF", dict(enabled=0)), ("TRANSITION", dict(changes=1)),
            ("NO_PAIRS", dict(n=0, r=0, f2=0, timeout=4)),
            ("UNSUPPORTED", dict(schema="OLD")), ("UNSUPPORTED", dict(population="CORE")),
            ("INCONSISTENT", dict(input=3)), ("INCONSISTENT", dict(cps=1)),
            ("INCONSISTENT", dict(n=4)), ("INCONSISTENT", dict(f2=None)),
            ("INCONSISTENT", dict(r=-1)),
        ]
        for status, fields in cases:
            with self.subTest(fields=fields):
                ph = observation()["photons"]
                if fields is None:
                    del ph["nor14"]
                else:
                    ph["nor14"].update(fields)
                p = alpha.preview(ph)
                self.assertEqual(p["status"], status)
                for k in ("lap_ns", "mid_ns", "rise_ns", "fall_ns"):
                    self.assertIsNone(p[k])
        ph = observation()["photons"]
        ph["race"]["pulse_ns"] = 400
        self.assertEqual(alpha.preview(ph)["status"], "UNSUPPORTED")
        ph["race"]["pulse_changes_this_fragment"] = 1
        self.assertEqual(alpha.preview(ph)["status"], "TRANSITION")

    def test_commands(self):
        info = core.COMMANDS["NOR14_ALPHA_INFO"]
        self.assertNotIn("NOR14_ALPHA_SET", core.COMMANDS)
        with patch.object(core, "_latest_photons", None):
            self.assertIsNone(info(None)["payload"]["latest"])
            self.assertFalse(info({"x": 1})["success"])
            self.assertEqual(info({})["payload"]["seed"], .33)

    def test_ingress_and_publication(self):
        # Exercise real queueing and row creation. Bypass only unrelated
        # firmware recovery fields and checkpoint/cadence bookkeeping.
        pending = queue.Queue()
        with patch.multiple(
                core, _fragment_queue=pending, _latest_photons=None,
                _latest_fragment=None, _fragments_received=0, _fragments_queued=0,
                _latest_fragment_received_monotonic=None, _latest_fragment_received_utc=None,
                _fan_snapshot=lambda: {}, _note_ingress_queue_depth=lambda: None,
                _cadence_mark=lambda *args: None, _normalizer=core.Normalizer(),
                _validate_photons_fragment=lambda f: (f["sequence"], f["sequence"], None, f["photons"]),
                _ppb_checkpoint_runtime=None, _ppb_checkpoint_ingest=lambda stats: {}), \
                patch.object(core._laser_dac, "snapshot", return_value={}):
            first, second, third = (observation(i, qfi=True) for i in (1, 2, 3))
            del third["photons"]["nor14"]["f2"]
            core.on_photons_fragment(first)
            self.assertNotIn("_pi_alpha_fall_weight", first)
            core.on_photons_fragment(second)
            core.on_photons_fragment(third)
            for seq, w in enumerate((.33, .33, .33), 1):
                f = pending.get_nowait()
                t = f["_pi_ingress"]
                ctx = dict(environment={"pd": {}}, _pi_context_timing=dict(
                    context_at_utc=t["utc"], monotonic=t["monotonic"], round_trip_ms=1))
                row, _ = core._make_photons(f, ctx, {})
                row.update(campaign=f["campaign"], temperature_stats={}, stability={},
                           nor12r=core.nor12r.raw_result(row))
                self.assertEqual(row["nor12r"]["lap_ns"], 5150.)
                p = row["nor14_alpha"]
                self.assertEqual(p, alpha.preview(f["photons"], w))
                self.assertEqual(p["status"], "INCONSISTENT" if seq == 3 else "OK")
                self.assertEqual(core._lantern_report_from_photons(row)["nor14_alpha"], p)
                core._latest_photons = row
                info = core.COMMANDS["NOR14_ALPHA_INFO"](None)["payload"]
                self.assertEqual(info["latest_sequence"], seq)
                self.assertEqual(info["latest"], p)
                self.assertEqual(info["latest_raw_ns"], 5150.)
                self.assertEqual(info["seed"], .33)

    @staticmethod
    def watch(*rows, override=None):
        messages = [dict(type="hello"), dict(type="subscribed")]
        messages.extend(dict(type="publish", topic="PHOTONS", payload=r) for r in rows)
        buf = io.BytesIO(b"".join(json.dumps(m).encode() + b"\n" for m in messages))
        with redirect_stdout(io.StringIO()) as out, redirect_stderr(io.StringIO()):
            return tap.watch(buf, len(rows), override), out.getvalue()

    def test_dual_tap(self):
        one = observation()
        one["nor14_alpha"] = alpha.preview(one["photons"], .33)
        one["nor14_calibration"] = dict(
            session="A", profile="Trial", revision=9, sensor="pd", mode="LEARN",
            direction="COOL", temperature_c=31.625, status="NO_COVERAGE",
            high1=dict(direction="ASC", high1_mv=380.25, status="APPLIED",
                       fall_weight=.5, lap_ns=5000.))
        two = copy.deepcopy(one)
        two["sequence"] = 2
        two["nor14_calibration"]["status"] = "APPLIED"
        two["nor14_calibration"]["high1"].update(status="SENSOR", high1_mv=None,
                                                   fall_weight=None, lap_ns=None)
        code, out = self.watch(one, two)
        self.assertEqual(code, 0)
        _, header, first, second = out.splitlines()
        self.assertEqual(header.index("|"), first.index("|"))
        self.assertEqual(header.rindex("|"), second.rindex("|"))
        self.assertEqual(first.split("|")[1].split(), ["31.625", "COOL", "-", "-", "NO_COVERAGE"])
        self.assertEqual(first.split("|")[2].split(), ["380.250", "ASC", "0.500000", "5000.000000", "APPLIED"])
        self.assertIn("0.330000", second)
        self.assertEqual(second.split("|")[2].split(), ["-", "ASC", "-", "-", "SENSOR"])
        one["nor14_calibration"]["high1"]["lap_ns"] += .001
        with self.assertRaisesRegex(ValueError, "HIGH1 disagrees"):
            self.watch(one)
        _, local = self.watch(one, override=.31)
        self.assertIn("LOCAL", local)
        self.assertNotIn("HIGH1", local)

    def test_q_tap(self):
        one = observation()
        one["nor14_alpha"] = alpha.preview(one["photons"], .31)
        one["nor14_calibration"] = dict(
            session="B", profile="ClosedQ", revision=8, sensor="q", mode="LEARN",
            direction="ASC", q=.279135, status="APPLIED",
            high1=dict(direction="DESC", high1_mv=375.15, status="APPLIED",
                       fall_weight=.5, lap_ns=5000.))
        two = copy.deepcopy(one)
        two["sequence"] = 2
        two["nor14_calibration"].update(status="THRESHOLD", q=None, direction="STEADY")
        two["nor14_alpha"] = alpha.preview(two["photons"], .33)
        three = copy.deepcopy(one)
        three["sequence"] = 3
        three["nor14_calibration"]["high1"].update(status="NO_COVERAGE", fall_weight=None, lap_ns=None)
        four = copy.deepcopy(one)
        four["sequence"] = 4
        del four["nor14_calibration"]["high1"]
        code, out = self.watch(one, two, three, four)
        self.assertEqual(code, 0)
        _, header, first, second, third, fourth = out.splitlines()
        self.assertIn("q lap", header)
        self.assertNotIn("TEMP", header)
        self.assertEqual(header.rindex("|"), first.rindex("|"))
        self.assertEqual(header.rindex("|"), second.rindex("|"))
        lap = one["nor14_alpha"]["lap_ns"]
        self.assertEqual(first.split("|")[1].split(), ["0.279135", "ASC", "0.310000", f"{lap:.6f}", "APPLIED"])
        self.assertEqual(second.split("|")[1].split(), ["-", "STEADY", "-", "-", "THRESHOLD"])
        self.assertEqual(second.split("|")[2].split(), ["375.150", "DESC", "0.500000", "5000.000000", "APPLIED"])
        self.assertEqual(first.split("|")[1], third.split("|")[1])
        self.assertEqual(third.split("|")[2].split(), ["375.150", "DESC", "-", "-", "NO_COVERAGE"])
        self.assertEqual(first.split("|")[1], fourth.split("|")[1])
        self.assertIn("HIGH1 unavailable", fourth)

    def test_old_and_new_tap(self):
        watch = self.watch
        one, two = observation(), observation(2)
        two["nor14_alpha"] = alpha.preview(two["photons"], .33)
        code, output = watch(one, two)
        self.assertEqual(code, 0)
        self.assertIn("LOCAL", output)
        self.assertIn("PI", output)
        self.assertIn("5150.000000", output)
        self.assertIn("5000.000000", output)
        self.assertEqual(tap.sample(two, .5), ("LOCAL", alpha.preview(two["photons"])))
        with self.assertRaisesRegex(ValueError, "sequence gap"):
            watch(one, observation(3))
        two["nor14_alpha"]["lap_ns"] += .001
        with self.assertRaisesRegex(ValueError, "disagrees"):
            watch(two)
        del one["photons"]["nor14"]
        self.assertEqual(watch(one)[0], 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
