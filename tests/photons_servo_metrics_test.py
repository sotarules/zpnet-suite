"""zt photons_servo_metrics_test -v. Check the live PHOTONS servo tail offline."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.photons_metrics_alpha_test import publication
from zpnet.metrics import core, readout_blocks as metrics


def cut(seq, **changes):
    row = publication(seq)
    del row["nor12"]
    row["servo"] = dict(enabled=True, action="UP", status="TRACKING", reason="",
                        target_mv=420., high1_mv=419., low1_mv=254., threshold_mv=349.,
                        error_mv=1., mean_mv=419.2, step_codes=32, dac_v=1.75, next_dac_v=1.75122)
    row["servo"].update(changes)
    return row


class ServoMetrics(unittest.TestCase):
    def test_weighted_edge_times_in_both_servo_layouts(self):
        for servo_q in (True, False):
            with self.subTest(servo_q=servo_q):
                data = []
                for seq, (fall, weight) in enumerate(((5102., .3274203), (5146., .25),
                                                      (5102., 0.), (5102., None), (None, None)), 1):
                    row = cut(seq)
                    if servo_q:
                        row["servo"].update(target_q=.380, q1=.381, mean_q=.380,
                                            control_error_q=0., samples=30)
                    # RL is 5142 ns, RAW is 5141 ns. Neither b nor the RAW difference belongs in wF*D.
                    edge = row["nor14_alpha"]
                    if fall is None:
                        edge.update(status="NO_PAIRS", n=0)
                    else:
                        edge.update(fall_ns=fall, mid_ns=(5142. + fall) / 2)
                    ns = None
                    if weight is not None:
                        edge.update(fall_weight=weight, lap_ns=5142. + weight * (fall - 5142.))
                        ns = edge["lap_ns"] + .125
                    row["nor12r"].update(model="NOR14-QFI", q=.381, fall_weight=weight, b_ns=.125,
                                         lap_ns=ns, adjustment_ns=ns - 5141. if ns is not None else None)
                    data.append(row)
                header, *lines = metrics.alpha_panel.table(metrics._photons_rolling_rows(data), 14)
                self.assertIn("D=FL-RL ns", header)
                self.assertIn("wF wF*D ns", " ".join(header.split()))
                self.assertLessEqual(len(header), 190)
                self.assertTrue(all(len(line) == len(header) for line in lines))
                columns = slice(-2, None) if servo_q else slice(-3, -1)
                self.assertEqual([line.split()[columns] for line in lines], [
                    ["0.327420", "-13.096812"], ["0.250000", "+1.000000"],
                    ["0.000000", "+0.000000"], ["---", "---"], ["---", "---"]])

    def test_decisions_are_historical_and_independent_of_lap(self):
        for model in ("RAW", "NOR14-HIGH1", "NOR15"):
            data = [cut(1), cut(2, target_mv=418., error_mv=-1., action="DOWN", step_codes=-32),
                    cut(3, high1_mv=None, mean_mv=None, error_mv=None, action="HOLD",
                        reason="NO ACCEPTED LAPS", step_codes=0)]
            for row in data:
                row["nor12r"].update(model=model, fall_weight=.24)
            rows = metrics._photons_rolling_rows(data)
            header, up, down, hold = metrics.alpha_panel.table(rows, 14)
            self.assertIn("TARGET mV  HIGH1 mV", header)
            self.assertEqual(up.split()[2:11], ["420.000", "419.000", "●|", "UP", "+1.000",
                                                "419.200", "+32", "1.750000", "1.751220"])
            self.assertIn("+70.000", up)
            self.assertEqual(down.split()[2:9], ["418.000", "419.000", "|●", "DOWN", "-1.000", "419.200", "-32"])
            self.assertEqual(hold.split()[3], "---")
            self.assertNotIn("●", hold)
            self.assertIn("HOLD NO ACCEPTED LAPS", hold)
            self.assertLessEqual(len(header), 190)
            self.assertTrue(all(len(s) == len(header) for s in (up, down, hold)))

    def test_qfi_threshold_and_decision_follow_the_same_second(self):
        data = [cut(1), cut(2, threshold_mv=375.25)]
        for row in data:
            s = row["servo"]
            row["laser_dac"] = dict(threshold_mv=s["threshold_mv"])
            row["nor12r"].update(model="NOR14-QFI", source="APPLIED", fall_weight=.24,
                                 q=(s["threshold_mv"] - s["low1_mv"]) / (s["high1_mv"] - s["low1_mv"]))
        header, current = metrics.alpha_panel.table(metrics._photons_rolling_rows(data), 14)
        self.assertEqual(header.split()[-1], "Q")
        self.assertLessEqual(len(header), 190)
        self.assertEqual(len(header), len(current))
        self.assertIn("+43.750", current)
        self.assertEqual(current.split()[-1], "0.734848")
        with patch.object(metrics, "_get_photons_rolling_payloads", return_value=data), \
             patch.object(metrics, "_get_system_snapshot", return_value={}), \
             patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")), \
             patch.object(metrics._PHOTONS_LIVE_TAP, "stale", return_value=False):
            for enabled in (True, False):
                data[-1]["servo"]["enabled"] = enabled
                self.assertIn("THRESHOLD: 375.25 mV", metrics.photons_detail_readout()[0])

    def test_center_and_limits(self):
        for h, marker in ((420., "     ●     "), (413., "<    |     "), (432., "     |    >")):
            s = cut(1, high1_mv=h)["servo"]
            self.assertEqual(metrics.alpha_panel._servo_action(s)[:11], marker)

    def test_short_screen_and_off(self):
        data = [cut(i) for i in range(1, 24)]
        with patch.object(metrics, "_get_photons_rolling_payloads", return_value=data), \
             patch.object(metrics, "_get_system_snapshot", return_value={}), \
             patch.object(metrics._PHOTONS_READ_MODEL, "get", return_value=(None, None, "NOMINAL")), \
             patch.object(metrics._PHOTONS_LIVE_TAP, "stale", return_value=False) as stale:
            lines = core._photons_visible_lines(metrics.photons_detail_readout(), 16)
            self.assertIn("SERVO: ON  420 mV  TRACKING", lines[0])
            self.assertTrue(any(s.startswith("23 ") and "+32" in s for s in lines))
            data.append(cut(24, enabled=False, status="OFF"))
            lines = metrics.photons_detail_readout()
            self.assertIn("SERVO: OFF", lines[0])
            self.assertIn("NOR14-ALPHA", lines[-5])
            data[-1]["servo"].update(status="FAULT", reason="DAC")
            self.assertIn("SERVO: FAULT DAC", metrics.photons_detail_readout()[0])
            stale.return_value = True
            self.assertIn("SERVO: STALE", metrics.photons_detail_readout()[0])


if __name__ == "__main__":
    unittest.main()
