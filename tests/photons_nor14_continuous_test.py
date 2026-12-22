"""Offline checks for continuous fits and out-of-sample scoring."""
import copy
import json
from pathlib import Path
import sys
import unittest

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

if __package__:
    from .photons_nor14_continuous import replay
else:
    from photons_nor14_continuous import replay
from zpnet.processes.photons import nor14_calibration as cal
from zpnet.processes.photons.nor14_history import Sample
from zpnet.shared.nor14_grid import Surface, observe, rating


def fresh():
    return dict(seed=.33, reference=dict(lap_ns=100.), curves={"ALL": {}},
                high1=dict(curves={"ALL": {}}))


def batch(q=.33, rise=99.9, fall=100.4, high=370.):
    return [(q, rise, fall, None, None, None, high, None)] * 10


def archive(n):
    for i in range(1, n+1):
        if i <= 120:
            yield Sample(i, i, "A", 1, .25, 96.7, 106.7, 380.)
        else:
            yield Sample(i, i, "A", 1, .33, 99.9, 100.4, 370.)


class ContinuousTest(unittest.TestCase):
    def test_legacy_prior_restart_and_reversed_edges(self):
        m = fresh()
        m["provisional"] = {"66": dict(current_wf=.7, last_sequence=10)}
        cal.Continuous().observe(m, (1, 20), batch())
        m = json.loads(json.dumps(m))
        cal.Continuous().observe(m, (1, 30), batch(rise=100.1, fall=99.6))
        for part, key, prior in ((m, "66", .7), (m["high1"], "370", .33)):
            v = part["provisional"][key]
            self.assertEqual((v["seconds"], rating(v)), (20, "WEAK"))
            self.assertAlmostEqual(v["current_wf"], (10 * prior + 1) / 15)
            self.assertFalse(part["curves"]["ALL"])
        cal.Continuous().observe(m, (1, 40), batch(q=None, rise=99., fall=101.))
        self.assertEqual(m["provisional"]["66"]["seconds"], 20)
        self.assertEqual(rating(m["high1"]["provisional"]["370"]), "DIRECT")

    def test_bounds_do_not_destroy_sums_or_change_precision(self):
        m = fresh()
        self.assertFalse(observe(m, "66", .33, 100., 99., 99., 1))
        self.assertNotIn("provisional", m)
        observe(m, "66", .33, 100., 80., 82., 2)
        self.assertEqual(m["provisional"]["66"]["current_wf"], 1.)
        observe(m, "66", .33, 100., 120., 122., 3)
        self.assertAlmostEqual(m["provisional"]["66"]["current_wf"], 3.3/18)
        m["curves"]["ALL"]["65"] = dict(weight=dict(n=7, mean=.2, m2=.003))
        snapshot = copy.deepcopy(m)
        self.assertFalse(observe(m, "65", .33, 100., 99., 102., 4))
        self.assertEqual(m, snapshot)

    def test_endpoint_only_four_step_halfway(self):
        curve = Surface({"10": dict(weight=dict(n=20, mean=.1))},
                        {"10": dict(current_wf=.9), "14": dict(current_wf=.5),
                         "15": dict(current_wf=.7)}, .33)
        center = curve.center()
        self.assertEqual(center, .5)
        for x, expected in ((6, .3), (19, .6)):
            w, source, grade = curve.at(x, endpoint_median=center)
            self.assertAlmostEqual(w, expected)
            self.assertEqual((source, grade), ("CLAMPED", "ENDPOINT"))
        for x in (10, 11, 14, 14.5, 15, 15.5):
            self.assertEqual(curve.at(x), curve.at(x, endpoint_median=center))
        self.assertEqual(Surface({}, {}, .33).at(42, endpoint_median=.7),
                         (.33, "PROVISIONAL", "PRIOR"))

    def test_complete_grids_never_create_visits(self):
        for keys, domain in (((64, 70), 200), ((362, 368), 3300)):
            a, b = keys
            m = fresh()
            m["curves"]["ALL"][str(a)] = dict(weight=dict(n=1, mean=.1))
            m["provisional"] = {str(b): dict(current_wf=.7)}
            before = copy.deepcopy(m)
            curve = Surface.stored(m, .33)
            self.assertAlmostEqual(curve.at(a + 3)[0], .4)
            for k in range(2*domain + 1):
                w, source, _ = curve.at(k/2)
                self.assertTrue(0 <= w <= 1)
                self.assertNotIn(source, ("FIXED", "NO_COVERAGE"))
            self.assertEqual(m, before)

    def test_causal_replay_and_freeze(self):
        m = fresh()
        m["provisional"] = {"66": dict(current_wf=.99)}
        before = copy.deepcopy(m)
        for freeze in (None, 120):
            scores, counts = replay(archive(220), m, freeze)
            self.assertEqual(counts["rows"], 220)
            for axis in ("q", "HIGH1"):
                old = scores[axis, "old gap", "previous"]
                new = scores[axis, "old gap", "continuous"]
                self.assertEqual((old["n"], new["n"]), (100, 100))
                self.assertAlmostEqual(old["mean"], 65.)
                if freeze:
                    self.assertAlmostEqual(new["mean"], old["mean"])
                else:
                    # A 10-second batch can first affect the 71st new prediction.
                    self.assertEqual(counts[axis, "ENDPOINT"], 70)
                    self.assertLess(new["mean"], old["mean"])
        self.assertEqual(m, before)

    def test_gap_discards_unreleased_seconds(self):
        rows = list(archive(189))
        rows.extend(s._replace(session="B") for s in list(archive(170))[120:])
        scores, _ = replay(rows, fresh())
        self.assertAlmostEqual(scores["q", "all", "continuous"]["mean"], 65.)


if __name__ == "__main__":
    unittest.main(verbosity=2)
