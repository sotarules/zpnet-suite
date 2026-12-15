"""H10T sends only the latest aligned BME PD sample, never a fallback."""
import unittest
from unittest.mock import patch

from zpnet.processes.photons.h10t_feed import H10TFeed, pd_arguments
from zpnet.shared.photons_voltage import H10T_SOURCE


def cut(seq=9, **pd):
    return {"sequence": seq, "context_timing": {"round_trip_ms": 9.1},
            "environment": {"pd": dict({"source": H10T_SOURCE, "status": "OK", "age_ms": 50}, **pd)},
            "photons": {"recovery": {"generation": 76},
                        "voltage_normalization": {"pd_cut_ms": 4294967290}}}


class FeedTest(unittest.TestCase):
    def test_integer_wire_values_and_age_bound(self):
        args = pd_arguments(cut(), 30.71234578)
        self.assertEqual(args, dict(seq=9, generation=76, cut_ms=4294967290,
                                    age_ms=60, micro_c=30712346))
        self.assertEqual(pd_arguments(cut(), 0)["micro_c"], 0)
        self.assertEqual(pd_arguments(cut(), -0.125)["micro_c"], -125000)

    def test_no_substitution(self):
        for temp in (None, float("nan"), 85.001, -40.01):
            self.assertIsNone(pd_arguments(cut(), temp))
        for pd in (dict(source="PI.I2C1.BME280.0x76"), dict(stale=True), dict(status="ERROR"),
                   dict(age_ms=-1), dict(age_ms=2991)):
            self.assertIsNone(pd_arguments(cut(**pd), 30.))

    def test_slow_sender_never_replays_a_backlog(self):
        with patch("threading.Thread.start"):
            feed = H10TFeed(self.send)
        feed.offer(cut(1), 30.)
        feed.offer(cut(2), 31.)
        feed.offer(cut(3), 32.)
        feed._deliver(feed.pending)
        self.assertEqual(self.request["args"]["seq"], 3)
        self.assertEqual(self.request["args"]["micro_c"], 32000000)
        self.assertEqual(self.request["command"], "H10T_PD")
        self.assertEqual(self.request["retries"], 1)
        self.assertEqual(feed.failures, 0)
        feed.offer(cut(4), None)
        self.assertIsNone(feed.pending)

    def send(self, **kwargs):
        self.request = kwargs
        return {"success": True, "payload": {"status": "h10t_pd_queued"}}
