"""Exercise the production firmware accumulator and Pi reduction on the same counts."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from zpnet.processes.clocks.core import (
    TEMPEST_PPB_START_WINDOW, _tempest_start_boundary,
    _tempest_ratio, _tempest_ratio_ppb_pair, _tempest_ratio_start_fields,
)

FIRMWARE = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"

PROGRAM = r"""
#include "clocks_ratio.h"
#include <cassert>
#include <iostream>

static void emit(const clocks_ratio_totals_t& t) {
  std::cout << t.n << ' ' << t.elapsed.gnss_ns << ' '
            << t.elapsed.ocxo1_ns << ' ' << t.elapsed.ocxo2_ns << '\n';
}

int main() {
  clocks_campaign_ratio_t campaign{};
  // The private PPS0 endpoints have different whole clocks and nonzero suffixes.
  clocks_ratio_sample_t pps{{12300, 45698, 78902}, 1, UINT32_MAX-2, UINT32_MAX, 95};
  const auto pps0 = pps;
  campaign.observe(pps);
  assert(campaign.totals.n == 0);
  for (uint32_t second = 1; second <= 86400; ++second) {
    const uint64_t gnss = 1000000000ULL + (second > 1 && second <= 8 ? 100 : 0);
    ++pps.sequence;
    ++pps.ocxo1_intervals;
    ++pps.ocxo2_intervals;
    pps.counts.gnss_ns += gnss;
    // First second crosses the 100 ns tooth in opposite directions (98->01, 02->98).
    pps.counts.ocxo1_ns += gnss + (second == 1 ? 3 : 0) + (second % 9600 == 0 ? 100 : 0);
    pps.counts.ocxo2_ns += gnss - (second == 1 ? 4 : 0) - (second % 10800 == 0 ? 100 : 0);
    // Both hardware histories cover an observer miss and a sequence rollover.
    if (second != 123) campaign.observe(pps);
    if (second == 1) {
      // An out-of-order replay must not rewind totals or the last accepted endpoint.
      campaign.observe(pps0);
      emit(campaign.totals);
    }
  }
  campaign.observe(pps);
  const auto day = campaign.totals;
  emit(day);

  // A checkpoint stores totals only. The first new endpoint anchors a fresh span.
  clocks_campaign_ratio_t restored{};
  restored.totals = day;
  pps = {{100, 198, 802}, 2, 100, 39, 52};
  restored.observe(pps);
  assert(restored.totals.n == day.n);
  restored.observe({{1000000100, 1000000201, 1000000798}, 2, 101, 40, 53});
  assert(restored.totals.n == day.n + 1);
  assert(restored.totals.elapsed.gnss_ns == day.elapsed.gnss_ns + 1000000000ULL);
  assert(restored.totals.elapsed.ocxo1_ns == day.elapsed.ocxo1_ns + 1000000003ULL);
  assert(restored.totals.elapsed.ocxo2_ns == day.elapsed.ocxo2_ns + 999999996ULL);

  // Re-anchoring after an epoch cut or an interval absent from either ledger
  // must exclude the unmeasured span from both lanes AND their common GNSS count.
  restored.observe({{900, 800, 700}, 3, 150, 10, 20});
  restored.observe({{2000000900, 2000000811, 1000000706}, 3, 152, 12, 21});
  restored.observe({{3000000900, 3000000813, 2000000705}, 3, 153, 13, 22});
  assert(restored.totals.n == day.n + 2);
  assert(restored.totals.elapsed.gnss_ns == day.elapsed.gnss_ns + 2000000000ULL);
  assert(restored.totals.elapsed.ocxo1_ns == day.elapsed.ocxo1_ns + 2000000005ULL);
  assert(restored.totals.elapsed.ocxo2_ns == day.elapsed.ocxo2_ns + 1999999995ULL);
}
"""


class TestClocksRatio(unittest.TestCase):
    def test_start_uses_private_pps_and_preserves_frozen_window(self):
        stats = {"reset_count": 2,
                 "ocxo1": {"ppb_buckets": {"60_sec": 0.0, "10_min": 5.0, "60_min": 2.0}},
                 "ocxo2": {"ppb_buckets": {"60_sec": -1.0, "10_min": 6.0, "60_min": -3.0}}}
        prior = {"sequence": 1000, "published_at_utc": "2026-12-01T01:02:03Z",
                 "gnss": {"altitude_m": 77}, "clocks": {"stats": stats}}
        checkpoint = {"reset_count": 2, "update_count": 501,
                      "recoverable": False, "second_history": []}
        first = {"sequence": 1001, "campaign": {"public_count": 1}}
        with patch("zpnet.processes.clocks.core._latest_clocks", prior):
            start = _tempest_start_boundary(first, checkpoint, TEMPEST_PPB_START_WINDOW)
            self.assertEqual(start, ({"ocxo1": 5.0, "ocxo2": 6.0}, 77, None, prior["published_at_utc"]))
            self.assertEqual(_tempest_start_boundary(first, checkpoint, "60_sec")[0], {"ocxo1": 0.0, "ocxo2": -1.0})
            historic = _tempest_start_boundary(first, checkpoint, "60_min")
            self.assertEqual(historic[0], {"ocxo1": 2.0, "ocxo2": -3.0})
            later = {"sequence": 1002, "campaign": {"public_count": 2}}
            self.assertEqual(_tempest_start_boundary(later, checkpoint, "60_sec"), (None,) * 4)
            later["campaign"]["start_after_sequence"] = 1000
            self.assertEqual(_tempest_start_boundary(later, checkpoint, TEMPEST_PPB_START_WINDOW), start)

    def test_missed_start_uses_the_matching_producer_anchor(self):
        def endpoint(seq, error=0):
            return dict(rolling_sequence=seq, interval_count=seq, reference_ns=seq * 10**9,
                        ocxo1_error_ns=error, ocxo2_error_ns=-2 * error)

        # At PPS 4030 the hour starts at the first minute endpoint at or after 430.
        checkpoint = dict(reset_count=2, update_count=4031, recoverable=True,
                          origin_valid=True, origin=endpoint(1),
                          minute_history=[endpoint(421), endpoint(481)],
                          second_history=[endpoint(3970), endpoint(4030, 3549)])
        prior = {"sequence": 4029, "clocks": {"stats": {"reset_count": 2, "update_count": 4029}}}
        first = {"sequence": 4031, "campaign": {"public_count": 1, "start_after_sequence": 4030}}
        with patch("zpnet.processes.clocks.core._latest_clocks", prior):
            self.assertEqual(_tempest_start_boundary(first, checkpoint, "60_min"),
                             ({"ocxo1": 1.0, "ocxo2": -2.0}, None, None, None))
            checkpoint["second_history"].insert(0, endpoint(3430, 2349))
            self.assertEqual(_tempest_start_boundary(first, checkpoint, TEMPEST_PPB_START_WINDOW),
                             ({"ocxo1": 2.0, "ocxo2": -4.0}, None, None, None))

    def test_handoff_preserves_reference_without_seeding_counts(self):
        elapsed = 9000 * 10**9
        final = _tempest_ratio(dict(n=9000, gnss_ns=elapsed,
                                    ocxo1_ns=elapsed - 18000, ocxo2_ns=elapsed))
        master = {"start_ratio_campaign": "Peninsula",
                  "start_ratio": final,
                  "start_ratio_ppb": _tempest_ratio_ppb_pair(final)}
        pinos = {"ratio": _tempest_ratio(dict(n=0, gnss_ns=0, ocxo1_ns=0, ocxo2_ns=0))}
        pinos.update(_tempest_ratio_start_fields(master))
        self.assertEqual(pinos["start_ratio_campaign"], "Peninsula")
        self.assertEqual(pinos["start_ratio"], final)
        self.assertEqual(pinos["start_ratio_ppb"], {"ocxo1": -2.0, "ocxo2": 0.0})
        self.assertEqual(pinos["ratio"]["n"], 0)
        self.assertIsNone(pinos["ratio"]["ocxo1_ppb"])
        pinos["ratio"] = _tempest_ratio(dict(n=1000, gnss_ns=10**12,
                                             ocxo1_ns=10**12 - 1900, ocxo2_ns=10**12 + 100))
        self.assertAlmostEqual(pinos["ratio"]["ocxo1_ppb"] - pinos["start_ratio_ppb"]["ocxo1"], 0.1)
        self.assertEqual(pinos["ratio"]["ocxo2_ppb"] - pinos["start_ratio_ppb"]["ocxo2"], 0.1)
        self.assertIsNone(_tempest_ratio_ppb_pair({"n": 0}))
        self.assertEqual(_tempest_ratio_start_fields({"ratio": final}), {})  # Older master.

    def test_campaign_list_separates_rolling_bookends_from_ratio_means(self):
        with patch("zpnet.processes.processes.PubSubTapCache.start", lambda tap: tap):
            from zpnet.metrics import readout_blocks as metrics

        elapsed = 600 * 10**9
        closed = dict(id=2, campaign="Mountain", active=False, report_present=True, pps_count=601,
                      start_ppb={"ocxo1": 0, "ocxo2": -0.25}, end_ppb={"ocxo1": -1.5, "ocxo2": -1.0},
                      ratio=_tempest_ratio(dict(n=600, gnss_ns=elapsed, ocxo1_ns=elapsed - 480,
                                                ocxo2_ns=elapsed - 360)))
        fresh = dict(id=3, campaign="Return", active=True, report_present=True, ppb_start_window="60_min",
                     ppb_bookend_window="60_min", pps_count=1,
                     start_ppb=closed["end_ppb"], end_ppb={"ocxo1": 5, "ocxo2": 0},
                     start_altitude_m=4, end_altitude_m=7,
                     ratio=_tempest_ratio(dict(n=1, gnss_ns=10**9, ocxo1_ns=10**9, ocxo2_ns=10**9)))
        with patch.object(metrics, "_get_campaign_rows", return_value=[fresh, closed]):
            lines = metrics.campaigns_readout()
        rows = [line.split() for line in lines if line.startswith(("Return", "Mountain"))]
        self.assertEqual(lines[1].split()[-6:], ["CAMP", "N", "CAMP", "PPB", "CAMP", "TAU"])
        self.assertEqual(rows[0][3:], ["1-HOUR", "-1.500000", "4", "(13)", "1-HOUR", "+5.000000", "7", "(23)",
                                       "+6.500000", "+3", "(+10)", "1", "+0.000000", "1.000000000000000"])
        self.assertEqual(rows[1][3:11], ["1-HOUR", "-1.000000", "4", "(13)", "1-HOUR", "+0.000000", "7", "(23)"])
        self.assertEqual(rows[2][3:], ["60-SEC", "+0.000000", "---", "60-SEC", "-1.500000", "---",
                                       "-1.500000", "---", "600", "-0.800000", "0.999999999200000"])
        self.assertEqual(rows[3][3:], ["60-SEC", "-0.250000", "---", "60-SEC", "-1.000000", "---",
                                       "-0.750000", "---", "600", "-0.600000", "0.999999999400000"])

    def test_campaign_phaseledger_counts(self):
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp) / "ratio"
            subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-iquote", str(FIRMWARE),
                            "-x", "c++", "-", "-o", str(binary)], input=PROGRAM,
                           text=True, check=True)
            rows = subprocess.check_output([str(binary)], text=True).splitlines()
        keys = ("n", "gnss_ns", "ocxo1_ns", "ocxo2_ns")
        first, raw = [dict(zip(keys, map(int, row.split()), strict=True)) for row in rows]
        first = _tempest_ratio(first)
        self.assertEqual(first["n"], 1)
        self.assertEqual((first["ocxo1_tau"], first["ocxo2_tau"]),
                         ("1.000000003000000", "0.999999996000000"))
        self.assertEqual(_tempest_ratio_ppb_pair(first), {"ocxo1": 3.0, "ocxo2": -4.0})
        reference = 86400 * 10**9 + 700
        self.assertEqual(tuple(raw.values()), (86400, reference, reference + 903, reference - 804))
        result = _tempest_ratio(raw)
        self.assertEqual(result["ocxo1_ppb"], 903 * 10**9 / reference)
        self.assertEqual(result["ocxo2_ppb"], -804 * 10**9 / reference)
        baseline = _tempest_ratio(dict.fromkeys(raw, 0))
        self.assertIsNone(baseline["ocxo1_ppb"])
        self.assertIsNone(baseline["ocxo2_ppb"])


if __name__ == "__main__":
    unittest.main()
