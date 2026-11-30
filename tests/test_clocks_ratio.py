"""Exercise the production firmware accumulator and Pi reduction on the same counts."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from zpnet.processes.clocks.core import (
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

    def test_closed_campaign_displays_both_ratio_bookends(self):
        with patch("zpnet.processes.processes.PubSubTapCache.start", lambda tap: tap):
            from zpnet.metrics import readout_blocks as metrics

        def counts(n, excess):
            ref = n * 10**9
            return _tempest_ratio(dict(n=n, gnss_ns=ref, ocxo1_ns=ref + excess,
                                       ocxo2_ns=ref - excess))

        closed = dict(id=2, campaign="Ratio2", active=False, report_present=True,
                      pps_count=2001, start_ratio=counts(1000, 100), ratio=counts(2000, 400))
        fresh = dict(id=3, campaign="Ratio3", active=True, report_present=True,
                     pps_count=1, start_ratio=closed["ratio"], ratio=counts(0, 0))
        with patch.object(metrics, "_get_campaign_rows", return_value=[fresh, closed]):
            lines = metrics.campaigns_readout()
        rows = [line.split() for line in lines if line.startswith("Ratio")]
        self.assertEqual(rows[2][3:10], ["1.000000000100000", "+0.100000", "1,000", "---",
                                         "1.000000000200000", "+0.200000", "2,000"])
        self.assertEqual(rows[3][3:10], ["0.999999999900000", "-0.100000", "1,000", "---",
                                         "0.999999999800000", "-0.200000", "2,000"])
        self.assertEqual(rows[0][3:6], rows[2][7:10])
        self.assertEqual(rows[0][7:10], ["---", "---", "0"])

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
