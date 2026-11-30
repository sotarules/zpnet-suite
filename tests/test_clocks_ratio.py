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

int main() {
  // A single 16-bit wrap close to a 32-bit carry must retain every high bit.
  const uint64_t before = (123ULL << 32) - 13;
  assert(clocks_ratio_extend(before, 47) == before + 60);

  clocks_campaign_ratio_t campaign{};
  clocks_ratio_sample_t pps{{12300, 45600, 78900}, 1, UINT32_MAX - 2};
  campaign.observe(pps);
  assert(campaign.totals.n == 0);
  for (uint32_t second = 1; second <= 86400; ++second) {
    const uint64_t gnss = 1000000000ULL + (second <= 7 ? 100 : 0);
    pps.sequence++;
    pps.counts.gnss_ns += gnss;
    pps.counts.ocxo1_ns += gnss + (second % 9600 == 0 ? 100 : 0);
    pps.counts.ocxo2_ns += gnss - (second % 10800 == 0 ? 100 : 0);
    // A missing consumer row still has both hardware endpoints around it.
    if (second != 123) campaign.observe(pps);
  }
  campaign.observe(pps);
  const auto day = campaign.totals;
  std::cout << day.n << ' ' << day.elapsed.gnss_ns << ' '
            << day.elapsed.ocxo1_ns << ' ' << day.elapsed.ocxo2_ns << '\n';

  // Recovery retains saved totals and the first fresh PPS only anchors the new span.
  clocks_campaign_ratio_t restored{};
  restored.totals = day;
  pps = {{100, 200, 300}, 2, 100};
  restored.observe(pps);
  assert(restored.totals.n == 86400);
  assert(restored.totals.elapsed.ocxo1_ns == day.elapsed.ocxo1_ns);
  restored.observe({{1000000100, 1000000300, 1000000200}, 2, 101});
  assert(restored.totals.n == 86401);
  assert(restored.totals.elapsed.gnss_ns == day.elapsed.gnss_ns + 1000000000ULL);
  assert(restored.totals.elapsed.ocxo1_ns == day.elapsed.ocxo1_ns + 1000000100ULL);
  assert(restored.totals.elapsed.ocxo2_ns == day.elapsed.ocxo2_ns + 999999900ULL);
  // A discontinuity with the campaign still open also skips the unmeasured span.
  restored.observe({{900, 800, 700}, 3, 150});
  assert(restored.totals.n == 86401);
  assert(restored.totals.elapsed.gnss_ns == day.elapsed.gnss_ns + 1000000000ULL);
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

    def test_campaign_raw_counts(self):
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp) / "ratio"
            subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-iquote", str(FIRMWARE),
                            "-x", "c++", "-", "-o", str(binary)], input=PROGRAM,
                           text=True, check=True)
            values = subprocess.check_output([str(binary)], text=True).split()
        raw = dict(zip(("n", "gnss_ns", "ocxo1_ns", "ocxo2_ns"), map(int, values), strict=True))
        reference = 86400 * 10**9 + 700
        self.assertEqual(tuple(raw.values()), (86400, reference, reference + 900, reference - 800))
        result = _tempest_ratio(raw)
        self.assertEqual(result["ocxo1_ppb"], 900 * 10**9 / reference)
        self.assertEqual(result["ocxo2_ppb"], -800 * 10**9 / reference)
        baseline = _tempest_ratio(dict.fromkeys(raw, 0))
        self.assertIsNone(baseline["ocxo1_ppb"])
        self.assertIsNone(baseline["ocxo2_ppb"])


if __name__ == "__main__":
    unittest.main()
