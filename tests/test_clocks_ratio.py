"""Exercise the production firmware accumulator and Pi reduction on the same counts."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from zpnet.processes.clocks.core import _tempest_ratio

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
