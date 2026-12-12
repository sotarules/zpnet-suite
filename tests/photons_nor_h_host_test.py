#!/usr/bin/env python3
"""Run the firmware NOR-H publisher on the host with C++17 and no hardware.

Run: python3 tests/photons_nor_h_host_test.py
"""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"


def firmware():
    """Extract the file-local publisher and Welford code without the Teensy I/O."""
    source = (FW / "process_photons.cpp").read_text()

    def definition(start, end="\n}"):
        i = source.index(start)
        return source[i:source.index(end, i) + len(end)]

    return "\n".join([
        '#include "process_photons.h"',
        '#define FLASHMEM',
        definition("static constexpr Double PHOTONS_NOR_H_REFERENCE_MV", ";"),
        definition("static constexpr Double PHOTONS_NOR_H_SLOPE_NS_PER_MV", ";"),
        definition("struct photons_welford_state_t", "\n};"),
        definition("static photons_welford_state_t g_lap_time_welford", ";"),
        definition("static uint64_t g_total_lap_gnss_ns", ";"),
        definition("static uint64_t g_photons_custody_lap_count", ";"),
        definition("static uint64_t g_photons_custody_total_lap_gnss_ns", ";"),
        definition("static void photons_welford_reset("),
        definition("static void photons_welford_update("),
        definition("static void photons_welford_merge_batch("),
        definition("static Double photons_welford_stddev("),
        definition("static Double photons_welford_stderr("),
        definition("static photons_fragment_welford_snapshot_t photons_welford_snapshot("),
        definition("struct photons_fragment_drain_result_t", "\n};"),
        definition("static FLASHMEM void photons_publish_flight_batch("),
    ])


HARNESS = r'''
#include <cassert>
#include <initializer_list>

static void publish(Double high_mv, std::initializer_list<Double> times,
                    Double shift, uint64_t expected_ns) {
  photons_welford_state_t raw;
  photons_welford_reset(raw);
  for (Double t : times) photons_welford_update(raw, t);

  photons_fragment_drain_result_t fragment{};
  fragment.high1_mv = high_mv;
  photons_publish_flight_batch(fragment, raw);

  const auto& before = fragment.raw_flight;
  const auto& after = fragment.published_flight;
  assert(fragment.adjustment_ns == shift);
  assert(before.n == times.size() && after.n == before.n);
  assert(before.mean == raw.mean && after.mean == raw.mean + shift);
  assert(before.min == raw.min_val && after.min == raw.min_val + shift);
  assert(before.max == raw.max_val && after.max == raw.max_val + shift);
  assert(before.m2 == raw.m2 && after.m2 == before.m2);
  assert(before.stddev == photons_welford_stddev(raw) && after.stddev == before.stddev);
  assert(before.stderr_value == photons_welford_stderr(raw) &&
         after.stderr_value == before.stderr_value);
  assert(g_total_lap_gnss_ns == expected_ns);
  assert(g_photons_custody_total_lap_gnss_ns == 10000 + expected_ns);
  assert(g_photons_custody_lap_count == 100 + g_lap_time_welford.n);
}

int main() {
  // Custody may already contain laps from before a statistics reset.
  g_photons_custody_lap_count = 100;
  g_photons_custody_total_lap_gnss_ns = 10000;

  // The three fragment totals are 300.59142, 100 and 399.60572 ns.
  // Fragment rounding gives 801 ns. Both per-lap and grand-total rounding give 800.
  publish(381_D,   {99, 100, 101},       0.19714_D, 301);
  publish(380_D,   {100},                0_D,       401);
  publish(379.5_D, {98, 100, 102, 100}, -0.09857_D, 801);

  // Moments over all eight shifted laps, including between-fragment spread.
  const auto& w = g_lap_time_welford;
  assert(w.n == 8 && w.mean == 100.0246425_D);
  assert(w.m2 == 10.15059869595_D);
  assert(w.min_val == 97.90143_D && w.max_val == 101.90143_D);
}
'''


class NorHHostTest(unittest.TestCase):
    def test_publish_flight_batch(self):
        with tempfile.TemporaryDirectory(prefix="photons-nor-h-") as temp:
            src = Path(temp) / "test.cpp"
            src.write_text(firmware() + "\n" + HARNESS)
            binary = Path(temp) / "test"
            subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2",
                            "-Wall", "-Wextra", "-iquote", str(FW), str(src),
                            str(FW / "double.cpp"), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
