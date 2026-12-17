#!/usr/bin/env python3
"""Run the firmware RAW publisher on the host with C++17 and no hardware.

Run with the host Python interpreter and a C++17 compiler.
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
        definition("static constexpr uint32_t PHOTONS_ACQUISITION_ID =", ";"),
        definition("static constexpr const char* PHOTONS_LAP_MODEL =", ";"),
        definition("static constexpr const char* PHOTONS_LAP_APPLICATION =", ";"),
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
#include <cstring>
#include <initializer_list>

static void publish(Double high_mv, std::initializer_list<Double> times,
                    uint64_t expected_ns) {
  photons_welford_state_t raw;
  photons_welford_reset(raw);
  for (Double t : times) photons_welford_update(raw, t);

  photons_fragment_drain_result_t fragment{};
  fragment.high1_mv = high_mv;
  photons_publish_flight_batch(fragment, raw);

  const auto& flight = fragment.flight;
  assert(flight.n == times.size());
  assert(flight.mean == raw.mean);
  assert(flight.min == raw.min_val && flight.max == raw.max_val);
  assert(flight.m2 == raw.m2);
  assert(flight.stddev == photons_welford_stddev(raw));
  assert(flight.stderr_value == photons_welford_stderr(raw));
  assert(g_total_lap_gnss_ns == expected_ns);
  assert(g_photons_custody_total_lap_gnss_ns == 10000 + expected_ns);
  assert(g_photons_custody_lap_count == 100 + g_lap_time_welford.n);
}

int main() {
  // Custody may already contain laps from before a statistics reset.
  g_photons_custody_lap_count = 100;
  g_photons_custody_total_lap_gnss_ns = 10000;

  assert(PHOTONS_ACQUISITION_ID == 0x52353030UL);
  assert(!strcmp(PHOTONS_LAP_MODEL, "RAW_FLIGHT_V1"));
  assert(!strcmp(PHOTONS_LAP_APPLICATION, "RAW_PASSTHROUGH"));

  // Changing the detector level must never change a measured flight.
  publish(315_D,   {99, 100, 101},      300);
  publish(380_D,   {100},               400);
  publish(379.5_D, {98, 100, 102, 100}, 800);
  const auto& w = g_lap_time_welford;
  assert(w.n == 8 && w.mean == 100_D && w.m2 == 10_D);
  assert(w.min_val == 98_D && w.max_val == 102_D);

  // Round the fragment total only, not its individual laps.
  publish(340_D, {100.2_D, 100.3_D}, 1001);
  assert(w.n == 10 && w.mean == 100.05_D);
}
'''


class RawHostTest(unittest.TestCase):
    def test_publish_flight_batch(self):
        with tempfile.TemporaryDirectory(prefix="photons-raw-") as temp:
            src = Path(temp) / "test.cpp"
            src.write_text(firmware() + HARNESS)
            binary = Path(temp) / "test"
            subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2",
                            "-Wall", "-Wextra", "-iquote", str(FW), str(src),
                            str(FW / "double.cpp"), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
