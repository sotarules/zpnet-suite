#!/usr/bin/env python3
"""Run the firmware RAW and NOR-H family publishers on the host with C++17 and no hardware.

Run with the host Python interpreter and a C++17 compiler.
"""
import os
import re
from pathlib import Path
import subprocess
import tempfile
import unittest

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"


def firmware(seconds, hybrid, thermal=False):
    """Extract the file-local publisher and Welford code without the Teensy I/O."""
    source = (FW / "process_photons.cpp").read_text()

    def definition(start, end="\n}"):
        i = source.index(start)
        return source[i:source.index(end, i) + len(end)]

    policy = source[source.index("#define PHOTONS_STR_IMPL"):
                    source.index(";", source.index("static constexpr Double PHOTONS_SLOPE_NS_PER_MV")) + 1]
    header = re.sub(r"(?m)^#define PHOTONS_USE_Q355 [01]$",
                    f"#define PHOTONS_USE_Q355 {int(hybrid)}",
                    (FW / "process_photons.h").read_text())
    header = re.sub(r"(?m)^#define PHOTONS_USE_H10T [01]$",
                    f"#define PHOTONS_USE_H10T {int(thermal)}", header)
    return "\n".join([
        re.sub(r"(?m)^#define PHOTONS_NOR_H_SECONDS [0-9]+$",
               f"#define PHOTONS_NOR_H_SECONDS {seconds}",
               header).replace("#pragma once", ""),
        '#define FLASHMEM',
        policy,
        definition("static photons_nor_h_t g_nor_h", ";"),
        definition("static void photons_nor_h_reset("),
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
        "#if PHOTONS_USE_H10T",
        definition("struct photons_race_batch_t", "\n};"),
        definition("static photons_lap_science_snapshot_t g_photons_lap_science_state", ";"),
        definition("static photons_fragment_projection_snapshot_t g_projection_state", ";"),
        definition("static void photons_batch_add_checked("),
        definition("static FLASHMEM void photons_h10t_exclude("),
        "#endif",
        definition("struct photons_fragment_drain_result_t", "\n};"),
        definition("static FLASHMEM void photons_publish_flight_batch("),
    ])


HARNESS = r'''
#include <cassert>
#include <cstring>
#include <initializer_list>

static void publish(Double high_mv, std::initializer_list<Double> times,
                    Double shift, uint64_t expected_ns, int32_t micro_c = 30000000) {
  photons_welford_state_t raw;
  photons_welford_reset(raw);
  for (Double t : times) photons_welford_update(raw, t);

  photons_fragment_drain_result_t fragment{};
#if PHOTONS_USE_H10T
  fragment.h10t = {42U, 1000U, micro_c};
#else
  (void)micro_c;
#endif
  fragment.high1_mv = high_mv;
  fragment.low1_mv = high_mv - 135.17928_D;
  if (high_mv == 352_D) fragment.low1_mv -= 1_D;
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

  if (!PHOTONS_USE_NOR_H) {
    assert(PHOTONS_ACQUISITION_ID == 0x4E4F3131UL);
    assert(!strcmp(PHOTONS_LAP_MODEL, "RAW_FLIGHT_V1"));
    assert(!strcmp(PHOTONS_LAP_APPLICATION, "RAW_PASSTHROUGH"));
    assert(PHOTONS_REFERENCE_MV == 440_D && PHOTONS_SLOPE_NS_PER_MV == 0_D);
    publish(381_D,   {99, 100, 101},       0_D, 300);
    publish(380_D,   {100},                0_D, 400);
    publish(379.5_D, {98, 100, 102, 100}, 0_D, 800);
    const auto& w = g_lap_time_welford;
    assert(w.n == 8 && w.mean == 100_D && w.m2 == 10_D);
    assert(w.min_val == 98_D && w.max_val == 102_D);
    return 0;
  }
  if (PHOTONS_ROLLING_H) {
    constexpr unsigned width = PHOTONS_NOR_H_SECONDS;
    assert(PHOTONS_ACQUISITION_ID == EXPECTED_ID);
    assert(!strcmp(PHOTONS_LAP_MODEL, EXPECTED_MODEL));
    assert(!strcmp(PHOTONS_H_COUNT_KEY, EXPECTED_COUNT));
    assert(!strcmp(PHOTONS_H_MEAN_KEY, EXPECTED_MEAN));
    // First two cuts cancel despite different race counts. Evict the
    // first only after a full window, then verify a fresh start.
    publish(381_D, {99, 100, 101}, 0.19714_D, 301);
    publish(379_D, {100}, 0_D, 401);
    for (unsigned i = 2; i < width; ++i)
      publish(380_D, {100}, 0_D, 401 + 100*(i-1));
    assert(g_nor_h.seconds == width && g_nor_h.mv[width-1] == 381_D);
    publish(Double(381U + width), {100}, 0.19714_D, 401 + 100*(width-1));
    assert(g_nor_h.seconds == width && g_nor_h.mv[width-1] == 379_D);
    photons_nor_h_reset();
    assert(!g_nor_h.seconds && g_nor_h.mean() == 0_D);
    publish(379_D, {100}, -0.19714_D, 401 + 100*width);
    assert(g_nor_h.seconds == 1);
#if PHOTONS_USE_H10T
    photons_nor_h_reset();
    publish(350_D, {99, 100, 101}, -6.7742_D, 401 + 100*width + 280, 31000000);
    publish(370_D, {100}, -3.0828_D, 401 + 100*width + 377, 29000000);
    photons_h10t_t pd{2U, 2000U, 30234567};
    auto sample = pd.take(2U, 1000U);
    assert(sample.sequence == 2U && sample.c() == 30.234567_D && sample.age_ms == 3000U);
    assert(!pd.take(2U, 1000U).sequence);
    pd = {3U, 2001U, 0};
    assert(!pd.take(3U, 1000U).sequence && !pd.sequence);
    pd = {3U, 100U, 0};
    assert(!pd.take(4U, 1000U).sequence && !pd.sequence);
    pd = {5U, 300U, 0};
    assert(!pd.take(5U, UINT32_MAX).sequence);
    photons_race_batch_t b{2, 10, 52, 4, 6, 1, 5, 25, 5, 5, 1, 0};
    photons_h10t_exclude(b);
    assert(!b.accepted_count && !b.accepted_sum_cycles && !b.accepted_sumsq_cycles);
    assert(b.rejected_count == 3 && b.rejected_sum_cycles == 15 && b.rejected_sumsq_cycles == 77);
    assert(b.rejected_min_cycles == 4 && b.rejected_max_cycles == 6 && b.rejected_isr_delay == 1);
    assert(g_projection_state.attempt_count == 2 && g_projection_state.reject_count == 2);
    auto& r = g_photons_lap_science_state.exclusion_reasons;
    assert(r.projection_invalid == 2 && r.projection_invalid_this_fragment == 2);
#endif
    if (PHOTONS_USE_Q355) {
      photons_nor_h_reset();
      publish(345_D, {100}, -7.746526_D, 401 + 100*width + 92);
      publish(365_D, {100}, -4.9285_D, 401 + 100*width + 187);
      assert(g_nor_h.low_mean() == 219.82072_D);
      photons_nor_h_reset();
      publish(352_D, {100}, -5.79955966_D, 401 + 100*width + 281);
    }
    return 0;
  }
  assert(PHOTONS_ACQUISITION_ID == 0x4E4F5248UL);
  assert(!strcmp(PHOTONS_LAP_MODEL, "PD200T_HIGH1_LINEAR_V1"));
  assert(!strcmp(PHOTONS_LAP_APPLICATION, "UNIFORM_OFFSET_AT_FRAGMENT_DRAIN"));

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
        for seconds in (0, 1, 2, 5, 10, 15, 30):
            with self.subTest(seconds=seconds):
                self.build_and_run(seconds)

        self.build_and_run(10, True)
        self.build_and_run(10, thermal=True)

    def build_and_run(self, seconds, hybrid=False, thermal=False):
        identity = 0x4E4F4835 if seconds == 5 else int.from_bytes(f"NH{seconds:02}".encode(), "big")
        model = f"PD200T_HIGH1_MEAN{seconds}_LINEAR_V1"
        if hybrid:
            identity, model = 0x48513335, "PD200T_H10Q355_V1"
        if thermal:
            identity, model = 0x48313054, "PD200T_H10T_V1"
        expected = f"""
#define EXPECTED_ID {identity}U
#define EXPECTED_MODEL "{model}"
#define EXPECTED_COUNT "high{seconds}_seconds"
#define EXPECTED_MEAN "high{seconds}_mv"
"""
        with tempfile.TemporaryDirectory(prefix="photons-nor-h-") as temp:
            src = Path(temp) / "test.cpp"
            src.write_text(firmware(seconds, hybrid, thermal) + expected + HARNESS)
            binary = Path(temp) / "test"
            subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2",
                            "-Wall", "-Wextra", "-iquote", str(FW), str(src),
                            str(FW / "double.cpp"), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
