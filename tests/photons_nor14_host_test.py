#!/usr/bin/env python3
"""zt photons_nor14_host_test — run production NOR14 capture and pair accounting.

Only the DWT clock and GPIO2 level are simulated. This exercises the software
bracket and exact moments. Physical latency and polling granularity need a scope.
"""
import os
from pathlib import Path
import subprocess
import tempfile

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"

HARNESS = r'''
#include <cassert>
#include "photons_nor14.h"

using Result = nor14_result_t;

// Start partway through the ISR. Each GPIO read advances the simulated DWT.
// A LOW after highs reads is followed by HIGH again to catch accidental rearming.
static nor14_tail_t probe(uint32_t entry, uint32_t elapsed, uint32_t read_cycles,
                          uint32_t highs, uint32_t expected_reads) {
  uint32_t reads = 0;
  auto clock = [&]() { return entry + elapsed; };
  auto pin = [&]() {
    assert(reads < expected_reads);
    elapsed += read_cycles;
    return reads++ != highs;
  };
  const auto tail = nor14_observe(entry, clock, pin);
  assert(reads == expected_reads);
  return tail;
}

static void capture() {
  // Last HIGH starts at +253. The DWT wraps before the first LOW finishes.
  const auto a = probe(0xffffff00U, 245, 8, 2, 3);
  assert(a.result == Result::BRACKET && a.before_high == 253 && a.after_low == 269);
  const auto b = probe(0xffffff00U, 248, 8, 2, 3);
  assert(b.result == Result::BRACKET && b.before_high == 256 && b.after_low == 272);
  assert(probe(0, 60, 8, 0, 1).result == Result::LOW_FIRST);
  assert(probe(0, NOR14_LIMIT, 8, 0, 0).result == Result::TIMEOUT);
  assert(probe(0xffffff00U, NOR14_LIMIT - 24, 8, UINT32_MAX, 3).result == Result::TIMEOUT);
  // A LOW read ending exactly on the deadline is admissible. One tick later is late.
  const auto end = probe(7, NOR14_LIMIT - 16, 8, 1, 2);
  assert(end.result == Result::BRACKET && end.after_low == NOR14_LIMIT);
  assert(probe(7, NOR14_LIMIT - 15, 8, 1, 2).result == Result::TIMEOUT);
}

static void exclusions() {
  photons_nor14_t p{};
  p.observe(3084, 300, {}); // OFF, including synthetic injection
  p.observe(3084, 300, probe(90, 75, 8, 0, 1));
  p.observe(3084, 300, probe(90, NOR14_LIMIT - 8, 8, UINT32_MAX, 1));
  p.observe(3084, 300, {Result::BRACKET, 200, 200 + NOR14_MAX_SPAN + 1});
  const nor14_tail_t good{Result::BRACKET, 200, 200 + NOR14_MAX_SPAN};
  p.observe(3084, 299, good);
  p.observe(3084, 365, good);
  p.observe(300, 300, good);
  p.observe(299, 300, good);
  assert(p.low_first == 1 && p.timeout == 1 && p.wide == 1 && p.tx_outlier == 4);
  assert(!p.n && !p.r && !p.f2 && !p.rr && !p.ff4 && !p.rf2);
  assert(!p.tx && !p.tx_sq && !p.rx2_sq && !p.span && !p.rx2_min && !p.rx2_max);
  assert(p.span_max == NOR14_MAX_SPAN + 1);
  p.observe(3084, 300, good);
  assert(p.n == 1 && p.span == NOR14_MAX_SPAN && p.span_max == NOR14_MAX_SPAN + 1);
}

static void pairs() {
  // The synthetic falling endpoint has a fixed -29.5 cycle offset from R.
  // Vary the transmitted width, then move the endpoints in opposite directions
  // or together. The midpoint retains quarter cycles, including the fixed offset.
  struct Shot {
    uint32_t rise, tx;
    uint16_t high, low;
    uint32_t fall2, mid4;
  };
  const Shot shots[] = {
    {3084, 300, 262, 279, 6109, 12277}, // reference
    {3084, 320, 279, 302, 6109, 12277}, // TX +20 only
    {3090, 312, 263, 278, 6097, 12277}, // R +6, F -6
    {3087, 364, 325, 344, 6115, 12289}, // R +3, F +3
  };
  photons_nor14_t p{};
  uint64_t r = 0, f2 = 0, rr = 0, ff4 = 0, rf2 = 0, tx = 0, tx_sq = 0, rx2_sq = 0;
  for (auto s : shots) {
    p.observe(s.rise, s.tx, {Result::BRACKET, s.high, s.low, (uint8_t)(p.n*2U)});
    assert(2 * (p.r - r) + (p.f2 - f2) == s.mid4);
    r += s.rise;
    f2 += s.fall2;
    rr += s.rise * s.rise;
    ff4 += s.fall2 * s.fall2;
    rf2 += s.rise * s.fall2;
    tx += s.tx;
    tx_sq += s.tx * s.tx;
    rx2_sq += (s.high + s.low) * (s.high + s.low);
    assert(p.r == r && p.f2 == f2 && p.rr == rr && p.ff4 == ff4 && p.rf2 == rf2);
    assert(p.tx == tx && p.tx_sq == tx_sq && p.rx2_sq == rx2_sq);
  }
  assert(p.short_n == 2 && p.short_tx == 620 && p.short_rx2 == 541 + 581);
  assert(p.n == 4 && p.span == 74 && p.span_max == 23);
  assert(p.rx2_min == 541 && p.rx2_max == 669);
}

static void large_moments() {
  // Near the long-spool horizon even one squared time exceeds 32 bits.
  constexpr uint64_t count = 65536, rise = 119000, fall2 = 238001;
  photons_nor14_t p{};
  for (unsigned i = 0; i < count; ++i)
    p.observe(rise, 300, {Result::BRACKET, 292, 309});
  assert(p.n == count && p.r == count * rise && p.f2 == count * fall2);
  assert(p.rr == count * rise * rise && p.ff4 == count * fall2 * fall2);
  assert(p.rf2 == count * rise * fall2 && p.rx2_sq == count * 601 * 601);
  assert(p.tx == count * 300 && p.tx_sq == count * 300 * 300);
}

int main() {
  capture();
  exclusions();
  pairs();
  large_moments();
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="photons-nor14-") as directory:
        cpp = Path(directory) / "test.cpp"
        cpp.write_text(HARNESS)
        binary = cpp.with_suffix("")
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-Wall", "-Wextra",
                        "-iquote", str(FW), str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)
    print("PASS: NOR14 bracket, DWT wrap, timeout, exclusions, MOD width, paired motion and 64-bit moments")


if __name__ == "__main__":
    main()
