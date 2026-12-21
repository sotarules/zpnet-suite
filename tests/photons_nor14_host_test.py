#!/usr/bin/env python3
"""zt photons_nor14_host_test — production QFI4 launch and pair accounting.

GPIO, the DWT and the HIGH1 request service are simulated. Physical MOD
duration, ADC aperture and interrupt latency still need a scope.
"""
import os
from pathlib import Path
import subprocess
import tempfile

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"

HARNESS = r'''
#include <cassert>
#include "config.h"
#include "photons_nor14.h"

using Result = nor14_result_t;
static_assert(PHOTONS_RACE_PULSE_NS == 4000 && NOR14_TX_MIN == 2400);
static_assert(PHOTONS_FALL_WINDOW_NS == 5000 && NOR14_RX_MAX == 3000);
static_assert(PHOTONS_MAX_LAPS_PER_SECOND == 4166);

// The real launch function, with one cycle per simulated DWT read. Arm
// latency can extend the pulse, and that time must appear in measured TX.
static constexpr int HIGH = 1, LOW = 0;
static uint32_t ticks, high_tick, low_tick, arm_cost;
static bool armed, capture, tail;
static int level = LOW;
static uint64_t g_photons_applied_pulse_ns, g_photons_requested_pulse_ns;
static uint32_t g_photons_race_pulse_cycles, g_nor14_enabled;
static uint32_t g_high_delay_ns = PHOTONS_PD_OUT_HIGH_DELAY_NS;
#define ARM_DWT_CYCCNT (ticks++)
static int digitalRead(int pin) { assert(pin == LASER_MOD_PIN); return level; }
static void digitalWriteFast(int pin, int value) {
  assert(pin == LASER_MOD_PIN && level != value && capture);
  level = value;
  if (value == HIGH) high_tick = ticks;
  else low_tick = ticks;
}
static void interrupt_photodiode_boundary_capture_begin(bool observe) {
  assert(!capture && level == LOW);
  capture = true;
  tail = observe;
}
static void photons_pd_out_arm_high(uint32_t launch, uint32_t delay) {
  assert(!armed && level == HIGH && launch == high_tick && delay == 4700);
  assert(ticks - launch < (delay - 2000) * 3 / 5);
  armed = true;
  ticks += arm_cost;
}

@LAUNCH@

struct Payload {
  uint32_t id;
  bool tryGetUInt(const char*, uint32_t& value) const { value = id; return true; }
};
@IDENTITY@
@RECOVERY@

static void recovery() {
  constexpr Payload qfi{0x51464934U}, legacy{0x52353030U};
  g_photons_requested_pulse_ns = g_photons_applied_pulse_ns = 4000;
  assert(photons_recovery_acquisition_matches(qfi));
  assert(!photons_recovery_acquisition_matches(legacy));
  g_photons_requested_pulse_ns = 500;
  assert(!photons_recovery_acquisition_matches(qfi));
  g_photons_applied_pulse_ns = 500;
  g_photons_requested_pulse_ns = 4000;
  assert(!photons_recovery_acquisition_matches(qfi));
}

static void launch(bool enabled, bool short_pulse, uint32_t cost) {
  armed = capture = false;
  ticks = 0xffffff00U;
  arm_cost = cost;
  g_nor14_enabled = enabled;
  g_photons_applied_pulse_ns = short_pulse ? 500 : 4000;
  g_photons_race_pulse_cycles = short_pulse ? 300 : 2400;
  uint32_t before, tx;
  const uint32_t start = photons_race_launch_pulse(before, tx);
  assert(high_tick == start && start - before == 1 && level == LOW);
  assert(tx == low_tick - start && tx >= g_photons_race_pulse_cycles);
  assert(tail == (enabled && !short_pulse) && armed == !short_pulse);
  if (cost > NOR14_TX_MAX) assert(tx > NOR14_TX_MAX);
  else assert(tx == g_photons_race_pulse_cycles + 1);
}

static void exclusions() {
  photons_nor14_t p{};
  p.observe(3084, 2400, {}); // OFF, including synthetic injection
  p.observe(3084, 2400, {Result::MISSING});
  p.observe(3084, 2400, {Result::DELAYED});
  p.observe(3084, 2400, {Result::IRQ, NOR14_RX_MIN - 1});
  p.observe(3084, 2400, {Result::IRQ, NOR14_RX_MAX + 1});
  const nor14_tail_t good{Result::IRQ, 2371};
  p.observe(3084, NOR14_TX_MIN - 1, good);
  p.observe(3084, NOR14_TX_MAX + 1, good);
  p.observe(2400, 2400, good);
  p.observe(2399, 2400, good);
  assert(p.missing_fall == 1 && p.delayed_fall == 1 && p.width_outlier == 2 && p.tx_outlier == 4);
  assert(!p.n && !p.r && !p.f2 && !p.rr && !p.ff4 && !p.rf2);
  assert(!p.tx && !p.tx_sq && !p.rx2_sq && !p.rx2_min && !p.rx2_max);
  p.observe(3084, NOR14_TX_MIN, {Result::IRQ, NOR14_RX_MIN});
  p.observe(3084, NOR14_TX_MAX, {Result::IRQ, NOR14_RX_MAX});
  assert(p.n == 2 && p.rx2_min == 3600 && p.rx2_max == 6000);
}

static void pairs() {
  // Identical falling flight despite different TX widths. Then move the
  // endpoints in opposite directions and together.
  struct Shot { uint32_t rise, tx, rx, fall2, mid4; };
  const Shot shots[] = {
    {3084, 2400, 2371, 6110, 12278}, // reference
    {3084, 2420, 2391, 6110, 12278}, // TX +20 only
    {3090, 2412, 2371, 6098, 12278}, // R +6, F -6
    {3087, 2464, 2435, 6116, 12290}, // R +3, F +3
  };
  photons_nor14_t p{};
  uint64_t r = 0, f2 = 0, rr = 0, ff4 = 0, rf2 = 0, tx = 0, tx_sq = 0, rx2_sq = 0;
  for (auto s : shots) {
    p.observe(s.rise, s.tx, {Result::IRQ, s.rx});
    assert(2 * (p.r - r) + (p.f2 - f2) == s.mid4);
    r += s.rise;
    f2 += s.fall2;
    rr += s.rise * s.rise;
    ff4 += s.fall2 * s.fall2;
    rf2 += s.rise * s.fall2;
    tx += s.tx;
    tx_sq += s.tx * s.tx;
    rx2_sq += 4 * s.rx * s.rx;
    assert(p.r == r && p.f2 == f2 && p.rr == rr && p.ff4 == ff4 && p.rf2 == rf2);
    assert(p.tx == tx && p.tx_sq == tx_sq && p.rx2_sq == rx2_sq);
  }
  assert(p.n == 4 && p.rx2_min == 4742 && p.rx2_max == 4870);
}

static void large_moments() {
  // Near the long-spool horizon even one squared time exceeds 32 bits.
  constexpr uint64_t count = 65536, rise = 119000, fall2 = 238002;
  photons_nor14_t p{};
  for (unsigned i = 0; i < count; ++i)
    p.observe(rise, 2400, {Result::IRQ, 2401});
  assert(p.n == count && p.r == count * rise && p.f2 == count * fall2);
  assert(p.rr == count * rise * rise && p.ff4 == count * fall2 * fall2);
  assert(p.rf2 == count * rise * fall2 && p.rx2_sq == count * 4802 * 4802);
  assert(p.tx == count * 2400 && p.tx_sq == count * 2400 * 2400);
}

int main() {
  launch(true, false, 600);
  launch(false, false, 600);
  launch(true, true, 0);
  launch(true, false, 2600);
  recovery();
  exclusions();
  pairs();
  large_moments();
}
'''


def main():
    source = (FW / "process_photons.cpp").read_text()
    def extract(prefix, stop="\n}"):
        start = source.index(prefix)
        return source[start:source.index(stop, start) + len(stop)]

    code = HARNESS.replace("@LAUNCH@", extract("static uint32_t photons_race_launch_pulse("))
    code = code.replace("@IDENTITY@", extract("static constexpr uint32_t PHOTONS_ACQUISITION_ID", ";"))
    code = code.replace("@RECOVERY@", extract("static bool photons_recovery_acquisition_matches("))
    with tempfile.TemporaryDirectory(prefix="photons-nor14-") as directory:
        cpp = Path(directory) / "test.cpp"
        cpp.write_text(code)
        binary = cpp.with_suffix("")
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-Wall", "-Wextra",
                        "-iquote", str(FW), str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)
    print("PASS: QFI4 recovery, launch, DWT wrap, HIGH1 arm, exclusions, paired motion and 64-bit moments")


if __name__ == "__main__":
    main()
