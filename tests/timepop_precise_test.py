#!/usr/bin/env python3
"""zt timepop_precise_test — exercise the production CH1 GNSS API on a host.

Only the clock and interrupt layer are simulated. These tests check target
coordinates handed to the backend, not interrupt latency or ADC aperture.
"""
import os
from pathlib import Path
import subprocess
import tempfile

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"

HOST = r'''
#include <cassert>
#include <initializer_list>
#include "time.h"
#include "timepop.h"

static time_anchor_snapshot_t anchor;
time_anchor_snapshot_t time_anchor_snapshot() { return anchor; }
static uint32_t ARM_DWT_CYCCNT, counter;
static uint32_t interrupt_qtimer1_counter32_now() { return counter; }
static bool available = true;
static bool interrupt_timepop_action_sample(uint32_t& now, uint32_t& dwt) {
  now = counter;
  dwt = ARM_DWT_CYCCNT;
  return available;
}
static constexpr uint32_t PREDICT_MAX_QTIMER_ELAPSED = 15000000U;
static timepop_action_context_t captured;
static volatile uint32_t destination;
static int cookie;
static void callback(const timepop_action_context_t&, void*) { assert(false); }
static bool interrupt_timepop_action_arm_dwt(uint32_t target, uint32_t tolerance,
    timepop_action_callback_t fn, void* data, int64_t target_ns) {
  assert(fn == callback && data == &cookie);
  captured.target_gnss_ns = target_ns;
  captured.target_dwt = target;
  captured.latest_dwt = target + tolerance;
  return available;
}
static bool interrupt_timepop_action_arm_write(uint32_t deadline, int64_t target_ns,
    uint32_t rounding, volatile uint32_t& dest, uint32_t value) {
  assert(&dest == &destination && value == 9);
  captured.target_gnss_ns = target_ns;
  captured.compare_counter32 = deadline;
  captured.rounding_ns = rounding;
  return available;
}
'''

TESTS = r'''
// Stay well past the first GNSS second, with a nonzero counter at the anchor.
constexpr int64_t epoch = 81000LL * 1000000000LL;
constexpr int64_t now = epoch + 1000000;
static void setup(uint32_t dwt = 0xfffffc00U, uint32_t ticks = 0xffffffe0U) {
  ARM_DWT_CYCCNT = dwt;
  counter = ticks;
  anchor.ok = anchor.valid = true;
  anchor.pps_count = anchor.pps_vclock_count = 81001;
  anchor.dwt_cycles_per_s = anchor.dwt_cycles_per_pps_vclock_s = 600000000;
  anchor.dwt_at_pps = anchor.dwt_at_pps_vclock = dwt - 600000;
  anchor.qtimer_at_pps = anchor.counter32_at_pps_vclock = ticks - 10000;
}

static void reject(int64_t target) {
  assert(!timepop_action_arm_at(target, 250, callback, &cookie));
  assert(!timepop_action_arm_write_at(target, destination, 9));
}

int main() {
  setup();
  // A callback is not quantized to the 100 ns VCLOCK grid.
  assert(timepop_action_arm_at(now + 5435, 250, callback, &cookie));
  assert(captured.target_gnss_ns == now + 5435);
  assert(captured.target_dwt == ARM_DWT_CYCCNT + 3261);
  assert(captured.latest_dwt == captured.target_dwt + 150);
  assert(timepop_action_arm_at(now + 5001, 0, callback, &cookie));
  assert(captured.target_dwt == ARM_DWT_CYCCNT + 3001);
  assert(captured.latest_dwt == captured.target_dwt);
  assert(!timepop_action_arm_at(now + 5000, 250, nullptr, &cookie));
  assert(!timepop_action_arm_at(now + 5000, 1001, callback, &cookie));
  // Do not replace calibrated cycles/second with the nominal 600 MHz.
  anchor.dwt_cycles_per_s = anchor.dwt_cycles_per_pps_vclock_s = 599999000;
  assert(timepop_action_arm_at(now + 1000000, 1000, callback, &cookie));
  assert(captured.target_dwt == anchor.dwt_at_pps + 1199998U);
  assert(captured.latest_dwt == captured.target_dwt + 599U);

  // A zero DWT timestamp is a legitimate rollover coordinate, even at a PPS.
  setup(0, 0);
  anchor.qtimer_at_pps = anchor.counter32_at_pps_vclock = 0U - 9999990U;
  anchor.dwt_at_pps = anchor.dwt_at_pps_vclock = 0U - 599999400U;
  assert(timepop_action_gnss_at_dwt(0) == epoch + 999999050);
  assert(timepop_action_arm_write_at(epoch + 1000004001, destination, 9));
  assert(captured.compare_counter32 == 51 && captured.rounding_ns == 99);

  // Exact and off-grid hardware requests, spanning both kinds of wrap.
  for (uint32_t ticks : {0x0000ffe0U, 0xffffffe0U}) {
    setup(0xfffffc00U, ticks);
    for (int offset : {0, 1, 99}) {
      const auto target = now + 5400 + offset;
      assert(timepop_action_arm_write_at(target, destination, 9));
      assert(captured.target_gnss_ns == target);
      assert(captured.rounding_ns == uint32_t(offset ? 100 - offset : 0));
      assert(captured.compare_counter32 == ticks + (offset ? 55U : 54U));
    }
  }

  // MOD launch precedes a DWT wrap. Programming time must not shift the deadline.
  setup(300U);
  const auto launch = timepop_action_gnss_at_dwt(ARM_DWT_CYCCNT - 900U);
  assert(launch == now + 50 - 1500); // estimate at the centre of the current tick
  assert(timepop_action_arm_write_at(launch + 5400, destination, 9));
  assert(captured.compare_counter32 == counter + 40U && captured.rounding_ns == 50U);
  assert(timepop_action_gnss_at_dwt(ARM_DWT_CYCCNT - 600001U) < 0);
  assert(timepop_action_gnss_at_dwt(ARM_DWT_CYCCNT + 1U) < 0);
  available = false;
  assert(timepop_action_gnss_at_dwt(ARM_DWT_CYCCNT) < 0);
  reject(now + 5000);
  available = true;

  reject(INT64_MIN);
  reject(-1);
  reject(0);
  reject(now - 1);
  reject(now + 1999);
  reject(now + 1000001);
  reject(now + 7158283827LL); // would alias a near deadline after DWT truncation
  reject(INT64_MAX);

  for (int mode = 0; mode < 5; ++mode) {
    setup();
    switch (mode) {
      case 0: anchor.ok = false; break;
      case 1: anchor.valid = false; break;
      case 2: anchor.pps_count = anchor.pps_vclock_count = 0; break;
      case 3: anchor.dwt_cycles_per_s = anchor.dwt_cycles_per_pps_vclock_s = 0; break;
      case 4: counter += 20000000; ARM_DWT_CYCCNT += 1200000000; break;
    }
    assert(timepop_action_gnss_at_dwt(ARM_DWT_CYCCNT) < 0);
    reject(now + 5000 + (mode == 4 ? 2000000000LL : 0));
  }
}
'''


def main():
    source = (FW / "process_timepop.cpp").read_text()
    start = source.rindex("static inline int64_t time_anchor_latest_pps_gnss_ns(")
    epoch = source[start:source.index("\n}", start) + 2]
    block = source.split("// BEGIN CH1 GNSS", 1)[1].split("// END CH1 GNSS", 1)[0]
    with tempfile.TemporaryDirectory(prefix="timepop-precise-") as directory:
        cpp = Path(directory) / "test.cpp"
        cpp.write_text(HOST + epoch + block + TESTS)
        binary = cpp.with_suffix("")
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-Wall", "-Wextra",
                        "-iquote", str(FW), str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)
    print("PASS: CH1 GNSS deadlines, callback tolerance, DMA rounding, launch age, wraps and horizons")


if __name__ == "__main__":
    main()
