#!/usr/bin/env python3
"""zt timepop_ch1_dma_test — exercise the firmware's CH1 backend in isolation.

The host supplies clock reads, a timer match and two synchronous DMA transfers.
Checks ownership, wiring intent and retirement, not physical routing or latency.
"""
import os
from pathlib import Path
import subprocess
import tempfile

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"

HOST = r'''
#include <cassert>
#include <cstring>
#include "timepop.h"
#define DMAMEM
#define FLASHMEM
#define ARM_DWT_CYCCNT (++cycles)
#define TMR_CSCTRL_CL1(n) (n)
constexpr unsigned DWT_EXPECTED_PER_PPS = 600000000, VCLOCK_COUNTS_PER_SECOND = 10000000;
constexpr unsigned QTIMER1_ACTION_CH = 1, TMR_CSCTRL_TCF1 = 16, TMR_CSCTRL_TCF1EN = 64;
constexpr unsigned TMR_DMA_CMPLD1DE = 2, DMAMUX_SOURCE_QTIMER1_WRITE1_CMPLD1 = 53;
constexpr unsigned DMA_TCD_CSR_ACTIVE = 64, DMA_TCD_CSR_START = 1;
static uint32_t cycles, DMA_HRS;
static bool g_interrupt_hw_ready = true;
static void (*g_qtimer1_ch1_handler)();
static unsigned interrupt_ipsr() { return 0; }
static unsigned interrupt_priority0_guard_enter() { return 0; }
static void interrupt_priority0_guard_exit(unsigned) {}
static void dmb_barrier() {}

struct Timer {
  struct Channel { uint16_t CNTR, COMP1, CMPLD1, CSCTRL, DMA; } CH[4]{};
} IMXRT_TMR1;
static auto& ch1 = IMXRT_TMR1.CH[1];
static void qtimer_clear_compare_flag(Timer& t, unsigned i) { t.CH[i].CSCTRL &= ~TMR_CSCTRL_TCF1; }
static void qtimer_disable_compare(Timer& t, unsigned i) {
  t.CH[i].CSCTRL &= ~TMR_CSCTRL_TCF1EN;
  qtimer_clear_compare_flag(t, i);
}
static uint16_t qtimer1_ch0_counter_now() { return IMXRT_TMR1.CH[0].CNTR; }
// Deliberately *not* aligned with the synthetic VCLOCK low word.
static uint32_t now = 0xfffffff0U;
static uint16_t vclock_hardware_low16_from_synthetic(uint32_t n) { return uint16_t(n + 7); }
static uint32_t vclock_synthetic_from_hardware_low16(uint16_t n) {
  return now + int16_t(n - vclock_hardware_low16_from_synthetic(now));
}

static uint32_t gate_delay;
static uint32_t interrupt_qtimer1_counter32_now() {
  return now + (ch1.DMA ? gate_delay : 0);
}
static unsigned char exported[32];
static const unsigned char *base;
static void arm_dcache_flush(void *p, size_t n) {
  assert(n == sizeof exported && (uintptr_t(p) & 31) == 0);
  base = static_cast<unsigned char*>(p);
  std::memcpy(exported, p, n);
}
struct DMAChannel {
  struct Descriptor { uint16_t CSR = 0; } descriptor, *TCD = nullptr;
  unsigned channel = 0, count = 0, bytes = 0, mux = 0, writes = 0;
  bool enabled = false, dreq = false, done = false, failed = false;
  const unsigned char *src = nullptr;
  volatile void *dst = nullptr;
  DMAChannel *next = nullptr;
  explicit DMAChannel(bool) {}
  void begin() { static unsigned id = 4; channel = id++; TCD = &descriptor; }
  template<class T> void source(const T& s) {
    src = reinterpret_cast<const unsigned char*>(&s);
    bytes = sizeof s;
  }
  template<class T> void destination(volatile T& d) { assert(sizeof d == bytes); dst = &d; }
  void triggerAtCompletionOf(DMAChannel& a) { a.next = this; }
  void triggerAtHardwareEvent(unsigned n) { mux = n; }
  void transferCount(unsigned n) { count = n; }
  void disableOnCompletion() { dreq = true; }
  void enable() { enabled = true; }
  void disable() { enabled = false; }
  bool complete() { return done; }
  void clearComplete() { done = false; }
  bool error() { return failed; }
  void clearError() { failed = false; }
  void transfer() {
    assert(count == 1 && dst && src && !done && !failed);
    assert(std::memcmp(src, exported + (src - base), bytes) == 0);
    if (bytes == 2) *static_cast<volatile uint16_t*>(dst) = *reinterpret_cast<const uint16_t*>(src);
    else *static_cast<volatile uint32_t*>(dst) = *reinterpret_cast<const uint32_t*>(src);
    ++writes;
    done = true;
    if (dreq) disable();
    if (next) next->transfer();
  }
};
'''

TESTS = r'''
using Outcome = timepop_action_outcome_t;
static volatile uint32_t adc, other;
static timepop_action_result_t result;
static constexpr int64_t ns = 1234567890123LL;
static bool arm(volatile uint32_t& dest = adc, uint32_t word = 9) {
  return interrupt_timepop_action_arm_write(now + 50, ns, 77, dest, word);
}
static bool arm_cpu() {
  return interrupt_timepop_action_arm_dwt(cycles + 3000, 60,
    [](const timepop_action_context_t& c, void*) { assert(c.target_gnss_ns == ns); },
    nullptr, ns);
}
static void match() {
  ch1.CSCTRL |= TMR_CSCTRL_TCF1;
  if ((ch1.CSCTRL & 3) != 1) return;
  ch1.COMP1 = ch1.CMPLD1;
  if (ch1.DMA == 2 && action_refill.enabled) action_refill.transfer();
}
static void take(Outcome expected) {
  assert(interrupt_timepop_action_take(&result));
  assert(result.outcome == expected);
  assert(!interrupt_timepop_action_take(&result));
  assert(!ch1.DMA && !ch1.CSCTRL && !action_refill.enabled && !action_write.enabled);
}
int main() {
  IMXRT_TMR1.CH[0] = {0xfff7, 11, 12, 80, 0};
  IMXRT_TMR1.CH[2] = {0xfff7, 21, 22, 80, 0};
  const auto before = IMXRT_TMR1;
  ch1.CNTR = 0xfff7;
  action_dma_init();
  assert(action_refill.mux == 53 && action_refill.dst == &ch1.CMPLD1);
  assert(action_refill.next == &action_write && action_refill.dreq);
  assert(!action_write.mux && !action_write.enabled);
  uint32_t sampled, midpoint;
  assert(interrupt_timepop_action_sample(sampled, midpoint) && sampled == now);
  assert(!interrupt_timepop_action_arm_write(now - 1, ns, 0, adc, 9));
  assert(!interrupt_timepop_action_arm_write(now + 10001, ns, 0, adc, 9));

  // Wrap in both coordinate systems. Stale completions cannot satisfy this arm.
  action_refill.done = action_write.done = true;
  assert(arm() && !arm(other, 3) && !arm_cpu());
  assert(!action_refill.done && !interrupt_timepop_action_take(&result));
  assert(ch1.COMP1 == 41 && ch1.CMPLD1 == 41 && ch1.CSCTRL == 1);
  match();
  assert(ch1.CMPLD1 == 0xffff && adc == 9 && !other);
  match(); // Even another revolution before take() cannot repeat the write.
  assert(action_write.writes == 1 && action_refill.writes == 1);
  take(Outcome::WRITTEN);
  assert(result.context.compare_counter32 == 34 && result.context.rounding_ns == 77);
  assert(result.context.target_gnss_ns == ns);

  assert(arm() && interrupt_timepop_action_cancel());
  assert(!arm_cpu() && !arm());
  take(Outcome::CANCELLED);
  match();
  assert(action_write.writes == 1);
  assert(arm(other, 17));
  match();
  assert(!interrupt_timepop_action_cancel()); // completed just before cancellation
  take(Outcome::WRITTEN);
  assert(other == 17 && adc == 9);

  assert(arm_cpu() && !arm());
  assert(ch1.CSCTRL == TMR_CSCTRL_TCF1EN && !ch1.DMA);
  match();
  cycles = g_timepop_action_diag.last.context.target_dwt - 100;
  timepop_action_service_priority16(cycles);
  take(Outcome::DISPATCHED);
  assert(action_write.writes == 2);

  assert(arm());
  ch1.CSCTRL |= TMR_CSCTRL_TCF1; // compare but no DMA completion
  assert(!interrupt_timepop_action_cancel());
  take(Outcome::MISSED);
  assert(arm());
  action_refill.failed = true;
  take(Outcome::MISSED);
  assert(arm());
  match();
  take(Outcome::WRITTEN);
  assert(action_write.writes == 3);

  // The target passed during the gate write; do not wait for a revolution.
  gate_delay = 65536 + 1;
  assert(arm());
  take(Outcome::MISSED);
  gate_delay = 0;

  // A stalled linked write must never let a new client reuse the lane.
  assert(arm());
  action_refill.done = true;
  action_write.TCD->CSR = DMA_TCD_CSR_START;
  assert(!interrupt_timepop_action_cancel());
  take(Outcome::DMA_STALLED);
  assert(!arm() && !arm_cpu());
  for (unsigned i = 0; i <= 2; i += 2)
    assert(!std::memcmp(&before.CH[i], &IMXRT_TMR1.CH[i], sizeof ch1));
}
'''


def main():
    source = (FW / "process_interrupt.cpp").read_text()
    start = source.index("// Separate short-deadline action custody.")
    end = source.index("static volatile bool g_pps_relay_active", start)
    with tempfile.TemporaryDirectory(prefix="timepop-ch1-dma-") as directory:
        cpp = Path(directory) / "test.cpp"
        cpp.write_text(HOST + source[start:end] + TESTS)
        binary = cpp.with_suffix("")
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-Wall", "-Wextra",
                        "-iquote", str(FW), str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)
    print("PASS: CH1 simulated DMA refill/link, single write, wraps, callback ownership and retirement")


if __name__ == "__main__":
    main()
