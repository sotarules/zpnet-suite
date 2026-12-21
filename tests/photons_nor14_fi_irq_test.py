#!/usr/bin/env python3
"""zt photons_nor14_fi_irq_test — run the production GPIO ISR and foreground
boundary on mocked GPIO, NVIC and DWT registers. No timing assumptions about
a particular Teensy build can be verified on this host.
"""
import os
from pathlib import Path
import subprocess
import tempfile

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"


def extract(source, first, after):
    start = source.index(first)
    return source[start:source.index(after, start)]


def production():
    h = (FW / "process_interrupt.h").read_text()
    cpp = (FW / "process_interrupt.cpp").read_text()
    code = "\n".join((
        extract(cpp, "static void action_dma_retire(", "bool interrupt_timepop_action_arm_dwt("),
        extract(cpp, "bool interrupt_timepop_action_cancel(", "void interrupt_timepop_action_snapshot("),
        extract(h, "void interrupt_photodiode_service_pending(void);",
                "static constexpr uint32_t INTERRUPT_PHOTONS_QUIET_GUARD_NS"),
        extract(cpp, "static constexpr uint32_t PHOTODIODE_GPIO2_BIT", "#if !defined"),
        extract(cpp, "static constexpr uint32_t PHOTODIODE_RAW_CAPACITY",
                "void interrupt_pps_vclock_label_anchor"),
        extract(cpp, "static inline bool interrupt_photodiode_gpio2_pending(",
                "static uint32_t interrupt_delay_pending_mask("),
        extract(cpp, "static bool photodiode_guard_enter(void) {", "template <typename T, uint32_t N>"),
        extract(cpp, "static inline void photodiode_select_edge(", "static void pps_gpio_isr("),
        extract(cpp, "static bool photodiode_foreground_ready(void*) {",
                "static void photodiode_foreground_service("),
        extract(cpp, "static bool photodiode_admit_raw(", "static void photodiode_deliver_raw("),
        "static photodiode_raw_packet_t delivered;\n"
        "static void photodiode_deliver_raw(const photodiode_raw_packet_t& p) { delivered=p; ++calls; }",
        extract(cpp, "void interrupt_photodiode_service_pending(void) {", "// ==="),
    ))
    for barrier in ("dsb", "isb"):
        code = code.replace(f'__asm__ volatile ("{barrier}" ::: "memory");', 'dmb_barrier();')
    return code


MOCKS = r"""
#include <cassert>
#include "photons_nor14.h"
#include "timepop.h"
using Result = nor14_result_t;
static uint32_t ARM_DWT_CYCCNT, GPIO2_IMR, GPIO2_ICR2, GPIO2_PSR, calls, adc, pending;
struct Status {
  uint32_t bits;
  operator uint32_t() const { return bits; }
  void operator=(uint32_t clear) { bits &= ~clear; }
} GPIO2_ISR;
constexpr uint32_t PHOTODIODE_IRQ = 1, INTERRUPT_DELAY_TAILCHAIN_MAX_GAP_CYCLES = 100;
static bool enabled = true;
void NVIC_CLEAR_PENDING(uint32_t) { pending = 0; }
void NVIC_DISABLE_IRQ(uint32_t) { enabled = false; }
void NVIC_ENABLE_IRQ(uint32_t) { enabled = true; }
bool interrupt_nvic_enabled(uint32_t) { return enabled; }
uint32_t& interrupt_nvic_icpr_word(uint32_t) { return pending; }
uint32_t interrupt_nvic_irq_mask(uint32_t) { return 0; }
uint32_t interrupt_ipsr() { return 0; }
uint32_t interrupt_primask() { return 0; }
uint32_t interrupt_basepri() { return 0; }
void dmb_barrier() {}
uint32_t photons_pd_out_isr_budget_cycles() { return 21000; }
void photons_pd_out_finish_high(bool physical) { assert(physical); ++adc; }
enum class interrupt_execution_source_t { NONE, PHOTODIODE, PPS };
struct interrupt_arrival_capture_t {
  interrupt_execution_source_t blocker;
  uint32_t blocker_exit_dwt;
} arrival;
interrupt_arrival_capture_t interrupt_delay_capture_entry_impl(interrupt_execution_source_t, bool) {
  return arrival;
}
struct Runtime {
  struct Isr { uint32_t last_wall_cycles; bool preempted_during_current_entry; } photodiode;
  uint32_t photodiode_preempted_qtimer1_count;
} g_interrupt_priority_runtime;
struct Subscription {
  bool active = true;
  unsigned binding_generation = 1;
  struct {
    uint32_t irq_count, inactive_edge_count, fall_irq_count, last_fall_entry_dwt_raw,
             fall_missing_count, fall_delayed_count, last_isr_wall_cycles, max_isr_wall_cycles,
             preempted_after_entry_count, spurious_count, spurious_unarmed_count,
             spurious_late_count, spurious_early_count, spurious_duplicate_count;
  } diag;
} g_photodiode_subscription;
bool g_last_pps_witness_valid = true;
struct { uint32_t sequence; } g_last_pps_witness;
void interrupt_note_science_preemption(uint32_t) {}
void interrupt_isr_diag_enter(Runtime::Isr&, uint32_t) {}
void interrupt_isr_diag_exit(Runtime::Isr&, uint32_t) {}
// Exercise the CH1 gate race inside the pulse and the later DMA handoff.
constexpr uint32_t QTIMER1_ACTION_CH = 1, DWT_EXPECTED_PER_PPS = 600000000U;
constexpr uint32_t TMR_CSCTRL_TCF1 = 1, TMR_DMA_CMPLD1DE = 1;
constexpr uint32_t DMA_TCD_CSR_ACTIVE = 1, DMA_TCD_CSR_START = 2;
constexpr uint32_t TMR_CSCTRL_CL1(uint32_t v) { return v << 4; }
struct { struct { uint32_t CNTR, COMP1, CMPLD1, CSCTRL, DMA; } CH[2]; } IMXRT_TMR1;
uint32_t DMA_HRS, counter_reads;
struct Channel {
  struct { uint16_t CSR; } tcd, *TCD = &tcd;
  uint32_t channel;
  bool linked, on;
  bool complete() { return linked; }
  bool error() { return false; }
  void enable() { on = true; }
  void disable() { on = false; }
  void clearComplete() { linked = false; }
  void clearError() {}
  void destination(volatile uint32_t&) {}
} action_refill, action_write;
struct { uint32_t word; } action_source;
timepop_action_snapshot_t g_timepop_action_diag;
timepop_action_state_t g_timepop_action_state;
bool g_interrupt_hw_ready = true, action_dma_quarantined, g_qtimer1_ch1_handler, raced_gate;
void *g_timepop_action_callback, *g_timepop_action_user_data;
void timepop_action_stop_locked() {}
void arm_dcache_flush(void*, unsigned) {}
void timepop_action_require_foreground() {}
uint32_t interrupt_priority0_guard_enter() { return 0; }
void interrupt_priority0_guard_exit(uint32_t) {}
uint32_t vclock_synthetic_from_hardware_low16(uint32_t t) { return t; }
uint16_t vclock_hardware_low16_from_synthetic(uint32_t t) { return t; }
uint32_t interrupt_qtimer1_counter32_now() { return raced_gate && ++counter_reads > 1 ? 47 : 10; }
uint32_t residence;
void interrupt_delay_note_isr_exit(interrupt_execution_source_t, uint32_t,
                                   interrupt_arrival_capture_t) { ARM_DWT_CYCCNT += residence; }
"""

TEST = r"""
constexpr uint32_t bit = PHOTODIODE_GPIO2_MASK;
void arm(uint32_t rise, bool fi=true) {
  ARM_DWT_CYCCNT = rise - 3100U;
  interrupt_photodiode_boundary_begin();
  GPIO2_ISR.bits |= bit; // stale masked status
  interrupt_photodiode_boundary_capture_begin(fi);
  assert(enabled && (GPIO2_IMR & bit) && !(GPIO2_ISR & bit));
  interrupt_photodiode_arm_window(rise-3084U, 2400U, 120000U, rise-3087U,
                                 interrupt_photodiode_launch_kind_t::CADENCE);
  interrupt_photodiode_boundary_end();
}

void irq(uint32_t dwt, bool high) {
  assert(enabled);
  ARM_DWT_CYCCNT = dwt;
  GPIO2_PSR = high ? bit : 0U;
  GPIO2_ISR.bits |= bit;
  photodiode_gpio2_isr();
}

void check(uint32_t rise, Result status, uint32_t width=0) {
  interrupt_photodiode_service_pending();
  assert(!photodiode_pending_fall() && !photodiode_foreground_ready(nullptr));
  assert(GPIO2_IMR == 1U && GPIO2_ICR2 == ((2U << 26) | 7U));
  assert(delivered.entry_dwt == rise && delivered.tail.result == status);
  assert(delivered.tail.rx_cycles == width);
}

void check_dma(bool raced, bool written, bool cancel) {
  auto& ch = IMXRT_TMR1.CH[QTIMER1_ACTION_CH];
  uint32_t dest = 0;
  raced_gate = raced;
  counter_reads = 0;
  timepop_action_result_t out;
  assert(interrupt_timepop_action_arm_write(47, 4700, 0, dest, 9));
  assert(g_timepop_action_state == timepop_action_state_t::WRITE_ARMED);
  assert(action_refill.on && (ch.DMA != 0) == !raced);
  assert(!interrupt_timepop_action_arm_write(47, 4700, 0, dest, 9));
  if (!raced) assert(!interrupt_timepop_action_take(&out));
  if (written) {
    ch.CSCTRL |= TMR_CSCTRL_TCF1;
    action_write.linked = action_refill.linked = true;
  }
  if (cancel) assert(interrupt_timepop_action_cancel() == (!raced && !written));
  assert(interrupt_timepop_action_take(&out));
  assert(!action_refill.on && ch.DMA == 0 && !interrupt_timepop_action_take(&out));
  using Outcome = timepop_action_outcome_t;
  assert(out.outcome == (written ? Outcome::WRITTEN : raced ? Outcome::MISSED : Outcome::CANCELLED));
}

int main() {
  check_dma(false, true, false);
  check_dma(false, false, true);
  check_dma(true, false, false);
  check_dma(true, false, true);
  check_dma(true, true, false);
  GPIO2_IMR = 1U;
  GPIO2_ICR2 = (2U << 26) | 7U;
  auto& d = g_photodiode_subscription.diag;
  uint32_t r = 0xfffffc00U;
  for (unsigned i=0; i<130; ++i, r+=600000U) { // DWT and ring wrap
    const auto width = i%2 ? NOR14_RX_MIN : NOR14_RX_MAX;
    arm(r);
    g_last_pps_witness.sequence = i;
    irq(r, true);
    assert(photodiode_pending_fall() && GPIO2_ICR2 == ((3U << 26) | 7U));
    process_interrupt_photodiode_gpio_irq(r+1U); // cannot steal private slot
    ARM_DWT_CYCCNT = r+width;
    interrupt_photodiode_service_pending();
    assert(calls == i && !photodiode_foreground_ready(nullptr));
    ++g_last_pps_witness.sequence;
    photodiode_gpio2_isr(); // empty NVIC delivery
    irq(r+width, false);
    irq(r+width+100U, true); // late chatter stays masked
    check(r, Result::IRQ, width);
    assert(calls == i+1 && adc == calls && delivered.pps_sequence == i);
    assert(d.fall_irq_count == calls && d.irq_count == calls);
  }
  arm(r); irq(r, true);
  ARM_DWT_CYCCNT = r + NOR14_RX_MAX + 1U;
  assert(photodiode_foreground_ready(nullptr));
  check(r, Result::MISSING);
  r += 600000U;
  arm(r); irq(r, true); irq(r+NOR14_RX_MAX+1U, false);
  check(r, Result::MISSING);
  r += 600000U;
  arm(r); irq(r, true);
  interrupt_photodiode_boundary_begin(); // STOP drains unfinished rise
  interrupt_photodiode_boundary_end();
  irq(r+2400U, false);
  check(r, Result::MISSING);
  assert(d.fall_missing_count == 3 && calls == 133 && adc == calls);
  arm(r); irq(r, false); // already low when rearming
  check(r, Result::DELAYED);
  residence = NOR14_RX_MIN;
  arm(r); irq(r, true);
  check(r, Result::DELAYED);
  residence = 0;
  arm(r); irq(r, true);
  arrival = {interrupt_execution_source_t::PPS, r+2390U};
  irq(r+2400U, false);
  check(r, Result::DELAYED);
  assert(delivered.arrival.blocker == interrupt_execution_source_t::NONE);
  arrival = {};
  arm(r); irq(r, true);
  const bool prior = photodiode_guard_enter();
  GPIO2_ISR.bits |= bit; // hidden by a diagnostic mask
  photodiode_guard_exit(prior);
  check(r, Result::DELAYED);
  assert(d.fall_delayed_count == 4 && calls == 137);
  arm(r, false); irq(r, true);
  check(r, Result::OFF);
  arm(r); process_interrupt_photodiode_gpio_irq(r);
  check(r, Result::OFF);
  assert(calls == 139 && adc == 138);
  arm(r); irq(r-1000U, true); irq(r+1400U, false); // pre-window rise
  interrupt_photodiode_service_pending();
  assert(d.spurious_early_count == 1 && calls == 139);
  arm(r); irq(r, true);
  ++g_photodiode_subscription.binding_generation;
  irq(r+2400U, false);
  interrupt_photodiode_service_pending();
  assert(d.inactive_edge_count == 1 && calls == 139);

  // Both interrupts can precede launch-window publication, especially on a
  // preempted arm. Resolve the original rise only against this launch.
  r += 600000U;
  ARM_DWT_CYCCNT = r - 3100U;
  interrupt_photodiode_boundary_begin();
  interrupt_photodiode_boundary_capture_begin(true);
  irq(r, true);
  irq(r+2400U, false);
  interrupt_photodiode_arm_window(r-3084U, 2400U, 120000U, r-3087U,
                                 interrupt_photodiode_launch_kind_t::CADENCE);
  interrupt_photodiode_boundary_end();
  check(r, Result::IRQ, 2400U);
  assert(calls == 140 && adc == 139);
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="photons-fi-irq-") as directory:
        cpp = Path(directory) / "irq.cpp"
        cpp.write_text(MOCKS + production() + TEST)
        binary = cpp.with_suffix("")
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-iquote",
                        str(FW), str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)
    print("PASS: NOR14-QFI CH1 handoff, separate IRQ entries, rising custody, expiry, masking, wrap and rearm")


if __name__ == "__main__":
    main()
