#!/usr/bin/env python3
"""Run the production PD OUT acquisition against simulated ADC/DWT registers.

Run: zt photons_pd_out_host_test
Needs a C++17 host compiler (CXX, default g++), no hardware or database.
ARM barrier instructions are replaced for the host; production
single-conversion acquisition and fragment accounting run unchanged.
Simulated conversion delays exercise software ordering, not physical aperture,
electrical behavior, real interrupt latency or the Teensy firmware build.
"""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "pnc/firmware/teensy"

ARDUINO = r'''
#pragma once
#include <cstdint>
#include <cassert>
#define DMAMEM
#define F_CPU_ACTUAL 600000000U
#define INPUT_DISABLE 5
#define ADC_HS_COCO0 1U
#define ADC_HC_ADCH(n) (n)
#define ADC_CFG_ADICLK(n) (n)
#define ADC_CFG_ADIV(n) ((n) << 5)
#define ADC_CFG_MODE(n) ((n) << 2)
#define ADC_CFG_ADHSC (1U << 10)
enum { IRQ_ADC2 };
static bool adc_irq_enabled;
struct CycleCounter {
  uint32_t value = 0;
  operator uint32_t() { const auto out = value; value += 12U; return out; }
} ARM_DWT_CYCCNT;
static uint32_t ADC2_CFG, ADC2_GC;
static uint32_t input_code, sampled_code, starts, reads, conversion_start;
static const uint32_t* pending_inputs = nullptr;
static uint32_t preempt_after_busy_cycles;
static constexpr uint32_t conversion_cycles = 1020;
static bool converting, stuck;
struct Control {
  uint32_t value = 31U;
  void operator=(uint32_t v) {
    value = v;
    if (v == 31U) { converting = false; return; }
    assert(v == 9U && !converting);
    ++starts;
    conversion_start = ARM_DWT_CYCCNT.value;
    sampled_code = pending_inputs ? *pending_inputs++ : input_code;
    converting = true;
  }
  operator uint32_t() const { return value; }
} ADC2_HC0;
struct Status {
  operator uint32_t() const {
    const bool ready = converting && !stuck &&
        uint32_t(ARM_DWT_CYCCNT.value - conversion_start) >= conversion_cycles;
    if (converting && !ready && preempt_after_busy_cycles) {
      // A clock ISR runs after this status read but before the elapsed-time check.
      ARM_DWT_CYCCNT.value += preempt_after_busy_cycles;
      preempt_after_busy_cycles = 0;
    }
    return ready ? ADC_HS_COCO0 : 0U;
  }
} ADC2_HS;
struct Result {
  operator uint32_t() const {
    if (!converting) return 0U; // initialization/stop drains a disabled ADC
    assert(uint32_t(ADC2_HS) & ADC_HS_COCO0);
    converting = false;
    ++reads;
    return sampled_code;
  }
} ADC2_R0;
static int analog_pin, analog_mode;
inline void pinMode(int pin, int mode) { analog_pin = pin; analog_mode = mode; }
inline void NVIC_DISABLE_IRQ(int) { adc_irq_enabled = false; }
inline void NVIC_CLEAR_PENDING(int) {}
inline bool NVIC_IS_ENABLED(int) { return adc_irq_enabled; }
'''

HARNESS = r'''
#include <iostream>
#include "photons_pd_out.cpp"

void interrupt_adc_high_configure() { adc_irq_enabled = true; }

static constexpr uint32_t cycles_for_ns(uint32_t ns) {
  return (uint64_t(F_CPU_ACTUAL) * ns + 999999999ULL) / 1000000000ULL;
}
static_assert(PHOTONS_RACE_PULSE_NS == 500 && cycles_for_ns(PHOTONS_RACE_PULSE_NS) == 300);
static constexpr uint32_t minimum_delay = cycles_for_ns(PHOTONS_PD_OUT_HIGH_DELAY_NS);
static constexpr uint32_t late_service = cycles_for_ns(PHOTONS_PD_OUT_CONVERSION_TIMEOUT_NS)
                                         + conversion_cycles;

static void begin(uint32_t code, uint32_t edge) {
  input_code = code;
  ARM_DWT_CYCCNT.value = edge;
  const auto before = starts;
  photons_pd_out_high_isr(edge);
  assert(starts == before + 1 && converting);
  const uint32_t aperture = conversion_start - edge;
  assert(aperture >= minimum_delay && aperture <= minimum_delay + 24U); // two fake DWT reads
  input_code = 4095U - code; // the pulse can be gone when software reads R0
}

static void complete(uint32_t delay = 0) {
  const auto before = reads;
  ARM_DWT_CYCCNT.value += delay;
  photons_pd_out_complete_isr();
  assert(reads == before + 1 && starts == reads && !converting);
}

int main() {
  photons_pd_out_init();
  assert(analog_pin == 40 && analog_mode == INPUT_DISABLE && adc_irq_enabled);
  assert(ADC2_GC == 0 && ADC2_HC0 == 31);
  photons_pd_out_rebase();

  // No HIGH edge is necessary for a LOW vote. All three conversions finish
  // before the caller may arm another shot; quiet-window rejections commit none.
  const uint32_t permutations[][3] = {{0,321,4095}, {0,4095,321}, {321,0,4095},
                                     {321,4095,0}, {4095,0,321}, {4095,321,0}};
  for (const auto& codes : permutations) {
    pending_inputs = codes;
    const auto before = starts;
    const auto vote = photons_pd_out_low_vote();
    assert(pending_inputs == codes + 3 && starts == before + 3);
    pending_inputs = nullptr;
    assert(vote == 321 && starts == reads && !converting);
    photons_pd_out_record_low(vote);
  }
  pending_inputs = permutations[0];
  preempt_after_busy_cycles = late_service;
  assert(photons_pd_out_low_vote() == 321); // sampled but not launched
  pending_inputs = nullptr;
  auto low = photons_pd_out_take_batch();
  assert(low.sample_count == 0 && low.low_sample_count == 6);
  assert(low.low_sum == 6 * 321 && low.low_sum_squares == 6ULL * 321 * 321);
  assert(preempt_after_busy_cycles == 0);
  photons_pd_out_record_low(4095);
  photons_pd_out_rebase();
  low = photons_pd_out_take_batch();
  assert(low.low_sample_count == 0 && low.low_sum == 0 && low.low_sum_squares == 0);
  // Reset only the simulated ADC bookkeeping before the existing HIGH tests.
  assert(starts == reads && starts == 21);
  starts = reads = 0;

  // A boundary sees completed conversions only, even if an edge already arrived.
  begin(0, 10000);
  auto b = photons_pd_out_take_batch();
  assert(b.sample_count == 0 && b.phase == 1);
  assert(b.high_start_count_total == 1 && b.high_complete_count_total == 0);
  complete();
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 1 && b.high_sum == 0 && b.high_sum_squares == 0);

  // Full scale and other readings delivered after a delayed handoff keep their
  // original first conversion. Unsigned timing also spans a DWT rollover.
  begin(4095, 0xfffffff0U);
  complete(late_service);
  begin(321, 20000);
  complete();
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 2 && b.high_sum == 4416);
  assert(b.high_sum_squares == 4095ULL * 4095 + 321ULL * 321);
  assert(b.high_delay_cycles_sum >= b.sample_count * minimum_delay);
  assert(b.high_delay_cycles_sum < b.sample_count * (minimum_delay + 24));
  assert(b.busy_edges == 0 && b.phase == 0 && b.adc_irq_enabled == 1);

  // Preempt the poll itself: COCO was clear at the status read, then service a
  // clock for longer than the timeout, crossing DWT rollover. The original
  // conversion has completed and the handoff must still consume it exactly once.
  begin(1729, 0xfffffe00U);
  preempt_after_busy_cycles = late_service;
  complete();
  assert(preempt_after_busy_cycles == 0);
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 1 && b.high_sum == 1729 && b.high_sum_squares == 1729ULL * 1729);
  assert(b.high_start_count_total == 4 && b.high_complete_count_total == 4);

  // Rebase excludes already completed observations, preserving the following
  // fragment. Sum of squares exceeds a 32-bit accumulator.
  begin(100, 30000); complete();
  photons_pd_out_rebase();
  for (uint32_t i = 0; i < 1000; ++i) {
    begin(4000, 40000U + i * 10000U);
    complete();
  }
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 1000 && b.high_sum == 4000000);
  assert(b.high_sum_squares == 16000000000ULL);
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 0 && b.high_sum == 0 && b.high_sum_squares == 0);
  assert(b.high_start_count_total == 1005 && b.high_complete_count_total == 1005);
  photons_pd_out_stop();
  assert(ADC2_HC0 == 31 && starts == reads && reads == 1005);
  // A hung conversion contributes no fake zero, never owns the next shot,
  // and does not poison a subsequent HIGH or prelaunch median.
  stuck = true;
  begin(4000, 0xfffffe00U);
  photons_pd_out_complete_isr();
  b = photons_pd_out_take_batch();
  assert(!converting && b.phase == 0 && b.sample_count == 0);
  assert(b.high_start_count_total == b.high_complete_count_total + 1);
  photons_pd_out_record_low(photons_pd_out_low_vote());
  assert(!converting && photons_pd_out_take_batch().low_sample_count == 0);
  stuck = false;
  input_code = 321;
  photons_pd_out_record_low(photons_pd_out_low_vote());
  begin(211, 70000);
  photons_pd_out_complete_isr();
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 1 && b.high_sum == 211);
  assert(b.low_sample_count == 1 && b.low_sum == 321);
  photons_pd_out_stop();
  std::cout << "PASS: ADC timeout recovery, one conversion per edge, late and preempted handoff, rollover, "
               "fragment ownership, zero/full scale, 64-bit moments, and rebase\n";
}
'''


def main():
    source = (FW / "photons_pd_out.cpp").read_text()
    for instruction in ("dsb", "dmb"):
        source = source.replace(
            f'__asm__ volatile ("{instruction}" ::: "memory");',
            '__asm__ volatile ("" ::: "memory");',
        )
    with tempfile.TemporaryDirectory(prefix="photons-pd-out-") as temp:
        temp = Path(temp)
        (temp / "Arduino.h").write_text(ARDUINO)
        (temp / "photons_pd_out.cpp").write_text(source)
        (temp / "test.cpp").write_text(HARNESS)
        binary = temp / "test"
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-Wall", "-Wextra",
                        "-I", str(temp), "-iquote", str(FW), str(temp / "test.cpp"),
                        "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    main()
