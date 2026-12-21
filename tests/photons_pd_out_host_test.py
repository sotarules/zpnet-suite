#!/usr/bin/env python3
"""Run production PD OUT against simulated ADC, DWT and CH1 action service.

Run: zt photons_pd_out_host_test
Needs a C++17 host compiler (CXX, default g++), no hardware or database.
ARM barrier instructions are replaced for the host; production
single-conversion acquisition and fragment accounting run unchanged.
The fake TimePop controls register-write timing, misses and ownership.
This tests software ordering, not DMA routing or physical aperture.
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
static bool adc_irq_enabled = true;
static void run_dma();
struct CycleCounter {
  uint32_t value = 0;
  operator uint32_t() { const auto out = value; value += 12U; return out; }
} ARM_DWT_CYCCNT;
static uint32_t ADC2_CFG, ADC2_GC;
static uint32_t input_code, sampled_code, starts, reads, conversion_start;
static const uint32_t* pending_inputs = nullptr;
static uint32_t preempt_after_busy_cycles;
static constexpr uint32_t conversion_cycles = 1020;
static bool converting, stuck, quarantined;
struct Control {
  uint32_t value = 31U;
  void operator=(uint32_t v) {
    assert(!quarantined);
    value = v;
    if (v == 31U) { converting = false; return; }
    assert(v == 9U && !converting);
    ++starts;
    conversion_start = ARM_DWT_CYCCNT.value;
    sampled_code = pending_inputs ? *pending_inputs++ : input_code;
    converting = true;
  }
  operator volatile uint32_t&() { assert(!quarantined); return value; }
} ADC2_HC0;
struct Status {
  operator uint32_t() const {
    assert(!quarantined);
    run_dma();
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
    assert(!quarantined);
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

static constexpr uint32_t cycles_for_ns(uint32_t ns) {
  return (uint64_t(F_CPU_ACTUAL) * ns + 999999999ULL) / 1000000000ULL;
}
static_assert(PHOTONS_RACE_PULSE_NS == 4000 && cycles_for_ns(PHOTONS_RACE_PULSE_NS) == 2400);
static constexpr uint32_t late_service = cycles_for_ns(PHOTONS_PD_OUT_CONVERSION_TIMEOUT_NS)
                                         + conversion_cycles;
static constexpr int64_t gnss_epoch_ns = 3987201000000017LL;
static constexpr uint32_t delay_ns = PHOTONS_PD_OUT_HIGH_DELAY_NS;
static_assert(delay_ns == 4700);
static uint32_t launch, target, arms, takes, cancels;
static bool anchored = true, late_arm, dma_off, occupied, hide_done;
static auto outcome = timepop_action_outcome_t::NONE;

int64_t timepop_action_gnss_at_dwt(uint32_t dwt) {
  assert(dwt == launch);
  return anchored ? gnss_epoch_ns : -1;
}

bool timepop_action_arm_write_at(int64_t ns, volatile uint32_t& dest, uint32_t value) {
  ++arms;
  assert(ns == gnss_epoch_ns + delay_ns && &dest == &ADC2_HC0.value && value == 9U);
  if (occupied || late_arm) return false;
  assert(!converting);
  target = launch + cycles_for_ns(uint32_t(ns - gnss_epoch_ns));
  occupied = true;
  outcome = timepop_action_outcome_t::NONE;
  return true;
}

static void run_dma() {
  if (occupied && outcome == timepop_action_outcome_t::NONE && !dma_off &&
      int32_t(ARM_DWT_CYCCNT.value - target) >= 0) {
    ADC2_HC0 = 9U;
    conversion_start = target;
    outcome = timepop_action_outcome_t::WRITTEN;
  }
}

bool timepop_action_cancel() {
  ++cancels;
  assert(occupied);
  run_dma();
  hide_done = false;
  if (outcome != timepop_action_outcome_t::NONE) return false;
  outcome = timepop_action_outcome_t::CANCELLED;
  return true;
}

bool timepop_action_take(timepop_action_result_t* result) {
  ++takes;
  assert(occupied);
  run_dma();
  if (hide_done || outcome == timepop_action_outcome_t::NONE) return false;
  result->outcome = outcome;
  if (outcome == timepop_action_outcome_t::DMA_STALLED) quarantined = true;
  occupied = false;
  return true;
}

static void begin(uint32_t code, uint32_t mod) {
  input_code = code;
  launch = mod;
  ARM_DWT_CYCCNT.value = launch + cycles_for_ns(700);
  const auto before = starts;
  photons_pd_out_arm_high(launch, delay_ns);
  assert(starts == before && !converting); // no synchronous HIGH write
}

static void complete(uint32_t elapsed = 0) {
  const auto before = reads;
  ARM_DWT_CYCCNT.value = target + elapsed;
  run_dma();
  input_code = 4095U - sampled_code; // the pulse is gone when software reads R0
  photons_pd_out_finish_high(true);
  assert(reads == before + 1 && !converting && !occupied);
  photons_pd_out_finish_high(false); // subsequent close cannot consume twice
}

int main() {
  photons_pd_out_init();
  assert(analog_pin == 40 && analog_mode == INPUT_DISABLE && !adc_irq_enabled);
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

  // A boundary reports completed samples only. An early foreground return
  // can precede the scheduled write and must not start another conversion.
  begin(0, 10000);
  auto b = photons_pd_out_take_batch();
  assert(b.sample_count == 0 && b.phase == 1);
  assert(b.high_start_count_total == 0 && b.high_complete_count_total == 0);
  photons_pd_out_finish_high(true);
  assert(!occupied && starts == 1 && reads == 1 && takes == 1);
  assert(conversion_start == target);
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 1 && b.high_sum == 0 && b.high_sum_squares == 0);
  assert(b.high_start_count_total == 1 && b.high_complete_count_total == 1);

  // Full scale and other readings delivered late keep the first conversion.
  // A DMA write that wins a race with cancel still retires exactly once.
  begin(4095, 0xfffffff0U);
  complete(late_service);
  begin(321, 20000);
  hide_done = true;
  complete();
  assert(cancels == 1 && takes == 4);
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 2 && b.high_sum == 4416);
  assert(b.high_sum_squares == 4095ULL * 4095 + 321ULL * 321);
  assert(b.busy_edges == 0 && b.phase == 0 && b.adc_irq_enabled == 0);

  // Preempt the poll itself: COCO was clear at the status read, then service a
  // clock for longer than the timeout, crossing DWT rollover. The original
  // conversion has completed and the handoff must still consume it exactly once.
  begin(1729, 0xfffffe00U - cycles_for_ns(delay_ns));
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
  // No anchor or too little lead: own nothing. A competing client keeps
  // its result even if we get an optical edge, rebase or stop.
  const auto prior_arms = arms, prior_takes = takes;
  anchored = false;
  begin(11, 70100);
  assert(arms == prior_arms);
  photons_pd_out_finish_high(true);
  anchored = true;
  late_arm = true;
  begin(12, 70200);
  late_arm = false;
  photons_pd_out_finish_high(true);
  occupied = true;
  begin(13, 70300);
  photons_pd_out_finish_high(true);
  photons_pd_out_rebase();
  photons_pd_out_stop();
  assert(occupied && takes == prior_takes);
  occupied = false;
  b = photons_pd_out_take_batch();
  assert(!b.sample_count && b.high_arm_miss_total == 3);

  // Cancellation before compare, a full conversion with no return, a
  // still-pending shot at rebase, and stop must not leak readings into LOW.
  begin(14, 80000);
  photons_pd_out_finish_high(false);
  assert(!converting && !occupied && starts == 1005);
  begin(15, 90000);
  ARM_DWT_CYCCNT.value = target + late_service;
  photons_pd_out_finish_high(false);
  assert(!converting && !occupied && starts == 1006);
  begin(16, 100000);
  ARM_DWT_CYCCNT.value = target + 100;
  photons_pd_out_rebase();
  assert(!converting && !occupied);
  begin(17, 110000);
  photons_pd_out_stop();
  assert(!converting && !occupied && ADC2_HC0 == 31);
  b = photons_pd_out_take_batch();
  assert(!b.sample_count && b.high_no_return_total == 4);
  assert(b.high_start_count_total == 1007 && b.high_complete_count_total == 1005);

  // No DMA request, then a client cancelled by epoch change: no waiting on
  // take() in a loop, no fabricated zero and no DMA ownership left behind.
  dma_off = true;
  begin(18, 0xfffffe00U);
  const auto before_miss = takes;
  photons_pd_out_finish_high(true);
  assert(!occupied && !converting && takes == before_miss + 2);
  assert(uint32_t(ARM_DWT_CYCCNT.value - target) < late_service);
  dma_off = false;
  begin(19, 130000);
  assert(timepop_action_cancel());
  photons_pd_out_finish_high(true);
  b = photons_pd_out_take_batch();
  assert(!occupied && !converting && !b.sample_count && b.high_dma_miss_total == 2);

  // Failed conversion despite a successful DMA write. The next LOW vote
  // and HIGH sample are independent and must both recover.
  stuck = true;
  begin(4000, 0xfffffe00U);
  photons_pd_out_finish_high(true);
  b = photons_pd_out_take_batch();
  assert(!occupied && !converting && !b.phase && !b.sample_count && b.high_timeout_total == 1);
  assert(b.high_start_count_total == 1008 && b.high_complete_count_total == 1005);
  photons_pd_out_record_low(photons_pd_out_low_vote());
  assert(!converting && photons_pd_out_take_batch().low_sample_count == 0);
  stuck = false;
  input_code = 321;
  photons_pd_out_record_low(photons_pd_out_low_vote());
  begin(211, 140000);
  complete();
  b = photons_pd_out_take_batch();
  assert(b.sample_count == 1 && b.high_sum == 211);
  assert(b.low_sample_count == 1 && b.low_sum == 321);
  photons_pd_out_stop();

  // A stalled write retains its destination until hardware reset. No more
  // register access, rearming or synthetic samples, even across a restart.
  begin(312, 150000);
  const auto last_arm = arms;
  outcome = timepop_action_outcome_t::DMA_STALLED;
  photons_pd_out_stop();
  assert(quarantined && !occupied);
  photons_pd_out_init();
  photons_pd_out_rebase();
  photons_pd_out_record_low(photons_pd_out_low_vote());
  photons_pd_out_arm_high(160000, delay_ns);
  photons_pd_out_finish_high(true);
  photons_pd_out_stop();
  b = photons_pd_out_take_batch();
  assert(b.phase == 2 && b.high_dma_miss_total == 3 && arms == last_arm);
  assert(!b.sample_count && !b.low_sample_count);
  std::cout << "PASS: scheduled HIGH, held result, timeout, cancellation, DMA quarantine, "
               "LOW median, rollover, preemption, fragment cuts, rails, 64-bit moments and rebase\n";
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
