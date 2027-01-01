#include "integer_only.h"
#include "photons_pd_out.h"
#include "config.h"
#include "timepop.h"
#include <Arduino.h>

// Pin 40 / AD_B1_04 is channel 9 on either ADC. Own ADC2 so the existing
// foreground analogRead(20) (ADC1) cannot overwrite a pulse conversion.
static_assert(PHOTODIODE_ANALOG_PIN == 40, "PD OUT ADC2 channel requires pin 40");
static constexpr uint32_t PD_CHANNEL = 9U;
static constexpr uint32_t PD_NO_SAMPLE = UINT32_MAX;

enum class pd_phase_t : uint32_t { IDLE, SAMPLING_HIGH, QUARANTINED };
static pd_phase_t g_pd_phase = pd_phase_t::IDLE;
static uint32_t g_pd_launch_dwt, g_pd_high_timeout_cycles;
static uint32_t g_pd_conversion_timeout_cycles, g_pd_isr_budget_cycles;
// Only the foreground changes ADC custody and sample totals. CH1 writes
// hardware only; no ISR counters, seqlock or software-pended vector needed.
static photons_pd_out_batch_t g_pd_batch;

static uint32_t pd_cycles(uint32_t ns) {
  return (uint32_t)(((uint64_t)F_CPU_ACTUAL * ns + 999999999ULL) / 1000000000ULL);
}

static void pd_abort() {
  ADC2_HC0 = ADC_HC_ADCH(31);
  (void)ADC2_R0;
  __asm__ volatile ("dsb" ::: "memory");
}

static bool pd_wait_ready(uint32_t start, uint32_t budget) {
  while (!(ADC2_HS & ADC_HS_COCO0)) {
    // A higher priority clock can run between the poll and the elapsed-time check.
    if ((uint32_t)(ARM_DWT_CYCCNT - start) >= budget)
      return (ADC2_HS & ADC_HS_COCO0) != 0U;
  }
  return true;
}

static uint32_t pd_low_conversion() {
  const uint32_t start = ARM_DWT_CYCCNT;
  ADC2_HC0 = ADC_HC_ADCH(PD_CHANNEL);
  if (pd_wait_ready(start, g_pd_conversion_timeout_cycles)) return ADC2_R0;
  pd_abort();
  return PD_NO_SAMPLE;
}

uint32_t photons_pd_out_low_vote() {
  if (g_pd_phase == pd_phase_t::QUARANTINED) return PD_NO_SAMPLE;
  if (g_pd_phase != pd_phase_t::IDLE) __builtin_trap();
  uint32_t a = pd_low_conversion();
  if (a == PD_NO_SAMPLE) return PD_NO_SAMPLE;
  uint32_t b = pd_low_conversion();
  if (b == PD_NO_SAMPLE) return PD_NO_SAMPLE;
  uint32_t c = pd_low_conversion();
  if (c == PD_NO_SAMPLE) return PD_NO_SAMPLE;
  if (a > b) { const uint32_t t = a; a = b; b = t; }
  if (b > c) { const uint32_t t = b; b = c; c = t; }
  return a > b ? a : b;
}

void photons_pd_out_record_low(uint32_t vote) {
  if (vote == PD_NO_SAMPLE) return;
  ++g_pd_batch.low_sample_count;
  g_pd_batch.low_sum += vote;
  g_pd_batch.low_sum_squares += (uint64_t)vote * vote;
}

uint32_t photons_pd_out_isr_budget_cycles() {
  return g_pd_isr_budget_cycles;
}

void photons_pd_out_arm_high(uint32_t launch_dwt, uint32_t delay_gnss_ns) {
  if (g_pd_phase == pd_phase_t::QUARANTINED) return;
  if (g_pd_phase != pd_phase_t::IDLE) __builtin_trap();
  const int64_t launch_ns = timepop_action_gnss_at_dwt(launch_dwt);
  if (launch_ns < 0 || !timepop_action_arm_write_at(
          launch_ns + delay_gnss_ns, ADC2_HC0, ADC_HC_ADCH(PD_CHANNEL))) {
    ++g_pd_batch.high_arm_miss_total;
    return;
  }
  g_pd_phase = pd_phase_t::SAMPLING_HIGH;
  g_pd_launch_dwt = launch_dwt;
  // DWT is only a bounded wait watchdog. Scheduling is in GNSS nanoseconds.
  g_pd_high_timeout_cycles = pd_cycles(delay_gnss_ns) + g_pd_conversion_timeout_cycles;
}

void photons_pd_out_finish_high(bool returned, bool probe) {
  if (g_pd_phase != pd_phase_t::SAMPLING_HIGH) return;
  // The TTL timestamp was captured independently. An early foreground
  // delivery can precede the conversion; leave interrupts live while waiting.
  const bool ready = returned && pd_wait_ready(g_pd_launch_dwt, g_pd_high_timeout_cycles);
  timepop_action_result_t action;
  if (!timepop_action_take(&action)) {
    // The write may race cancellation. Always retire the actual result before
    // touching ADC2 or letting the next baseline conversion use the register.
    (void)timepop_action_cancel();
    if (!timepop_action_take(&action)) __builtin_trap();
  }
  // A stalled write can still reach ADC2_HC0. Leave ADC2 to DMA until a
  // hardware reset; neither stopping PHOTONS nor rebasing releases ownership.
  if (action.outcome == timepop_action_outcome_t::DMA_STALLED) {
    g_pd_phase = pd_phase_t::QUARANTINED;
    ++g_pd_batch.high_dma_miss_total;
    return;
  }
  g_pd_phase = pd_phase_t::IDLE;
  const bool written = action.outcome == timepop_action_outcome_t::WRITTEN;
  if (written) ++g_pd_batch.high_start_count_total;
  if (probe) {
    if (!written) ++g_pd_batch.high_dma_miss_total;
    pd_abort();
    return;
  }
  if (!returned) ++g_pd_batch.high_no_return_total;
  else if (!written) ++g_pd_batch.high_dma_miss_total;
  else if (!ready) ++g_pd_batch.high_timeout_total;
  else {
    const uint32_t high = ADC2_R0;
    ++g_pd_batch.sample_count;
    g_pd_batch.high_sum += high;
    g_pd_batch.high_sum_squares += (uint64_t)high * high;
    ++g_pd_batch.high_complete_count_total;
    return;
  }
  pd_abort();
}

void photons_pd_out_init() {
  if (g_pd_phase == pd_phase_t::QUARANTINED) return;
  if (F_CPU_ACTUAL == 0U) __builtin_trap();
  g_pd_conversion_timeout_cycles = pd_cycles(PHOTONS_PD_OUT_CONVERSION_TIMEOUT_NS);
  g_pd_isr_budget_cycles = pd_cycles(PHOTONS_PD_OUT_ISR_BUDGET_NS);
  pinMode(PHOTODIODE_ANALOG_PIN, INPUT_DISABLE);
  // Core startup has calibrated ADC2. Use single 12-bit conversions, shortest
  // acquisition, no hardware averaging. IPG/8 = 18.75 MHz at the 600 MHz build.
  // analogReadResolution/Averaging affect BOTH ADCs and must precede this setup.
  NVIC_DISABLE_IRQ(IRQ_ADC2);
  __asm__ volatile ("dsb" ::: "memory");
  ADC2_HC0 = ADC_HC_ADCH(31);
  ADC2_CFG = ADC_CFG_ADICLK(1) | ADC_CFG_ADIV(2) |
             ADC_CFG_MODE(2) | ADC_CFG_ADHSC;
  ADC2_GC = 0U;
  (void)ADC2_R0;
  NVIC_CLEAR_PENDING(IRQ_ADC2);
}

void photons_pd_out_stop() {
  photons_pd_out_finish_high(false);
  if (g_pd_phase != pd_phase_t::QUARANTINED) pd_abort();
}

static void pd_reset_fragment() {
  g_pd_batch.sample_count = g_pd_batch.high_sum = g_pd_batch.high_sum_squares = 0;
  g_pd_batch.low_sample_count = g_pd_batch.low_sum = g_pd_batch.low_sum_squares = 0;
}

void photons_pd_out_rebase() {
  photons_pd_out_finish_high(false);
  pd_reset_fragment();
}

photons_pd_out_batch_t photons_pd_out_take_batch() {
  photons_pd_out_batch_t out = g_pd_batch;
  pd_reset_fragment();
  out.phase = (uint32_t)g_pd_phase;
  if (g_pd_phase == pd_phase_t::QUARANTINED) return out;
  out.adc_hc0 = ADC2_HC0;
  out.adc_hs = ADC2_HS;
  out.adc_cfg = ADC2_CFG;
  out.adc_gc = ADC2_GC;
  out.adc_irq_enabled = NVIC_IS_ENABLED(IRQ_ADC2) ? 1U : 0U;
  return out;
}
