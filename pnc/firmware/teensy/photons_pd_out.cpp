#include "integer_only.h"
#include "photons_pd_out.h"
#include "config.h"
#include <Arduino.h>

// Pin 40 / AD_B1_04 is channel 9 on either ADC. Own ADC2 so the existing
// foreground analogRead(20) (ADC1) cannot overwrite a pulse conversion.
static_assert(PHOTODIODE_ANALOG_PIN == 40, "PD OUT ADC2 channel requires pin 40");
static constexpr uint32_t PD_CHANNEL = 9U;

enum class pd_phase_t : uint32_t { IDLE, SAMPLING_HIGH };
static volatile pd_phase_t g_pd_phase = pd_phase_t::IDLE;
// Computed before acquisition, using the configured CPU clock.
static uint32_t g_pd_high_delay_cycles;
static uint32_t g_pd_conversion_timeout_cycles;
static uint32_t g_pd_isr_budget_cycles;
static volatile uint32_t g_pd_busy_edges;
static volatile uint32_t g_pd_high_start_count;
static volatile uint32_t g_pd_high_complete_count;
// Priority 0 owns one pending conversion. The ADC2 handoff alone writes totals.
// The GPIO first-edge gate stays closed until foreground admits the next shot.
// Batch/report boundaries run in foreground with the handoff unmasked.
static uint32_t g_pd_pending_entry_dwt, g_pd_pending_start_dwt;
// Foreground takes a seqlock copy of completed totals.
static volatile uint32_t g_pd_generation;
static volatile photons_pd_out_batch_t g_pd_totals;
static photons_pd_out_batch_t g_pd_previous;
// The cadence service and fragment publisher share one foreground owner.
// LOW has no ISR writer and never participates in the HIGH seqlock.
static uint64_t g_pd_low_count, g_pd_low_sum, g_pd_low_squares;

// Every 12-bit result, including both rails, is a witness. Only a missing
// conversion is omitted; abort and drain it before ADC2 changes owners.
static constexpr uint32_t PD_NO_SAMPLE = UINT32_MAX;
static uint32_t pd_result(uint32_t start) {
  while (!(ADC2_HS & ADC_HS_COCO0)) {
    // CLOCKS may preempt either poll. Recheck before discarding a late result.
    if ((uint32_t)(ARM_DWT_CYCCNT - start) >= g_pd_conversion_timeout_cycles &&
        !(ADC2_HS & ADC_HS_COCO0)) {
      ADC2_HC0 = ADC_HC_ADCH(31);
      (void)ADC2_R0;
      return PD_NO_SAMPLE;
    }
  }
  return ADC2_R0;
}

static uint32_t pd_low_conversion() {
  const uint32_t start = ARM_DWT_CYCCNT;
  ADC2_HC0 = ADC_HC_ADCH(PD_CHANNEL);
  return pd_result(start);
}

uint32_t photons_pd_out_low_vote() {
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
  ++g_pd_low_count;
  g_pd_low_sum += vote;
  g_pd_low_squares += (uint64_t)vote * vote;
}

uint32_t photons_pd_out_isr_budget_cycles() {
  return g_pd_isr_budget_cycles;
}

void photons_pd_out_high_isr(uint32_t edge_entry_dwt) {
  if (g_pd_phase != pd_phase_t::IDLE) {
    g_pd_busy_edges++;
    __builtin_trap(); // never overwrite an unread physical measurement
  }
  g_pd_phase = pd_phase_t::SAMPLING_HIGH;
  g_pd_high_start_count++;
  // Preserve the trigger's minimum delay from the immutable lap timestamp.
  while ((uint32_t)(ARM_DWT_CYCCNT - edge_entry_dwt) < g_pd_high_delay_cycles) {}
  const uint32_t start = ARM_DWT_CYCCNT;
  ADC2_HC0 = ADC_HC_ADCH(PD_CHANNEL); // AIEN clear: no hardware completion IRQ
  g_pd_pending_entry_dwt = edge_entry_dwt;
  g_pd_pending_start_dwt = start;
}

void photons_pd_out_complete_isr() {
  if (g_pd_phase != pd_phase_t::SAMPLING_HIGH) __builtin_trap();
  const uint32_t entry = g_pd_pending_entry_dwt;
  const uint32_t start = g_pd_pending_start_dwt;
  const uint32_t high = pd_result(start);
  if (high == PD_NO_SAMPLE) {
    // The queued TTL timestamp is independent. Starts minus completions
    // continues to expose a lost conversion after returning to IDLE.
    g_pd_phase = pd_phase_t::IDLE;
    __asm__ volatile ("dsb" ::: "memory");
    return;
  }
  const uint32_t delay = start - entry;
  g_pd_generation++;
  __asm__ volatile ("dmb" ::: "memory");
  g_pd_totals.sample_count++;
  g_pd_totals.high_sum += high;
  g_pd_totals.high_sum_squares += high * high;
  g_pd_totals.high_delay_cycles_sum += delay;
  __asm__ volatile ("dmb" ::: "memory");
  g_pd_generation++;
  g_pd_high_complete_count++;
  g_pd_phase = pd_phase_t::IDLE;
  __asm__ volatile ("dsb" ::: "memory");
}

void photons_pd_out_init() {
  if (F_CPU_ACTUAL == 0U) __builtin_trap();
  g_pd_high_delay_cycles = (uint32_t)(
      ((uint64_t)F_CPU_ACTUAL * PHOTONS_PD_OUT_HIGH_DELAY_NS + 999999999ULL) /
      1000000000ULL); // round up: the target is a minimum
  g_pd_conversion_timeout_cycles = (uint32_t)(
      ((uint64_t)F_CPU_ACTUAL * PHOTONS_PD_OUT_CONVERSION_TIMEOUT_NS + 999999999ULL) /
      1000000000ULL);
  g_pd_isr_budget_cycles = (uint32_t)(
      ((uint64_t)F_CPU_ACTUAL * PHOTONS_PD_OUT_ISR_BUDGET_NS + 999999999ULL) /
      1000000000ULL);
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
  interrupt_adc_high_configure();
}

void photons_pd_out_stop() {
  // Caller has stopped PHOTODIODE. Pending completion must run before this
  // foreground callback; never cancel an outstanding measurement.
  if (g_pd_phase != pd_phase_t::IDLE) __builtin_trap();
  __asm__ volatile ("dsb" ::: "memory");
  ADC2_HC0 = ADC_HC_ADCH(31);
  (void)ADC2_R0;
  NVIC_CLEAR_PENDING(IRQ_ADC2);
  __asm__ volatile ("dsb" ::: "memory");
}

static photons_pd_out_batch_t pd_snapshot() {
  photons_pd_out_batch_t out;
  for (;;) {
    const uint32_t before = g_pd_generation;
    if (before & 1U) continue;
    __asm__ volatile ("dmb" ::: "memory");
    out.sample_count = g_pd_totals.sample_count;
    out.high_sum = g_pd_totals.high_sum;
    out.high_sum_squares = g_pd_totals.high_sum_squares;
    out.high_delay_cycles_sum = g_pd_totals.high_delay_cycles_sum;
    __asm__ volatile ("dmb" ::: "memory");
    if (before == g_pd_generation) break;
  }
  out.low_sample_count = g_pd_low_count;
  out.low_sum = g_pd_low_sum;
  out.low_sum_squares = g_pd_low_squares;
  out.busy_edges = g_pd_busy_edges;
  return out;
}

void photons_pd_out_rebase() {
  g_pd_previous = pd_snapshot();
}

photons_pd_out_batch_t photons_pd_out_take_batch() {
  const auto now = pd_snapshot();
  photons_pd_out_batch_t out;
  out.sample_count = now.sample_count - g_pd_previous.sample_count;
  out.high_sum = now.high_sum - g_pd_previous.high_sum;
  out.high_sum_squares = now.high_sum_squares - g_pd_previous.high_sum_squares;
  out.high_delay_cycles_sum = now.high_delay_cycles_sum - g_pd_previous.high_delay_cycles_sum;
  out.low_sample_count = now.low_sample_count - g_pd_previous.low_sample_count;
  out.low_sum = now.low_sum - g_pd_previous.low_sum;
  out.low_sum_squares = now.low_sum_squares - g_pd_previous.low_sum_squares;
  out.busy_edges = now.busy_edges - g_pd_previous.busy_edges;
  out.high_start_count_total = g_pd_high_start_count;
  out.high_complete_count_total = g_pd_high_complete_count;
  out.phase = (uint32_t)g_pd_phase;
  out.adc_hc0 = ADC2_HC0;
  out.adc_hs = ADC2_HS;
  out.adc_cfg = ADC2_CFG;
  out.adc_gc = ADC2_GC;
  out.adc_irq_enabled = NVIC_IS_ENABLED(IRQ_ADC2) ? 1U : 0U;
  g_pd_previous = now;
  return out;
}
