#pragma once

#include <stdint.h>

// Physical PD OUT HIGH samples, independent of flight-time acceptance. A sample
// is triggered in the photodiode ISR and collected by a software handoff below the CLOCKS tiers.
// Counts are raw 12-bit ADC codes; delay measurements bracket software triggers,
// not the ADC aperture.

struct photons_pd_out_batch_t {
  uint64_t sample_count = 0;
  uint64_t high_sum = 0;
  uint64_t high_sum_squares = 0; // exact raw-code second moment for HIGH witness
  uint64_t high_delay_cycles_sum = 0;
  // Independent prelaunch baseline votes; never inferred from a return edge.
  uint64_t low_sample_count = 0;
  uint64_t low_sum = 0;
  uint64_t low_sum_squares = 0;
  uint32_t busy_edges = 0;
  // Lifetime stage counters and live foreground register observations.
  // These are diagnostic observations, not an atomic hardware snapshot.
  uint32_t high_start_count_total = 0;
  uint32_t high_complete_count_total = 0;
  uint32_t phase = 0; // 0=IDLE, 1=SAMPLING_HIGH
  uint32_t adc_hc0 = 0, adc_hs = 0, adc_cfg = 0, adc_gc = 0;
  uint32_t adc_irq_enabled = 0;
};

// Boot, before activation. ADC2 hardware interrupt generation stays disabled.
void photons_pd_out_init();
// Foreground only: previous receive window withdrawn, ADC2 idle, laser LOW.
// Capture before launch admission, then record only if that launch takes place.
// Pass the vote through unchanged; record_low omits an incomplete median.
uint32_t photons_pd_out_low_vote();
void photons_pd_out_record_low(uint32_t vote);
// Physical GPIO ISR only, after its immutable timestamp and entry diagnostics.
void photons_pd_out_high_isr(uint32_t edge_entry_dwt);
// Software-pended ADC2 IRQ only. All CLOCKS tiers can preempt this wait.
void photons_pd_out_complete_isr();
// process_interrupt owns vector installation and interrupt priority.
void interrupt_adc_high_configure();
// Foreground, after the detector is stopped and its software handoff drained.
void photons_pd_out_stop();
// Foreground publisher boundaries; no masking of CLOCKS/PHOTODIODE interrupts.
// Rebase excludes samples collected before this publication period.
// This voltage witness is not part of the deterministic lap-recovery accumulators.
void photons_pd_out_rebase();
photons_pd_out_batch_t photons_pd_out_take_batch();
// Extra residence reserved after the receive horizon by quiet launch admission.
uint32_t photons_pd_out_isr_budget_cycles();
