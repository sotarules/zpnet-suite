#pragma once

#include <stdint.h>

// The HIGH witness is a single launch-scheduled ADC2 sample associated with
// a physical return. It never selects, adjusts or invalidates a flight time.
struct photons_pd_out_batch_t {
  uint64_t sample_count = 0;
  uint64_t high_sum = 0;
  uint64_t high_sum_squares = 0; // exact raw-code second moment for HIGH witness
  // Independent prelaunch baseline votes; never inferred from a return edge.
  uint64_t low_sample_count = 0;
  uint64_t low_sum = 0;
  uint64_t low_sum_squares = 0;
  uint32_t high_delay_target_ns = 0; // frozen when the fragment closes
  uint32_t busy_edges = 0; // retained for older readers; no edge-triggered ADC
  // Lifetime stage counters and live foreground register observations.
  // These are diagnostic observations, not an atomic hardware snapshot.
  uint32_t high_start_count_total = 0;    // confirmed DMA writes at retirement
  uint32_t high_complete_count_total = 0; // readings retained with a return
  uint32_t high_arm_miss_total = 0;
  uint32_t high_no_return_total = 0;
  uint32_t high_timeout_total = 0;
  uint32_t high_dma_miss_total = 0;
  uint32_t phase = 0; // 0=IDLE, 1=SAMPLING_HIGH, 2=QUARANTINED (no register reads)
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
// One foreground owner from the actual MOD launch to return delivery or close.
// A missed arm does not own TimePop. Closing an already retired shot is a no-op.
void photons_pd_out_arm_high(uint32_t launch_dwt, uint32_t delay_gnss_ns);
// A probe retires the same ADC action without reporting a miss or a voltage.
void photons_pd_out_finish_high(bool returned, bool probe = false);
void photons_pd_out_stop();
// The publisher takes completed observations only. Rebase discards any
// outstanding pre-epoch shot as well as prior fragment observations.
void photons_pd_out_rebase();
photons_pd_out_batch_t photons_pd_out_take_batch();
// Extra residence reserved after the receive horizon by quiet launch admission.
uint32_t photons_pd_out_isr_budget_cycles();
