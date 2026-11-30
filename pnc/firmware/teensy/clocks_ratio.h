#pragma once

#include <stdint.h>

struct clocks_ratio_counts_t {
  uint64_t gnss_ns = 0;
  uint64_t ocxo1_ns = 0;
  uint64_t ocxo2_ns = 0;
};

struct clocks_ratio_sample_t {
  clocks_ratio_counts_t counts{};
  uint32_t generation = 0;  // Installed Alpha epoch.
  uint32_t sequence = 0;    // Selected PPS/VCLOCK edge sequence.
  uint32_t ocxo1_intervals = 0;  // Lifetime refined_interval_accept_count.
  uint32_t ocxo2_intervals = 0;
};

struct clocks_ratio_totals_t {
  uint64_t n = 0;
  clocks_ratio_counts_t elapsed{};
};

struct clocks_campaign_ratio_t {
  clocks_ratio_totals_t totals{};
  clocks_ratio_sample_t previous{};

  void observe(const clocks_ratio_sample_t& sample) {
    if (sample.generation == 0) return;
    if (sample.generation == previous.generation) {
      if (sample.counts.gnss_ns <= previous.counts.gnss_ns) return;
      const uint32_t span = sample.sequence - previous.sequence;
      // A skipped consumer row still has two measured endpoints. A missing
      // Alpha interval breaks the span even when both endpoints look plausible.
      if (sample.ocxo1_intervals - previous.ocxo1_intervals == span &&
          sample.ocxo2_intervals - previous.ocxo2_intervals == span) {
        totals.n += span;
        totals.elapsed.gnss_ns += sample.counts.gnss_ns - previous.counts.gnss_ns;
        totals.elapsed.ocxo1_ns += sample.counts.ocxo1_ns - previous.counts.ocxo1_ns;
        totals.elapsed.ocxo2_ns += sample.counts.ocxo2_ns - previous.counts.ocxo2_ns;
      }
    }
    previous = sample;
  }
};
