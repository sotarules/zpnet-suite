#pragma once

#include <stdint.h>

// Low word of a continuously tended physical tick count is the QuadTimer CNTR.
inline uint64_t clocks_ratio_extend(uint64_t ticks, uint16_t low) {
  return ticks + static_cast<uint16_t>(low - static_cast<uint16_t>(ticks));
}

struct clocks_ratio_counts_t {
  uint64_t gnss_ns = 0;
  uint64_t ocxo1_ns = 0;
  uint64_t ocxo2_ns = 0;
};

struct clocks_ratio_sample_t {
  clocks_ratio_counts_t counts{};
  uint32_t generation = 0;  // A new physical counting span after missed tending.
  uint32_t sequence = 0;    // Physical PPS ISR entries, including observer gaps.
};

struct clocks_ratio_totals_t {
  uint64_t n = 0;
  clocks_ratio_counts_t elapsed{};
};

struct clocks_campaign_ratio_t {
  clocks_ratio_totals_t totals{};
  clocks_ratio_sample_t previous{};

  void observe(const clocks_ratio_sample_t& sample) {
    // A missing observation does not break custody of the hardware counters.
    // A changed heartbeat generation does.
    if (sample.generation == 0) return;
    if (sample.generation == previous.generation) {
      totals.n += static_cast<uint32_t>(sample.sequence - previous.sequence);
      totals.elapsed.gnss_ns += sample.counts.gnss_ns - previous.counts.gnss_ns;
      totals.elapsed.ocxo1_ns += sample.counts.ocxo1_ns - previous.counts.ocxo1_ns;
      totals.elapsed.ocxo2_ns += sample.counts.ocxo2_ns - previous.counts.ocxo2_ns;
    }
    previous = sample;
  }
};
