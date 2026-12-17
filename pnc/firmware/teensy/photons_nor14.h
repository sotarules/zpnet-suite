#pragma once

#include <stdint.h>

// Characterization only. A packet retains its own falling observation.
// Times below are DWT offsets from the immutable pin-34 rising ISR entry.
// GPIO2 samples are software observations, with unknown pad and bus latency.
enum class nor14_result_t : uint8_t { OFF, LOW_FIRST, TIMEOUT, BRACKET };
struct nor14_tail_t {
  nor14_result_t result = nor14_result_t::OFF;
  uint16_t before_high = 0;  // before the last read returning HIGH
  uint16_t after_low = 0;    // after the first subsequent read returning LOW
  uint8_t phase = 0;
};

// The deadline includes work already done in the ISR. Never wait for a rise,
// re-arm the interrupt, or search a later pulse for a missing fall.
static constexpr uint32_t NOR14_LIMIT = 900U; // 1.5 us at 600 MHz
static constexpr uint32_t NOR14_MAX_SPAN = 128U;
template<class Clock, class Pin>
static inline nor14_tail_t nor14_observe(uint32_t entry, Clock now, Pin high) {
  uint32_t before = now() - entry;
  uint32_t last = 0;
  bool seen = false;
  while (before < NOR14_LIMIT) {
    if (!high()) {
      const uint32_t after = now() - entry;
      if (after > NOR14_LIMIT) break;
      if (!seen) return {nor14_result_t::LOW_FIRST};
      return {nor14_result_t::BRACKET, (uint16_t)last, (uint16_t)after};
    }
    seen = true;
    last = before;
    before = now() - entry;
  }
  return {nor14_result_t::TIMEOUT};
}

// Same-shot joint moments over accepted physical returns after reference
// acquisition, before the independent per-fragment CORE cut. R is rising
// flight in cycles. F2 is twice the falling flight (retains half cycles).
// No per-race divisions, ADC predicates, or rounded ns on the capture path.
struct photons_nor14_t {
  uint32_t enabled = 0, changes = 0;
  uint32_t n = 0, low_first = 0, timeout = 0, wide = 0, tx_outlier = 0;
  uint64_t r = 0, f2 = 0, rr = 0, ff4 = 0, rf2 = 0;
  uint64_t tx = 0, tx_sq = 0, rx2_sq = 0;
  // Short versus long polling offsets provide a quantization cross-check.
  // Retain one subset. Its complement is recoverable by subtraction.
  uint32_t short_n = 0;
  uint64_t short_rx2 = 0, short_tx = 0;
  uint64_t span = 0;
  uint32_t span_max = 0, rx2_min = 0, rx2_max = 0;

  void observe(uint32_t rise, uint32_t tx_cycles, nor14_tail_t tail) {
    switch (tail.result) {
      case nor14_result_t::OFF: return; // Includes synthetic injection.
      case nor14_result_t::LOW_FIRST: ++low_first; return;
      case nor14_result_t::TIMEOUT: ++timeout; return;
      case nor14_result_t::BRACKET: break;
    }
    const uint32_t width = tail.after_low - tail.before_high;
    if (width > span_max) span_max = width;
    if (width > NOR14_MAX_SPAN) { ++wide; return; }
    // Reject a stretched MOD write from this diagnostic alone. Both launch
    // coordinates are DWT reads immediately following the respective writes.
    if (tx_cycles < 300U || tx_cycles > 364U || tx_cycles >= rise) {
      ++tx_outlier;
      return;
    }
    const uint32_t rx2 = tail.before_high + tail.after_low;
    const uint32_t fall2 = 2U * (rise - tx_cycles) + rx2;
    if (!n || rx2 < rx2_min) rx2_min = rx2;
    if (rx2 > rx2_max) rx2_max = rx2;
    ++n;
    r += rise;
    f2 += fall2;
    rr += (uint64_t)rise * rise;
    ff4 += (uint64_t)fall2 * fall2;
    rf2 += (uint64_t)rise * fall2;
    tx += tx_cycles;
    tx_sq += (uint64_t)tx_cycles * tx_cycles;
    rx2_sq += (uint64_t)rx2 * rx2;
    span += width;
    if (tail.phase < 4U) {
      ++short_n;
      short_rx2 += rx2;
      short_tx += tx_cycles;
    }
  }
};
