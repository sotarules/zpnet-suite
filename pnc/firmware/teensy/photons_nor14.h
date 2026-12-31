#pragma once

#include <stdint.h>

// Same pin and same DWT coordinate for both IRQ entries. The physical rise
// owns this fall until completion or expiry. OFF includes injected edges.
enum class nor14_result_t : uint8_t { OFF, MISSING, DELAYED, IRQ };
struct nor14_tail_t {
  nor14_result_t result = nor14_result_t::OFF;
  uint32_t rx_cycles = 0; // falling IRQ entry minus rising IRQ entry, modulo 2^32
};

// 600 MHz, 4 us MOD HIGH. Retain the 64-cycle GPIO write allowance.
// Reject detector widths outside 3..5 us independently of RAW admission.
static constexpr uint32_t NOR14_TX_MIN = 2400U;
static constexpr uint32_t NOR14_TX_MAX = NOR14_TX_MIN + 64U;
static constexpr uint32_t NOR14_RX_MIN = 1800U;
static constexpr uint32_t NOR14_RX_MAX = 3000U;

// Same-shot joint moments over accepted physical returns after reference
// acquisition, before the independent per-fragment CORE cut. R is rising
// flight in cycles. Keep the doubled falling coordinate for wire arithmetic.
// No per-race divisions, ADC predicates, or rounded ns on the capture path.
struct photons_nor14_t {
  uint32_t enabled = 0, changes = 0;
  uint32_t n = 0, missing_fall = 0, delayed_fall = 0;
  uint32_t width_outlier = 0, tx_outlier = 0;
  uint64_t r = 0, f2 = 0, rr = 0, ff4 = 0, rf2 = 0;
  uint64_t tx = 0, tx_sq = 0, rx2_sq = 0;
  uint32_t rx2_min = 0, rx2_max = 0;

  // Pool joint moments only for the selected rise bins at the fragment cut.
  void merge(const photons_nor14_t& b) {
    missing_fall += b.missing_fall;
    delayed_fall += b.delayed_fall;
    width_outlier += b.width_outlier;
    tx_outlier += b.tx_outlier;
    if (!b.n) return;
    if (!n || b.rx2_min < rx2_min) rx2_min = b.rx2_min;
    if (b.rx2_max > rx2_max) rx2_max = b.rx2_max;
    n += b.n;
    r += b.r; f2 += b.f2; rr += b.rr; ff4 += b.ff4; rf2 += b.rf2;
    tx += b.tx; tx_sq += b.tx_sq; rx2_sq += b.rx2_sq;
  }

  void observe(uint32_t rise, uint32_t tx_cycles, nor14_tail_t tail) {
    switch (tail.result) {
      case nor14_result_t::OFF: return;
      case nor14_result_t::MISSING: ++missing_fall; return;
      case nor14_result_t::DELAYED: ++delayed_fall; return;
      case nor14_result_t::IRQ: break;
    }
    if (tail.rx_cycles < NOR14_RX_MIN || tail.rx_cycles > NOR14_RX_MAX) {
      ++width_outlier;
      return;
    }
    if (tx_cycles < NOR14_TX_MIN || tx_cycles > NOR14_TX_MAX || tx_cycles >= rise) {
      ++tx_outlier;
      return;
    }
    // Falling flight = RX fall IRQ - actual MOD LOW. Subtract this shot's
    // measured TX width, including the MOD LOW write, never the nominal 4 us.
    const uint32_t rx2 = 2U * tail.rx_cycles;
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
  }
};
