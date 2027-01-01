#pragma once

#include <stdint.h>
#include <string.h>

enum class draconian_state_t : uint8_t {
  EMPTY, THIN, CLIPPED, WIDE, JUMP, SPLIT, KEEP, WARMUP, ACQUIRED, RECOVERED, RESET, BYPASS
};

static constexpr uint32_t PHOTONS_ENVELOPE_BINS = 128U;
struct photons_envelope_histogram_t {
  uint32_t bins[PHOTONS_ENVELOPE_BINS]{};
  uint32_t origin_cycles = 0U;
  uint64_t count = 0ULL;
  uint64_t underflow = 0ULL;
  uint64_t overflow = 0ULL;
  uint32_t underflow_max_cycles = 0U; // meaningful only with underflow count
  uint32_t overflow_min_cycles = 0U;  // meaningful only with overflow count
};

// DRACONIAN IV: choose by mass, never by position or previous seconds.
// As in V3, two empty bins may occur inside a population; three separate it.
// The window is only a representation of the distribution, not a time gate.
inline __attribute__((always_inline)) draconian_state_t draconian_largest(
    const photons_envelope_histogram_t& h, uint32_t& lo, uint32_t& hi) {
  constexpr uint32_t BINS = PHOTONS_ENVELOPE_BINS;
  lo = hi = 0U;
  if (!h.count) return draconian_state_t::EMPTY;
  uint64_t best = 0ULL;
  uint64_t censored = h.underflow > h.overflow ? h.underflow : h.overflow;
  for (uint32_t i = 0U; i < BINS;) {
    if (!h.bins[i]) { ++i; continue; }
    const uint32_t first = i;
    uint32_t last = i;
    uint64_t n = 0ULL;
    for (; i < BINS && i <= last + 3U; ++i) {
      if (!h.bins[i]) continue;
      last = i;
      n += h.bins[i];
    }
    // Conservative upper bound for a population that could continue outside
    // the window. Do not claim a complete winner if that bound can beat it.
    const uint64_t tails = (first < 3U ? h.underflow : 0ULL) +
        (last + 3U >= BINS ? h.overflow : 0ULL);
    if (tails && n + tails > censored) censored = n + tails;
    // Exactly equal masses resolve to the first (earlier) population.
    if (n > best) {
      best = n;
      lo = h.origin_cycles + first;
      hi = h.origin_cycles + last;
    }
  }
  if (!best || censored >= best) {
    lo = hi = 0U;
    return draconian_state_t::CLIPPED;
  }
  return draconian_state_t::KEEP;
}

// DRACONIAN V. Use IV's winning population and censoring decision, then
// descend each side of its tallest bin. Equal maxima favor the earlier bin.
inline __attribute__((always_inline)) draconian_state_t draconian_peak(
    const photons_envelope_histogram_t& h, uint32_t& lo, uint32_t& hi) {
  const auto state = draconian_largest(h, lo, hi);
  if (state != draconian_state_t::KEEP) return state;
  const int first = lo - h.origin_cycles, last = hi - h.origin_cycles;
  int peak = first;
  for (int i = first + 1; i <= last; ++i)
    if (h.bins[i] > h.bins[peak]) peak = i;

  const auto edge = [&](int step) {
    int kept = peak, zeros = 0;
    for (int i = peak + step; i >= first && i <= last; i += step) {
      if (!h.bins[i]) {
        if (++zeros == 2) break;
        continue;
      }
      // Across a single hole compare with the last occupied bin.
      if (h.bins[i] > h.bins[kept]) break;
      kept = i;
      zeros = 0;
    }
    return h.origin_cycles + uint32_t(kept);
  };
  lo = edge(-1);
  hi = edge(1);
  return state;
}

// One foreground decision per fragment. Only the decision uses fixed-point
// centroids (1/256 DWT cycle). The science accumulators keep exact bin moments.
struct draconian_tracker_t {
  using State = draconian_state_t;
  static constexpr uint32_t BINS = PHOTONS_ENVELOPE_BINS;
  static constexpr uint32_t WINDOW = 60, REQUIRED = 20, VOTE_MIN = 4;
  static constexpr uint32_t HISTORY = 30, KEEP_MIN = 3, UNIT = 256;
  static constexpr uint32_t RADIUS = 2 * UNIT;
  static constexpr uint32_t EARLIER = 4 * UNIT;
  static_assert(WINDOW * (UNIT + UNIT/2) <= INT16_MAX && WINDOW <= UINT8_MAX,
                "Check per-center evidence capacity");

  // One vote per distinct second at each possible center. Peaks separated
  // by three empty bins cannot both vote within 1.5 cycles of the same center.
  struct Evidence {
    uint8_t seconds[BINS];
    int16_t offset[BINS]; // at most 60 * 384
    uint32_t origin, elapsed, clipped, broad;

    void vote(uint32_t q) {
      const int32_t i = int32_t((q + UNIT / 2) / UNIT) - int32_t(origin);
      for (int32_t j = i - 1; j <= i + 1; ++j) {
        if (j < 0 || uint32_t(j) >= BINS) continue;
        ++seconds[j];
        offset[j] += int32_t(q) - int32_t((origin + j) * UNIT);
      }
    }

    uint32_t earliest(uint32_t& support) const {
      for (uint32_t i = 0; i < BINS; ++i) {
        if (seconds[i] < REQUIRED) continue;
        // The first qualifying window wins. A more populous neighbor
        // cannot refine the choice toward a later arrival.
        support = seconds[i];
        return uint32_t(int32_t((origin + i) * UNIT) +
                        offset[i] / int32_t(support));
      }
      return 0;
    }
  } evidence;

  uint32_t acquired_q, support_s, earlier_q, earlier_s;
  uint32_t history[HISTORY], next;
  uint64_t sum_q;
  uint32_t failed_windows;
  bool discard_partial;
  void reset(bool partial = false) {
    memset(this, 0, sizeof(*this));
    discard_partial = partial;
  }
  uint32_t center_q() const { return uint32_t((sum_q + HISTORY / 2) / HISTORY); }

  // A completed acquisition and each later discovery use separate 60 s
  // windows. The earlier-peak warning is sticky until explicit reacquisition.
  // Keep this scan in the calling FLASHMEM function, away from ISR code.
  __attribute__((always_inline)) State pick(
      const photons_envelope_histogram_t& h, uint32_t& lo, uint32_t& hi,
      uint32_t& skipped) {
    lo = hi = skipped = 0;
    if (discard_partial) {
      discard_partial = false;
      return State::RESET;
    }
    auto& e = evidence;
    const uint32_t anchor = center_q();
    if (!anchor && !e.elapsed && !h.count) return State::EMPTY;
    if (!e.elapsed) e.origin = anchor ? anchor / UNIT - BINS / 2 : h.origin_cycles;
    ++e.elapsed;
    bool clipped = h.underflow >= VOTE_MIN;
    bool broad = false;
    uint32_t match = 0, matches = 0;
    State result = h.count ? State::JUMP : State::EMPTY;
    for (uint32_t i = 0; i < BINS;) {
      if (!h.bins[i]) { ++i; continue; }
      const uint32_t first = i;
      uint32_t last = i;
      uint64_t n = 0, sum = 0;
      for (; i < BINS && i <= last + 3; ++i) {
        if (!h.bins[i]) continue;
        last = i;
        n += h.bins[i];
        sum += uint64_t(i) * h.bins[i];
      }
      if (first < 3 && n + h.underflow >= VOTE_MIN) clipped = true;
      const uint32_t low = h.origin_cycles + first, high = h.origin_cycles + last;
      const uint32_t q = h.origin_cycles * UNIT + uint32_t((sum * UNIT + n / 2) / n);
      const bool edge = first < 3 || last + 3 >= BINS;
      const bool wide = last - first > 8;
      if (!anchor) {
        if (n >= VOTE_MIN && !edge && !wide) e.vote(q);
        if (n >= VOTE_MIN && wide) broad = true;
        continue;
      }
      if (q + RADIUS < anchor) {
        if (n >= VOTE_MIN && !edge && !wide) {
          skipped += uint32_t(n);
          if (q + EARLIER <= anchor) e.vote(q);
        }
        continue;
      }
      if (q > anchor + RADIUS) continue;
      // Even a thin second group in the gate makes identity ambiguous.
      if (++matches > 1) { result = State::SPLIT; continue; }
      if (n < KEEP_MIN) { result = State::THIN; continue; }
      if (edge) { result = State::CLIPPED; continue; }
      if (wide) { result = State::WIDE; continue; }
      lo = low;
      hi = high;
      match = q;
      result = State::KEEP;
    }

    e.clipped += clipped;
    e.broad += broad;
    if (!anchor) {
      if (e.elapsed < WINDOW) return State::WARMUP;
      // A censored leading edge cannot qualify a later population by default.
      if (e.clipped >= REQUIRED) result = State::CLIPPED;
      else {
        acquired_q = e.earliest(support_s);
        if (acquired_q) result = State::ACQUIRED;
        else result = e.broad >= REQUIRED ? State::WIDE : State::THIN;
      }
      memset(&e, 0, sizeof(e));
      if (!acquired_q) { ++failed_windows; return result; }
      // Seed all 30 slots with the acquisition mean. Replace one slot per
      // accepted second, so sparse opening seconds cannot steer us abruptly.
      for (auto& q : history) q = acquired_q;
      sum_q = uint64_t(HISTORY) * acquired_q;
      return result; // no training samples enter science
    }
    if (!earlier_q) earlier_q = e.earliest(earlier_s);
    if (e.elapsed == WINDOW) memset(&e, 0, sizeof(e));
    if (result == State::KEEP) {
      sum_q = sum_q - history[next] + match;
      history[next] = match;
      next = (next + 1) % HISTORY;
    } else {
      lo = hi = 0;
    }
    return result;
  }
};
