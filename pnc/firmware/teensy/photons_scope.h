#pragma once

#include <stdint.h>

// Foreground-only TTL sampler. Times are unsigned offsets from the same
// post-MOD-write DWT coordinates as the normal PHOTONS measurement.
namespace pd_scope {
constexpr uint32_t TTL = 1u << 29, MOD = 1u << 28;
constexpr uint32_t MAX_PROBES = 4096;
constexpr unsigned CAPACITY = 256;
constexpr uint32_t FIRST = 2688, END = 3328, STEP = 4;
// Keep the V1 criteria as counters. The two rise groups of interest near
// 3035 and 3079 are inside the region below, even allowing for IRQ latency.
constexpr uint32_t V1_GAP = 18, START_BY = 2800, THROUGH = 3160;
// Even a two-cycle sample cadence must reach THROUGH with CAPACITY samples.
constexpr uint32_t START = THROUGH - 2u * (CAPACITY - 1u);
constexpr uint32_t MAX_BRACKET = 32;
constexpr uint32_t PROFILE_BEGIN = 2896, PROFILE_END = 3120;

struct Sample { uint32_t dwt, pads; };
struct Trace {
  Sample sample[CAPACITY];
  uint32_t n, end_dwt;
};

struct Edges {
  uint32_t gap, first, reverse, last, steps;
  uint32_t begin, end, edge_span;
  bool blind, already, mod_high;
};

// The DWT load precedes the pad load. A transition at sample i lies
// between stamps i-1 and i+1. Use stamp i as an estimate, never interpolate
// through a clock interrupt. A long gap outside the region of interest
// cannot invalidate a well-bracketed crossing. Still record the V1 maximum.
inline Edges decode(const Trace& t, uint32_t origin, bool falling) {
  Edges e{};
  const auto* v = t.sample;
  if (!t.n) { e.blind = true; return e; }
  e.begin = v[0].dwt - origin;
  e.end = v[t.n-1].dwt - origin;
  e.blind = e.begin > START_BY || e.end < THROUGH;
  bool prev = falling;
  for (uint32_t i = 0; i < t.n; ++i) {
    const uint32_t next = i+1 == t.n ? t.end_dwt : v[i+1].dwt;
    const uint32_t gap = next - v[i].dwt;
    if (gap > e.gap) e.gap = gap;
    if (gap > MAX_BRACKET && v[i].dwt - origin < THROUGH &&
        next - origin > START_BY) e.blind = true;
    if (v[i].pads & MOD) e.mod_high = true;
    const bool high = (v[i].pads & TTL) != 0;
    if (!i) e.already = (high != prev);
    if (high != prev) {
      ++e.steps;
      if (i) {
        const uint32_t span = next - v[i-1].dwt;
        if (span > e.edge_span) e.edge_span = span;
      }
      const uint32_t at = v[i].dwt - origin;
      if (e.steps == 1) e.first = at;
      if (e.steps == 2) e.reverse = at;
      if (high != falling) e.last = at;
    }
    prev = high;
  }
  return e;
}

// Index by lower edge, preserving out-of-span totals. At most ten control
// launches between probes, so even one occupied bin fits in uint16_t.
template<uint32_t Begin, uint32_t Limit> struct Bins {
  static constexpr uint32_t origin = Begin;
  uint16_t bins[(Limit-Begin)/STEP], under, over;
  void add(uint32_t x) {
    if (x < Begin) ++under;
    else if (x >= Limit) ++over;
    else ++bins[(x-Begin)/STEP];
  }
};
using Hist = Bins<FIRST, END>;

struct Example { uint32_t rise, dip, again, fall, tx, gap; };
// Both windows are bounded by actual DWT reads after each clear/read.
// The latch is independent of software sample quality. Do not attribute a
// trailing edge to the first window when an interruption straddled the read.
struct Flags {
  uint32_t armed, checked, rearmed, finished;
  bool early, tail;
};
struct Run {
  uint32_t goal, probes, controls, pairs, skip_sequence, wait, rng;
  uint32_t mod_bad, mod_slow, tx_bad, holes, already_high, no_rise, ended_low;
  uint32_t usable, recross, early_fall_flag, flag_only, fall_flag, fall_bad;
  uint32_t samples, sample_span, max_gap, max_kept_gap;
  uint32_t start_min, start_max, end_min, end_max, best_gap;
  uint32_t v1_late, v1_short, v1_gap, v1_latch, v1_holes;
  uint32_t blind, wide_edge, max_kept_span, early_windows, tail_windows;
  uint32_t raw_recross, fall_usable;
  uint32_t min_mod_span, max_mod_span, min_tx, max_tx;
  Hist pin_first, pin_last, pin_fall, irq_rise, irq_fall;
  Bins<0,128> rerise_gap;
  Bins<PROFILE_BEGIN,PROFILE_END> pad_n, pad_high;
  Example example;

  void schedule() {
    // Jitter the number of intervening ordinary launches and the sampling
    // phase. No changes to the cadence or to the nominal pulse width.
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    wait = 3u + (rng & 7u);
  }

  // Equivalent-time profile from actual pad reads, including coarse traces.
  // Each shot can vote at most once per bin. Ignore a read if its own
  // DWT-to-next-DWT span was interrupted. Never fill unsampled bins.
  void profile(const Trace& t, uint32_t origin) {
    uint32_t previous = UINT32_MAX;
    for (uint32_t i=0; i<t.n; ++i) {
      const auto& a = t.sample[i];
      const uint32_t at = a.dwt - origin;
      if (at < PROFILE_BEGIN || at >= PROFILE_END || at / STEP == previous) continue;
      const uint32_t next = i+1 == t.n ? t.end_dwt : t.sample[i+1].dwt;
      if (next - a.dwt > MAX_BRACKET) continue;
      previous = at / STEP;
      pad_n.add(at);
      if (a.pads & TTL) pad_high.add(at);
    }
  }

  // Both traces are complete and the detector route is restored before
  // analysis. Use a dedicated flash section for this in-class method
  // so the decoder stays out of ITCM even when optimizing for speed.
#if defined(__IMXRT1062__)
  __attribute__((section(".flashmem.photons_scope"), noinline))
#endif
  void observe(const Trace& rise, uint32_t launch, const Trace& fall, uint32_t tx,
               uint32_t mod_span, bool mod_levels, const Flags& flags) {
    const auto r = decode(rise, launch, false);
    const auto f = decode(fall, launch + tx, true);
    ++probes;
    samples += rise.n;
    if (rise.n) sample_span += rise.end_dwt - rise.sample[0].dwt;
    if (probes == 1 || r.begin < start_min) start_min = r.begin;
    if (r.begin > start_max) start_max = r.begin;
    if (probes == 1 || r.end < end_min) end_min = r.end;
    if (r.end > end_max) end_max = r.end;
    if (probes == 1 || r.gap < best_gap) best_gap = r.gap;
    if (probes == 1 || tx < min_tx) min_tx = tx;
    if (tx > max_tx) max_tx = tx;
    if (probes == 1 || mod_span < min_mod_span) min_mod_span = mod_span;
    if (mod_span > max_mod_span) max_mod_span = mod_span;
    if (r.gap > max_gap) max_gap = r.gap;
    if (!mod_levels || r.mod_high) { ++mod_bad; return; }
    if (mod_span > 32) { ++mod_slow; return; }
    if (tx < 2400 || tx > 2464) { ++tx_bad; return; }
    // These four reasons can overlap. Count the union separately.
    if (r.begin > FIRST) ++v1_late;
    if (r.end < END) ++v1_short;
    if (r.gap > V1_GAP) ++v1_gap;
    if (flags.checked > 4000) ++v1_latch;
    if (r.begin > FIRST || r.end < END || r.gap > V1_GAP ||
        flags.checked > 4000) ++v1_holes;

    const bool early_window = flags.armed <= START_BY &&
        flags.checked >= THROUGH && flags.checked <= 4000;
    if (early_window) {
      ++early_windows;
      if (flags.early) ++early_fall_flag;
    }
    if (flags.checked >= THROUGH && flags.rearmed <= tx + START_BY &&
        flags.finished >= tx + THROUGH && flags.finished <= tx + 4000) {
      ++tail_windows;
      if (flags.tail) ++fall_flag;
    }
    profile(rise, launch);
    // Falling trace and latch are independent controls. An interrupted
    // rise cannot erase a separately timed return to LOW.
    const bool clean_fall = !f.blind && f.edge_span <= MAX_BRACKET &&
                            !f.mod_high && !f.already && f.steps == 1;
    if (clean_fall) {
      ++fall_usable;
      pin_fall.add(f.first);
    } else ++fall_bad;
    if (!r.already && r.steps >= 3) ++raw_recross;
    if (r.blind) { ++blind; ++holes; return; }
    if (r.already) { ++already_high; return; }
    if (!r.steps) { ++no_rise; return; }
    if (!(r.steps & 1)) { ++ended_low; return; }
    if (r.edge_span > MAX_BRACKET) { ++wide_edge; ++holes; return; }
    ++usable;
    if (r.gap > max_kept_gap) max_kept_gap = r.gap;
    if (r.edge_span > max_kept_span) max_kept_span = r.edge_span;
    pin_first.add(r.first);
    pin_last.add(r.last);
    if (early_window && flags.early && r.steps == 1) ++flag_only;
    if (r.steps >= 3) {
      rerise_gap.add(r.last - r.first);
      if (!recross) example = {r.first, r.reverse, r.last,
                               clean_fall ? f.first : 0, tx, r.gap};
      ++recross;
    }
  }
};
static_assert(MAX_PROBES * 10 < 65536 && sizeof(Run) <= 2176,
              "Review scope count and RAM2 budgets");
} // namespace pd_scope
