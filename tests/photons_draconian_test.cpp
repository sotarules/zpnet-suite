// g++ -std=c++17 -O2 tests/photons_draconian_test.cpp -o /tmp/drac && /tmp/drac
#include "../pnc/firmware/teensy/photons_draconian.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <utility>

using S = draconian_state_t;
static draconian_tracker_t t{};
static uint32_t lo, hi, skipped;
static S cut(std::initializer_list<std::pair<unsigned, unsigned>> peaks,
             unsigned origin = 3000, unsigned under = 0) {
  photons_envelope_histogram_t h{};
  h.origin_cycles = origin;
  h.count = h.underflow = under;
  for (auto [x,n] : peaks) {
    assert(x >= origin && x - origin < t.BINS);
    h.bins[x - origin] += n;
    h.count += n;
  }
  return t.pick(h,lo,hi,skipped);
}

int main() {
  assert(cut({},0) == S::EMPTY && !t.evidence.elapsed);
  // Twenty small seconds beat sixty huge ones. A one-second burst
  // and a recurring two-race artifact cannot win acquisition.
  for (unsigned i = 0; i < 60; ++i) {
    auto s = cut({{3010,i ? 2u : 800u},{3041,i%3 ? 0u : 4u},{3057,50},{3084,746}});
    assert(s == (i == 59 ? S::ACQUIRED : S::WARMUP) && !lo && !hi);
  }
  assert(t.support_s == 20 && t.center_q() == 3041*t.UNIT);
  assert(cut({{3040,1},{3041,2},{3084,797}}) == S::KEEP && lo == 3040 && hi == 3041);
  assert(cut({{3041,17},{3084,783}}) == S::KEEP && lo == hi && lo == 3041);
  auto before = t.sum_q;
  for (unsigned i = 0; i < 180; ++i)
    assert(cut({{3084,800}}) == S::JUMP && !lo && t.sum_q == before);
  for (unsigned i = 0; i < 60; ++i)
    assert(cut({{3041,2},{3084,798}}) == S::THIN && !lo && t.sum_q == before);
  assert(cut({{3041,42},{3084,758}}) == S::KEEP);
  // Empty first cut of a watch window must not displace the anchor.
  for (unsigned i = 0; i < 57; ++i) cut({{3041,100}});
  assert(!t.evidence.elapsed && cut({},0) == S::EMPTY);
  for (unsigned i = 0; i < 20; ++i)
    assert(cut({{3020,20},{3041,700}},2980+i%2) == S::KEEP && skipped == 20);
  assert(t.earlier_q == 3020*t.UNIT && t.center_q() == 3041*t.UNIT);
  assert(cut({{3039,5},{3043,800}}) == S::SPLIT && !lo && !hi);
  assert(cut({{3036,6},{3039,5},{3042,5},{3045,6}}) == S::WIDE);
  for (unsigned i = 0; i < 30; ++i) assert(cut({{3042,10}}) == S::KEEP);
  assert(t.center_q() == 3042*t.UNIT && t.earlier_q);
  t.reset(true);
  assert(cut({{3041,300}}) == S::RESET && !t.evidence.elapsed && !t.earlier_q);
  for (unsigned i = 0; i < 60; ++i)
    assert(cut({{3080,700}},3000,8) == (i == 59 ? S::CLIPPED : S::WARMUP));
  assert(!t.acquired_q && t.failed_windows == 1);
  for (unsigned i = 0; i < 60; ++i)
    assert(cut({{3041,i < 19 ? 800u : 1u}}) == (i == 59 ? S::THIN : S::WARMUP));
  assert(!t.acquired_q && t.failed_windows == 2);
  // Nearby voting alignments must not pull the reference to the larger peak.
  for (unsigned i = 0; i < 60; ++i)
    cut({{3041,i<10?4u:0u},{3043,i>=10&&i<20?4u:0u},{3045,i<10||i>=20?796u:0u}});
  assert(t.acquired_q == 3042*t.UNIT && t.support_s == 20);
  t.reset();
  // Test the long spool and a noninteger centroid.
  for (unsigned i = 0; i < 60; ++i) cut({{67000,3},{67001,1}},66950);
  assert(t.acquired_q == 67000*t.UNIT + t.UNIT/4);
  t.reset();
  for (unsigned i = 0; i < 60; ++i) cut({{3086,830}},3022);
  // Peninsula 863260. Nine early races in one second, ten exclusions.
  assert(cut({{3041,2},{3042,7},{3078,1},{3084,13},{3085,238},
              {3086,356},{3087,204},{3088,27}},3022) == S::KEEP);
  assert(lo == 3084 && hi == 3088 && skipped == 9 && !t.earlier_q);
  puts("PASS DRACONIAN V3 acquisition, minority tracking, holds, drift and reset");
}
