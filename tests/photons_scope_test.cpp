// g++ -std=c++17 -O2 tests/photons_scope_test.cpp -o /tmp/photons_scope_test
#include "../pnc/firmware/teensy/photons_scope.h"
#include <cassert>
#include <initializer_list>
#include <cstdio>
using namespace pd_scope;

static Trace synthetic(uint32_t base, bool falling, bool dip) {
  Trace t{};
  for (unsigned i=2640; i<3360; i+=4) {
    bool high = i >= 3056 || (dip && i >= 3012 && i < 3024);
    if (falling) high = i < 3052;
    t.sample[t.n++] = {base+i, high ? TTL : 0};
  }
  t.end_dwt = base+3360;
  return t;
}

int main() {
  constexpr uint32_t start = 0xfffff430u; // wraps inside the sampled rise
  const Trace plain = synthetic(start,false,false);
  const Trace dip = synthetic(start,false,true);
  const Trace tail = synthetic(start+2415,true,false);
  const Flags clean{2500,3400,3420,5800,false,true};
  const Flags flagged{2500,3400,3420,5800,true,true};
  const Edges r = decode(plain,start,false);
  const Edges d = decode(dip,start,false);
  const Edges f = decode(tail,start+2415,true);
  assert(r.first == 3056 && r.last == 3056 && r.gap == 4 && r.steps == 1);
  assert(d.steps == 3 && d.first == 3012 && d.reverse == 3024 && d.last == 3056);
  assert(f.first == 3052 && f.steps == 1 && !f.already);
  Run s{};
  s.observe(plain,start,tail,2415,14,true,clean);
  s.observe(dip,start,tail,2415,14,true,flagged);
  s.observe(plain,start,tail,2415,14,true,flagged); // missed dip seen only by latch
  assert(s.probes == 3 && s.usable == 3 && s.recross == 1 && s.flag_only == 1);
  assert(s.fall_flag == 3 && s.early_fall_flag == 2 && s.example.dip == 3024);
  assert(s.pin_first.bins[(3012-FIRST)/STEP] == 1);
  assert(s.pin_last.bins[(3056-FIRST)/STEP] == 3);
  assert(s.rerise_gap.bins[44/STEP] == 1);
  assert(s.pin_fall.bins[(3052-FIRST)/STEP] == 3);
  auto gap = plain;
  for (unsigned i=70;i<gap.n;++i) gap.sample[i].dwt += 500;
  gap.end_dwt += 500;
  s.observe(gap,start,tail,2415,14,true,clean);
  auto fall_gap = tail;
  for (unsigned i=70;i<fall_gap.n;++i) fall_gap.sample[i].dwt += 500;
  fall_gap.end_dwt += 500;
  s.observe(plain,start,fall_gap,2415,14,true,clean);
  s.observe(plain,start,tail,2415,45,true,clean);
  s.observe(plain,start,tail,2415,14,false,clean);
  s.observe(plain,start,tail,3000,14,true,clean);
  auto short_trace = plain;
  short_trace.n = 5;
  assert(decode(short_trace,start,false).blind);
  auto t = plain;
  for (unsigned i=0;i<t.n;++i) t.sample[i].pads = TTL;
  s.observe(t,start,tail,2415,14,true,clean);
  for (unsigned i=0;i<t.n;++i) t.sample[i].pads = 0;
  s.observe(t,start,tail,2415,14,true,clean);
  t.sample[96].pads = TTL;
  s.observe(t,start,tail,2415,14,true,flagged);
  assert(s.probes == 11 && s.usable == 4 && s.holes == 1 && s.fall_bad == 1);
  assert(s.mod_bad == 1 && s.mod_slow == 1 && s.tx_bad == 1 && s.already_high == 1);
  assert(s.min_mod_span == 14 && s.max_mod_span == 45);
  assert(s.no_rise == 1 && s.ended_low == 1 && s.max_gap == 504);
  assert(s.samples==11*plain.n && s.early_windows==8 && s.tail_windows==8);
  assert(s.blind==1 && s.wide_edge==0 && s.max_kept_span==8);
  assert(s.fall_usable==7 && s.pin_fall.bins[(3052-FIRST)/STEP]==7);

  // A slow final branch defeats V1 on every shot despite precise edges.
  Run batch{};
  auto slow = plain;
  slow.end_dwt += 20;
  for (unsigned i=0; i<MAX_PROBES; ++i)
    batch.observe(slow,start,tail,2415,14,true,clean);
  assert(batch.usable==4096 && batch.v1_holes==4096 && batch.v1_gap==4096);
  assert(batch.holes==0 && batch.best_gap==24 && batch.max_kept_span==8);
  assert(batch.early_windows==4096 && batch.fall_flag==4096 && batch.tail_windows==4096);
  assert(batch.pad_n.bins[0]==4096 && batch.pad_high.bins[0]==0);
  assert(batch.pad_high.bins[(3056-PROFILE_BEGIN)/STEP]==4096);

  // A discontinuity that includes the transition must never place it in
  // the pin histogram. Retain the independent latch and the other reads.
  Run interrupted{};
  auto jumped = plain;
  for (unsigned i=104; i<jumped.n; ++i) jumped.sample[i].dwt += 3193-4;
  jumped.end_dwt += 3193-4;
  interrupted.observe(jumped,start,tail,2415,14,true,{2500,6600,6620,6700,true,true});
  assert(interrupted.holes==1 && interrupted.blind==1 && interrupted.max_gap==3193);
  assert(!interrupted.usable && !interrupted.early_windows && !interrupted.tail_windows);
  assert(!interrupted.early_fall_flag && !interrupted.fall_flag);
  assert(interrupted.v1_holes==1 && interrupted.v1_gap==1 && interrupted.v1_latch==1);
  assert(interrupted.samples==plain.n && interrupted.pad_n.bins[0]==1);
  assert(interrupted.pad_n.bins[(3052-PROFILE_BEGIN)/STEP]==0);

  Run coarse{};
  Trace sparse{};
  for (unsigned i=2640; i<3360; i+=20)
    sparse.sample[sparse.n++]={start+i, i>=3056 ? TTL : 0};
  sparse.end_dwt=start+3360;
  coarse.observe(sparse,start,tail,2415,14,true,flagged);
  assert(coarse.wide_edge==1 && coarse.holes==1 && !coarse.usable);
  assert(coarse.fall_usable==1 && coarse.fall_bad==0);
  assert(coarse.early_windows==1 && coarse.early_fall_flag==1);
  assert(coarse.tail_windows==1 && coarse.fall_flag==1);
  assert(coarse.pad_n.bins[(3060-PROFILE_BEGIN)/STEP]==1);
  assert(coarse.pad_high.bins[(3060-PROFILE_BEGIN)/STEP]==1);
  coarse.observe(short_trace,start,tail,2415,14,true,clean);
  assert(coarse.v1_short==1 && coarse.holes==2 && coarse.fall_flag==2);
  auto trimmed=plain;
  for (unsigned i=0; i<trimmed.n-32; ++i) trimmed.sample[i]=plain.sample[i+20];
  trimmed.n-=32;
  trimmed.end_dwt=trimmed.sample[trimmed.n-1].dwt+4;
  coarse.observe(trimmed,start,tail,2415,14,true,clean);
  assert(coarse.v1_late==1 && coarse.v1_short==2 && coarse.v1_holes==3);
  assert(coarse.usable==1 && coarse.start_max==2720 && coarse.end_min==2656);
  // A bin with two adjacent samples still contributes only one vote.
  Trace dense{};
  for (unsigned i=PROFILE_BEGIN; i<PROFILE_END; i+=2)
    dense.sample[dense.n++]={start+i, TTL};
  dense.end_dwt=start+PROFILE_END;
  Run single{};
  single.profile(dense,start);
  for (auto n : single.pad_n.bins) assert(n==1);
  for (auto n : single.pad_high.bins) assert(n==1);
  Trace full{};
  for (unsigned i=0; i<CAPACITY; ++i) {
    uint32_t at = START + 2*i;
    full.sample[full.n++]={start+at, at>=3056 ? TTL : 0};
  }
  full.end_dwt=start+START+2*CAPACITY;
  Run fast{};
  fast.observe(full,start,tail,2415,14,true,clean);
  assert(fast.usable==1 && fast.v1_short==1 && fast.end_min==THROUGH);
  Hist h{};
  for (auto x : {FIRST-1,FIRST,END-1,END}) h.add(x);
  assert(h.under==1 && h.over==1 && h.bins[0]==1 && h.bins[(END-FIRST)/STEP-1]==1);
  s.rng=1;
  for (unsigned i=0;i<MAX_PROBES;++i) {
    s.schedule();
    assert(s.wait>=3 && s.wait<=10);
  }
  puts("PASS pin transitions, flags, wrap, interruption, MOD, widths, census, bins, spacing");
}
