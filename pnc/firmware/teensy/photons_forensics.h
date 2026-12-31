#pragma once
#include <stdint.h>

// PHOTONS pilot. Record the saved return context, never a time correction.
// A tail chain can reuse the older frame. No frame pointer escapes the IRQ.
namespace pf {
struct Frame {
  uint32_t pc, pending, shadow_age, r0, lr;
  uint16_t exception;
  uint8_t basepri, flags;
  enum : uint8_t { SEEN=1, THREAD=2, SPIN=4, LAUNCH=8, PEER=16 };
};
enum Context : unsigned { NONE, THREAD, LAUNCH, SPIN, HANDLER, CONTEXTS };
enum Verdict : unsigned { UNKNOWN, ELIGIBLE, ON_TIME, DELAYED, VERDICTS };
inline Context context(const Frame& f) {
  if (!(f.flags & Frame::SEEN)) return NONE;
  if (!(f.flags & Frame::THREAD)) return HANDLER;
  return f.flags & Frame::LAUNCH ? LAUNCH : f.flags & Frame::SPIN ? SPIN : THREAD;
}
inline Verdict verdict(const Frame& f, bool fresh) {
  if (f.flags & Frame::PEER) return DELAYED;
  if (!(f.flags & Frame::SEEN)) return UNKNOWN;
  // Only the existing rising SpinIdle baseline can provide positive timing evidence.
  if (fresh && context(f) == SPIN) return ON_TIME;
  return ELIGIBLE; // compatible with prompt service, never proof of latency
}

struct Stats {
  uint32_t n;
  uint64_t sum, squares;
  void add(uint32_t x) { ++n; sum += x; squares += uint64_t(x)*x; }
};
struct Edge {
  uint32_t contexts[CONTEXTS], events[VERDICTS], peak[VERDICTS];
  Stats pairs[VERDICTS];
};
struct Second {
  Edge edge[2];
  bool enabled;
};
// Match interior clears too. The compiler can skip fields overwritten immediately.
struct Range {
  uint32_t base, bytes;
  bool contains(uint32_t x) const { return x-base < bytes; }
};
struct Targets { Range foreground, launch; };
struct Row {
  Frame last;
  Stats timing;
  uint32_t low, high, delayed;
  uint32_t foreground_n, launch_n, r0_changes, lr_changes;
};
// Fixed RAM2. A full table or probe run increments overflow, never replaces
// a counter or changes a science decision. Track each polarity independently.
struct Table {
  Row rows[128];
  uint32_t overflow;
  void add(const Frame& f, uint32_t cycles, Verdict v, const Targets& targets) {
    const unsigned start = ((f.pc >> 1)*2654435761U) >> 25;
    for (unsigned j=0; j<12; ++j) {
      auto& r = rows[(start+j)&127];
      if (r.timing.n && (r.last.pc != f.pc || r.last.exception != f.exception)) continue;
      if (!r.timing.n || cycles < r.low) r.low = cycles;
      if (!r.timing.n || cycles > r.high) r.high = cycles;
      // Keep the PF1 grouping even when R0 is a changing scalar outside memset.
      r.foreground_n += targets.foreground.contains(f.r0);
      r.launch_n += targets.launch.contains(f.r0);
      if (r.timing.n) {
        r.r0_changes += r.last.r0 != f.r0;
        r.lr_changes += r.last.lr != f.lr;
      }
      r.timing.add(cycles);
      r.last = f;
      r.delayed += v == DELAYED;
      return;
    }
    ++overflow;
  }
};
struct Page { uint32_t sequence; bool enabled; Table edge[2]; };
struct Collector {
  Targets targets;
  Page pages[2];
  unsigned active;
  Second live;
  uint32_t by_bin[128][2][VERDICTS];
  void observe(unsigned side, const Frame& f, Verdict v) {
    ++live.edge[side].contexts[context(f)];
    ++live.edge[side].events[v];
  }
  void pair(unsigned side, const Frame& f, Verdict v, uint32_t cycles, uint32_t bin) {
    live.edge[side].pairs[v].add(cycles);
    if (bin < 128) ++by_bin[bin][side][v];
    if (f.flags & Frame::SEEN) pages[active].edge[side].add(f,cycles,v,targets);
  }
  void select(uint32_t bin) {
    for (unsigned side=0; side<2; ++side)
      for (unsigned v=0; v<VERDICTS; ++v)
        live.edge[side].peak[v] += by_bin[bin][side][v];
  }
  void cut(Second& out, uint32_t sequence, bool next) {
    out = live;
    pages[active].sequence = sequence;
    pages[active].enabled = live.enabled;
    active ^= 1;
    pages[active] = {};
    live = {};
    live.enabled = next;
    for (auto& b : by_bin) for (auto& s : b) for (auto& n : s) n=0;
  }
};
} // namespace pf
