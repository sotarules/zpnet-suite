// c++ -std=c++17 -O2 tests/qtimer1_followon_test.cpp -o /tmp/qt1 && /tmp/qt1
#include <cassert>
#include "../pnc/firmware/teensy/qtimer1_followon.h"

struct Edge {
  uint32_t sequence;
  uint32_t dwt;
  uint32_t target;
};

int main() {
  constexpr uint16_t match = 0x10, enabled = 0x40;
  for (unsigned status = 0; status < 65536; ++status) {
    // A disabled compare (including a DMA-only CH1 match) has no IRQ work.
    assert(qtimer1_interrupt_match(status, match, enabled) ==
           (bool(status & match) && bool(status & enabled)));
  }

  qtimer1_one_shot_t<Edge> ch0, ch2;
  qtimer1_one_shot_t<uint32_t> ch1;
  unsigned wakes = 0, beats = 0, fires = 0;
  auto service = [&] {
    ch1.deliver([&](uint32_t dwt) {
      assert(dwt == 0U); // CYCCNT wraps through zero
      ++wakes;
    });
    ch0.deliver([&](const Edge& e) {
      assert(e.sequence == UINT32_MAX && e.dwt == 0U && e.target == 42);
      ++beats;
    });
    ch2.deliver([&](const Edge& e) {
      assert(e.sequence == 0 && e.dwt == 0U && e.target == 77);
      ++fires;
    });
  };

  // One NVIC pending bit covers all three captures. A second pend is harmless.
  ch0.packet = {UINT32_MAX, 0, 42};
  ch2.packet = {0, 0, 77};
  ch1.packet = 0;
  ch0.publish();
  ch1.publish();
  ch2.publish();
  service();
  service();
  assert(wakes == 1 && beats == 1 && fires == 1);

  // Rollback/cancel with P16 masked retires only CH1, even across rearm.
  ch0.publish();
  ch1.packet = UINT32_MAX;
  ch1.publish();
  ch1.discard();
  service();
  assert(wakes == 1 && beats == 2);
  ch1.packet = 0;
  ch1.publish();
  service();
  assert(wakes == 2);

  // P0 publishes an already-inspected channel while P16 handles another.
  ch2.publish();
  ch0.deliver([](const Edge&) { assert(false); });
  ch2.deliver([&](const Edge&) { ch0.publish(); });
  service();
  service();
  assert(beats == 3 && fires == 1);
}
