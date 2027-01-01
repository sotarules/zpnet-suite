#pragma once
#include <stdint.h>

// Each source is one-shot. P0 disables its compare before publishing. Only
// P32 (CH0) or foreground (CH1/CH2) can rearm, always after P16 consumes it.
// There is no shared read/clear mask: P0 can publish another channel even
// while the follow-on is draining this one. The NVIC pending bit is a doorbell.
template <class T>
struct qtimer1_one_shot_t {
  T packet{};

  void publish() {
    __atomic_store_n(&pending, true, __ATOMIC_RELEASE);
  }

  // Called only after the source is disabled, with the consumer excluded.
  void discard() {
    __atomic_store_n(&pending, false, __ATOMIC_RELEASE);
  }

  template <class Consumer>
  void deliver(Consumer consume) {
    if (!__atomic_load_n(&pending, __ATOMIC_ACQUIRE)) return;
    consume(static_cast<const T&>(packet));
    discard();
  }

 private:
  bool pending = false;
};

// A disabled source can retain a flag. In particular the CH1 DMA path owns
// its match flag until foreground retires the write.
static inline bool qtimer1_interrupt_match(uint16_t status, uint16_t flag,
                                          uint16_t enable) {
  return (status & (flag | enable)) == (flag | enable);
}
