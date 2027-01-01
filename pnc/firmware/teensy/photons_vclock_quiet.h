#pragma once

#include <stdint.h>

// CH0 ticks are 100 ns. The current counter exposes the whole tick only.
// All counter differences are modular, including when the selected target is 0.
inline bool photons_vclock_target_blocks(
    uint32_t next_second, uint32_t armed_heartbeat, uint32_t now_counter,
    uint32_t period_ticks, uint32_t cycles_per_tick, uint32_t acquisition_cycles,
    uint32_t guard_cycles, uint32_t launch_budget_cycles) {
  const uint32_t ahead = next_second - now_counter;
  if (ahead == 0U) return true;
  if (ahead > period_ticks) {
    // CH0 can be pending or captured with its continuation still outstanding.
    // Once the heartbeat schedule has advanced past a skipped target, only the
    // trailing guard applies. Admission must never repair CLOCKS' grid.
    if (next_second - armed_heartbeat <= period_ticks) return true;
    return (uint64_t)(now_counter - next_second) * cycles_per_tick <= guard_cycles;
  }
  const uint32_t since_previous = period_ticks - ahead;
  if ((uint64_t)since_previous * cycles_per_tick <= guard_cycles) return true;
  const uint64_t horizon = (uint64_t)acquisition_cycles + guard_cycles +
      launch_budget_cycles;
  return (uint64_t)(ahead - 1U) * cycles_per_tick <= horizon;
}

// A one-second boundary costs the whole opportunity. An intervening QTimer1
// compare only moves the next foreground check past the conflicting edge.
// Overlapping compares share one retry, after the last of them.
struct photons_launch_plan_t {
  uint32_t skip_mask = 0U;
  uint32_t vclock_wait = 0U;
  uint32_t timepop_wait = 0U;
  uint32_t vector_wait = 0U; // capture during the decision, source unresolved

  uint32_t retry_cycles() const {
    if (skip_mask) return 0U;
    const uint32_t latest = vclock_wait > timepop_wait ? vclock_wait : timepop_wait;
    return latest > vector_wait ? latest : vector_wait;
  }
};

// All three physical counters start together. Work in hardware low words so
// that a synthetic epoch change cannot move a comparator. CH0/CH2 and the
// optional CH1 wake are programmed within 1 ms (< half a 16-bit turn).
struct photons_compare_window_t {
  uint16_t now;
  uint32_t cycles_per_tick;
  uint32_t horizon_cycles; // through the latest optical edge + guard + launch
  uint32_t guard_cycles;

  uint32_t wait(uint16_t target) const {
    const uint16_t ahead = uint16_t(target - now);
    // A just-passed compare needs service, not another counter revolution.
    if (ahead >= 0x8000U) return guard_cycles;
    const uint32_t latest = ahead * cycles_per_tick;
    // Reserve the unknown fractional tick on admission. Retry using the
    // opposite bound so even a check at the start of a tick clears the edge.
    return latest <= horizon_cycles + cycles_per_tick
        ? latest + guard_cycles : 0U;
  }
};

// During reference acquisition cover the full receive gate. Thereafter cover
// every in-gate rise and its possible fall, including on the long spool.
// This changes only scheduling. The physical capture permit stays full size.
inline uint32_t photons_optical_window_cycles(
    uint32_t receive_cycles, bool locked, uint32_t reference_cycles,
    uint32_t gate_cycles, uint32_t fall_cycles) {
  const uint32_t upper = reference_cycles + gate_cycles;
  return (locked && upper < receive_cycles ? upper : receive_cycles) + fall_cycles;
}

// Delay from an actual launch or from the last scheduling decision. Unsigned
// subtraction keeps both the short retry and a full cadence safe at DWT wrap.
struct photons_cadence_wait_t {
  uint32_t anchor_dwt = 0U;
  uint32_t cycles = 0U;

  bool due(uint32_t now) const { return now - anchor_dwt >= cycles; }
};
