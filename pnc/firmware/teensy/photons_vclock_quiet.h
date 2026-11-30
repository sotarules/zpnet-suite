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
