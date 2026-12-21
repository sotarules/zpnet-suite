// From the repository root: c++ -std=c++17 tests/photons_vclock_quiet_test.cpp -o /tmp/quiet && /tmp/quiet
#include <algorithm>
#include <cassert>
#include "../pnc/firmware/teensy/config.h"
#include "../pnc/firmware/teensy/photons_vclock_quiet.h"
#include "../pnc/firmware/teensy/process_interrupt.h"

static constexpr uint32_t cycles(uint64_t ns) {
  return (ns * DWT_EXPECTED_PER_PPS + NS_PER_SECOND - 1U) / NS_PER_SECOND;
}
static constexpr uint32_t second = VCLOCK_COUNTS_PER_SECOND;
static constexpr uint32_t heartbeat = VCLOCK_INTERVAL_COUNTS;
static constexpr uint32_t cycles_per_tick = DWT_EXPECTED_PER_PPS / second;
static constexpr uint32_t acquisition = std::max(cycles(PHOTONS_RACE_PULSE_NS),
    cycles(PHOTONS_RECEIVE_MAX_NS) + cycles(PHOTONS_FALL_WINDOW_NS) +
    cycles(PHOTONS_PD_OUT_ISR_BUDGET_NS));
static constexpr uint32_t guard = cycles(INTERRUPT_PHOTONS_QUIET_GUARD_NS);
static constexpr uint32_t launch = cycles(INTERRUPT_PHOTONS_QUIET_LAUNCH_BUDGET_NS);

static bool blocks(uint32_t next_second, uint32_t armed, uint32_t now) {
  return photons_vclock_target_blocks(next_second, armed, now, second,
                                     cycles_per_tick, acquisition, guard, launch);
}

static void check_second(uint32_t edge) {
  // Default horizon: 200 us receive + 5 us fall + 35 us ADC + 5 us guard + 1 us launch.
  // Allow one additional tick before the edge for the unknown sub-tick phase.
  const uint32_t before = (acquisition + guard + launch) / cycles_per_tick + 1U;
  const uint32_t after = guard / cycles_per_tick;
  assert(!blocks(edge, edge, edge - before - 1U));
  assert(blocks(edge, edge, edge - before));
  assert(blocks(edge, edge, edge - 1U));
  assert(blocks(edge, edge, edge));

  // The counter can pass the compare before the continuation advances the grid.
  assert(blocks(edge, edge, edge + 200U));
  const uint32_t next_second = edge + second;
  assert(blocks(next_second, edge + heartbeat, edge));
  assert(blocks(next_second, edge + heartbeat, edge + after));
  assert(!blocks(next_second, edge + heartbeat, edge + after + 1U));

  // A late continuation skipped this target and armed the next native tooth.
  // Do not invent a science edge or lock out acquisition for a counter turn.
  assert(blocks(edge, edge + heartbeat, edge + after));
  assert(!blocks(edge, edge + heartbeat, edge + after + 1U));
  assert(!blocks(edge, edge + 2U * heartbeat, edge + heartbeat));

  // Each of the 999 intervening CH0 compares may occur during an optical shot.
  for (uint32_t offset = heartbeat; offset < second; offset += heartbeat) {
    const uint32_t tooth = edge + offset;
    assert(!blocks(next_second, tooth, tooth - 1U));
    assert(!blocks(next_second, tooth, tooth));
    assert(!blocks(next_second, tooth, tooth + 1U));
  }
}

int main() {
  check_second(37891504U); // arbitrary grid phase
  check_second(0U);        // lead-in crosses the counter32 wrap
  check_second(UINT32_MAX - 7U); // recovery interval crosses the wrap
}
