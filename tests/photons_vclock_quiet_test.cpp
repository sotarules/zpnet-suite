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

  // The full-slot test ignores the intervening heartbeats. Their much
  // shorter scheduling test runs only after this one admits a check.
  for (uint32_t offset = heartbeat; offset < second; offset += heartbeat) {
    const uint32_t tooth = edge + offset;
    assert(!blocks(next_second, tooth, tooth - 1U));
    assert(!blocks(next_second, tooth, tooth));
    assert(!blocks(next_second, tooth, tooth + 1U));
  }
}

static void check_optical_schedule() {
  constexpr uint32_t receive = cycles(PHOTONS_RECEIVE_MAX_NS);
  const uint32_t short_path = photons_optical_window_cycles(
      receive, true, 3078U, 307U, NOR14_RX_MAX);
  assert(short_path == 6385U);
  assert(photons_optical_window_cycles(receive, false, 0U, 0U, NOR14_RX_MAX)
         == receive + NOR14_RX_MAX);
  assert(photons_optical_window_cycles(receive, true, 60000U, 6000U, NOR14_RX_MAX)
         == 69000U);
  assert(photons_optical_window_cycles(3200U, true, 3078U, 307U, NOR14_RX_MAX)
         == 3200U + NOR14_RX_MAX);

  const uint32_t span = short_path + guard + launch;
  const uint32_t limit = span / cycles_per_tick + 1U;
  assert(limit == 167U);
  for (uint32_t phase = 0; phase <= UINT16_MAX; ++phase) {
    const photons_compare_window_t w{uint16_t(phase), cycles_per_tick, span, guard};
    assert(w.wait(uint16_t(phase - 1)) == guard);
    assert(w.wait(uint16_t(phase)) == guard);
    assert(w.wait(uint16_t(phase + limit)) == guard + limit * cycles_per_tick);
    assert(!w.wait(uint16_t(phase + limit + 1)));
    assert(!w.wait(uint16_t(phase + heartbeat)));
  }

  // A VCLOCK compare at MOD LOW followed by a TimePop compare during
  // the fall. One recheck clears both, even over both hardware wraps.
  const photons_compare_window_t w{65500, cycles_per_tick, span, guard};
  photons_launch_plan_t plan;
  plan.vclock_wait = w.wait(uint16_t(w.now + 40));
  plan.timepop_wait = w.wait(uint16_t(w.now + 91));
  assert(plan.retry_cycles() == cycles(9100U) + guard);
  const photons_cadence_wait_t retry{UINT32_MAX - 42U, plan.retry_cycles()};
  const uint32_t next = retry.anchor_dwt + retry.cycles;
  assert(!retry.due(next - 1U) && retry.due(next));
  const photons_compare_window_t after{
      uint16_t(w.now + retry.cycles / cycles_per_tick), cycles_per_tick, span, guard};
  assert(!after.wait(uint16_t(w.now + heartbeat + 40)));
  assert(!after.wait(uint16_t(w.now + heartbeat + 91)));
  // Even after several late checks, the next launch gets a full interval.
  const photons_cadence_wait_t launched{next + 9300U, cycles(1000000U)};
  assert(!launched.due(next + cycles(1000000U)));
  assert(launched.due(launched.anchor_dwt + cycles(1000000U)));
  plan.skip_mask = INTERRUPT_DELAY_SOURCE_BIT_PPS;
  assert(!plan.retry_cycles());

  // An unclassified shared-vector arrival yields, then a newly armed
  // compare at the next decision can move the launch again.
  plan = {};
  plan.vector_wait = guard;
  assert(plan.retry_cycles() == guard);
  plan.timepop_wait = w.wait(uint16_t(w.now + 50));
  assert(plan.retry_cycles() == guard + 50U * cycles_per_tick);
  plan.vclock_wait = w.wait(uint16_t(w.now + 100));
  assert(plan.retry_cycles() == guard + 100U * cycles_per_tick);
}

int main() {
  check_optical_schedule();
  check_second(37891504U); // arbitrary grid phase
  check_second(0U);        // lead-in crosses the counter32 wrap
  check_second(UINT32_MAX - 7U); // recovery interval crosses the wrap
}
