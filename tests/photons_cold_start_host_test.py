"""Exercise the real PHOTONS receive window and seed learner on a C++17 host."""
import os
from pathlib import Path
import subprocess
import tempfile

FW = Path(__file__).resolve().parents[1] / "pnc/firmware/teensy"


def test_cold_start():
    irq = (FW / "process_interrupt.cpp").read_text()
    ph = (FW / "process_photons.cpp").read_text()

    def definition(source, start, stop="\n}"):
        i = source.index(start)
        end = source.index(stop, i)
        return source[i:end + len(stop)]

    code = "\n".join([
        r'''
#include <cassert>
#include <initializer_list>
#include "config.h"
#include "process_interrupt.h"
#define F_CPU_ACTUAL DWT_EXPECTED_PER_PPS
static uint32_t ARM_DWT_CYCCNT = 0;
static uint32_t interrupt_ipsr() { return 0; }
static bool photodiode_guard_enter() { return false; }
static void photodiode_guard_exit(bool) {}
''',
        definition(irq, "struct photodiode_subscription_runtime_t", "g_photodiode_launch_trace{};"),
        definition(irq, "void interrupt_photodiode_arm_window("),
        definition(irq, "static bool photodiode_admit_raw("),
        definition(ph, "static constexpr uint64_t PHOTONS_NS_PER_SECOND", ";"),
        definition(ph, "static constexpr uint32_t PHOTONS_SCIENCE_GATE_DIVISOR", ";"),
        definition(ph, "static constexpr uint32_t PHOTONS_SCIENCE_GATE_MIN_CYCLES", ";"),
        definition(ph, "static constexpr uint32_t PHOTONS_RACE_SEED_HISTORY", "g_photons_race{};"),
        definition(ph, "static constexpr uint32_t PHOTONS_RECEIVE_MAX_CYCLES", "g_photons_receive_window{};"),
        definition(ph, "static void photons_receive_window_initialize("),
        definition(ph, "static uint32_t photons_receive_upper_cycles("),
        definition(ph, "static void photons_arm_receive_window("),
        definition(ph, "static uint32_t photons_lap_science_gate_cycles("),
        definition(ph, "static bool photons_reference_candidate("),
        definition(ph, "static bool photons_race_challenge("),
        definition(ph, "static bool photons_race_try_lock_reference("),
        definition(ph, "static void photons_race_seed_observe("),
        r'''
using Kind = interrupt_photodiode_launch_kind_t;

static bool capture(uint32_t dt, Kind kind = Kind::CADENCE) {
  const uint32_t launch = UINT32_MAX - 20U;  // cross DWT wrap
  g_photodiode_capture_start_dwt = launch - 10U;
  g_photodiode_early_window = {};
  photons_arm_receive_window(launch, 599999U, launch - 3U, kind);
  photodiode_raw_packet_t packet{};
  packet.entry_dwt = launch + dt;
  return photodiode_admit_raw(packet);
}

int main() {
  g_photodiode_boundary_open = g_photodiode_boundary_capturing = true;
  g_photodiode_subscription.active = true;
  photons_receive_window_initialize();
  for (int i = 0; i < 1000; ++i) assert(!capture(44));
  assert(g_photodiode_subscription.diag.spurious_early_count == 1000);
  assert(!capture(2399) && capture(2400));
  assert(capture(60000) && capture(120000) && !capture(120001));
  assert(capture(44, Kind::PULSE) && capture(44, Kind::WAVE));

  // The observed false return is visible to diagnostics, never a seed.
  assert(capture(109516));
  for (int i = 0; i < 100; ++i) photons_race_seed_observe(109516);
  assert(!g_photons_race.reference_valid && g_photons_race.seed_count == 0);
  // Three within 10% but with excessive dispersion cannot lock.
  for (auto dt : {3000U, 3100U, 3200U}) photons_race_seed_observe(dt);
  assert(!g_photons_race.reference_valid);
  g_photons_race = {};
  // After warmup, only admitted arrivals can reach the seed learner.
  const uint32_t arrivals[] = {43, 44, 45, 3088, 3090, 3089};
  for (auto dt : arrivals)
    if (capture(dt) && !g_photons_race.reference_valid) photons_race_seed_observe(dt);
  assert(g_photons_race.reference_valid && g_photons_race.reference_cycles == 3089);
  assert(g_photons_race.reference_gate_cycles == 308);

  auto& r = g_photons_race;
  r = {};
  for (auto dt : {61799U, 61800U, 61801U}) photons_race_seed_observe(dt);
  assert(r.reference_valid && r.reference_cycles == 61800);
  // Simulate the field lock. Only clean, consecutive rejections count.
  r.reference_cycles = 109516;
  r.reference_gate_cycles = 10951;
  auto reject = [&](uint32_t cycles, uint64_t accepted = 0) {
    ++r.attempt_count;
    ++r.rejected_excursion_count;
    return photons_race_challenge(cycles, accepted);
  };
  for (int i = 0; i < 50; ++i) assert(!reject(3086, 1));
  for (int i = 0; i < 31; ++i) assert(!reject(3086));
  ++r.attempt_count; // miss or non-challenging attempt
  for (int i = 0; i < 31; ++i) assert(!reject(3086));
  assert(!reject(3200)); // incompatible cluster
  for (int i = 0; i < 31; ++i) assert(!reject(3086));
  assert(!reject(5000)); // off-path
  for (int i = 0; i < 31; ++i) assert(!reject(3085 + i % 3));
  assert(r.reference_cycles == 109516);
  assert(reject(3086));
  assert(r.reference_valid && r.reference_cycles == 3086);
  assert(r.reference_gate_cycles == 308 && r.challenger_count == 0);
  assert(r.rejected_excursion_count == 177);
  for (int i = 0; i < 100; ++i) assert(!reject(109516));
  assert(r.reference_cycles == 3086);
}
''',
    ])
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "cold"
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-iquote",
                        str(FW), "-x", "c++", "-", "-o", str(binary)],
                       input=code, text=True, check=True)
        subprocess.run([str(binary)], check=True, cwd=tmp, timeout=10)


if __name__ == "__main__":
    test_cold_start()
