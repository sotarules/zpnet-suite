#include "integer_only.h"
#include "double.h"
#include "process_photons.h"
#include "photons_scope.h"

#include "config.h"
#include "payload.h"
#include "process.h"
#include "process_interrupt.h"
#include "publish.h"
#include "timepop.h"
#include "time.h"
#include "util.h"

#include <Arduino.h>
#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// PHOTONS scaffold doctrine
// ============================================================================
//
// process_interrupt owns the physical PD200T comparator interrupt and the
// first-instruction DWT coordinate.
//
// PHOTONS consumes that immutable edge fact through the specialized high-rate
// PHOTODIODE subscription. Its callback runs only in foreground: race/pulse
// classification, histogram and scalar capture updates. The physical ISR retains
// raw entry evidence without classification, application work or TimePop mutation.
//
// Once per second a foreground TimePop callback drains completed physical race
// records and converts accepted DWT intervals to ns using the fragment's DWT
// cycles per GNSS second. HIGH1 and LOW1 are independent voltage witnesses.
// Fragment, cumulative, bucket and campaign statistics all use RAW timing.
// ============================================================================

static constexpr uint64_t PHOTONS_FRAGMENT_PERIOD_NS = 1000000000ULL;
static constexpr uint64_t PHOTONS_NS_PER_SECOND = 1000000000ULL;

// New physical epoch. Recovery must never mix R500 and QFI4 history.
static constexpr uint32_t PHOTONS_ACQUISITION_ID = 0x51464934UL; // QFI4
static constexpr const char* PHOTONS_LAP_MODEL = "RAW_FLIGHT_V1";
static constexpr const char* PHOTONS_LAP_APPLICATION = "RAW_PASSTHROUGH";

// i.MX RT1062 RAM2 is write-back cached in 32-byte lines.  PHOTONS places only
// large value stores/history in RAM2; align every PHOTONS-owned RAM2 object to a
// complete cache-line boundary so unrelated ownership domains never share one
// cache line merely because the linker packed them together.
static constexpr size_t PHOTONS_RAM2_CACHE_LINE_BYTES = 32U;
static_assert((PHOTONS_RAM2_CACHE_LINE_BYTES &
               (PHOTONS_RAM2_CACHE_LINE_BYTES - 1U)) == 0U,
              "PHOTONS RAM2 cache-line alignment must be a power of two");
static_assert((PHOTONS_RAM2_CACHE_LINE_BYTES %
               Payload::FIXED_STORAGE_ALIGNMENT) == 0U,
              "PHOTONS RAM2 alignment must satisfy Payload fixed storage");

// Science admission is structural, not aesthetic.  Mirror CLOCKS philosophy:
// ordinary timing variation remains science; only truly exceptional interval
// injuries are excluded.  Use a deliberately broad +/-10% gate around the
// last accepted raw lap so the court acts as an integrity gate, not a quality
// filter.  Gate = max(last science-accepted raw lap / 10, 64 cycles).
static constexpr uint32_t PHOTONS_SCIENCE_GATE_DIVISOR = 10U;
static constexpr uint32_t PHOTONS_SCIENCE_GATE_MIN_CYCLES = 64U;

// CLOCKS-shaped Better-Buckets geometry.  Keep exact one-second endpoints for
// the trailing ten minutes and first-admitted-per-minute endpoints for the
// longer windows.  Every bucket still evaluates against the live current-second
// endpoint, so only the historical edge is minute-granular.  A recovery-installed
// literal suffix may contain an explicit chronology gap; window publication must
// prove that its requested old edge lies inside the newest contiguous suffix
// rather than silently relabeling a shorter available baseline.
static constexpr uint32_t PHOTONS_PPB_SECOND_60_SECONDS = 60U;
static constexpr uint32_t PHOTONS_PPB_MINUTE_10_SECONDS = 10U * 60U;
static constexpr uint32_t PHOTONS_PPB_MINUTE_60_SECONDS = 60U * 60U;
static constexpr uint32_t PHOTONS_PPB_HOUR_8_SECONDS = 8U * 60U * 60U;
static constexpr uint32_t PHOTONS_PPB_HOUR_24_SECONDS = 24U * 60U * 60U;
static constexpr uint32_t PHOTONS_PPB_SECOND_CAPACITY =
    PHOTONS_PPB_MINUTE_10_SECONDS + 1U;
static constexpr uint32_t PHOTONS_PPB_MINUTE_CAPACITY = 24U * 60U + 2U;

// Durable recovery uses bounded, typed chunks so command Payload size remains
// predictable.  Aggregate state is installed only by RECOVERY_COMMIT after both
// histories have arrived and passed the firmware court.
static constexpr uint32_t PHOTONS_RECOVERY_SCHEMA_VERSION = 1U;
static constexpr uint32_t PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS = 4U;


// ============================================================================
// Optical device control / telemetry
// ============================================================================
//
// PHOTONS is the umbrella owner for photon-producing and photon-detecting
// devices. process_interrupt still owns PD200T comparator edge custody.
//
// Laser source: Koheron DRV200-A-40 driven through the TC4427 MDM.
// Teensy owns only active-high MOD on pin 35 plus the historical monitor-PD
// ADC on pin 20. DRV200 bias current and hardware enable are local controls.

static constexpr Double PHOTONS_LASER_EMIT_THRESHOLD_V = 0.75_D;
// A standalone PULSE remains a short scope probe. Only cadence uses QFI4.
static constexpr uint64_t PHOTONS_PULSE_DEFAULT_NS = 500ULL;

// Laser cadence is independent of detector arrivals and campaign recording.
// Commissioning parameters live together in config.h. They describe the
// electrical pulse and observed GPIO/ISR receive interval, not fiber length.

static_assert(PHOTONS_MIN_LAPS_PER_SECOND > 0U &&
              PHOTONS_MIN_LAPS_PER_SECOND <= PHOTONS_DEFAULT_LAPS_PER_SECOND &&
              PHOTONS_DEFAULT_LAPS_PER_SECOND <= PHOTONS_MAX_LAPS_PER_SECOND,
              "PHOTONS default lap rate must fit the configured bounds");
static constexpr uint64_t photons_interval_from_laps(uint32_t laps) {
  return (PHOTONS_NS_PER_SECOND + laps - 1ULL) / laps;
}
static constexpr uint64_t PHOTONS_CADENCE_MIN_NS =
    photons_interval_from_laps(PHOTONS_MAX_LAPS_PER_SECOND);
static_assert(PHOTONS_RACE_PULSE_NS > 0ULL &&
              PHOTONS_RACE_PULSE_NS < PHOTONS_CADENCE_MIN_NS,
              "PHOTONS pulse must fit the minimum cadence interval");
// Every admitted cadence must finish the complete receive horizon and HIGH
// capture residence before the next launch; the default remains 1000/s.
static_assert((uint64_t)PHOTONS_RECEIVE_MAX_NS + PHOTONS_FALL_WINDOW_NS +
                  PHOTONS_PD_OUT_ISR_BUDGET_NS < PHOTONS_CADENCE_MIN_NS,
              "PHOTONS cadence must fit the full receive and ADC horizon");
static constexpr uint32_t PHOTONS_RACE_HOLDOFF_NS = 0U; // retired wire field
static bool g_photons_cadence_running = false;
// Only foreground edge delivery updates the joint moments. Fragment
// custody freezes them once per cut, separately from RAW.
static_assert(DWT_EXPECTED_PER_PPS == 600000000U &&
              PHOTONS_RACE_PULSE_NS * DWT_EXPECTED_PER_PPS ==
                  NOR14_TX_MIN * PHOTONS_NS_PER_SECOND &&
              (uint64_t)PHOTONS_FALL_WINDOW_NS * DWT_EXPECTED_PER_PPS ==
                  NOR14_RX_MAX * PHOTONS_NS_PER_SECOND,
              "NOR14-QFI requires the 4 us / 600 MHz timing profile");
static photons_nor14_t g_nor14{};
static uint32_t g_nor14_enabled = 0;
static uint32_t g_high_delay_ns = PHOTONS_PD_OUT_HIGH_DELAY_NS;
static uint32_t g_requested_high_delay_ns = PHOTONS_PD_OUT_HIGH_DELAY_NS;
// A live request takes effect after the old shot is settled at its ordinary
// cadence boundary. Both rates are always defined; inequality means pending work.
static uint32_t g_photons_requested_laps_per_second = PHOTONS_DEFAULT_LAPS_PER_SECOND;
static uint32_t g_photons_applied_laps_per_second = PHOTONS_DEFAULT_LAPS_PER_SECOND;
static uint64_t g_photons_cadence_ns =
    photons_interval_from_laps(PHOTONS_DEFAULT_LAPS_PER_SECOND);
static uint32_t g_photons_cadence_cycles = 0U;
static uint32_t g_photons_race_pulse_cycles = 0U;
// Ad-hoc shortening only: never extend the baseline launch-guard residence.
// Foreground command requests; cadence applies after settling the previous shot.
static constexpr uint64_t PHOTONS_RACE_PULSE_MIN_NS = 1ULL;
static uint64_t g_photons_requested_pulse_ns = PHOTONS_RACE_PULSE_NS;
static uint64_t g_photons_applied_pulse_ns = PHOTONS_RACE_PULSE_NS;
static uint64_t g_photons_pulse_change_count = 0ULL;
static uint64_t g_photons_fragment_pulse_start_ns = PHOTONS_RACE_PULSE_NS;
static uint64_t g_last_fragment_pulse_change_count = 0ULL;
// Actual launches and one-second guard skips wait a full cadence. A nearby
// QTimer1 compare only delays the next check of the already-due opportunity.
static photons_cadence_wait_t g_photons_cadence_wait;
static uint64_t g_photons_qtimer_retry_count = 0ULL;
static uint64_t g_photons_vclock_retry_count = 0ULL;
static uint64_t g_photons_timepop_retry_count = 0ULL;
static uint64_t g_photons_cadence_launches_since_start = 0ULL;
static uint64_t g_photons_laser_launch_count = 0ULL;
// Foreground-owned, boot-lifetime testimony. Overlapping clock guards count
// once in deferred_count and once for each lane responsible for that skip.
static uint64_t g_photons_cadence_deferred_count = 0ULL;
static uint64_t g_photons_quiet_pps_count = 0ULL;
static uint64_t g_photons_quiet_vclock_count = 0ULL;
static uint64_t g_photons_quiet_ocxo1_count = 0ULL;
static uint64_t g_photons_quiet_ocxo2_count = 0ULL;
static uint32_t g_photons_quiet_last_blocker_mask = 0U;

static constexpr uint32_t PHOTONS_RACE_SEED_HISTORY = 8U;
static constexpr uint32_t PHOTONS_RACE_SEED_QUORUM = 3U;
// 32 cycles = 53 ns at 600 MHz. The 10% science gate is much too
// permissive for deciding whether independent arrivals agree.
static constexpr uint32_t PHOTONS_SEED_SPAN = 32U;
static constexpr uint32_t PHOTONS_RELOCK_RUN = 32U;

struct photons_race_batch_t {
  uint64_t accepted_count = 0ULL;
  uint64_t accepted_sum_cycles = 0ULL;
  uint64_t accepted_sumsq_cycles = 0ULL;
  uint32_t accepted_min_cycles = 0U;
  uint32_t accepted_max_cycles = 0U;
  uint64_t rejected_count = 0ULL;
  uint64_t rejected_sum_cycles = 0ULL;
  uint64_t rejected_sumsq_cycles = 0ULL;
  uint32_t rejected_min_cycles = 0U;
  uint32_t rejected_max_cycles = 0U;
  uint64_t rejected_isr_delay = 0ULL;
  uint64_t rejected_excursion = 0ULL;
};

struct photons_race_runtime_t {
  bool initialized = false;
  bool active = false;
  bool primed = false;
  bool first_return_seen = false;
  uint32_t launch_dwt = 0U;
  uint32_t sequence = 0U;
  uint64_t cadence_tick_count = 0ULL; // measured cadence launches
  uint64_t attempt_count = 0ULL;
  uint64_t completed_count = 0ULL;
  uint64_t missed_count = 0ULL;
  // Acquisition rejects are outside the durable science EXCL ledger.
  uint64_t rejected_launch_timing_count = 0ULL; // captured returns
  uint64_t missed_launch_timing_count = 0ULL;   // subset of missed_count
  uint64_t skipped_not_quiet_count = 0ULL; // guarded opportunities: no pulse/attempt
  uint64_t skipped_projection_count = 0ULL;
  uint64_t invalid_endpoint_count = 0ULL;
  uint64_t enqueue_failure_count = 0ULL;
  uint64_t challenger_attempt = 0ULL;
  uint32_t challenger_count = 0U;
  uint32_t challenger_min = 0U;
  uint32_t challenger_max = 0U;
  uint32_t seed_cycles[PHOTONS_RACE_SEED_HISTORY]{};
  uint32_t seed_count = 0U;
  bool reference_valid = false;
  uint32_t reference_cycles = 0U;
  uint32_t reference_gate_cycles = 0U;
  uint64_t rejected_isr_delay_count = 0ULL;
  uint64_t rejected_qtimer1_count = 0ULL;
  uint64_t rejected_ocxo1_count = 0ULL;
  uint64_t rejected_ocxo2_count = 0ULL;
  uint64_t rejected_pps_count = 0ULL;
  uint64_t rejected_continuation_count = 0ULL;
  uint64_t rejected_unknown_count = 0ULL;
  uint64_t rejected_excursion_count = 0ULL;
  uint32_t holdoff_started_dwt = 0U;
  uint32_t holdoff_cycles = 0U;
  uint64_t holdoff_edges = 0ULL;
  uint64_t holdoff_launches = 0ULL;
  uint32_t holdoff_last_cycles = 0U;
  uint32_t holdoff_min_cycles = 0U;
  uint32_t holdoff_max_cycles = 0U;
};

// Foreground publishes one complete launch; edge service publishes one complete
// result. Neither producer reuses its slot until the reverse handoff completes.
struct photons_race_launch_t {
  uint32_t tx_cycles = 0U;
  uint32_t dwt = 0U;
  uint32_t launch_bracket_cycles = 0U;
  uint32_t window_cycles = 0U;
  uint32_t sequence = 0U;
  uint32_t holdoff_cycles = 0U;
  uint64_t attempt_count = 0ULL;
  uint64_t holdoff_launches = 0ULL;
  uint32_t holdoff_last_cycles = 0U;
  uint32_t holdoff_min_cycles = 0U;
  uint32_t holdoff_max_cycles = 0U;
};
static photons_race_launch_t g_photons_race_launch{}; // foreground writer
static uint32_t g_photons_race_launch_published = 0U; // foreground writer
static photons_race_runtime_t g_photons_race{}; // foreground edge-service writer
static photons_race_runtime_t g_photons_race_completed{}; // immutable result
static photons_race_runtime_t g_photons_race_foreground{}; // foreground writer
// Batch and runtime share the same publication and acknowledgment. Reference
// acquisition, counters and sufficient statistics therefore cross together.
static photons_race_batch_t g_photons_race_batch{};
static uint32_t g_photons_race_batch_published = 0U; // foreground edge-service writer
static uint32_t g_photons_race_batch_consumed = 0U;  // foreground writer
static photons_race_batch_t g_photons_foreground_batch{};
static_assert(__atomic_always_lock_free(sizeof(uint32_t), nullptr),
              "PHOTONS handoff words must be lock-free");

struct photons_device_snapshot_t {
  int      laser_mod_level = LOW;
  uint16_t laser_monitor_raw = 0;
  Double    laser_monitor_v = 0_D;
  bool     laser_emitting = false;

  int      photodiode_edge_level = 0;
};

// ============================================================================
// Canonical raw-lap handoff / projection / statistics state
// ============================================================================

static inline void photons_memory_barrier(void) {
  __asm__ volatile("dmb" ::: "memory");
}


// All non-ISR PHOTONS mutation belongs to one foreground execution domain.
// TimePop and the command dispatcher currently serialize that domain, but that
// scheduler property is not sufficient custody: a future local callback or
// dispatch refactor must not make two PHOTONS mutation transactions legal.
//
// The owner court therefore makes the architectural rule executable:
//   * FRAGMENT owns drain -> snapshot -> Payload render -> synchronous publish
//     -> post-publish commit as one indivisible foreground transaction;
//   * COMMAND owns every PHOTONS RPC handler from entry through returned Payload
//     construction;
//   * WAVE owns each commissioning pulse callback, including its HIGH wait;
//   * FOREGROUND_SERVICE owns a cadence tick: completion consumption, histogram
//     origin inference, pending-shot expiry, and a new physical launch.
//
// Raw ISR capture never touches this owner. Edge service is serialized foreground
// work; a synchronous boundary/fragment drain executes inside the existing owner.
// It updates only edge-service result storage, never scheduler/command state.
enum class photons_foreground_owner_t : uint8_t {
  NONE = 0U,
  FRAGMENT = 2U,
  COMMAND = 3U,
  WAVE = 4U,
  FOREGROUND_SERVICE = 5U, // cadence callback
};

// The ownership court must be stronger than the scheduler assumption it is
// checking.  Use one non-spinning atomic claim so a future preempting foreground
// path cannot pass a check-then-store window and become a second writer.
static volatile uint32_t g_photons_foreground_owner =
    (uint32_t)photons_foreground_owner_t::NONE;

static inline void photons_foreground_owner_acquire(
    photons_foreground_owner_t owner) {
  if (owner == photons_foreground_owner_t::NONE) __builtin_trap();
  uint32_t expected = (uint32_t)photons_foreground_owner_t::NONE;
  if (!__atomic_compare_exchange_n(
          &g_photons_foreground_owner,
          &expected,
          (uint32_t)owner,
          false,
          __ATOMIC_ACQ_REL,
          __ATOMIC_ACQUIRE)) {
    __builtin_trap();
  }
  photons_memory_barrier();
}

static inline void photons_foreground_owner_release(
    photons_foreground_owner_t owner) {
  photons_memory_barrier();
  if (owner == photons_foreground_owner_t::NONE ||
      __atomic_load_n(&g_photons_foreground_owner, __ATOMIC_ACQUIRE) !=
          (uint32_t)owner) {
    __builtin_trap();
  }
  __atomic_store_n(&g_photons_foreground_owner,
                   (uint32_t)photons_foreground_owner_t::NONE,
                   __ATOMIC_RELEASE);
  photons_memory_barrier();
}

static inline void photons_foreground_owner_assert(
    photons_foreground_owner_t owner) {
  if (owner == photons_foreground_owner_t::NONE ||
      __atomic_load_n(&g_photons_foreground_owner, __ATOMIC_ACQUIRE) !=
          (uint32_t)owner) {
    __builtin_trap();
  }
}

class photons_foreground_custody_t {
 public:
  explicit photons_foreground_custody_t(photons_foreground_owner_t owner)
      : owner_(owner) {
    photons_foreground_owner_acquire(owner_);
  }

  ~photons_foreground_custody_t() {
    photons_foreground_owner_release(owner_);
  }

  photons_foreground_custody_t(const photons_foreground_custody_t&) = delete;
  photons_foreground_custody_t& operator=(
      const photons_foreground_custody_t&) = delete;

 private:
  photons_foreground_owner_t owner_;
};


struct photons_projection_anchor_cache_t {
  volatile uint32_t seq = 0U;
  bool valid = false;
  uint32_t dwt_at_pps_vclock = 0U;
  uint32_t dwt_cycles_per_second = 0U;
  uint32_t pps_count = 0U;
};


struct photons_projection_anchor_value_t {
  bool valid = false;
  uint32_t dwt_at_pps_vclock = 0U;
  uint32_t dwt_cycles_per_second = 0U;
  uint32_t pps_count = 0U;
};


struct photons_welford_state_t {
  uint64_t n = 0ULL;
  Double mean = 0_D;
  Double m2 = 0_D;
  Double min_val = 0_D;
  Double max_val = 0_D;
};


// One cumulative accepted-population endpoint.  Differences between two
// endpoints are exact sufficient statistics for a PHOTONS PPB population; no
// one-second means are averaged and no raw laps need to be retained.
struct photons_ppb_endpoint_t {
  uint32_t sequence = 0U;
  uint64_t lap_count = 0ULL;
  uint64_t total_lap_gnss_ns = 0ULL;
};

static_assert(
    sizeof(photons_ppb_endpoint_t) *
            (PHOTONS_PPB_SECOND_CAPACITY + PHOTONS_PPB_MINUTE_CAPACITY) <=
        64U * 1024U,
    "PHOTONS Better-Buckets history exceeds 64 KiB RAM2 budget");


static photons_projection_anchor_cache_t g_projection_anchor_cache{};
static photons_fragment_raw_cycles_snapshot_t g_raw_cycles_state{};
static photons_fragment_projection_snapshot_t g_projection_state{};
// Runtime exclusion authority lives only in exclusion_reasons + Welford witnesses.
// excluded.count/count_this_fragment are left non-authoritative here and materialized
// only into immutable publication/report snapshots.
static photons_lap_science_snapshot_t g_photons_lap_science_state{};

// Accepted projected-lap time remains the canonical science population used by
// fragment.stats.  The parallel raw-cycle and excluded populations are courtroom
// testimony only; they never feed the scientific mean or predictor.
static photons_welford_state_t g_lap_time_welford{};
static photons_welford_state_t g_accepted_raw_cycles_welford{};
static photons_welford_state_t g_excluded_raw_cycles_welford{};
static photons_welford_state_t g_excluded_lap_time_welford{};
// Resettable always-on statistical epoch numerator.  STATS_RESET rebases this
// population without touching the monotonic campaign-custody ledgers below.
static uint64_t g_total_lap_gnss_ns = 0ULL;
static uint32_t g_photons_stats_reset_count = 0U;
static bool g_photons_stats_reset_pending = false;
static uint32_t g_photons_stats_reset_request_count = 0U;
static uint32_t g_photons_stats_reset_commit_count = 0U;

// Monotonic accepted-lap custody survives STATS_RESET.  LANTERN campaign origins
// and CAMP N/T are differences on this lineage, so an operator statistics reset
// cannot move or invalidate an active recording boundary.
static uint64_t g_photons_custody_lap_count = 0ULL;
static uint64_t g_photons_custody_total_lap_gnss_ns = 0ULL;

// LANTERN lifecycle mirrors CLOCKS Beta conceptually: Pi owns the campaign
// lifecycle/name, while Teensy snapshots its own already-running cumulative
// accepted-lap state at a published fragment boundary and authors CAMP mean lap duration.
enum class photons_campaign_state_t : uint8_t {
  STOPPED = 0,
  START_PENDING,
  ACTIVE,
  STOP_PENDING,
  FLASH_CUT_PENDING,
};

static photons_campaign_state_t g_photons_campaign_state =
    photons_campaign_state_t::STOPPED;
static char g_photons_campaign_name[64] = {0};
static uint64_t g_photons_campaign_origin_lap_count = 0ULL;
static uint64_t g_photons_campaign_origin_total_lap_gnss_ns = 0ULL;
static uint32_t g_photons_campaign_start_after_sequence = 0U;
static uint32_t g_photons_campaign_public_count = 0U;
static uint32_t g_photons_campaign_start_request_count = 0U;
static uint32_t g_photons_campaign_start_commit_count = 0U;
static uint32_t g_photons_campaign_stop_request_count = 0U;
static uint32_t g_photons_campaign_stop_commit_count = 0U;
static char g_photons_flash_cut_campaign_name[64] = {0};
static uint32_t g_photons_flash_cut_request_count = 0U;
static uint32_t g_photons_flash_cut_commit_count = 0U;
static uint32_t g_photons_flash_cut_reject_count = 0U;

// Recovery is a boot-local transaction.  A rebooted Teensy remains held after
// initialization until the Pi either commits durable state or
// explicitly declares a cold start.  A Pi-only restart sees publication_started
// and reattaches without touching healthy live state.
struct photons_recovery_protocol_t {
  bool active = false;
  uint32_t generation = 0U;
  uint32_t expected_second_count = 0U;
  uint32_t accepted_second_count = 0U;
  uint32_t expected_minute_count = 0U;
  uint32_t accepted_minute_count = 0U;
  bool previous_second_valid = false;
  photons_ppb_endpoint_t previous_second{};
  bool previous_minute_valid = false;
  photons_ppb_endpoint_t previous_minute{};
};

struct photons_recovery_runtime_t {
  bool publication_started = false;
  bool restored = false;
  bool proof_pending = false;
  bool proof_committed = false;
  bool proof_advanced_published = false;
  uint32_t generation = 0U;
  uint32_t source_sequence = 0U;
  uint32_t source_publish_count = 0U;
  uint32_t source_reset_count = 0U;
  uint32_t source_update_count = 0U;
  uint64_t source_lap_count = 0ULL;
  uint64_t source_total_lap_gnss_ns = 0ULL;
  uint64_t source_custody_lap_count = 0ULL;
  uint64_t source_custody_total_lap_gnss_ns = 0ULL;
  uint32_t proof_sequence = 0U;
  uint32_t proof_update_count = 0U;
  uint32_t dropped_pending_seed_count = 0U;
  uint32_t begin_count = 0U;
  uint32_t chunk_count = 0U;
  uint32_t commit_count = 0U;
  uint32_t abort_count = 0U;
  uint32_t cold_start_count = 0U;
  uint32_t proof_ack_count = 0U;
  uint32_t reject_count = 0U;
};

static photons_recovery_protocol_t g_photons_recovery_protocol{};
static photons_recovery_runtime_t g_photons_recovery{};

alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)
static photons_ppb_endpoint_t
    g_photons_ppb_seconds[PHOTONS_PPB_SECOND_CAPACITY] DMAMEM = {};
alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)
static photons_ppb_endpoint_t
    g_photons_ppb_minutes[PHOTONS_PPB_MINUTE_CAPACITY] DMAMEM = {};
static uint32_t g_photons_ppb_seconds_head = 0U;
static uint32_t g_photons_ppb_seconds_count = 0U;
static uint32_t g_photons_ppb_minutes_head = 0U;
static uint32_t g_photons_ppb_minutes_count = 0U;
static uint32_t g_photons_ppb_last_minute_key = 0U;
static bool g_photons_ppb_previous_endpoint_valid = false;
static photons_ppb_endpoint_t g_photons_ppb_previous_endpoint{};
static uint32_t g_photons_stats_update_count = 0U;
// Physical publication chronology pairs with statistical update chronology in
// the exact recovery-successor court below.
static uint32_t g_fragment_sequence = 0U;
static uint32_t g_photons_ppb_current_sequence = 0U;
static bool g_photons_ppb_endpoint_admitted = false;
static bool g_photons_ppb_interval_advanced = false;
static bool g_photons_ppb_last_minute_appended = false;

static bool g_previous_fragment_mean_cycles_valid = false;
static Double g_previous_fragment_mean_cycles = 0_D;


static void photons_welford_reset(photons_welford_state_t& w) {
  w.n = 0ULL;
  w.mean = 0_D;
  w.m2 = 0_D;
  w.min_val = 1.0e300_D;
  w.max_val = -1.0e300_D;
}


static void photons_welford_update(photons_welford_state_t& w, Double sample) {
  w.n++;
  const Double d1 = sample - w.mean;
  w.mean += d1 / (Double)w.n;
  const Double d2 = sample - w.mean;
  w.m2 += d1 * d2;
  if (sample < w.min_val) w.min_val = sample;
  if (sample > w.max_val) w.max_val = sample;
}


static void photons_welford_merge_batch(photons_welford_state_t& w,
                                        uint64_t n,
                                        Double mean,
                                        Double m2,
                                        Double min_val,
                                        Double max_val) {
  if (n == 0ULL) return;
  if (w.n == 0ULL) {
    w.n = n; w.mean = mean; w.m2 = m2;
    w.min_val = min_val; w.max_val = max_val;
    return;
  }
  const uint64_t old_n = w.n;
  const uint64_t total_n = old_n + n;
  const Double delta = mean - w.mean;
  w.mean += delta * ((Double)n / (Double)total_n);
  w.m2 += m2 + delta * delta *
      ((Double)old_n * (Double)n / (Double)total_n);
  w.n = total_n;
  if (min_val < w.min_val) w.min_val = min_val;
  if (max_val > w.max_val) w.max_val = max_val;
}


static Double photons_welford_stddev(const photons_welford_state_t& w) {
  return (w.n >= 2ULL) ? sqrt(w.m2 / (Double)(w.n - 1ULL)) : 0_D;
}

// Acquisition bounds come from config.h, independently of science/reset.
static constexpr uint32_t PHOTONS_RECEIVE_MAX_CYCLES = 0x7FFFFFFFU;
static_assert(0U < PHOTONS_RECEIVE_MIN_NS &&
              PHOTONS_RECEIVE_MIN_NS < PHOTONS_RECEIVE_MAX_NS,
              "PHOTONS acquisition bounds must be ordered and positive");
struct photons_receive_window_t {
  uint32_t minimum_cycles = 1U;
  uint32_t maximum_cycles = PHOTONS_RECEIVE_MAX_CYCLES;
};
static photons_receive_window_t g_photons_receive_window{};

static void photons_receive_window_initialize(void) {
  const uint32_t cps = F_CPU_ACTUAL;
  if (cps == 0U) __builtin_trap();
  const uint64_t minimum = ((uint64_t)cps * PHOTONS_RECEIVE_MIN_NS +
      PHOTONS_NS_PER_SECOND - 1ULL) / PHOTONS_NS_PER_SECOND;
  const uint64_t maximum =
      (uint64_t)cps * PHOTONS_RECEIVE_MAX_NS / PHOTONS_NS_PER_SECOND;
  if (minimum == 0ULL || minimum > maximum ||
      maximum > PHOTONS_RECEIVE_MAX_CYCLES) __builtin_trap();
  g_photons_receive_window = {(uint32_t)minimum, (uint32_t)maximum};
}

static uint32_t photons_receive_upper_cycles(uint32_t shot_maximum_cycles) {
  return g_photons_receive_window.maximum_cycles < shot_maximum_cycles
      ? g_photons_receive_window.maximum_cycles : shot_maximum_cycles;
}

static void photons_arm_receive_window(uint32_t launch_dwt,
                                        uint32_t shot_maximum_cycles,
                                        uint32_t before_mod_high_dwt,
                                        interrupt_photodiode_launch_kind_t launch_kind) {
  const uint32_t upper = photons_receive_upper_cycles(shot_maximum_cycles);
  // Only scheduled races use the spool minimum. Keep short bench shots visible.
  const uint32_t lower = launch_kind == interrupt_photodiode_launch_kind_t::CADENCE
      ? g_photons_receive_window.minimum_cycles : 1U;
  // A configured cadence shorter than the acquisition interval cannot admit a return.
  // Leave this shot's permit closed; ordinary closure will account it as MISSED.
  if (lower <= upper) {
    interrupt_photodiode_arm_window(launch_dwt, lower, upper,
                                    before_mod_high_dwt, launch_kind);
  }
}


static Double photons_welford_stderr(const photons_welford_state_t& w) {
  return (w.n >= 2ULL)
      ? photons_welford_stddev(w) / sqrt((Double)w.n)
      : 0_D;
}


static photons_fragment_welford_snapshot_t photons_welford_snapshot(
    const photons_welford_state_t& w) {
  photons_fragment_welford_snapshot_t out{};
  out.n = w.n;
  out.mean = w.mean;
  out.m2 = w.m2;
  out.stddev = photons_welford_stddev(w);
  out.stderr_value = photons_welford_stderr(w);
  out.min = (w.n != 0ULL) ? w.min_val : 0_D;
  out.max = (w.n != 0ULL) ? w.max_val : 0_D;
  return out;
}


template <size_t N>
static void photons_ppb_ring_append(photons_ppb_endpoint_t (&ring)[N],
                                    uint32_t& head,
                                    uint32_t& count,
                                    const photons_ppb_endpoint_t& endpoint) {
  static_assert(N > 0U, "PHOTONS PPB ring must not be empty");
  if (count < (uint32_t)N) {
    const uint32_t index = (head + count) % (uint32_t)N;
    ring[index] = endpoint;
    count++;
    return;
  }

  ring[head] = endpoint;
  head = (head + 1U) % (uint32_t)N;
}


static uint32_t photons_ppb_minute_key(uint32_t sequence) {
  return sequence == 0U ? 0U : ((sequence - 1U) / 60U) + 1U;
}


template <size_t N>
static bool photons_ppb_ring_find_anchor(
    const photons_ppb_endpoint_t (&ring)[N],
    uint32_t head,
    uint32_t count,
    uint32_t target_sequence,
    uint32_t current_sequence,
    bool minute_history,
    photons_ppb_endpoint_t& out) {
  if (count > (uint32_t)N) __builtin_trap();
  if (count == 0U || current_sequence == 0U) return false;

  // A young statistical epoch may lawfully use exact zero as the old edge of a
  // window that reaches before epoch birth.  The zero endpoint is authoritative
  // aggregate testimony, so it remains usable even if a later observation gap
  // split the bounded history.
  if (target_sequence == 0U) {
    for (uint32_t offset = 0U; offset < count; offset++) {
      const photons_ppb_endpoint_t& candidate =
          ring[(head + offset) % (uint32_t)N];
      if (candidate.sequence == 0U) {
        out = candidate;
        return true;
      }
    }
    return false;
  }

  // Recovery may intentionally install an exact literal suffix after Pi missed
  // older producer appends.  A ring is therefore not automatically continuous
  // merely because its endpoints are monotonic.  Find the newest suffix whose
  // second identities (or minute keys) are adjacent all the way to the tail.
  // Windows whose target lies before that suffix are unavailable rather than
  // silently relabeled with a shorter baseline.
  uint32_t suffix_offset = 0U;
  bool previous_valid = false;
  uint32_t previous_sequence = 0U;

  for (uint32_t offset = 0U; offset < count; offset++) {
    const photons_ppb_endpoint_t& candidate =
        ring[(head + offset) % (uint32_t)N];

    bool follows = false;
    if (previous_valid) {
      if (minute_history) {
        follows =
            photons_ppb_minute_key(candidate.sequence) ==
            photons_ppb_minute_key(previous_sequence) + 1U;
      } else {
        follows = candidate.sequence == previous_sequence + 1U;
      }
    }

    if (!previous_valid || !follows) {
      suffix_offset = offset;
    }
    previous_valid = true;
    previous_sequence = candidate.sequence;
  }

  const photons_ppb_endpoint_t& coverage_start =
      ring[(head + suffix_offset) % (uint32_t)N];
  const bool target_covered = minute_history
      ? photons_ppb_minute_key(target_sequence) >=
            photons_ppb_minute_key(coverage_start.sequence)
      : target_sequence >= coverage_start.sequence;
  if (!target_covered) return false;

  for (uint32_t offset = suffix_offset; offset < count; offset++) {
    const photons_ppb_endpoint_t& candidate =
        ring[(head + offset) % (uint32_t)N];
    if (candidate.sequence >= target_sequence &&
        candidate.sequence < current_sequence) {
      out = candidate;
      return true;
    }
  }
  return false;
}


static void photons_ppb_windows_clear_history(void) {
  g_photons_ppb_seconds_head = 0U;
  g_photons_ppb_seconds_count = 0U;
  g_photons_ppb_minutes_head = 0U;
  g_photons_ppb_minutes_count = 0U;
  g_photons_ppb_last_minute_key = 0U;
  g_photons_ppb_previous_endpoint_valid = false;
  g_photons_ppb_previous_endpoint = photons_ppb_endpoint_t{};
  g_photons_ppb_current_sequence = 0U;
  g_photons_ppb_endpoint_admitted = false;
  g_photons_ppb_interval_advanced = false;
  g_photons_ppb_last_minute_appended = false;
}


static void photons_ppb_windows_seed_origin(void) {
  photons_ppb_windows_clear_history();

  const photons_ppb_endpoint_t origin{};
  photons_ppb_ring_append(
      g_photons_ppb_seconds,
      g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count,
      origin);
  photons_ppb_ring_append(
      g_photons_ppb_minutes,
      g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count,
      origin);
  g_photons_ppb_previous_endpoint = origin;
  g_photons_ppb_previous_endpoint_valid = true;
}


static void photons_recovery_protocol_clear(bool clear_histories) {
  g_photons_recovery_protocol = photons_recovery_protocol_t{};
  if (clear_histories) {
    photons_ppb_windows_clear_history();
  }
}


// Better-Buckets endpoints are cumulative chronology, not per-second samples.
// A lawful endpoint may therefore advance sequence while N/T remains exactly
// unchanged (including zero/zero before the first accepted lap).  The producer
// enforces the same invariant through delta_laps/delta_ns.
static bool photons_ppb_endpoint_population_consistent(
    const photons_ppb_endpoint_t& endpoint) {
  return (endpoint.lap_count == 0ULL) ==
         (endpoint.total_lap_gnss_ns == 0ULL);
}


static bool photons_recovery_stage_endpoint(bool minute_history,
                                            const photons_ppb_endpoint_t& endpoint) {
  photons_recovery_protocol_t& protocol = g_photons_recovery_protocol;
  if (!protocol.active) return false;

  uint32_t& accepted = minute_history
      ? protocol.accepted_minute_count
      : protocol.accepted_second_count;
  const uint32_t expected = minute_history
      ? protocol.expected_minute_count
      : protocol.expected_second_count;
  if (accepted >= expected) return false;

  bool& previous_valid = minute_history
      ? protocol.previous_minute_valid
      : protocol.previous_second_valid;
  photons_ppb_endpoint_t& previous = minute_history
      ? protocol.previous_minute
      : protocol.previous_second;

  if (!photons_ppb_endpoint_population_consistent(endpoint)) return false;
  if (endpoint.sequence == 0U &&
      (accepted != 0U || endpoint.lap_count != 0ULL)) {
    return false;
  }

  if (previous_valid) {
    if (endpoint.sequence <= previous.sequence ||
        endpoint.lap_count < previous.lap_count ||
        endpoint.total_lap_gnss_ns < previous.total_lap_gnss_ns) {
      return false;
    }
    if (minute_history && endpoint.sequence != 0U &&
        photons_ppb_minute_key(endpoint.sequence) <=
            photons_ppb_minute_key(previous.sequence)) {
      return false;
    }
  }

  if (minute_history) {
    photons_ppb_ring_append(
        g_photons_ppb_minutes,
        g_photons_ppb_minutes_head,
        g_photons_ppb_minutes_count,
        endpoint);
  } else {
    photons_ppb_ring_append(
        g_photons_ppb_seconds,
        g_photons_ppb_seconds_head,
        g_photons_ppb_seconds_count,
        endpoint);
  }

  previous = endpoint;
  previous_valid = true;
  accepted++;
  return true;
}


static Double photons_mean_lap_ns_from_population(
    uint64_t total_lap_gnss_ns, uint64_t lap_count) {
  if (lap_count == 0ULL || total_lap_gnss_ns == 0ULL) __builtin_trap();
  const uint64_t whole_ns = total_lap_gnss_ns / lap_count;
  const uint64_t remainder_ns = total_lap_gnss_ns % lap_count;
  return (Double)whole_ns + (Double)remainder_ns / (Double)lap_count;
}


static photons_fragment_lap_value_snapshot_t photons_ppb_bucket_between(
    const photons_ppb_endpoint_t& anchor,
    const photons_ppb_endpoint_t& current) {
  if (current.sequence <= anchor.sequence ||
      current.lap_count < anchor.lap_count ||
      current.total_lap_gnss_ns < anchor.total_lap_gnss_ns) {
    __builtin_trap();
  }

  const uint64_t lap_count = current.lap_count - anchor.lap_count;
  const uint64_t total_ns =
      current.total_lap_gnss_ns - anchor.total_lap_gnss_ns;
  if (lap_count == 0ULL) {
    if (total_ns != 0ULL) __builtin_trap();
    return photons_fragment_lap_value_snapshot_t{};
  }
  if (total_ns == 0ULL) __builtin_trap();

  photons_fragment_lap_value_snapshot_t out{};
  out.sample_count = lap_count;
  out.mean_lap_ns = photons_mean_lap_ns_from_population(total_ns, lap_count);
  return out;
}


static photons_fragment_ppb_endpoint_snapshot_t photons_ppb_endpoint_snapshot(
    const photons_ppb_endpoint_t& endpoint) {
  photons_fragment_ppb_endpoint_snapshot_t out{};
  out.sequence = endpoint.sequence;
  out.lap_count = endpoint.lap_count;
  out.total_lap_gnss_ns = endpoint.total_lap_gnss_ns;
  return out;
}


// Read-only full-ring custody export for a surviving producer.  A restarted Pi
// may reacquire the exact endpoint rings that remain authoritative in PHOTONS
// RAM without freezing or mutating the instrument.  Cursor identities are the
// producer's rolling sequences, so a newer append cannot rewrite an endpoint
// already learned by the Pi.
template <size_t N>
static uint32_t photons_ppb_ring_oldest_sequence(
    const photons_ppb_endpoint_t (&ring)[N],
    uint32_t head,
    uint32_t count) {
  if (count == 0U || count > (uint32_t)N) return 0U;
  return ring[head].sequence;
}


template <size_t N>
static uint32_t photons_ppb_ring_newest_sequence(
    const photons_ppb_endpoint_t (&ring)[N],
    uint32_t head,
    uint32_t count) {
  if (count == 0U || count > (uint32_t)N) return 0U;
  const uint32_t newest =
      (head + count - 1U) % (uint32_t)N;
  return ring[newest].sequence;
}


template <size_t N>
static uint32_t photons_ppb_ring_export_chunk(
    const photons_ppb_endpoint_t (&ring)[N],
    uint32_t head,
    uint32_t ring_count,
    uint32_t before_sequence,
    photons_ppb_endpoint_t* out,
    uint32_t capacity) {
  if (!out || capacity == 0U || ring_count > (uint32_t)N) return 0U;

  uint32_t written = 0U;
  for (uint32_t age = 0U; age < ring_count && written < capacity; ++age) {
    const uint32_t index =
        (head + ring_count - 1U - age) % (uint32_t)N;
    const photons_ppb_endpoint_t& endpoint = ring[index];
    if (before_sequence != 0U && endpoint.sequence >= before_sequence) {
      continue;
    }
    out[written++] = endpoint;
  }
  return written;
}


template <size_t N>
static photons_fragment_ppb_window_proof_snapshot_t photons_ppb_window_proof(
    const photons_ppb_endpoint_t (&ring)[N],
    uint32_t head,
    uint32_t count,
    uint32_t window_seconds,
    bool minute_history,
    const photons_ppb_endpoint_t& current) {
  photons_fragment_ppb_window_proof_snapshot_t out{};
  const uint32_t target_sequence =
      current.sequence > window_seconds
          ? current.sequence - window_seconds
          : 0U;

  photons_ppb_endpoint_t anchor{};
  if (!photons_ppb_ring_find_anchor(
          ring, head, count, target_sequence, current.sequence,
          minute_history, anchor)) {
    return out;
  }

  const photons_fragment_lap_value_snapshot_t value =
      photons_ppb_bucket_between(anchor, current);
  if (value.sample_count == 0ULL) return out;

  out.valid = true;
  out.sample_count = value.sample_count;
  out.anchor = photons_ppb_endpoint_snapshot(anchor);
  return out;
}


static photons_fragment_ppb_checkpoint_delta_snapshot_t
photons_ppb_checkpoint_delta_snapshot(void) {
  photons_fragment_ppb_checkpoint_delta_snapshot_t out{};
  if (!g_photons_ppb_endpoint_admitted ||
      !g_photons_ppb_previous_endpoint_valid) {
    return out;
  }

  const photons_ppb_endpoint_t current = g_photons_ppb_previous_endpoint;
  if (current.sequence == 0U ||
      current.sequence != g_photons_stats_update_count ||
      current.sequence != g_photons_ppb_current_sequence ||
      current.lap_count != g_lap_time_welford.n ||
      current.total_lap_gnss_ns != g_total_lap_gnss_ns ||
      g_photons_ppb_seconds_count == 0U ||
      g_photons_ppb_minutes_count == 0U) {
    __builtin_trap();
  }

  out.valid = true;
  out.rolling_sequence = current.sequence;
  out.second_count = g_photons_ppb_seconds_count;
  out.minute_count = g_photons_ppb_minutes_count;
  out.last_minute_key = g_photons_ppb_last_minute_key;
  out.current = photons_ppb_endpoint_snapshot(current);

  // The resettable PHOTONS statistical epoch always begins at exact zero N/T.
  // This producer-authored origin remains truthful even after the bounded rings
  // have aged it out; it is not reconstructed from PostgreSQL history.
  const photons_ppb_endpoint_t origin{};
  out.origin_valid = true;
  out.origin = photons_ppb_endpoint_snapshot(origin);

  out.second_60 = photons_ppb_window_proof(
      g_photons_ppb_seconds,
      g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count,
      PHOTONS_PPB_SECOND_60_SECONDS,
      false,
      current);
  out.minute_10 = photons_ppb_window_proof(
      g_photons_ppb_seconds,
      g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count,
      PHOTONS_PPB_MINUTE_10_SECONDS,
      false,
      current);
  out.minute_60 = photons_ppb_window_proof(
      g_photons_ppb_minutes,
      g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count,
      PHOTONS_PPB_MINUTE_60_SECONDS,
      true,
      current);
  out.hour_8 = photons_ppb_window_proof(
      g_photons_ppb_minutes,
      g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count,
      PHOTONS_PPB_HOUR_8_SECONDS,
      true,
      current);
  out.hour_24 = photons_ppb_window_proof(
      g_photons_ppb_minutes,
      g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count,
      PHOTONS_PPB_HOUR_24_SECONDS,
      true,
      current);

  out.second_append_valid = true;
  out.second_append = out.current;
  out.minute_append_valid = g_photons_ppb_last_minute_appended;
  if (out.minute_append_valid) {
    out.minute_append = out.current;
  }
  return out;
}


static void photons_ppb_windows_note_endpoint(uint32_t sequence,
                                              bool admitted,
                                              uint64_t lap_count,
                                              uint64_t total_lap_gnss_ns) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  g_photons_ppb_endpoint_admitted = admitted;
  g_photons_ppb_interval_advanced = false;
  g_photons_ppb_last_minute_appended = false;

  if (!admitted) {
    // Loss of instrument custody is a hard rolling-history boundary.  Do not
    // retain an older anchor that a future implementation could bridge across.
    photons_ppb_windows_clear_history();
    return;
  }
  if (sequence == 0U) __builtin_trap();

  photons_ppb_endpoint_t endpoint{};
  endpoint.sequence = sequence;
  endpoint.lap_count = lap_count;
  endpoint.total_lap_gnss_ns = total_lap_gnss_ns;

  if (g_photons_ppb_previous_endpoint_valid) {
    const photons_ppb_endpoint_t& previous = g_photons_ppb_previous_endpoint;
    if (endpoint.sequence != previous.sequence + 1U ||
        endpoint.lap_count < previous.lap_count ||
        endpoint.total_lap_gnss_ns < previous.total_lap_gnss_ns) {
      __builtin_trap();
    }

    const uint64_t delta_laps = endpoint.lap_count - previous.lap_count;
    const uint64_t delta_ns =
        endpoint.total_lap_gnss_ns - previous.total_lap_gnss_ns;
    if (delta_laps == 0ULL) {
      if (delta_ns != 0ULL) __builtin_trap();
    } else {
      if (delta_ns == 0ULL) __builtin_trap();
      g_photons_ppb_interval_advanced = true;
    }
  }

  photons_ppb_ring_append(
      g_photons_ppb_seconds,
      g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count,
      endpoint);

  const uint32_t minute_key = photons_ppb_minute_key(sequence);
  if (minute_key != g_photons_ppb_last_minute_key) {
    photons_ppb_ring_append(
        g_photons_ppb_minutes,
        g_photons_ppb_minutes_head,
        g_photons_ppb_minutes_count,
        endpoint);
    g_photons_ppb_last_minute_key = minute_key;
    g_photons_ppb_last_minute_appended = true;
  }

  g_photons_ppb_previous_endpoint = endpoint;
  g_photons_ppb_previous_endpoint_valid = true;
  g_photons_ppb_current_sequence = sequence;
}


template <size_t N>
static photons_fragment_lap_value_snapshot_t photons_ppb_window_snapshot(
    const photons_ppb_endpoint_t (&ring)[N],
    uint32_t head,
    uint32_t count,
    uint32_t window_seconds,
    bool minute_history,
    const photons_ppb_endpoint_t& current) {
  const uint32_t target_sequence =
      current.sequence > window_seconds
          ? current.sequence - window_seconds
          : 0U;
  photons_ppb_endpoint_t anchor{};
  if (!photons_ppb_ring_find_anchor(
          ring, head, count, target_sequence, current.sequence,
          minute_history, anchor)) {
    return photons_fragment_lap_value_snapshot_t{};
  }
  return photons_ppb_bucket_between(anchor, current);
}


static photons_fragment_lap_buckets_snapshot_t photons_ppb_buckets_snapshot(void) {
  photons_fragment_lap_buckets_snapshot_t out{};
  if (!g_photons_ppb_endpoint_admitted ||
      !g_photons_ppb_previous_endpoint_valid) {
    return out;
  }

  const photons_ppb_endpoint_t current = g_photons_ppb_previous_endpoint;
  if (current.sequence != g_photons_stats_update_count ||
      current.lap_count != g_lap_time_welford.n ||
      current.total_lap_gnss_ns != g_total_lap_gnss_ns) {
    __builtin_trap();
  }

  out.second_60 = photons_ppb_window_snapshot(
      g_photons_ppb_seconds,
      g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count,
      PHOTONS_PPB_SECOND_60_SECONDS,
      false,
      current);
  out.minute_10 = photons_ppb_window_snapshot(
      g_photons_ppb_seconds,
      g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count,
      PHOTONS_PPB_MINUTE_10_SECONDS,
      false,
      current);
  out.minute_60 = photons_ppb_window_snapshot(
      g_photons_ppb_minutes,
      g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count,
      PHOTONS_PPB_MINUTE_60_SECONDS,
      true,
      current);
  out.hour_8 = photons_ppb_window_snapshot(
      g_photons_ppb_minutes,
      g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count,
      PHOTONS_PPB_HOUR_8_SECONDS,
      true,
      current);
  out.hour_24 = photons_ppb_window_snapshot(
      g_photons_ppb_minutes,
      g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count,
      PHOTONS_PPB_HOUR_24_SECONDS,
      true,
      current);

  if (current.lap_count != 0ULL) {
    out.total.sample_count = current.lap_count;
    out.total.mean_lap_ns = photons_mean_lap_ns_from_population(
        current.total_lap_gnss_ns, current.lap_count);
  } else if (current.total_lap_gnss_ns != 0ULL) {
    __builtin_trap();
  }
  return out;
}


static const char* photons_campaign_state_name(photons_campaign_state_t state) {
  switch (state) {
    case photons_campaign_state_t::STOPPED:       return "STOPPED";
    case photons_campaign_state_t::START_PENDING: return "START_PENDING";
    case photons_campaign_state_t::ACTIVE:        return "ACTIVE";
    case photons_campaign_state_t::STOP_PENDING:      return "STOP_PENDING";
    case photons_campaign_state_t::FLASH_CUT_PENDING: return "FLASH_CUT_PENDING";
    default:                                          return "UNKNOWN";
  }
}


static photons_fragment_campaign_snapshot_t photons_campaign_snapshot(
    uint32_t fragment_sequence) {
  photons_fragment_campaign_snapshot_t out{};

  const bool active =
      g_photons_campaign_state == photons_campaign_state_t::ACTIVE ||
      g_photons_campaign_state == photons_campaign_state_t::STOP_PENDING ||
      g_photons_campaign_state == photons_campaign_state_t::FLASH_CUT_PENDING;
  if (!active) return out;

  if (!g_photons_campaign_name[0] ||
      g_photons_campaign_start_after_sequence == 0U ||
      fragment_sequence <= g_photons_campaign_start_after_sequence ||
      g_photons_custody_lap_count < g_photons_campaign_origin_lap_count ||
      g_photons_custody_total_lap_gnss_ns <
          g_photons_campaign_origin_total_lap_gnss_ns) {
    __builtin_trap();
  }

  out.present = true;
  out.final =
      g_photons_campaign_state == photons_campaign_state_t::STOP_PENDING ||
      g_photons_campaign_state == photons_campaign_state_t::FLASH_CUT_PENDING;
  safeCopy(out.campaign, sizeof(out.campaign), g_photons_campaign_name);
  out.start_after_sequence = g_photons_campaign_start_after_sequence;
  out.stop_after_sequence = out.final ? fragment_sequence : 0U;

  // Campaign identity belongs to the physical PHOTONS row, not to transport
  // success.  A PUBSUB rejection must therefore leave a visible hole in public
  // campaign identity instead of compressing the next successful row backward.
  // START commits start_after_sequence only after a successfully published
  // private boundary, so every later physical row has one exact ordinal.
  out.public_count =
      fragment_sequence - g_photons_campaign_start_after_sequence;
  out.lap_count =
      g_photons_custody_lap_count - g_photons_campaign_origin_lap_count;
  out.total_lap_gnss_ns =
      g_photons_custody_total_lap_gnss_ns -
      g_photons_campaign_origin_total_lap_gnss_ns;

  if (out.lap_count == 0ULL) {
    if (out.total_lap_gnss_ns != 0ULL) __builtin_trap();
    return out;
  }
  if (out.total_lap_gnss_ns == 0ULL) __builtin_trap();

  out.mean_lap_ns = photons_mean_lap_ns_from_population(
      out.total_lap_gnss_ns, out.lap_count);
  return out;
}


// Commit lifecycle transitions only after the corresponding fragment has been
// accepted by PUBSUB.  START therefore uses one successfully published
// pre-campaign fragment as its private boundary; the next fragment is CAMP #1.
// STOP publishes one final campaign fragment, then closes the firmware window.
static void photons_campaign_commit_after_publish(
    const photons_fragment_snapshot_t& fragment) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  if (fragment.campaign.present) {
    if (g_photons_campaign_state != photons_campaign_state_t::ACTIVE &&
        g_photons_campaign_state != photons_campaign_state_t::STOP_PENDING &&
        g_photons_campaign_state != photons_campaign_state_t::FLASH_CUT_PENDING) {
      __builtin_trap();
    }
    const uint32_t expected_public_count =
        fragment.sequence - g_photons_campaign_start_after_sequence;
    if (fragment.campaign.start_after_sequence !=
            g_photons_campaign_start_after_sequence ||
        fragment.campaign.public_count != expected_public_count ||
        fragment.campaign.public_count <= g_photons_campaign_public_count ||
        strcmp(fragment.campaign.campaign, g_photons_campaign_name) != 0) {
      __builtin_trap();
    }

    // This stores the last successfully transported campaign identity.  It may
    // jump by more than one after a rejected publication; that jump is custody
    // evidence and must never be renumbered away.
    g_photons_campaign_public_count = fragment.campaign.public_count;

    if (fragment.campaign.final) {
      if (fragment.campaign.stop_after_sequence != fragment.sequence) {
        __builtin_trap();
      }

      if (g_photons_campaign_state == photons_campaign_state_t::STOP_PENDING) {
        g_photons_campaign_stop_commit_count++;
        g_photons_campaign_state = photons_campaign_state_t::STOPPED;
        g_photons_campaign_name[0] = '\0';
        g_photons_campaign_origin_lap_count = 0ULL;
        g_photons_campaign_origin_total_lap_gnss_ns = 0ULL;
        g_photons_campaign_start_after_sequence = 0U;
        g_photons_campaign_public_count = 0U;
        return;
      }

      if (g_photons_campaign_state ==
          photons_campaign_state_t::FLASH_CUT_PENDING) {
        if (!g_photons_flash_cut_campaign_name[0]) __builtin_trap();
        safeCopy(g_photons_campaign_name, sizeof(g_photons_campaign_name),
                 g_photons_flash_cut_campaign_name);
        g_photons_flash_cut_campaign_name[0] = '\0';
        g_photons_campaign_origin_lap_count = g_photons_custody_lap_count;
        g_photons_campaign_origin_total_lap_gnss_ns =
            g_photons_custody_total_lap_gnss_ns;
        g_photons_campaign_start_after_sequence = fragment.sequence;
        g_photons_campaign_public_count = 0U;
        g_photons_flash_cut_commit_count++;
        g_photons_campaign_state = photons_campaign_state_t::ACTIVE;
        return;
      }

      __builtin_trap();
    }
    return;
  }

  if (g_photons_campaign_state == photons_campaign_state_t::START_PENDING) {
    if (!g_photons_campaign_name[0] || fragment.sequence == 0U) {
      __builtin_trap();
    }
    g_photons_campaign_origin_lap_count = g_photons_custody_lap_count;
    g_photons_campaign_origin_total_lap_gnss_ns =
        g_photons_custody_total_lap_gnss_ns;
    g_photons_campaign_start_after_sequence = fragment.sequence;
    g_photons_campaign_public_count = 0U;
    g_photons_campaign_start_commit_count++;
    g_photons_campaign_state = photons_campaign_state_t::ACTIVE;
  }
}


static void photons_instrument_statistics_reset_commit(void) {
  photons_welford_reset(g_lap_time_welford);
  photons_welford_reset(g_accepted_raw_cycles_welford);
  photons_welford_reset(g_excluded_raw_cycles_welford);
  photons_welford_reset(g_excluded_lap_time_welford);
  g_total_lap_gnss_ns = 0ULL;
  g_photons_stats_update_count = 0U;
  g_photons_stats_reset_count++;
  photons_ppb_windows_seed_origin();

  // Statistical/court epoch only: priority-0 capture and monotonic campaign
  // custody stay live.
  g_raw_cycles_state = photons_fragment_raw_cycles_snapshot_t{};
  g_projection_state = photons_fragment_projection_snapshot_t{};
  g_photons_lap_science_state = photons_lap_science_snapshot_t{};
  g_previous_fragment_mean_cycles_valid = false;
  g_previous_fragment_mean_cycles = 0_D;
  g_photons_stats_reset_pending = false;
  g_photons_stats_reset_commit_count++;
}


static void photons_stats_reset_commit_after_publish(void) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  if (!g_photons_stats_reset_pending) return;
  photons_instrument_statistics_reset_commit();
}


static photons_fragment_recovery_snapshot_t photons_recovery_snapshot(void) {
  photons_fragment_recovery_snapshot_t out{};
  out.restored = g_photons_recovery.restored;
  out.proof_pending = g_photons_recovery.proof_pending;
  out.proof_committed = g_photons_recovery.proof_committed;
  out.generation = g_photons_recovery.generation;
  out.source_sequence = g_photons_recovery.source_sequence;
  out.source_publish_count = g_photons_recovery.source_publish_count;
  out.source_reset_count = g_photons_recovery.source_reset_count;
  out.source_update_count = g_photons_recovery.source_update_count;
  out.source_lap_count = g_photons_recovery.source_lap_count;
  out.source_total_lap_gnss_ns =
      g_photons_recovery.source_total_lap_gnss_ns;
  out.source_custody_lap_count =
      g_photons_recovery.source_custody_lap_count;
  out.source_custody_total_lap_gnss_ns =
      g_photons_recovery.source_custody_total_lap_gnss_ns;
  out.fresh_physical_ancestry =
      g_photons_recovery.publication_started;

  // These false values are part of the scientific contract, not placeholders.
  out.raw_lap_ring_restored = false;
  out.partial_lap_restored = false;
  out.pending_seed_restored = false;
  out.predictor_restored = false;
  out.in_flight_train_restored = false;

  if (!out.restored) return out;

  // Recovery-source custody is permanently comparable because custody survives
  // STATS_RESET.  The resettable instrument N/T is comparable only while the
  // current statistical epoch is the epoch that was restored.  Once reset_count
  // advances, the source stats remain historical provenance rather than a floor
  // for the new epoch.
  if (g_photons_stats_reset_count < out.source_reset_count ||
      g_photons_custody_lap_count < out.source_custody_lap_count ||
      g_photons_custody_total_lap_gnss_ns <
          out.source_custody_total_lap_gnss_ns) {
    __builtin_trap();
  }

  out.custody_lap_delta =
      g_photons_custody_lap_count - out.source_custody_lap_count;

  const bool source_stats_epoch_current =
      g_photons_stats_reset_count == out.source_reset_count;
  if (source_stats_epoch_current) {
    if (g_lap_time_welford.n < out.source_lap_count ||
        g_total_lap_gnss_ns < out.source_total_lap_gnss_ns) {
      __builtin_trap();
    }
    out.accepted_lap_delta = g_lap_time_welford.n - out.source_lap_count;
    if (out.accepted_lap_delta != out.custody_lap_delta) __builtin_trap();
  } else {
    // Custody increments exactly once for every accepted lap and is not reset.
    // It therefore remains the truthful accepted-lap delta after a later
    // statistical reset, without manufacturing a comparison between epochs.
    out.accepted_lap_delta = out.custody_lap_delta;
  }

  // Recovery proof is chronology testimony, not a requirement that this exact
  // one-second row happened to accept a lap.  While the restored statistics epoch
  // remains current, physical publication and logical update chronology must move
  // together.  A lawful source+1 row with zero accepted laps is still the exact
  // successor.  Once published, retain the verdict across later STATS_RESET epochs
  // as durable recovery provenance.
  bool chronology_advanced_now = false;
  if (source_stats_epoch_current) {
    if (g_fragment_sequence < out.source_sequence ||
        g_photons_stats_update_count < out.source_update_count) {
      __builtin_trap();
    }
    const uint32_t sequence_delta =
        g_fragment_sequence - out.source_sequence;
    const uint32_t update_delta =
        g_photons_stats_update_count - out.source_update_count;
    if (sequence_delta != update_delta) __builtin_trap();
    chronology_advanced_now = sequence_delta != 0U;
  }
  out.proof_advanced =
      g_photons_recovery.proof_advanced_published || chronology_advanced_now;
  return out;
}


static void photons_projection_anchor_refresh(void) {
  const time_anchor_snapshot_t anchor = time_anchor_snapshot();

  g_projection_anchor_cache.seq++;
  photons_memory_barrier();

  g_projection_anchor_cache.valid =
      anchor.ok &&
      anchor.valid &&
      anchor.pps_vclock_count != 0U &&
      anchor.dwt_cycles_per_pps_vclock_s != 0U;
  g_projection_anchor_cache.dwt_at_pps_vclock =
      anchor.dwt_at_pps_vclock;
  g_projection_anchor_cache.dwt_cycles_per_second =
      anchor.dwt_cycles_per_pps_vclock_s;
  g_projection_anchor_cache.pps_count = anchor.pps_vclock_count;

  photons_memory_barrier();
  g_projection_anchor_cache.seq++;
}


static bool photons_projection_anchor_snapshot(
    photons_projection_anchor_value_t& out) {
  out = photons_projection_anchor_value_t{};

  for (int attempt = 0; attempt < 3; ++attempt) {
    const uint32_t before = g_projection_anchor_cache.seq;
    if (before & 1U) continue;

    photons_memory_barrier();
    photons_projection_anchor_value_t local{};
    local.valid = g_projection_anchor_cache.valid;
    local.dwt_at_pps_vclock =
        g_projection_anchor_cache.dwt_at_pps_vclock;
    local.dwt_cycles_per_second =
        g_projection_anchor_cache.dwt_cycles_per_second;
    local.pps_count = g_projection_anchor_cache.pps_count;
    photons_memory_barrier();

    const uint32_t after = g_projection_anchor_cache.seq;
    if (before == after && !(after & 1U)) {
      out = local;
      return true;
    }
  }

  return false;
}


static const char* photons_lap_science_disposition_name(uint8_t id) {
  switch ((photons_lap_science_disposition_t)id) {
    case photons_lap_science_disposition_t::ACCEPT:
      return "ACCEPT";
    case photons_lap_science_disposition_t::SCIENCE_EXCLUDE:
      return "SCIENCE_EXCLUDE";
    case photons_lap_science_disposition_t::PENDING_SEED:
      return "PENDING_SEED";
    default:
      return "NONE";
  }
}


static const char* photons_lap_science_reason_name(uint16_t code) {
  switch ((photons_lap_science_exclusion_reason_t)code) {
    case photons_lap_science_exclusion_reason_t::PROJECTION_INVALID:
      return "projection_invalid";
    case photons_lap_science_exclusion_reason_t::SEED_DISAGREEMENT:
      return "seed_disagreement";
    case photons_lap_science_exclusion_reason_t::RAW_CYCLE_EXCURSION:
      return "raw_cycle_excursion";
    case photons_lap_science_exclusion_reason_t::ISR_DELAY:
      return "isr_delay";
    default:
      return "none";
  }
}


static uint32_t photons_lap_science_gate_cycles(uint32_t prediction_cycles) {
  uint32_t gate = prediction_cycles / PHOTONS_SCIENCE_GATE_DIVISOR;
  if (gate < PHOTONS_SCIENCE_GATE_MIN_CYCLES) {
    gate = PHOTONS_SCIENCE_GATE_MIN_CYCLES;
  }
  return gate;
}


static uint64_t photons_lap_science_abs_delta(uint32_t observed,
                                          uint32_t predicted) {
  return (observed >= predicted)
      ? (uint64_t)(observed - predicted)
      : (uint64_t)(predicted - observed);
}


// Exclusion population has one authority: the authored reason ledger.  The
// aggregate excluded counts carried by PHOTONS_FRAGMENT remain convenient schema
// fields, but they are derived testimony and are never independently advanced.
static uint64_t photons_lap_science_excluded_count_from_reasons(
    const photons_lap_science_reason_counts_snapshot_t& reasons) {
  if (UINT64_MAX - reasons.projection_invalid < reasons.seed_disagreement) {
    __builtin_trap();
  }
  const uint64_t partial =
      reasons.projection_invalid + reasons.seed_disagreement;
  if (UINT64_MAX - partial < reasons.raw_cycle_excursion) {
    __builtin_trap();
  }
  const uint64_t partial2 = partial + reasons.raw_cycle_excursion;
  if (UINT64_MAX - partial2 < reasons.isr_delay) __builtin_trap();
  return partial2 + reasons.isr_delay;
}


static uint32_t photons_lap_science_excluded_this_fragment_from_reasons(
    const photons_lap_science_reason_counts_snapshot_t& reasons) {
  const uint64_t total =
      (uint64_t)reasons.projection_invalid_this_fragment +
      (uint64_t)reasons.seed_disagreement_this_fragment +
      (uint64_t)reasons.raw_cycle_excursion_this_fragment +
      (uint64_t)reasons.isr_delay_this_fragment;
  if (total > (uint64_t)UINT32_MAX) __builtin_trap();
  return (uint32_t)total;
}


static void photons_lap_science_validate_exclusion_ledger(
    const photons_lap_science_snapshot_t& science) {
  const uint64_t excluded_count =
      photons_lap_science_excluded_count_from_reasons(
          science.exclusion_reasons);

  // Every finalized exclusion enters the raw-cycle Welford exactly once.  Its N
  // is an independent witness, not a second exclusion-count authority.
  if (science.excluded.raw_cycles.n != excluded_count ||
      science.excluded.projected_lap_ns.n > excluded_count) {
    __builtin_trap();
  }

  if (UINT64_MAX - science.accepted.count < excluded_count) {
    __builtin_trap();
  }
  const uint64_t finalized_count =
      science.accepted.count + excluded_count;
  const uint64_t pending_count = (uint64_t)science.seed_pending_count;
  if (UINT64_MAX - finalized_count < pending_count ||
      science.candidate_count != finalized_count + pending_count) {
    __builtin_trap();
  }
}


static void photons_lap_science_materialize_derived_exclusion_counts(
    photons_lap_science_snapshot_t& science) {
  photons_lap_science_validate_exclusion_ledger(science);
  science.excluded.count =
      photons_lap_science_excluded_count_from_reasons(
          science.exclusion_reasons);
  science.excluded.count_this_fragment =
      photons_lap_science_excluded_this_fragment_from_reasons(
          science.exclusion_reasons);
}


static void photons_batch_add_checked(uint64_t& total, uint64_t value) {
  if (value > UINT64_MAX - total) __builtin_trap();
  total += value;
}

// Exactly one unconsumed completion is possible: only foreground launches the
// next race. Sequence subtraction is intentionally modulo 2^32, including wrap.
static void photons_race_batch_consume(void) {
  const uint32_t owner =
      __atomic_load_n(&g_photons_foreground_owner, __ATOMIC_ACQUIRE);
  if (owner != (uint32_t)photons_foreground_owner_t::FOREGROUND_SERVICE &&
      owner != (uint32_t)photons_foreground_owner_t::FRAGMENT &&
      owner != (uint32_t)photons_foreground_owner_t::COMMAND) {
    __builtin_trap();
  }
  const uint32_t published =
      __atomic_load_n(&g_photons_race_batch_published, __ATOMIC_ACQUIRE);
  const uint32_t consumed =
      __atomic_load_n(&g_photons_race_batch_consumed, __ATOMIC_RELAXED);
  if (published == consumed) return;
  if ((uint32_t)(published - consumed) != 1U) __builtin_trap();

  const auto& source = g_photons_race_batch;
  auto& total = g_photons_foreground_batch;
  if (source.accepted_count != 0ULL) {
    if (total.accepted_count == 0ULL ||
        source.accepted_min_cycles < total.accepted_min_cycles)
      total.accepted_min_cycles = source.accepted_min_cycles;
    if (source.accepted_max_cycles > total.accepted_max_cycles)
      total.accepted_max_cycles = source.accepted_max_cycles;
  }
  if (source.rejected_count != 0ULL) {
    if (total.rejected_count == 0ULL ||
        source.rejected_min_cycles < total.rejected_min_cycles)
      total.rejected_min_cycles = source.rejected_min_cycles;
    if (source.rejected_max_cycles > total.rejected_max_cycles)
      total.rejected_max_cycles = source.rejected_max_cycles;
  }
  photons_batch_add_checked(total.accepted_count, source.accepted_count);
  photons_batch_add_checked(total.accepted_sum_cycles, source.accepted_sum_cycles);
  photons_batch_add_checked(total.accepted_sumsq_cycles, source.accepted_sumsq_cycles);
  photons_batch_add_checked(total.rejected_count, source.rejected_count);
  photons_batch_add_checked(total.rejected_sum_cycles, source.rejected_sum_cycles);
  photons_batch_add_checked(total.rejected_sumsq_cycles, source.rejected_sumsq_cycles);
  photons_batch_add_checked(total.rejected_isr_delay, source.rejected_isr_delay);
  photons_batch_add_checked(total.rejected_excursion, source.rejected_excursion);
  // Scheduling and missing-return accounting have one foreground writer.
  // Completion custody contributes classification/reference state only.
  const bool active = g_photons_race_foreground.active;
  const uint64_t attempts = g_photons_race_foreground.attempt_count;
  const uint64_t ticks = g_photons_race_foreground.cadence_tick_count;
  const uint64_t missed = g_photons_race_foreground.missed_count;
  const uint64_t missed_launch = g_photons_race_foreground.missed_launch_timing_count;
  const uint64_t skipped_not_quiet = g_photons_race_foreground.skipped_not_quiet_count;
  g_photons_race_foreground = g_photons_race_completed;
  g_photons_race_foreground.active = active;
  g_photons_race_foreground.attempt_count = attempts;
  g_photons_race_foreground.cadence_tick_count = ticks;
  g_photons_race_foreground.missed_count = missed;
  g_photons_race_foreground.missed_launch_timing_count = missed_launch;
  g_photons_race_foreground.skipped_not_quiet_count = skipped_not_quiet;
  // Release only after the last batch AND runtime read. Later holdoff edges
  // mutate edge-service state, never the completed publication above.
  __atomic_store_n(&g_photons_race_batch_consumed, published, __ATOMIC_RELEASE);
}

static photons_race_batch_t photons_race_batch_take(void) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  photons_race_batch_consume();
  const photons_race_batch_t out = g_photons_foreground_batch;
  g_photons_foreground_batch = photons_race_batch_t{};
  return out;
}

static Double photons_batch_m2(uint64_t n, uint64_t sum, uint64_t sumsq) {
  if (n < 2ULL) return 0_D;
  const Double dsum = (Double)sum;
  Double m2 = (Double)sumsq - (dsum * dsum / (Double)n);
  if (m2 < 0_D && m2 > -0.5_D) m2 = 0_D;
  if (m2 < 0_D) __builtin_trap();
  return m2;
}


// Alpha lower envelope has independent foreground-only custody. Never put this
// histogram in the per-race SPSC batch: that batch is copied at flight cadence.
// Counting is O(1) per provisional accepted race. The core gate finalizes that
// population before the envelope is evaluated; both scans run only at 1 Hz.
static constexpr uint32_t PHOTONS_ENVELOPE_HISTORY = 8U;
static constexpr uint32_t PHOTONS_ENVELOPE_LOW_PERCENT = 1U;
static constexpr uint32_t PHOTONS_ENVELOPE_HIGH_PERCENT = 10U;
static constexpr uint32_t PHOTONS_ENVELOPE_MIN_COUNT = 1000U;
static_assert(0U < PHOTONS_ENVELOPE_LOW_PERCENT &&
              PHOTONS_ENVELOPE_LOW_PERCENT < PHOTONS_ENVELOPE_HIGH_PERCENT &&
              PHOTONS_ENVELOPE_HIGH_PERCENT <= 100U,
              "Envelope rank interval must be ordered within (0,100]");

struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) photons_envelope_store_t {
  photons_envelope_histogram_t live{};
  photons_envelope_histogram_t latest_histogram{};
  photons_envelope_snapshot_t latest{};
  photons_envelope_snapshot_t history[PHOTONS_ENVELOPE_HISTORY]{};
  uint32_t history_next = 0U;
  uint32_t history_count = 0U;
  uint32_t next_center_cycles = 0U;
};
static photons_envelope_store_t g_photons_envelope DMAMEM;
static_assert(sizeof(photons_envelope_store_t) <= 2304U,
              "Review the envelope typed RAM2 budget after layout changes");

static void photons_envelope_reset(void) {
  // RAM2 is NOLOAD. Also called whenever physical recovery discards a batch.
  g_photons_envelope = photons_envelope_store_t{};
}

static void photons_envelope_observe(uint32_t raw_cycles,
                                     uint32_t reference_cycles) {
  auto& e = g_photons_envelope;
  auto& h = e.live;
  if (h.count == 0ULL) {
    const uint32_t center = e.next_center_cycles != 0U
        ? e.next_center_cycles : reference_cycles;
    if (center == 0U) __builtin_trap();
    h.origin_cycles = center > PHOTONS_ENVELOPE_BINS / 2U
        ? center - PHOTONS_ENVELOPE_BINS / 2U : 0U;
  }
  // Same fragment count bound as photons_drain_race_batch(). No bin may wrap.
  if (h.count == UINT32_MAX) __builtin_trap();
  ++h.count;
  if (raw_cycles < h.origin_cycles) {
    if (h.underflow++ == 0ULL || raw_cycles > h.underflow_max_cycles)
      h.underflow_max_cycles = raw_cycles;
  } else if (raw_cycles - h.origin_cycles >= PHOTONS_ENVELOPE_BINS) {
    if (h.overflow++ == 0ULL || raw_cycles < h.overflow_min_cycles)
      h.overflow_min_cycles = raw_cycles;
  } else {
    ++h.bins[raw_cycles - h.origin_cycles];
  }
}

static const char* photons_envelope_state(const photons_envelope_snapshot_t& s) {
  if (s.accepted_count == 0ULL) return "NO_SAMPLES";
  if (s.accepted_count < PHOTONS_ENVELOPE_MIN_COUNT) return "LOW_SUPPORT";
  // Include unseen tails in rank positions. Never renormalize to in-range N.
  if (100ULL * s.underflow > PHOTONS_ENVELOPE_LOW_PERCENT * s.accepted_count ||
      100ULL * (s.accepted_count - s.overflow) <
          PHOTONS_ENVELOPE_HIGH_PERCENT * s.accepted_count) return "CENSORED";
  return "ESTIMATED";
}

static uint64_t photons_envelope_bin_weight(uint64_t before, uint32_t count,
                                            uint64_t low, uint64_t high) {
  const uint64_t begin = 100ULL * before;
  const uint64_t end = 100ULL * (before + count);
  const uint64_t left = begin > low ? begin : low;
  const uint64_t right = end < high ? end : high;
  return right > left ? right - left : 0ULL;
}

static void photons_envelope_estimate(const photons_envelope_histogram_t& h,
                                      photons_envelope_snapshot_t& out) {
  const uint64_t low = PHOTONS_ENVELOPE_LOW_PERCENT * h.count;
  const uint64_t high = PHOTONS_ENVELOPE_HIGH_PERCENT * h.count;
  uint64_t before = h.underflow;
  uint64_t weight = 0ULL;
  Double sum = 0_D;
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i) {
    const uint64_t w = photons_envelope_bin_weight(before, h.bins[i], low, high);
    before += h.bins[i];
    if (w == 0ULL) continue;
    if (out.selected_bins == 0U) out.selected_first_cycles = h.origin_cycles + i;
    out.selected_last_cycles = h.origin_cycles + i;
    ++out.selected_bins;
    weight += w;
    sum += (Double)w * (Double)i;
  }
  if (weight != high - low || weight == 0ULL) __builtin_trap();
  const Double mean_offset = sum / (Double)weight;
  // Second pass about a small centered value avoids subtracting large squares.
  Double m2 = 0_D;
  before = h.underflow;
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i) {
    const uint64_t w = photons_envelope_bin_weight(before, h.bins[i], low, high);
    before += h.bins[i];
    const Double delta = (Double)i - mean_offset;
    m2 += (Double)w * delta * delta;
  }
  out.selected_mean_cycles = (Double)h.origin_cycles + mean_offset;
  // Descriptive weighted population SD, deliberately no selected SD/sqrt(N).
  out.selected_sd_cycles = sqrt(m2 / (Double)weight);
}

// DRACONIAN V runs once at the cut. No persistent peak tracker.
struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) draconian_store_t {
  photons_envelope_histogram_t input;
  photons_nor14_t pairs[PHOTONS_ENVELOPE_BINS];
  uint32_t launch_pairs[PHOTONS_ENVELOPE_BINS];
};
static draconian_store_t g_draconian DMAMEM;

static FLASHMEM void draconian_clear_pairs() {
  for (auto& b : g_draconian.pairs) b = {};
  for (auto& n : g_draconian.launch_pairs) n = 0;
}

static FLASHMEM const char* draconian_name(draconian_state_t state) {
  switch (state) {
    case draconian_state_t::EMPTY: return "EMPTY";
    case draconian_state_t::THIN: return "LOW_SUPPORT";
    case draconian_state_t::CLIPPED: return "CENSORED";
    case draconian_state_t::WIDE: return "BROAD";
    case draconian_state_t::JUMP: return "PEAK_LOST";
    case draconian_state_t::SPLIT: return "AMBIGUOUS";
    case draconian_state_t::WARMUP: return "WARMUP";
    case draconian_state_t::ACQUIRED: return "ACQUIRED";
    case draconian_state_t::RESET: return "REACQUIRING";
    case draconian_state_t::BYPASS: return "BYPASS";
    case draconian_state_t::RECOVERED: return "RECOVERY_HOLD";
    case draconian_state_t::KEEP: return "SELECTED";
  }
  __builtin_trap();
}

static constexpr uint32_t PHOTONS_CORE_HISTORY = 8U;

struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) photons_core_store_t {
  photons_envelope_histogram_t latest_input_histogram{};
  photons_core_snapshot_t latest{};
  photons_core_snapshot_t history[PHOTONS_CORE_HISTORY]{};
  uint64_t rejection_total = 0ULL;
  uint32_t fragments = 0, held = 0, rescued = 0, training = 0;
  uint32_t history_next = 0U;
  uint32_t history_count = 0U;
};
static photons_core_store_t g_photons_core DMAMEM;
static_assert(sizeof(photons_core_store_t) <= 2304U,
              "Review the core typed RAM2 budget after layout changes");

static void photons_core_reset(void) {
  // RAM2 is NOLOAD; reset with the physical race ancestry, not STATS_RESET.
  g_photons_core = photons_core_store_t{};
  g_draconian.input = {};
  draconian_clear_pairs();
}

static const char* photons_core_state_name(photons_core_state_t state) {
  switch (state) {
    case photons_core_state_t::NO_SAMPLES: return "NO_SAMPLES";
    case photons_core_state_t::LOW_SUPPORT: return "LOW_SUPPORT";
    case photons_core_state_t::CENSORED: return "CENSORED";
    case photons_core_state_t::BROAD_POPULATION: return "BROAD_POPULATION";
    case photons_core_state_t::BYPASS: return "BYPASS";
    case photons_core_state_t::FILTERED: return "FILTERED";
  }
  __builtin_trap();
}

static uint64_t photons_core_multiply_checked(uint64_t left, uint64_t right) {
  if (right != 0ULL && left > UINT64_MAX / right) __builtin_trap();
  return left * right;
}

// Transfer the exact selected bin moments into the canonical race batch.
// An empty interval withholds the fragment rather than publishing a mixture.
static FLASHMEM void photons_trim(photons_race_batch_t& batch,
    photons_envelope_histogram_t& h, uint32_t first_bin, uint32_t last_bin) {
  uint64_t kept_count = 0ULL;
  uint64_t kept_sum = 0ULL;
  uint64_t kept_sumsq = 0ULL;
  uint32_t kept_min = 0U;
  uint32_t kept_max = 0U;
  for (uint32_t i = first_bin; i <= last_bin; ++i) {
    const uint32_t count = h.bins[i];
    if (count == 0U) continue;
    const uint32_t value = h.origin_cycles + i;
    if (kept_count == 0ULL) kept_min = value;
    kept_max = value;
    photons_batch_add_checked(kept_count, count);
    photons_batch_add_checked(kept_sum,
        photons_core_multiply_checked(count, value));
    photons_batch_add_checked(kept_sumsq,
        photons_core_multiply_checked(count, (uint64_t)value * value));
  }
  if (kept_count > batch.accepted_count ||
      kept_sum > batch.accepted_sum_cycles ||
      kept_sumsq > batch.accepted_sumsq_cycles) __builtin_trap();
  const uint64_t removed_count = batch.accepted_count - kept_count;
  const uint64_t removed_sum = batch.accepted_sum_cycles - kept_sum;
  const uint64_t removed_sumsq = batch.accepted_sumsq_cycles - kept_sumsq;
  uint64_t early = h.underflow;
  uint64_t late = h.overflow;
  uint32_t removed_min = UINT32_MAX;
  uint32_t removed_max = 0U;
  if (h.underflow != 0ULL) {
    removed_min = batch.accepted_min_cycles;
    removed_max = h.underflow_max_cycles;
  }
  if (h.overflow != 0ULL) {
    if (h.overflow_min_cycles < removed_min)
      removed_min = h.overflow_min_cycles;
    if (batch.accepted_max_cycles > removed_max)
      removed_max = batch.accepted_max_cycles;
  }
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i) {
    if (i >= first_bin && i <= last_bin) continue;
    const uint32_t count = h.bins[i];
    if (count == 0U) continue;
    const uint32_t value = h.origin_cycles + i;
    if (value < removed_min) removed_min = value;
    if (value > removed_max) removed_max = value;
    if (i < first_bin) early += count;
    else late += count;
  }
  if (early + late != removed_count) __builtin_trap();
  if (removed_count != 0ULL) {
    if (batch.rejected_count == 0ULL || removed_min < batch.rejected_min_cycles)
      batch.rejected_min_cycles = removed_min;
    if (removed_max > batch.rejected_max_cycles)
      batch.rejected_max_cycles = removed_max;
    photons_batch_add_checked(batch.rejected_count, removed_count);
    photons_batch_add_checked(batch.rejected_sum_cycles, removed_sum);
    photons_batch_add_checked(batch.rejected_sumsq_cycles, removed_sumsq);
    photons_batch_add_checked(batch.rejected_excursion, removed_count);
    photons_batch_add_checked(g_photons_core.rejection_total, removed_count);
  } else if (removed_sum != 0ULL || removed_sumsq != 0ULL) {
    __builtin_trap();
  }

  batch.accepted_count = kept_count;
  batch.accepted_sum_cycles = kept_sum;
  batch.accepted_sumsq_cycles = kept_sumsq;
  batch.accepted_min_cycles = kept_min;
  batch.accepted_max_cycles = kept_max;
  // The envelope and canonical batch now describe exactly the same population.
  // The untouched BEFORE histogram was saved in draconian_cut().
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i)
    if (i < first_bin || i > last_bin) h.bins[i] = 0U;
  h.count = kept_count;
  h.underflow = 0ULL;
  h.overflow = 0ULL;
  h.underflow_max_cycles = 0U;
  h.overflow_min_cycles = 0U;
}

// Foreground only. Keep the live observations out of both the ISR packet
// and the per-shot handoff. The fragment owner freezes one row at each cut.
struct race_example_t {
  uint32_t shot, launch, r, f;
  uint16_t tx; // paired only, bounded by NOR14_TX_MAX
  uint8_t bracket, basepri;
};
struct race_row_t {
  uint32_t sequence, cut_ms, hz, cps, attempts;
  uint8_t pending_in, pending_out;
  nor14_result_t early_tail;
  uint32_t completed, missed, quiet, bad_launch, bad_miss, irq_delay, excursion;
  uint32_t irq_pps, irq_ocxo1, irq_ocxo2, irq_qtimer, irq_cont;
  uint64_t early_seen, late_seen;
  uint32_t early_miss, prelaunch, early_stretched, early_shot, early_launch, early_bracket;
  int32_t early_min, early_max;
  uint32_t early_tx, early_rx;
  uint32_t input, kept, minimum, maximum, under, over, rank[6];
  uint32_t pairs, unknown, basepri_n, bracket_max, tx_min, tx_max;
  uint64_t r_sum, f_sum, tx_sum;
  race_example_t shortest, longest;
  uint32_t high_uv, low_uv;
};
// REPORT_RACES keeps two diagnostic pages. Acquisition and CORE keep their own data.
static constexpr uint32_t RACE_PAGE = 12U;
static constexpr uint32_t RACE_HISTORY = 2U * RACE_PAGE;
static race_row_t g_race_live{};
static photons_pathology_t g_pathology{};
static_assert(PHOTONS_ENVELOPE_BINS == 128);
static_assert(sizeof(pf::Collector) <= 10240U, "PHOTONS forensic RAM2 budget");
alignas(32) static pf::Collector pilot DMAMEM;
static bool pf_requested = false;

static void pathology_blocker(photons_pathology_t::causes_t& b, interrupt_delay_cause_t c) {
  using C = interrupt_delay_cause_t;
  switch (c) {
    case C::PPS: ++b.pps; break;
    case C::OCXO1: ++b.ocxo1; break;
    case C::OCXO2: ++b.ocxo2; break;
    case C::VCLOCK_TIMEPOP: ++b.qtimer; break;
    case C::CONTINUATION: ++b.cont; break;
    case C::PHOTODIODE: ++b.pd; break;
    case C::ADC_HIGH: ++b.adc; break;
    default: ++b.other; break;
  }
}

static void pathology_observe(const interrupt_photodiode_edge_t& e, uint32_t basepri) {
  auto& p = g_pathology;
  const auto& d = e.interrupt_delay;
  if (!d.valid) ++p.unknown;
  else if (!d.delayed) ++p.on_time;
  else pathology_blocker(p.rise, d.delayed_by);
  // Context counters can overlap. None alone establishes a delay.
  p.launch += e.during_launch;
  p.spin += e.spin_shadow;
  p.preempt += e.lower_active;
  p.basepri += basepri != 0;
  using F = fall_witness_t;
  switch (e.tail.result) {
    case nor14_result_t::OFF: ++p.off; break;
    case nor14_result_t::MISSING: ++p.missing; break;
    case nor14_result_t::IRQ: ++p.irq; break;
    case nor14_result_t::DELAYED:
      switch (e.fall) {
        case F::MASKED: ++p.masked; break;
        case F::REARM: ++p.rearm; break;
        case F::PEER: pathology_blocker(p.fall, e.fall_peer); break;
        case F::HIGH_PIN: ++p.high_pin; break;
        case F::PENDING: ++p.pending; break;
        case F::BUDGET: ++p.budget; break;
        case F::NONE: ++p.fall.other; break;
      }
  }
}

struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) race_history_t {
  race_row_t rows[RACE_HISTORY];
};
static race_history_t g_race_history DMAMEM;
static_assert(sizeof(race_history_t) <= 6656U, "PHOTONS race history RAM2 budget");
static uint32_t g_race_next, g_race_count;

// Nearest ranks over ALL CORE inputs, including seed replay and unpaired
// returns. A censored rank stays zero (outside the receive gate) and is
// omitted on the wire. The exact extremes survive histogram clipping.
static FLASHMEM void race_ranks(const photons_race_batch_t& batch,
                                const photons_envelope_histogram_t& h) {
  auto& a = g_race_live;
  a.input = (uint32_t)h.count;
  if (!a.input) return;
  a.minimum = batch.accepted_min_cycles;
  a.maximum = batch.accepted_max_cycles;
  a.under = (uint32_t)h.underflow;
  a.over = (uint32_t)h.overflow;
  static constexpr uint32_t pct[] = {1, 5, 10, 50, 90, 99};
  uint64_t before = h.underflow;
  uint32_t k = 0;
  for (uint32_t i = 0; i < PHOTONS_ENVELOPE_BINS && k < 6; ++i) {
    const uint64_t after = before + h.bins[i];
    while (k < 6 && h.count * pct[k] <= after * 100U) {
      if (h.count * pct[k] > before * 100U) a.rank[k] = h.origin_cycles + i;
      ++k;
    }
    before = after;
  }
}

// RAM2 is NOLOAD. Only normal foreground pair delivery feeds the controls.
alignas(32) static pd_scope::Run scope_run DMAMEM;
static bool scope_active = false;

static void race_pair(const photons_race_launch_t& shot, uint32_t r,
                      const interrupt_photodiode_edge_t& edge, uint32_t basepri) {
  auto& a = g_race_live;
  if (scope_active && shot.sequence != scope_run.skip_sequence) {
    ++scope_run.pairs;
    scope_run.irq_rise.add(r);
    scope_run.irq_fall.add(r - shot.tx_cycles + edge.tail.rx_cycles);
  }
  if (!edge.interrupt_delay.valid) ++a.unknown;
  if (basepri) ++a.basepri_n;
  if (!a.pairs || shot.tx_cycles < a.tx_min) a.tx_min = shot.tx_cycles;
  if (shot.tx_cycles > a.tx_max) a.tx_max = shot.tx_cycles;
  if (!a.pairs || r < a.shortest.r || r > a.longest.r) {
    const race_example_t x{shot.sequence, shot.dwt, r, r - shot.tx_cycles + edge.tail.rx_cycles,
                           (uint16_t)shot.tx_cycles, (uint8_t)shot.launch_bracket_cycles,
                           (uint8_t)basepri};
    if (!a.pairs || r < a.shortest.r) a.shortest = x;
    if (!a.pairs || r > a.longest.r) a.longest = x;
  }
  ++a.pairs;
}

static void race_miss(const photons_race_launch_t& shot) {
  auto& a = g_race_live;
  if (shot.launch_bracket_cycles > a.bracket_max) a.bracket_max = shot.launch_bracket_cycles;
  int32_t r;
  nor14_tail_t tail;
  if (!interrupt_photodiode_early_miss(shot.dwt, r, tail)) return;
  if (r < 0) ++a.prelaunch;
  if (shot.launch_bracket_cycles > INTERRUPT_PHOTODIODE_LAUNCH_BRACKET_MAX_CYCLES)
    ++a.early_stretched;
  if (!a.early_miss || r < a.early_min) {
    a.early_min = r;
    a.early_shot = shot.sequence;
    a.early_launch = shot.dwt;
    a.early_bracket = shot.launch_bracket_cycles;
    a.early_tx = shot.tx_cycles;
    a.early_tail = tail.result;
    a.early_rx = tail.rx_cycles;
  }
  if (!a.early_miss || r > a.early_max) a.early_max = r;
  ++a.early_miss;
}

static FLASHMEM void race_freeze(const photons_fragment_snapshot_t& f, uint32_t ms) {
  auto& a = g_race_live;
  a.sequence = f.sequence;
  a.cut_ms = ms;
  a.hz = f.race_applied_laps_per_second;
  a.cps = f.core.dwt_cycles_per_second;
  a.attempts = f.race_attempts_this_fragment;
  a.pending_in = f.race_pending_return_count_previous;
  a.pending_out = f.race_pending_return_count;
  a.completed = f.race_completed_this_fragment;
  a.missed = f.race_missed_this_fragment;
  a.quiet = f.race_skipped_not_quiet_this_fragment;
  a.bad_launch = (uint32_t)f.race_rejected_launch_timing_this_fragment;
  a.bad_miss = (uint32_t)f.race_missed_launch_timing_this_fragment;
  a.irq_delay = f.race_rejected_isr_delay_this_fragment;
  a.excursion = f.race_rejected_excursion_this_fragment;
  a.early_seen = f.race_spurious_early_this_fragment;
  a.late_seen = f.race_spurious_late_this_fragment;
  a.kept = (uint32_t)f.core.retained_count;
  // draconian_cut froze the original paired sums before exclusion.
  const auto& pd = f.pd_out;
  auto uv = [](uint64_t sum, uint64_t n) -> uint32_t {
    const uint64_t scale = 4095ULL * n;
    return n ? (uint32_t)((sum * 3300000ULL + scale / 2U) / scale) : UINT32_MAX;
  };
  a.high_uv = uv(pd.high_sum, pd.sample_count);
  a.low_uv = uv(pd.low_sum, pd.low_sample_count);
  g_race_history.rows[g_race_next] = a;
  g_race_next = (g_race_next + 1U) % RACE_HISTORY;
  if (g_race_count < RACE_HISTORY) ++g_race_count;
  a = {};
}

static FLASHMEM void draconian_cut(photons_race_batch_t& batch,
    photons_envelope_histogram_t& h, photons_core_snapshot_t& s) {
  g_draconian.input = h;
  s.before_count = (uint32_t)h.count;
  if (h.count) s.before_mean_cycles = Double(batch.accepted_sum_cycles) / Double(h.count);
  s.selection = draconian_peak(h, s.peak_lo, s.peak_hi);
  const bool keep = s.selection == draconian_state_t::KEEP;
  const uint32_t lo = keep ? s.peak_lo - h.origin_cycles : PHOTONS_ENVELOPE_BINS;
  const uint32_t hi = keep ? s.peak_hi - h.origin_cycles : 0;
  // Until the cut, g_nor14 holds changes and pairs outside the histogram.
  // Preserve the original sums for report_races, including censored pairs.
  photons_nor14_t selected{};
  selected.changes = g_nor14.changes;
  for (uint32_t i = 0; i < PHOTONS_ENVELOPE_BINS; ++i) {
    const auto& b = g_draconian.pairs[i];
    g_nor14.merge(b);
    if (pilot.live.enabled) pilot.live.delay.bin(i, lo, hi, b.n, b.r, b.f2);
    if (i >= lo && i <= hi) {
      selected.merge(b);
      if (pilot.live.enabled) pilot.select(i);
      g_pathology.launch_peak += g_draconian.launch_pairs[i];
    }
  }
  g_race_live.r_sum = g_nor14.r;
  g_race_live.f_sum = g_nor14.f2 / 2U;
  g_race_live.tx_sum = g_nor14.tx;
  g_pathology.peak_pairs = selected.n;
  g_nor14 = selected;
  draconian_clear_pairs();
  // If the histogram cannot resolve a complete winner, reposition its window
  // using the BEFORE mean. This controls coverage, not population membership.
  if (!keep && h.count)
    g_photons_envelope.next_center_cycles = (uint32_t)(s.before_mean_cycles + 0.5_D);
  photons_trim(batch, h, lo, hi);
}

static FLASHMEM void photons_core_finish(photons_race_batch_t& batch,
                                         uint32_t cps, uint32_t sequence) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  auto& c = g_photons_core;
  auto& h = g_photons_envelope.live;
  if (h.count != batch.accepted_count || h.count > UINT32_MAX)
    __builtin_trap();
  uint64_t histogram_count = h.underflow + h.overflow;
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i)
    histogram_count += h.bins[i];
  if (histogram_count != h.count) __builtin_trap();
  race_ranks(batch, h);
  auto& s = c.latest;
  s = photons_core_snapshot_t{};
  draconian_cut(batch, h, s);
  ++c.fragments;
  if (s.selection != draconian_state_t::KEEP) ++c.held;
  c.latest_input_histogram = h;
  s.sequence = sequence;
  s.dwt_cycles_per_second = cps;
  s.input_count = batch.accepted_count;
  s.retained_count = batch.accepted_count;
  if (batch.accepted_count != 0ULL) {
    if (cps == 0U) __builtin_trap();
    s.input_mean_cycles = (Double)batch.accepted_sum_cycles /
                          (Double)batch.accepted_count;
    s.input_sd_cycles = batch.accepted_count > 1ULL ? sqrt(photons_batch_m2(
        batch.accepted_count, batch.accepted_sum_cycles,
        batch.accepted_sumsq_cycles) / (Double)(batch.accepted_count - 1ULL)) : 0_D;
    s.retained_mean_cycles = s.input_mean_cycles;
    s.retained_sd_cycles = s.input_sd_cycles;
  }
  // DRACONIAN V is the only population cut: no subsequent median/MAD gate.
  s.state = h.count ? photons_core_state_t::BYPASS : photons_core_state_t::NO_SAMPLES;
  s.rejected_count_total = c.rejection_total;
  if (s.input_count != s.retained_count + s.rejected_early_count +
                       s.rejected_late_count) __builtin_trap();
  c.history[c.history_next] = s;
  c.history_next = (c.history_next + 1U) % PHOTONS_CORE_HISTORY;
  if (c.history_count < PHOTONS_CORE_HISTORY) ++c.history_count;
}

static FLASHMEM void photons_envelope_finish(const photons_race_batch_t& batch,
                                             uint32_t cps, uint32_t sequence) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  auto& e = g_photons_envelope;
  if (e.live.count != batch.accepted_count) __builtin_trap();
  e.latest_histogram = e.live;
  e.live = photons_envelope_histogram_t{};
  const auto& h = e.latest_histogram;
  auto& s = e.latest;
  s = photons_envelope_snapshot_t{};
  s.sequence = sequence;
  s.dwt_cycles_per_second = cps;
  s.accepted_count = h.count;
  s.origin_cycles = h.origin_cycles;
  s.underflow = h.underflow;
  s.overflow = h.overflow;
  uint64_t accounted = h.underflow + h.overflow;
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i) {
    accounted += h.bins[i];
    if (h.bins[i] > s.in_range_mode_count) {
      s.in_range_mode_count = h.bins[i];
      s.in_range_mode_cycles = h.origin_cycles + i;
    }
  }
  if (accounted != h.count) __builtin_trap();
  if (h.count != 0ULL) {
    if (cps == 0U) __builtin_trap();
    s.accepted_mean_cycles = (Double)batch.accepted_sum_cycles / (Double)h.count;
    s.accepted_sd_cycles = h.count > 1ULL ? sqrt(photons_batch_m2(
        h.count, batch.accepted_sum_cycles, batch.accepted_sumsq_cycles) /
        (Double)(h.count - 1ULL)) : 0_D;
    // Recentering uses the full accepted batch, even if the selected ranks were
    // censored. A clipped window therefore reacquires without a firmware reboot.
    e.next_center_cycles = (uint32_t)(s.accepted_mean_cycles + 0.5_D);
  }
  if (!strcmp(photons_envelope_state(s), "ESTIMATED"))
    photons_envelope_estimate(h, s);
  e.history[e.history_next] = s;
  e.history_next = (e.history_next + 1U) % PHOTONS_ENVELOPE_HISTORY;
  if (e.history_count < PHOTONS_ENVELOPE_HISTORY) ++e.history_count;
}


struct photons_fragment_drain_result_t {
  uint32_t raw_laps = 0U;
  uint32_t projected_laps = 0U;
  uint64_t total_cycles = 0ULL;
  uint32_t min_cycles = 0U;
  uint32_t max_cycles = 0U;
  Double high1_mv = 0_D;
  photons_fragment_welford_snapshot_t flight{};
};

// Snapshot once: the race and both voltage witnesses share the exact same RAW
// moments, which also feed the instrument and the campaign custody counters.
static FLASHMEM void photons_publish_flight_batch(
    photons_fragment_drain_result_t& result,
    const photons_welford_state_t& raw) {
  result.flight = photons_welford_snapshot(raw);
  const auto& flight = result.flight;
  if (flight.min <= 0_D) __builtin_trap();
  photons_welford_merge_batch(g_lap_time_welford, flight.n, flight.mean,
                               flight.m2, flight.min, flight.max);

  // Round once for both integer counters, after weighting by accepted races.
  const uint64_t accepted_ns = (uint64_t)(Double(flight.n) * flight.mean + 0.5_D);
  g_total_lap_gnss_ns += accepted_ns;
  g_photons_custody_lap_count += flight.n;
  g_photons_custody_total_lap_gnss_ns += accepted_ns;
}

static FLASHMEM photons_fragment_drain_result_t photons_drain_race_batch(
    const photons_pd_out_batch_t& pd_out_batch) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  photons_fragment_drain_result_t result{};

  g_photons_lap_science_state.candidates_this_fragment = 0U;
  g_photons_lap_science_state.accepted.count_this_fragment = 0U;
  g_photons_lap_science_state.exclusion_reasons.projection_invalid_this_fragment = 0U;
  g_photons_lap_science_state.exclusion_reasons.seed_disagreement_this_fragment = 0U;
  g_photons_lap_science_state.exclusion_reasons.raw_cycle_excursion_this_fragment = 0U;
  g_photons_lap_science_state.exclusion_reasons.isr_delay_this_fragment = 0U;

  photons_race_batch_t race_batch = photons_race_batch_take();
  const uint64_t race_finalized =
      race_batch.accepted_count + race_batch.rejected_count;
  if (race_finalized > (uint64_t)UINT32_MAX) __builtin_trap();

  const uint32_t race_cps = race_batch.accepted_count != 0ULL
      ? interrupt_dynamic_cps() : 0U;
  // Finalize exact science membership before any Welford, numerator, count,
  // bucket, or campaign sees this batch. No averaging across seconds occurs.
  photons_core_finish(race_batch, race_cps, g_fragment_sequence + 1U);
  photons_envelope_finish(race_batch, race_cps, g_fragment_sequence + 1U);

  // No plateau assumption: report every completed HIGH sample, independently
  // of whether any races survived, and publish races even without a sample.
  if (pd_out_batch.sample_count != 0ULL) {
    result.high1_mv = Double(pd_out_batch.high_sum) / Double(pd_out_batch.sample_count)
                      * 3300_D / 4095_D;
  }

  if (race_batch.accepted_count != 0ULL) {
    const uint32_t cps = race_cps;
    if (cps == 0U) __builtin_trap();
    const Double n = (Double)race_batch.accepted_count;
    const Double mean_cycles = (Double)race_batch.accepted_sum_cycles / n;
    const Double m2_cycles = photons_batch_m2(
        race_batch.accepted_count,
        race_batch.accepted_sum_cycles,
        race_batch.accepted_sumsq_cycles);
    const Double ns_per_cycle =
        (Double)PHOTONS_NS_PER_SECOND / (Double)cps;
    const Double mean_ns = mean_cycles * ns_per_cycle;
    const Double min_ns = (Double)race_batch.accepted_min_cycles * ns_per_cycle;
    const Double max_ns = (Double)race_batch.accepted_max_cycles * ns_per_cycle;
    if (min_ns <= 0_D) __builtin_trap();
    const Double m2_ns = m2_cycles * ns_per_cycle * ns_per_cycle;
    photons_welford_merge_batch(
        g_accepted_raw_cycles_welford,
        race_batch.accepted_count,
        mean_cycles,
        m2_cycles,
        (Double)race_batch.accepted_min_cycles,
        (Double)race_batch.accepted_max_cycles);
    photons_publish_flight_batch(result, {
        race_batch.accepted_count, mean_ns, m2_ns, min_ns, max_ns});
    g_photons_lap_science_state.accepted.count += race_batch.accepted_count;
    g_photons_lap_science_state.accepted.count_this_fragment +=
        (uint32_t)race_batch.accepted_count;
  }

  if (race_batch.rejected_count != 0ULL) {
    const Double n = (Double)race_batch.rejected_count;
    const Double mean_cycles = (Double)race_batch.rejected_sum_cycles / n;
    const Double m2_cycles = photons_batch_m2(
        race_batch.rejected_count,
        race_batch.rejected_sum_cycles,
        race_batch.rejected_sumsq_cycles);
    photons_welford_merge_batch(
        g_excluded_raw_cycles_welford,
        race_batch.rejected_count,
        mean_cycles,
        m2_cycles,
        (Double)race_batch.rejected_min_cycles,
        (Double)race_batch.rejected_max_cycles);
    g_photons_lap_science_state.exclusion_reasons.isr_delay +=
        race_batch.rejected_isr_delay;
    g_photons_lap_science_state.exclusion_reasons.isr_delay_this_fragment +=
        (uint32_t)race_batch.rejected_isr_delay;
    g_photons_lap_science_state.exclusion_reasons.raw_cycle_excursion +=
        race_batch.rejected_excursion;
    g_photons_lap_science_state.exclusion_reasons.raw_cycle_excursion_this_fragment +=
        (uint32_t)race_batch.rejected_excursion;
  }

  g_photons_lap_science_state.candidate_count += race_finalized;
  g_photons_lap_science_state.candidates_this_fragment +=
      (uint32_t)race_finalized;
  g_raw_cycles_state.completed_lap_count += race_finalized;
  // Autonomous raw exclusions never enter projection custody.  Only accepted
  // flights are converted into projected flight-time statistics.
  g_projection_state.attempt_count += race_batch.accepted_count;
  g_projection_state.success_count += race_batch.accepted_count;
  // batch_take() acquired the reference metadata with these exact completions.
  // A later ISR return cannot alter this foreground-owned value.
  g_photons_lap_science_state.predictor_valid =
      g_photons_race_foreground.reference_valid;
  g_photons_lap_science_state.predictor_cycles =
      g_photons_race_foreground.reference_cycles;
  g_photons_lap_science_state.gate_cycles =
      g_photons_race_foreground.reference_gate_cycles;

  result.raw_laps = (uint32_t)race_finalized;
  result.projected_laps = (uint32_t)race_batch.accepted_count;
  result.total_cycles = race_batch.accepted_sum_cycles +
                        race_batch.rejected_sum_cycles;
  if (race_batch.accepted_min_cycles != 0U) result.min_cycles = race_batch.accepted_min_cycles;
  if (race_batch.rejected_min_cycles != 0U &&
      (result.min_cycles == 0U || race_batch.rejected_min_cycles < result.min_cycles)) {
    result.min_cycles = race_batch.rejected_min_cycles;
  }
  if (race_batch.accepted_max_cycles > result.max_cycles) {
    result.max_cycles = race_batch.accepted_max_cycles;
  }
  if (race_batch.rejected_max_cycles > result.max_cycles) {
    result.max_cycles = race_batch.rejected_max_cycles;
  }

  g_raw_cycles_state.valid =
      g_raw_cycles_state.completed_lap_count != 0ULL;
  g_raw_cycles_state.laps_this_fragment = result.raw_laps;
  g_raw_cycles_state.total_cycles_this_fragment = result.total_cycles;
  g_raw_cycles_state.min_cycles_this_fragment = result.min_cycles;
  g_raw_cycles_state.max_cycles_this_fragment = result.max_cycles;
  g_raw_cycles_state.mean_cycles_this_fragment =
      (result.raw_laps != 0U)
          ? (Double)result.total_cycles / (Double)result.raw_laps
          : 0_D;

  g_raw_cycles_state.previous_fragment_mean_valid =
      g_previous_fragment_mean_cycles_valid;
  g_raw_cycles_state.previous_fragment_mean_cycles =
      g_previous_fragment_mean_cycles;
  g_raw_cycles_state.fragment_mean_residual_cycles =
      (result.raw_laps != 0U && g_previous_fragment_mean_cycles_valid)
          ? g_raw_cycles_state.mean_cycles_this_fragment -
                g_previous_fragment_mean_cycles
          : 0_D;

  if (result.raw_laps != 0U) {
    g_previous_fragment_mean_cycles =
        g_raw_cycles_state.mean_cycles_this_fragment;
    g_previous_fragment_mean_cycles_valid = true;
  }

  g_photons_lap_science_state.valid =
      g_photons_lap_science_state.candidate_count != 0ULL;

  // Snapshot the two courtroom populations.  Accepted projected-lap time is
  // deliberately the same canonical Welford used by fragment.stats; no second
  // accepted scientific population exists.
  g_photons_lap_science_state.accepted.raw_cycles =
      photons_welford_snapshot(g_accepted_raw_cycles_welford);
  g_photons_lap_science_state.accepted.projected_lap_ns =
      photons_welford_snapshot(g_lap_time_welford);
  g_photons_lap_science_state.excluded.raw_cycles =
      photons_welford_snapshot(g_excluded_raw_cycles_welford);
  g_photons_lap_science_state.excluded.projected_lap_ns =
      photons_welford_snapshot(g_excluded_lap_time_welford);

  // The mutable runtime never owns excluded.count.  Prove the reason ledger
  // against the independent excluded raw-Welford population before it can leave
  // the science court.
  photons_lap_science_validate_exclusion_ledger(
      g_photons_lap_science_state);

  return result;
}


static Double photons_adc_voltage(uint16_t raw) {
  return (raw / ADC_FS_COUNTS) * ADC_FS_VOLTS;
}

// The retired EV5491 coarse-source and active-low MOSFET gate are gone. Pin 35
// is now a single active-high DRV200 MOD command through the non-inverting
// TC4427 MDM: LOW = zero added modulation, HIGH = positive modulation.
//
// Commissioning WAVE owns pin 35 until WAVEOFF or another direct MOD command
// explicitly cancels the recurring timer. TimePop schedules pulse starts at the
// requested interval; each callback holds HIGH with a DWT loop and returns LOW.
static timepop_handle_t g_photons_wave_timer = TIMEPOP_INVALID_HANDLE;
static uint64_t g_photons_wave_interval_ns = 0ULL;
static uint64_t g_photons_wave_width_ns = 0ULL;

static void photons_wave_emit_pulse(uint64_t requested_ns);

static void photons_wave_tick(
    timepop_ctx_t* ctx,
    timepop_diag_t* /*diag*/,
    void* /*user_data*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::WAVE);
  if (!ctx || g_photons_wave_timer == TIMEPOP_INVALID_HANDLE ||
      ctx->handle != g_photons_wave_timer) {
    __builtin_trap();
  }

  photons_wave_emit_pulse(g_photons_wave_width_ns);
}

static void photons_wave_cancel(void) {
  if (g_photons_wave_timer == TIMEPOP_INVALID_HANDLE) return;
  const timepop_handle_t handle = g_photons_wave_timer;
  if (!timepop_cancel(handle)) __builtin_trap();
  g_photons_wave_timer = TIMEPOP_INVALID_HANDLE;
  g_photons_wave_interval_ns = 0ULL;
  g_photons_wave_width_ns = 0ULL;
}

static void photons_laser_mod_idle(void) {
  photons_wave_cancel();
  interrupt_photodiode_boundary_begin();
  digitalWriteFast(LASER_MOD_PIN, LOW);
  interrupt_photodiode_boundary_end(); // no arm: stopped output has no receive permit
}

// Always-on raw-cycle histogram. Its lifetime is the firmware boot, independent
// of campaigns and STATS_RESET. Foreground edge service is its only writer; the
// origin commit and seed replay share that custody. Cadence acquires seeds, returns
// the inferred origin, and reads separately published report snapshots.
static constexpr uint32_t PHOTONS_HISTOGRAM_BINS = 64U;
static constexpr uint32_t PHOTONS_HISTOGRAM_SEEDS = 65U;
struct photons_histogram_population_t {
  uint64_t bins[PHOTONS_HISTOGRAM_BINS]{};
  uint64_t underflow = 0ULL;
  uint64_t overflow = 0ULL;
  uint64_t acquisition_unbinned = 0ULL;
};
struct photons_histogram_t {
  uint32_t seed_count = 0U;
  uint32_t seeds[PHOTONS_HISTOGRAM_SEEDS]{};
  uint32_t origin_cycles = 0U; // zero denotes acquisition; lawful origin is positive
  uint64_t warmup_returns = 0ULL;
  uint64_t launch_timing_rejected_returns = 0ULL;
  photons_histogram_population_t unattributed{};
  photons_histogram_population_t delayed{};
};
static photons_histogram_t g_photons_histogram{};

// One-shot SPSC exchange. Once published, seeds are immutable for this boot.
static uint32_t g_photons_histogram_seeds_published = 0U; // foreground edge-service writer
static uint32_t g_photons_histogram_origin_request = 0U; // foreground writer

struct photons_histogram_snapshot_t {
  uint32_t seed_count = 0U;
  uint32_t origin_cycles = 0U;
  uint32_t sequence = 0U;
  uint32_t dwt = 0U;
  uint64_t warmup_returns = 0ULL;
  uint64_t launch_timing_rejected_returns = 0ULL;
  photons_histogram_population_t unattributed{};
  photons_histogram_population_t delayed{};
};
struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) photons_histogram_slot_t {
  photons_histogram_snapshot_t value{};
};
static photons_histogram_slot_t g_photons_histogram_slots[2] DMAMEM;
static_assert(sizeof(g_photons_histogram_slots) == 2240U,
              "Review the histogram snapshot RAM2 budget after layout changes");
static uint32_t g_photons_histogram_snapshot_published = 0U; // producer writer
static uint32_t g_photons_histogram_snapshot_consumed = 0U;  // consumer writer
static uint32_t g_photons_histogram_snapshot_requested = 1U; // consumer writer

// COMMAND and FRAGMENT custody are mutually exclusive. Reuse these byte stores
// for reports and fragment assembly; every borrower is a scoped Payload, with
// no persistent control object left referring to overwritten bytes. The guarded
// canonical fragment root remains separate through publication and verification.
//
// This scratch is foreground-only, not a DMA or transport-owned buffer. The
// transport copies serialized Payload bytes into its separate wire allocation.
// Place these 29 KiB in DTCM (RAM1) to leave RAM2 available for persistent
// histories and transport wire allocations.
// Recheck RAM1 stack margin and RAM2 heap after every firmware build.
struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) photons_serialization_store_t {
  // COMMAND reports and the canonical instrument serializer take turns borrowing root.
  // NOR14 and the pilot share scratch space. The guarded 27 KiB
  // publication root still has room for the campaign and fragment headers.
  alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) uint8_t root[23552];
  alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) uint8_t population[2048];
  alignas(PHOTONS_RAM2_CACHE_LINE_BYTES) uint8_t bins[4096];
};
static photons_serialization_store_t g_photons_serialization_store;
static_assert(sizeof(photons_serialization_store_t) == 29696U,
              "Review the shared serialization RAM1 budget after layout changes");

static void photons_histogram_initialize_handoffs(void) {
  // RAM2 is NOLOAD. Construct lawful empty snapshot values explicitly before
  // registering the detector callback; only foreground edge service writes slots afterward.
  g_photons_histogram_slots[0].value = photons_histogram_snapshot_t{};
  g_photons_histogram_slots[1].value = photons_histogram_snapshot_t{};
}

static void photons_histogram_publish_snapshot(void) {
  const uint32_t published =
      __atomic_load_n(&g_photons_histogram_snapshot_published, __ATOMIC_RELAXED);
  const uint32_t requested =
      __atomic_load_n(&g_photons_histogram_snapshot_requested, __ATOMIC_ACQUIRE);
  if (requested == published) return;
  if ((uint32_t)(requested - published) != 1U) __builtin_trap();
  if (__atomic_load_n(&g_photons_histogram_snapshot_consumed, __ATOMIC_ACQUIRE) !=
      published) return; // previous publication is still held by foreground

  const uint32_t next = published + 1U;
  auto& out = g_photons_histogram_slots[next & 1U].value;
  out.seed_count = g_photons_histogram.seed_count;
  out.origin_cycles = g_photons_histogram.origin_cycles;
  out.sequence = next;
  out.dwt = ARM_DWT_CYCCNT;
  out.warmup_returns = g_photons_histogram.warmup_returns;
  out.launch_timing_rejected_returns = g_photons_histogram.launch_timing_rejected_returns;
  out.unattributed = g_photons_histogram.unattributed;
  out.delayed = g_photons_histogram.delayed;
  __atomic_store_n(&g_photons_histogram_snapshot_published, next, __ATOMIC_RELEASE);
}

static const photons_histogram_snapshot_t& photons_histogram_snapshot_acquire(void) {
  const uint32_t owner =
      __atomic_load_n(&g_photons_foreground_owner, __ATOMIC_ACQUIRE);
  if (owner != (uint32_t)photons_foreground_owner_t::FRAGMENT &&
      owner != (uint32_t)photons_foreground_owner_t::COMMAND) {
    __builtin_trap();
  }
  const uint32_t published =
      __atomic_load_n(&g_photons_histogram_snapshot_published, __ATOMIC_ACQUIRE);
  const uint32_t consumed =
      __atomic_load_n(&g_photons_histogram_snapshot_consumed, __ATOMIC_RELAXED);
  if ((uint32_t)(published - consumed) > 1U) __builtin_trap();
  // Release the PREVIOUS slot. Producer may fill the other slot, but cannot
  // reuse this one until a later serialized foreground transaction advances
  // consumed again. Never call acquire twice while retaining an earlier view.
  __atomic_store_n(&g_photons_histogram_snapshot_consumed, published, __ATOMIC_RELEASE);
  __atomic_store_n(&g_photons_histogram_snapshot_requested, published + 1U,
                   __ATOMIC_RELEASE);
  return g_photons_histogram_slots[published & 1U].value;
}

static void photons_histogram_increment(uint64_t& count) {
  if (++count == 0ULL) __builtin_trap();
}

static void photons_histogram_bin(photons_histogram_population_t& population,
                                  uint32_t raw_cycles) {
  const uint32_t origin = g_photons_histogram.origin_cycles;
  if (raw_cycles < origin) photons_histogram_increment(population.underflow);
  else if (raw_cycles - origin >= PHOTONS_HISTOGRAM_BINS)
    photons_histogram_increment(population.overflow);
  else photons_histogram_increment(population.bins[raw_cycles - origin]);
}

static void photons_histogram_observe(uint32_t raw_cycles, bool delayed,
                                      bool warmup) {
  if (warmup) {
    photons_histogram_increment(g_photons_histogram.warmup_returns);
    return;
  }
  auto& population = delayed ? g_photons_histogram.delayed
                             : g_photons_histogram.unattributed;
  if (g_photons_histogram.origin_cycles != 0U) {
    photons_histogram_bin(population, raw_cycles);
  } else if (!delayed &&
             g_photons_histogram.seed_count < PHOTONS_HISTOGRAM_SEEDS) {
    g_photons_histogram.seeds[g_photons_histogram.seed_count++] = raw_cycles;
    if (g_photons_histogram.seed_count == PHOTONS_HISTOGRAM_SEEDS)
      __atomic_store_n(&g_photons_histogram_seeds_published, 1U, __ATOMIC_RELEASE);
  } else {
    photons_histogram_increment(population.acquisition_unbinned);
  }
}

// One-time median inference happens in foreground, never in the edge callback.
// Acquire the completed immutable seed buffer; return only the inferred origin.
// Any returns while inference runs remain counted as acquisition_unbinned.
static void photons_histogram_acquire(void) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FOREGROUND_SERVICE);
  if (__atomic_load_n(&g_photons_histogram_origin_request, __ATOMIC_RELAXED) != 0U)
    return;
  if (__atomic_load_n(&g_photons_histogram_seeds_published, __ATOMIC_ACQUIRE) == 0U)
    return;
  uint32_t ordered[PHOTONS_HISTOGRAM_SEEDS];
  for (uint32_t i = 0U; i < PHOTONS_HISTOGRAM_SEEDS; ++i)
    ordered[i] = g_photons_histogram.seeds[i];
  for (uint32_t i = 1U; i < PHOTONS_HISTOGRAM_SEEDS; ++i) {
    const uint32_t value = ordered[i];
    uint32_t j = i;
    while (j != 0U && ordered[j - 1U] > value) {
      ordered[j] = ordered[j - 1U]; --j;
    }
    ordered[j] = value;
  }
  const uint32_t midpoint = ordered[PHOTONS_HISTOGRAM_SEEDS / 2U];
  if (midpoint == 0U || midpoint > UINT32_MAX - 31U) __builtin_trap();
  // Zero is the acquisition sentinel; short-path seeds need a positive origin.
  const uint32_t origin = midpoint > 32U ? midpoint - 32U : 1U;
  __atomic_store_n(&g_photons_histogram_origin_request, origin,
                   __ATOMIC_RELEASE);
}

// Called only by foreground edge service before observing its next completed race.
static void photons_histogram_commit_origin(void) {
  if (g_photons_histogram.origin_cycles != 0U) return;
  const uint32_t origin =
      __atomic_load_n(&g_photons_histogram_origin_request, __ATOMIC_ACQUIRE);
  if (origin == 0U) return;
  if (g_photons_histogram.seed_count != PHOTONS_HISTOGRAM_SEEDS ||
      origin > UINT32_MAX - (PHOTONS_HISTOGRAM_BINS - 1U)) __builtin_trap();
  g_photons_histogram.origin_cycles = origin;
  for (uint32_t i = 0U; i < PHOTONS_HISTOGRAM_SEEDS; ++i)
    photons_histogram_bin(g_photons_histogram.unattributed,
                          g_photons_histogram.seeds[i]);
}

static FLASHMEM void photons_histogram_payload_population(
    Payload& parent, const char* name,
    const photons_histogram_population_t& population) {
  photons_foreground_owner_assert(photons_foreground_owner_t::COMMAND);
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED, store.population, sizeof(store.population));
  p.add("underflow", population.underflow);
  p.add("overflow", population.overflow);
  p.add("acquisition_unbinned", population.acquisition_unbinned);
  Payload bins(Payload::StorageMode::FIXED, store.bins, sizeof(store.bins));
  for (uint32_t i = 0U; i < PHOTONS_HISTOGRAM_BINS; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "b%02u", (unsigned)i);
    bins.add(key, population.bins[i]);
  }
  p.add_object("bins", bins);
  parent.add_object(name, p);
}

static FLASHMEM Payload cmd_report_histogram(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  const auto& h = photons_histogram_snapshot_acquire();
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED, store.root, sizeof(store.root));
  p.add("schema", "PHOTONS_HISTOGRAM_V1");
  p.add("scope", "FIRMWARE_BOOT");
  p.add("snapshot_policy", "LATEST_COMPLETED_SPSC_PUBLICATION");
  p.add("snapshot_sequence", h.sequence);
  p.add("snapshot_dwt", h.dwt);
  p.add("state", h.origin_cycles == 0U ? "ACQUIRING" : "ACCUMULATING");
  p.add("bin_width_cycles", 1U);
  p.add("bin_count", PHOTONS_HISTOGRAM_BINS);
  p.add("seed_target", PHOTONS_HISTOGRAM_SEEDS);
  p.add("seed_count", h.seed_count);
  p.add("warmup_returns", h.warmup_returns);
  p.add("launch_timing_rejected_returns", h.launch_timing_rejected_returns);
  p.add("launch_bracket_max_cycles", INTERRUPT_PHOTODIODE_LAUNCH_BRACKET_MAX_CYCLES);
  p.add("launch_timing_policy", "REJECTED_RETURNS_OUTSIDE_BINS_AND_SEEDS");
  if (h.origin_cycles != 0U) {
    p.add("origin_cycles", h.origin_cycles);
    p.add("midpoint_cycles", h.origin_cycles + 32U);
  }
  photons_histogram_payload_population(p, "unattributed", h.unattributed);
  photons_histogram_payload_population(p, "delayed", h.delayed);
  // Copy to an owning response before COMMAND custody releases the workspace.
  // Explicit copy construction prevents NRVO from returning a borrowed store.
  return Payload(p);
}

static photons_race_runtime_t photons_race_runtime_snapshot(void) {
  const uint32_t owner =
      __atomic_load_n(&g_photons_foreground_owner, __ATOMIC_ACQUIRE);
  if (owner != (uint32_t)photons_foreground_owner_t::FRAGMENT &&
      owner != (uint32_t)photons_foreground_owner_t::COMMAND) {
    __builtin_trap();
  }
  // Latest consumed completion plus foreground's subsequent launch, if any.
  // Do not acquire a newer completion here: FRAGMENT already drained its batch
  // and must report counters/reference metadata from that same boundary.
  return g_photons_race_foreground;
}

static uint32_t photons_race_pending_return(
    const photons_race_runtime_t& race) {
  const uint32_t pending = race.primed ? 1U : 0U;
  if (race.attempt_count != race.completed_count + race.missed_count + pending ||
      race.cadence_tick_count != race.attempt_count ||
      (pending != 0U && !race.active)) __builtin_trap();
  return pending;
}

static void photons_race_snapshot_cadence_accounting(
    photons_fragment_snapshot_t& fragment,
    const photons_race_runtime_t& race,
    uint64_t previous_completed, uint64_t previous_attempts,
    uint64_t previous_missed) {
  if (previous_completed > race.completed_count ||
      previous_attempts > race.attempt_count ||
      previous_missed > race.missed_count ||
      previous_completed + previous_missed > previous_attempts ||
      previous_attempts - previous_completed - previous_missed > 1ULL) {
    __builtin_trap();
  }
  fragment.race_pending_return_count = photons_race_pending_return(race);
  fragment.race_pending_return_count_previous =
      (uint32_t)(previous_attempts - previous_completed - previous_missed);
}

static void photons_race_batch_note(bool accepted, uint32_t raw_cycles) {
  if (accepted) photons_envelope_observe(raw_cycles, g_photons_race.reference_cycles);
  photons_race_batch_t& b = g_photons_race_batch;
  uint64_t& count = accepted ? b.accepted_count : b.rejected_count;
  uint64_t& sum = accepted ? b.accepted_sum_cycles : b.rejected_sum_cycles;
  uint64_t& sumsq = accepted ? b.accepted_sumsq_cycles : b.rejected_sumsq_cycles;
  uint32_t& minv = accepted ? b.accepted_min_cycles : b.rejected_min_cycles;
  uint32_t& maxv = accepted ? b.accepted_max_cycles : b.rejected_max_cycles;
  if (count == 0ULL || raw_cycles < minv) minv = raw_cycles;
  photons_batch_add_checked(count, 1ULL);
  photons_batch_add_checked(sum, raw_cycles);
  photons_batch_add_checked(sumsq, (uint64_t)raw_cycles * (uint64_t)raw_cycles);
  if (raw_cycles > maxv) maxv = raw_cycles;
}

static void photons_race_note_delay(interrupt_delay_cause_t cause) {
  g_photons_race.rejected_isr_delay_count++;
  g_photons_race_batch.rejected_isr_delay++;
  switch (cause) {
    case interrupt_delay_cause_t::VCLOCK_TIMEPOP:
      ++g_race_live.irq_qtimer; ++g_photons_race.rejected_qtimer1_count; break;
    case interrupt_delay_cause_t::OCXO1:
      ++g_race_live.irq_ocxo1; ++g_photons_race.rejected_ocxo1_count; break;
    case interrupt_delay_cause_t::OCXO2:
      ++g_race_live.irq_ocxo2; ++g_photons_race.rejected_ocxo2_count; break;
    case interrupt_delay_cause_t::PPS:
      ++g_race_live.irq_pps; ++g_photons_race.rejected_pps_count; break;
    case interrupt_delay_cause_t::CONTINUATION:
      ++g_race_live.irq_cont; ++g_photons_race.rejected_continuation_count; break;
    default: g_photons_race.rejected_unknown_count++; break;
  }
}

static bool photons_reference_candidate(uint32_t cycles) {
  // Constant-fold the commissioned time bounds. No division per arrival.
  constexpr uint64_t cps = DWT_EXPECTED_PER_PPS;
  const uint64_t t = (uint64_t)cycles * PHOTONS_NS_PER_SECOND;
  return (t >= cps * PHOTONS_SHORT_SPOOL_MIN_NS &&
          t <= cps * PHOTONS_SHORT_SPOOL_MAX_NS) ||
         (t >= cps * PHOTONS_LONG_SPOOL_MIN_NS &&
          t <= cps * PHOTONS_LONG_SPOOL_MAX_NS);
}

static bool photons_race_try_lock_reference(void) {
  const uint32_t count = g_photons_race.seed_count;
  if (count < PHOTONS_RACE_SEED_QUORUM) return false;
  uint32_t ordered[PHOTONS_RACE_SEED_HISTORY]{};
  for (uint32_t i = 0U; i < count; ++i) ordered[i] = g_photons_race.seed_cycles[i];
  for (uint32_t i = 1U; i < count; ++i) {
    const uint32_t value = ordered[i];
    uint32_t j = i;
    while (j > 0U && ordered[j - 1U] > value) {
      ordered[j] = ordered[j - 1U]; --j;
    }
    ordered[j] = value;
  }
  for (uint32_t i = 0U; i + PHOTONS_RACE_SEED_QUORUM <= count; ++i) {
    const uint32_t low = ordered[i];
    const uint32_t high = ordered[i + PHOTONS_RACE_SEED_QUORUM - 1U];
    if (high - low > PHOTONS_SEED_SPAN) continue;
    g_photons_race.reference_cycles = ordered[i + 1U];
    g_photons_race.reference_gate_cycles =
        photons_lap_science_gate_cycles(g_photons_race.reference_cycles);
    g_photons_race.reference_valid = true;
    return true;
  }
  return false;
}

static void photons_race_seed_observe(uint32_t raw_cycles) {
  if (!photons_reference_candidate(raw_cycles)) return;
  if (g_photons_race.seed_count < PHOTONS_RACE_SEED_HISTORY) {
    g_photons_race.seed_cycles[g_photons_race.seed_count++] = raw_cycles;
  } else {
    for (uint32_t i = 1U; i < PHOTONS_RACE_SEED_HISTORY; ++i) {
      g_photons_race.seed_cycles[i - 1U] = g_photons_race.seed_cycles[i];
    }
    g_photons_race.seed_cycles[PHOTONS_RACE_SEED_HISTORY - 1U] = raw_cycles;
  }
  (void)photons_race_try_lock_reference();
}

// Called only for clean coarse-gate rejects. An accepted return, miss,
// delayed IRQ, stretched launch or off-path capture breaks the attempt run.
// Never replay these exclusions into RAW, CORE or NOR14. Switch only in
// a fragment with no accepted flights, so two references cannot mix.
static bool photons_race_challenge(uint32_t cycles, uint64_t accepted) {
  auto& r = g_photons_race;
  // Preserve the all-admitted baseline reference policy: never switch while
  // any flights have been accepted in this fragment.
  if (accepted != 0ULL ||
      !photons_reference_candidate(cycles)) return false;
  if (r.challenger_count == 0U ||
      r.attempt_count - r.challenger_attempt != 1ULL ||
      cycles > r.challenger_min + PHOTONS_SEED_SPAN ||
      r.challenger_max > cycles + PHOTONS_SEED_SPAN) {
    r.challenger_min = r.challenger_max = cycles;
    r.challenger_count = 0U;
  }
  r.challenger_attempt = r.attempt_count;
  if (cycles < r.challenger_min) r.challenger_min = cycles;
  if (cycles > r.challenger_max) r.challenger_max = cycles;
  if (++r.challenger_count < PHOTONS_RELOCK_RUN) return false;
  r.reference_cycles = (r.challenger_min + r.challenger_max) / 2U;
  r.reference_gate_cycles = photons_lap_science_gate_cycles(r.reference_cycles);
  r.challenger_count = 0U;
  return true;
}

// Physical first-edge capture opens before MOD HIGH. The ISR queues the DWT
// timestamp; only foreground delivery needs the shot and window metadata.
// Priority 0 can preempt the pulse. Capture its actual length for each pair.
static uint32_t photons_race_launch_pulse(uint32_t& before_mod_high_dwt,
                                          uint32_t& tx_cycles) {
  if (digitalRead(LASER_MOD_PIN) != LOW) __builtin_trap();
  // Install the edge policy before opening the detector. Even an early
  // return during MOD HIGH must see this shot's policy.
  const bool qfi_width = g_photons_applied_pulse_ns == PHOTONS_RACE_PULSE_NS;
  interrupt_photodiode_boundary_capture_begin(qfi_width && g_nor14_enabled);
  const uint32_t before_high = ARM_DWT_CYCCNT;
  digitalWriteFast(LASER_MOD_PIN, HIGH);
  const uint32_t launch_dwt = ARM_DWT_CYCCNT;
  // CH1 needs 2 us of lead. Arm the DMA request during a 4 us pulse,
  // still relative to the MOD HIGH timestamp. Do not wait for the ADC.
  // Short commissioning shots retain their post-LOW arm point.
  __asm__ volatile ("" ::: "memory");
  if (qfi_width) photons_pd_out_arm_high(launch_dwt, g_high_delay_ns);
  while ((uint32_t)(ARM_DWT_CYCCNT - launch_dwt) < g_photons_race_pulse_cycles) {}
  digitalWriteFast(LASER_MOD_PIN, LOW);
  tx_cycles = ARM_DWT_CYCCNT - launch_dwt;
  before_mod_high_dwt = before_high;
  return launch_dwt;
}

static void photons_race_observe_edge(
    const interrupt_photodiode_edge_t& edge, uint32_t basepri) {
  const uint32_t launch =
      __atomic_load_n(&g_photons_race_launch_published, __ATOMIC_ACQUIRE);
  const uint32_t published =
      __atomic_load_n(&g_photons_race_batch_published, __ATOMIC_RELAXED);
  if (launch == published) {
    // No committed pulse awaits a return. Only edge service owns this counter.
    if (g_photons_race.active) g_photons_race.holdoff_edges++;
    return;
  }
  if ((uint32_t)(launch - published) != 1U ||
      __atomic_load_n(&g_photons_race_batch_consumed, __ATOMIC_ACQUIRE) !=
          published) __builtin_trap();
  const photons_race_launch_t& shot = g_photons_race_launch;
  // Unsigned subtraction also rejects an edge captured before this launch.
  const uint32_t elapsed = edge.dwt_at_edge - shot.dwt;
  if (elapsed == 0U || elapsed >= shot.window_cycles) {
    g_photons_race.holdoff_edges++;
    return;
  }
  g_photons_race.initialized = true;
  g_photons_race.active = true;
  g_photons_race.launch_dwt = shot.dwt;
  g_photons_race.sequence = shot.sequence;
  g_photons_race.holdoff_cycles = shot.holdoff_cycles;
  g_photons_race.attempt_count = shot.attempt_count;
  g_photons_race.holdoff_launches = shot.holdoff_launches;
  g_photons_race.holdoff_last_cycles = shot.holdoff_last_cycles;
  g_photons_race.holdoff_min_cycles = shot.holdoff_min_cycles;
  g_photons_race.holdoff_max_cycles = shot.holdoff_max_cycles;
  // Producer alone clears its slot, after foreground has released it. Warmup
  // and reference-acquisition returns also publish a (possibly empty) batch.
  g_photons_race_batch = photons_race_batch_t{};
  g_photons_race.primed = false;
  const uint32_t raw_cycles = edge.dwt_at_edge - g_photons_race.launch_dwt;
  g_photons_race.completed_count++;
  pathology_observe(edge, basepri);
  const auto rv = pf::verdict(edge.saved[0],edge.fresh_spin);
  const auto fv = pf::verdict(edge.saved[1],false);
  if (pilot.live.enabled) {
    pilot.observe(0,edge.saved[0],rv);
    pilot.observe(1,edge.saved[1],fv);
    // Count the saved witness even if another test rejects the race, or
    // the ordinary rise classifier returned early on a fresh spin shadow.
    if (rv == pf::DELAYED)
      pilot.live.delay.rise(pilot.live.edge[0].events[pf::DELAYED],
          edge.saved[0].pc, edge.rise_peer_gap, edge.rise_pending_at_peer_entry,
          edge.interrupt_delay.valid && edge.interrupt_delay.delayed);
    if (fv == pf::DELAYED) pilot.live.delay.fall_pc = edge.saved[1].pc;
  }
  if (shot.launch_bracket_cycles > g_race_live.bracket_max)
    g_race_live.bracket_max = shot.launch_bracket_cycles;
  // A long write bracket does not locate the interruption on either side of
  // MOD HIGH. Never correct the flight by adding/subtracting that span. Keep
  // this captured attempt complete, but reject it before warmup, either seed
  // learner, science, or the envelope can consume its uncertain start.
  const bool launch_stretched = shot.launch_bracket_cycles >
      INTERRUPT_PHOTODIODE_LAUNCH_BRACKET_MAX_CYCLES;
  if (!launch_stretched) {
    photons_histogram_commit_origin();
    photons_histogram_observe(raw_cycles,
        edge.interrupt_delay.valid && edge.interrupt_delay.delayed,
        !g_photons_race.first_return_seen);
  }

  if (launch_stretched) {
    g_photons_race.rejected_launch_timing_count++;
    photons_histogram_increment(g_photons_histogram.launch_timing_rejected_returns);
  } else if (!g_photons_race.first_return_seen) {
    g_photons_race.first_return_seen = true;
  } else if (edge.interrupt_delay.valid && edge.interrupt_delay.delayed) {
    photons_race_batch_note(false, raw_cycles);
    photons_race_note_delay(edge.interrupt_delay.delayed_by);
  } else if (!g_photons_race.reference_valid) {
    photons_race_seed_observe(raw_cycles);
    if (g_photons_race.reference_valid) {
      for (uint32_t i = 0U; i < g_photons_race.seed_count; ++i) {
        const uint32_t seed = g_photons_race.seed_cycles[i];
        if (photons_lap_science_abs_delta(seed, g_photons_race.reference_cycles) <=
            (uint64_t)g_photons_race.reference_gate_cycles) {
          photons_race_batch_note(true, seed);
        }
      }
    }
  } else {
    const bool accepted =
        photons_lap_science_abs_delta(raw_cycles, g_photons_race.reference_cycles) <=
        (uint64_t)g_photons_race.reference_gate_cycles;
    photons_race_batch_note(accepted, raw_cycles);
    // Post-reference only. Seed replay has no companion edge. Never change
    // the leading population based on trailing-edge or ADC availability.
    if (accepted) {
      const uint32_t bin = raw_cycles - g_photons_envelope.live.origin_cycles;
      auto& pairs = bin < PHOTONS_ENVELOPE_BINS ? g_draconian.pairs[bin] : g_nor14;
      const uint32_t before = pairs.n;
      pairs.observe(raw_cycles, shot.tx_cycles, edge.tail);
      if (pairs.n != before) {
        race_pair(shot, raw_cycles, edge, basepri);
        if (pilot.live.enabled) {
          pilot.pair(0,edge.saved[0],rv,raw_cycles,bin);
          pilot.pair(1,edge.saved[1],fv,raw_cycles-shot.tx_cycles+edge.tail.rx_cycles,bin);
        }
        if (edge.during_launch) {
          ++g_pathology.launch_pairs;
          if (bin < PHOTONS_ENVELOPE_BINS) ++g_draconian.launch_pairs[bin];
        }
      }
    } else {
      g_photons_race.rejected_excursion_count++;
      g_photons_race_batch.rejected_excursion++;
      if (photons_race_challenge(raw_cycles, g_photons_envelope.live.count)) {
        g_photons_envelope.next_center_cycles = g_photons_race.reference_cycles;
      }
    }
  }

  photons_histogram_publish_snapshot();
  g_photons_race.holdoff_started_dwt = ARM_DWT_CYCCNT;
  g_photons_race_completed = g_photons_race;
  // Publish last: the batch, reference, counters and holdoff origin are complete.
  // This also acknowledges the launch record; foreground still must consume the
  // result before it can publish the next launch, including generation wrap.
  __atomic_store_n(&g_photons_race_batch_published, launch, __ATOMIC_RELEASE);
}

// The caller has paused detector capture and drained every queued raw record
// against this shot. Consume its completion before recording a miss. All race
// processing runs in foreground; CLOCKS and Priority 32 stay enabled.
static void photons_race_close_window(void) {
  // Drain an orphaned DMA write even if no optical edge arrived.
  photons_pd_out_finish_high(false);
  photons_race_batch_consume();
  auto& race = g_photons_race_foreground;
  const uint32_t published =
      __atomic_load_n(&g_photons_race_batch_published, __ATOMIC_ACQUIRE);
  const uint32_t launch =
      __atomic_load_n(&g_photons_race_launch_published, __ATOMIC_RELAXED);
  if (launch != published) {
    if ((uint32_t)(launch - published) != 1U || !race.primed) __builtin_trap();
    race.missed_count++;
    race_miss(g_photons_race_launch);
    // EARLY/LATE/no-edge shots still have launch testimony. This is a subset
    // of MISSED, not a fabricated completed flight or a science exclusion.
    if (g_photons_race_launch.launch_bracket_cycles >
        INTERRUPT_PHOTODIODE_LAUNCH_BRACKET_MAX_CYCLES)
      race.missed_launch_timing_count++;
    race.primed = false;
    __atomic_store_n(&g_photons_race_launch_published, published, __ATOMIC_RELEASE);
  }
  (void)photons_race_pending_return(race);
}

static void photons_cadence_apply_requested_rate(void) {
  const uint32_t laps = g_photons_requested_laps_per_second;
  if (laps < PHOTONS_MIN_LAPS_PER_SECOND ||
      laps > PHOTONS_MAX_LAPS_PER_SECOND) __builtin_trap();
  const uint64_t interval_ns = photons_interval_from_laps(laps);
  const uint32_t cps = F_CPU_ACTUAL;
  if (cps == 0U) __builtin_trap();
  const uint64_t cycles =
      ((uint64_t)cps * interval_ns + PHOTONS_NS_PER_SECOND - 1ULL) /
      PHOTONS_NS_PER_SECOND;
  if (cycles == 0ULL || cycles >= 0x80000000ULL) __builtin_trap();
  g_photons_cadence_ns = interval_ns;
  g_photons_cadence_cycles = (uint32_t)cycles;
  // Recovery can install the saved rate while commissioning pulses are
  // running. Honor it on the next check, preserving the existing anchor.
  g_photons_cadence_wait.cycles = g_photons_cadence_cycles;
  const uint64_t pulse_ns = g_photons_requested_pulse_ns;
  if (pulse_ns < PHOTONS_RACE_PULSE_MIN_NS ||
      pulse_ns > PHOTONS_RACE_PULSE_NS) __builtin_trap();
  const uint64_t pulse_cycles =
      ((uint64_t)cps * pulse_ns + PHOTONS_NS_PER_SECOND - 1ULL) /
      PHOTONS_NS_PER_SECOND;
  if (pulse_cycles == 0ULL || pulse_cycles >= cycles) __builtin_trap();
  g_photons_race_pulse_cycles = (uint32_t)pulse_cycles;
  if (pulse_ns != g_photons_applied_pulse_ns) {
    photons_batch_add_checked(g_photons_pulse_change_count, 1ULL);
    g_photons_applied_pulse_ns = pulse_ns;
  }
  g_photons_applied_laps_per_second = laps;
}

static bool photons_cadence_ready(void*) {
  // TIMEPOP checks this in SpinIdle and before foreground service. Unsigned
  // subtraction crosses DWT wrap without moving the deadline onto a timer grid.
  return g_photons_cadence_running && g_photons_cadence_wait.due(ARM_DWT_CYCCNT);
}

// Each group reads the DWT and both pad levels 16 times before testing
// for the end of the capture. No GPIO2 ISR on this launch, no global mask.
// Use the actual spacing, including any interruption, when decoding.
static __attribute__((noinline)) void scope_trace(pd_scope::Trace& t,
                                                uint32_t origin, uint32_t phase) {
  while (ARM_DWT_CYCCNT - origin < pd_scope::START + phase) {}
  static_assert(pd_scope::CAPACITY % 16 == 0);
  unsigned n = 0;
  uint32_t now;
  do {
    #pragma GCC unroll 16
    for (unsigned i = 0; i < 16; ++i) {
      now = ARM_DWT_CYCCNT;
      t.sample[n].dwt = now;
      t.sample[n].pads = GPIO7_PSR;
      ++n;
    }
  } while (now - origin < pd_scope::END && n < pd_scope::CAPACITY);
  t.end_dwt = ARM_DWT_CYCCNT;
  t.n = n;
}

// One diagnostic in place of an already admitted cadence opportunity.
// Keep both traces on the foreground stack only for this call.
static __attribute__((noinline)) void scope_probe(uint32_t prior_basepri,
                                                  uint32_t saved) {
  using namespace pd_scope;
  static_assert(LASER_MOD_PIN == 35 && PHOTODIODE_EDGE_PIN == 34 &&
                CORE_PIN35_BITMASK == MOD && CORE_PIN34_BITMASK == TTL,
                "Teensy 4.1 fast bank pin mapping");
  Trace rise, fall;
  Flags flags;
  const uint32_t phase = scope_run.rng;
  if (digitalReadFast(LASER_MOD_PIN) != LOW) __builtin_trap();
  const uint32_t idle = GPIO7_PSR;
  const uint32_t before = ARM_DWT_CYCCNT;
  digitalWriteFast(LASER_MOD_PIN, HIGH);
  const uint32_t launch = ARM_DWT_CYCCNT;
  __asm__ volatile ("dsb\n nop\n nop\n nop\n nop" ::: "memory");
  const uint32_t high = GPIO7_PSR;
  const uint32_t up = launch - before;
  photons_pd_out_arm_high(launch, g_high_delay_ns);
  uint32_t down_start;
  do { down_start = ARM_DWT_CYCCNT; }
  while (down_start - launch < g_photons_race_pulse_cycles);
  digitalWriteFast(LASER_MOD_PIN, LOW);
  const uint32_t off = ARM_DWT_CYCCNT;
  __asm__ volatile ("dsb\n nop\n nop\n nop\n nop" ::: "memory");
  const uint32_t low = GPIO7_PSR;
  const uint32_t down = off - down_start;
  interrupt_photons_launch_guard_exit(prior_basepri);

  GPIO7_ISR = TTL;
  __asm__ volatile ("dsb" ::: "memory");
  flags.armed = ARM_DWT_CYCCNT - launch;
  scope_trace(rise, launch, (phase >> 8) & 31u);
  // Finish the latch windows even if a very fast loop filled the trace
  // buffer early. Clock interrupts remain enabled throughout both waits.
  while (ARM_DWT_CYCCNT - launch < THROUGH) {}
  flags.early = (GPIO7_ISR & TTL) != 0;
  flags.checked = ARM_DWT_CYCCNT - launch;
  GPIO7_ISR = TTL;
  __asm__ volatile ("dsb" ::: "memory");
  flags.rearmed = ARM_DWT_CYCCNT - launch;
  scope_trace(fall, off, (phase >> 16) & 31u);
  while (ARM_DWT_CYCCNT - off < THROUGH) {}
  flags.tail = (GPIO7_ISR & TTL) != 0;
  flags.finished = ARM_DWT_CYCCNT - launch;
  interrupt_photodiode_scope_leave(saved);
  interrupt_photodiode_boundary_end();
  g_photons_cadence_wait = {launch, g_photons_cadence_cycles};
  ++g_photons_cadence_launches_since_start;
  ++g_photons_laser_launch_count;
  photons_pd_out_finish_high(false, true);

  const bool levels = !(idle & MOD) && (high & MOD) && !(low & MOD);
  scope_run.observe(rise, launch, fall, off - launch, up > down ? up : down,
                    levels, flags);
  if (scope_run.probes == scope_run.goal) scope_active = false;
  else scope_run.schedule();
}

static bool scope_allowed() {
  return g_photons_campaign_state == photons_campaign_state_t::STOPPED &&
      g_photons_cadence_running && g_photons_recovery.publication_started &&
      !g_photons_recovery.proof_pending && g_nor14_enabled &&
      F_CPU_ACTUAL == DWT_EXPECTED_PER_PPS &&
      g_photons_applied_pulse_ns == PHOTONS_RACE_PULSE_NS &&
      g_photons_requested_pulse_ns == PHOTONS_RACE_PULSE_NS;
}

static void photons_cadence_service(void*) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::FOREGROUND_SERVICE);
  if (!photons_cadence_ready(nullptr)) return;

  // Service at most one due opportunity. A short retry returns through this
  // same path, including a fresh LOW vote and both quiet-window checks.
  photons_histogram_acquire();
  interrupt_photodiode_boundary_begin();
  photons_race_close_window();
  // Keep the old shot's full window, even when the new cadence is shorter.
  // The next shot and quiet-window check use the newly applied rate together.
  if (g_photons_requested_laps_per_second != g_photons_applied_laps_per_second ||
      g_photons_requested_pulse_ns != g_photons_applied_pulse_ns) {
    photons_cadence_apply_requested_rate();
  }
  auto& race = g_photons_race_foreground;
  // The old shot is closed, the GPIO receive gate withdrawn, and MOD is LOW.
  // Complete all baseline conversions BEFORE the quiet-window decision or any
  // new timestamp/launch. CLOCKS retain their normal preemption rights.
  if (digitalRead(LASER_MOD_PIN) != LOW) __builtin_trap();
  const uint32_t low_vote = photons_pd_out_low_vote();
  if (scope_active && !scope_allowed()) scope_active = false;
  const bool probe = scope_active && !scope_run.wait;
  // Borrow the input before the quiet check so switching banks never
  // consumes any of the permitted decision-to-launch interval.
  const uint32_t saved = probe ? interrupt_photodiode_scope_enter() : 0U;
  // Complete the decision, physical launch, and receive arming as one bounded
  // transaction. Priority-0 clocks remain live; lower-priority work cannot hold
  // an already-returned detector edge pending beyond its admitted horizon.
  const uint32_t receive_cycles =
      photons_receive_upper_cycles(g_photons_cadence_cycles - 1U);
  // Reserve through the latest permitted fall plus the ADC residence;
  // the extra reservation does not widen science acceptance.
  const uint32_t receive_and_adc_cycles =
      receive_cycles + NOR14_RX_MAX + photons_pd_out_isr_budget_cycles();
  const uint32_t acquisition_cycles = receive_and_adc_cycles > g_photons_race_pulse_cycles
      ? receive_and_adc_cycles : g_photons_race_pulse_cycles;
  const uint32_t optical_cycles = photons_optical_window_cycles(
      receive_cycles, race.reference_valid, race.reference_cycles,
      race.reference_gate_cycles, NOR14_RX_MAX);
  const uint32_t prior_basepri = interrupt_photons_launch_guard_enter();
  const auto plan = interrupt_photons_launch_plan(acquisition_cycles, optical_cycles);
  const uint32_t blockers = plan.skip_mask;
  const uint32_t retry = plan.retry_cycles();
  g_photons_quiet_last_blocker_mask = blockers;
  if (blockers || retry) {
    interrupt_photons_launch_guard_exit(prior_basepri);
    if (retry) {
      // Yield to P16, P32 and foreground TimePop. Waiting another full 1 ms
      // here can put every following shot on the very same heartbeat.
      g_photons_cadence_wait = {ARM_DWT_CYCCNT, retry};
      ++g_photons_qtimer_retry_count;
      if (plan.vclock_wait) ++g_photons_vclock_retry_count;
      if (plan.timepop_wait) ++g_photons_timepop_retry_count;
    } else {
      g_photons_cadence_wait = {ARM_DWT_CYCCNT, g_photons_cadence_cycles};
      g_photons_cadence_deferred_count++;
      if ((blockers & INTERRUPT_DELAY_SOURCE_BIT_PPS) != 0U)
        g_photons_quiet_pps_count++;
      if ((blockers & INTERRUPT_DELAY_SOURCE_BIT_QTIMER1) != 0U)
        g_photons_quiet_vclock_count++;
      if ((blockers & INTERRUPT_DELAY_SOURCE_BIT_OCXO1) != 0U)
        g_photons_quiet_ocxo1_count++;
      if ((blockers & INTERRUPT_DELAY_SOURCE_BIT_OCXO2) != 0U)
        g_photons_quiet_ocxo2_count++;
      if (g_photons_recovery.publication_started) race.skipped_not_quiet_count++;
    }
    if (probe) interrupt_photodiode_scope_leave(saved);
    // The previous shot has been settled and its capture permit withdrawn.
    // This opportunity emitted nothing: do not author an attempt or a miss.
    interrupt_photodiode_boundary_end();
    return;
  }
  if (probe) {
    scope_probe(prior_basepri, saved);
    return;
  }
  uint32_t before_mod_high_dwt, tx_cycles;
  const uint32_t launch_dwt = photons_race_launch_pulse(before_mod_high_dwt, tx_cycles);
  photons_arm_receive_window(launch_dwt, g_photons_cadence_cycles - 1U,
      before_mod_high_dwt, interrupt_photodiode_launch_kind_t::CADENCE);
  interrupt_photons_launch_guard_allow_qtimer1(prior_basepri);
  if (g_photons_applied_pulse_ns != PHOTONS_RACE_PULSE_NS)
    photons_pd_out_arm_high(launch_dwt, g_high_delay_ns);
  g_photons_cadence_wait = {launch_dwt, g_photons_cadence_cycles};
  g_photons_cadence_launches_since_start++;
  g_photons_laser_launch_count++;

  // Pre-recovery pulses are observable commissioning output. They cannot enter
  // science before the recovery command establishes the statistical origin.
  if (g_photons_recovery.publication_started) {
    race.active = true;
    race.launch_dwt = launch_dwt;
    race.sequence++;
    if (race.sequence == 0U) race.sequence++;
    race.attempt_count++;
    race.cadence_tick_count++;
    race.primed = true;
    auto& shot = g_photons_race_launch;
    shot = photons_race_launch_t{};
    shot.dwt = launch_dwt;
    shot.tx_cycles = tx_cycles;
    shot.launch_bracket_cycles = launch_dwt - before_mod_high_dwt;
    shot.window_cycles = g_photons_cadence_cycles;
    shot.sequence = race.sequence;
    shot.attempt_count = race.attempt_count;
    const uint32_t published =
        __atomic_load_n(&g_photons_race_batch_published, __ATOMIC_RELAXED);
    __atomic_store_n(&g_photons_race_launch_published, published + 1U,
                     __ATOMIC_RELEASE);
  }
  interrupt_photodiode_boundary_end();
  interrupt_photons_launch_guard_exit(prior_basepri);
  if (scope_active) {
    --scope_run.wait;
    ++scope_run.controls;
  }
  // A real launch can contribute a LOW vote even without an optical return.
  photons_pd_out_record_low(low_vote);
}

static void photons_cadence_stop(void) {
  scope_active = false;
  g_photons_cadence_running = false;
  interrupt_photodiode_boundary_begin();
  photons_race_close_window();
  g_photons_race_foreground.active = false;
  digitalWriteFast(LASER_MOD_PIN, LOW);
  interrupt_photodiode_boundary_end();
}

static void photons_cadence_start(void) {
  if (g_photons_cadence_running) __builtin_trap();
  photons_cadence_apply_requested_rate();
  g_photons_cadence_launches_since_start = 0ULL;
  photons_laser_mod_idle();
  g_photons_race_foreground.active = g_photons_recovery.publication_started;
  // The first opportunity is due one interval after ENABLE. Admitted launches
  // use the actual MOD-high DWT; quiet skips consume a full cadence opportunity.
  g_photons_cadence_wait = {ARM_DWT_CYCCNT, g_photons_cadence_cycles};
  g_photons_cadence_running = true;
}

static void photons_race_prepare(void) {
  const uint32_t published =
      __atomic_load_n(&g_photons_race_batch_published, __ATOMIC_ACQUIRE);
  if (g_photons_race_foreground.active ||
      published != __atomic_load_n(&g_photons_race_batch_consumed,
                                    __ATOMIC_RELAXED) ||
      published != __atomic_load_n(&g_photons_race_launch_published,
                                    __ATOMIC_RELAXED)) __builtin_trap();
  // Boot runs before service registration; recovery holds COMMAND custody with
  // publication stopped. Edge delivery is foreground-only and both handoffs
  // are settled above, so no edge-service callback can interleave this reset.
  // Start both owners and the completion snapshot in the same physical epoch:
  // retaining producer counters/reference would republish pre-recovery state
  // into the foreground's new attempts on the first completed return.
  // Keep the launch sequence and handoff generations continuous.
  const uint32_t preserved_sequence = g_photons_race_foreground.sequence;
  g_photons_race_foreground = photons_race_runtime_t{};
  g_photons_race_foreground.sequence = preserved_sequence;
  g_photons_race_foreground.initialized = true;
  g_photons_race = g_photons_race_foreground;
  g_photons_race_completed = g_photons_race_foreground;
  g_photons_race_batch = photons_race_batch_t{};
  g_photons_foreground_batch = photons_race_batch_t{};
  photons_envelope_reset();
  photons_core_reset();
  g_race_live = {};
  g_pathology = {};
  scope_active = false;
  memset(&scope_run, 0, sizeof(scope_run)); // RAM2 is NOLOAD
  memset(&pilot,0,sizeof(pilot)); // RAM2 is NOLOAD
  pilot.targets = {photodiode_foreground_record_range(),
                   {uintptr_t(&g_photons_race_launch),sizeof(g_photons_race_launch)}};
  pilot.live.enabled = photodiode_forensics_enabled = pf_requested;
  g_race_count = g_race_next = 0; // RAM2 is NOLOAD. Read only overwritten slots.
  g_nor14 = photons_nor14_t{};
}

static void photons_race_start_autonomous(void) {
  interrupt_photodiode_diag_t interrupt_diag{};
  if (!g_photons_race_foreground.initialized ||
      !interrupt_photodiode_snapshot(&interrupt_diag) || !interrupt_diag.active) {
    __builtin_trap();
  }
  // Recovery admits measurement; it never overrides an operator's laser stop.
  g_photons_race_foreground.active =
      g_photons_cadence_running;
}


static void photons_laser_initialize_hardware(void) {
  // Runtime PHOTONS custody is active-high: preload LOW before enabling output
  // drive, then prove the modulation line is idle. Earliest boot custody in
  // process_interrupt.cpp establishes the same LOW/no-modulation invariant.
  photons_wave_cancel();
  digitalWrite(LASER_MOD_PIN, LOW);
  pinMode(LASER_MOD_PIN, OUTPUT);
  if (digitalRead(LASER_MOD_PIN) != LOW) __builtin_trap();

  pinMode(LASER_MONITOR_PIN, INPUT);
  // ADC setup is boot-only: analogReadResolution() would also reconfigure the
  // dedicated PD OUT ADC2 if called by a later PHOTONS.INIT command.
}

static photons_device_snapshot_t photons_device_snapshot(void) {
  photons_device_snapshot_t out{};

  out.laser_mod_level = digitalRead(LASER_MOD_PIN);
  out.laser_monitor_raw = analogRead(LASER_MONITOR_PIN);
  out.laser_monitor_v = photons_adc_voltage(out.laser_monitor_raw);
  out.laser_emitting =
      out.laser_monitor_v > PHOTONS_LASER_EMIT_THRESHOLD_V;

  // Ambient pin level is diagnostic only. Timing evidence comes exclusively
  // from process_interrupt's PHOTODIODE edge capture.
  out.photodiode_edge_level = digitalRead(PHOTODIODE_EDGE_PIN);

  return out;
}

// -----------------------------------------------------------------------------
// Foreground edge-service live state
// -----------------------------------------------------------------------------
//
// Single writer: PHOTODIODE callback. Foreground never resets or edits this
// state after the subscription is live; recovery establishes new ancestry by
// rebasing foreground origins instead of rewriting ISR testimony. Foreground
// readers use generation as a tiny seqlock. No interrupt masking is required, so
// PHOTONS reporting/publication never delays sovereign CLOCKS IRQs.
//
struct photons_live_state_t {
  volatile uint32_t generation = 0;
  photons_toy_capture_t capture{};

  bool     previous_edge_valid = false;
  uint32_t previous_dwt_at_edge = 0;

  bool     previous_interval_valid = false;
  uint32_t previous_interval_cycles = 0;
};

static photons_live_state_t g_photons_live{};

// -----------------------------------------------------------------------------
// Foreground-owned publication state
// -----------------------------------------------------------------------------

static photons_toy_fragment_t g_last_fragment{};
// Large foreground-only canonical values live in RAM2, not on MSP/DTCM stack.
// A generation protects the completed publication value so a future scheduling
// change cannot turn REPORT into a torn reader. process_photons_init() explicitly
// establishes every DMAMEM object because RAM2 is NOLOAD.
static volatile uint32_t g_last_fragment_generation = 0U;
alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)
static photons_fragment_snapshot_t g_last_photons_fragment DMAMEM = {};
alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)
static photons_fragment_snapshot_t g_photons_fragment_build DMAMEM = {};
alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)
static photons_fragment_snapshot_t g_photons_report_snapshot DMAMEM = {};

// PHOTONS_FRAGMENT publication is one foreground transaction.  The producer
// first freezes every live/runtime dependency into a complete value snapshot;
// Payload construction and publish() then consume only that immutable local
// value.  Unlike CLOCKS, PHOTONS has no retry lifetime or asynchronous consumer
// requiring a publication queue between capture and serialization.

static uint32_t g_publish_count = 0;
static uint32_t g_publish_reject_count = 0;
static uint32_t g_last_fragment_cut_ms = 0U;
static uint32_t g_last_published_edge_count = 0;
static uint64_t g_last_fragment_race_cadence_tick_count = 0ULL;
static uint64_t g_last_fragment_race_attempt_count = 0ULL;
static uint64_t g_last_fragment_race_completed_count = 0ULL;
static uint64_t g_last_fragment_race_missed_count = 0ULL;
static uint64_t g_last_fragment_race_rejected_launch_timing_count = 0ULL;
static uint64_t g_last_fragment_race_missed_launch_timing_count = 0ULL;
static uint64_t g_last_fragment_spurious_count = 0ULL;
static uint64_t g_last_fragment_spurious_early_count = 0ULL;
static uint64_t g_last_fragment_spurious_duplicate_count = 0ULL;
static uint64_t g_last_fragment_spurious_late_count = 0ULL;
static uint64_t g_last_fragment_spurious_unarmed_count = 0ULL;
static uint64_t g_last_fragment_race_skipped_not_quiet_count = 0ULL;
static uint64_t g_last_fragment_race_skipped_projection_count = 0ULL;
static uint64_t g_last_fragment_race_invalid_endpoint_count = 0ULL;
static uint64_t g_last_fragment_race_enqueue_failure_count = 0ULL;
static uint64_t g_last_fragment_race_rejected_isr_delay_count = 0ULL;
static uint64_t g_last_fragment_race_rejected_excursion_count = 0ULL;

// process_interrupt injury counters are boot-lifetime forensic testimony.
// Fresh physical ancestry snapshots their origins; rolling custody judges only
// the unsigned deltas from this boundary so pre-publication startup edges remain
// visible without poisoning every later PHOTONS fragment.
struct photons_interrupt_ancestry_t {
  bool valid = false;
  uint32_t callback_missing_origin = 0U;
  uint32_t inactive_edge_origin = 0U;
};

static photons_interrupt_ancestry_t g_interrupt_ancestry{};

static bool g_initialized = false;
static bool g_subscription_ok = false;
static bool g_interrupt_started = false;
static bool g_photons_enabled = false;

static timepop_handle_t g_fragment_timer = TIMEPOP_INVALID_HANDLE;

// -----------------------------------------------------------------------------
// One-shot physical pulse testimony
// -----------------------------------------------------------------------------
//
// Foreground owns launch authorship. process_interrupt owns the pin-34
// first-instruction DWT coordinate. PHOTONS admits only the first comparator
// RISING edge after a PULSE arm. The ISR stores only scalar edge facts; manual
// reports preserve those raw coordinates without late GNSS reprojection.
// Each new PULSE replaces the prior one-shot report state.
//
// Split seconds from fractional cycles so every positive uint64_t ns request
// is representable, even when its total cycle count would exceed uint64_t.
struct photons_pulse_width_t {
  uint64_t whole_seconds = 0ULL;
  uint32_t tail_cycles = 0U;
};

static photons_pulse_width_t photons_pulse_width(
    uint64_t requested_ns, uint32_t dwt_cycles_per_second) {
  photons_pulse_width_t width{};
  width.whole_seconds = requested_ns / PHOTONS_NS_PER_SECOND;
  const uint64_t remainder_ns = requested_ns % PHOTONS_NS_PER_SECOND;
  // Round upward to the next DWT cycle. This product cannot overflow uint64_t:
  // remainder_ns < 1e9 and the cycle rate is uint32_t.
  width.tail_cycles = (uint32_t)(
      (remainder_ns * (uint64_t)dwt_cycles_per_second +
       PHOTONS_NS_PER_SECOND - 1ULL) / PHOTONS_NS_PER_SECOND);
  if (width.tail_cycles == dwt_cycles_per_second) {
    width.whole_seconds++;
    width.tail_cycles = 0U;
  }
  return width;
}

// Long requests count successive unsigned DWT deltas across counter wraps.
// Interrupt time counts toward the wait; an interruption spanning a complete
// 32-bit DWT revolution is inherently unobservable and extends the pulse.
// This intentionally blocks foreground dispatch, without yield or IRQ masking.
static void photons_pulse_wait_long(
    const photons_pulse_width_t& width,
    uint32_t dwt_cycles_per_second,
    uint32_t previous_dwt) {
  uint64_t seconds_left = width.whole_seconds;
  uint64_t fractional_cycles = 0ULL;
  do {
    const uint32_t now = ARM_DWT_CYCCNT;
    fractional_cycles += (uint32_t)(now - previous_dwt);
    previous_dwt = now;
    if (fractional_cycles >= dwt_cycles_per_second) {
      const uint64_t elapsed_seconds =
          fractional_cycles / dwt_cycles_per_second;
      if (elapsed_seconds > seconds_left) return;
      seconds_left -= elapsed_seconds;
      fractional_cycles %= dwt_cycles_per_second;
    }
  } while (seconds_left != 0ULL || fractional_cycles < width.tail_cycles);
}

// WAVE uses manual PULSE's approximate width without modifying its report.
// Each physical launch gets one acquisition permit. The detector-only boundary
// enables capture BEFORE MOD HIGH, including for long pulses.
static void photons_wave_emit_pulse(uint64_t requested_ns) {
  const uint32_t dwt_cycles_per_second = F_CPU_ACTUAL;
  if (requested_ns == 0ULL || dwt_cycles_per_second == 0U) __builtin_trap();
  const photons_pulse_width_t width =
      photons_pulse_width(requested_ns, dwt_cycles_per_second);

  interrupt_photodiode_boundary_begin();
  interrupt_photodiode_boundary_capture_begin();
  const uint32_t before_mod_high_dwt = ARM_DWT_CYCCNT;
  digitalWriteFast(LASER_MOD_PIN, HIGH);
  const uint32_t high_start = ARM_DWT_CYCCNT;
  photons_arm_receive_window(high_start, PHOTONS_RECEIVE_MAX_CYCLES,
      before_mod_high_dwt, interrupt_photodiode_launch_kind_t::WAVE);
  interrupt_photodiode_boundary_end();
  if (width.whole_seconds == 0ULL) {
    while ((uint32_t)(ARM_DWT_CYCCNT - high_start) < width.tail_cycles) {
    }
  } else {
    photons_pulse_wait_long(width, dwt_cycles_per_second, high_start);
  }
  digitalWriteFast(LASER_MOD_PIN, LOW);
  if (digitalRead(LASER_MOD_PIN) != LOW) __builtin_trap();
}

struct photons_pulse_launch_state_t {
  bool     valid = false;
  uint32_t sequence = 0U;
  uint64_t requested_ns = 0ULL;
  photons_pulse_width_t target{};
  uint32_t dwt_cycles_per_second = 0U;
  uint32_t start_dwt = 0U;
  uint32_t end_dwt = 0U;
  // Raw write-bracketing interval, modulo 2^32; not a long-duration clock.
  uint32_t pulse_wall_cycles = 0U;
  uint32_t callback_count_start = 0U;
};

struct photons_pulse_receive_value_t {
  bool     seen = false;
  uint32_t pulse_sequence = 0U;
  uint32_t edge_sequence = 0U;
  uint32_t pps_sequence = 0U;
  uint32_t finish_dwt = 0U;
};

struct photons_pulse_receive_state_t {
  volatile uint32_t generation = 0U;
  photons_pulse_receive_value_t value{};
};

static photons_pulse_launch_state_t g_last_pulse_launch{};
// Foreground is the sole writer of the pulse arm/launch state. The detector
// callback is the sole writer of the receive mailbox. Stale receive testimony
// remains immutable until a later ISR observation replaces it and is admitted
// only by exact pulse_sequence identity.
static photons_pulse_receive_state_t g_last_pulse_receive{};
static volatile uint32_t g_pulse_armed_sequence = 0U;
static uint32_t g_pulse_sequence = 0U;

static void photons_pulse_receive_isr_publish(
    const photons_pulse_receive_value_t& value) {
  g_last_pulse_receive.generation++;
  photons_memory_barrier();
  g_last_pulse_receive.value = value;
  photons_memory_barrier();
  g_last_pulse_receive.generation++;
}

static bool photons_pulse_receive_snapshot(
    photons_pulse_receive_value_t* out) {
  if (!out) return false;

  for (;;) {
    const uint32_t before = g_last_pulse_receive.generation;
    if (before & 1U) continue;

    photons_memory_barrier();
    const photons_pulse_receive_value_t snapshot =
        g_last_pulse_receive.value;
    photons_memory_barrier();

    const uint32_t after = g_last_pulse_receive.generation;
    if (before == after && !(after & 1U)) {
      *out = snapshot;
      return true;
    }
  }
}

static void photons_pulse_observe_edge(
    const interrupt_photodiode_edge_t& edge) {
  const uint32_t pulse_sequence = g_pulse_armed_sequence;
  if (pulse_sequence == 0U) return;

  // Foreground owns the arm scalar. First-edge-wins is an edge-service mailbox
  // rule, so the callback never changes the arm itself.
  if (g_last_pulse_receive.value.seen &&
      g_last_pulse_receive.value.pulse_sequence == pulse_sequence) {
    return;
  }

  photons_pulse_receive_value_t value{};
  value.seen = true;
  value.pulse_sequence = pulse_sequence;
  value.edge_sequence = edge.sequence;
  value.pps_sequence = edge.pps_sequence;
  value.finish_dwt = edge.dwt_at_edge;
  photons_pulse_receive_isr_publish(value);
}


// ============================================================================
// High-rate PHOTODIODE subscriber
// ============================================================================

static void photons_on_photodiode_edge(
    const interrupt_photodiode_edge_t& edge,
    const interrupt_photodiode_diag_t& diag,
    void* /*user_data*/) {
  uint32_t ipsr = 0U;
  __asm__ volatile ("mrs %0, ipsr" : "=r" (ipsr) :: "memory");
  if (ipsr != 0U) __builtin_trap();
  // A packet captured before DISABLE may still be waiting in process_interrupt's
  // foreground queue. The subsystem boundary wins over that stale residue.
  if (!g_photons_enabled) return;
  // Serialized foreground service, including synchronous boundary drains inside
  // an existing PHOTONS transaction. Never acquire a second foreground owner.
  photons_race_observe_edge(edge, diag.last_isr_entry_basepri);
  photons_pulse_observe_edge(edge);

  // Begin seqlock write: odd generation means foreground must retry.
  g_photons_live.generation++;
  photons_memory_barrier();

  photons_toy_capture_t& c = g_photons_live.capture;

  c.edge_count++;
  c.last_edge_sequence = edge.sequence;
  c.last_pps_sequence = edge.pps_sequence;
  c.last_dwt_at_edge = edge.dwt_at_edge;
  c.last_isr_entry_dwt_raw = edge.isr_entry_dwt_raw;
  c.isr_entry_to_edge_correction_cycles =
      edge.isr_entry_to_edge_correction_cycles;

  if (g_photons_live.previous_edge_valid) {
    const uint32_t interval =
        edge.dwt_at_edge - g_photons_live.previous_dwt_at_edge;

    c.interval_valid = true;
    c.last_interval_cycles = interval;

    if (c.min_interval_cycles == 0U || interval < c.min_interval_cycles) {
      c.min_interval_cycles = interval;
    }
    if (interval > c.max_interval_cycles) {
      c.max_interval_cycles = interval;
    }

    // Toy predictor only.  The final PHOTONS engine will decide its own
    // acceptance/exclusion semantics.
    if (g_photons_live.previous_interval_valid) {
      c.prediction_valid = true;
      c.prediction_cycles = g_photons_live.previous_interval_cycles;
      c.residual_cycles =
          (int32_t)(interval - g_photons_live.previous_interval_cycles);
    } else {
      c.prediction_valid = false;
      c.prediction_cycles = 0U;
      c.residual_cycles = 0;
    }

    g_photons_live.previous_interval_cycles = interval;
    g_photons_live.previous_interval_valid = true;
  }

  g_photons_live.previous_dwt_at_edge = edge.dwt_at_edge;
  g_photons_live.previous_edge_valid = true;

  photons_memory_barrier();
  g_photons_live.generation++;  // commit: even generation
}

// ============================================================================
// Coherent toy snapshots
// ============================================================================

static bool photons_toy_capture_snapshot(photons_toy_capture_t* out) {
  if (!out) return false;

  for (;;) {
    const uint32_t before = g_photons_live.generation;
    if (before & 1U) continue;

    photons_memory_barrier();
    const photons_toy_capture_t snapshot = g_photons_live.capture;
    photons_memory_barrier();

    const uint32_t after = g_photons_live.generation;
    if (before == after && !(after & 1U)) {
      *out = snapshot;
      return true;
    }
  }
}

static void photons_last_fragment_store(
    const photons_toy_fragment_t& toy,
    const photons_fragment_snapshot_t& fragment) {
  // Foreground is the sole writer. Generation still makes the completed value a
  // proper publication boundary if command/report scheduling is ever refactored.
  g_last_fragment_generation++;
  photons_memory_barrier();
  g_last_fragment = toy;
  g_last_photons_fragment = fragment;
  photons_memory_barrier();
  g_last_fragment_generation++;
}


static void photons_last_fragment_reset(void) {
  g_last_fragment_generation++;
  photons_memory_barrier();
  g_last_fragment = photons_toy_fragment_t{};
  g_last_photons_fragment = photons_fragment_snapshot_t{};
  photons_memory_barrier();
  g_last_fragment_generation++;
}


static bool photons_fragment_snapshot(photons_fragment_snapshot_t* out) {
  if (!out) return false;
  for (;;) {
    const uint32_t before = g_last_fragment_generation;
    if (before & 1U) continue;
    photons_memory_barrier();
    *out = g_last_photons_fragment;
    photons_memory_barrier();
    const uint32_t after = g_last_fragment_generation;
    if (before == after && !(after & 1U)) return out->snapshot_ok;
  }
}


static const photons_fragment_snapshot_t& photons_report_fragment_snapshot(void) {
  // REPORT commands are foreground-serialized, so one dedicated RAM2 scratch is
  // sufficient. The source copy itself remains generation-validated in case the
  // completed-fragment writer ever moves to a preempting execution context.
  (void)photons_fragment_snapshot(&g_photons_report_snapshot);
  return g_photons_report_snapshot;
}

// ============================================================================
// PHOTONS_FRAGMENT canonical publication
// ============================================================================

// PHOTONS_FRAGMENT is a bounded, single-owner foreground serializer. Every
// schema node that can exceed Payload's inline store is explicitly FIXED; the
// few proven-inline leaves remain ordinary local Payloads. Canonical and nested
// fixed byte stores live in cache-line-aligned RAM2. Every Payload control block --
// pointer/capacity guards, mutation generation, and contract fingerprint -- lives
// in ordinary RAM1 with its sole foreground owner.  A RAM2 backing-store injury
// therefore cannot silently rewrite the ownership metadata that is meant to
// detect it. Fixed-store constructors initialize each byte store before use;
// RAM2 placement does not depend on NOLOAD storage being zero at boot.
//
// Capacity exhaustion is a schema-contract failure, not an invitation to grow:
// Payload records FIXED_CAPACITY and fails hard.
#define PHOTONS_FRAGMENT_FIXED_RAM2(name, capacity)                        \
  static_assert(((capacity) % PHOTONS_RAM2_CACHE_LINE_BYTES) == 0U,       \
                "PHOTONS RAM2 fixed store must fill cache lines");        \
  alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)                                  \
  static uint8_t name##_storage[capacity] DMAMEM;                         \
  static Payload name(                                                    \
      Payload::StorageMode::FIXED,                                        \
      name##_storage,                                                     \
      sizeof(name##_storage))

// Guarded store for the complete canonical fragment.
static constexpr size_t PHOTONS_FRAGMENT_ROOT_CAPACITY = 27648U;
static constexpr size_t PHOTONS_FRAGMENT_ROOT_GUARD_WORDS =
    PHOTONS_RAM2_CACHE_LINE_BYTES / sizeof(uint32_t);
static constexpr size_t PHOTONS_FRAGMENT_ROOT_SECTOR_BYTES = 1024U;
static constexpr size_t PHOTONS_FRAGMENT_ROOT_SECTOR_COUNT =
    PHOTONS_FRAGMENT_ROOT_CAPACITY / PHOTONS_FRAGMENT_ROOT_SECTOR_BYTES;
static constexpr uint32_t PHOTONS_FRAGMENT_ROOT_GUARD_BEFORE = 0x50524742UL; // 'PRGB'
static constexpr uint32_t PHOTONS_FRAGMENT_ROOT_GUARD_AFTER  = 0x50524741UL; // 'PRGA'
static constexpr uint32_t PHOTONS_FRAGMENT_ROOT_WITNESS_MAGIC = 0x50525731UL; // 'PRW1'
static constexpr uint32_t PHOTONS_FRAGMENT_ROOT_WITNESS_SCHEMA_VERSION = 3U;
static constexpr uint32_t PHOTONS_FRAGMENT_ROOT_HASH_OFFSET = 2166136261UL;
static constexpr uint32_t PHOTONS_FRAGMENT_ROOT_HASH_PRIME = 16777619UL;

static_assert((PHOTONS_FRAGMENT_ROOT_CAPACITY %
               PHOTONS_RAM2_CACHE_LINE_BYTES) == 0U,
              "PHOTONS root store must fill complete cache lines");
static_assert((PHOTONS_FRAGMENT_ROOT_CAPACITY %
               PHOTONS_FRAGMENT_ROOT_SECTOR_BYTES) == 0U,
              "PHOTONS root witness sectors must divide the root store");
static_assert(PHOTONS_FRAGMENT_ROOT_SECTOR_COUNT <= 32U,
              "PHOTONS root sector mismatch mask exceeds uint32_t");

struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)
photons_fragment_root_storage_t {
  uint32_t guard_before[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS];
  uint8_t storage[PHOTONS_FRAGMENT_ROOT_CAPACITY];
  uint32_t guard_after[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS];
};

static_assert(offsetof(photons_fragment_root_storage_t, storage) ==
                  PHOTONS_RAM2_CACHE_LINE_BYTES,
              "PHOTONS root body must begin on its own cache line");
static_assert((offsetof(photons_fragment_root_storage_t, guard_after) %
               PHOTONS_RAM2_CACHE_LINE_BYTES) == 0U,
              "PHOTONS trailing root guard must begin on a cache line");
static_assert((sizeof(photons_fragment_root_storage_t) %
               PHOTONS_RAM2_CACHE_LINE_BYTES) == 0U,
              "PHOTONS guarded root region must fill cache lines");

static photons_fragment_root_storage_t g_photons_fragment_root_region DMAMEM;
static Payload g_photons_fragment_root(
    Payload::StorageMode::FIXED,
    g_photons_fragment_root_region.storage,
    sizeof(g_photons_fragment_root_region.storage));
PHOTONS_FRAGMENT_FIXED_RAM2(g_photons_fragment_envelope, 2048U);
PHOTONS_FRAGMENT_FIXED_RAM2(g_photons_fragment_core, 2048U);

// FRAGMENT has a single foreground owner. add_object copies the serialized
// child before returning, then the builder clears it for the next sibling.
// Each live depth has its own fixed Payload and backing store. The largest
// section is race, the largest child is the rolling checkpoint. Welford
// can be nested inside a child (science -> accepted -> raw_cycles).
// Envelope and CORE are also used outside FRAGMENT and stay independent.
PHOTONS_FRAGMENT_FIXED_RAM2(g_photons_fragment_section, 4608U);
PHOTONS_FRAGMENT_FIXED_RAM2(g_photons_fragment_child, 2048U);
PHOTONS_FRAGMENT_FIXED_RAM2(g_photons_fragment_welford, 512U);

#undef PHOTONS_FRAGMENT_FIXED_RAM2


enum class photons_fragment_root_mismatch_stage_t : uint32_t {
  NONE = 0U,
  RENDER = 1U,
  PUBLISH = 2U,
  POST_PUBLISH = 3U,
  QUIESCENT = 4U,
  QUIESCENT_CONTRACT = 5U,
};

struct photons_fragment_root_snapshot_t {
  bool valid = false;
  uint32_t fragment_sequence = 0U;
  uint32_t dwt = 0U;
  uint32_t hash = 0U;
  uint32_t sector_hash[PHOTONS_FRAGMENT_ROOT_SECTOR_COUNT] = {};
  uint32_t first_line[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS] = {};
  uint32_t last_line[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS] = {};
  uint32_t guard_failure_mask = 0U;  // bit 0=before, bit 1=after
  uint32_t guard_index = 0xFFFFFFFFUL;
  uint32_t guard_expected = 0U;
  uint32_t guard_observed = 0U;
};

struct alignas(PHOTONS_RAM2_CACHE_LINE_BYTES)
photons_fragment_root_mismatch_record_t {
  uint32_t magic;
  uint32_t magic_inv;
  uint32_t schema_version;
  uint32_t record_size;
  uint32_t sequence;
  uint32_t sequence_inv;
  uint32_t stage;
  uint32_t fragment_sequence;
  uint32_t expected_fragment_sequence;
  uint32_t dwt;
  uint32_t storage_begin;
  uint32_t storage_end;
  uint32_t expected_hash;
  uint32_t observed_hash;
  uint32_t sector_mismatch_mask;
  uint32_t guard_failure_mask;
  uint32_t guard_index;
  uint32_t guard_expected;
  uint32_t guard_observed;
  uint32_t expected_first_line[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS];
  uint32_t observed_first_line[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS];
  uint32_t expected_last_line[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS];
  uint32_t observed_last_line[PHOTONS_FRAGMENT_ROOT_GUARD_WORDS];
  uint32_t expected_witness_available;
  uint32_t reserved[4];
};

static_assert(sizeof(photons_fragment_root_mismatch_record_t) == 224U,
              "PHOTONS root mismatch record geometry changed");
static_assert((sizeof(photons_fragment_root_mismatch_record_t) %
               PHOTONS_RAM2_CACHE_LINE_BYTES) == 0U,
              "PHOTONS root mismatch record must fill cache lines");

// The expected quiescent image is current-boot RAM1 state.  Only an actual
// mismatch is retained in RAM2.  Thus ordinary publication does not add another
// recurring retained write/cache-maintenance path.
static photons_fragment_root_snapshot_t g_photons_fragment_root_quiescent{};
static photons_fragment_root_mismatch_record_t
    g_photons_fragment_root_mismatch_retained DMAMEM;

static FLASHMEM const char* photons_fragment_root_mismatch_stage_name(uint32_t stage) {
  switch ((photons_fragment_root_mismatch_stage_t)stage) {
    case photons_fragment_root_mismatch_stage_t::RENDER:       return "RENDER";
    case photons_fragment_root_mismatch_stage_t::PUBLISH:      return "PUBLISH";
    case photons_fragment_root_mismatch_stage_t::POST_PUBLISH: return "POST_PUBLISH";
    case photons_fragment_root_mismatch_stage_t::QUIESCENT:    return "QUIESCENT";
    case photons_fragment_root_mismatch_stage_t::QUIESCENT_CONTRACT: return "QUIESCENT_CONTRACT";
    default:                                                   return "NONE";
  }
}

static FLASHMEM bool photons_fragment_root_mismatch_record_valid(
    const photons_fragment_root_mismatch_record_t& record) {
  return record.magic == PHOTONS_FRAGMENT_ROOT_WITNESS_MAGIC &&
      record.magic_inv == ~PHOTONS_FRAGMENT_ROOT_WITNESS_MAGIC &&
      record.schema_version == PHOTONS_FRAGMENT_ROOT_WITNESS_SCHEMA_VERSION &&
      record.record_size == sizeof(record) &&
      record.sequence != 0U &&
      (record.sequence ^ record.sequence_inv) == 0xFFFFFFFFUL;
}

static FLASHMEM void photons_fragment_root_initialize_runtime(void) {
  for (size_t i = 0U; i < PHOTONS_FRAGMENT_ROOT_GUARD_WORDS; ++i) {
    g_photons_fragment_root_region.guard_before[i] =
        PHOTONS_FRAGMENT_ROOT_GUARD_BEFORE;
    g_photons_fragment_root_region.guard_after[i] =
        PHOTONS_FRAGMENT_ROOT_GUARD_AFTER;
  }
  g_photons_fragment_root_quiescent = photons_fragment_root_snapshot_t{};
  photons_memory_barrier();
}

// The root body is declared as byte storage.  Preserve that type identity even
// for diagnostic cache-line testimony: assemble words from bytes rather than
// manufacturing uint32_t objects over the same storage with a pointer cast.
static inline uint32_t photons_load_u32_le_volatile(
    const volatile uint8_t* bytes) {
  if (!bytes) __builtin_trap();
  return (uint32_t)bytes[0] |
      ((uint32_t)bytes[1] << 8) |
      ((uint32_t)bytes[2] << 16) |
      ((uint32_t)bytes[3] << 24);
}

static FLASHMEM void photons_fragment_root_snapshot_capture(
    uint32_t fragment_sequence,
    photons_fragment_root_snapshot_t* out) {
  if (!out) __builtin_trap();
  *out = photons_fragment_root_snapshot_t{};
  out->valid = true;
  out->fragment_sequence = fragment_sequence;
  out->dwt = ARM_DWT_CYCCNT;

  bool guard_recorded = false;
  for (size_t i = 0U; i < PHOTONS_FRAGMENT_ROOT_GUARD_WORDS; ++i) {
    const volatile uint32_t* const guard =
        &g_photons_fragment_root_region.guard_before[i];
    const uint32_t observed = *guard;
    if (observed == PHOTONS_FRAGMENT_ROOT_GUARD_BEFORE) continue;
    out->guard_failure_mask |= 1U << 0;
    if (!guard_recorded) {
      out->guard_index = (uint32_t)i;
      out->guard_expected = PHOTONS_FRAGMENT_ROOT_GUARD_BEFORE;
      out->guard_observed = observed;
      guard_recorded = true;
    }
  }
  for (size_t i = 0U; i < PHOTONS_FRAGMENT_ROOT_GUARD_WORDS; ++i) {
    const volatile uint32_t* const guard =
        &g_photons_fragment_root_region.guard_after[i];
    const uint32_t observed = *guard;
    if (observed == PHOTONS_FRAGMENT_ROOT_GUARD_AFTER) continue;
    out->guard_failure_mask |= 1U << 1;
    if (!guard_recorded) {
      out->guard_index = (uint32_t)i;
      out->guard_expected = PHOTONS_FRAGMENT_ROOT_GUARD_AFTER;
      out->guard_observed = observed;
      guard_recorded = true;
    }
  }

  const volatile uint8_t* const storage =
      g_photons_fragment_root_region.storage;
  uint32_t whole_hash = PHOTONS_FRAGMENT_ROOT_HASH_OFFSET;
  for (size_t sector = 0U;
       sector < PHOTONS_FRAGMENT_ROOT_SECTOR_COUNT;
       ++sector) {
    uint32_t sector_hash = PHOTONS_FRAGMENT_ROOT_HASH_OFFSET;
    const size_t base = sector * PHOTONS_FRAGMENT_ROOT_SECTOR_BYTES;
    for (size_t offset = 0U;
         offset < PHOTONS_FRAGMENT_ROOT_SECTOR_BYTES;
         ++offset) {
      const uint8_t value = storage[base + offset];
      whole_hash = (whole_hash ^ value) * PHOTONS_FRAGMENT_ROOT_HASH_PRIME;
      sector_hash = (sector_hash ^ value) * PHOTONS_FRAGMENT_ROOT_HASH_PRIME;
    }
    out->sector_hash[sector] = sector_hash;
  }
  out->hash = whole_hash;

  const volatile uint8_t* const first = storage;
  const volatile uint8_t* const last =
      storage + PHOTONS_FRAGMENT_ROOT_CAPACITY -
      PHOTONS_RAM2_CACHE_LINE_BYTES;
  for (size_t i = 0U; i < PHOTONS_FRAGMENT_ROOT_GUARD_WORDS; ++i) {
    const size_t byte_offset = i * sizeof(uint32_t);
    out->first_line[i] =
        photons_load_u32_le_volatile(first + byte_offset);
    out->last_line[i] =
        photons_load_u32_le_volatile(last + byte_offset);
  }
}

static FLASHMEM uint32_t photons_fragment_root_sector_mismatch_mask(
    const photons_fragment_root_snapshot_t& expected,
    const photons_fragment_root_snapshot_t& observed) {
  if (!expected.valid || !observed.valid) return 0U;
  uint32_t mask = 0U;
  for (size_t i = 0U; i < PHOTONS_FRAGMENT_ROOT_SECTOR_COUNT; ++i) {
    if (expected.sector_hash[i] != observed.sector_hash[i]) {
      mask |= 1UL << i;
    }
  }
  return mask;
}

static FLASHMEM void photons_fragment_root_mismatch_commit(
    photons_fragment_root_mismatch_stage_t stage,
    uint32_t fragment_sequence,
    const photons_fragment_root_snapshot_t& expected,
    const photons_fragment_root_snapshot_t& observed) {
  const bool previous_valid = photons_fragment_root_mismatch_record_valid(
      g_photons_fragment_root_mismatch_retained);
  uint32_t sequence = previous_valid
      ? g_photons_fragment_root_mismatch_retained.sequence + 1U
      : 1U;
  if (sequence == 0U) sequence = 1U;

  photons_fragment_root_mismatch_record_t record{};
  record.schema_version = PHOTONS_FRAGMENT_ROOT_WITNESS_SCHEMA_VERSION;
  record.record_size = sizeof(record);
  record.sequence = sequence;
  record.sequence_inv = ~sequence;
  record.stage = (uint32_t)stage;
  record.expected_witness_available = expected.valid ? 1U : 0U;
  record.fragment_sequence = fragment_sequence;
  record.expected_fragment_sequence = expected.fragment_sequence;
  record.dwt = ARM_DWT_CYCCNT;
  record.storage_begin = (uint32_t)(uintptr_t)
      g_photons_fragment_root_region.storage;
  record.storage_end = record.storage_begin + PHOTONS_FRAGMENT_ROOT_CAPACITY;
  record.expected_hash = expected.valid ? expected.hash : 0U;
  record.observed_hash = observed.valid ? observed.hash : 0U;
  record.sector_mismatch_mask =
      photons_fragment_root_sector_mismatch_mask(expected, observed);
  record.guard_failure_mask = observed.guard_failure_mask;
  record.guard_index = observed.guard_index;
  record.guard_expected = observed.guard_expected;
  record.guard_observed = observed.guard_observed;
  if (expected.valid) {
    for (size_t i = 0U; i < PHOTONS_FRAGMENT_ROOT_GUARD_WORDS; ++i) {
      record.expected_first_line[i] = expected.first_line[i];
      record.expected_last_line[i] = expected.last_line[i];
    }
  }
  if (observed.valid) {
    for (size_t i = 0U; i < PHOTONS_FRAGMENT_ROOT_GUARD_WORDS; ++i) {
      record.observed_first_line[i] = observed.first_line[i];
      record.observed_last_line[i] = observed.last_line[i];
    }
  }

  // Commit envelope last.  The record occupies complete cache lines, so this
  // flush cannot sweep an unrelated RAM2 owner into the persistence operation.
  g_photons_fragment_root_mismatch_retained.magic = 0U;
  g_photons_fragment_root_mismatch_retained.magic_inv = 0U;
  photons_memory_barrier();
  arm_dcache_flush(&g_photons_fragment_root_mismatch_retained,
                   PHOTONS_RAM2_CACHE_LINE_BYTES);
  __asm__ volatile("dsb\nisb" ::: "memory");

  g_photons_fragment_root_mismatch_retained = record;
  photons_memory_barrier();
  g_photons_fragment_root_mismatch_retained.magic_inv =
      ~PHOTONS_FRAGMENT_ROOT_WITNESS_MAGIC;
  g_photons_fragment_root_mismatch_retained.magic =
      PHOTONS_FRAGMENT_ROOT_WITNESS_MAGIC;
  photons_memory_barrier();
  arm_dcache_flush(&g_photons_fragment_root_mismatch_retained,
                   sizeof(g_photons_fragment_root_mismatch_retained));
  __asm__ volatile("dsb\nisb" ::: "memory");
}

static FLASHMEM void photons_fragment_root_fail(
    photons_fragment_root_mismatch_stage_t stage,
    uint32_t fragment_sequence,
    const photons_fragment_root_snapshot_t& expected,
    const photons_fragment_root_snapshot_t& observed) {
  photons_fragment_root_mismatch_commit(
      stage, fragment_sequence, expected, observed);

  // Preserve the established Payload fatal testimony whenever the document's
  // own contract is also broken.  A guard-only or slack-byte injury is outside
  // Payload's semantic document, but is still an ownership violation and traps.
  if (!g_photons_fragment_root.contract_valid()) {
    g_photons_fragment_root.clear();  // does not return on contract injury
  }
  __builtin_trap();
}

static FLASHMEM void photons_fragment_root_verify_expected(
    photons_fragment_root_mismatch_stage_t stage,
    uint32_t fragment_sequence,
    const photons_fragment_root_snapshot_t& expected,
    photons_fragment_root_snapshot_t* observed_out) {
  photons_fragment_root_snapshot_t observed{};
  photons_fragment_root_snapshot_capture(fragment_sequence, &observed);
  const uint32_t sector_mismatch =
      photons_fragment_root_sector_mismatch_mask(expected, observed);
  if (!expected.valid ||
      expected.guard_failure_mask != 0U ||
      observed.guard_failure_mask != 0U ||
      expected.hash != observed.hash ||
      sector_mismatch != 0U) {
    photons_fragment_root_fail(stage, fragment_sequence, expected, observed);
  }
  if (observed_out) *observed_out = observed;
}

static FLASHMEM void photons_fragment_root_verify_quiescent(
    uint32_t next_fragment_sequence) {
  photons_fragment_root_snapshot_t observed{};
  photons_fragment_root_snapshot_capture(next_fragment_sequence, &observed);

  if (!g_photons_fragment_root_quiescent.valid) {
    if (observed.guard_failure_mask != 0U) {
      const photons_fragment_root_snapshot_t expected{};
      photons_fragment_root_fail(
          photons_fragment_root_mismatch_stage_t::QUIESCENT,
          next_fragment_sequence,
          expected,
          observed);
    }
    if (!g_photons_fragment_root.contract_valid()) {
      photons_fragment_root_fail(
          photons_fragment_root_mismatch_stage_t::QUIESCENT_CONTRACT,
          next_fragment_sequence,
          g_photons_fragment_root_quiescent,
          observed);
    }
    return;
  }

  const photons_fragment_root_snapshot_t expected =
      g_photons_fragment_root_quiescent;
  const uint32_t sector_mismatch =
      photons_fragment_root_sector_mismatch_mask(expected, observed);
  if (expected.guard_failure_mask != 0U ||
      observed.guard_failure_mask != 0U ||
      expected.hash != observed.hash ||
      sector_mismatch != 0U) {
    photons_fragment_root_fail(
        photons_fragment_root_mismatch_stage_t::QUIESCENT,
        next_fragment_sequence,
        expected,
        observed);
  }

  // A matching byte image is not proof of a semantically valid document.
  // Retain the comparison before clear() performs its own independent check.
  if (!g_photons_fragment_root.contract_valid()) {
    photons_fragment_root_fail(
        photons_fragment_root_mismatch_stage_t::QUIESCENT_CONTRACT,
        next_fragment_sequence,
        expected,
        observed);
  }

  // The next root.clear() is now the sole lawful mutation boundary.
  g_photons_fragment_root_quiescent.valid = false;
  photons_memory_barrier();
}

static FLASHMEM void photons_fragment_root_add_report(Payload& parent) {
  photons_foreground_owner_assert(photons_foreground_owner_t::COMMAND);
  Payload custody;
  custody.add("schema", "PHOTONS_ROOT_STORAGE_CUSTODY_V1");
  custody.add("storage_begin", (uint32_t)(uintptr_t)
      g_photons_fragment_root_region.storage);
  custody.add("storage_end", (uint32_t)(uintptr_t)
      (g_photons_fragment_root_region.storage +
       PHOTONS_FRAGMENT_ROOT_CAPACITY));
  custody.add("storage_capacity", (uint32_t)PHOTONS_FRAGMENT_ROOT_CAPACITY);
  custody.add("guard_before_address", (uint32_t)(uintptr_t)
      g_photons_fragment_root_region.guard_before);
  custody.add("guard_after_address", (uint32_t)(uintptr_t)
      g_photons_fragment_root_region.guard_after);
  custody.add("quiescent_witness_valid",
              g_photons_fragment_root_quiescent.valid);
  custody.add("quiescent_fragment_sequence",
              g_photons_fragment_root_quiescent.fragment_sequence);
  custody.add("quiescent_hash", g_photons_fragment_root_quiescent.hash);

  const bool mismatch_valid = photons_fragment_root_mismatch_record_valid(
      g_photons_fragment_root_mismatch_retained);
  custody.add("retained_mismatch_valid", mismatch_valid);
  if (mismatch_valid) {
    const photons_fragment_root_mismatch_record_t& mismatch =
        g_photons_fragment_root_mismatch_retained;
    custody.add("retained_expected_witness_available", mismatch.expected_witness_available != 0U);
    custody.add("retained_mismatch_sequence", mismatch.sequence);
    custody.add("retained_mismatch_stage_id", mismatch.stage);
    custody.add("retained_mismatch_stage",
                photons_fragment_root_mismatch_stage_name(mismatch.stage));
    custody.add("retained_fragment_sequence", mismatch.fragment_sequence);
    custody.add("retained_expected_fragment_sequence",
                mismatch.expected_fragment_sequence);
    custody.add("retained_expected_hash", mismatch.expected_hash);
    custody.add("retained_observed_hash", mismatch.observed_hash);
    custody.add("retained_sector_mismatch_mask",
                mismatch.sector_mismatch_mask);
    custody.add("retained_guard_failure_mask",
                mismatch.guard_failure_mask);
    custody.add("retained_guard_index", mismatch.guard_index);
    custody.add("retained_guard_expected", mismatch.guard_expected);
    custody.add("retained_guard_observed", mismatch.guard_observed);
    custody.add("retained_dwt", mismatch.dwt);
  }
  parent.add_object("root_storage_custody", custody);
}


static FLASHMEM void photons_payload_add_welford(
    Payload& parent,
    const char* name,
    const photons_fragment_welford_snapshot_t& w) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  Payload& obj = g_photons_fragment_welford;
  obj.clear();
  obj.add("n", w.n);
  // N/mean/M2/min/max are continuation state, not rounded display values.
  // Decimal JSON must round-trip every binary64 accumulator digit; otherwise
  // each reboot changes the starting point of the next Welford update.
  obj.add("mean", toScientificDecimal(w.mean));
  obj.add("m2", toScientificDecimal(w.m2));
  obj.add("stddev", toFixedDecimal(w.stddev, 6));
  obj.add("stderr", toFixedDecimal(w.stderr_value, 6));
  obj.add("min", toScientificDecimal(w.min));
  obj.add("max", toScientificDecimal(w.max));
  parent.add_object(name, obj);
  obj.clear();
}


// Keep foreground serialization in flash with the report and fragment
// builders. Reserve tightly coupled instruction RAM for time-critical work.
static FLASHMEM void photons_payload_add_lap_value(
    Payload& parent,
    const char* name,
    const photons_fragment_lap_value_snapshot_t& value) {
  if (value.sample_count == 0ULL) return;

  Payload obj;
  obj.add("sample_count", value.sample_count);
  obj.add("mean_lap_ns", toFixedDecimal(value.mean_lap_ns, 6));
  parent.add_object(name, obj);
}


static FLASHMEM void photons_payload_add_ppb_endpoint(
    Payload& parent,
    const char* name,
    const photons_fragment_ppb_endpoint_snapshot_t& endpoint) {
  Payload obj;
  obj.add("sequence", endpoint.sequence);
  obj.add("lap_count", endpoint.lap_count);
  obj.add("total_lap_gnss_ns", endpoint.total_lap_gnss_ns);
  parent.add_object(name, obj);
}


static FLASHMEM void photons_payload_add_ppb_window_proof(
    Payload& parent,
    const char* name,
    const photons_fragment_ppb_window_proof_snapshot_t& proof) {
  Payload obj;
  obj.add("valid", proof.valid);
  obj.add("sample_count", proof.sample_count);
  if (proof.valid) {
    photons_payload_add_ppb_endpoint(obj, "anchor", proof.anchor);
  }
  parent.add_object(name, obj);
}


// Serialize only frozen fragment values; ISR-owned counters never reach Payload.
static FLASHMEM void photons_payload_add_capture_gate(
    Payload& p, const photons_fragment_snapshot_t& f, const char* prefix) {
  char key[80];
  auto add = [&](const char* name, uint64_t value) {
    snprintf(key, sizeof(key), "%s%s", prefix, name);
    p.add(key, value);
  };
  snprintf(key, sizeof(key), "%scapture_gate", prefix);
  p.add(key, "EXPLICIT_WINDOW_V1");
  snprintf(key, sizeof(key), "%scapture_policy", prefix);
  p.add(key, INTERRUPT_PHOTODIODE_CAPTURE_POLICY);
  add("capture_min_ns", f.race_capture_min_ns);
  add("capture_max_ns", f.race_capture_max_ns);
  add("capture_min_cycles", f.race_capture_min_cycles);
  add("capture_max_cycles", f.race_capture_max_cycles);
  add("spurious_count_total", f.race_spurious_count_total);
  add("spurious_this_fragment", f.race_spurious_this_fragment);
  add("spurious_early_count_total", f.race_spurious_early_count_total);
  add("spurious_early_this_fragment", f.race_spurious_early_this_fragment);
  add("spurious_duplicate_count_total", f.race_spurious_duplicate_count_total);
  add("spurious_duplicate_this_fragment", f.race_spurious_duplicate_this_fragment);
  add("spurious_late_count_total", f.race_spurious_late_count_total);
  add("spurious_late_this_fragment", f.race_spurious_late_this_fragment);
  add("spurious_unarmed_count_total", f.race_spurious_unarmed_count_total);
  add("spurious_unarmed_this_fragment", f.race_spurious_unarmed_this_fragment);
}

// These are acquisition outcomes, not another durable science reason. A
// stretched return completes an attempt but never enters EXCL or ACCEPT; a
// stretched shot without a captured return remains in MISSED. Totals have the
// same physical-ancestry scope as the other race counters.
static FLASHMEM void photons_payload_add_launch_timing(
    Payload& p, const photons_fragment_snapshot_t& f, const char* prefix) {
  char key[80];
  auto add = [&](const char* name, uint64_t value) {
    snprintf(key, sizeof(key), "%s%s", prefix, name);
    p.add(key, value);
  };
  snprintf(key, sizeof(key), "%slaunch_timing_policy", prefix);
  p.add(key, "ACQUISITION_REJECT_BEFORE_SCIENCE");
  add("launch_bracket_max_cycles", INTERRUPT_PHOTODIODE_LAUNCH_BRACKET_MAX_CYCLES);
  add("rejected_launch_timing_total", f.race_rejected_launch_timing_total);
  add("rejected_launch_timing_this_fragment", f.race_rejected_launch_timing_this_fragment);
  add("missed_launch_timing_total", f.race_missed_launch_timing_total);
  add("missed_launch_timing_this_fragment", f.race_missed_launch_timing_this_fragment);
}

// REPORT also exposes current totals from its own guarded diagnostic copy.
static FLASHMEM void photons_payload_add_capture_totals(
    Payload& p, const interrupt_photodiode_diag_t& diag) {
  p.add("race_capture_gate", "EXPLICIT_WINDOW_V1");
  p.add("race_capture_policy", INTERRUPT_PHOTODIODE_CAPTURE_POLICY);
  p.add("race_capture_min_ns", PHOTONS_RECEIVE_MIN_NS);
  p.add("race_capture_max_ns", PHOTONS_RECEIVE_MAX_NS);
  p.add("race_capture_min_cycles", g_photons_receive_window.minimum_cycles);
  p.add("race_capture_max_cycles", photons_receive_upper_cycles(
      g_photons_cadence_running ? g_photons_cadence_cycles - 1U : PHOTONS_RECEIVE_MAX_CYCLES));
  p.add("race_spurious_count_total", diag.spurious_count);
  p.add("race_spurious_early_count_total", diag.spurious_early_count);
  p.add("race_spurious_duplicate_count_total", diag.spurious_duplicate_count);
  p.add("race_spurious_late_count_total", diag.spurious_late_count);
  p.add("race_spurious_unarmed_count_total", diag.spurious_unarmed_count);
}

// Render the same completed selection that fed canonical science. Counts own
// their moments; no missing fragment is represented by a fabricated zero mean.
// These foreground renderers share the fragment/report callers' flash placement
// to release RAM1 for the stack without relocating acquisition state.
static FLASHMEM void photons_payload_add_core(Payload& parent, const char* name,
                                     const photons_core_snapshot_t& s) {
  Payload& p = g_photons_fragment_core;
  p.clear();
  p.add("algorithm", "DRACONIAN_V5_PEAK_DESCENT");
  p.add(PSTR("warmup_s"), (uint32_t)s.warmup_s);
  if (s.earlier_peak) p.add(PSTR("earlier_peak"), true);
  p.add("draconian", draconian_name(s.selection));
  p.add("skipped_peak_races", s.skipped_peak_races);
  p.add("before_count", s.before_count);
  if (s.before_count)
    p.add("before_mean_ns", toFixedDecimal(s.before_mean_cycles *
        PHOTONS_NS_PER_SECOND / s.dwt_cycles_per_second, 9));
  if (s.selection == draconian_state_t::KEEP) {
    p.add("peak_low_cycles", s.peak_lo);
    p.add("peak_high_cycles", s.peak_hi);
  }
  p.add("population", "AUTONOMOUS_RACES_AFTER_LAUNCH_AND_ARRIVAL_GATES");
  p.add("state", photons_core_state_name(s.state));
  p.add("sequence", s.sequence);
  p.add("dwt_cycles_per_second", s.dwt_cycles_per_second);
  p.add("input_count", s.input_count);
  p.add("retained_count", s.retained_count);
  p.add("rejected_early_count", s.rejected_early_count);
  p.add("rejected_late_count", s.rejected_late_count);
  p.add("rejected_count_total", s.rejected_count_total);
  p.add("exclusion_reason", "raw_cycle_excursion");
  if (s.input_count != 0ULL) {
    if (s.dwt_cycles_per_second == 0U) __builtin_trap();
    const Double scale = (Double)PHOTONS_NS_PER_SECOND / s.dwt_cycles_per_second;
    p.add("input_mean_cycles", toFixedDecimal(s.input_mean_cycles, 9));
    p.add("input_mean_ns", toFixedDecimal(s.input_mean_cycles * scale, 9));
    p.add("input_population_sd_ns", toFixedDecimal(s.input_sd_cycles * scale, 9));
    p.add("retained_mean_cycles", toFixedDecimal(s.retained_mean_cycles, 9));
    p.add("retained_mean_ns", toFixedDecimal(s.retained_mean_cycles * scale, 9));
    p.add("retained_population_sd_ns", toFixedDecimal(s.retained_sd_cycles * scale, 9));
    p.add("mean_change_ns", toFixedDecimal(
        (s.retained_mean_cycles - s.input_mean_cycles) * scale, 9));
    if (s.rejected_early_count + s.rejected_late_count != 0ULL) {
      p.add("rejected_min_cycles", s.rejected_min_cycles);
      p.add("rejected_max_cycles", s.rejected_max_cycles);
      p.add("rejected_mean_cycles", toFixedDecimal(s.rejected_mean_cycles, 9));
    }
  }
  parent.add_object(name, p);
  p.clear();
}

// Exact per-second table, top six by population per polarity. Build stamp is
// embedded in the flashed ELF as a searchable string, independent of Git state.
static constexpr char PF_BUILD[] = "PF3 " __DATE__ " " __TIME__;
static FLASHMEM void pf_add_delay(Payload& out, const pf::Second& s) {
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED,store.population,sizeof(store.population));
  const auto& d = s.delay;
  const auto& r = s.edge[0];
  const auto& f = s.edge[1];
  p.add(PSTR("rise_peer"), r.events[pf::DELAYED]);
  p.add(PSTR("fall_peer"), f.events[pf::DELAYED]);
  if (r.events[pf::DELAYED]) {
    p.add(PSTR("rise_pending_at_entry"), d.pending_at_entry);
    p.add(PSTR("rise_unclassified"), d.unclassified);
    p.add(PSTR("rise_gap_min"), d.min_gap);
    p.add(PSTR("rise_gap_max"), d.max_gap);
    p.add(PSTR("rise_max_gap_resume_pc"), d.rise_pc);
  }
  if (f.events[pf::DELAYED]) p.add(PSTR("fall_last_peer_resume_pc"), d.fall_pc);
  // Separate counts let the reader reconcile holds and censored pairs.
  p.add(PSTR("lo_n"), d.earlier.n);
  p.add(PSTR("lo_r"), d.earlier.rise);
  p.add(PSTR("lo_f"), d.earlier.fall);
  p.add(PSTR("pk_n"), d.selected.n);
  p.add(PSTR("pk_r"), d.selected.rise);
  p.add(PSTR("pk_f"), d.selected.fall);
  p.add(PSTR("hi_n"), d.later.n);
  p.add(PSTR("hi_r"), d.later.rise);
  p.add(PSTR("hi_f"), d.later.fall);
  out.add_object(PSTR("delay"), p);
}

// Volatile experiment. A read never starts or resets it. A zero request
// cancels sampling while retaining the evidence accumulated so far.
static FLASHMEM Payload cmd_scope(const Payload& args) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED, store.root, sizeof(store.root));
  auto& s = scope_run;
  p.add("schema", PSTR("PHOTONS_SCOPE_V2"));
  if (args.has("shots")) {
    uint32_t n;
    if (!args.tryGetUInt("shots", n) || n > pd_scope::MAX_PROBES)
      p.add("error", "use shots=1..4096 or shots=0 to cancel");
    else if (!n) scope_active = false;
    else if (scope_active) p.add("error", "scope already running");
    else if ((GPIO7_IMR | GPIO7_GDIR | IOMUXC_GPR_GPR27) & pd_scope::TTL)
      p.add("error", "detector bank is not available");
    else if (!scope_allowed())
      p.add("error", "requires stopped campaign, recovered 600 MHz NOR14 4000 ns cadence");
    else {
      memset(&s, 0, sizeof(s));
      s.goal = n;
      s.skip_sequence = g_photons_race_foreground.sequence;
      s.rng = ARM_DWT_CYCCNT | 1u;
      s.schedule();
      scope_active = true;
    }
  }
  p.add("status", scope_active ? "RUNNING" : !s.goal ? "IDLE" :
        s.probes == s.goal ? "DONE" : "CANCELLED");
  p.add("goal", s.goal);
  p.add("probes", s.probes);
  p.add("controls", s.controls);
  p.add("pairs", s.pairs);
  p.add("usable", s.usable);
  p.add("recross", s.recross);
  p.add(PSTR("raw_recross"), s.raw_recross);
  p.add(PSTR("early_windows"), s.early_windows);
  p.add("early_fall_flag", s.early_fall_flag);
  p.add("flag_only", s.flag_only);
  p.add(PSTR("tail_windows"), s.tail_windows);
  p.add("fall_flag", s.fall_flag);
  p.add(PSTR("fall_usable"), s.fall_usable);
  p.add("fall_bad", s.fall_bad);
  p.add("mod_bad", s.mod_bad);
  p.add("mod_slow", s.mod_slow);
  p.add("tx_bad", s.tx_bad);
  p.add("holes", s.holes);
  p.add(PSTR("blind"), s.blind);
  p.add(PSTR("wide_edge"), s.wide_edge);
  p.add("already_high", s.already_high);
  p.add("no_rise", s.no_rise);
  p.add("ended_low", s.ended_low);
  p.add("samples", s.samples);
  p.add("sample_span", s.sample_span);
  p.add(PSTR("start_min"), s.start_min);
  p.add(PSTR("start_max"), s.start_max);
  p.add(PSTR("end_min"), s.end_min);
  p.add(PSTR("end_max"), s.end_max);
  p.add(PSTR("best_gap"), s.best_gap);
  p.add("max_gap", s.max_gap);
  p.add("max_kept_gap", s.max_kept_gap);
  p.add(PSTR("max_kept_span"), s.max_kept_span);
  p.add(PSTR("v1_holes"), s.v1_holes);
  p.add(PSTR("v1_late"), s.v1_late);
  p.add(PSTR("v1_short"), s.v1_short);
  p.add(PSTR("v1_gap"), s.v1_gap);
  p.add(PSTR("v1_latch"), s.v1_latch);
  p.add("min_mod_span", s.min_mod_span);
  p.add("max_mod_span", s.max_mod_span);
  p.add("min_tx", s.min_tx);
  p.add("max_tx", s.max_tx);
  p.add("units", PSTR("DWT cycles from MOD writes. Bins start at key, width 4. IRQ and pin on separate launches. rerise_gap = last minus first rise."));
  p.add(PSTR("coverage"), PSTR("All rise samples. v1 reasons overlap. holes = blind + wide_edge. Max bracket 32. pad_high / pad_n uses one vote per probe per bin before trace cuts."));
  if (s.recross) {
    Payload e(Payload::StorageMode::FIXED, store.population, sizeof(store.population));
    e.add("rise", s.example.rise);
    e.add("dip", s.example.dip);
    e.add("last_rise", s.example.again);
    e.add("fall_from_mod_low", s.example.fall);
    e.add("tx", s.example.tx);
    e.add("max_gap", s.example.gap);
    p.add_object("example", e);
  }
  auto hist = [&](const char* name, const auto& h) {
    Payload b(Payload::StorageMode::FIXED, store.bins, sizeof(store.bins));
    if (h.under) b.add("under", (uint32_t)h.under);
    if (h.over) b.add("over", (uint32_t)h.over);
    unsigned x = h.origin;
    for (auto count : h.bins) {
      if (count) {
        char key[10];
        snprintf(key, sizeof(key), "b%u", x);
        b.add(key, (uint32_t)count);
      }
      x += pd_scope::STEP;
    }
    p.add_object(name, b);
  };
  hist("irq_rise", s.irq_rise);
  hist("irq_fall", s.irq_fall);
  hist("pin_first", s.pin_first);
  hist("pin_last", s.pin_last);
  hist("pin_fall", s.pin_fall);
  hist("rerise_gap", s.rerise_gap);
  hist(PSTR("pad_n"), s.pad_n);
  hist(PSTR("pad_high"), s.pad_high);
  return Payload(p);
}

static FLASHMEM Payload cmd_report_forensics(const Payload& args) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  auto& store = g_photons_serialization_store;
  Payload out(Payload::StorageMode::FIXED, store.root, sizeof(store.root));
  if (args.has("enable")) {
    uint32_t mode;
    if (!args.tryGetUInt("enable", mode) || mode > 1 ||
        g_photons_campaign_state != photons_campaign_state_t::STOPPED) {
      out.add("error", "enable=0 or 1 requires stopped campaign");
      return Payload(out);
    }
    pf_requested = mode != 0;
  }
  const auto& page = pilot.pages[pilot.active ^ 1U];
  out.add("schema","PHOTONS_FORENSICS_V1");
  out.add("build", PF_BUILD);
  auto hex32 = [](Payload& dst, const char* key, uint32_t x) {
    char buf[11];
    snprintf(buf,sizeof(buf),"0x%08lX",(unsigned long)x);
    dst.add(key,buf);
  };
  hex32(out,"memset_pc",uintptr_t(&memset) & ~uintptr_t(1));
  hex32(out,"foreground_base",pilot.targets.foreground.base);
  out.add("foreground_bytes",pilot.targets.foreground.bytes);
  hex32(out,"launch_base",pilot.targets.launch.base);
  out.add("launch_bytes",pilot.targets.launch.bytes);
  out.add("seq",page.sequence);
  out.add("sample_enabled",page.enabled);
  out.add("enabled",pilot.live.enabled);
  out.add("next",pf_requested);
  out.add("scope",PSTR("PC table uses pairs before peak selection. Peer counts cover completed races. DWT cycles. PC is resume address."));
  if (page.enabled) {
    const auto& f = photons_report_fragment_snapshot();
    if (f.snapshot_ok && f.sequence == page.sequence && f.forensic.enabled)
      pf_add_delay(out, f.forensic);
  }
  out.add("flags","Last sample: seen=1 thread=2 spin=4 launch=8 recent_peer=16");
  for (unsigned side=0; side<2; ++side) {
    const auto& t = page.edge[side];
    out.add(side ? "fall_overflow" : "rise_overflow",t.overflow);
    const pf::Row* top[6]{};
    for (const auto& r : t.rows) {
      if (!r.timing.n) continue;
      for (int i=0; i<6; ++i) {
        if (top[i] && top[i]->timing.n >= r.timing.n) continue;
        for (int j=5; j>i; --j) top[j]=top[j-1];
        top[i]=&r;
        break;
      }
    }
    for (unsigned i=0; i<6 && top[i]; ++i) {
      const auto& r = *top[i];
      Payload p(Payload::StorageMode::FIXED,store.bins,sizeof(store.bins));
      char key[12];
      snprintf(key,sizeof(key),"%s_%u",side ? "fall":"rise",i);
      hex32(p,"pc",r.last.pc);
      hex32(p,"last_r0",r.last.r0);
      hex32(p,"last_lr",r.last.lr);
      p.add("r0_foreground_n",r.foreground_n);
      p.add("r0_launch_n",r.launch_n);
      p.add("r0_changes",r.r0_changes);
      p.add("lr_changes",r.lr_changes);
      p.add("exception",(uint32_t)r.last.exception);
      p.add("n",r.timing.n);
      p.add("min",r.low); p.add("max",r.high);
      p.add("sum",r.timing.sum); p.add("squares",r.timing.squares);
      p.add("delayed",r.delayed);
      p.add("last_flags",(uint32_t)r.last.flags);
      p.add("last_basepri",(uint32_t)r.last.basepri);
      p.add("last_pending_mask",r.last.pending);
      p.add("last_spin_age",r.last.shadow_age);
      out.add_object(key,p);
    }
  }
  return Payload(out);
}

static FLASHMEM void pf_publish(Payload& instrument, const pf::Second& s) {
  auto& store=g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED,store.bins,sizeof(store.bins));
  p.add("schema","PHOTONS_FORENSICS_V1");
  p.add("build",PF_BUILD);
  p.add("enabled",s.enabled);
  if (s.enabled) for (unsigned i=0; i<2; ++i) {
    Payload a(Payload::StorageMode::FIXED,store.population,sizeof(store.population));
    const auto& e=s.edge[i];
    a.add("none",e.contexts[pf::NONE]); a.add("thread",e.contexts[pf::THREAD]);
    a.add("launch",e.contexts[pf::LAUNCH]); a.add("spin",e.contexts[pf::SPIN]);
    a.add("handler",e.contexts[pf::HANDLER]);
    // Keys u/e/o/d = unknown, eligible, on time, delayed. Integer moments
    // keep the observer off the floating-point path and support later pooling.
    for (unsigned v=0; v<pf::VERDICTS; ++v) {
      char key[]="u0";
      key[0]="ueod"[v];
      a.add(key,e.events[v]);
      key[1]='n'; a.add(key,e.pairs[v].n);
      key[1]='s'; a.add(key,e.pairs[v].sum);
      key[1]='q'; a.add(key,e.pairs[v].squares);
      key[1]='k'; a.add(key,e.peak[v]);
    }
    p.add_object(i ? "fall":"rise",a);
  }
  if (s.enabled) pf_add_delay(p, s);
  instrument.add_object("forensics",p);
}

static FLASHMEM Payload cmd_report_races(const Payload& args) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED, store.root, sizeof(store.root));
  p.add("schema", "PHOTONS_RACES_V1");
  p.add("scope", "COMPLETED_FRAGMENTS_OLDEST_FIRST");
  p.add("units", "DWT cycles unless suffixed. Hz at cut. Missing ranks are censored.");
  p.add("population", "Ranks before DRACONIAN. Means and examples use original pairs.");
  p.add("early", "early_seen at classification. early_miss at physical shot close.");
  p.add("capacity", RACE_HISTORY);
  p.add("retained", g_race_count);
  const auto row = [](uint32_t age) -> const race_row_t& {
    return g_race_history.rows[(g_race_next + RACE_HISTORY - 1U - age) % RACE_HISTORY];
  };
  uint32_t age = 0;
  if (args.has("end")) {
    uint32_t end;
    if (!args.tryGetUInt("end", end)) {
      p.add("error", "use end=<fragment sequence>");
      return Payload(p);
    }
    while (age < g_race_count && row(age).sequence != end) ++age;
    if (age == g_race_count) {
      p.add("error", "fragment not retained");
      return Payload(p);
    }
  }
  const uint32_t available = g_race_count - age;
  const uint32_t n = available < RACE_PAGE ? available : RACE_PAGE;
  p.add("count", n);
  if (age + n < g_race_count) p.add("older_end", row(age + n).sequence);
  for (uint32_t i = 0; i < n; ++i) {
    const auto& a = row(age + n - 1U - i);
    Payload b(Payload::StorageMode::FIXED, store.bins, sizeof(store.bins));
    b.add("seq", a.sequence);
    b.add("cut_ms", a.cut_ms);
    b.add("hz", a.hz);
    b.add("cps", a.cps);
    b.add("attempts", a.attempts);
    b.add("pending_in", a.pending_in);
    b.add("pending_out", a.pending_out);
    b.add("completed", a.completed);
    b.add("missed", a.missed);
    b.add("quiet", a.quiet);
    b.add("bad_launch", a.bad_launch);
    b.add("bad_miss", a.bad_miss);
    b.add("bracket_max", a.bracket_max);
    b.add("irq_delay", a.irq_delay);
    if (a.irq_delay) {
      b.add("irq_pps", a.irq_pps);
      b.add("irq_ocxo1", a.irq_ocxo1);
      b.add("irq_ocxo2", a.irq_ocxo2);
      b.add("irq_qtimer", a.irq_qtimer);
      b.add("irq_cont", a.irq_cont);
    }
    b.add("excursion", a.excursion);
    b.add("early_seen", a.early_seen);
    b.add("late_seen", a.late_seen);
    b.add("early_miss", a.early_miss);
    if (a.early_miss) {
      b.add("prelaunch", a.prelaunch);
      b.add("early_stretched", a.early_stretched);
      b.add("early_min", a.early_min);
      b.add("early_max", a.early_max);
      b.add("early_shot", a.early_shot);
      b.add("early_launch", a.early_launch);
      b.add("early_bracket", a.early_bracket);
      b.add("early_tx", a.early_tx);
      switch (a.early_tail) {
        case nor14_result_t::IRQ: b.add("early_rx", a.early_rx); break;
        case nor14_result_t::MISSING: b.add("early_tail", "MISSING"); break;
        case nor14_result_t::DELAYED: b.add("early_tail", "DELAYED"); break;
        case nor14_result_t::OFF: b.add("early_tail", "OFF"); break;
      }
    }
    if (a.high_uv != UINT32_MAX) b.add("high_uv", a.high_uv);
    if (a.low_uv != UINT32_MAX) b.add("low_uv", a.low_uv);
    b.add("input", a.input);
    b.add("kept", a.kept);
    if (a.input) {
      b.add("min", a.minimum);
      b.add("max", a.maximum);
      b.add("under", a.under);
      b.add("over", a.over);
      static const char* const names[] = {"p01", "p05", "p10", "p50", "p90", "p99"};
      for (uint32_t k = 0; k < 6; ++k)
        if (a.rank[k]) b.add(names[k], a.rank[k]);
    }
    b.add("pairs", a.pairs);
    if (a.pairs) {
      b.add("unknown_irq", a.unknown);
      b.add("basepri_n", a.basepri_n);
      b.add("tx_min", a.tx_min);
      b.add("tx_max", a.tx_max);
      const Double scale = (Double)PHOTONS_NS_PER_SECOND / a.cps / a.pairs;
      b.add("r_ns", toFixedDecimal(scale * a.r_sum, 6));
      b.add("f_ns", toFixedDecimal(scale * a.f_sum, 6));
      b.add("tx_ns", toFixedDecimal(scale * a.tx_sum, 6));
      auto example = [&](const char* name, const race_example_t& x) {
        Payload e(Payload::StorageMode::FIXED, store.population, sizeof(store.population));
        e.add("shot", x.shot);
        e.add("launch", x.launch);
        e.add("r", x.r);
        e.add("f", x.f);
        e.add("tx", x.tx);
        e.add("bracket", x.bracket);
        e.add("basepri", x.basepri);
        b.add_object(name, e);
      };
      example("short", a.shortest);
      example("long", a.longest);
    }
    char key[20];
    snprintf(key, sizeof(key), "recent_%u", (unsigned)i);
    p.add_object(key, b);
  }
  return Payload(p);
}

static FLASHMEM Payload cmd_draconian(const Payload& args) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  Payload out;
  if (args.has("reacquire")) {
    out.add("error", "DRACONIAN V is stateless; no reacquisition required");
    return out;
  }
  const auto& c = g_photons_core;
  out.add(PSTR("algorithm"), "DRACONIAN_V5");
  out.add(PSTR("fragments"), c.fragments);
  out.add(PSTR("held_fragments"), c.held);
  out.add(PSTR("rescued_fragments"), c.rescued);
  out.add(PSTR("training_fragments"), c.training);
  out.add(PSTR("sequence"), c.latest.sequence);
  out.add(PSTR("last_cut"), c.fragments ? draconian_name(c.latest.selection) : "NONE");
  out.add(PSTR("last_before"), c.latest.before_count);
  out.add(PSTR("last_kept"), c.latest.retained_count);
  if (c.latest.selection == draconian_state_t::KEEP) {
    out.add(PSTR("last_peak_low_cycles"), c.latest.peak_lo);
    out.add(PSTR("last_peak_high_cycles"), c.latest.peak_hi);
  }
  return out;
}

static FLASHMEM Payload cmd_report_core(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  const auto& c = g_photons_core;
  const auto& h = c.latest_input_histogram;
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED, store.root, sizeof(store.root));
  p.add("schema", "PHOTONS_CORE_REPORT_V1");
  p.add("selection", "DRACONIAN_V5");
  p.add("order", "before -> DRACONIAN V -> input = retained");
  p.add("scope", "LATEST_COMPLETED_FRAGMENT");
  p.add("canonical_policy", "RETAINED_RACES_FEED_LAP_AND_ALL_SCIENCE_AGGREGATES");
  p.add("unfiltered_states", "NO_SAMPLES;BYPASS");
  p.add("history_scope", "PHYSICAL_ANCESTRY; survives STATS_RESET and campaigns");
  p.add("history_order", "OLDEST_TO_NEWEST; recent_0 onward");
  p.add("history_count", c.history_count);
  p.add("bin_count", PHOTONS_ENVELOPE_BINS);
  p.add("bin_width_cycles", 1U);
  p.add("input_histogram_origin_cycles", h.origin_cycles);
  p.add("input_histogram_underflow", h.underflow);
  p.add("input_histogram_overflow", h.overflow);
  photons_payload_add_core(p, "latest", c.latest);
  Payload bins(Payload::StorageMode::FIXED, store.bins, sizeof(store.bins));
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "b%02u", (unsigned)i);
    bins.add(key, h.bins[i]);
  }
  p.add_object("input_bins", bins);
  const auto& raw = g_draconian.input;
  p.add("before_origin_cycles", raw.origin_cycles);
  p.add("before_underflow", raw.underflow);
  p.add("before_overflow", raw.overflow);
  bins.clear();
  for (uint32_t i = 0; i < PHOTONS_ENVELOPE_BINS; ++i) {
    if (!raw.bins[i]) continue;
    char key[8];
    snprintf(key, sizeof(key), "b%02u", (unsigned)i);
    bins.add(key, raw.bins[i]);
  }
  p.add_object("before_bins", bins);

  photons_welford_state_t input_means{};
  photons_welford_state_t retained_means{}, before_means{};
  uint32_t filtered_fragments = 0U;
  const uint32_t oldest = (c.history_next + PHOTONS_CORE_HISTORY -
                           c.history_count) % PHOTONS_CORE_HISTORY;
  for (uint32_t i = 0U; i < c.history_count; ++i) {
    const auto& s = c.history[(oldest + i) % PHOTONS_CORE_HISTORY];
    char key[24];
    snprintf(key, sizeof(key), "recent_%u", (unsigned)i);
    photons_payload_add_core(p, key, s);
    if (s.selection == draconian_state_t::KEEP && s.before_count > s.retained_count)
      ++filtered_fragments;
    if (s.input_count == 0ULL) continue;
    const Double scale = (Double)PHOTONS_NS_PER_SECOND / s.dwt_cycles_per_second;
    photons_welford_update(before_means, s.before_mean_cycles * scale);
    photons_welford_update(input_means, s.input_mean_cycles * scale);
    photons_welford_update(retained_means, s.retained_mean_cycles * scale);
  }
  if (before_means.n >= 2ULL)
    p.add("before_between_fragment_mean_sd_ns",
          toFixedDecimal(photons_welford_stddev(before_means), 9));
  p.add("history_filtered_fragments", filtered_fragments);
  p.add("history_compared_fragments", input_means.n);
  // Matched SDs answer repeatability between seconds, independently of the
  // within-population SDs above. All use the same nonempty fragment sequence.
  if (input_means.n >= 2ULL) {
    p.add("input_between_fragment_mean_sd_ns",
          toFixedDecimal(photons_welford_stddev(input_means), 9));
    p.add("retained_between_fragment_mean_sd_ns",
          toFixedDecimal(photons_welford_stddev(retained_means), 9));
  }
  return Payload(p);
}

static FLASHMEM void photons_payload_add_envelope(Payload& parent, const char* name,
                                         const photons_envelope_snapshot_t& s) {
  Payload& p = g_photons_fragment_envelope;
  p.clear();
  p.add("algorithm", "LOWER_RANK_BAND_V1_ALPHA");
  p.add("population", "AUTONOMOUS_SCIENCE_ACCEPTED");
  p.add("state", photons_envelope_state(s));
  p.add("sequence", s.sequence);
  p.add("accepted_count", s.accepted_count);
  p.add("rank_low_pct", PHOTONS_ENVELOPE_LOW_PERCENT);
  p.add("rank_high_pct", PHOTONS_ENVELOPE_HIGH_PERCENT);
  p.add("minimum_count", PHOTONS_ENVELOPE_MIN_COUNT);
  p.add("origin_cycles", s.origin_cycles);
  p.add("underflow", s.underflow);
  p.add("overflow", s.overflow);
  p.add("dwt_cycles_per_second", s.dwt_cycles_per_second);
  if (s.in_range_mode_count != 0U) {
    p.add("in_range_mode_cycles", s.in_range_mode_cycles);
    p.add("in_range_mode_count", s.in_range_mode_count);
  }
  if (s.accepted_count != 0ULL) {
    const Double scale = (Double)PHOTONS_NS_PER_SECOND / s.dwt_cycles_per_second;
    p.add("accepted_mean_cycles", toFixedDecimal(s.accepted_mean_cycles, 9));
    p.add("accepted_sd_cycles", toFixedDecimal(s.accepted_sd_cycles, 9));
    p.add("accepted_mean_ns", toFixedDecimal(s.accepted_mean_cycles * scale, 9));
    p.add("accepted_sd_ns", toFixedDecimal(s.accepted_sd_cycles * scale, 9));
    if (!strcmp(photons_envelope_state(s), "ESTIMATED")) {
      p.add("selected_weight_n", toFixedDecimal((Double)s.accepted_count *
          (PHOTONS_ENVELOPE_HIGH_PERCENT - PHOTONS_ENVELOPE_LOW_PERCENT) / 100_D, 2));
      p.add("selected_bins", s.selected_bins);
      p.add("selected_first_cycles", s.selected_first_cycles);
      p.add("selected_last_cycles", s.selected_last_cycles);
      p.add("mean_cycles", toFixedDecimal(s.selected_mean_cycles, 9));
      p.add("mean_ns", toFixedDecimal(s.selected_mean_cycles * scale, 9));
      p.add("selected_population_sd_cycles", toFixedDecimal(s.selected_sd_cycles, 9));
      p.add("selected_population_sd_ns", toFixedDecimal(s.selected_sd_cycles * scale, 9));
      p.add("mean_minus_envelope_ns", toFixedDecimal(
          (s.accepted_mean_cycles - s.selected_mean_cycles) * scale, 9));
    }
  }
  parent.add_object(name, p);
  p.clear();
}

static FLASHMEM Payload cmd_report_envelope(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  // Read only the completed fragment, never the accumulating live histogram.
  // Reports do not drain races, reset windows, or alter the estimator.
  const auto& e = g_photons_envelope;
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED, store.root, sizeof(store.root));
  p.add("schema", "PHOTONS_ENVELOPE_REPORT_V1");
  p.add("scope", "LATEST_COMPLETED_FRAGMENT");
  p.add("nominal_fragment_period_ns", PHOTONS_FRAGMENT_PERIOD_NS);
  p.add("bin_count", PHOTONS_ENVELOPE_BINS);
  p.add("bin_width_cycles", 1U);
  p.add("bin_semantics", "origin_cycles + bin_index; integer observations");
  p.add("weight_semantics", "fractional counts at rank boundaries; no within-bin interpolation");
  p.add("sd_semantics", "selected population spread; not estimator uncertainty");
  p.add("history_order", "OLDEST_TO_NEWEST; recent_0 onward");
  p.add("history_scope", "PHYSICAL_ANCESTRY; survives STATS_RESET and campaigns");
  p.add("history_count", e.history_count);
  photons_payload_add_envelope(p, "latest", e.latest);
  Payload bins(Payload::StorageMode::FIXED, store.bins, sizeof(store.bins));
  for (uint32_t i = 0U; i < PHOTONS_ENVELOPE_BINS; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "b%02u", (unsigned)i);
    bins.add(key, e.latest_histogram.bins[i]);
  }
  p.add_object("accepted_bins", bins);
  const uint32_t oldest = (e.history_next + PHOTONS_ENVELOPE_HISTORY -
                           e.history_count) % PHOTONS_ENVELOPE_HISTORY;
  for (uint32_t i = 0U; i < e.history_count; ++i) {
    char key[24];
    snprintf(key, sizeof(key), "recent_%u", (unsigned)i);
    photons_payload_add_envelope(p, key,
        e.history[(oldest + i) % PHOTONS_ENVELOPE_HISTORY]);
  }
  return Payload(p); // owning copy before COMMAND releases shared byte stores
}


// Use the existing scratch arena. add_object copies before scratch reuse.
// Omit the subobject only for an entirely disabled fragment.
static FLASHMEM void photons_payload_add_nor14(Payload& parent,
                                              const photons_fragment_snapshot_t& f) {
  const auto& b = f.nor14;
  if (!b.enabled && !b.changes && !b.n && !b.missing_fall && !b.delayed_fall &&
      !b.tx_outlier && !b.width_outlier) return;
  auto& store = g_photons_serialization_store;
  Payload p(Payload::StorageMode::FIXED, store.population, sizeof(store.population));
  p.add("schema", "NOR14_GPIO_FALL_IRQ_V1");
  p.add("population", "POST_SEED_PRE_CORE");
  p.add("enabled", b.enabled);
  p.add("changes", b.changes);
  p.add("cps", f.core.dwt_cycles_per_second);
  p.add("input", f.core.input_count);
  p.add("n", b.n);
  p.add("missing_fall", b.missing_fall);
  p.add("delayed_fall", b.delayed_fall);
  p.add("width_outlier", b.width_outlier);
  p.add("tx_outlier", b.tx_outlier);
  p.add("r", b.r);
  p.add("f2", b.f2);
  p.add("rr", b.rr);
  p.add("ff4", b.ff4);
  p.add("rf2", b.rf2);
  p.add("tx", b.tx);
  p.add("tx_sq", b.tx_sq);
  p.add("rx2_sq", b.rx2_sq);
  p.add("rx2_min", b.rx2_min);
  p.add("rx2_max", b.rx2_max);
  parent.add_object("nor14", p);
}

static Payload& photons_fragment_payload(
    const photons_fragment_snapshot_t& f) {
  photons_foreground_owner_assert(photons_foreground_owner_t::FRAGMENT);
  Payload& root = g_photons_fragment_root;

  photons_fragment_root_verify_quiescent(f.sequence);
  root.clear();
  g_photons_fragment_section.clear();
  g_photons_fragment_child.clear();

  root.add("schema", "PHOTONS_FRAGMENT_V1");
  root.add("sequence", f.sequence);
  root.add("publish_count", f.publish_count);

  Payload& pd_out = g_photons_fragment_section;
  pd_out.add("pin", PHOTODIODE_ANALOG_PIN);
  pd_out.add("adc_bits", 12U);
  pd_out.add("acquisition", "HIGH1_QT1_CH1_DMA");
  pd_out.add("samples_per_capture", 1U);
  pd_out.add("published_high_sample", 1U);
  pd_out.add("completion_request", "PHYSICAL_RETURN_FOREGROUND");
  pd_out.add("high_delay_origin", "MOD_HIGH_TO_CH1_REQUEST_NOT_APERTURE");
  pd_out.add("high_delay_target_ns", f.pd_out.high_delay_target_ns);
  pd_out.add("high_arm_miss_total", f.pd_out.high_arm_miss_total);
  pd_out.add("high_no_return_total", f.pd_out.high_no_return_total);
  pd_out.add("high_dma_miss_total", f.pd_out.high_dma_miss_total);
  pd_out.add("high_timeout_total", f.pd_out.high_timeout_total);
  pd_out.add("dwt_cycles_per_second", (uint32_t)F_CPU_ACTUAL);
  pd_out.add("sample_count", f.pd_out.sample_count);
  // Exact per-fragment moments; Python computes sample SD/SE off the MCU.
  pd_out.add("high_sum_counts", f.pd_out.high_sum);
  pd_out.add("high_sum_squares_counts", f.pd_out.high_sum_squares);
  pd_out.add("low_acquisition", "PRELAUNCH_MEDIAN3_V1");
  pd_out.add("low_sample_count", f.pd_out.low_sample_count);
  pd_out.add("low_sum_counts", f.pd_out.low_sum);
  pd_out.add("low_sum_squares_counts", f.pd_out.low_sum_squares);
  if (f.pd_out.low_sample_count != 0ULL) {
    const Double low_mv = Double(f.pd_out.low_sum) / Double(f.pd_out.low_sample_count)
        * 3300_D / 4095_D;
    pd_out.add("low1_mv", toFixedDecimal(low_mv, 6));
  }
  pd_out.add("busy_edges", f.pd_out.busy_edges);
  pd_out.add("high_start_count_total", f.pd_out.high_start_count_total);
  pd_out.add("high_complete_count_total", f.pd_out.high_complete_count_total);
  pd_out.add("phase", f.pd_out.phase);
  pd_out.add("adc_hc0", f.pd_out.adc_hc0);
  pd_out.add("adc_hs", f.pd_out.adc_hs);
  pd_out.add("adc_cfg", f.pd_out.adc_cfg);
  pd_out.add("adc_gc", f.pd_out.adc_gc);
  pd_out.add("adc_irq_enabled", f.pd_out.adc_irq_enabled);
  if (f.pd_out.sample_count != 0ULL) {
    const Double count = Double(f.pd_out.sample_count);
    const Double high_mean_counts = Double(f.pd_out.high_sum) / count;
    pd_out.add("high_mean_counts", toFixedDecimal(high_mean_counts, 6));
    pd_out.add("high1_mv", toFixedDecimal(f.high1_mv, 6));
  }
  auto& store = g_photons_serialization_store;
  Payload instrument(Payload::StorageMode::FIXED, store.root, sizeof(store.root));
  instrument.add("schema", "PHOTONS_INSTRUMENT_V1");
  instrument.add("snapshot_ok", f.snapshot_ok);
  instrument.add("valid", f.valid);
  instrument.add("fragment_period_ns", f.fragment_period_ns);
  instrument.add("fragment_elapsed_ms", f.fragment_elapsed_ms);
  // Frozen before this attempt; a rejection is visible in the next admitted
  // fragment or immediately in REPORT/REPORT_PHOTONS/REPORT_RECOVERY.
  instrument.add("publish_reject_count_before_fragment",
                 f.publish_reject_count_before_fragment);
  instrument.add("source", "PD200T_REAL_RACE");
  instrument.add_object("pd_out", pd_out);
  pd_out.clear();
  photons_payload_add_nor14(instrument, f);
  {
    Payload p(Payload::StorageMode::FIXED, store.population, sizeof(store.population));
    const auto& v = f.pathology;
    p.add("schema", "PHOTONS_PATHOLOGY_V1");
    p.add("on_time", v.on_time);
    p.add("unknown", v.unknown);
    p.add("off", v.off);
    p.add("missing", v.missing);
    p.add("irq", v.irq);
    p.add("masked", v.masked);
    p.add("rearm", v.rearm);
    p.add("high_pin", v.high_pin);
    p.add("pending", v.pending);
    p.add("budget", v.budget);
    p.add("early_miss", v.early_miss);
    p.add("launch", v.launch);
    p.add("spin", v.spin);
    p.add("preempt", v.preempt);
    p.add("basepri", v.basepri);
    p.add("pairs", v.pairs);
    p.add("launch_pairs", v.launch_pairs);
    p.add("peak_pairs", v.peak_pairs);
    p.add("launch_peak", v.launch_peak);
    p.add("r_pps", v.rise.pps); p.add("f_pps", v.fall.pps);
    p.add("r_ocxo1", v.rise.ocxo1); p.add("f_ocxo1", v.fall.ocxo1);
    p.add("r_ocxo2", v.rise.ocxo2); p.add("f_ocxo2", v.fall.ocxo2);
    p.add("r_qtimer", v.rise.qtimer); p.add("f_qtimer", v.fall.qtimer);
    p.add("r_cont", v.rise.cont); p.add("f_cont", v.fall.cont);
    p.add("r_pd", v.rise.pd); p.add("f_pd", v.fall.pd);
    p.add("r_adc", v.rise.adc); p.add("f_adc", v.fall.adc);
    p.add("r_other", v.rise.other); p.add("f_other", v.fall.other);
    instrument.add_object("pathology", p);
  }
  pf_publish(instrument, f.forensic);
  instrument.add("edge_count_total", f.edge_count_total);
  instrument.add("edges_this_fragment", f.edges_this_fragment);
  // Legacy wire fields remain zero while downstream callers migrate naming.
  instrument.add("train_count", f.train_count);
  instrument.add("dead_lap_count", f.dead_lap_count);
  instrument.add("raw_lap_count", f.raw_lap_count);
  instrument.add("projected_laps_this_fragment",
                 f.projected_laps_this_fragment);

  Payload& race = g_photons_fragment_section;
  race.add("schema", "PHOTONS_RACE_V1");
  race.add("accounting", "TIMEPOP_CADENCE_V1");
  race.add("pending_return_count", f.race_pending_return_count);
  race.add("pending_return_count_previous", f.race_pending_return_count_previous);
  race.add("pending_relaunch_count", f.race_pending_relaunch_count);
  race.add("pending_relaunch_count_previous", f.race_pending_relaunch_count_previous);
  race.add("active", f.race_engine_active);
  race.add("cadence_hz", f.race_cadence_hz);
  race.add("cadence_ns", f.race_cadence_ns);
  race.add("requested_laps_per_second", f.race_requested_laps_per_second);
  race.add("applied_laps_per_second", f.race_applied_laps_per_second);
  race.add("pulse_ns", f.race_pulse_ns);
  race.add("requested_pulse_ns", f.race_requested_pulse_ns);
  race.add("pulse_ns_at_fragment_start", f.race_pulse_ns_at_fragment_start);
  race.add("pulse_change_count_total", f.race_pulse_change_count_total);
  race.add("pulse_changes_this_fragment", f.race_pulse_changes_this_fragment);
  race.add("pulse_width_semantics", "REQUESTED_MOD_HIGH_DURATION_NOT_OPTICAL_WIDTH");
  race.add("pulse_boundary_policy", "APPLIED_AT_CUT_CHANGES_MARK_MIXED_FRAGMENT");
  race.add("launch_surrogate", "DRV200_MOD_HIGH_EDGE_OBSERVED");
  race.add("flight_interpretation", "OBSERVED_DWT_ENDPOINTS");
  race.add("cadence_tick_count_total", f.race_cadence_tick_count_total);
  race.add("cadence_ticks_this_fragment", f.race_cadence_ticks_this_fragment);
  race.add("attempt_count_total", f.race_attempt_count_total);
  race.add("attempts_this_fragment", f.race_attempts_this_fragment);
  race.add("completed_count_total", f.race_completed_count_total);
  race.add("completed_this_fragment", f.race_completed_this_fragment);
  race.add("missed_count_total", f.race_missed_count_total);
  race.add("missed_this_fragment", f.race_missed_this_fragment);
  photons_payload_add_capture_gate(race, f, "");
  photons_payload_add_launch_timing(race, f, "");
  race.add("skipped_not_quiet_total", f.race_skipped_not_quiet_total);
  race.add("skipped_not_quiet_this_fragment",
           f.race_skipped_not_quiet_this_fragment);
  race.add("skipped_projection_total", f.race_skipped_projection_total);
  race.add("skipped_projection_this_fragment",
           f.race_skipped_projection_this_fragment);
  // Step-2 contract probe only. The producer does not yet own a mutable
  // backpressure counter and race authorship is unchanged. Publish explicit
  // zero testimony so Pi cadence accounting can prove the new wire shape
  // independently of any runtime-state or acquisition-behavior change.
  race.add("skipped_backpressure_total", (uint64_t)0ULL);
  race.add("skipped_backpressure_this_fragment", (uint32_t)0U);
  race.add("invalid_endpoint_total", f.race_invalid_endpoint_total);
  race.add("invalid_endpoint_this_fragment",
           f.race_invalid_endpoint_this_fragment);
  race.add("enqueue_failure_total", f.race_enqueue_failure_total);
  race.add("enqueue_failure_this_fragment",
           f.race_enqueue_failure_this_fragment);
  race.add("rejected_isr_delay_total", f.race_rejected_isr_delay_total);
  race.add("rejected_isr_delay_this_fragment",
           f.race_rejected_isr_delay_this_fragment);
  race.add("rejected_qtimer1_total", f.race_rejected_qtimer1_total);
  race.add("rejected_ocxo1_total", f.race_rejected_ocxo1_total);
  race.add("rejected_ocxo2_total", f.race_rejected_ocxo2_total);
  race.add("rejected_pps_total", f.race_rejected_pps_total);
  race.add("rejected_continuation_total", f.race_rejected_continuation_total);
  race.add("rejected_unknown_total", f.race_rejected_unknown_total);
  race.add("draconian_excluded_this_fragment", f.core.before_count - f.core.input_count);
  race.add("rejected_excursion_total", f.race_rejected_excursion_total);
  race.add("rejected_excursion_this_fragment",
           f.race_rejected_excursion_this_fragment);
  race.add("reference_valid", f.race_reference_valid);
  race.add("reference_cycles", f.race_reference_cycles);
  race.add("reference_gate_cycles", f.race_reference_gate_cycles);
  race.add("seed_count", f.race_seed_count);
  race.add("holdoff_ns", f.race_holdoff_ns);
  race.add("holdoff_cycles", f.race_holdoff_cycles);
  race.add("holdoff_edges_total", f.race_holdoff_edges_total);
  race.add("holdoff_launches_total", f.race_holdoff_launches_total);
  race.add("holdoff_last_cycles", f.race_holdoff_last_cycles);
  race.add("holdoff_min_cycles", f.race_holdoff_min_cycles);
  race.add("holdoff_max_cycles", f.race_holdoff_max_cycles);
  photons_payload_add_welford(
      race, "flight_ns", f.race_flight_this_fragment);
  instrument.add_object("race", race);
  race.clear();
  Payload& voltage_normalization = g_photons_fragment_section;
  voltage_normalization.add("schema", "PHOTONS_VOLTAGE_NORMALIZATION_V1");
  voltage_normalization.add("model_id", PHOTONS_LAP_MODEL);
  voltage_normalization.add("application", PHOTONS_LAP_APPLICATION);
  voltage_normalization.add("voltage_source", "PD_OUT_HIGH1_MV");
  voltage_normalization.add("adc_sample_count", f.pd_out.sample_count);
  if (f.pd_out.sample_count != 0ULL)
    voltage_normalization.add("high_mv", toScientificDecimal(f.high1_mv));
  // Historical RAW reference metadata, not the comparator threshold.
  voltage_normalization.add("reference_mv", toScientificDecimal(440_D));
  voltage_normalization.add("slope_ns_per_mv", toScientificDecimal(0_D));
  voltage_normalization.add("offset_ns", 0U);
  voltage_normalization.add("quadratic_ns_per_mv2", 0U);
  voltage_normalization.add("adjustment_ns", toScientificDecimal(0_D));
  photons_payload_add_welford(voltage_normalization, "raw_flight_ns",
                              f.race_flight_this_fragment);
  photons_payload_add_welford(voltage_normalization, "published_flight_ns",
                              f.race_flight_this_fragment);
  instrument.add_object("voltage_normalization", voltage_normalization);
  voltage_normalization.clear();
  photons_payload_add_envelope(instrument, "envelope", f.envelope);
  photons_payload_add_core(instrument, "core", f.core);

  Payload& raw = g_photons_fragment_section;
  raw.add("valid", f.raw_cycles.valid);
  raw.add("completed_lap_count", f.raw_cycles.completed_lap_count);
  raw.add("static_prediction_valid",
          f.raw_cycles.static_prediction_valid);
  raw.add("static_prediction_cycles",
          f.raw_cycles.static_prediction_cycles);
  raw.add("observed_cycles", f.raw_cycles.observed_cycles);
  raw.add("previous_observed_cycles",
          f.raw_cycles.previous_observed_cycles);
  raw.add("static_residual_cycles",
          f.raw_cycles.static_residual_cycles);
  raw.add("laps_this_fragment", f.raw_cycles.laps_this_fragment);
  raw.add("total_cycles_this_fragment",
          f.raw_cycles.total_cycles_this_fragment);
  raw.add("mean_cycles_this_fragment",
          toFixedDecimal(f.raw_cycles.mean_cycles_this_fragment, 6));
  raw.add("min_cycles_this_fragment",
          f.raw_cycles.min_cycles_this_fragment);
  raw.add("max_cycles_this_fragment",
          f.raw_cycles.max_cycles_this_fragment);
  raw.add("previous_fragment_mean_valid",
          f.raw_cycles.previous_fragment_mean_valid);
  raw.add("previous_fragment_mean_cycles",
          toFixedDecimal(f.raw_cycles.previous_fragment_mean_cycles, 6));
  raw.add("fragment_mean_residual_cycles",
          toFixedDecimal(f.raw_cycles.fragment_mean_residual_cycles, 6));
  instrument.add_object("raw_cycles", raw);
  raw.clear();

  Payload& projection = g_photons_fragment_section;
  projection.add("anchor_cache_valid",
                 f.projection.anchor_cache_valid);
  projection.add("anchor_pps_count",
                 f.projection.anchor_pps_count);
  projection.add("anchor_dwt_at_pps_vclock",
                 f.projection.anchor_dwt_at_pps_vclock);
  projection.add("anchor_dwt_cycles_per_second",
                 f.projection.anchor_dwt_cycles_per_second);
  projection.add("attempt_count", f.projection.attempt_count);
  projection.add("success_count", f.projection.success_count);
  projection.add("reject_count", f.projection.reject_count);
  projection.add("queue_overflow_count",
                 f.projection.queue_overflow_count);
  projection.add("last_valid", f.projection.last_valid);
  projection.add("last_pps_sequence",
                 f.projection.last_pps_sequence);
  projection.add("last_start_dwt", f.projection.last_start_dwt);
  projection.add("last_end_dwt", f.projection.last_end_dwt);
  projection.add("last_raw_cycles", f.projection.last_raw_cycles);
  projection.add("last_start_gnss_ns",
                 f.projection.last_start_gnss_ns);
  projection.add("last_end_gnss_ns",
                 f.projection.last_end_gnss_ns);
  projection.add("last_lap_gnss_ns",
                 f.projection.last_lap_gnss_ns);
  instrument.add_object("projection", projection);
  projection.clear();

  Payload& science = g_photons_fragment_section;
  science.add("schema", "PHOTONS_SCIENCE_V2");
  science.add("valid", f.science.valid);
  science.add("candidate_count", f.science.candidate_count);
  science.add("candidates_this_fragment",
              f.science.candidates_this_fragment);

  Payload& accepted = g_photons_fragment_child;
  accepted.add("count", f.science.accepted.count);
  accepted.add("count_this_fragment",
               f.science.accepted.count_this_fragment);
  photons_payload_add_welford(
      accepted, "raw_cycles", f.science.accepted.raw_cycles);
  photons_payload_add_welford(
      accepted, "projected_lap_ns", f.science.accepted.projected_lap_ns);
  science.add_object("accepted", accepted);
  accepted.clear();

  // Re-derive on the wire boundary as well: even the convenience fields in the
  // immutable snapshot are not granted exclusion-population authority.
  Payload& excluded = g_photons_fragment_child;
  excluded.add(
      "count",
      photons_lap_science_excluded_count_from_reasons(
          f.science.exclusion_reasons));
  excluded.add(
      "count_this_fragment",
      photons_lap_science_excluded_this_fragment_from_reasons(
          f.science.exclusion_reasons));
  photons_payload_add_welford(
      excluded, "raw_cycles", f.science.excluded.raw_cycles);
  photons_payload_add_welford(
      excluded, "projected_lap_ns", f.science.excluded.projected_lap_ns);
  science.add_object("excluded", excluded);
  excluded.clear();

  Payload& reasons = g_photons_fragment_child;
  reasons.add("projection_invalid",
              f.science.exclusion_reasons.projection_invalid);
  reasons.add("seed_disagreement",
              f.science.exclusion_reasons.seed_disagreement);
  reasons.add("raw_cycle_excursion",
              f.science.exclusion_reasons.raw_cycle_excursion);
  reasons.add("isr_delay",
              f.science.exclusion_reasons.isr_delay);
  reasons.add("projection_invalid_this_fragment",
              f.science.exclusion_reasons.projection_invalid_this_fragment);
  reasons.add("seed_disagreement_this_fragment",
              f.science.exclusion_reasons.seed_disagreement_this_fragment);
  reasons.add("raw_cycle_excursion_this_fragment",
              f.science.exclusion_reasons.raw_cycle_excursion_this_fragment);
  reasons.add("isr_delay_this_fragment",
              f.science.exclusion_reasons.isr_delay_this_fragment);
  science.add_object("exclusion_reasons", reasons);
  reasons.clear();

  science.add("predictor_valid", f.science.predictor_valid);
  science.add("predictor_cycles", f.science.predictor_cycles);
  science.add("gate_cycles", f.science.gate_cycles);
  science.add("gate_divisor", PHOTONS_SCIENCE_GATE_DIVISOR);
  science.add("gate_min_cycles", PHOTONS_SCIENCE_GATE_MIN_CYCLES);
  science.add("reject_streak", f.science.reject_streak);
  science.add("max_reject_streak", f.science.max_reject_streak);
  science.add("seed_pending", f.science.seed_pending);
  science.add("seed_pending_count", f.science.seed_pending_count);
  science.add("seed_pending_candidate_index",
              f.science.seed_pending_candidate_index);
  science.add("seed_pending_raw_cycles",
              f.science.seed_pending_raw_cycles);
  science.add("seed_pending_lap_gnss_ns",
              f.science.seed_pending_lap_gnss_ns);
  science.add("last_candidate_index",
              f.science.last_candidate_index);
  science.add("last_disposition_id",
              (uint32_t)f.science.last_disposition_id);
  science.add("last_disposition",
              photons_lap_science_disposition_name(
                  f.science.last_disposition_id));
  science.add("last_reason_code",
              (uint32_t)f.science.last_reason_code);
  science.add("last_reason",
              photons_lap_science_reason_name(
                  f.science.last_reason_code));
  science.add("last_projection_valid",
              f.science.last_projection_valid);
  science.add("last_pps_sequence",
              f.science.last_pps_sequence);
  science.add("last_observed_cycles",
              f.science.last_observed_cycles);
  science.add("last_prediction_cycles",
              f.science.last_prediction_cycles);
  science.add("last_residual_cycles",
              f.science.last_residual_cycles);
  science.add("last_gate_cycles",
              f.science.last_gate_cycles);
  science.add("last_lap_gnss_ns",
              f.science.last_lap_gnss_ns);
  instrument.add_object("science", science);
  science.clear();

  Payload& stats = g_photons_fragment_section;
  stats.add("schema", "PHOTONS_INSTRUMENT_STATS_V1");
  stats.add("lap_semantics", "MEAN_LAP_NS_V1");
  stats.add("acquisition_id", PHOTONS_ACQUISITION_ID);
  stats.add("valid", f.stats.valid);
  stats.add("reset_count", f.stats.reset_count);
  stats.add("update_count", f.stats.update_count);
  stats.add("custody_lap_count", f.stats.custody_lap_count);
  stats.add("custody_total_lap_gnss_ns",
            f.stats.custody_total_lap_gnss_ns);
  stats.add("lap_count", f.stats.lap_count);
  stats.add("total_lap_gnss_ns", f.stats.total_lap_gnss_ns);
  stats.add("mean_lap_ns", toFixedDecimal(f.stats.mean_lap_ns, 6));
  stats.add("race_count", f.stats.lap_count);
  stats.add("mean_flight_ns", toFixedDecimal(f.stats.mean_lap_ns, 6));
  photons_payload_add_welford(
      stats, "lap_time", f.stats.lap_time_welford);

  Payload& ppb_buckets = g_photons_fragment_child;
  photons_payload_add_lap_value(
      ppb_buckets, "60_sec", f.stats.lap_buckets.second_60);
  photons_payload_add_lap_value(
      ppb_buckets, "10_min", f.stats.lap_buckets.minute_10);
  photons_payload_add_lap_value(
      ppb_buckets, "60_min", f.stats.lap_buckets.minute_60);
  photons_payload_add_lap_value(
      ppb_buckets, "8_hour", f.stats.lap_buckets.hour_8);
  photons_payload_add_lap_value(
      ppb_buckets, "24_hour", f.stats.lap_buckets.hour_24);
  photons_payload_add_lap_value(
      ppb_buckets, "total", f.stats.lap_buckets.total);
  stats.add_object("lap_buckets", ppb_buckets);
  ppb_buckets.clear();

  stats.add("rolling_ppb_current_sequence",
            f.stats.rolling_ppb_current_sequence);
  stats.add("rolling_ppb_endpoint_admitted",
            f.stats.rolling_ppb_endpoint_admitted);
  stats.add("rolling_ppb_interval_advanced",
            f.stats.rolling_ppb_interval_advanced);

  const photons_fragment_ppb_checkpoint_delta_snapshot_t& checkpoint =
      f.stats.rolling_ppb_checkpoint;
  Payload& ppb_checkpoint = g_photons_fragment_child;
  ppb_checkpoint.add("schema", "PHOTONS_PPB_CHECKPOINT_DELTA_V1");
  ppb_checkpoint.add("valid", checkpoint.valid);
  ppb_checkpoint.add("rolling_sequence", checkpoint.rolling_sequence);
  ppb_checkpoint.add("second_count", checkpoint.second_count);
  ppb_checkpoint.add("minute_count", checkpoint.minute_count);
  ppb_checkpoint.add("last_minute_key", checkpoint.last_minute_key);
  ppb_checkpoint.add("origin_valid", checkpoint.origin_valid);
  if (checkpoint.valid) {
    photons_payload_add_ppb_endpoint(
        ppb_checkpoint, "current", checkpoint.current);
  }
  if (checkpoint.origin_valid) {
    photons_payload_add_ppb_endpoint(
        ppb_checkpoint, "origin", checkpoint.origin);
  }
  photons_payload_add_ppb_window_proof(
      ppb_checkpoint, "60_sec", checkpoint.second_60);
  photons_payload_add_ppb_window_proof(
      ppb_checkpoint, "10_min", checkpoint.minute_10);
  photons_payload_add_ppb_window_proof(
      ppb_checkpoint, "60_min", checkpoint.minute_60);
  photons_payload_add_ppb_window_proof(
      ppb_checkpoint, "8_hour", checkpoint.hour_8);
  photons_payload_add_ppb_window_proof(
      ppb_checkpoint, "24_hour", checkpoint.hour_24);
  ppb_checkpoint.add("second_append_valid", checkpoint.second_append_valid);
  if (checkpoint.second_append_valid) {
    photons_payload_add_ppb_endpoint(
        ppb_checkpoint, "second_append", checkpoint.second_append);
  }
  ppb_checkpoint.add("minute_append_valid", checkpoint.minute_append_valid);
  if (checkpoint.minute_append_valid) {
    photons_payload_add_ppb_endpoint(
        ppb_checkpoint, "minute_append", checkpoint.minute_append);
  }
  stats.add_object("rolling_ppb_checkpoint", ppb_checkpoint);
  ppb_checkpoint.clear();

  instrument.add_object("stats", stats);
  stats.clear();


  Payload& recovery = g_photons_fragment_section;
  recovery.add("restored", f.recovery.restored);
  recovery.add("proof_pending", f.recovery.proof_pending);
  recovery.add("proof_advanced", f.recovery.proof_advanced);
  recovery.add("proof_committed", f.recovery.proof_committed);
  recovery.add("generation", f.recovery.generation);
  recovery.add("source_sequence", f.recovery.source_sequence);
  recovery.add("source_publish_count", f.recovery.source_publish_count);
  recovery.add("source_reset_count", f.recovery.source_reset_count);
  recovery.add("source_update_count", f.recovery.source_update_count);
  recovery.add("source_lap_count", f.recovery.source_lap_count);
  recovery.add("source_total_lap_gnss_ns",
               f.recovery.source_total_lap_gnss_ns);
  recovery.add("source_custody_lap_count",
               f.recovery.source_custody_lap_count);
  recovery.add("source_custody_total_lap_gnss_ns",
               f.recovery.source_custody_total_lap_gnss_ns);
  recovery.add("accepted_lap_delta", f.recovery.accepted_lap_delta);
  recovery.add("custody_lap_delta", f.recovery.custody_lap_delta);
  recovery.add("fresh_physical_ancestry",
               f.recovery.fresh_physical_ancestry);
  recovery.add("raw_lap_ring_restored",
               f.recovery.raw_lap_ring_restored);
  recovery.add("partial_lap_restored",
               f.recovery.partial_lap_restored);
  recovery.add("pending_seed_restored",
               f.recovery.pending_seed_restored);
  recovery.add("predictor_restored", f.recovery.predictor_restored);
  recovery.add("in_flight_train_restored",
               f.recovery.in_flight_train_restored);
  instrument.add_object("recovery", recovery);
  recovery.clear();

  Payload& interrupt = g_photons_fragment_section;
  interrupt.add("subscribed", f.interrupt_subscribed);
  interrupt.add("active", f.interrupt_active);
  interrupt.add("irq_count", f.interrupt_irq_count);
  interrupt.add("callback_count", f.interrupt_callback_count);
  interrupt.add("callback_missing_count",
                f.interrupt_callback_missing_count);
  interrupt.add("ancestry_baseline_valid",
                f.interrupt_ancestry_baseline_valid);
  interrupt.add("callback_missing_count_origin",
                f.interrupt_callback_missing_origin);
  interrupt.add("callback_missing_count_since_ancestry",
                f.interrupt_callback_missing_since_ancestry);
  interrupt.add("inactive_edge_count",
                f.interrupt_inactive_edge_count);
  interrupt.add("inactive_edge_count_origin",
                f.interrupt_inactive_edge_origin);
  interrupt.add("inactive_edge_count_since_ancestry",
                f.interrupt_inactive_edge_since_ancestry);
  interrupt.add("source_pin", f.interrupt_source_pin);
  interrupt.add("last_callback_wall_cycles",
                f.interrupt_last_callback_wall_cycles);
  interrupt.add("max_callback_wall_cycles",
                f.interrupt_max_callback_wall_cycles);
  interrupt.add("blocker_trace_count", f.interrupt_blocker_trace_count);
  interrupt.add("blocked_qtimer1_count", f.interrupt_blocked_qtimer1_count);
  interrupt.add("blocked_ocxo1_count", f.interrupt_blocked_ocxo1_count);
  interrupt.add("blocked_ocxo2_count", f.interrupt_blocked_ocxo2_count);
  interrupt.add("last_blocker_wall_cycles",
                f.interrupt_last_blocker_wall_cycles);
  interrupt.add("max_blocker_wall_cycles",
                f.interrupt_max_blocker_wall_cycles);
  interrupt.add("last_qtimer_pending_at_entry_mask",
                f.interrupt_last_qtimer_pending_at_entry_mask);
  interrupt.add("last_qtimer_pending_at_exit_mask",
                f.interrupt_last_qtimer_pending_at_exit_mask);
  instrument.add_object("interrupt", interrupt);
  interrupt.clear();

  root.add_object("photons", instrument);
  instrument.clear();

  if (f.campaign.present) {
    Payload& campaign = g_photons_fragment_section;
    campaign.add("schema", "LANTERN_FRAGMENT_V1");
    campaign.add("campaign", f.campaign.campaign);
    campaign.add("start_after_sequence", f.campaign.start_after_sequence);
    campaign.add("public_count", f.campaign.public_count);
    campaign.add("final", f.campaign.final);
    if (f.campaign.final) {
      campaign.add("stop_after_sequence", f.campaign.stop_after_sequence);
    }

    Payload& campaign_stats = g_photons_fragment_child;
    campaign_stats.add("lap_count", f.campaign.lap_count);
    campaign_stats.add("total_lap_gnss_ns", f.campaign.total_lap_gnss_ns);
    if (f.campaign.lap_count != 0ULL) {
      campaign_stats.add("mean_lap_ns",
                         toFixedDecimal(f.campaign.mean_lap_ns, 6));
      campaign_stats.add("race_count", f.campaign.lap_count);
      campaign_stats.add("mean_flight_ns",
                         toFixedDecimal(f.campaign.mean_lap_ns, 6));
      campaign_stats.add("sample_count", f.campaign.lap_count);
    }
    campaign.add_object("stats", campaign_stats);
    campaign_stats.clear();
    root.add_object("campaign", campaign);
    campaign.clear();
  }

  return root;
}


// The 1 Hz publication transaction runs from flash; race/ISR paths stay in ITCM.
static FLASHMEM void photons_fragment_tick(
    timepop_ctx_t* /*ctx*/,
    timepop_diag_t* /*diag*/,
    void* /*user_data*/) {

  // ENABLE/DISABLE is the subsystem boundary. A stale selected callback must
  // never resurrect publication after DISABLE.
  if (!g_photons_enabled) return;

  // Recovery establishes statistical ancestry before publication begins.
  if (!g_photons_recovery.publication_started) return;

  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::FRAGMENT);
  interrupt_photodiode_service_pending();

  // Request a producer-owned snapshot at fragment cadence. Reports use the
  // latest completed publication; neither caller copies the live histogram.
  (void)photons_histogram_snapshot_acquire();

  // Capture the projection anchor for this fragment and its validity check.
  photons_projection_anchor_refresh();

  photons_toy_capture_t capture{};
  if (!photons_toy_capture_snapshot(&capture)) __builtin_trap();

  interrupt_photodiode_diag_t interrupt_diag{};
  if (!interrupt_photodiode_snapshot(&interrupt_diag)) __builtin_trap();
  const photons_interrupt_ancestry_t interrupt_ancestry = g_interrupt_ancestry;
  if (!interrupt_ancestry.valid) __builtin_trap();
  const uint32_t interrupt_callback_missing_since_ancestry =
      interrupt_diag.callback_missing_count -
      interrupt_ancestry.callback_missing_origin;
  const uint32_t interrupt_inactive_edge_since_ancestry =
      interrupt_diag.inactive_edge_count -
      interrupt_ancestry.inactive_edge_origin;

  // This is a foreground batch boundary, not the scheduled CH2 event time.
  // Unsigned subtraction handles millis() rollover for ordinary batch spans.
  const uint32_t fragment_cut_ms = millis();
  // Keep every HIGH in a fragment at one requested delay. A phase change
  // discards only an outstanding old-phase witness, never the associated LAP.
  if (g_high_delay_ns != g_requested_high_delay_ns)
    photons_pd_out_finish_high(false);
  auto pd_out_batch = photons_pd_out_take_batch();
  pd_out_batch.high_delay_target_ns = g_high_delay_ns;
  g_high_delay_ns = g_requested_high_delay_ns;
  const uint32_t fragment_elapsed_ms = fragment_cut_ms - g_last_fragment_cut_ms;
  g_last_fragment_cut_ms = fragment_cut_ms;
  const photons_fragment_drain_result_t drain =
      photons_drain_race_batch(pd_out_batch);

  photons_projection_anchor_value_t current_anchor{};
  const bool current_anchor_snapshot_ok =
      photons_projection_anchor_snapshot(current_anchor);
  g_projection_state.anchor_cache_valid =
      current_anchor_snapshot_ok && current_anchor.valid;
  g_projection_state.anchor_pps_count = current_anchor.pps_count;
  g_projection_state.anchor_dwt_at_pps_vclock =
      current_anchor.dwt_at_pps_vclock;
  g_projection_state.anchor_dwt_cycles_per_second =
      current_anchor.dwt_cycles_per_second;

  const photons_race_runtime_t race = photons_race_runtime_snapshot();

  // Publication is the PHOTONS heartbeat; race production is an independent
  // lifecycle. Freeze that distinction into the immutable fragment so a zero-race
  // second is explicit testimony rather than ambiguous silence.
  const bool race_engine_active =
      race.active;

  // This complete foreground-owned value is the publication custody boundary.
  // Keep the large canonical object in a dedicated RAM2 build slot rather than
  // placing ~1.7 KiB on MSP. This callback is the slot's sole owner; it completes
  // the value before either the canonical snapshot or Payload serializer sees it.
  // From the first Payload mutation onward, the serializer may read only this
  // frozen value plus constants/pure formatting helpers.
  photons_fragment_snapshot_t& fragment = g_photons_fragment_build;
  fragment = photons_fragment_snapshot_t{};
  fragment.snapshot_ok = true;
  fragment.sequence = ++g_fragment_sequence;
  fragment.publish_count = g_publish_count + 1U;
  fragment.fragment_period_ns = PHOTONS_FRAGMENT_PERIOD_NS;
  fragment.fragment_elapsed_ms = fragment_elapsed_ms;
  fragment.publish_reject_count_before_fragment = g_publish_reject_count;

  fragment.edge_count_total = capture.edge_count;
  fragment.edges_this_fragment =
      capture.edge_count - g_last_published_edge_count;

  fragment.train_count = 0U;
  fragment.dead_lap_count = 0U;
  fragment.raw_lap_count = g_raw_cycles_state.completed_lap_count;
  fragment.projected_laps_this_fragment = drain.projected_laps;

  fragment.race_engine_active = race_engine_active;
  photons_race_snapshot_cadence_accounting(
      fragment, race, g_last_fragment_race_completed_count,
      g_last_fragment_race_attempt_count, g_last_fragment_race_missed_count);
  fragment.race_cadence_ns = g_photons_cadence_ns;
  fragment.race_requested_laps_per_second = g_photons_requested_laps_per_second;
  fragment.race_applied_laps_per_second = g_photons_applied_laps_per_second;
  fragment.race_cadence_hz = (uint32_t)(PHOTONS_NS_PER_SECOND / g_photons_cadence_ns);
  fragment.race_pulse_ns = g_photons_applied_pulse_ns;
  fragment.race_requested_pulse_ns = g_photons_requested_pulse_ns;
  fragment.race_pulse_ns_at_fragment_start = g_photons_fragment_pulse_start_ns;
  fragment.race_pulse_change_count_total = g_photons_pulse_change_count;
  fragment.race_pulse_changes_this_fragment =
      g_photons_pulse_change_count - g_last_fragment_pulse_change_count;
  // Advance even on a rejected publication, just like the actual batch cut.
  g_photons_fragment_pulse_start_ns = g_photons_applied_pulse_ns;
  g_last_fragment_pulse_change_count = g_photons_pulse_change_count;
  fragment.race_cadence_tick_count_total = race.cadence_tick_count;
  fragment.race_cadence_ticks_this_fragment = (uint32_t)(
      race.cadence_tick_count -
      g_last_fragment_race_cadence_tick_count);
  fragment.race_attempt_count_total = race.attempt_count;
  fragment.race_attempts_this_fragment = (uint32_t)(
      race.attempt_count - g_last_fragment_race_attempt_count);
  fragment.race_completed_count_total = race.completed_count;
  fragment.race_completed_this_fragment = (uint32_t)(
      race.completed_count - g_last_fragment_race_completed_count);
  fragment.race_missed_count_total = race.missed_count;
  fragment.race_missed_this_fragment = (uint32_t)(
      race.missed_count - g_last_fragment_race_missed_count);
  fragment.race_spurious_count_total = interrupt_diag.spurious_count;
  if (interrupt_diag.spurious_count < g_last_fragment_spurious_count) __builtin_trap();
  fragment.race_spurious_this_fragment =
      interrupt_diag.spurious_count - g_last_fragment_spurious_count;
  auto freeze_reason = [](uint64_t value, uint64_t previous,
                          uint64_t& total, uint64_t& delta) {
    if (value < previous) __builtin_trap();
    total = value;
    delta = value - previous;
  };
  freeze_reason(race.rejected_launch_timing_count,
      g_last_fragment_race_rejected_launch_timing_count,
      fragment.race_rejected_launch_timing_total,
      fragment.race_rejected_launch_timing_this_fragment);
  freeze_reason(race.missed_launch_timing_count,
      g_last_fragment_race_missed_launch_timing_count,
      fragment.race_missed_launch_timing_total,
      fragment.race_missed_launch_timing_this_fragment);
  if (race.rejected_launch_timing_count > race.completed_count ||
      race.missed_launch_timing_count > race.missed_count) __builtin_trap();
  freeze_reason(interrupt_diag.spurious_early_count, g_last_fragment_spurious_early_count,
      fragment.race_spurious_early_count_total, fragment.race_spurious_early_this_fragment);
  freeze_reason(interrupt_diag.spurious_duplicate_count, g_last_fragment_spurious_duplicate_count,
      fragment.race_spurious_duplicate_count_total, fragment.race_spurious_duplicate_this_fragment);
  freeze_reason(interrupt_diag.spurious_late_count, g_last_fragment_spurious_late_count,
      fragment.race_spurious_late_count_total, fragment.race_spurious_late_this_fragment);
  freeze_reason(interrupt_diag.spurious_unarmed_count, g_last_fragment_spurious_unarmed_count,
      fragment.race_spurious_unarmed_count_total, fragment.race_spurious_unarmed_this_fragment);
  if (fragment.race_spurious_count_total !=
      fragment.race_spurious_early_count_total + fragment.race_spurious_duplicate_count_total +
      fragment.race_spurious_late_count_total + fragment.race_spurious_unarmed_count_total)
    __builtin_trap();
  fragment.race_capture_min_ns = PHOTONS_RECEIVE_MIN_NS;
  fragment.race_capture_max_ns = PHOTONS_RECEIVE_MAX_NS;
  fragment.race_capture_min_cycles = g_photons_receive_window.minimum_cycles;
  fragment.race_capture_max_cycles =
      photons_receive_upper_cycles(g_photons_cadence_cycles - 1U);
  fragment.race_skipped_not_quiet_total =
      race.skipped_not_quiet_count;
  fragment.race_skipped_not_quiet_this_fragment = (uint32_t)(
      race.skipped_not_quiet_count -
      g_last_fragment_race_skipped_not_quiet_count);
  fragment.race_skipped_projection_total =
      race.skipped_projection_count;
  fragment.race_skipped_projection_this_fragment = (uint32_t)(
      race.skipped_projection_count -
      g_last_fragment_race_skipped_projection_count);
  fragment.race_invalid_endpoint_total =
      race.invalid_endpoint_count;
  fragment.race_invalid_endpoint_this_fragment = (uint32_t)(
      race.invalid_endpoint_count -
      g_last_fragment_race_invalid_endpoint_count);
  fragment.race_enqueue_failure_total = race.enqueue_failure_count;
  fragment.race_enqueue_failure_this_fragment = (uint32_t)(
      race.enqueue_failure_count -
      g_last_fragment_race_enqueue_failure_count);
  fragment.race_rejected_isr_delay_total = race.rejected_isr_delay_count;
  fragment.race_rejected_isr_delay_this_fragment = (uint32_t)(
      race.rejected_isr_delay_count -
      g_last_fragment_race_rejected_isr_delay_count);
  fragment.race_rejected_qtimer1_total = race.rejected_qtimer1_count;
  fragment.race_rejected_ocxo1_total = race.rejected_ocxo1_count;
  fragment.race_rejected_ocxo2_total = race.rejected_ocxo2_count;
  fragment.race_rejected_pps_total = race.rejected_pps_count;
  fragment.race_rejected_continuation_total = race.rejected_continuation_count;
  fragment.race_rejected_unknown_total = race.rejected_unknown_count;
  // Edge service owns coarse-reference rejects; the fragment owns core-tail
  // rejects. Combine their totals here without rewriting completion custody.
  fragment.race_rejected_excursion_total = race.rejected_excursion_count;
  photons_batch_add_checked(fragment.race_rejected_excursion_total,
                            g_photons_core.rejection_total);
  if (fragment.race_rejected_excursion_total <
      g_last_fragment_race_rejected_excursion_count ||
      fragment.race_rejected_excursion_total -
          g_last_fragment_race_rejected_excursion_count > UINT32_MAX)
    __builtin_trap();
  fragment.race_rejected_excursion_this_fragment = (uint32_t)(
      fragment.race_rejected_excursion_total -
      g_last_fragment_race_rejected_excursion_count);
  fragment.race_reference_valid = race.reference_valid;
  fragment.race_reference_cycles = race.reference_cycles;
  fragment.race_reference_gate_cycles = race.reference_gate_cycles;
  fragment.race_seed_count = race.seed_count;
  fragment.race_holdoff_ns = PHOTONS_RACE_HOLDOFF_NS;
  fragment.race_holdoff_cycles = race.holdoff_cycles;
  fragment.race_holdoff_edges_total = race.holdoff_edges;
  fragment.race_holdoff_launches_total = race.holdoff_launches;
  fragment.race_holdoff_last_cycles = race.holdoff_last_cycles;
  fragment.race_holdoff_min_cycles = race.holdoff_min_cycles;
  fragment.race_holdoff_max_cycles = race.holdoff_max_cycles;
  fragment.high1_mv = drain.high1_mv;
  fragment.race_flight_this_fragment = drain.flight;

  fragment.pd_out = pd_out_batch;
  fragment.nor14 = g_nor14;
  fragment.nor14.enabled = g_nor14_enabled;
  g_nor14 = photons_nor14_t{};
  fragment.envelope = g_photons_envelope.latest;
  fragment.core = g_photons_core.latest;
  g_pathology.early_miss = g_race_live.early_miss;
  g_pathology.pairs = g_race_live.pairs;
  fragment.pathology = g_pathology;
  pilot.cut(fragment.forensic, fragment.sequence, pf_requested);
  photodiode_forensics_enabled = pf_requested;
  g_pathology = {};
  race_freeze(fragment, fragment_cut_ms);

  fragment.raw_cycles = g_raw_cycles_state;
  fragment.projection = g_projection_state;
  fragment.science = g_photons_lap_science_state;
  // Materialize schema convenience counts only in the immutable publication
  // snapshot.  They are functions of the reason ledger, never mutable authority.
  photons_lap_science_materialize_derived_exclusion_counts(fragment.science);

  fragment.stats.reset_count = g_photons_stats_reset_count;
  fragment.stats.update_count = ++g_photons_stats_update_count;
  fragment.stats.lap_count = g_lap_time_welford.n;
  fragment.stats.total_lap_gnss_ns = g_total_lap_gnss_ns;
  fragment.stats.custody_lap_count = g_photons_custody_lap_count;
  fragment.stats.custody_total_lap_gnss_ns =
      g_photons_custody_total_lap_gnss_ns;
  fragment.stats.mean_lap_ns =
      (g_lap_time_welford.n != 0ULL)
          ? (Double)g_total_lap_gnss_ns /
                (Double)g_lap_time_welford.n
          : 0_D;
  fragment.stats.lap_time_welford =
      photons_welford_snapshot(g_lap_time_welford);
  fragment.stats.valid = g_lap_time_welford.n != 0ULL;

  // A lawful one-second cumulative endpoint may contain zero accepted laps.
  // A missing or inactive PHOTODIODE callback after the ancestry boundary
  // clears rolling history. The boot-lifetime counters remain visible.
  const bool ppb_endpoint_admitted =
      interrupt_callback_missing_since_ancestry == 0U &&
      interrupt_inactive_edge_since_ancestry == 0U;
  photons_ppb_windows_note_endpoint(
      fragment.stats.update_count,
      ppb_endpoint_admitted,
      fragment.stats.lap_count,
      fragment.stats.total_lap_gnss_ns);
  fragment.stats.lap_buckets = photons_ppb_buckets_snapshot();
  fragment.stats.rolling_ppb_current_sequence =
      g_photons_ppb_current_sequence;
  fragment.stats.rolling_ppb_endpoint_admitted =
      g_photons_ppb_endpoint_admitted;
  fragment.stats.rolling_ppb_interval_advanced =
      g_photons_ppb_interval_advanced;
  fragment.stats.rolling_ppb_checkpoint =
      photons_ppb_checkpoint_delta_snapshot();

  // Optional LANTERN campaign testimony is firmware-authored from the same
  // cumulative accepted-lap authority as TOTAL.  START/STOP never reset the
  // always-on instrument; they only select a recording-relative subtraction
  // origin, exactly like CLOCKS campaign offsets.
  fragment.campaign = photons_campaign_snapshot(fragment.sequence);

  fragment.recovery = photons_recovery_snapshot();

  fragment.interrupt_subscribed = interrupt_diag.subscribed;
  fragment.interrupt_active = interrupt_diag.active;
  fragment.interrupt_irq_count = interrupt_diag.irq_count;
  fragment.interrupt_callback_count = interrupt_diag.callback_count;
  fragment.interrupt_callback_missing_count =
      interrupt_diag.callback_missing_count;
  fragment.interrupt_ancestry_baseline_valid =
      interrupt_ancestry.valid;
  fragment.interrupt_callback_missing_origin =
      interrupt_ancestry.callback_missing_origin;
  fragment.interrupt_callback_missing_since_ancestry =
      interrupt_callback_missing_since_ancestry;
  fragment.interrupt_inactive_edge_count =
      interrupt_diag.inactive_edge_count;
  fragment.interrupt_inactive_edge_origin =
      interrupt_ancestry.inactive_edge_origin;
  fragment.interrupt_inactive_edge_since_ancestry =
      interrupt_inactive_edge_since_ancestry;
  fragment.interrupt_source_pin = interrupt_diag.source_pin;
  fragment.interrupt_last_callback_wall_cycles =
      interrupt_diag.last_callback_wall_cycles;
  fragment.interrupt_max_callback_wall_cycles =
      interrupt_diag.max_callback_wall_cycles;
  fragment.interrupt_blocker_trace_count = interrupt_diag.blocker_trace_count;
  fragment.interrupt_blocked_qtimer1_count = interrupt_diag.blocked_qtimer1_count;
  fragment.interrupt_blocked_ocxo1_count = interrupt_diag.blocked_ocxo1_count;
  fragment.interrupt_blocked_ocxo2_count = interrupt_diag.blocked_ocxo2_count;
  fragment.interrupt_last_blocker_wall_cycles =
      interrupt_diag.last_blocker_wall_cycles;
  fragment.interrupt_max_blocker_wall_cycles =
      interrupt_diag.max_blocker_wall_cycles;
  fragment.interrupt_last_qtimer_pending_at_entry_mask =
      interrupt_diag.last_qtimer_pending_at_entry_mask;
  fragment.interrupt_last_qtimer_pending_at_exit_mask =
      interrupt_diag.last_qtimer_pending_at_exit_mask;

  fragment.valid =
      fragment.stats.valid &&
      fragment.projection.anchor_cache_valid &&
      fragment.interrupt_ancestry_baseline_valid &&
      fragment.interrupt_callback_missing_since_ancestry == 0U &&
      fragment.interrupt_inactive_edge_since_ancestry == 0U;

  // Keep the historical toy snapshot alive only as a compatibility shell.
  photons_toy_fragment_t toy{};
  toy.sequence = fragment.sequence;
  toy.publish_count = fragment.publish_count;
  toy.edge_count_total = capture.edge_count;
  toy.edges_this_second = fragment.edges_this_fragment;
  toy.capture = capture;
  toy.interrupt_irq_count = interrupt_diag.irq_count;
  toy.interrupt_callback_count = interrupt_diag.callback_count;
  toy.interrupt_callback_missing_count =
      interrupt_diag.callback_missing_count;
  toy.interrupt_inactive_edge_count =
      interrupt_diag.inactive_edge_count;
  toy.interrupt_source_pin = interrupt_diag.source_pin;
  toy.interrupt_last_callback_wall_cycles =
      interrupt_diag.last_callback_wall_cycles;
  toy.interrupt_max_callback_wall_cycles =
      interrupt_diag.max_callback_wall_cycles;

  // Author both foreground snapshots before transport admission so REPORT can
  // show exactly what PHOTONS attempted to publish.
  photons_last_fragment_store(toy, fragment);
  g_last_published_edge_count = capture.edge_count;
  g_last_fragment_race_cadence_tick_count =
      fragment.race_cadence_tick_count_total;
  g_last_fragment_race_attempt_count = fragment.race_attempt_count_total;
  g_last_fragment_race_completed_count = fragment.race_completed_count_total;
  g_last_fragment_race_missed_count = fragment.race_missed_count_total;
  g_last_fragment_race_rejected_launch_timing_count = fragment.race_rejected_launch_timing_total;
  g_last_fragment_race_missed_launch_timing_count = fragment.race_missed_launch_timing_total;
  g_last_fragment_spurious_count = fragment.race_spurious_count_total;
  g_last_fragment_spurious_early_count = fragment.race_spurious_early_count_total;
  g_last_fragment_spurious_duplicate_count = fragment.race_spurious_duplicate_count_total;
  g_last_fragment_spurious_late_count = fragment.race_spurious_late_count_total;
  g_last_fragment_spurious_unarmed_count = fragment.race_spurious_unarmed_count_total;
  g_last_fragment_race_skipped_not_quiet_count =
      fragment.race_skipped_not_quiet_total;
  g_last_fragment_race_skipped_projection_count =
      fragment.race_skipped_projection_total;
  g_last_fragment_race_invalid_endpoint_count =
      fragment.race_invalid_endpoint_total;
  g_last_fragment_race_enqueue_failure_count =
      fragment.race_enqueue_failure_total;
  g_last_fragment_race_rejected_isr_delay_count =
      fragment.race_rejected_isr_delay_total;
  g_last_fragment_race_rejected_excursion_count =
      fragment.race_rejected_excursion_total;

  // Payload remains a renderer of this frozen value.  Keep the completed root
  // populated after publish: the next one-second root.clear() intentionally
  // remains an integrity canary for any out-of-band RAM2 mutation.
  Payload& payload = photons_fragment_payload(fragment);

  photons_fragment_root_snapshot_t root_before_publish{};
  photons_fragment_root_snapshot_capture(
      fragment.sequence, &root_before_publish);
  if (root_before_publish.guard_failure_mask != 0U) {
    photons_fragment_root_fail(
        photons_fragment_root_mismatch_stage_t::RENDER,
        fragment.sequence,
        photons_fragment_root_snapshot_t{},
        root_before_publish);
  }

  const bool published = publish("PHOTONS_FRAGMENT", payload);

  // publish() is a synchronous custody boundary: local fan-out may only borrow
  // the immutable value and transport must finish copying it into its own wire
  // allocation before returning.  Prove both the complete fixed byte store and
  // Payload's semantic contract before any post-publish PHOTONS mutation.
  photons_fragment_root_snapshot_t root_after_publish{};
  photons_fragment_root_verify_expected(
      photons_fragment_root_mismatch_stage_t::PUBLISH,
      fragment.sequence,
      root_before_publish,
      &root_after_publish);
  if (!payload.contract_valid()) {
    payload.clear();  // does not return when the preservation court is broken
  }

  if (published) {
    g_publish_count++;
    if (fragment.recovery.restored &&
        fragment.recovery.proof_pending &&
        fragment.recovery.proof_advanced &&
        !g_photons_recovery.proof_advanced_published) {
      g_photons_recovery.proof_sequence = fragment.sequence;
      g_photons_recovery.proof_update_count = fragment.stats.update_count;
      g_photons_recovery.proof_advanced_published = true;
    }
    photons_campaign_commit_after_publish(fragment);
    photons_stats_reset_commit_after_publish();
  } else {
    g_publish_reject_count++;
  }

  // FRAGMENT custody includes every post-publish lifecycle/statistics commit.
  // Prove those operations did not touch the completed root, then establish the
  // exact image that must remain immutable until next second's clear boundary.
  photons_fragment_root_snapshot_t root_at_release{};
  photons_fragment_root_verify_expected(
      photons_fragment_root_mismatch_stage_t::POST_PUBLISH,
      fragment.sequence,
      root_after_publish,
      &root_at_release);
  g_photons_fragment_root_quiescent = root_at_release;
  photons_memory_barrier();
}


static void photons_recovery_clear_physical_ancestry(void) {
  // Discard every observation that could have begun before the recovery
  // boundary.  Aggregate statistics are installed separately; none of these
  // boot-local physical facts may cross the outage.
  photons_memory_barrier();
  g_previous_fragment_mean_cycles_valid = false;
  g_previous_fragment_mean_cycles = 0_D;

  // g_photons_live is edge-service cumulative testimony. Recovery must never become
  // a second writer to its seqlock. Reclaim ancestry by draining foreground
  // custody and rebasing publication origins on a coherent live snapshot below.
  photons_race_prepare();
  g_projection_anchor_cache = photons_projection_anchor_cache_t{};
  photons_projection_anchor_refresh();

  interrupt_photodiode_diag_t interrupt_diag{};
  g_interrupt_ancestry = photons_interrupt_ancestry_t{};
  if (!interrupt_photodiode_snapshot(&interrupt_diag)) __builtin_trap();
  g_interrupt_ancestry.callback_missing_origin =
      interrupt_diag.callback_missing_count;
  g_interrupt_ancestry.inactive_edge_origin =
      interrupt_diag.inactive_edge_count;
  photons_memory_barrier();
  g_interrupt_ancestry.valid = true;

  photons_toy_capture_t capture{};
  if (!photons_toy_capture_snapshot(&capture)) __builtin_trap();
  g_last_published_edge_count = capture.edge_count;
  g_last_fragment_race_cadence_tick_count = 0ULL;
  g_last_fragment_race_attempt_count = 0ULL;
  g_last_fragment_race_completed_count = 0ULL;
  g_last_fragment_race_missed_count = 0ULL;
  g_last_fragment_race_rejected_launch_timing_count = 0ULL;
  g_last_fragment_race_missed_launch_timing_count = 0ULL;
  g_last_fragment_race_skipped_not_quiet_count = 0ULL;
  g_last_fragment_race_skipped_projection_count = 0ULL;
  g_last_fragment_race_invalid_endpoint_count = 0ULL;
  g_last_fragment_race_enqueue_failure_count = 0ULL;
  g_last_fragment_race_rejected_isr_delay_count = 0ULL;
  g_last_fragment_race_rejected_excursion_count = 0ULL;
  photons_last_fragment_reset();
}


static void photons_start_fragment_publisher(void) {
  if (!g_photons_enabled ||
      g_photons_recovery.publication_started ||
      g_fragment_timer != TIMEPOP_INVALID_HANDLE ||
      !g_photons_ppb_previous_endpoint_valid ||
      !g_interrupt_started ||
      !g_interrupt_ancestry.valid ||
      g_photons_race_foreground.active) {
    __builtin_trap();
  }

  // Rebase on every publisher start so disabled/recovery time is not charged
  // to the first batch. Rejected publications still advance the batch boundary.
  g_last_fragment_cut_ms = millis();
  g_photons_fragment_pulse_start_ns = g_photons_applied_pulse_ns;
  g_last_fragment_pulse_change_count = g_photons_pulse_change_count;
  photons_pd_out_rebase();
  g_fragment_timer = timepop_arm_recurring_service(
      PHOTONS_FRAGMENT_PERIOD_NS,
      photons_fragment_tick,
      nullptr,
      "PHOTONS_FRAGMENT");
  if (g_fragment_timer == TIMEPOP_INVALID_HANDLE) __builtin_trap();

  // Recovery starts measurement/publication. Laser cadence is already running
  // unless the operator stopped it; recovery must preserve that choice.
  g_photons_recovery.publication_started = true;
  photons_race_start_autonomous();
}


// ============================================================================
// Initialization
// ============================================================================

static FLASHMEM void photons_enable_acquisition(void) {
  if (!g_initialized || !g_subscription_ok) __builtin_trap();
  photons_laser_mod_idle();
  g_pulse_armed_sequence = 0U;
  photons_memory_barrier();

  if (!interrupt_start(interrupt_subscriber_kind_t::PHOTODIODE)) {
    __builtin_trap();
  }
  interrupt_photodiode_diag_t interrupt_diag{};
  if (!interrupt_photodiode_snapshot(&interrupt_diag) ||
      !interrupt_diag.subscribed || !interrupt_diag.active) {
    __builtin_trap();
  }
  g_interrupt_started = true;

  // Boot and ENABLE admit physical acquisition. The Pi recovery court alone
  // may start the 1 Hz publisher and statistical lineage.
  g_photons_enabled = true;
  photons_memory_barrier();
  photons_projection_anchor_refresh();
  photons_cadence_start();
}

FLASHMEM void process_photons_init(void) {
  if (g_initialized) return;

  // Initialization runs before PHOTONS publishes any foreground work. Establish
  // the one foreground mutation domain explicitly before the ISR subscription
  // becomes live.
  __atomic_store_n(&g_photons_foreground_owner,
                   (uint32_t)photons_foreground_owner_t::NONE,
                   __ATOMIC_RELEASE);
  photons_fragment_root_initialize_runtime();
  photons_histogram_initialize_handoffs();

  // This is the initialization of edge-service live capture and it
  // occurs before the PHOTODIODE subscription exists. Step 2 deliberately binds
  // the callback before activating the detector at the end of initialization.
  // Once activated, only the detector callback may mutate g_photons_live.
  g_photons_live = photons_live_state_t{};
  g_last_fragment_generation = 0U;
  g_last_fragment_spurious_count = 0ULL;
  g_last_fragment_spurious_early_count = 0ULL;
  g_last_fragment_spurious_duplicate_count = 0ULL;
  g_last_fragment_spurious_late_count = 0ULL;
  g_last_fragment_spurious_unarmed_count = 0ULL;
  photons_receive_window_initialize();
  photons_last_fragment_reset();
  g_photons_fragment_build = photons_fragment_snapshot_t{};
  g_photons_report_snapshot = photons_fragment_snapshot_t{};
  g_fragment_sequence = 0U;
  g_publish_count = 0U;
  g_publish_reject_count = 0U;
  g_last_published_edge_count = 0U;
  g_last_fragment_race_cadence_tick_count = 0ULL;
  g_last_fragment_race_attempt_count = 0ULL;
  g_last_fragment_race_completed_count = 0ULL;
  g_last_fragment_race_missed_count = 0ULL;
  g_last_fragment_race_rejected_launch_timing_count = 0ULL;
  g_last_fragment_race_missed_launch_timing_count = 0ULL;
  g_last_fragment_race_skipped_not_quiet_count = 0ULL;
  g_last_fragment_race_skipped_projection_count = 0ULL;
  g_last_fragment_race_invalid_endpoint_count = 0ULL;
  g_last_fragment_race_enqueue_failure_count = 0ULL;
  g_last_fragment_race_rejected_isr_delay_count = 0ULL;
  g_last_fragment_race_rejected_excursion_count = 0ULL;

  // Establish cross-context mailboxes before the PHOTODIODE subscription exists.
  // Subscription alone does not make the detector callback live. After boot
  // activation, only the detector callback may mutate receive mailbox
  // contents; foreground owns only the arm/launch side of each handoff.
  g_pulse_armed_sequence = 0U;
  g_pulse_sequence = 0U;
  g_last_pulse_launch = photons_pulse_launch_state_t{};
  g_last_pulse_receive.generation = 0U;
  g_last_pulse_receive.value = photons_pulse_receive_value_t{};

  g_interrupt_ancestry = photons_interrupt_ancestry_t{};
  g_fragment_timer = TIMEPOP_INVALID_HANDLE;
  g_photons_recovery_protocol = photons_recovery_protocol_t{};
  g_photons_recovery = photons_recovery_runtime_t{};
  g_photons_campaign_state = photons_campaign_state_t::STOPPED;
  g_photons_campaign_name[0] = '\0';
  g_photons_campaign_origin_lap_count = 0ULL;
  g_photons_campaign_origin_total_lap_gnss_ns = 0ULL;
  g_photons_campaign_start_after_sequence = 0U;
  g_photons_campaign_public_count = 0U;
  g_photons_campaign_start_request_count = 0U;
  g_photons_campaign_start_commit_count = 0U;
  g_photons_campaign_stop_request_count = 0U;
  g_photons_campaign_stop_commit_count = 0U;
  g_photons_flash_cut_campaign_name[0] = '\0';
  g_photons_flash_cut_request_count = 0U;
  g_photons_flash_cut_commit_count = 0U;
  g_photons_flash_cut_reject_count = 0U;

  g_projection_anchor_cache = photons_projection_anchor_cache_t{};
  g_raw_cycles_state = photons_fragment_raw_cycles_snapshot_t{};
  g_projection_state = photons_fragment_projection_snapshot_t{};
  g_photons_lap_science_state = photons_lap_science_snapshot_t{};
  photons_welford_reset(g_lap_time_welford);
  photons_welford_reset(g_accepted_raw_cycles_welford);
  photons_welford_reset(g_excluded_raw_cycles_welford);
  photons_welford_reset(g_excluded_lap_time_welford);
  g_total_lap_gnss_ns = 0ULL;
  g_photons_stats_reset_count = 0U;
  g_photons_stats_reset_pending = false;
  g_photons_stats_reset_request_count = 0U;
  g_photons_stats_reset_commit_count = 0U;
  g_photons_custody_lap_count = 0ULL;
  g_photons_custody_total_lap_gnss_ns = 0ULL;
  g_photons_stats_update_count = 0U;
  photons_ppb_windows_clear_history();
  g_previous_fragment_mean_cycles_valid = false;
  g_previous_fragment_mean_cycles = 0_D;

  photons_race_prepare();
  photons_laser_initialize_hardware();
  analogReadResolution(12);
  photons_pd_out_init();
  g_nor14_enabled = F_CPU_ACTUAL == DWT_EXPECTED_PER_PPS;

  interrupt_photodiode_subscription_t subscription{};
  subscription.on_edge = photons_on_photodiode_edge;
  subscription.user_data = nullptr;

  g_subscription_ok = interrupt_photodiode_subscribe(subscription);
  // Finish initialization before admitting physical acquisition below.
  g_interrupt_started = false;
  g_photons_enabled = false;

  // Register the cadence service before boot admission; later ENABLE reuses it.
  timepop_register_foreground_service(
      photons_cadence_ready, photons_cadence_service, nullptr);
  g_initialized = true;
  photons_enable_acquisition();
}

// ============================================================================
// Commands
// ============================================================================

static bool photons_recovery_get_u32(const Payload& args,
                                     const char* key,
                                     uint32_t& out) {
  return args.has(key) && args.tryGetUInt(key, out);
}


static bool photons_recovery_get_u64(const Payload& args,
                                     const char* key,
                                     uint64_t& out) {
  return args.has(key) && args.tryGetUInt64(key, out);
}


static FLASHMEM void photons_ppb_export_add_endpoint(
    Payload& p,
    const char* prefix,
    const photons_ppb_endpoint_t& endpoint) {
  char key[80];
  snprintf(key, sizeof(key), "%s_sequence", prefix);
  p.add(key, endpoint.sequence);
  snprintf(key, sizeof(key), "%s_lap_count", prefix);
  p.add(key, endpoint.lap_count);
  snprintf(key, sizeof(key), "%s_total_lap_gnss_ns", prefix);
  p.add(key, endpoint.total_lap_gnss_ns);
}


static bool photons_ppb_export_live_ready(void) {
  return g_photons_recovery.publication_started &&
         !g_photons_recovery_protocol.active &&
         g_photons_ppb_endpoint_admitted &&
         g_photons_ppb_previous_endpoint_valid &&
         g_photons_ppb_current_sequence != 0U &&
         g_photons_ppb_current_sequence == g_photons_stats_update_count &&
         g_photons_ppb_previous_endpoint.sequence ==
             g_photons_ppb_current_sequence &&
         g_photons_ppb_seconds_count != 0U &&
         g_photons_ppb_minutes_count != 0U;
}


static FLASHMEM Payload cmd_ppb_export_meta(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!photons_ppb_export_live_ready()) {
    Payload err;
    err.add("status", "ppb_export_snapshot_unavailable");
    err.add("error", "live PHOTONS Better-Buckets custody is unavailable");
    err.add("publication_started", g_photons_recovery.publication_started);
    err.add("staging_active", g_photons_recovery_protocol.active);
    err.add("endpoint_admitted", g_photons_ppb_endpoint_admitted);
    return err;
  }

  const photons_ppb_endpoint_t current = g_photons_ppb_previous_endpoint;
  const photons_ppb_endpoint_t origin{};
  Payload p;
  p.add("lap_semantics", "MEAN_LAP_NS_V1");
  p.add("status", "ppb_export_ready");
  p.add("schema", "PHOTONS_PPB_FULL_RING_EXPORT_V1");
  p.add("read_only", true);
  p.add("reset_count", g_photons_stats_reset_count);
  p.add("update_count", g_photons_stats_update_count);
  p.add("current_sequence", g_photons_ppb_current_sequence);
  p.add("second_count", g_photons_ppb_seconds_count);
  p.add("minute_count", g_photons_ppb_minutes_count);
  p.add("second_oldest_sequence", photons_ppb_ring_oldest_sequence(
      g_photons_ppb_seconds, g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count));
  p.add("second_newest_sequence", photons_ppb_ring_newest_sequence(
      g_photons_ppb_seconds, g_photons_ppb_seconds_head,
      g_photons_ppb_seconds_count));
  p.add("minute_oldest_sequence", photons_ppb_ring_oldest_sequence(
      g_photons_ppb_minutes, g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count));
  p.add("minute_newest_sequence", photons_ppb_ring_newest_sequence(
      g_photons_ppb_minutes, g_photons_ppb_minutes_head,
      g_photons_ppb_minutes_count));
  p.add("last_minute_key", g_photons_ppb_last_minute_key);
  p.add("origin_valid", true);
  p.add("chunk_max_endpoints", PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS);
  photons_ppb_export_add_endpoint(p, "current", current);
  photons_ppb_export_add_endpoint(p, "origin", origin);
  return p;
}


static FLASHMEM Payload cmd_ppb_export_chunk(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  uint32_t reset_count = 0U;
  uint32_t before_sequence = 0U;
  uint32_t count = 0U;
  const char* history = args.getString("history");
  const bool seconds = history && !strcmp(history, "SECOND");
  const bool minutes = history && !strcmp(history, "MINUTE");

  if ((!seconds && !minutes) ||
      !photons_recovery_get_u32(args, "reset_count", reset_count) ||
      !photons_recovery_get_u32(args, "before_sequence", before_sequence) ||
      !photons_recovery_get_u32(args, "count", count) ||
      count == 0U || count > PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS) {
    Payload err;
    err.add("status", "ppb_export_chunk_rejected_contract");
    err.add("error", "invalid PHOTONS Better-Buckets export request");
    return err;
  }

  if (!photons_ppb_export_live_ready()) {
    Payload err;
    err.add("status", "ppb_export_chunk_rejected_unavailable");
    err.add("error", "live PHOTONS Better-Buckets custody is unavailable");
    return err;
  }
  if (reset_count != g_photons_stats_reset_count) {
    Payload err;
    err.add("status", "ppb_export_chunk_rejected_reset");
    err.add("error", "PHOTONS Better-Buckets reset identity changed");
    err.add("requested_reset_count", reset_count);
    err.add("observed_reset_count", g_photons_stats_reset_count);
    return err;
  }

  photons_ppb_endpoint_t endpoints[PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS]{};
  const uint32_t returned = seconds
      ? photons_ppb_ring_export_chunk(
            g_photons_ppb_seconds, g_photons_ppb_seconds_head,
            g_photons_ppb_seconds_count, before_sequence, endpoints, count)
      : photons_ppb_ring_export_chunk(
            g_photons_ppb_minutes, g_photons_ppb_minutes_head,
            g_photons_ppb_minutes_count, before_sequence, endpoints, count);

  Payload p;
  p.add("status", "ppb_export_chunk");
  p.add("schema", "PHOTONS_PPB_FULL_RING_EXPORT_V1");
  p.add("history", history);
  p.add("reset_count", reset_count);
  p.add("before_sequence", before_sequence);
  p.add("count", returned);
  for (uint32_t i = 0U; i < returned; ++i) {
    char prefix[16];
    snprintf(prefix, sizeof(prefix), "e%lu", (unsigned long)i);
    photons_ppb_export_add_endpoint(p, prefix, endpoints[i]);
  }
  return p;
}


static bool photons_recovery_get_bool(const Payload& args,
                                      const char* key,
                                      bool& out) {
  return args.has(key) && args.tryGetBool(key, out);
}


static bool photons_recovery_get_double(const Payload& args,
                                        const char* key,
                                        Double& out) {
  if (!args.has(key)) return false;
  const char* text = args.getString(key);
  if (!text || !*text) return false;
  return Double::tryParse(text, out);
}


static bool photons_recovery_get_welford(const Payload& args,
                                         const char* prefix,
                                         photons_welford_state_t& out) {
  char key[80];
  uint64_t n = 0ULL;
  Double mean = 0_D;
  Double m2 = 0_D;
  Double min_val = 0_D;
  Double max_val = 0_D;

  snprintf(key, sizeof(key), "%s_n", prefix);
  if (!photons_recovery_get_u64(args, key, n)) return false;
  snprintf(key, sizeof(key), "%s_mean", prefix);
  if (!photons_recovery_get_double(args, key, mean)) return false;
  snprintf(key, sizeof(key), "%s_m2", prefix);
  if (!photons_recovery_get_double(args, key, m2)) return false;
  snprintf(key, sizeof(key), "%s_min", prefix);
  if (!photons_recovery_get_double(args, key, min_val)) return false;
  snprintf(key, sizeof(key), "%s_max", prefix);
  if (!photons_recovery_get_double(args, key, max_val)) return false;

  if (n == 0ULL) {
    photons_welford_reset(out);
    return mean == 0_D && m2 == 0_D && min_val == 0_D && max_val == 0_D;
  }
  if (m2 < 0_D || min_val > max_val || mean < min_val || mean > max_val) {
    return false;
  }

  out.n = n;
  out.mean = mean;
  out.m2 = m2;
  out.min_val = min_val;
  out.max_val = max_val;
  return true;
}


static Payload photons_recovery_reject(const char* status,
                                       const char* error) {
  g_photons_recovery.reject_count++;
  Payload p;
  p.add("status", status ? status : "recovery_rejected");
  p.add("error", error ? error : "recovery command rejected");
  p.add("enabled", g_photons_enabled);
  p.add("publication_started", g_photons_recovery.publication_started);
  p.add("staging_active", g_photons_recovery_protocol.active);
  p.add("generation", g_photons_recovery.generation);
  return p;
}


static Payload photons_disabled_reject(const char* command) {
  Payload p;
  p.add("status", "subsystem_disabled");
  p.add("error", "PHOTONS is DISABLED; issue ENABLE first");
  p.add("command", command ? command : "");
  p.add("enabled", false);
  p.add("publication_started", false);
  p.add("race_engine_active", false);
  return p;
}


static FLASHMEM Payload cmd_recovery_begin(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_photons_enabled) return photons_disabled_reject("RECOVERY_BEGIN");
  if (g_photons_recovery.publication_started) {
    return photons_recovery_reject(
        "recovery_begin_rejected_live",
        "PHOTONS publication is already live; use live reattachment");
  }
  if (g_photons_recovery_protocol.active) {
    return photons_recovery_reject(
        "recovery_begin_rejected_staging_active",
        "a recovery transaction is already staged");
  }

  uint32_t version = 0U;
  uint32_t generation = 0U;
  uint32_t second_count = 0U;
  uint32_t minute_count = 0U;
  if (!photons_recovery_get_u32(args, "restore_schema_version", version) ||
      version != PHOTONS_RECOVERY_SCHEMA_VERSION ||
      !photons_recovery_get_u32(args, "generation", generation) ||
      generation == 0U ||
      !photons_recovery_get_u32(args, "second_count", second_count) ||
      second_count == 0U ||
      second_count > PHOTONS_PPB_SECOND_CAPACITY ||
      !photons_recovery_get_u32(args, "minute_count", minute_count) ||
      minute_count == 0U ||
      minute_count > PHOTONS_PPB_MINUTE_CAPACITY) {
    return photons_recovery_reject(
        "recovery_begin_rejected_contract",
        "invalid recovery schema, generation, or history counts");
  }

  photons_recovery_protocol_clear(true);
  g_photons_recovery_protocol.active = true;
  g_photons_recovery_protocol.generation = generation;
  g_photons_recovery_protocol.expected_second_count = second_count;
  g_photons_recovery_protocol.expected_minute_count = minute_count;
  g_photons_recovery.begin_count++;

  Payload p;
  p.add("status", "recovery_staging");
  p.add("restore_schema_version", PHOTONS_RECOVERY_SCHEMA_VERSION);
  p.add("generation", generation);
  p.add("second_count", second_count);
  p.add("minute_count", minute_count);
  p.add("publication_started", false);
  return p;
}


static bool photons_recovery_endpoint_follows(
    bool minute_history,
    const photons_ppb_endpoint_t& previous,
    bool previous_valid,
    uint32_t accepted_count,
    const photons_ppb_endpoint_t& endpoint) {
  if (!photons_ppb_endpoint_population_consistent(endpoint)) return false;
  if (endpoint.sequence == 0U) {
    return accepted_count == 0U && endpoint.lap_count == 0ULL;
  }
  if (!previous_valid) return true;
  if (endpoint.sequence <= previous.sequence ||
      endpoint.lap_count < previous.lap_count ||
      endpoint.total_lap_gnss_ns < previous.total_lap_gnss_ns) {
    return false;
  }
  return !minute_history ||
      photons_ppb_minute_key(endpoint.sequence) >
          photons_ppb_minute_key(previous.sequence);
}


static FLASHMEM Payload cmd_recovery_chunk(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  photons_recovery_protocol_t& protocol = g_photons_recovery_protocol;
  if (!protocol.active || g_photons_recovery.publication_started) {
    return photons_recovery_reject(
        "recovery_chunk_rejected_not_staging",
        "RECOVERY_BEGIN must own a held transaction");
  }

  uint32_t generation = 0U;
  uint32_t count = 0U;
  const char* history = args.getString("history");
  const bool minute_history = history && !strcmp(history, "MINUTE");
  const bool second_history = history && !strcmp(history, "SECOND");
  if ((!minute_history && !second_history) ||
      !photons_recovery_get_u32(args, "generation", generation) ||
      generation != protocol.generation ||
      !photons_recovery_get_u32(args, "count", count) ||
      count == 0U || count > PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS) {
    return photons_recovery_reject(
        "recovery_chunk_rejected_contract",
        "invalid history, generation, or chunk count");
  }

  const uint32_t accepted_before = minute_history
      ? protocol.accepted_minute_count
      : protocol.accepted_second_count;
  const uint32_t expected = minute_history
      ? protocol.expected_minute_count
      : protocol.expected_second_count;
  if (accepted_before + count > expected) {
    return photons_recovery_reject(
        "recovery_chunk_rejected_overflow",
        "chunk exceeds the declared history count");
  }

  photons_ppb_endpoint_t endpoints[PHOTONS_RECOVERY_CHUNK_MAX_ENDPOINTS]{};
  photons_ppb_endpoint_t previous = minute_history
      ? protocol.previous_minute
      : protocol.previous_second;
  bool previous_valid = minute_history
      ? protocol.previous_minute_valid
      : protocol.previous_second_valid;

  for (uint32_t i = 0U; i < count; i++) {
    char key[64];
    snprintf(key, sizeof(key), "e%u_sequence", (unsigned int)i);
    if (!photons_recovery_get_u32(args, key, endpoints[i].sequence)) {
      return photons_recovery_reject(
          "recovery_chunk_rejected_endpoint",
          "endpoint sequence is missing or malformed");
    }
    snprintf(key, sizeof(key), "e%u_lap_count", (unsigned int)i);
    if (!photons_recovery_get_u64(args, key, endpoints[i].lap_count)) {
      return photons_recovery_reject(
          "recovery_chunk_rejected_endpoint",
          "endpoint lap_count is missing or malformed");
    }
    snprintf(key, sizeof(key), "e%u_total_lap_gnss_ns", (unsigned int)i);
    if (!photons_recovery_get_u64(
            args, key, endpoints[i].total_lap_gnss_ns)) {
      return photons_recovery_reject(
          "recovery_chunk_rejected_endpoint",
          "endpoint total_lap_gnss_ns is missing or malformed");
    }
    if (!photons_recovery_endpoint_follows(
            minute_history,
            previous,
            previous_valid,
            accepted_before + i,
            endpoints[i])) {
      Payload rejected = photons_recovery_reject(
          "recovery_chunk_rejected_chronology",
          "endpoint chronology or cumulative population is invalid");
      rejected.add("history", minute_history ? "MINUTE" : "SECOND");
      rejected.add("staging_generation", protocol.generation);
      rejected.add("chunk_index", i);
      rejected.add("accepted_before", accepted_before);
      rejected.add("endpoint_sequence", endpoints[i].sequence);
      rejected.add("endpoint_lap_count", endpoints[i].lap_count);
      rejected.add("endpoint_total_lap_gnss_ns",
                   endpoints[i].total_lap_gnss_ns);
      rejected.add("previous_valid", previous_valid);
      if (previous_valid) {
        rejected.add("previous_sequence", previous.sequence);
        rejected.add("previous_lap_count", previous.lap_count);
        rejected.add("previous_total_lap_gnss_ns",
                     previous.total_lap_gnss_ns);
      }
      return rejected;
    }
    previous = endpoints[i];
    previous_valid = true;
  }

  for (uint32_t i = 0U; i < count; i++) {
    if (!photons_recovery_stage_endpoint(minute_history, endpoints[i])) {
      __builtin_trap();
    }
  }
  g_photons_recovery.chunk_count++;

  Payload p;
  p.add("status", "recovery_chunk_accepted");
  p.add("generation", generation);
  p.add("history", minute_history ? "MINUTE" : "SECOND");
  p.add("chunk_count", count);
  p.add("second_accepted", protocol.accepted_second_count);
  p.add("second_expected", protocol.expected_second_count);
  p.add("minute_accepted", protocol.accepted_minute_count);
  p.add("minute_expected", protocol.expected_minute_count);
  return p;
}


static FLASHMEM Payload cmd_recovery_abort(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (g_photons_recovery.publication_started) {
    return photons_recovery_reject(
        "recovery_abort_rejected_live",
        "live PHOTONS state cannot be aborted");
  }
  photons_recovery_protocol_clear(true);
  g_photons_recovery.abort_count++;
  Payload p;
  p.add("status", "recovery_aborted");
  p.add("publication_started", false);
  return p;
}


static void photons_recovery_install_science_state(
    uint64_t accepted_count,
    uint64_t excluded_count,
    uint64_t projection_invalid,
    uint64_t seed_disagreement,
    uint64_t raw_cycle_excursion,
    uint64_t isr_delay,
    const photons_welford_state_t& accepted_projected,
    const photons_welford_state_t& accepted_raw,
    const photons_welford_state_t& excluded_raw,
    const photons_welford_state_t& excluded_projected) {
  photons_lap_science_reason_counts_snapshot_t recovery_reasons{};
  recovery_reasons.projection_invalid = projection_invalid;
  recovery_reasons.seed_disagreement = seed_disagreement;
  recovery_reasons.raw_cycle_excursion = raw_cycle_excursion;
  recovery_reasons.isr_delay = isr_delay;
  const uint64_t derived_excluded_count =
      photons_lap_science_excluded_count_from_reasons(recovery_reasons);
  if (excluded_count != derived_excluded_count ||
      excluded_raw.n != derived_excluded_count ||
      excluded_projected.n > derived_excluded_count ||
      UINT64_MAX - accepted_count < derived_excluded_count) {
    __builtin_trap();
  }
  const uint64_t candidate_count =
      accepted_count + derived_excluded_count;

  g_raw_cycles_state = photons_fragment_raw_cycles_snapshot_t{};
  g_raw_cycles_state.valid = candidate_count != 0ULL;
  g_raw_cycles_state.completed_lap_count = candidate_count;

  // Restore the same projection custody used by the autonomous race path:
  // raw exclusions contributed candidates, but never projection attempts.
  const uint64_t preprojection_exclusions =
      seed_disagreement + raw_cycle_excursion + isr_delay;
  g_projection_state = photons_fragment_projection_snapshot_t{};
  g_projection_state.attempt_count = candidate_count - preprojection_exclusions;
  g_projection_state.reject_count = projection_invalid;
  g_projection_state.success_count =
      g_projection_state.attempt_count - projection_invalid;

  g_photons_lap_science_state = photons_lap_science_snapshot_t{};
  g_photons_lap_science_state.valid = candidate_count != 0ULL;
  g_photons_lap_science_state.candidate_count = candidate_count;
  g_photons_lap_science_state.accepted.count = accepted_count;
  // excluded_count is recovery testimony only.  The installed producer derives
  // its aggregate exclusion population from the four reason counters below.
  g_photons_lap_science_state.exclusion_reasons.projection_invalid =
      projection_invalid;
  g_photons_lap_science_state.exclusion_reasons.seed_disagreement =
      seed_disagreement;
  g_photons_lap_science_state.exclusion_reasons.raw_cycle_excursion =
      raw_cycle_excursion;
  g_photons_lap_science_state.exclusion_reasons.isr_delay =
      isr_delay;
  g_photons_lap_science_state.accepted.raw_cycles =
      photons_welford_snapshot(accepted_raw);
  g_photons_lap_science_state.accepted.projected_lap_ns =
      photons_welford_snapshot(accepted_projected);
  g_photons_lap_science_state.excluded.raw_cycles =
      photons_welford_snapshot(excluded_raw);
  g_photons_lap_science_state.excluded.projected_lap_ns =
      photons_welford_snapshot(excluded_projected);

  // RECOVERY_COMMIT already proved excluded_count == sum(reasons).  Prove the
  // installed state again from its sole authority and independent raw-Welford N;
  // do not install the redundant aggregate as producer state.
  photons_lap_science_validate_exclusion_ledger(
      g_photons_lap_science_state);
}


// Commissioning may shorten live pulses. Do not release a QFI4 recovery
// while that override is active or waiting at the next cadence boundary.
static bool photons_recovery_acquisition_matches(const Payload& args) {
  uint32_t acquisition_id = 0U;
  return args.tryGetUInt("acquisition_id", acquisition_id) &&
      acquisition_id == PHOTONS_ACQUISITION_ID &&
      g_photons_requested_pulse_ns == PHOTONS_RACE_PULSE_NS &&
      g_photons_applied_pulse_ns == PHOTONS_RACE_PULSE_NS;
}

static FLASHMEM Payload cmd_recovery_commit(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_photons_enabled) return photons_disabled_reject("RECOVERY_COMMIT");
  if (!photons_recovery_acquisition_matches(args)) {
    return photons_recovery_reject("acquisition_mismatch",
        "PHOTONS recovery requires QFI4 and a 4000 ns pulse");
  }

  photons_recovery_protocol_t& protocol = g_photons_recovery_protocol;
  if (!protocol.active || g_photons_recovery.publication_started) {
    return photons_recovery_reject(
        "recovery_commit_rejected_not_staging",
        "RECOVERY_BEGIN must own a complete held transaction");
  }
  if (!g_interrupt_started) {
    return photons_recovery_reject(
        "recovery_commit_rejected_detector_inactive",
        "PHOTODIODE must be explicitly activated before publication");
  }
  if (protocol.accepted_second_count != protocol.expected_second_count ||
      protocol.accepted_minute_count != protocol.expected_minute_count ||
      !protocol.previous_second_valid || !protocol.previous_minute_valid) {
    return photons_recovery_reject(
        "recovery_commit_rejected_history_incomplete",
        "declared Better-Buckets history is incomplete");
  }

  uint32_t version = 0U;
  uint32_t generation = 0U;
  uint32_t source_sequence = 0U;
  uint32_t source_publish_count = 0U;
  uint32_t source_reset_count = 0U;
  uint32_t source_update_count = 0U;
  uint64_t stats_lap_count = 0ULL;
  uint64_t stats_total_ns = 0ULL;
  uint64_t custody_lap_count = 0ULL;
  uint64_t custody_total_ns = 0ULL;
  uint64_t accepted_count = 0ULL;
  uint64_t excluded_count = 0ULL;
  uint64_t projection_invalid = 0ULL;
  uint64_t seed_disagreement = 0ULL;
  uint64_t raw_cycle_excursion = 0ULL;
  uint64_t isr_delay = 0ULL;
  uint32_t dropped_pending_seed_count = 0U;
  bool campaign_active = false;

  photons_welford_state_t accepted_projected{};
  photons_welford_state_t accepted_raw{};
  photons_welford_state_t excluded_raw{};
  photons_welford_state_t excluded_projected{};

  const bool scalar_ok =
      photons_recovery_get_u32(args, "restore_schema_version", version) &&
      version == PHOTONS_RECOVERY_SCHEMA_VERSION &&
      photons_recovery_get_u32(args, "generation", generation) &&
      generation == protocol.generation &&
      photons_recovery_get_u32(args, "source_sequence", source_sequence) &&
      source_sequence != 0U &&
      photons_recovery_get_u32(
          args, "source_publish_count", source_publish_count) &&
      source_publish_count != 0U &&
      photons_recovery_get_u32(
          args, "source_reset_count", source_reset_count) &&
      photons_recovery_get_u32(
          args, "source_update_count", source_update_count) &&
      source_update_count != 0U &&
      photons_recovery_get_u64(args, "stats_lap_count", stats_lap_count) &&
      photons_recovery_get_u64(
          args, "stats_total_lap_gnss_ns", stats_total_ns) &&
      photons_recovery_get_u64(
          args, "custody_lap_count", custody_lap_count) &&
      photons_recovery_get_u64(
          args, "custody_total_lap_gnss_ns", custody_total_ns) &&
      photons_recovery_get_u64(args, "accepted_count", accepted_count) &&
      photons_recovery_get_u64(args, "excluded_count", excluded_count) &&
      photons_recovery_get_u64(
          args, "projection_invalid", projection_invalid) &&
      photons_recovery_get_u64(
          args, "seed_disagreement", seed_disagreement) &&
      photons_recovery_get_u64(
          args, "raw_cycle_excursion", raw_cycle_excursion) &&
      photons_recovery_get_u64(args, "isr_delay", isr_delay) &&
      photons_recovery_get_u32(
          args, "dropped_pending_seed_count", dropped_pending_seed_count) &&
      dropped_pending_seed_count <= 1U &&
      photons_recovery_get_bool(args, "campaign_active", campaign_active) &&
      photons_recovery_get_welford(
          args, "accepted_projected", accepted_projected) &&
      photons_recovery_get_welford(args, "accepted_raw", accepted_raw) &&
      photons_recovery_get_welford(args, "excluded_raw", excluded_raw) &&
      photons_recovery_get_welford(
          args, "excluded_projected", excluded_projected);
  if (!scalar_ok) {
    return photons_recovery_reject(
        "recovery_commit_rejected_state",
        "aggregate recovery state is missing, malformed, or mismatched");
  }

  photons_lap_science_reason_counts_snapshot_t recovery_reasons{};
  recovery_reasons.projection_invalid = projection_invalid;
  recovery_reasons.seed_disagreement = seed_disagreement;
  recovery_reasons.raw_cycle_excursion = raw_cycle_excursion;
  recovery_reasons.isr_delay = isr_delay;
  const uint64_t derived_excluded_count =
      photons_lap_science_excluded_count_from_reasons(recovery_reasons);

  // An empty optical population is still a populated instrument state: its
  // publication chronology, temperature history and campaign may be nonempty.
  if (stats_lap_count != accepted_count ||
      ((stats_lap_count == 0ULL) != (stats_total_ns == 0ULL)) ||
      custody_lap_count < stats_lap_count ||
      custody_total_ns < stats_total_ns ||
      accepted_projected.n != accepted_count ||
      accepted_raw.n != accepted_count ||
      excluded_count != derived_excluded_count ||
      excluded_raw.n != derived_excluded_count ||
      excluded_projected.n > derived_excluded_count) {
    return photons_recovery_reject(
        "recovery_commit_rejected_accounting",
        "aggregate population accounting does not close");
  }

  // N/T and the accepted projected-lap Welford describe the same population,
  // but they reach the mean through different numerical paths: N/T performs one
  // division over exact integer sufficient state, while Welford accumulates
  // millions of floating-point updates.  Their tiny rounding drift is therefore
  // corroborative testimony, not a custody identity.  Exact recovery integrity
  // is proved by the population/accounting court above and by the staged endpoint
  // N/T target below; do not reject truthful ancestry on cross-algorithm drift.

  const photons_ppb_endpoint_t& current = protocol.previous_second;
  if (current.sequence != source_update_count ||
      current.lap_count != stats_lap_count ||
      current.total_lap_gnss_ns != stats_total_ns ||
      protocol.previous_minute.sequence > source_update_count) {
    return photons_recovery_reject(
        "recovery_commit_rejected_history_target",
        "staged history does not terminate at the aggregate source state");
  }

  char campaign_name[64] = {0};
  uint64_t campaign_origin_lap_count = 0ULL;
  uint64_t campaign_origin_total_ns = 0ULL;
  uint32_t campaign_start_after_sequence = 0U;
  uint32_t campaign_public_count = 0U;
  uint64_t campaign_lap_count = 0ULL;
  uint64_t campaign_total_ns = 0ULL;
  if (campaign_active) {
    const char* supplied_name = args.getString("campaign");
    if (!supplied_name || !*supplied_name ||
        strlen(supplied_name) >= sizeof(campaign_name) ||
        !photons_recovery_get_u64(
            args, "campaign_origin_lap_count", campaign_origin_lap_count) ||
        !photons_recovery_get_u64(
            args, "campaign_origin_total_lap_gnss_ns",
            campaign_origin_total_ns) ||
        !photons_recovery_get_u32(
            args, "campaign_start_after_sequence",
            campaign_start_after_sequence) ||
        campaign_start_after_sequence == 0U ||
        campaign_start_after_sequence > source_sequence ||
        !photons_recovery_get_u32(
            args, "campaign_public_count", campaign_public_count) ||
        campaign_public_count !=
            source_sequence - campaign_start_after_sequence ||
        !photons_recovery_get_u64(
            args, "campaign_lap_count", campaign_lap_count) ||
        !photons_recovery_get_u64(
            args, "campaign_total_lap_gnss_ns", campaign_total_ns) ||
        campaign_origin_lap_count > custody_lap_count ||
        campaign_origin_total_ns > custody_total_ns ||
        custody_lap_count - campaign_origin_lap_count != campaign_lap_count ||
        custody_total_ns - campaign_origin_total_ns != campaign_total_ns) {
      return photons_recovery_reject(
          "recovery_commit_rejected_campaign",
          "active campaign recovery state does not close");
    }
    safeCopy(campaign_name, sizeof(campaign_name), supplied_name);
  }

  // The requested cadence is instrument configuration, not a boot default.
  // Older Pi versions omit it; their existing behavior remains unchanged.
  uint32_t requested_laps = g_photons_requested_laps_per_second;
  (void)args.tryGetUInt("requested_laps_per_second", requested_laps);
  if (requested_laps < PHOTONS_MIN_LAPS_PER_SECOND ||
      requested_laps > PHOTONS_MAX_LAPS_PER_SECOND) {
    return photons_recovery_reject("recovery_commit_rejected_cadence",
                                   "saved cadence is outside instrument limits");
  }

  // All parsing and accounting courts have passed.  From here to publication
  // start, installation is one foreground transaction and no PHOTONS timer runs.
  g_photons_requested_laps_per_second = requested_laps;
  photons_cadence_apply_requested_rate();
  g_lap_time_welford = accepted_projected;
  g_accepted_raw_cycles_welford = accepted_raw;
  g_excluded_raw_cycles_welford = excluded_raw;
  g_excluded_lap_time_welford = excluded_projected;
  g_total_lap_gnss_ns = stats_total_ns;
  g_photons_custody_lap_count = custody_lap_count;
  g_photons_custody_total_lap_gnss_ns = custody_total_ns;
  g_photons_stats_reset_count = source_reset_count;
  g_photons_stats_update_count = source_update_count;
  g_photons_ppb_previous_endpoint = current;
  g_photons_ppb_previous_endpoint_valid = true;
  g_photons_ppb_current_sequence = source_update_count;
  g_photons_ppb_endpoint_admitted = true;
  g_photons_ppb_interval_advanced = false;
  g_photons_ppb_last_minute_key = photons_ppb_minute_key(source_update_count);

  photons_recovery_install_science_state(
      accepted_count,
      excluded_count,
      projection_invalid,
      seed_disagreement,
      raw_cycle_excursion,
      isr_delay,
      accepted_projected,
      accepted_raw,
      excluded_raw,
      excluded_projected);

  g_fragment_sequence = source_sequence;
  g_publish_count = source_publish_count;
  g_publish_reject_count = 0U;
  g_photons_stats_reset_pending = false;

  if (campaign_active) {
    safeCopy(g_photons_campaign_name, sizeof(g_photons_campaign_name),
             campaign_name);
    g_photons_campaign_origin_lap_count = campaign_origin_lap_count;
    g_photons_campaign_origin_total_lap_gnss_ns = campaign_origin_total_ns;
    g_photons_campaign_start_after_sequence = campaign_start_after_sequence;
    g_photons_campaign_public_count = campaign_public_count;
    g_photons_campaign_state = photons_campaign_state_t::ACTIVE;
  } else {
    g_photons_campaign_state = photons_campaign_state_t::STOPPED;
    g_photons_campaign_name[0] = '\0';
    g_photons_campaign_origin_lap_count = 0ULL;
    g_photons_campaign_origin_total_lap_gnss_ns = 0ULL;
    g_photons_campaign_start_after_sequence = 0U;
    g_photons_campaign_public_count = 0U;
  }
  g_photons_flash_cut_campaign_name[0] = '\0';

  g_photons_recovery.restored = true;
  g_photons_recovery.proof_pending = true;
  g_photons_recovery.proof_committed = false;
  g_photons_recovery.proof_advanced_published = false;
  g_photons_recovery.generation = generation;
  g_photons_recovery.source_sequence = source_sequence;
  g_photons_recovery.source_publish_count = source_publish_count;
  g_photons_recovery.source_reset_count = source_reset_count;
  g_photons_recovery.source_update_count = source_update_count;
  g_photons_recovery.source_lap_count = stats_lap_count;
  g_photons_recovery.source_total_lap_gnss_ns = stats_total_ns;
  g_photons_recovery.source_custody_lap_count = custody_lap_count;
  g_photons_recovery.source_custody_total_lap_gnss_ns = custody_total_ns;
  g_photons_recovery.proof_sequence = 0U;
  g_photons_recovery.proof_update_count = 0U;
  g_photons_recovery.dropped_pending_seed_count = dropped_pending_seed_count;
  g_photons_recovery.commit_count++;

  photons_recovery_protocol_clear(false);
  photons_recovery_clear_physical_ancestry();
  photons_start_fragment_publisher();

  Payload p;
  p.add("status", "recovery_committed");
  p.add("generation", generation);
  p.add("source_sequence", source_sequence);
  p.add("source_update_count", source_update_count);
  p.add("restored_lap_count", stats_lap_count);
  p.add("restored_total_lap_gnss_ns", stats_total_ns);
  p.add("restored_custody_lap_count", custody_lap_count);
  p.add("campaign_active", campaign_active);
  if (campaign_active) p.add("campaign", campaign_name);
  p.add("publication_started", true);
  p.add("race_engine_active", false);
  p.add("fresh_physical_ancestry", true);
  p.add("pending_seed_restored", false);
  p.add("raw_lap_ring_restored", false);
  p.add("proof_pending", true);
  return p;
}


static FLASHMEM Payload cmd_recovery_cold_start(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_photons_enabled) return photons_disabled_reject("RECOVERY_COLD_START");
  if (!photons_recovery_acquisition_matches(args)) {
    return photons_recovery_reject("acquisition_mismatch",
        "PHOTONS recovery requires QFI4 and a 4000 ns pulse");
  }

  if (g_photons_recovery.publication_started ||
      g_photons_recovery_protocol.active ||
      g_fragment_timer != TIMEPOP_INVALID_HANDLE ||
      g_photons_race_foreground.active) {
    return photons_recovery_reject(
        "recovery_cold_start_rejected_busy",
        "cold start requires a held instrument with no staged restore");
  }
  if (!g_interrupt_started) {
    return photons_recovery_reject(
        "recovery_cold_start_rejected_detector_inactive",
        "PHOTODIODE must be explicitly activated before cold start");
  }

  uint32_t generation = 0U;
  if (!photons_recovery_get_u32(args, "generation", generation) ||
      generation == 0U) {
    return photons_recovery_reject(
        "recovery_cold_start_rejected_generation",
        "cold start requires a nonzero generation");
  }

  // DISABLE stops physical acquisition but preserves the preceding statistical
  // lineage for durable restore. After a database TRUNCATE the Pi instead owns
  // an explicit cold-start verdict: establish a fresh durability epoch here,
  // even when this Teensy has already measured laps during the same boot.
  // Validation is complete and COMMAND custody excludes cadence/fragment work.
  // Boot-lifetime diagnostics, capture counters, and handoff generations remain
  // continuous; physical race ancestry is reset together below.
  photons_welford_reset(g_lap_time_welford);
  photons_welford_reset(g_accepted_raw_cycles_welford);
  photons_welford_reset(g_excluded_raw_cycles_welford);
  photons_welford_reset(g_excluded_lap_time_welford);
  g_total_lap_gnss_ns = 0ULL;
  g_photons_custody_lap_count = 0ULL;
  g_photons_custody_total_lap_gnss_ns = 0ULL;
  g_photons_stats_reset_count = 0U;
  g_photons_stats_update_count = 0U;
  g_photons_stats_reset_pending = false;
  g_raw_cycles_state = photons_fragment_raw_cycles_snapshot_t{};
  g_projection_state = photons_fragment_projection_snapshot_t{};
  g_photons_lap_science_state = photons_lap_science_snapshot_t{};
  g_fragment_sequence = 0U;
  g_publish_count = 0U;
  g_publish_reject_count = 0U;

  g_photons_campaign_state = photons_campaign_state_t::STOPPED;
  g_photons_campaign_name[0] = '\0';
  g_photons_campaign_origin_lap_count = 0ULL;
  g_photons_campaign_origin_total_lap_gnss_ns = 0ULL;
  g_photons_campaign_start_after_sequence = 0U;
  g_photons_campaign_public_count = 0U;
  g_photons_flash_cut_campaign_name[0] = '\0';

  photons_ppb_windows_seed_origin();
  g_photons_recovery.restored = false;
  g_photons_recovery.proof_pending = false;
  g_photons_recovery.proof_committed = false;
  g_photons_recovery.proof_advanced_published = false;
  g_photons_recovery.generation = generation;
  g_photons_recovery.source_sequence = 0U;
  g_photons_recovery.source_publish_count = 0U;
  g_photons_recovery.source_reset_count = 0U;
  g_photons_recovery.source_update_count = 0U;
  g_photons_recovery.source_lap_count = 0ULL;
  g_photons_recovery.source_total_lap_gnss_ns = 0ULL;
  g_photons_recovery.source_custody_lap_count = 0ULL;
  g_photons_recovery.source_custody_total_lap_gnss_ns = 0ULL;
  g_photons_recovery.proof_sequence = 0U;
  g_photons_recovery.proof_update_count = 0U;
  g_photons_recovery.dropped_pending_seed_count = 0U;
  g_photons_recovery.cold_start_count++;

  photons_recovery_clear_physical_ancestry();
  photons_start_fragment_publisher();

  Payload p;
  p.add("status", "recovery_cold_start_committed");
  p.add("generation", generation);
  p.add("publication_started", true);
  p.add("race_engine_active", false);
  p.add("restored", false);
  p.add("fresh_physical_ancestry", true);
  return p;
}


static FLASHMEM Payload cmd_recovery_proof_ack(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_photons_enabled) return photons_disabled_reject("RECOVERY_PROOF_ACK");
  uint32_t generation = 0U;
  uint32_t sequence = 0U;
  uint32_t update_count = 0U;
  const bool parsed =
      photons_recovery_get_u32(args, "generation", generation) &&
      photons_recovery_get_u32(args, "sequence", sequence) &&
      photons_recovery_get_u32(args, "update_count", update_count);
  const bool same_lineage =
      parsed &&
      g_photons_recovery.restored &&
      (g_photons_recovery.proof_pending || g_photons_recovery.proof_committed) &&
      g_photons_recovery.proof_advanced_published &&
      generation == g_photons_recovery.generation &&
      g_photons_recovery.proof_sequence ==
          g_photons_recovery.source_sequence + 1U &&
      g_photons_recovery.proof_update_count ==
          g_photons_recovery.source_update_count + 1U &&
      // Fresh recovery normally acknowledges N+1. If the Pi restarted during
      // the handshake, it can acknowledge its first actually durable descendant
      // without replaying an unobserved first row or resetting this survivor.
      sequence >= g_photons_recovery.proof_sequence &&
      update_count >= g_photons_recovery.proof_update_count &&
      sequence - g_photons_recovery.proof_sequence ==
          update_count - g_photons_recovery.proof_update_count &&
      sequence <= g_fragment_sequence &&
      update_count <= g_photons_stats_update_count;
  if (!same_lineage) {
    return photons_recovery_reject(
        "recovery_proof_ack_rejected",
        "durable proof is not a published descendant of the installed restore");
  }

  if (g_photons_recovery.proof_pending) g_photons_recovery.proof_ack_count++;
  g_photons_recovery.proof_pending = false;
  g_photons_recovery.proof_committed = true;

  Payload p;
  p.add("status", "recovery_proof_committed");
  p.add("generation", generation);
  p.add("first_proof_sequence", g_photons_recovery.proof_sequence);
  p.add("first_proof_update_count", g_photons_recovery.proof_update_count);
  p.add("durable_proof_sequence", sequence);
  p.add("durable_proof_update_count", update_count);
  p.add("proof_pending", false);
  p.add("proof_committed", true);
  return p;
}


static constexpr size_t PHOTONS_OPERATIONAL_REPORT_RESERVE_BYTES = 4096U;

static void photons_prepare_operational_report(Payload& p) {
  // Substantial command reports should not mutate through Payload's small inline
  // representation and then grow mid-document. Establish one complete backing
  // store before the first semantic mutation.
  p.reserve(PHOTONS_OPERATIONAL_REPORT_RESERVE_BYTES);
}


static FLASHMEM Payload cmd_report_recovery(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  Payload p;
  photons_prepare_operational_report(p);
  p.add("lap_semantics", "MEAN_LAP_NS_V1");
  p.add("acquisition_id", PHOTONS_ACQUISITION_ID);
  p.add("report", "PHOTONS_RECOVERY");
  p.add("schema", "PHOTONS_RECOVERY_REPORT_V1");
  p.add("restore_schema_version", PHOTONS_RECOVERY_SCHEMA_VERSION);
  p.add("enabled", g_photons_enabled);
  p.add("publication_started", g_photons_recovery.publication_started);
  p.add("staging_active", g_photons_recovery_protocol.active);
  p.add("staging_generation", g_photons_recovery_protocol.generation);
  p.add("staging_second_expected",
        g_photons_recovery_protocol.expected_second_count);
  p.add("staging_second_accepted",
        g_photons_recovery_protocol.accepted_second_count);
  p.add("staging_minute_expected",
        g_photons_recovery_protocol.expected_minute_count);
  p.add("staging_minute_accepted",
        g_photons_recovery_protocol.accepted_minute_count);
  p.add("restored", g_photons_recovery.restored);
  p.add("proof_pending", g_photons_recovery.proof_pending);
  p.add("proof_committed", g_photons_recovery.proof_committed);
  p.add("proof_advanced_published",
        g_photons_recovery.proof_advanced_published);
  p.add("generation", g_photons_recovery.generation);
  p.add("source_sequence", g_photons_recovery.source_sequence);
  p.add("source_publish_count", g_photons_recovery.source_publish_count);
  p.add("source_reset_count", g_photons_recovery.source_reset_count);
  p.add("source_update_count", g_photons_recovery.source_update_count);
  p.add("source_lap_count", g_photons_recovery.source_lap_count);
  p.add("source_total_lap_gnss_ns",
        g_photons_recovery.source_total_lap_gnss_ns);
  p.add("source_custody_lap_count",
        g_photons_recovery.source_custody_lap_count);
  p.add("source_custody_total_lap_gnss_ns",
        g_photons_recovery.source_custody_total_lap_gnss_ns);
  p.add("proof_sequence", g_photons_recovery.proof_sequence);
  p.add("proof_update_count", g_photons_recovery.proof_update_count);
  p.add("dropped_pending_seed_count",
        g_photons_recovery.dropped_pending_seed_count);
  p.add("fresh_physical_ancestry",
        g_photons_recovery.publication_started);
  p.add("raw_lap_ring_restored", false);
  p.add("partial_lap_restored", false);
  p.add("pending_seed_restored", false);
  p.add("predictor_restored", false);
  p.add("in_flight_train_restored", false);
  p.add("fragment_sequence", g_fragment_sequence);
  p.add("publish_count", g_publish_count);
  p.add("publish_reject_count", g_publish_reject_count);
  p.add("stats_reset_count", g_photons_stats_reset_count);
  p.add("stats_update_count", g_photons_stats_update_count);
  p.add("stats_lap_count", g_lap_time_welford.n);
  p.add("stats_total_lap_gnss_ns", g_total_lap_gnss_ns);
  p.add("custody_lap_count", g_photons_custody_lap_count);
  p.add("custody_total_lap_gnss_ns",
        g_photons_custody_total_lap_gnss_ns);
  p.add("campaign_state", photons_campaign_state_name(g_photons_campaign_state));
  p.add("campaign", g_photons_campaign_name);
  p.add("campaign_public_count", g_photons_campaign_public_count);
  p.add("begin_count", g_photons_recovery.begin_count);
  p.add("chunk_count", g_photons_recovery.chunk_count);
  p.add("commit_count", g_photons_recovery.commit_count);
  p.add("abort_count", g_photons_recovery.abort_count);
  p.add("cold_start_count", g_photons_recovery.cold_start_count);
  p.add("proof_ack_count", g_photons_recovery.proof_ack_count);
  p.add("reject_count", g_photons_recovery.reject_count);
  return p;
}


static FLASHMEM Payload photons_flash_cut_command_body(const Payload& args) {
  if (!g_photons_enabled) return photons_disabled_reject("FLASH_CUT");
  if (!g_photons_recovery.publication_started ||
      g_photons_recovery.proof_pending) {
    return photons_recovery_reject(
        "flash_cut_rejected_recovery_pending",
        "PHOTONS recovery verdict is not complete");
  }

  const char* name = args.getString("campaign");
  if (!name || !*name) {
    g_photons_flash_cut_reject_count++;
    Payload err;
    err.add("status", "flash_cut_rejected_missing_campaign");
    err.add("error", "missing campaign");
    return err;
  }
  if (strlen(name) >= sizeof(g_photons_flash_cut_campaign_name)) {
    g_photons_flash_cut_reject_count++;
    Payload err;
    err.add("status", "flash_cut_rejected_campaign_name_too_long");
    err.add("error", "campaign name exceeds firmware capacity");
    return err;
  }
  if (g_photons_campaign_state != photons_campaign_state_t::ACTIVE) {
    g_photons_flash_cut_reject_count++;
    Payload err;
    err.add("status", "flash_cut_rejected_not_active");
    err.add("state", photons_campaign_state_name(g_photons_campaign_state));
    return err;
  }
  if (!strcmp(name, g_photons_campaign_name)) {
    g_photons_flash_cut_reject_count++;
    Payload err;
    err.add("status", "flash_cut_rejected_same_campaign");
    err.add("campaign", g_photons_campaign_name);
    return err;
  }

  safeCopy(g_photons_flash_cut_campaign_name,
           sizeof(g_photons_flash_cut_campaign_name), name);
  g_photons_flash_cut_request_count++;
  g_photons_campaign_state = photons_campaign_state_t::FLASH_CUT_PENDING;

  Payload p;
  p.add("status", "flash_cut_requested");
  p.add("current_campaign", g_photons_campaign_name);
  p.add("campaign", g_photons_flash_cut_campaign_name);
  p.add("boundary_contract",
        "NEXT_SUCCESSFULLY_PUBLISHED_OLD_CAMPAIGN_FRAGMENT_IS_FINAL_AND_NEW_PRIVATE_ORIGIN");
  p.add("instrument_always_on", false);
  p.add("enabled", true);
  p.add("statistics_preserved", true);
  return p;
}


static FLASHMEM Payload cmd_flash_cut(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  return photons_flash_cut_command_body(args);
}


static FLASHMEM Payload cmd_start(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_photons_enabled) return photons_disabled_reject("START");
  if (!g_photons_recovery.publication_started ||
      g_photons_recovery.proof_pending) {
    return photons_recovery_reject(
        "start_rejected_recovery_pending",
        "PHOTONS recovery verdict is not complete");
  }

  const char* name = args.getString("campaign");
  if (!name || !*name) {
    Payload err;
    err.add("status", "start_rejected_missing_campaign");
    err.add("error", "missing campaign");
    return err;
  }
  if (strlen(name) >= sizeof(g_photons_campaign_name)) {
    Payload err;
    err.add("status", "start_rejected_campaign_name_too_long");
    err.add("error", "campaign name exceeds firmware capacity");
    return err;
  }
  if (g_photons_campaign_state == photons_campaign_state_t::ACTIVE) {
    return photons_flash_cut_command_body(args);
  }
  if (g_photons_campaign_state != photons_campaign_state_t::STOPPED) {
    Payload err;
    err.add("status", "start_rejected_campaign_busy");
    err.add("state", photons_campaign_state_name(g_photons_campaign_state));
    return err;
  }

  safeCopy(g_photons_campaign_name, sizeof(g_photons_campaign_name), name);
  g_photons_campaign_start_request_count++;
  scope_active = false;
  g_photons_campaign_state = photons_campaign_state_t::START_PENDING;

  Payload p;
  p.add("status", "start_requested");
  p.add("campaign", g_photons_campaign_name);
  p.add("boundary_contract", "NEXT_SUCCESSFULLY_PUBLISHED_FRAGMENT_IS_PRIVATE_ORIGIN");
  return p;
}


static FLASHMEM Payload cmd_stop(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_photons_enabled) return photons_disabled_reject("STOP");
  if (!g_photons_recovery.publication_started ||
      g_photons_recovery.proof_pending) {
    return photons_recovery_reject(
        "stop_rejected_recovery_pending",
        "PHOTONS recovery verdict is not complete");
  }
  if (g_photons_campaign_state == photons_campaign_state_t::START_PENDING) {
    Payload err;
    err.add("status", "stop_rejected_start_pending");
    err.add("campaign", g_photons_campaign_name);
    return err;
  }
  if (g_photons_campaign_state == photons_campaign_state_t::STOPPED) {
    Payload err;
    err.add("status", "stop_rejected_no_campaign");
    return err;
  }
  if (g_photons_campaign_state == photons_campaign_state_t::STOP_PENDING) {
    Payload p;
    p.add("status", "stop_requested");
    p.add("campaign", g_photons_campaign_name);
    return p;
  }
  if (g_photons_campaign_state == photons_campaign_state_t::FLASH_CUT_PENDING) {
    Payload err;
    err.add("status", "stop_rejected_flash_cut_pending");
    err.add("campaign", g_photons_campaign_name);
    err.add("next_campaign", g_photons_flash_cut_campaign_name);
    return err;
  }
  if (g_photons_campaign_state != photons_campaign_state_t::ACTIVE) {
    __builtin_trap();
  }

  g_photons_campaign_stop_request_count++;
  g_photons_campaign_state = photons_campaign_state_t::STOP_PENDING;

  Payload p;
  p.add("status", "stop_requested");
  p.add("campaign", g_photons_campaign_name);
  p.add("boundary_contract", "NEXT_SUCCESSFULLY_PUBLISHED_CAMPAIGN_FRAGMENT_IS_FINAL");
  return p;
}


static FLASHMEM void photons_payload_add_flat_lap_bucket(
    Payload& p,
    const char* prefix,
    const photons_fragment_lap_value_snapshot_t& value) {
  char key[48];
  snprintf(key, sizeof(key), "%s_n", prefix);
  p.add(key, value.sample_count);
  if (value.sample_count != 0ULL) {
    snprintf(key, sizeof(key), "%s_mean_lap_ns", prefix);
    p.add(key, toFixedDecimal(value.mean_lap_ns, 6));
  }
}


static FLASHMEM Payload cmd_report_photons(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  // DISABLED has no canonical completed fragment by definition. Keep the
  // detailed command read-only and bounded instead of reaching into stale
  // fragment state.
  if (!g_photons_enabled) {
    Payload p;
    p.add("report", "PHOTONS_INSTRUMENT");
    p.add("schema", "PHOTONS_INSTRUMENT_REPORT_V1");
    p.add("lap_semantics", "MEAN_LAP_NS_V1");
    p.add("instrument_always_on", false);
    p.add("instrument_owner", "TEENSY.PHOTONS");
    p.add("enabled", false);
    p.add("publication_started", false);
    p.add("race_engine_active", false);
    p.add("laser_cadence_running", false);
    p.add("campaign_state", photons_campaign_state_name(g_photons_campaign_state));
    if (g_photons_campaign_name[0]) p.add("campaign", g_photons_campaign_name);
    // Retained storage evidence must remain readable after a disabled reboot.
    photons_fragment_root_add_report(p);
    return p;
  }

  // Both the canonical publisher and command dispatcher are foreground-owned;
  // use the immutable last-completed value directly instead of placing another
  // ~1.7 KiB copy on MSP.
  const photons_fragment_snapshot_t& canonical =
      photons_report_fragment_snapshot();

  Payload p;
  photons_prepare_operational_report(p);
  p.add("report", "PHOTONS_INSTRUMENT");
  p.add("schema", "PHOTONS_INSTRUMENT_REPORT_V1");
  p.add("lap_semantics", "MEAN_LAP_NS_V1");
  p.add("instrument_always_on", false);
  p.add("instrument_owner", "TEENSY.PHOTONS");
  p.add("enabled", true);
  p.add("publication_started", g_photons_recovery.publication_started);
  p.add("recovery_restored", g_photons_recovery.restored);
  p.add("measurement_state", g_photons_recovery.publication_started
      ? "RUNNING" : "ACQUISITION_ONLY_REQUIRES_PI_ENABLE");
  p.add("statistics_scope", "LATEST_COMPLETED_FRAGMENT");
  p.add("recovery_proof_pending", g_photons_recovery.proof_pending);
  p.add("recovery_proof_committed", g_photons_recovery.proof_committed);
  p.add("recovery_generation", g_photons_recovery.generation);
  p.add("snapshot_ok", canonical.snapshot_ok);
  p.add("valid", canonical.valid);
  p.add("stats_reset_count", canonical.stats.reset_count);
  p.add("stats_update_count", canonical.stats.update_count);
  p.add("fragment_elapsed_ms", canonical.fragment_elapsed_ms);
  p.add("publish_reject_count", g_publish_reject_count);
  p.add("stats_reset_pending", g_photons_stats_reset_pending);
  p.add("race_engine_active", canonical.race_engine_active);
  p.add("race_accounting", "TIMEPOP_CADENCE_V1");
  photons_payload_add_capture_gate(p, canonical, "race_");
  photons_payload_add_launch_timing(p, canonical, "race_");
  photons_payload_add_core(p, "core", canonical.core);
  p.add("race_pending_return_count", canonical.race_pending_return_count);
  p.add("race_pending_return_count_previous", canonical.race_pending_return_count_previous);
  p.add("race_pending_relaunch_count", canonical.race_pending_relaunch_count);
  p.add("race_pending_relaunch_count_previous", canonical.race_pending_relaunch_count_previous);
  p.add("race_holdoff_ns", canonical.race_holdoff_ns);
  p.add("race_holdoff_cycles", canonical.race_holdoff_cycles);
  p.add("race_holdoff_edges_total", canonical.race_holdoff_edges_total);
  p.add("race_holdoff_launches_total", canonical.race_holdoff_launches_total);
  p.add("race_holdoff_last_cycles", canonical.race_holdoff_last_cycles);
  p.add("race_holdoff_min_cycles", canonical.race_holdoff_min_cycles);
  p.add("race_holdoff_max_cycles", canonical.race_holdoff_max_cycles);
  p.add("race_cadence_hz", canonical.race_cadence_hz);
  p.add("race_cadence_ns", canonical.race_cadence_ns);
  p.add("race_requested_laps_per_second", canonical.race_requested_laps_per_second);
  p.add("race_applied_laps_per_second", canonical.race_applied_laps_per_second);
  p.add("race_pulse_ns", canonical.race_pulse_ns);
  p.add("race_launch_surrogate", "DRV200_MOD_HIGH_EDGE_OBSERVED");
  p.add("race_cadence_tick_count_total", canonical.race_cadence_tick_count_total);
  p.add("race_cadence_ticks_this_fragment", canonical.race_cadence_ticks_this_fragment);
  p.add("race_attempt_count_total", canonical.race_attempt_count_total);
  p.add("race_attempts_this_fragment", canonical.race_attempts_this_fragment);
  p.add("race_completed_count_total", canonical.race_completed_count_total);
  p.add("race_completed_this_fragment", canonical.race_completed_this_fragment);
  p.add("race_missed_count_total", canonical.race_missed_count_total);
  p.add("race_missed_this_fragment", canonical.race_missed_this_fragment);
  p.add("race_skipped_not_quiet_total", canonical.race_skipped_not_quiet_total);
  p.add("race_skipped_projection_total", canonical.race_skipped_projection_total);
  p.add("race_invalid_endpoint_total", canonical.race_invalid_endpoint_total);
  p.add("race_enqueue_failure_total", canonical.race_enqueue_failure_total);
  p.add("race_flight_n_this_fragment", canonical.race_flight_this_fragment.n);
  p.add("race_flight_mean_ns_this_fragment",
        toFixedDecimal(canonical.race_flight_this_fragment.mean, 6));
  p.add("race_flight_stddev_ns_this_fragment",
        toFixedDecimal(canonical.race_flight_this_fragment.stddev, 6));
  p.add("race_flight_stderr_ns_this_fragment",
        toFixedDecimal(canonical.race_flight_this_fragment.stderr_value, 6));
  p.add("interrupt_subscribed", canonical.interrupt_subscribed);
  p.add("interrupt_active", canonical.interrupt_active);
  p.add("interrupt_blocker_trace_count", canonical.interrupt_blocker_trace_count);
  p.add("interrupt_blocked_ocxo2_count", canonical.interrupt_blocked_ocxo2_count);
  p.add("interrupt_last_blocker_wall_cycles",
        canonical.interrupt_last_blocker_wall_cycles);
  p.add("interrupt_max_blocker_wall_cycles",
        canonical.interrupt_max_blocker_wall_cycles);
  p.add("interrupt_last_qtimer_pending_at_entry_mask",
        canonical.interrupt_last_qtimer_pending_at_entry_mask);
  p.add("interrupt_last_qtimer_pending_at_exit_mask",
        canonical.interrupt_last_qtimer_pending_at_exit_mask);
  p.add("race_count", canonical.stats.lap_count);
  p.add("total_flight_gnss_ns", canonical.stats.total_lap_gnss_ns);
  p.add("mean_flight_ns", toFixedDecimal(canonical.stats.mean_lap_ns, 6));
  // Legacy aliases remain during the schema-name migration.
  p.add("lap_count", canonical.stats.lap_count);
  p.add("total_lap_gnss_ns", canonical.stats.total_lap_gnss_ns);
  p.add("mean_lap_ns", toFixedDecimal(canonical.stats.mean_lap_ns, 6));
  photons_payload_add_flat_lap_bucket(p, "lap_60_sec",
                                      canonical.stats.lap_buckets.second_60);
  photons_payload_add_flat_lap_bucket(p, "lap_10_min",
                                      canonical.stats.lap_buckets.minute_10);
  photons_payload_add_flat_lap_bucket(p, "lap_60_min",
                                      canonical.stats.lap_buckets.minute_60);
  photons_payload_add_flat_lap_bucket(p, "lap_8_hour",
                                      canonical.stats.lap_buckets.hour_8);
  photons_payload_add_flat_lap_bucket(p, "lap_24_hour",
                                      canonical.stats.lap_buckets.hour_24);
  photons_payload_add_flat_lap_bucket(p, "lap_total",
                                      canonical.stats.lap_buckets.total);
  p.add("campaign_state", photons_campaign_state_name(g_photons_campaign_state));
  if (g_photons_campaign_name[0]) p.add("campaign", g_photons_campaign_name);
  p.add("campaign_public_count", g_photons_campaign_public_count);
  p.add("stats_epoch_current",
        canonical.stats.reset_count == g_photons_stats_reset_count);
  if (canonical.campaign.present &&
      !strcmp(canonical.campaign.campaign, g_photons_campaign_name) &&
      canonical.campaign.lap_count != 0ULL) {
    p.add("campaign_race_count", canonical.campaign.lap_count);
    p.add("campaign_mean_flight_ns",
          toFixedDecimal(canonical.campaign.mean_lap_ns, 6));
    p.add("campaign_lap_count", canonical.campaign.lap_count);
    p.add("campaign_mean_lap_ns",
          toFixedDecimal(canonical.campaign.mean_lap_ns, 6));
  }
  p.add("custody_lap_count", g_photons_custody_lap_count);
  p.add("custody_total_lap_gnss_ns", g_photons_custody_total_lap_gnss_ns);
  photons_fragment_root_add_report(p);
  return p;
}


static FLASHMEM Payload cmd_report_stats(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  const photons_fragment_snapshot_t& canonical =
      photons_report_fragment_snapshot();

  Payload p;
  photons_prepare_operational_report(p);
  p.add("report", "PHOTONS_STATS");
  p.add("schema", "PHOTONS_INSTRUMENT_STATS_REPORT_V1");
  p.add("lap_semantics", "MEAN_LAP_NS_V1");
  p.add("publication_started", g_photons_recovery.publication_started);
  p.add("recovery_restored", g_photons_recovery.restored);
  p.add("recovery_proof_pending", g_photons_recovery.proof_pending);
  p.add("recovery_proof_sequence", g_photons_recovery.proof_sequence);
  p.add("recovery_proof_update_count",
        g_photons_recovery.proof_update_count);
  p.add("snapshot_ok", canonical.snapshot_ok);
  p.add("valid", canonical.stats.valid);
  // Preserve the legacy report fields for readers of PHOTONS_STATS V1.
  p.add("raw_lap_ring_capacity", 0U);
  p.add("raw_lap_ring_overflow_count", 0U);
  p.add("raw_lap_ring_data_loss", false);
  p.add("reset_count", canonical.stats.reset_count);
  p.add("update_count", canonical.stats.update_count);
  p.add("reset_pending", g_photons_stats_reset_pending);
  p.add("reset_request_count", g_photons_stats_reset_request_count);
  p.add("reset_commit_count", g_photons_stats_reset_commit_count);
  p.add("lap_count", canonical.stats.lap_count);
  p.add("total_lap_gnss_ns", canonical.stats.total_lap_gnss_ns);
  p.add("race_count", canonical.stats.lap_count);
  p.add("mean_flight_ns", toFixedDecimal(canonical.stats.mean_lap_ns, 6));
  p.add("mean_lap_ns", toFixedDecimal(canonical.stats.mean_lap_ns, 6));
  p.add("lap_welford_n", canonical.stats.lap_time_welford.n);
  p.add("lap_welford_mean",
        toFixedDecimal(canonical.stats.lap_time_welford.mean, 6));
  p.add("lap_welford_m2",
        toScientificDecimal(canonical.stats.lap_time_welford.m2));
  p.add("lap_welford_stddev",
        toFixedDecimal(canonical.stats.lap_time_welford.stddev, 6));
  p.add("lap_welford_stderr",
        toFixedDecimal(canonical.stats.lap_time_welford.stderr_value, 6));
  p.add("science_candidate_count", canonical.science.candidate_count);
  p.add("science_accepted_count", canonical.science.accepted.count);
  p.add(
      "science_excluded_count",
      photons_lap_science_excluded_count_from_reasons(
          canonical.science.exclusion_reasons));
  p.add("science_exclusion_projection_invalid",
        canonical.science.exclusion_reasons.projection_invalid);
  p.add("science_exclusion_seed_disagreement",
        canonical.science.exclusion_reasons.seed_disagreement);
  p.add("science_exclusion_raw_cycle_excursion",
        canonical.science.exclusion_reasons.raw_cycle_excursion);
  p.add("science_exclusion_isr_delay",
        canonical.science.exclusion_reasons.isr_delay);
  photons_payload_add_flat_lap_bucket(p, "lap_60_sec",
                                      canonical.stats.lap_buckets.second_60);
  photons_payload_add_flat_lap_bucket(p, "lap_10_min",
                                      canonical.stats.lap_buckets.minute_10);
  photons_payload_add_flat_lap_bucket(p, "lap_60_min",
                                      canonical.stats.lap_buckets.minute_60);
  photons_payload_add_flat_lap_bucket(p, "lap_8_hour",
                                      canonical.stats.lap_buckets.hour_8);
  photons_payload_add_flat_lap_bucket(p, "lap_24_hour",
                                      canonical.stats.lap_buckets.hour_24);
  photons_payload_add_flat_lap_bucket(p, "lap_total",
                                      canonical.stats.lap_buckets.total);
  p.add("rolling_ppb_current_sequence",
        canonical.stats.rolling_ppb_current_sequence);
  p.add("rolling_ppb_endpoint_admitted",
        canonical.stats.rolling_ppb_endpoint_admitted);
  p.add("rolling_ppb_interval_advanced",
        canonical.stats.rolling_ppb_interval_advanced);
  p.add("custody_lap_count", g_photons_custody_lap_count);
  p.add("custody_total_lap_gnss_ns", g_photons_custody_total_lap_gnss_ns);
  p.add("campaign_state", photons_campaign_state_name(g_photons_campaign_state));
  p.add("stats_epoch_current",
        canonical.stats.reset_count == g_photons_stats_reset_count);
  if (canonical.campaign.present &&
      !strcmp(canonical.campaign.campaign, g_photons_campaign_name)) {
    p.add("campaign", canonical.campaign.campaign);
    p.add("campaign_public_count", canonical.campaign.public_count);
    p.add("campaign_lap_count", canonical.campaign.lap_count);
    p.add("campaign_total_lap_gnss_ns", canonical.campaign.total_lap_gnss_ns);
  }
  return p;
}


static FLASHMEM Payload cmd_stats_reset(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_photons_recovery.publication_started ||
      g_photons_recovery.proof_pending) {
    return photons_recovery_reject(
        "stats_reset_rejected_recovery_pending",
        "PHOTONS recovery verdict is not complete");
  }

  Payload p;
  if (g_photons_stats_reset_pending) {
    p.add("status", "instrument_statistics_reset_requested");
    p.add("reset_pending", true);
    p.add("current_reset_count", g_photons_stats_reset_count);
    p.add("expected_reset_count", g_photons_stats_reset_count + 1U);
    p.add("request_count", g_photons_stats_reset_request_count);
    p.add("commit_count", g_photons_stats_reset_commit_count);
    return p;
  }

  g_photons_stats_reset_pending = true;
  g_photons_stats_reset_request_count++;
  p.add("status", "instrument_statistics_reset_requested");
  p.add("reset", true);
  p.add("reset_pending", true);
  p.add("current_reset_count", g_photons_stats_reset_count);
  p.add("expected_reset_count", g_photons_stats_reset_count + 1U);
  p.add("request_count", g_photons_stats_reset_request_count);
  p.add("commit_count", g_photons_stats_reset_commit_count);
  p.add("boundary", "AFTER_NEXT_SUCCESSFULLY_PUBLISHED_FRAGMENT");
  p.add("campaign_changed", false);
  p.add("custody_preserved", true);
  p.add("next_report", "REPORT_STATS");
  return p;
}

static FLASHMEM Payload cmd_inject_problem(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  Payload p;
  p.add("status", "inject_problem_rejected_source");
  p.add("error",
        "synthetic excursion injection was retired with the PHOTONS emulator");
  p.add("source", "PD200T_REAL_RACE");
  p.add("physical_measurement_modified", false);
  return p;
}

static FLASHMEM void photons_cadence_report(Payload& p);

static FLASHMEM Payload cmd_report(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  // Bring-up REPORT remains compact until publication begins. The DRV200 path is
  // active-HIGH modulation: LOW is the firmware-authored idle state. Step 3 may
  // activate the detector while modulation remains idle; that commissioning state
  // must not fall through into the broad-report serializer merely because pin-34
  // interrupt custody became live. Keep this path observational: it reports
  // detector activity and modulation state without starting publication, race
  // cadence, pulse generation, or any recovery transition.
  if (!g_photons_recovery.publication_started) {
    interrupt_photodiode_diag_t interrupt_diag{};
    if (!interrupt_photodiode_snapshot(&interrupt_diag) ||
        interrupt_diag.active != g_interrupt_started) {
      __builtin_trap();
    }

    const photons_device_snapshot_t device = photons_device_snapshot();

    Payload p;
    p.add("report", "PHOTONS");
    photons_cadence_report(p);
    p.add("schema", "PHOTONS_BRINGUP_REPORT_V4");
    p.add("initialized", g_initialized);
    p.add("enabled", g_photons_enabled);
    p.add("publication_started", false);
    p.add("interrupt_subscribed", interrupt_diag.subscribed);
    p.add("interrupt_active", interrupt_diag.active);
    p.add("interrupt_irq_count", interrupt_diag.irq_count);
    photons_payload_add_capture_totals(p, interrupt_diag);
    p.add("interrupt_callback_count", interrupt_diag.callback_count);
    p.add("interrupt_inactive_edge_count", interrupt_diag.inactive_edge_count);
    p.add("laser_mod_level", device.laser_mod_level);
    p.add("laser_mod_active_high", true);
    p.add("laser_mod_active", device.laser_mod_level == HIGH);
    p.add("laser_monitor_v", toFixedDecimal(device.laser_monitor_v, 6));
    p.add("laser_emitting", device.laser_emitting);
    p.add("race_engine_active",
          g_photons_race_foreground.active);
    return p;
  }

  const photons_fragment_snapshot_t& canonical =
      photons_report_fragment_snapshot();
  const photons_race_runtime_t race = photons_race_runtime_snapshot();

  interrupt_photodiode_diag_t interrupt_diag{};
  (void)interrupt_photodiode_snapshot(&interrupt_diag);
  const photons_device_snapshot_t device = photons_device_snapshot();

  Payload p;
  // Do not eagerly reserve 4 KiB for REPORT. The historical deterministic
  // REPORT failure entered Payload integrity machinery from this large-response
  // path, and the eager reserve forces a heap-backed representation before the
  // first semantic field exists. Preserve the exact REPORT schema while letting
  // Payload grow transactionally only if the document actually crosses inline
  // capacity. Other detailed report commands remain unchanged in this bounded fix.
  p.add("report", "PHOTONS");
  photons_cadence_report(p);
  p.add("schema", "PHOTONS_REPORT_V3");
  p.add("lap_semantics", "MEAN_LAP_NS_V1");
  p.add("initialized", g_initialized);
  p.add("enabled", g_photons_enabled);
  p.add("publication_started", g_photons_recovery.publication_started);
  p.add("recovery_restored", g_photons_recovery.restored);
  p.add("recovery_proof_pending", g_photons_recovery.proof_pending);
  p.add("recovery_proof_committed", g_photons_recovery.proof_committed);
  p.add("recovery_generation", g_photons_recovery.generation);

  p.add("campaign_state", photons_campaign_state_name(g_photons_campaign_state));
  if (g_photons_campaign_name[0]) {
    p.add("campaign", g_photons_campaign_name);
    p.add("campaign_start_after_sequence",
          g_photons_campaign_start_after_sequence);
  }
  p.add("campaign_public_count", g_photons_campaign_public_count);

  p.add("fragment_sequence", canonical.sequence);
  p.add("fragment_elapsed_ms", canonical.fragment_elapsed_ms);
  p.add("publish_reject_count", g_publish_reject_count);
  p.add("fragment_valid", canonical.valid);
  p.add("race_engine_active",
        g_photons_race_foreground.active);
  p.add("race_cadence_hz", (uint32_t)(PHOTONS_NS_PER_SECOND / g_photons_cadence_ns));
  p.add("race_cadence_ns", g_photons_cadence_ns);
  p.add("race_pulse_ns", g_photons_applied_pulse_ns);
  p.add("race_launch_surrogate", "DRV200_MOD_HIGH_EDGE_OBSERVED");
  p.add("race_cadence_tick_count_total", race.cadence_tick_count);
  p.add("race_cadence_ticks_this_fragment", canonical.race_cadence_ticks_this_fragment);
  p.add("race_accounting", "TIMEPOP_CADENCE_V1");
  p.add("race_pending_return_count", photons_race_pending_return(race));
  p.add("race_pending_relaunch_count", 0U);
  p.add("race_holdoff_ns", PHOTONS_RACE_HOLDOFF_NS);
  p.add("race_holdoff_cycles", race.holdoff_cycles);
  p.add("race_holdoff_edges_total", race.holdoff_edges);
  p.add("race_holdoff_launches_total", race.holdoff_launches);
  p.add("race_holdoff_last_cycles", race.holdoff_last_cycles);
  p.add("race_holdoff_min_cycles", race.holdoff_min_cycles);
  p.add("race_holdoff_max_cycles", race.holdoff_max_cycles);
  p.add("race_attempt_count_total", race.attempt_count);
  p.add("race_completed_count_total", race.completed_count);
  p.add("race_missed_count_total", race.missed_count);
  photons_payload_add_capture_totals(p, interrupt_diag);
  p.add("race_skipped_not_quiet_total", race.skipped_not_quiet_count);
  p.add("race_skipped_projection_total", race.skipped_projection_count);
  p.add("race_invalid_endpoint_total", race.invalid_endpoint_count);
  p.add("race_enqueue_failure_total", race.enqueue_failure_count);
  p.add("race_attempts_this_fragment", canonical.race_attempts_this_fragment);
  p.add("race_completed_this_fragment", canonical.race_completed_this_fragment);
  p.add("race_missed_this_fragment", canonical.race_missed_this_fragment);
  p.add("race_spurious_this_fragment", canonical.race_spurious_this_fragment);
  p.add("race_spurious_early_this_fragment", canonical.race_spurious_early_this_fragment);
  p.add("race_spurious_duplicate_this_fragment", canonical.race_spurious_duplicate_this_fragment);
  p.add("race_spurious_late_this_fragment", canonical.race_spurious_late_this_fragment);
  p.add("race_spurious_unarmed_this_fragment", canonical.race_spurious_unarmed_this_fragment);
  p.add("race_flight_n_this_fragment", canonical.race_flight_this_fragment.n);
  if (canonical.race_flight_this_fragment.n != 0ULL) {
    p.add("race_flight_mean_ns_this_fragment",
          toFixedDecimal(canonical.race_flight_this_fragment.mean, 6));
    p.add("race_flight_stddev_ns_this_fragment",
          toFixedDecimal(canonical.race_flight_this_fragment.stddev, 6));
    p.add("race_flight_stderr_ns_this_fragment",
          toFixedDecimal(canonical.race_flight_this_fragment.stderr_value, 6));
  }
  p.add("race_count_total_science", canonical.stats.lap_count);
  if (canonical.stats.lap_count != 0ULL) {
    p.add("mean_flight_ns", toFixedDecimal(canonical.stats.mean_lap_ns, 6));
  }

  p.add("interrupt_subscribed", interrupt_diag.subscribed);
  p.add("interrupt_active", interrupt_diag.active);
  p.add("interrupt_callback_count", interrupt_diag.callback_count);
  p.add("interrupt_callback_missing_count",
        interrupt_diag.callback_missing_count);
  p.add("interrupt_ancestry_baseline_valid", g_interrupt_ancestry.valid);
  if (g_interrupt_ancestry.valid) {
    p.add("interrupt_callback_missing_count_origin",
          g_interrupt_ancestry.callback_missing_origin);
    p.add("interrupt_callback_missing_count_since_ancestry",
          interrupt_diag.callback_missing_count -
              g_interrupt_ancestry.callback_missing_origin);
    p.add("interrupt_inactive_edge_count_origin",
          g_interrupt_ancestry.inactive_edge_origin);
    p.add("interrupt_inactive_edge_count_since_ancestry",
          interrupt_diag.inactive_edge_count -
              g_interrupt_ancestry.inactive_edge_origin);
  }
  p.add("interrupt_inactive_edge_count", interrupt_diag.inactive_edge_count);
  p.add("interrupt_blocker_trace_count", interrupt_diag.blocker_trace_count);
  p.add("interrupt_blocked_qtimer1_count", interrupt_diag.blocked_qtimer1_count);
  p.add("interrupt_blocked_ocxo1_count", interrupt_diag.blocked_ocxo1_count);
  p.add("interrupt_blocked_ocxo2_count", interrupt_diag.blocked_ocxo2_count);
  p.add("interrupt_last_blocker_wall_cycles",
        interrupt_diag.last_blocker_wall_cycles);
  p.add("interrupt_max_blocker_wall_cycles",
        interrupt_diag.max_blocker_wall_cycles);
  p.add("interrupt_last_qtimer_pending_at_entry_mask",
        interrupt_diag.last_qtimer_pending_at_entry_mask);
  p.add("interrupt_last_qtimer_pending_at_exit_mask",
        interrupt_diag.last_qtimer_pending_at_exit_mask);
  p.add("photodiode_edge_level", device.photodiode_edge_level);
  p.add("laser_mod_level", device.laser_mod_level);
  p.add("laser_mod_active_high", true);
  p.add("laser_mod_active", device.laser_mod_level == HIGH);
  p.add("laser_monitor_v", toFixedDecimal(device.laser_monitor_v, 6));
  p.add("laser_emitting", device.laser_emitting);
  return p;
}

static FLASHMEM Payload cmd_report_pulse(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  interrupt_photodiode_diag_t interrupt_diag{};
  (void)interrupt_photodiode_snapshot(&interrupt_diag);

  photons_pulse_receive_value_t pulse_receive{};
  (void)photons_pulse_receive_snapshot(&pulse_receive);
  const photons_pulse_launch_state_t pulse_launch = g_last_pulse_launch;

  Payload p;
  photons_prepare_operational_report(p);
  p.add("report", "PHOTONS_PULSE");
  p.add("schema", "PHOTONS_PULSE_REPORT_V3");
  p.add("race_engine_active",
        g_photons_race_foreground.active);
  p.add("interrupt_callback_count", interrupt_diag.callback_count);
  p.add("interrupt_callback_missing_count",
        interrupt_diag.callback_missing_count);
  p.add("pulse_available", pulse_launch.valid);
  if (!pulse_launch.valid) return p;

  p.add("pulse_sequence", pulse_launch.sequence);
  p.add("pulse_requested_ns", pulse_launch.requested_ns);
  p.add("pulse_target_whole_seconds", pulse_launch.target.whole_seconds);
  p.add("pulse_target_tail_cycles", pulse_launch.target.tail_cycles);
  p.add("pulse_dwt_cycles_per_second", pulse_launch.dwt_cycles_per_second);
  p.add("pulse_start_dwt", pulse_launch.start_dwt);
  p.add("pulse_end_dwt", pulse_launch.end_dwt);
  p.add("pulse_wall_cycles", pulse_launch.pulse_wall_cycles);
  p.add("pulse_wall_cycles_semantics", "WRITE_BRACKET_MODULO_2_32");
  p.add("pulse_launch_surrogate", "MOD_HIGH_WRITE");
  const bool finish_seen =
      pulse_receive.seen &&
      pulse_receive.pulse_sequence == pulse_launch.sequence;
  p.add("pulse_armed",
        g_pulse_armed_sequence == pulse_launch.sequence && !finish_seen);
  p.add("pulse_callback_delta",
        interrupt_diag.callback_count - pulse_launch.callback_count_start);
  p.add("receive_seen", finish_seen);

  if (finish_seen) {
    p.add("receive_edge_sequence", pulse_receive.edge_sequence);
    p.add("receive_pps_sequence", pulse_receive.pps_sequence);
    p.add("receive_dwt", pulse_receive.finish_dwt);
  }
  // An arbitrarily late REPORT cannot project a retained 32-bit coordinate
  // through the current GNSS anchor without risking a false wrap attribution.
  // This manual scope command reports raw evidence, not race flight science.
  p.add("flight_time_valid", false);
  p.add("timing_semantics", "RAW_DWT_SCOPE_COMMISSIONING");
  return p;
}

static FLASHMEM Payload cmd_detector_activate(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  if (!g_photons_enabled) return photons_disabled_reject("DETECTOR_ACTIVATE");
  if (g_photons_recovery.publication_started ||
      g_photons_race_foreground.active) {
    Payload p;
    p.add("status", "detector_activate_rejected_instrument_running");
    return p;
  }

  // Detector commissioning may activate only the PD200T lane. Keep the new
  // active-high DRV200 modulation command at its LOW/idle level.
  photons_laser_mod_idle();

  if (!g_initialized || !g_subscription_ok) __builtin_trap();

  if (!g_interrupt_started) {
    (void)interrupt_start(interrupt_subscriber_kind_t::PHOTODIODE);

    interrupt_photodiode_diag_t started_diag{};
    if (!interrupt_photodiode_snapshot(&started_diag) ||
        !started_diag.subscribed || !started_diag.active) {
      __builtin_trap();
    }
    g_interrupt_started = true;
  }

  interrupt_photodiode_diag_t interrupt_diag{};
  if (!interrupt_photodiode_snapshot(&interrupt_diag) ||
      !interrupt_diag.subscribed || !interrupt_diag.active) {
    __builtin_trap();
  }
  if (digitalRead(LASER_MOD_PIN) != LOW ||
      g_photons_recovery.publication_started ||
      g_photons_race_foreground.active) {
    photons_laser_mod_idle();
    __builtin_trap();
  }

  Payload p;
  p.add("status", "detector_activated");
  p.add("interrupt_subscribed", true);
  p.add("interrupt_active", true);
  p.add("laser_mod_level", LOW);
  p.add("laser_mod_active_high", true);
  p.add("publication_started", false);
  p.add("race_engine_active", false);
  return p;
}

static FLASHMEM void photons_cadence_report(Payload& p) {
  p.add("laser_cadence_running", g_photons_cadence_running);
  p.add("requested_laps_per_second", g_photons_requested_laps_per_second);
  p.add("applied_laps_per_second", g_photons_applied_laps_per_second);
  p.add("default_laps_per_second", PHOTONS_DEFAULT_LAPS_PER_SECOND);
  p.add("min_laps_per_second", PHOTONS_MIN_LAPS_PER_SECOND);
  p.add("max_laps_per_second", PHOTONS_MAX_LAPS_PER_SECOND);
  p.add("lap_rate_semantics", "NOMINAL_LAUNCH_OPPORTUNITIES_PER_SECOND");
  p.add("lap_rate_apply_policy", "AFTER_CURRENT_CAPTURE_WINDOW");
  p.add("requested_interval_ns",
        photons_interval_from_laps(g_photons_requested_laps_per_second));
  p.add("laser_cadence_scheduling", "ACTUAL_LAUNCH_OR_QUIET_SKIP_DWT");
  p.add("laser_cadence_ns", g_photons_cadence_ns);
  p.add("laser_cadence_cycles", g_photons_cadence_cycles);
  p.add("laser_pulse_ns", g_photons_applied_pulse_ns);
  p.add("requested_pulse_ns", g_photons_requested_pulse_ns);
  p.add("pulse_change_count_total", g_photons_pulse_change_count);
  p.add("laser_launch_count_total", g_photons_laser_launch_count);
  p.add("laser_cadence_deferred_count", g_photons_cadence_deferred_count);
  p.add("laser_cadence_deferred_policy", "QUIET_GUARD_NO_LAUNCH_NO_CATCHUP");
  p.add("laser_quiet_guard_before_ns", INTERRUPT_PHOTONS_QUIET_GUARD_NS);
  p.add("laser_quiet_guard_after_ns", INTERRUPT_PHOTONS_QUIET_GUARD_NS);
  p.add("laser_quiet_launch_budget_ns", INTERRUPT_PHOTONS_QUIET_LAUNCH_BUDGET_NS);
  p.add("laser_quiet_acquisition_max_ns", PHOTONS_RECEIVE_MAX_NS +
      PHOTONS_FALL_WINDOW_NS + PHOTONS_PD_OUT_ISR_BUDGET_NS);
  p.add("laser_quiet_last_blocker_mask", g_photons_quiet_last_blocker_mask);
  p.add("laser_quiet_pps_skipped_count", g_photons_quiet_pps_count);
  p.add("laser_quiet_vclock_skipped_count", g_photons_quiet_vclock_count);
  p.add("laser_quiet_ocxo1_skipped_count", g_photons_quiet_ocxo1_count);
  p.add("laser_quiet_ocxo2_skipped_count", g_photons_quiet_ocxo2_count);
  p.add("laser_timing", "TIMEPOP_FOREGROUND_ACTUAL_DWT_AT_MOD_HIGH");
}

// Change only the next cadence launch. A pending raw packet carries its
// original observation. Mark transition fragments for exclusion in replay.
static FLASHMEM Payload cmd_nor14(const Payload& args) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  Payload out;
  if (args.has("enable")) {
    uint32_t enable;
    if (!args.tryGetUInt("enable", enable) || enable > 1U) {
      out.add("error", "use enable=0 or enable=1");
      return out;
    }
    if (enable && F_CPU_ACTUAL != DWT_EXPECTED_PER_PPS) {
      out.add("error", "NOR14 requires a 600 MHz CPU");
      return out;
    }
    if (enable != g_nor14_enabled) {
      g_nor14_enabled = enable;
      ++g_nor14.changes;
    }
  }
  out.add("enabled", g_nor14_enabled);
  out.add("scope", "VOLATILE_CADENCE_4000NS_ONLY");
  out.add("pulse_ns", g_photons_applied_pulse_ns);
  out.add("high_delay_ns", g_high_delay_ns);
  const auto& last = photons_report_fragment_snapshot();
  out.add("last_sequence", last.sequence);
  photons_payload_add_nor14(out, last);
  return out;
}

// Volatile ADC timing only. Cannot fire the laser or change a race window.
static FLASHMEM Payload cmd_high_delay(const Payload& args) {
  const photons_foreground_custody_t custody(photons_foreground_owner_t::COMMAND);
  Payload out;
  uint32_t ns = g_requested_high_delay_ns;
  if (args.has("ns") && (!args.tryGetUInt("ns", ns) ||
                        ns < 4000U || ns > 6000U || ns % 100U != 0U)) {
    out.add("error", "use ns=4000..6000 in 100 ns steps");
  } else {
    g_requested_high_delay_ns = ns;
    if (!g_photons_cadence_running) g_high_delay_ns = ns;
    out.add("status", ns == g_high_delay_ns ? "APPLIED" : "NEXT_FRAGMENT");
  }
  out.add("requested_ns", g_requested_high_delay_ns);
  out.add("applied_ns", g_high_delay_ns);
  out.add("default_ns", PHOTONS_PD_OUT_HIGH_DELAY_NS);
  out.add("scope", "MOD_HIGH_TO_CH1_REQUEST_VOLATILE");
  return out;
}

static FLASHMEM void photons_pulse_width_report(Payload& p) {
  p.add("schema", "PHOTONS_RACE_PULSE_WIDTH_V1");
  p.add("requested_ns", g_photons_requested_pulse_ns);
  p.add("applied_ns", g_photons_applied_pulse_ns);
  p.add("default_ns", PHOTONS_RACE_PULSE_NS);
  p.add("min_ns", PHOTONS_RACE_PULSE_MIN_NS);
  p.add("max_ns", PHOTONS_RACE_PULSE_NS);
  p.add("applied_cycles", g_photons_race_pulse_cycles);
  p.add("change_count", g_photons_pulse_change_count);
  p.add("apply_policy", "AFTER_CURRENT_CAPTURE_WINDOW");
  p.add("scope", "VOLATILE_UNTIL_TEENSY_REBOOT");
  p.add("timing_semantics", "REQUESTED_MOD_HIGH_DURATION_NOT_OPTICAL_WIDTH");
  p.add("campaign_changed", false);
  p.add("statistics_reset", false);
  p.add("voltage_windows_reset", false);
}

static FLASHMEM Payload cmd_pulse_width(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_initialized || !g_subscription_ok) __builtin_trap();
  uint64_t ns = g_photons_requested_pulse_ns;
  if ((args.has("ns") && !args.tryGetUInt64("ns", ns)) ||
      ns < PHOTONS_RACE_PULSE_MIN_NS || ns > PHOTONS_RACE_PULSE_NS) {
    Payload p;
    p.add("status", "pulse_width_rejected");
    p.add("error", "use ns=<integer> within min_ns..max_ns");
    photons_pulse_width_report(p);
    return p;
  }
  if (args.has("ns")) {
    g_photons_requested_pulse_ns = ns;
    if (!g_photons_cadence_running) photons_cadence_apply_requested_rate();
  }
  Payload p;
  p.add("status", !args.has("ns") ? "pulse_width_report" :
      (g_photons_requested_pulse_ns == g_photons_applied_pulse_ns
          ? "pulse_width_configured" : "pulse_width_pending"));
  photons_pulse_width_report(p);
  return p;
}

static FLASHMEM Payload cmd_laps(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (!g_initialized || !g_subscription_ok) __builtin_trap();

  uint64_t laps = g_photons_requested_laps_per_second;
  if (args.has("interval") ||
      (args.has("laps") && !args.tryGetUInt64("laps", laps)) ||
      laps < PHOTONS_MIN_LAPS_PER_SECOND || laps > PHOTONS_MAX_LAPS_PER_SECOND) {
    Payload p;
    p.add("status", "laps_rejected");
    p.add("error", "use laps=<integer laps per second> within the reported bounds");
    photons_cadence_report(p);
    return p;
  }
  if (args.has("laps")) {
    g_photons_requested_laps_per_second = (uint32_t)laps;
    // A stopped instrument is configured without starting its laser or detector.
    if (!g_photons_cadence_running) photons_cadence_apply_requested_rate();
  }

  Payload p;
  p.add("status", !args.has("laps") ? "laps_report" :
      (g_photons_requested_laps_per_second == g_photons_applied_laps_per_second
          ? "laps_configured" : "laps_pending"));
  photons_cadence_report(p);
  // Boot totals. One check may encounter both compares. Keep these fields
  // local to LAPS so ordinary fragments and the large REPORT do not grow.
  p.add(PSTR("laser_qtimer_retry_count"), g_photons_qtimer_retry_count);
  p.add(PSTR("laser_vclock_retry_count"), g_photons_vclock_retry_count);
  p.add(PSTR("laser_timepop_retry_count"), g_photons_timepop_retry_count);
  return p;
}

static FLASHMEM Payload cmd_enable(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  uint64_t laps = g_photons_requested_laps_per_second;
  if (args.has("interval") ||
      (args.has("laps") && !args.tryGetUInt64("laps", laps)) ||
      laps < PHOTONS_MIN_LAPS_PER_SECOND || laps > PHOTONS_MAX_LAPS_PER_SECOND) {
    Payload p;
    p.add("status", "enable_rejected_laps");
    p.add("error", "ENABLE uses laps=<integer laps per second>; interval is retired");
    photons_cadence_report(p);
    return p;
  }
  if (!g_initialized || !g_subscription_ok) __builtin_trap();

  if (g_photons_enabled) {
    Payload p;
    if (args.has("laps") && laps != g_photons_requested_laps_per_second) {
      p.add("status", "enable_rejected_live_rate_change");
      p.add("error", "already enabled; use PHOTONS LAPS to change the live rate");
      photons_cadence_report(p);
      return p;
    }
    p.add("status", "already_enabled");
    p.add("enabled", true);
    photons_cadence_report(p);
    p.add("interrupt_active", g_interrupt_started);
    p.add("publication_started", g_photons_recovery.publication_started);
    p.add("race_engine_active", g_photons_race_foreground.active);
    return p;
  }

  if (g_photons_recovery.publication_started ||
      g_fragment_timer != TIMEPOP_INVALID_HANDLE ||
      g_photons_race_foreground.active) {
    __builtin_trap();
  }

  g_photons_requested_laps_per_second = (uint32_t)laps;
  photons_enable_acquisition();

  Payload p;
  p.add("status", "enabled");
  p.add("enabled", true);
  photons_cadence_report(p);
  p.add("interrupt_active", true);
  p.add("publication_started", false);
  p.add("race_engine_active", false);
  p.add("recovery_required", true);
  return p;
}


static FLASHMEM Payload cmd_disable(const Payload&) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  if (g_photons_campaign_state == photons_campaign_state_t::START_PENDING ||
      g_photons_campaign_state == photons_campaign_state_t::STOP_PENDING ||
      g_photons_campaign_state == photons_campaign_state_t::FLASH_CUT_PENDING) {
    Payload p;
    p.add("status", "disable_rejected_campaign_boundary_pending");
    p.add("enabled", g_photons_enabled);
    p.add("campaign_state", photons_campaign_state_name(g_photons_campaign_state));
    p.add("error", "wait for the pending campaign boundary before DISABLE");
    return p;
  }

  const bool was_enabled = g_photons_enabled;
  const bool was_publication_started = g_photons_recovery.publication_started;
  const bool was_race_engine_active = g_photons_race_foreground.active;
  const bool was_interrupt_active = g_interrupt_started;

  // Publish the system-level denial first. Any stale foreground callback that
  // survives cancellation becomes a no-op at its entry gate.
  g_photons_enabled = false;
  photons_memory_barrier();

  photons_cadence_stop();
  photons_laser_mod_idle();

  if (g_fragment_timer != TIMEPOP_INVALID_HANDLE) {
    if (!timepop_cancel(g_fragment_timer)) __builtin_trap();
    g_fragment_timer = TIMEPOP_INVALID_HANDLE;
  }

  g_photons_recovery.publication_started = false;
  g_photons_recovery.proof_pending = false;
  g_photons_recovery.proof_advanced_published = false;
  photons_recovery_protocol_clear(false);

  g_interrupt_ancestry = photons_interrupt_ancestry_t{};
  if (g_interrupt_started) {
    if (!interrupt_stop(interrupt_subscriber_kind_t::PHOTODIODE)) {
      __builtin_trap();
    }
    g_interrupt_started = false;
  }
  photons_pd_out_stop();

  g_pulse_armed_sequence = 0U;
  photons_memory_barrier();
  if (digitalRead(LASER_MOD_PIN) != LOW ||
      g_photons_cadence_running ||
      g_photons_race_foreground.active ||
      g_photons_recovery.publication_started ||
      g_fragment_timer != TIMEPOP_INVALID_HANDLE ||
      g_interrupt_started) {
    __builtin_trap();
  }

  Payload p;
  p.add("status", was_enabled ? "disabled" : "already_disabled");
  p.add("enabled", false);
  p.add("was_publication_started", was_publication_started);
  p.add("was_race_engine_active", was_race_engine_active);
  p.add("was_interrupt_active", was_interrupt_active);
  p.add("publication_started", false);
  p.add("race_engine_active", false);
  p.add("interrupt_active", false);
  p.add("laser_mod_level", LOW);
  p.add("statistics_preserved", true);
  p.add("campaign_state_preserved", true);
  p.add("campaign_state", photons_campaign_state_name(g_photons_campaign_state));
  return p;
}

static FLASHMEM Payload cmd_init(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (g_photons_cadence_running) {
    Payload p;
    p.add("status", "init_rejected_race_engine_active");
    return p;
  }
  photons_laser_initialize_hardware();
  return ok_payload();
}

static FLASHMEM Payload cmd_wave_on(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  if (!g_photons_enabled) return photons_disabled_reject("WAVEON");
  if (g_photons_cadence_running) {
    Payload p;
    p.add("status", "wave_on_rejected_race_engine_active");
    return p;
  }

  uint64_t interval_ns = 0ULL;
  uint64_t width_ns = 0ULL;
  if (args.has("ns") ||
      !args.has("interval") || !args.tryGetUInt64("interval", interval_ns) ||
      !args.has("width") || !args.tryGetUInt64("width", width_ns) ||
      interval_ns == 0ULL || width_ns == 0ULL || width_ns >= interval_ns) {
    Payload p;
    p.add("status", "wave_on_rejected_timing_invalid");
    p.add("error", "Use interval and width in ns: uint64 integers with 0 < width < interval; ns is retired");
    return p;
  }
  if (!g_initialized) __builtin_trap();

  photons_laser_mod_idle();
  g_pulse_armed_sequence = 0U;
  photons_memory_barrier();

  g_photons_wave_interval_ns = interval_ns;
  g_photons_wave_width_ns = width_ns;
  g_photons_wave_timer = timepop_arm(
      interval_ns,
      true,
      photons_wave_tick,
      nullptr,
      "PHOTONS_WAVE");
  if (g_photons_wave_timer == TIMEPOP_INVALID_HANDLE) {
    g_photons_wave_interval_ns = 0ULL;
    g_photons_wave_width_ns = 0ULL;
    Payload p;
    p.add("status", "wave_on_rejected_timer_unavailable");
    return p;
  }

  // Preserve the immediate first launch. Every later launch belongs to the
  // recurring TimePop interval, never to a separately scheduled falling edge.
  // Width is approximate: GPIO/loop overhead and IRQ service can extend HIGH.
  photons_wave_emit_pulse(width_ns);

  Payload p;
  p.add("status", "wave_started");
  p.add("interval_ns", interval_ns);
  p.add("width_ns", width_ns);
  p.add("timing_semantics", "TIMEPOP_INTERVAL_DWT_BUSY_WAIT_WIDTH");
  p.add("output_pin", (uint32_t)LASER_MOD_PIN);
  p.add("output_level", LOW);
  return p;
}

static FLASHMEM Payload cmd_wave_off(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  if (g_photons_cadence_running) {
    Payload p;
    p.add("status", "wave_off_rejected_cadence_running");
    p.add("error", "Use DISABLE to defeat PHOTONS cadence");
    return p;
  }

  const uint64_t previous_interval_ns = g_photons_wave_interval_ns;
  const uint64_t previous_width_ns = g_photons_wave_width_ns;
  const bool was_running = g_photons_wave_timer != TIMEPOP_INVALID_HANDLE;
  photons_laser_mod_idle();

  Payload p;
  p.add("status", "wave_stopped");
  p.add("was_running", was_running);
  p.add("previous_interval_ns", previous_interval_ns);
  p.add("previous_width_ns", previous_width_ns);
  p.add("output_pin", (uint32_t)LASER_MOD_PIN);
  p.add("output_level", LOW);
  return p;
}

static FLASHMEM Payload cmd_pulse(const Payload& args) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);

  if (!g_photons_enabled) return photons_disabled_reject("PULSE");
  if (g_photons_cadence_running) {
    Payload p;
    p.add("status", "pulse_rejected_race_engine_active");
    return p;
  }
  if (g_photons_wave_timer != TIMEPOP_INVALID_HANDLE) {
    Payload p;
    p.add("status", "pulse_rejected_wave_active");
    p.add("error", "Run PHOTONS.WAVEOFF before PULSE");
    return p;
  }

  // Manual PULSE owns one active-high MOD excursion from the LOW/idle state.
  if (!g_initialized) __builtin_trap();
  if (digitalRead(LASER_MOD_PIN) != LOW) {
    Payload p;
    p.add("status", "pulse_rejected_mod_not_idle");
    p.add("error", "Run PHOTONS.OFF before PULSE");
    return p;
  }

  // process_interrupt owns pin 34's GPIO2 remap and its ambient-level read.
  if (interrupt_photodiode_level_high()) {
    Payload p;
    p.add("status", "pulse_rejected_detector_not_quiet");
    return p;
  }

  uint64_t requested_ns = PHOTONS_PULSE_DEFAULT_NS;
  if ((args.has("ns") && !args.tryGetUInt64("ns", requested_ns)) ||
      requested_ns == 0ULL) {
    Payload p;
    p.add("status", "pulse_rejected_ns_invalid");
    p.add("error", "ns must be a positive uint64 integer");
    return p;
  }

  // Ballpark scope timing uses the current CPU/DWT rate; GNSS lock is not a
  // prerequisite. All conversion is complete before driving active-high MOD.
  const uint32_t dwt_cycles_per_second = F_CPU_ACTUAL;
  if (dwt_cycles_per_second == 0U) __builtin_trap();
  const photons_pulse_width_t width =
      photons_pulse_width(requested_ns, dwt_cycles_per_second);

  interrupt_photodiode_diag_t interrupt_before{};
  if (!interrupt_photodiode_snapshot(&interrupt_before)) {
    Payload p;
    p.add("status", "pulse_rejected_interrupt_snapshot_unavailable");
    return p;
  }
  if (!interrupt_before.subscribed || !interrupt_before.active) {
    Payload p;
    p.add("status", "pulse_rejected_detector_inactive");
    return p;
  }

  // Drain old captures before replacing the manual arm. Re-enable capture just
  // before MOD HIGH, including for long commissioning pulses. Foreground delivery
  // then observes this new arm; no old queued edge can impersonate its return.
  interrupt_photodiode_boundary_begin();
  const uint32_t previous_armed_sequence = g_pulse_armed_sequence;
  g_pulse_armed_sequence = 0U;
  photons_memory_barrier();
  photons_pulse_receive_value_t previous_receive{};
  (void)photons_pulse_receive_snapshot(&previous_receive);
  const bool previous_receive_pending =
      previous_armed_sequence != 0U &&
      !(previous_receive.seen &&
        previous_receive.pulse_sequence == previous_armed_sequence);

  g_pulse_sequence++;
  if (g_pulse_sequence == 0U) g_pulse_sequence++;
  const uint32_t pulse_sequence = g_pulse_sequence;

  g_last_pulse_launch = photons_pulse_launch_state_t{};
  g_pulse_armed_sequence = pulse_sequence;
  photons_memory_barrier();

  interrupt_photodiode_boundary_capture_begin();
  const uint32_t start_dwt = ARM_DWT_CYCCNT;
  digitalWriteFast(LASER_MOD_PIN, HIGH);
  const uint32_t high_start = ARM_DWT_CYCCNT;
  photons_arm_receive_window(high_start, PHOTONS_RECEIVE_MAX_CYCLES,
      start_dwt, interrupt_photodiode_launch_kind_t::PULSE);
  interrupt_photodiode_boundary_end();
  if (width.whole_seconds == 0ULL) {
    // Keep the usual 20-100 ns path to a 32-bit DWT poll. IRQs stay enabled;
    // loop/write overhead and interruptions may extend the physical HIGH time.
    while ((uint32_t)(ARM_DWT_CYCCNT - high_start) < width.tail_cycles) {
    }
  } else {
    photons_pulse_wait_long(width, dwt_cycles_per_second, high_start);
  }
  digitalWriteFast(LASER_MOD_PIN, LOW);
  const uint32_t end_dwt = ARM_DWT_CYCCNT;
  const uint32_t pulse_wall_cycles = end_dwt - start_dwt;
  // Return to LOW/idle before any report construction or further foreground work.
  if (digitalRead(LASER_MOD_PIN) != LOW) {
    photons_laser_mod_idle();
    __builtin_trap();
  }

  g_last_pulse_launch.sequence = pulse_sequence;
  g_last_pulse_launch.requested_ns = requested_ns;
  g_last_pulse_launch.target = width;
  g_last_pulse_launch.dwt_cycles_per_second = dwt_cycles_per_second;
  g_last_pulse_launch.start_dwt = start_dwt;
  g_last_pulse_launch.end_dwt = end_dwt;
  g_last_pulse_launch.pulse_wall_cycles = pulse_wall_cycles;
  g_last_pulse_launch.callback_count_start = interrupt_before.callback_count;
  photons_memory_barrier();
  g_last_pulse_launch.valid = true;

  Payload p;
  p.add("status", "pulse_fired");
  p.add("pulse_sequence", pulse_sequence);
  p.add("pulse_requested_ns", requested_ns);
  p.add("pulse_target_whole_seconds", width.whole_seconds);
  p.add("pulse_target_tail_cycles", width.tail_cycles);
  p.add("pulse_dwt_cycles_per_second", dwt_cycles_per_second);
  p.add("pulse_wall_cycles", pulse_wall_cycles);
  p.add("pulse_wall_cycles_semantics", "WRITE_BRACKET_MODULO_2_32");
  p.add("pulse_start_dwt", start_dwt);
  p.add("pulse_end_dwt", end_dwt);
  p.add("pulse_launch_surrogate", "MOD_HIGH_WRITE");
  p.add("laser_mod_level", LOW);
  p.add("laser_mod_active_high", true);
  p.add("previous_receive_pending", previous_receive_pending);
  if (previous_receive_pending) {
    p.add("overwritten_pending_sequence", previous_armed_sequence);
  }
  return p;
}

static FLASHMEM Payload cmd_on(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  // Explicit manual modulation is available after DISABLE has quiesced cadence.
  // It does not enable detector delivery, publication, or statistical acquisition.
  // Requiring ENABLE here made ON unreachable: ENABLE also starts cadence, and
  // the running-cadence rejection below correctly excludes manual ownership.
  if (g_photons_cadence_running) {
    Payload p;
    p.add("status", "on_rejected_race_engine_active");
    return p;
  }
  if (g_photons_wave_timer != TIMEPOP_INVALID_HANDLE) {
    Payload p;
    p.add("status", "on_rejected_wave_active");
    p.add("error", "Run PHOTONS.WAVEOFF before ON");
    return p;
  }
  if (!g_initialized) __builtin_trap();

  // Continuous ON is not a flight request. Drain the old manual return and
  // withdraw its permit before replacing the launch identity.
  interrupt_photodiode_boundary_begin();
  g_pulse_armed_sequence = 0U;
  photons_memory_barrier();
  digitalWriteFast(LASER_MOD_PIN, HIGH);
  interrupt_photodiode_boundary_end();
  if (digitalRead(LASER_MOD_PIN) != HIGH) {
    photons_laser_mod_idle();
    __builtin_trap();
  }

  Payload p;
  p.add("status", "modulation_on");
  p.add("laser_mod_level", HIGH);
  p.add("laser_mod_active_high", true);
  p.add("driver_bias_controlled_by_firmware", false);
  return p;
}

static FLASHMEM Payload cmd_off(const Payload& /*args*/) {
  const photons_foreground_custody_t custody(
      photons_foreground_owner_t::COMMAND);
  if (g_photons_cadence_running) {
    Payload p;
    p.add("status", "off_rejected_race_engine_active");
    return p;
  }
  if (!g_initialized) __builtin_trap();

  g_pulse_armed_sequence = 0U;
  photons_memory_barrier();
  photons_laser_mod_idle();
  if (digitalRead(LASER_MOD_PIN) != LOW) __builtin_trap();

  Payload p;
  p.add("status", "modulation_off");
  p.add("laser_mod_level", LOW);
  p.add("laser_mod_active_high", true);
  p.add("driver_bias_controlled_by_firmware", false);
  return p;
}

// ============================================================================
// Registration
// ============================================================================

static const process_command_entry_t PHOTONS_COMMANDS[] = {
  { "SCOPE",               cmd_scope               },
  { "REPORT_RACES",        cmd_report_races        },
  { "REPORT_FORENSICS",    cmd_report_forensics    },
  { "REPORT_HISTOGRAM",    cmd_report_histogram    },
  { "REPORT_ENVELOPE",     cmd_report_envelope     },
  { "DRACONIAN",           cmd_draconian           },
  { "REPORT_CORE",         cmd_report_core         },
  { "INIT",                cmd_init                },
  { "DETECTOR_ACTIVATE",   cmd_detector_activate   },
  { "ENABLE",              cmd_enable              },
  { "LAPS",                cmd_laps                },
  { "HIGH_DELAY",          cmd_high_delay          },
  { "NOR14",               cmd_nor14               },
  { "PULSE_WIDTH",         cmd_pulse_width         },
  { "DISABLE",             cmd_disable             },
  { "START",               cmd_start               },
  { "FLASH_CUT",           cmd_flash_cut           },
  { "STOP",                cmd_stop                },
  { "REPORT",              cmd_report              },
  { "REPORT_PULSE",        cmd_report_pulse        },
  { "REPORT_PHOTONS",      cmd_report_photons      },
  { "REPORT_STATS",        cmd_report_stats        },
  { "STATS_RESET",         cmd_stats_reset         },
  { "PPB_EXPORT_META",     cmd_ppb_export_meta     },
  { "PPB_EXPORT_CHUNK",    cmd_ppb_export_chunk    },
  { "RECOVERY_BEGIN",      cmd_recovery_begin      },
  { "RECOVERY_CHUNK",      cmd_recovery_chunk      },
  { "RECOVERY_COMMIT",     cmd_recovery_commit     },
  { "RECOVERY_ABORT",      cmd_recovery_abort      },
  { "RECOVERY_COLD_START", cmd_recovery_cold_start },
  { "RECOVERY_PROOF_ACK",  cmd_recovery_proof_ack  },
  { "REPORT_RECOVERY",     cmd_report_recovery     },
  { "INJECT_PROBLEM",      cmd_inject_problem      },
  { "WAVEON",              cmd_wave_on             },
  { "WAVEOFF",             cmd_wave_off            },
  { "PULSE",               cmd_pulse               },
  { "ON",                  cmd_on                  },
  { "OFF",                 cmd_off                 },
  { nullptr, nullptr }
};

static const process_vtable_t PHOTONS_PROCESS = {
  .process_id = "PHOTONS",
  .commands   = PHOTONS_COMMANDS,
};

FLASHMEM void process_photons_register(void) {
  process_register("PHOTONS", &PHOTONS_PROCESS);
}
