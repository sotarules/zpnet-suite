#include "integer_only.h"
// ============================================================================
// process_timepop.cpp — TimePop (VCLOCK-exact GNSS scheduling)
// ============================================================================
//
// TimePop is the GNSS-domain timer subsystem.
//
// Core timing substrate:
//   • process_interrupt owns the VCLOCK/QTimer1 hardware
//   • TimePop sees only synthetic 32-bit VCLOCK identities and event facts
//   • one VCLOCK tick = 100 ns
//   • QTimer1 CH2 is the dynamic compare scheduler, programmed by process_interrupt
//
// Scheduling modes:
//   • relative scheduling        — timepop_arm(delay_gnss_ns, ...)
//     When recurring=true, the first fire is snapped to the next
//     PPS/VCLOCK phase-grid boundary implied by delay_gnss_ns; subsequent
//     fires remain on that grid.
//   • ASAP dispatch              — timepop_arm_asap(...)
//     Fixed foreground deferred lane, not a timed slot; drained before slots.
//   • ALAP dispatch              — timepop_arm_alap(...)
//     Fixed foreground deferred lane, not a timed slot; drained after slots.
//   • absolute scheduling        — timepop_arm_at(target_gnss_ns, ...)
//   • anchor-relative scheduling — timepop_arm_from_anchor(anchor_gnss_ns, offset_gnss_ns, ...)
//   • caller-owned exact path    — timepop_arm_ns(target_gnss_ns, target_dwt, ...)
//   • precise GNSS actions       — timepop_action_arm_at / arm_write_at
//     CH1 interrupt landing or DMA write. Ordinary CH2 callbacks
//     retain their foreground execution and exact event-fact semantics.
//   • timed slot priority       — lower numeric priority runs first when
//     multiple timed slots share one captured CH2 fire fact. ASAP/ALAP are
//     fixed deferred lanes and intentionally do not participate.
//   • critical scheduler recurring — timepop_arm_recurring_isr(period_ns, ...)
//     The legacy API name is retained, but callback and recurring rearm now run
//     in the foreground CH2 scheduler pass before schedule_next() selects the
//     next compare.  Use only for tiny substrate maintenance callbacks.
//   • counter-base anchored ISR recurring
//      timepop_arm_recurring_isr_from_base_counter32(base_gnss_ns,
//                                                    base_counter32,
//                                                    period_ns, ...)
//    The first and later deadlines are computed from the supplied VCLOCK
//    counter32 base by gear arithmetic.  This substrate path does not ask
//    "what time is it now?" at arm time and does not require a current
//    time_anchor_snapshot() to be valid.
//
// fire_gnss_ns is computed from VCLOCK arithmetic:
//   gnss_ns = (pps_count - 1) * 1e9 + (fire_vclock_raw - qtimer_at_pps) * 100
//
// DWT is not the authoritative time base here.
// DWT is diagnostic / cross-check material.
//
// Scheduling philosophy — gears, not rubber bands:
//
//   Absolute and anchor-relative scheduling NEVER ask "what time is it now?"
//   Instead, deadlines are computed from the time anchor via pure arithmetic:
//
//     anchor_pps_gnss_ns = (pps_count - 1) * 1,000,000,000
//     ticks_from_anchor  = (target_gnss_ns - anchor_pps_gnss_ns) / 100
//     deadline           = qtimer_at_pps + ticks_from_anchor
//
//   This is possible because VCLOCK is phase-locked to GNSS.  The counter
//   IS the clock — reading it to compute a deadline introduces jitter that
//   pure arithmetic avoids.
//
//   Only relative scheduling ("fire N ns from now") reads the ambient counter,
//   because "from now" inherently requires knowing "now."
//
// Dispatch timing:
//
//   process_interrupt owns QTimer1 hardware.  Priority 16 captures/defuses the
//   shared QTimer1 CH2 event, Priority 32 transfers its normalized fact into a
//   process_interrupt-owned foreground mailbox, and the ordinary loop then
//   invokes TimePop with that immutable counter/DWT event identity.
//   TimePop uses the foreground-delivered event fact to expire slots.
//   It does not reinterpret PPS/VCLOCK phase and it does not read timer
//   hardware directly.
//
//   Only timed slots whose authored deadline exactly equals the physical CH2
//   event counter receive a callback.  All slots exactly matched by the same
//   CH2 event receive the same fire_vclock_raw, fire_dwt_cyccnt, and
//   fire_gnss_ns.  Already-past deadlines are missed edges, not late fires;
//   TimePop quarantines them without callback and re-authors recurring grids.
//   Callback order is logical only; priority only orders callbacks after the
//   shared physical fire facts have been captured for every exact-match slot.
//   It must never re-author the physical timing facts.
//   Opt-in recurring services are different: a missed appointment requests one
//   foreground callback with null ctx/diag, without claiming a captured edge.
//
//   TimePop authors fire_gnss_ns from VCLOCK arithmetic using the event's
//   process_interrupt-authored counter32 identity.  Any DWT-derived GNSS
//   coordinate in the interrupt payload is diagnostic/cross-check material
//   and is never allowed to redefine the scheduled event's GNSS identity.
//
// ============================================================================

#include "config.h"
#include "timepop.h"
#include "process_timepop.h"
#include "process_interrupt.h"

#include "publish.h"

#include "debug.h"
#include "process.h"

#include "payload.h"
#include "time.h"
#include "config.h"
#include "util.h"

#include <Arduino.h>
#include "imxrt.h"
#include <string.h>
#include <strings.h>
#include <math.h>
#include <climits>

// ============================================================================
// Constants — 10 MHz domain
// ============================================================================

static constexpr uint32_t MAX_SLOTS = 16;
static constexpr uint32_t MAX_ASAP_SLOTS = 8;
static constexpr uint32_t MAX_ALAP_SLOTS = 4;
static constexpr uint32_t MAX_DISPATCH_MUTATIONS = 24;
static constexpr uint32_t MAX_TIMEPOP_NAME = 63;
static constexpr bool     TIMEPOP_IDLE_DWT_WITNESS_ENABLED = true;
static constexpr uint64_t NS_PER_TICK = 100ULL;
static constexpr uint32_t MAX_DELAY_TICKS = 0x7FFFFFFFU;
static constexpr uint32_t MIN_DELAY_TICKS = 2;
// Minimum safe lead when programming QTimer1 CH2 from scheduler context.
// A deadline closer than this is treated as already missed/too-close;
// TimePop must not arm CH2 at-or-inside the hardware race window.
static constexpr uint32_t SCHEDULE_MIN_ARM_LEAD_TICKS = 64;
static constexpr uint32_t HEARTBEAT_TICKS = 10000;
static constexpr uint32_t PREDICT_MAX_QTIMER_ELAPSED = 15000000U;
static constexpr uint32_t ONE_HZ_TICKS = 10000000U;
// SpinIdle is a witness, not an owner of the main loop.  Bound each residence
// to roughly 1 ms at the configured core frequency so transport_poll() keeps USB
// commands and D0 heartbeat alive even when TimePop has no scheduled-context
// work pending.
static constexpr uint32_t TIMEPOP_IDLE_WITNESS_SPIN_BUDGET_CYCLES =
    DWT_EXPECTED_PER_PPS / 1000U;
static constexpr bool     TIMEPOP_SLOT_PRIORITY_ORDERING_ENABLED = true;
static constexpr const char* WITNESS_SCHEDULER_NAME = "WITNESS_SCHEDULER";

// CH2 scheduler custody.
//
// process_interrupt owns all three interrupt tiers and the immutable one-fact
// CH2 foreground mailbox.  TimePop scheduler policy is entered only from the
// ordinary loop after the event has escaped all handler context.
static constexpr const char* TIMEPOP_CH2_SERVICE_CONTEXT =
    "PROCESS_INTERRUPT_FOREGROUND_FACT";

// Every accepted TimePop name is copied into fixed TimePop-owned storage.
// Empty / null names remain unnamed.  Names longer than MAX_TIMEPOP_NAME are
// rejected rather than truncated so singleton replacement and cancellation
// cannot acquire ambiguous identities.
static bool timepop_copy_name(char* destination, const char* source) {
  if (!source || !*source) {
    destination[0] = '\0';
    return true;
  }

  size_t length = 0;
  while (length <= MAX_TIMEPOP_NAME && source[length] != '\0') {
    length++;
  }
  if (length > MAX_TIMEPOP_NAME) {
    destination[0] = '\0';
    return false;
  }

  memmove(destination, source, length + 1U);
  return true;
}

static inline void timepop_copy_owned_name(char* destination,
                                           const char* source) {
  memcpy(destination, source, MAX_TIMEPOP_NAME + 1U);
  destination[MAX_TIMEPOP_NAME] = '\0';
}

static inline const char* timepop_name_or_null(const char* name) {
  return (name && name[0]) ? name : nullptr;
}


// ============================================================================
// Slot
// ============================================================================

enum class timepop_recurrence_mode_t : uint8_t {
  NONE = 0,
  RELATIVE = 1,
  ABSOLUTE = 2,
};

enum class timepop_fire_capture_source_t : uint8_t {
  NONE = 0,
  IRQ_CH2,
  SCHEDULE_NEXT,
};

enum class timepop_arm_source_t : uint8_t {
  NONE = 0,
  RELATIVE_ARM,
  RELATIVE_ARM_PHASE_LOCKED,
  ABSOLUTE_ARM,
  ANCHORED_RECURRING_ISR_ARM,
  EXACT_ARM,
  DISPATCH_ABSOLUTE_REARM,
  DISPATCH_RELATIVE_REARM,
  DISPATCH_PHASE_LOCKED_REARM,
  ISR_REARM,
  ISR_REARM_FALLBACK,
  MISSED_DEADLINE_REARM,
  MISSED_DEADLINE_REARM_FALLBACK,
  EPOCH_REARM,
  EPOCH_REARM_FALLBACK,
};

static const char* arm_source_str(timepop_arm_source_t source) {
  switch (source) {
    case timepop_arm_source_t::RELATIVE_ARM: return "RELATIVE_ARM";
    case timepop_arm_source_t::RELATIVE_ARM_PHASE_LOCKED: return "RELATIVE_ARM_PHASE_LOCKED";
    case timepop_arm_source_t::ABSOLUTE_ARM: return "ABSOLUTE_ARM";
    case timepop_arm_source_t::ANCHORED_RECURRING_ISR_ARM: return "ANCHORED_RECURRING_ISR_ARM";
    case timepop_arm_source_t::EXACT_ARM: return "EXACT_ARM";
    case timepop_arm_source_t::DISPATCH_ABSOLUTE_REARM: return "DISPATCH_ABSOLUTE_REARM";
    case timepop_arm_source_t::DISPATCH_RELATIVE_REARM: return "DISPATCH_RELATIVE_REARM";
    case timepop_arm_source_t::DISPATCH_PHASE_LOCKED_REARM: return "DISPATCH_PHASE_LOCKED_REARM";
    case timepop_arm_source_t::ISR_REARM: return "ISR_REARM";
    case timepop_arm_source_t::ISR_REARM_FALLBACK: return "ISR_REARM_FALLBACK";
    case timepop_arm_source_t::MISSED_DEADLINE_REARM: return "MISSED_DEADLINE_REARM";
    case timepop_arm_source_t::MISSED_DEADLINE_REARM_FALLBACK: return "MISSED_DEADLINE_REARM_FALLBACK";
    case timepop_arm_source_t::EPOCH_REARM: return "EPOCH_REARM";
    case timepop_arm_source_t::EPOCH_REARM_FALLBACK: return "EPOCH_REARM_FALLBACK";
    default: return "NONE";
  }
}

struct timepop_slot_t {
  bool                active;
  bool                expired;
  bool                recurring;
  bool                is_absolute;
  bool                service_when_due; // scheduling policy, never fire authority
  timepop_recurrence_mode_t recurrence_mode;


  timepop_handle_t    handle;
  uint32_t            deadline;          // single authoritative scheduled VCLOCK target
  uint32_t            fire_vclock_raw;
  uint32_t            period_ticks;
  uint64_t            period_ns;

  int64_t             target_gnss_ns;
  int64_t             fire_gnss_ns;

  uint32_t            fire_dwt_cyccnt;
  timepop_fire_capture_source_t fire_capture_source;

  uint32_t            anchor_dwt_at_pps;
  uint32_t            anchor_dwt_cycles_per_s;
  uint32_t            anchor_qtimer_at_pps;
  uint32_t            anchor_pps_count;
  bool                anchor_valid;

  uint32_t            predicted_dwt;
  bool                prediction_valid;
  bool                isr_callback;
  bool                isr_callback_fired;
  bool                rearm_in_isr;

  timepop_callback_t  callback;
  void*               user_data;
  char                name[MAX_TIMEPOP_NAME + 1];

  // Timed-slot service priority. Lower numeric value runs first when multiple
  // slots share the same captured CH2 fire fact. This never affects compare
  // scheduling and never applies to ASAP/ALAP deferred lanes.
  timepop_priority_t  priority;

  uint32_t            recurring_rearmed_count;
  bool                recurring_base_fixed;
  bool                recurring_base_counter32_fixed;
  uint32_t            recurring_base_counter32;
  uint64_t            recurring_next_index;
  uint32_t            recurring_last_skipped_intervals;
  uint32_t            recurring_total_skipped_intervals;
  uint32_t            recurring_immediate_expire_count;
  uint32_t            recurring_catchup_count;
  int64_t             recurring_base_gnss_ns;
  uint64_t            recurring_period_gnss_ns;

  uint32_t            arm_vclock_raw;
  uint32_t            arm_delta_ticks;
  uint32_t            first_expire_now;
  bool                first_expire_recorded;

  // schedule_next() catch-up diagnostics.  These counters identify slots whose
  // deadlines were discovered already behind the ambient VCLOCK observation in
  // foreground/scheduler context instead of being reached by the normal CH2 IRQ
  // expiry path.  They are report-only; they do not alter scheduling policy.
  uint32_t            schedule_next_expired_count;
  uint32_t            schedule_next_late_max_ticks;
  uint32_t            schedule_next_last_late_ticks;
  uint32_t            schedule_next_last_now;
  uint32_t            schedule_next_last_deadline;
  uint32_t            schedule_next_last_dwt;
  uint32_t            service_late_count;
  uint32_t            service_late_max_ticks;

  // IRQ scan diagnostics.  These tell whether a slot was actually visible and
  // expirable when CH2 scanned the timed slot table.  If a slot is later caught
  // by schedule_next(), these fields show whether the IRQ path ever saw it due.
  uint32_t            irq_reached_count;
  uint32_t            irq_expired_by_irq_count;
  uint32_t            irq_late_max_ticks;
  uint32_t            irq_last_now;
  uint32_t            irq_last_dwt;
  uint32_t            irq_last_late_ticks;
  bool                irq_last_exact;

  // Arm/rearm diagnostics.  These answer the question: was this slot already
  // overdue when it was born or re-authored?  For deterministic absolute paths
  // the ambient VCLOCK read is diagnostic only; it does not participate in
  // deadline authorship.
  timepop_arm_source_t last_arm_source;
  uint32_t            last_arm_now;
  uint32_t            last_arm_deadline;
  int32_t             last_arm_delta_ticks;
  int64_t             last_arm_target_gnss_ns;
  uint32_t            last_arm_dwt;
  bool                last_arm_already_past;
  bool                last_arm_had_now;
  uint32_t            arm_already_past_count;
};


struct deferred_slot_t {
  // Dedicated non-timed foreground deferred lane.
  //
  // ASAP/ALAP callbacks are not TimePop scheduled slots and never own a
  // VCLOCK deadline.  Under the execution-class doctrine they are armed and
  // dispatched only in foreground.  The fixed mailbox remains allocation-free
  // and does not scan/mutate/reorder the timed slot table.
  //
  // pending     — a callback is waiting for scheduled-context dispatch.
  // dispatching — this entry's callback is currently running in foreground.
  //               If the same named callback is re-armed while it is running,
  //               pending is set again and the new request survives the
  //               dispatch epilogue for the next pass.
  volatile bool       pending;
  volatile bool       dispatching;
  timepop_handle_t    handle;          // pending request handle
  timepop_callback_t  callback;        // pending request callback
  void*               user_data;       // pending request user data
  char                name[MAX_TIMEPOP_NAME + 1];

  // The running callback and a newly re-armed pending callback may coexist in
  // this mailbox.  Keep their identities in independent owned buffers.
  timepop_handle_t    dispatch_handle; // currently-running request handle
  char                dispatch_name[MAX_TIMEPOP_NAME + 1];
  uint32_t            generation;
};

// ============================================================================
// Dispatch-time timed-slot mutation barrier
// ============================================================================
//
// Public timed TimePop APIs are valid from scheduled-context callbacks,
// including ASAP and ALAP. During a dispatch pass, user callbacks must not
// directly mutate the active timed-slot table or reprogram CH2 while TimePop
// is walking callback state. Such requests are copied into this fixed,
// allocation-free mutation queue and applied at explicit dispatch barriers
// after the current callback returns. The CH2 critical-callback pass holds all
// mutations until its same-event callbacks and recurring rearms are complete.
//
// Deferred ASAP/ALAP arming remains immediate in foreground because those lanes
// are fixed mailboxes, not timed slots, and do not call schedule_next().

enum class timepop_dispatch_phase_t : uint8_t {
  IDLE = 0,
  ASAP,
  TIMED,
  ALAP,
  APPLYING_MUTATIONS,
};

static_assert((uint32_t)timepop_dispatch_phase_t::IDLE ==
                  (uint32_t)timepop_dispatch_trace_phase_t::IDLE &&
              (uint32_t)timepop_dispatch_phase_t::ASAP ==
                  (uint32_t)timepop_dispatch_trace_phase_t::ASAP &&
              (uint32_t)timepop_dispatch_phase_t::TIMED ==
                  (uint32_t)timepop_dispatch_trace_phase_t::TIMED &&
              (uint32_t)timepop_dispatch_phase_t::ALAP ==
                  (uint32_t)timepop_dispatch_trace_phase_t::ALAP &&
              (uint32_t)timepop_dispatch_phase_t::APPLYING_MUTATIONS ==
                  (uint32_t)timepop_dispatch_trace_phase_t::APPLYING_MUTATIONS,
              "dispatch trace phase ABI must match TimePop dispatch phase");

static const char* dispatch_phase_str(timepop_dispatch_phase_t phase) {
  switch (phase) {
    case timepop_dispatch_phase_t::ASAP: return "ASAP";
    case timepop_dispatch_phase_t::TIMED: return "TIMED";
    case timepop_dispatch_phase_t::ALAP: return "ALAP";
    case timepop_dispatch_phase_t::APPLYING_MUTATIONS: return "APPLYING_MUTATIONS";
    default: return "IDLE";
  }
}

enum class timepop_dispatch_mutation_kind_t : uint8_t {
  NONE = 0,
  ARM_RELATIVE,
  ARM_ABSOLUTE,
  ARM_ANCHORED_ISR,
  ARM_ANCHORED_ISR_COUNTER32,
  CANCEL_HANDLE,
  CANCEL_NAME,
};

static const char* dispatch_mutation_kind_str(timepop_dispatch_mutation_kind_t kind) {
  switch (kind) {
    case timepop_dispatch_mutation_kind_t::ARM_RELATIVE: return "ARM_RELATIVE";
    case timepop_dispatch_mutation_kind_t::ARM_ABSOLUTE: return "ARM_ABSOLUTE";
    case timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR: return "ARM_ANCHORED_ISR";
    case timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR_COUNTER32: return "ARM_ANCHORED_ISR_COUNTER32";
    case timepop_dispatch_mutation_kind_t::CANCEL_HANDLE: return "CANCEL_HANDLE";
    case timepop_dispatch_mutation_kind_t::CANCEL_NAME: return "CANCEL_NAME";
    default: return "NONE";
  }
}

struct timepop_dispatch_mutation_t {
  timepop_dispatch_mutation_kind_t kind = timepop_dispatch_mutation_kind_t::NONE;
  timepop_handle_t reserved_handle = TIMEPOP_INVALID_HANDLE;
  timepop_handle_t cancel_handle = TIMEPOP_INVALID_HANDLE;

  uint64_t ns0 = 0;       // delay_ns / period_ns / recurring period
  int64_t  gnss0 = -1;    // target_gnss_ns / base_gnss_ns
  uint32_t u32_0 = 0;     // target_dwt / base_counter32

  bool recurring = false;
  bool isr_callback = false;
  bool rearm_in_isr = false;
  bool service_when_due = false;
  timepop_callback_t callback = nullptr;
  void* user_data = nullptr;
  char name[MAX_TIMEPOP_NAME + 1] = {};
  timepop_priority_t priority = TIMEPOP_PRIORITY_DEFAULT;
  timepop_dispatch_phase_t queued_phase = timepop_dispatch_phase_t::IDLE;
};

// ============================================================================
// State
// ============================================================================

static timepop_slot_t slots[MAX_SLOTS];
static deferred_slot_t asap_slots[MAX_ASAP_SLOTS];
static deferred_slot_t alap_slots[MAX_ALAP_SLOTS];
static volatile bool   timepop_pending = false;
static uint32_t        next_handle = 1;

static timepop_dispatch_mutation_t dispatch_mutations[MAX_DISPATCH_MUTATIONS];
static volatile uint32_t dispatch_mutation_count = 0;
static volatile uint32_t dispatch_depth = 0;
static volatile timepop_dispatch_phase_t dispatch_phase = timepop_dispatch_phase_t::IDLE;
static volatile bool dispatch_applying_mutations = false;

// Global idle DWT witness.  This symbol is intentionally exported so ISR-side
// clients may read the freshest foreground/thread-mode DWT shadow without
// calling into TimePop.  It is written only by the idle witness loop below.
volatile uint32_t g_timepop_idle_witness_shadow_dwt = 0;

volatile bool            g_timepop_idle_witness_running = false;
static volatile uint32_t diag_idle_witness_enter_count = 0;
static volatile uint32_t diag_idle_witness_exit_count = 0;
static volatile uint32_t diag_idle_witness_pending_exit_count = 0;
static volatile uint32_t diag_idle_witness_yield_count = 0;
static volatile uint32_t diag_idle_witness_last_enter_dwt = 0;
static volatile uint32_t diag_idle_witness_last_exit_dwt = 0;
static volatile uint64_t diag_idle_witness_total_cycles = 0;
static volatile uint32_t diag_idle_witness_last_residency_cycles = 0;
static volatile uint64_t diag_idle_witness_wall_cycles = 0;
static volatile uint32_t diag_idle_witness_wall_last_dwt = 0;
static volatile bool     diag_idle_witness_wall_initialized = false;

// ============================================================================
// Execution Trace — TimePop foreground breadcrumb adapter
// ============================================================================
//
// Generic storage/capture ownership lives in execution_trace.*.  TimePop is
// always foreground scheduled-context code; timed-slot lineage is the immutable
// fire_vclock_raw authored from the process_interrupt CH2 event.

static inline uint32_t timepop_current_ipsr(void) {
  uint32_t ipsr = 0U;
#if defined(__arm__)
  __asm__ volatile("mrs %0, ipsr" : "=r"(ipsr) :: "memory");
#endif
  return ipsr & 0x1FFU;
}

static inline uint32_t timepop_dispatch_trace_callback_address(
    timepop_callback_t callback) {
  return callback
      ? (uint32_t)reinterpret_cast<uintptr_t>(callback)
      : 0U;
}

static inline uint32_t timepop_dispatch_trace_lineage(
    timepop_dispatch_trace_kind_t kind,
    uint32_t slot_index) {
  if (slot_index >= MAX_SLOTS) return 0U;
  if (kind != timepop_dispatch_trace_kind_t::TIMED &&
      kind != timepop_dispatch_trace_kind_t::ISR_TIMED &&
      kind != timepop_dispatch_trace_kind_t::REARM) {
    return 0U;
  }
  return slots[slot_index].fire_vclock_raw;
}

#define TIMEPOP_DISPATCH_TRACE(stage, kind, slot_index, handle, callback,      \
                               slot_callback, user_data, name, aux)           \
  ZPNET_EXECUTION_TRACE(                                                       \
      execution_trace_context_t::FOREGROUND,                                  \
      (stage),                                                                 \
      (kind),                                                                  \
      (uint32_t)dispatch_phase,                                                \
      timepop_dispatch_trace_lineage((kind), (slot_index)),                   \
      (slot_index),                                                            \
      (handle),                                                                \
      timepop_dispatch_trace_callback_address((callback)),                    \
      timepop_dispatch_trace_callback_address((slot_callback)),               \
      (uint32_t)(uintptr_t)(user_data),                                        \
      (aux))

static uint32_t timepop_dispatch_trace_slot_flags(
    const timepop_slot_t& slot) {
  return (slot.active ? 1U : 0U) |
         (slot.expired ? 2U : 0U) |
         (slot.recurring ? 4U : 0U) |
         (slot.isr_callback ? 8U : 0U) |
         (slot.rearm_in_isr ? 16U : 0U);
}

// ============================================================================
// Diagnostics
// ============================================================================

static volatile uint32_t isr_fire_count     = 0;
static volatile uint32_t expired_count      = 0;
static volatile uint32_t phantom_count      = 0;

static volatile uint32_t diag_slots_high_water        = 0;
static volatile uint32_t diag_asap_slots_high_water   = 0;
static volatile uint32_t diag_alap_slots_high_water   = 0;
static volatile uint32_t diag_arm_failures            = 0;
static volatile uint32_t diag_named_replacements      = 0;
static volatile uint32_t diag_name_too_long           = 0;

static volatile uint32_t diag_asap_armed              = 0;
static volatile uint32_t diag_asap_dispatched         = 0;
static volatile uint32_t diag_asap_arm_failures       = 0;
static volatile uint32_t diag_asap_last_armed_dwt     = 0;
static volatile uint32_t diag_asap_last_dispatch_dwt  = 0;
static char              diag_asap_last_armed_name[MAX_TIMEPOP_NAME + 1] = {};
static volatile uint32_t diag_asap_replacements       = 0;
static volatile uint32_t diag_asap_cancelled          = 0;
static volatile uint32_t diag_asap_arm_while_dispatching = 0;

static volatile uint32_t diag_alap_armed              = 0;
static volatile uint32_t diag_alap_dispatched         = 0;
static volatile uint32_t diag_alap_arm_failures       = 0;
static volatile uint32_t diag_alap_last_armed_dwt     = 0;
static volatile uint32_t diag_alap_last_dispatch_dwt  = 0;
static char              diag_alap_last_armed_name[MAX_TIMEPOP_NAME + 1] = {};
static volatile uint32_t diag_alap_replacements       = 0;
static volatile uint32_t diag_alap_cancelled          = 0;
static volatile uint32_t diag_alap_arm_while_dispatching = 0;

static volatile uint32_t diag_dispatch_calls     = 0;
static volatile uint32_t diag_dispatch_callbacks = 0;

static volatile uint32_t diag_dispatch_depth_max = 0;
static volatile uint32_t diag_dispatch_mutation_queued = 0;
static volatile uint32_t diag_dispatch_mutation_applied = 0;
static volatile uint32_t diag_dispatch_mutation_apply_failures = 0;
static volatile uint32_t diag_dispatch_mutation_overflow = 0;
static volatile uint32_t diag_dispatch_mutation_high_water = 0;
static volatile uint32_t diag_dispatch_mutation_apply_passes = 0;
static volatile uint32_t diag_dispatch_mutation_schedule_next_calls = 0;
static volatile const char* diag_dispatch_mutation_last_kind = nullptr;
static volatile const char* diag_dispatch_mutation_last_context = nullptr;
static volatile const char* diag_dispatch_mutation_last_phase = nullptr;
static volatile uint32_t diag_dispatch_mutation_last_handle = 0;
static volatile uint32_t diag_dispatch_mutation_last_queue_depth = 0;
static volatile uint32_t diag_dispatch_timed_arm_queued = 0;
static volatile uint32_t diag_dispatch_cancel_queued = 0;
static volatile uint32_t diag_dispatch_mutation_coalesced = 0;
static volatile uint32_t diag_dispatch_mutation_cancel_applied = 0;
static volatile uint32_t diag_dispatch_mutation_cancel_noop = 0;
static volatile uint32_t diag_dispatch_mutation_cancel_failures = 0;
static volatile uint32_t diag_dispatch_mutation_arm_failures = 0;
static volatile uint32_t diag_dispatch_mutation_name_copies = 0;
static volatile uint32_t diag_dispatch_mutation_name_too_long = 0;

static volatile uint32_t diag_isr_count          = 0;
static volatile uint32_t diag_rearm_count        = 0;
static volatile uint32_t diag_heartbeat_rearms   = 0;
static volatile uint32_t diag_race_recoveries    = 0;
static volatile uint32_t diag_isr_callbacks      = 0;
static volatile uint32_t diag_isr_recurring_rearmed = 0;
static volatile uint32_t diag_isr_recurring_rearm_failures = 0;

static volatile uint32_t diag_schedule_next_calls_total = 0;
static volatile uint32_t diag_schedule_next_calls_from_dispatch = 0;
static volatile uint32_t diag_schedule_next_calls_from_other = 0;

// Scheduler pressure diagnostics.
//
// These counters classify scheduler lateness without changing behavior. A
// too-close deadline is not a corrupted event fact; it means TimePop refused to
// arm CH2 inside the unsafe compare race window. This surface lets us decide
// whether regular scheduled-context work is simply delayed as designed, or
// whether the scheduler itself is experiencing pressure/starvation.
static volatile bool     diag_schedule_pressure_supported = true;
static volatile uint32_t diag_schedule_next_body_cycles_last = 0;
static volatile uint32_t diag_schedule_next_body_cycles_max = 0;
static volatile uint32_t diag_schedule_next_arm_margin_ticks_last = 0;
static volatile uint32_t diag_schedule_next_arm_margin_ticks_min = UINT32_MAX;
static volatile uint32_t diag_schedule_next_arm_margin_ticks_max = 0;
static volatile uint32_t diag_schedule_next_final_safety_count = 0;
static volatile uint32_t diag_schedule_next_too_close_count = 0;
static volatile uint32_t diag_schedule_next_exact_no_irq_count = 0;
static volatile uint32_t diag_schedule_next_passed_count = 0;
static volatile uint32_t diag_schedule_next_invalid_time_count = 0;
static volatile uint32_t diag_schedule_next_too_close_max_ticks = 0;
static volatile uint32_t diag_schedule_next_passed_late_max_ticks = 0;
static volatile const char* diag_schedule_next_last_pressure_source = nullptr;
static char              diag_schedule_next_last_pressure_name[MAX_TIMEPOP_NAME + 1] = {};
static volatile uint32_t diag_schedule_next_last_pressure_deadline = 0;
static volatile uint32_t diag_schedule_next_last_pressure_now = 0;
static volatile uint32_t diag_schedule_next_last_pressure_distance_ticks = 0;
static volatile uint32_t diag_schedule_next_last_pressure_late_ticks = 0;

// Scheduled-context callback latency. This is intentionally distinct from
// event-fact latency. Regular work is allowed to run late; the question is
// whether the lateness stays bounded while timing facts remain safely captured.
static volatile uint32_t diag_timed_dispatch_latency_count = 0;
static volatile uint32_t diag_timed_dispatch_latency_last_cycles = 0;
static volatile uint32_t diag_timed_dispatch_latency_max_cycles = 0;
static volatile uint64_t diag_timed_dispatch_latency_cycles_sum = 0;
static volatile uint32_t diag_timed_dispatch_callback_body_last_cycles = 0;
static volatile uint32_t diag_timed_dispatch_callback_body_max_cycles = 0;
static char              diag_timed_dispatch_last_name[MAX_TIMEPOP_NAME + 1] = {};

// CH2 scheduler-entry diagnostics.
//
// TimePop no longer owns a private priority handoff.  These counters measure
// the direct CH2 scheduler pass invoked by process_interrupt's handoff tier.
static volatile uint32_t diag_ch2_direct_call_count = 0;
static volatile uint32_t diag_ch2_direct_body_cycles_last = 0;
static volatile uint32_t diag_ch2_direct_body_cycles_max = 0;
static volatile uint32_t diag_ch2_direct_last_event_counter32 = 0;
static volatile uint32_t diag_ch2_direct_last_event_dwt = 0;
static volatile uint32_t diag_ch2_handler_reject_count = 0;
static volatile uint32_t diag_ch2_handler_last_ipsr = 0;
static volatile uint32_t diag_ch2_reentry_reject_count = 0;
static volatile uint32_t diag_ch2_capture_loss_recover_count = 0;


// Normal precision fires should be authored by IRQ_CH2.  If schedule_next()
// discovers an already-past timed slot, TimePop still records and surfaces
// the fact instead of silently pretending it was a clean hardware fire.
static volatile uint32_t diag_schedule_next_expired_passes = 0;
static volatile uint32_t diag_schedule_next_expired_slots = 0;
static volatile uint32_t diag_schedule_next_late_max_ticks = 0;
static volatile uint32_t diag_schedule_next_last_expired_slot = UINT32_MAX;
static volatile uint32_t diag_schedule_next_last_expired_handle = 0;
static char              diag_schedule_next_last_expired_name[MAX_TIMEPOP_NAME + 1] = {};
static volatile uint32_t diag_schedule_next_last_expired_deadline = 0;
static volatile uint32_t diag_schedule_next_last_expired_now = 0;
static volatile uint32_t diag_schedule_next_last_expired_late_ticks = 0;
static volatile uint32_t diag_schedule_next_last_expired_dwt = 0;

// Missed-deadline quarantine.  TimePop must never attach the current CH2
// event DWT to a slot whose authored deadline is already in the past.  These
// counters surface slots that were cancelled or re-authored because their
// exact compare edge was missed.
static volatile uint32_t diag_missed_deadline_slots = 0;
static volatile uint32_t diag_missed_deadline_one_shot_cancelled = 0;
static volatile uint32_t diag_missed_deadline_recurring_rearmed = 0;
static volatile uint32_t diag_missed_deadline_recurring_rearm_failures = 0;
static volatile uint32_t diag_missed_deadline_too_close_count = 0;
static volatile uint32_t diag_missed_deadline_late_max_ticks = 0;
static volatile uint32_t diag_missed_deadline_last_slot = UINT32_MAX;
static volatile uint32_t diag_missed_deadline_last_handle = 0;
static char              diag_missed_deadline_last_name[MAX_TIMEPOP_NAME + 1] = {};
static volatile const char* diag_missed_deadline_last_source = nullptr;
static volatile uint32_t diag_missed_deadline_last_deadline = 0;
static volatile uint32_t diag_missed_deadline_last_now = 0;
static volatile uint32_t diag_missed_deadline_last_late_ticks = 0;
static volatile uint32_t diag_missed_deadline_last_dwt = 0;

// Last arm/rearm diagnostic, across all timed slots.  This is designed to
// catch timers that are created or re-authored into an already-past deadline.
static volatile uint32_t diag_arm_already_past_count = 0;
static volatile uint32_t diag_arm_last_slot = UINT32_MAX;
static volatile uint32_t diag_arm_last_handle = 0;
static char              diag_arm_last_name[MAX_TIMEPOP_NAME + 1] = {};
static volatile const char* diag_arm_last_source = nullptr;
static volatile uint32_t diag_arm_last_now = 0;
static volatile uint32_t diag_arm_last_deadline = 0;
static volatile int32_t  diag_arm_last_delta_ticks = 0;
static volatile int64_t  diag_arm_last_target_gnss_ns = -1;
static volatile uint32_t diag_arm_last_dwt = 0;
static volatile bool     diag_arm_last_already_past = false;
static volatile bool     diag_arm_last_had_now = false;

// IRQ scan audit for the 1 Hz phase grid and WITNESS_SCHEDULER.  This answers
// the subtle question: when CH2 fired for the shared 1 Hz deadline, was witness
// present and expirable, or did it become overdue through some other state path?
static volatile uint32_t diag_irq_grid_audit_count = 0;
static volatile uint32_t diag_irq_grid_last_now = 0;
static volatile uint32_t diag_irq_grid_last_dwt = 0;
static volatile uint32_t diag_irq_grid_onehz_due_count = 0;
static volatile uint32_t diag_irq_grid_onehz_expired_count = 0;
static volatile uint32_t diag_irq_grid_witness_slot = UINT32_MAX;
static volatile uint32_t diag_irq_grid_witness_handle = 0;
static volatile bool     diag_irq_grid_witness_seen = false;
static volatile bool     diag_irq_grid_witness_active = false;
static volatile bool     diag_irq_grid_witness_expired_before = false;
static volatile bool     diag_irq_grid_witness_reached_before = false;
static volatile bool     diag_irq_grid_witness_passed_before = false;
static volatile bool     diag_irq_grid_witness_expired_by_irq = false;
static volatile uint32_t diag_irq_grid_witness_deadline = 0;
static volatile uint32_t diag_irq_grid_witness_distance_ticks = 0;
static volatile uint32_t diag_irq_grid_witness_late_ticks = 0;
static volatile uint32_t diag_irq_grid_witness_missed_count = 0;
static volatile uint32_t diag_irq_grid_witness_not_active_count = 0;
static volatile uint32_t diag_irq_grid_witness_already_expired_count = 0;

static volatile uint32_t diag_irq_expired_slots = 0;
static volatile uint32_t diag_irq_exact_deadline_slots = 0;
static volatile uint32_t diag_irq_late_deadline_slots = 0;
static volatile uint32_t diag_irq_late_max_ticks = 0;
static volatile uint32_t diag_irq_event_gnss_mismatch_count = 0;
static volatile int64_t  diag_irq_event_gnss_last_delta_ns = 0;

// Epoch changes rebase the VCLOCK synthetic coordinate system. Existing
// timed deadlines must not survive that boundary; recurring slots are
// re-authored into the new epoch and one-shot timed slots are cancelled.
static volatile uint32_t diag_epoch_change_count = 0;
static volatile uint32_t diag_epoch_last_sequence = 0;
static volatile uint32_t diag_epoch_timed_slots_seen = 0;
static volatile uint32_t diag_epoch_recurring_rearmed = 0;
static volatile uint32_t diag_epoch_recurring_rearm_failures = 0;
static volatile uint32_t diag_epoch_one_shot_cancelled = 0;
static volatile uint32_t diag_epoch_expired_cleared = 0;
static volatile uint32_t diag_epoch_asap_left_active = 0;
static volatile uint32_t diag_epoch_alap_left_active = 0;

static volatile uint32_t diag_deadline_negative_offset = 0;
static volatile int64_t  diag_deadline_last_target_gnss_ns = -1;
static volatile int64_t  diag_deadline_last_anchor_pps_gnss_ns = -1;
static volatile int64_t  diag_deadline_last_ns_from_anchor = 0;

// Anchor/deadline forensic surface.
//
// TimePop's scheduling contract depends on time_anchor_snapshot() being lawful
// at the exact places where slots are armed, rearmed, and rebuilt across an
// epoch change.  These counters make that contract visible before any future
// process_time retirement attempt changes anchor ownership.
static volatile uint32_t diag_anchor_snapshot_count = 0;
static volatile uint32_t diag_anchor_snapshot_ok_count = 0;
static volatile uint32_t diag_anchor_snapshot_not_ok_count = 0;
static volatile uint32_t diag_anchor_snapshot_invalid_count = 0;
static volatile uint32_t diag_anchor_snapshot_zero_pps_count = 0;
static volatile uint32_t diag_anchor_snapshot_zero_cps_count = 0;
static volatile const char* diag_anchor_snapshot_last_context = nullptr;
static volatile const char* diag_anchor_snapshot_last_bad_context = nullptr;
static volatile bool     diag_anchor_snapshot_last_ok = false;
static volatile bool     diag_anchor_snapshot_last_valid = false;
static volatile uint32_t diag_anchor_snapshot_last_pps_count = 0;
static volatile uint32_t diag_anchor_snapshot_last_dwt_at_pps = 0;
static volatile uint32_t diag_anchor_snapshot_last_cycles_per_s = 0;
static volatile uint32_t diag_anchor_snapshot_last_qtimer_at_pps = 0;
static volatile uint32_t diag_anchor_snapshot_last_counter32_at_pps_vclock = 0;

static volatile uint32_t diag_deadline_convert_count = 0;
static volatile uint32_t diag_deadline_convert_success_count = 0;
static volatile uint32_t diag_deadline_fail_no_anchor = 0;
static volatile uint32_t diag_deadline_fail_invalid_anchor = 0;
static volatile uint32_t diag_deadline_fail_zero_pps_count = 0;
static volatile uint32_t diag_deadline_fail_range = 0;
static volatile uint32_t diag_deadline_last_deadline = 0;
static volatile const char* diag_deadline_last_failure = nullptr;
static volatile bool     diag_deadline_last_anchor_ok = false;
static volatile bool     diag_deadline_last_anchor_valid = false;
static volatile uint32_t diag_deadline_last_anchor_pps_count = 0;
static volatile uint32_t diag_deadline_last_anchor_qtimer_at_pps = 0;
static volatile uint32_t diag_deadline_last_anchor_dwt_at_pps = 0;
static volatile uint32_t diag_deadline_last_anchor_cycles_per_s = 0;

static volatile bool     diag_epoch_last_anchor_ok = false;
static volatile bool     diag_epoch_last_anchor_valid = false;
static volatile uint32_t diag_epoch_last_anchor_pps_count = 0;
static volatile uint32_t diag_epoch_last_anchor_dwt_at_pps = 0;
static volatile uint32_t diag_epoch_last_anchor_cycles_per_s = 0;
static volatile uint32_t diag_epoch_last_anchor_qtimer_at_pps = 0;
static volatile uint32_t diag_epoch_last_anchor_counter32_at_pps_vclock = 0;
static volatile uint32_t diag_epoch_last_schedule_next_calls_before = 0;
static volatile uint32_t diag_epoch_last_schedule_next_calls_after = 0;



// Compact allocation-free health snapshot for the transport PPS heartbeat.
// Keep this local ABI scalar-only so D0 liveness never depends on Payload or
// TimePop command/report machinery.
struct timepop_health_snapshot_t {
  uint32_t active_count = 0;
  bool     pending = false;
  uint32_t dispatch_depth = 0;
  uint32_t dispatch_phase = 0;

  uint32_t isr_count = 0;
  uint32_t isr_callbacks = 0;
  uint32_t expired_count = 0;
  uint32_t dispatch_calls = 0;
  uint32_t dispatch_callbacks = 0;

  uint32_t arm_failures = 0;
  uint32_t schedule_next_calls_total = 0;
  uint32_t schedule_next_too_close_count = 0;
  uint32_t schedule_next_passed_count = 0;
  uint32_t missed_deadline_slots = 0;

  uint32_t dispatch_mutation_count = 0;
  uint32_t dispatch_mutation_overflow = 0;

  bool     idle_witness_running = false;
  uint32_t idle_witness_shadow_dwt = 0;
  uint32_t idle_witness_enter_count = 0;
  uint32_t idle_witness_exit_count = 0;
  uint32_t idle_witness_pending_exit_count = 0;
  uint32_t idle_witness_yield_count = 0;
  uint32_t idle_witness_last_residency_cycles = 0;
};


// ============================================================================
// Forward declarations
// ============================================================================
//
// Keep all private prototypes here, after constants/types/state exist and before
// helper definitions begin.  This lets the implementation below be grouped by
// conceptual layer without C++ declaration-order surprises.

static void schedule_next(void);

static void timepop_record_anchor_snapshot(const time_anchor_snapshot_t& snap,
                                           const char* context);
static time_anchor_snapshot_t timepop_anchor_snapshot(const char* context);

static inline uint32_t vclock_count(void);
static inline bool deadline_exact(uint32_t deadline, uint32_t now);
static inline bool deadline_passed(uint32_t deadline, uint32_t now);
static inline bool deadline_reached_or_passed(uint32_t deadline, uint32_t now);
static inline uint32_t deadline_lateness_ticks(uint32_t deadline, uint32_t now);
static inline uint32_t ns_to_ticks(uint64_t ns);
static bool period_ns_to_exact_ticks(uint64_t period_ns, uint32_t& out_ticks);

static inline void update_slot_high_water(void);
static inline void update_deferred_high_water(deferred_slot_t* slots_buf,
                                              uint32_t max_slots,
                                              volatile uint32_t& high_water);
static inline bool deferred_entry_occupied(const deferred_slot_t& slot);
static inline bool deferred_name_equals(const deferred_slot_t& slot,
                                        const char* name);
static inline bool deferred_any_pending(const deferred_slot_t* slots_buf,
                                        uint32_t max_slots);
static uint32_t deferred_pending_count(const deferred_slot_t* slots_buf,
                                       uint32_t max_slots);
static uint32_t deferred_dispatching_count(const deferred_slot_t* slots_buf,
                                           uint32_t max_slots);
static uint32_t deferred_occupied_count(const deferred_slot_t* slots_buf,
                                        uint32_t max_slots);
static uint32_t deferred_cancel_pending_by_name_unlocked(deferred_slot_t* slots_buf,
                                                         uint32_t max_slots,
                                                         const char* name,
                                                         volatile uint32_t& cancelled_count);
static bool deferred_cancel_pending_by_handle_unlocked(deferred_slot_t* slots_buf,
                                                       uint32_t max_slots,
                                                       timepop_handle_t handle,
                                                       volatile uint32_t& cancelled_count);
static inline void deferred_clear_if_idle(deferred_slot_t& slot);
static inline timepop_handle_t allocate_handle_unlocked(void);
static inline void update_max_u32(volatile uint32_t& target, uint32_t value);
static inline uint32_t slot_index_for(const timepop_slot_t& slot);
static inline int32_t signed_deadline_delta_ticks(uint32_t deadline,
                                                  uint32_t now,
                                                  bool& already_past);
static inline bool slot_name_equals(const timepop_slot_t& slot, const char* name);
static inline bool slot_is_one_hz_recurring(const timepop_slot_t& slot);
static inline void note_named_replacement(const char* name);
static bool retire_existing_named_slots(const char* name);

static inline int64_t time_anchor_latest_pps_gnss_ns(const time_anchor_snapshot_t& snap);
static bool phase_locked_next_target_gnss_ns(uint64_t period_ns,
                                             const time_anchor_snapshot_t& snap,
                                             int64_t now_gnss_ns,
                                             int64_t& out_target_gnss_ns);
static bool anchored_next_target_gnss_ns(int64_t base_gnss_ns,
                                         uint64_t period_ns,
                                         int64_t now_gnss_ns,
                                         int64_t& out_target_gnss_ns,
                                         uint32_t* out_skipped_intervals);
static bool gnss_ns_to_vclock_deadline(int64_t target_gnss_ns,
                                       const time_anchor_snapshot_t& snap,
                                       uint32_t& out_deadline);
static int64_t vclock_to_gnss_ns(uint32_t vclock_raw,
                                 const time_anchor_snapshot_t& snap);
static uint32_t predict_dwt_at_deadline(uint32_t deadline, bool& valid);

static void record_slot_arm_diag(timepop_slot_t& slot,
                                 timepop_arm_source_t source,
                                 bool has_now,
                                 uint32_t now,
                                 int64_t target_gnss_ns);

static bool configure_phase_locked_recurring_slot(timepop_slot_t& slot,
                                                  uint64_t period_ns);
static bool configure_anchored_recurring_slot(timepop_slot_t& slot,
                                              int64_t base_gnss_ns,
                                              uint64_t period_ns,
                                              timepop_arm_source_t source);
static bool configure_anchored_recurring_slot_from_counter32(timepop_slot_t& slot,
                                                             int64_t base_gnss_ns,
                                                             uint32_t base_counter32,
                                                             uint64_t period_ns,
                                                             timepop_arm_source_t source);
static bool rearm_counter32_anchored_recurring_slot_from_event(timepop_slot_t& slot,
                                                               uint32_t fire_vclock_raw,
                                                               timepop_arm_source_t source);
static bool rearm_recurring_slot_for_epoch(timepop_slot_t& slot);
static bool rearm_recurring_slot_from_irq(timepop_slot_t& slot,
                                          uint32_t fire_vclock_raw,
                                          int64_t fire_gnss_ns,
                                          const time_anchor_snapshot_t& snap);
static bool timepop_quarantine_missed_deadline(timepop_slot_t& slot,
                                               uint32_t now,
                                               uint32_t dwt,
                                               const char* source,
                                               bool too_close);

static inline void slot_capture(timepop_slot_t& slot,
                                uint32_t fire_vclock_raw,
                                uint32_t fire_dwt_cyccnt,
                                int64_t fire_gnss_ns,
                                const time_anchor_snapshot_t& snap,
                                timepop_fire_capture_source_t source);
static inline void expire_slot_with_capture(timepop_slot_t& slot,
                                            uint32_t fire_vclock_raw,
                                            uint32_t fire_dwt_cyccnt,
                                            const time_anchor_snapshot_t& snap,
                                            timepop_fire_capture_source_t source);
static inline void slot_build_ctx(const timepop_slot_t& slot,
                                  timepop_ctx_t& ctx);
static inline void slot_build_diag(const timepop_slot_t& slot,
                                   uint32_t dwt_at_isr_entry,
                                   timepop_diag_t& diag);

static timepop_handle_t arm_anchored_recurring_isr_internal(int64_t base_gnss_ns,
                                                            uint64_t period_gnss_ns,
                                                            timepop_callback_t callback,
                                                            void* user_data,
                                                            const char* name,
                                                            timepop_priority_t priority,
                                                            timepop_handle_t forced_handle = TIMEPOP_INVALID_HANDLE);
static timepop_handle_t arm_anchored_recurring_isr_from_counter32_internal(int64_t base_gnss_ns,
                                                                           uint32_t base_counter32,
                                                                           uint64_t period_gnss_ns,
                                                                           timepop_callback_t callback,
                                                                           void* user_data,
                                                                           const char* name,
                                                                           timepop_priority_t priority,
                                                                           timepop_handle_t forced_handle = TIMEPOP_INVALID_HANDLE);
static timepop_handle_t arm_absolute_slot_internal(int64_t target_gnss_ns,
                                                   bool recurring,
                                                   uint64_t recurring_period_gnss_ns,
                                                   timepop_callback_t callback,
                                                   void* user_data,
                                                   const char* name,
                                                   bool isr_callback,
                                                   uint32_t target_dwt,
                                                   timepop_priority_t priority,
                                                   timepop_handle_t forced_handle = TIMEPOP_INVALID_HANDLE);
static timepop_handle_t arm_relative_slot_internal(uint64_t delay_gnss_ns,
                                                   bool recurring,
                                                   timepop_callback_t callback,
                                                   void* user_data,
                                                   const char* name,
                                                   bool isr_callback,
                                                   bool rearm_in_isr,
                                                   timepop_priority_t priority,
                                                   timepop_handle_t forced_handle = TIMEPOP_INVALID_HANDLE,
                                                   bool service_when_due = false);

static bool timepop_should_queue_dispatch_mutation(void);
static timepop_handle_t queue_dispatch_relative_arm(uint64_t delay_gnss_ns,
                                                    bool recurring,
                                                    timepop_callback_t callback,
                                                    void* user_data,
                                                    const char* name,
                                                    bool isr_callback,
                                                    bool rearm_in_isr,
                                                    timepop_priority_t priority,
                                                    bool service_when_due = false);
static timepop_handle_t queue_dispatch_absolute_arm(int64_t target_gnss_ns,
                                                    bool recurring,
                                                    uint64_t recurring_period_gnss_ns,
                                                    timepop_callback_t callback,
                                                    void* user_data,
                                                    const char* name,
                                                    bool isr_callback,
                                                    uint32_t target_dwt,
                                                    timepop_priority_t priority);
static timepop_handle_t queue_dispatch_anchored_isr_arm(int64_t base_gnss_ns,
                                                        uint64_t period_gnss_ns,
                                                        timepop_callback_t callback,
                                                        void* user_data,
                                                        const char* name,
                                                        timepop_priority_t priority);
static timepop_handle_t queue_dispatch_anchored_isr_counter32_arm(int64_t base_gnss_ns,
                                                                  uint32_t base_counter32,
                                                                  uint64_t period_gnss_ns,
                                                                  timepop_callback_t callback,
                                                                  void* user_data,
                                                                  const char* name,
                                                                  timepop_priority_t priority);
static bool queue_dispatch_cancel_handle(timepop_handle_t handle);
static bool queue_dispatch_cancel_name(const char* name);
static void timepop_dispatch_enter(timepop_dispatch_phase_t phase);
static void timepop_dispatch_set_phase(timepop_dispatch_phase_t phase);
static void timepop_dispatch_leave(void);
static void timepop_apply_dispatch_mutations(const char* context);
static void timepop_idle_witness_spin_until_pending(void);
// ============================================================================
// Dispatch-time mutation barrier helpers
// ============================================================================

static bool timepop_should_queue_dispatch_mutation(void) {
  return dispatch_depth != 0 && !dispatch_applying_mutations;
}

// These ownership helpers run only in foreground and never call a client or
// yield. Interrupt capture does not write dispatch_depth or dispatch_phase.
// Preserve compiler ordering at the ownership boundaries without masking
// Priority-16 VCLOCK. Queue mutations and timer hardware retain their guards.
static void timepop_dispatch_enter(timepop_dispatch_phase_t phase) {
  __asm volatile("" ::: "memory");
  dispatch_depth++;
  if (dispatch_depth > diag_dispatch_depth_max) {
    diag_dispatch_depth_max = dispatch_depth;
  }
  dispatch_phase = phase;
  __asm volatile("" ::: "memory");
}

static void timepop_dispatch_set_phase(timepop_dispatch_phase_t phase) {
  __asm volatile("" ::: "memory");
  dispatch_phase = phase;
  __asm volatile("" ::: "memory");
}

static void timepop_dispatch_leave(void) {
  __asm volatile("" ::: "memory");
  if (dispatch_depth != 0) dispatch_depth--;
  if (dispatch_depth == 0) dispatch_phase = timepop_dispatch_phase_t::IDLE;
  __asm volatile("" ::: "memory");
}


static bool dispatch_mutation_is_arm(timepop_dispatch_mutation_kind_t kind) {
  return kind == timepop_dispatch_mutation_kind_t::ARM_RELATIVE ||
         kind == timepop_dispatch_mutation_kind_t::ARM_ABSOLUTE ||
         kind == timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR ||
         kind == timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR_COUNTER32;
}

static bool dispatch_mutation_copy_name(timepop_dispatch_mutation_t& m,
                                        const char* name) {
  if (!timepop_copy_name(m.name, name)) {
    diag_dispatch_mutation_name_too_long++;
    diag_name_too_long++;
    return false;
  }
  if (m.name[0]) diag_dispatch_mutation_name_copies++;
  return true;
}

static inline const char* dispatch_mutation_name_or_null(
    const timepop_dispatch_mutation_t& m) {
  return m.name[0] ? m.name : nullptr;
}

static bool dispatch_mutation_name_equals(const timepop_dispatch_mutation_t& m,
                                          const char* name) {
  if (!name || !*name || !m.name[0]) return false;
  return strcmp(m.name, name) == 0;
}

static void dispatch_mutation_remove_at_unlocked(uint32_t index) {
  if (index >= dispatch_mutation_count) return;
  for (uint32_t i = index + 1U; i < dispatch_mutation_count; i++) {
    dispatch_mutations[i - 1U] = dispatch_mutations[i];
  }
  dispatch_mutation_count--;
  dispatch_mutations[dispatch_mutation_count] = timepop_dispatch_mutation_t{};
  diag_dispatch_mutation_last_queue_depth = dispatch_mutation_count;
  diag_dispatch_mutation_coalesced++;
}

static void dispatch_mutation_coalesce_for_arm_unlocked(const char* name) {
  if (!name || !*name) return;

  // A queued ARM of a named timed slot performs the normal singleton
  // replacement when applied, including retirement of an existing same-named
  // timed slot and any pending same-named deferred request.  Therefore a
  // queued CANCEL_NAME for the same name immediately before the ARM is
  // redundant and only burns queue capacity.
  for (int32_t i = (int32_t)dispatch_mutation_count - 1; i >= 0; i--) {
    if (dispatch_mutations[i].kind == timepop_dispatch_mutation_kind_t::CANCEL_NAME &&
        dispatch_mutation_name_equals(dispatch_mutations[i], name)) {
      dispatch_mutation_remove_at_unlocked((uint32_t)i);
    }
  }
}

static void dispatch_mutation_coalesce_for_cancel_name_unlocked(const char* name) {
  if (!name || !*name) return;

  // CANCEL_NAME is idempotent.  If a same-named ARM is still queued but not yet
  // installed, remove that ARM instead of queuing a future cancel for it.  This
  // preserves the user's postcondition while preventing bursty cancel+arm
  // traffic from exhausting the fixed mutation queue.  Duplicate same-name
  // cancels also collapse to a single queued cancel.
  for (int32_t i = (int32_t)dispatch_mutation_count - 1; i >= 0; i--) {
    if (!dispatch_mutation_name_equals(dispatch_mutations[i], name)) continue;

    if (dispatch_mutation_is_arm(dispatch_mutations[i].kind) ||
        dispatch_mutations[i].kind == timepop_dispatch_mutation_kind_t::CANCEL_NAME) {
      dispatch_mutation_remove_at_unlocked((uint32_t)i);
    }
  }
}

static bool dispatch_mutation_coalesce_for_cancel_handle_unlocked(timepop_handle_t handle) {
  if (handle == TIMEPOP_INVALID_HANDLE) return false;

  for (int32_t i = (int32_t)dispatch_mutation_count - 1; i >= 0; i--) {
    if (!dispatch_mutation_is_arm(dispatch_mutations[i].kind)) continue;
    if (dispatch_mutations[i].reserved_handle != handle) continue;

    dispatch_mutation_remove_at_unlocked((uint32_t)i);
    diag_dispatch_mutation_cancel_applied++;
    return true;
  }

  return false;
}

static timepop_handle_t queue_dispatch_arm_mutation(timepop_dispatch_mutation_t m) {
  if (!m.callback) return TIMEPOP_INVALID_HANDLE;

  const uint32_t saved = critical_enter();
  if (dispatch_mutation_count >= MAX_DISPATCH_MUTATIONS) {
    diag_dispatch_mutation_overflow++;
    diag_arm_failures++;
    critical_exit(saved);
    return TIMEPOP_INVALID_HANDLE;
  }

  dispatch_mutation_coalesce_for_arm_unlocked(m.name);

  const timepop_handle_t h = allocate_handle_unlocked();
  m.reserved_handle = h;
  m.queued_phase = dispatch_phase;
  dispatch_mutations[dispatch_mutation_count++] = m;
  if (dispatch_mutation_count > diag_dispatch_mutation_high_water) {
    diag_dispatch_mutation_high_water = dispatch_mutation_count;
  }
  diag_dispatch_mutation_queued++;
  diag_dispatch_timed_arm_queued++;
  diag_dispatch_mutation_last_kind = dispatch_mutation_kind_str(m.kind);
  diag_dispatch_mutation_last_phase = dispatch_phase_str(m.queued_phase);
  diag_dispatch_mutation_last_handle = h;
  diag_dispatch_mutation_last_queue_depth = dispatch_mutation_count;
  critical_exit(saved);
  return h;
}

static bool queue_dispatch_non_arm_mutation(timepop_dispatch_mutation_t m) {
  const uint32_t saved = critical_enter();

  if (m.kind == timepop_dispatch_mutation_kind_t::CANCEL_NAME) {
    dispatch_mutation_coalesce_for_cancel_name_unlocked(m.name);
  } else if (m.kind == timepop_dispatch_mutation_kind_t::CANCEL_HANDLE) {
    if (dispatch_mutation_coalesce_for_cancel_handle_unlocked(m.cancel_handle)) {
      diag_dispatch_mutation_queued++;
      diag_dispatch_cancel_queued++;
      diag_dispatch_mutation_last_kind = dispatch_mutation_kind_str(m.kind);
      diag_dispatch_mutation_last_phase = dispatch_phase_str(dispatch_phase);
      diag_dispatch_mutation_last_handle = m.cancel_handle;
      diag_dispatch_mutation_last_queue_depth = dispatch_mutation_count;
      critical_exit(saved);
      return true;
    }
  }

  if (dispatch_mutation_count >= MAX_DISPATCH_MUTATIONS) {
    diag_dispatch_mutation_overflow++;
    critical_exit(saved);
    return false;
  }

  m.queued_phase = dispatch_phase;
  dispatch_mutations[dispatch_mutation_count++] = m;
  if (dispatch_mutation_count > diag_dispatch_mutation_high_water) {
    diag_dispatch_mutation_high_water = dispatch_mutation_count;
  }
  diag_dispatch_mutation_queued++;
  diag_dispatch_cancel_queued++;
  diag_dispatch_mutation_last_kind = dispatch_mutation_kind_str(m.kind);
  diag_dispatch_mutation_last_phase = dispatch_phase_str(m.queued_phase);
  diag_dispatch_mutation_last_handle =
      (m.kind == timepop_dispatch_mutation_kind_t::CANCEL_HANDLE)
          ? m.cancel_handle
          : 0;
  diag_dispatch_mutation_last_queue_depth = dispatch_mutation_count;
  critical_exit(saved);
  return true;
}

static timepop_handle_t queue_dispatch_relative_arm(uint64_t delay_gnss_ns,
                                                    bool recurring,
                                                    timepop_callback_t callback,
                                                    void* user_data,
                                                    const char* name,
                                                    bool isr_callback,
                                                    bool rearm_in_isr,
                                                    timepop_priority_t priority,
                                                    bool service_when_due) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (rearm_in_isr && (!recurring || !isr_callback)) return TIMEPOP_INVALID_HANDLE;
  if (service_when_due && (!recurring || isr_callback || rearm_in_isr)) __builtin_trap();

  timepop_dispatch_mutation_t m{};
  m.kind = timepop_dispatch_mutation_kind_t::ARM_RELATIVE;
  m.ns0 = delay_gnss_ns;
  m.recurring = recurring;
  m.isr_callback = isr_callback;
  m.rearm_in_isr = rearm_in_isr;
  m.service_when_due = service_when_due;
  m.callback = callback;
  m.user_data = user_data;
  if (!dispatch_mutation_copy_name(m, name)) return TIMEPOP_INVALID_HANDLE;
  m.priority = priority;
  return queue_dispatch_arm_mutation(m);
}

static timepop_handle_t queue_dispatch_absolute_arm(int64_t target_gnss_ns,
                                                    bool recurring,
                                                    uint64_t recurring_period_gnss_ns,
                                                    timepop_callback_t callback,
                                                    void* user_data,
                                                    const char* name,
                                                    bool isr_callback,
                                                    uint32_t target_dwt,
                                                    timepop_priority_t priority) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (target_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;

  timepop_dispatch_mutation_t m{};
  m.kind = timepop_dispatch_mutation_kind_t::ARM_ABSOLUTE;
  m.ns0 = recurring_period_gnss_ns;
  m.gnss0 = target_gnss_ns;
  m.u32_0 = target_dwt;
  m.recurring = recurring;
  m.isr_callback = isr_callback;
  m.callback = callback;
  m.user_data = user_data;
  if (!dispatch_mutation_copy_name(m, name)) return TIMEPOP_INVALID_HANDLE;
  m.priority = priority;
  return queue_dispatch_arm_mutation(m);
}

static timepop_handle_t queue_dispatch_anchored_isr_arm(int64_t base_gnss_ns,
                                                        uint64_t period_gnss_ns,
                                                        timepop_callback_t callback,
                                                        void* user_data,
                                                        const char* name,
                                                        timepop_priority_t priority) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (base_gnss_ns <= 0 || period_gnss_ns == 0) return TIMEPOP_INVALID_HANDLE;

  timepop_dispatch_mutation_t m{};
  m.kind = timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR;
  m.ns0 = period_gnss_ns;
  m.gnss0 = base_gnss_ns;
  m.callback = callback;
  m.user_data = user_data;
  if (!dispatch_mutation_copy_name(m, name)) return TIMEPOP_INVALID_HANDLE;
  m.priority = priority;
  return queue_dispatch_arm_mutation(m);
}

static timepop_handle_t queue_dispatch_anchored_isr_counter32_arm(int64_t base_gnss_ns,
                                                                  uint32_t base_counter32,
                                                                  uint64_t period_gnss_ns,
                                                                  timepop_callback_t callback,
                                                                  void* user_data,
                                                                  const char* name,
                                                                  timepop_priority_t priority) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (base_gnss_ns <= 0 || period_gnss_ns == 0) return TIMEPOP_INVALID_HANDLE;

  timepop_dispatch_mutation_t m{};
  m.kind = timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR_COUNTER32;
  m.ns0 = period_gnss_ns;
  m.gnss0 = base_gnss_ns;
  m.u32_0 = base_counter32;
  m.callback = callback;
  m.user_data = user_data;
  if (!dispatch_mutation_copy_name(m, name)) return TIMEPOP_INVALID_HANDLE;
  m.priority = priority;
  return queue_dispatch_arm_mutation(m);
}

static bool queue_dispatch_cancel_handle(timepop_handle_t handle) {
  if (handle == TIMEPOP_INVALID_HANDLE) return false;
  timepop_dispatch_mutation_t m{};
  m.kind = timepop_dispatch_mutation_kind_t::CANCEL_HANDLE;
  m.cancel_handle = handle;
  return queue_dispatch_non_arm_mutation(m);
}

static bool queue_dispatch_cancel_name(const char* name) {
  if (!name || !*name) return false;
  timepop_dispatch_mutation_t m{};
  m.kind = timepop_dispatch_mutation_kind_t::CANCEL_NAME;
  if (!dispatch_mutation_copy_name(m, name)) return false;
  return queue_dispatch_non_arm_mutation(m);
}

static inline void timepop_idle_witness_note_wall_cycles(uint32_t now_dwt) {
  if (!diag_idle_witness_wall_initialized) {
    diag_idle_witness_wall_last_dwt = now_dwt;
    diag_idle_witness_wall_initialized = true;
    return;
  }

  diag_idle_witness_wall_cycles +=
      (uint64_t)(uint32_t)(now_dwt - diag_idle_witness_wall_last_dwt);
  diag_idle_witness_wall_last_dwt = now_dwt;
}

// Foreground owns registration and evaluation. Entries live until reboot.
static constexpr uint32_t MAX_FOREGROUND_READY_CLIENTS = 8U;
struct timepop_foreground_ready_client_t {
  timepop_foreground_ready_fn callback;
  timepop_foreground_service_fn service;
  void* user_data;
};
static timepop_foreground_ready_client_t foreground_ready_clients[MAX_FOREGROUND_READY_CLIENTS]{};
static uint32_t foreground_ready_count = 0U;
static bool foreground_ready_evaluating = false;

static void timepop_register_foreground_client(
    timepop_foreground_ready_fn callback,
    timepop_foreground_service_fn service, void* user_data) {
  if (timepop_current_ipsr() != 0U || dispatch_depth != 0U ||
      foreground_ready_evaluating || !callback ||
      foreground_ready_count == MAX_FOREGROUND_READY_CLIENTS) {
    __builtin_trap();
  }
  for (uint32_t i = 0U; i < foreground_ready_count; ++i) {
    if (foreground_ready_clients[i].callback == callback &&
        foreground_ready_clients[i].user_data == user_data) __builtin_trap();
  }
  foreground_ready_clients[foreground_ready_count++] = {callback, service, user_data};
}

void timepop_register_foreground_ready(timepop_foreground_ready_fn callback,
                                       void* user_data) {
  // Explicit wake-only registration retains the existing API contract.
  timepop_register_foreground_client(callback, nullptr, user_data);
}

void timepop_register_foreground_service(timepop_foreground_ready_fn ready,
                                         timepop_foreground_service_fn service,
                                         void* user_data) {
  if (!service) __builtin_trap();
  timepop_register_foreground_client(ready, service, user_data);
}

static bool timepop_foreground_client_ready(void) {
  if (foreground_ready_evaluating) __builtin_trap();
  foreground_ready_evaluating = true;
  bool ready = false;
  for (uint32_t i = 0U; i < foreground_ready_count; ++i) {
    const auto& client = foreground_ready_clients[i];
    if (client.callback(client.user_data)) {
      ready = true;
      break;
    }
  }
  foreground_ready_evaluating = false;
  return ready;
}

static bool timepop_service_foreground_clients(void) {
  if (timepop_current_ipsr() != 0U || dispatch_depth != 0U ||
      foreground_ready_evaluating || g_timepop_idle_witness_running) {
    __builtin_trap();
  }
  foreground_ready_evaluating = true;
  bool serviced = false;
  for (uint32_t i = 0U; i < foreground_ready_count; ++i) {
    // Yield newly arrived capture/scheduler work to the ordinary loop. Never
    // mask an interrupt to make the check and service indivisible: a service
    // is bounded foreground work and remains preemptible by CLOCKS throughout.
    if (timepop_pending || process_interrupt_foreground_pending()) break;
    const auto& client = foreground_ready_clients[i];
    if (!client.service || !client.callback(client.user_data)) continue;
    if (timepop_pending || process_interrupt_foreground_pending()) break;
    client.service(client.user_data);
    serviced = true;
  }
  foreground_ready_evaluating = false;
  return serviced;
}

static void timepop_idle_witness_spin_until_pending(void) {
  if (!TIMEPOP_IDLE_DWT_WITNESS_ENABLED) return;

  const uint32_t enter_dwt = ARM_DWT_CYCCNT;
  timepop_idle_witness_note_wall_cycles(enter_dwt);
  diag_idle_witness_enter_count++;
  diag_idle_witness_last_enter_dwt = enter_dwt;
  g_timepop_idle_witness_running = true;

  for (;;) {
    // Read first, then test the dispatch-pending bit, and only then publish
    // the shadow.  If an interrupt sets timepop_pending between the read and
    // the test, the value we publish is still pre-interrupt evidence.  If the
    // interrupt already happened before the read, pending is true and we do
    // not overwrite the last pre-interrupt shadow with a post-interrupt value.
    const uint32_t dwt = ARM_DWT_CYCCNT;
    // Registered clients can become ready without a CH2 event or interrupt
    // mailbox. Yield to the ordinary loop; predicates never service the work.
    if (timepop_pending || process_interrupt_foreground_pending() ||
        timepop_foreground_client_ready()) {
      // Thread mode has resumed.  Drop the running witness before any exit
      // accounting so an interrupt arriving during that bookkeeping cannot be
      // mistaken for exception tail-chaining from the prior SpinIdle sample.
      g_timepop_idle_witness_running = false;
      const uint32_t residency = dwt - enter_dwt;
      timepop_idle_witness_note_wall_cycles(dwt);
      diag_idle_witness_pending_exit_count++;
      diag_idle_witness_last_exit_dwt = dwt;
      diag_idle_witness_last_residency_cycles = residency;
      diag_idle_witness_total_cycles += (uint64_t)residency;
      break;
    }
    g_timepop_idle_witness_shadow_dwt = dwt;
    if ((uint32_t)(dwt - enter_dwt) >= TIMEPOP_IDLE_WITNESS_SPIN_BUDGET_CYCLES) {
      // This is an ordinary foreground yield, not a tail-chain window.
      g_timepop_idle_witness_running = false;
      const uint32_t residency = dwt - enter_dwt;
      timepop_idle_witness_note_wall_cycles(dwt);
      diag_idle_witness_yield_count++;
      diag_idle_witness_last_exit_dwt = dwt;
      diag_idle_witness_last_residency_cycles = residency;
      diag_idle_witness_total_cycles += (uint64_t)residency;
      break;
    }
  }

  g_timepop_idle_witness_running = false;
  diag_idle_witness_exit_count++;
}

static bool pop_dispatch_mutation(timepop_dispatch_mutation_t& out) {
  const uint32_t saved = critical_enter();
  if (dispatch_mutation_count == 0) {
    critical_exit(saved);
    return false;
  }

  out = dispatch_mutations[0];
  for (uint32_t i = 1; i < dispatch_mutation_count; i++) {
    dispatch_mutations[i - 1] = dispatch_mutations[i];
  }
  dispatch_mutation_count--;
  dispatch_mutations[dispatch_mutation_count] = timepop_dispatch_mutation_t{};
  diag_dispatch_mutation_last_queue_depth = dispatch_mutation_count;
  critical_exit(saved);
  return true;
}

static void timepop_apply_dispatch_mutations(const char* context) {
  if (dispatch_applying_mutations) return;

  const uint32_t saved = critical_enter();
  if (dispatch_mutation_count == 0) {
    critical_exit(saved);
    return;
  }
  dispatch_applying_mutations = true;
  const timepop_dispatch_phase_t prior_phase = dispatch_phase;
  dispatch_phase = timepop_dispatch_phase_t::APPLYING_MUTATIONS;
  const uint32_t queued_at_entry = dispatch_mutation_count;
  critical_exit(saved);

  TIMEPOP_DISPATCH_TRACE(
      timepop_dispatch_trace_stage_t::MUTATION_BARRIER_ENTER,
      timepop_dispatch_trace_kind_t::MUTATION,
      TIMEPOP_DISPATCH_TRACE_NO_SLOT,
      TIMEPOP_INVALID_HANDLE,
      nullptr,
      nullptr,
      nullptr,
      context,
      queued_at_entry);

  diag_dispatch_mutation_apply_passes++;
  diag_dispatch_mutation_last_context = context;
  const uint32_t schedule_before = diag_schedule_next_calls_total;

  timepop_dispatch_mutation_t m{};
  while (pop_dispatch_mutation(m)) {
    bool ok = false;
    timepop_handle_t h = TIMEPOP_INVALID_HANDLE;
    const timepop_handle_t mutation_handle =
        (m.kind == timepop_dispatch_mutation_kind_t::CANCEL_HANDLE)
            ? m.cancel_handle
            : m.reserved_handle;
    const char* mutation_name = dispatch_mutation_name_or_null(m);

    diag_dispatch_mutation_last_kind = dispatch_mutation_kind_str(m.kind);
    diag_dispatch_mutation_last_phase = dispatch_phase_str(m.queued_phase);
    diag_dispatch_mutation_last_handle = mutation_handle;

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::MUTATION_SELECTED,
        timepop_dispatch_trace_kind_t::MUTATION,
        TIMEPOP_DISPATCH_TRACE_NO_SLOT,
        mutation_handle,
        m.callback,
        nullptr,
        m.user_data,
        mutation_name,
        (uint32_t)m.kind);

    switch (m.kind) {
      case timepop_dispatch_mutation_kind_t::ARM_RELATIVE:
        h = arm_relative_slot_internal(m.ns0,
                                       m.recurring,
                                       m.callback,
                                       m.user_data,
                                       mutation_name,
                                       m.isr_callback,
                                       m.rearm_in_isr,
                                       m.priority,
                                       m.reserved_handle,
                                       m.service_when_due);
        ok = (h == m.reserved_handle && h != TIMEPOP_INVALID_HANDLE);
        break;

      case timepop_dispatch_mutation_kind_t::ARM_ABSOLUTE:
        h = arm_absolute_slot_internal(m.gnss0,
                                       m.recurring,
                                       m.ns0,
                                       m.callback,
                                       m.user_data,
                                       mutation_name,
                                       m.isr_callback,
                                       m.u32_0,
                                       m.priority,
                                       m.reserved_handle);
        ok = (h == m.reserved_handle && h != TIMEPOP_INVALID_HANDLE);
        break;

      case timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR:
        h = arm_anchored_recurring_isr_internal(m.gnss0,
                                                m.ns0,
                                                m.callback,
                                                m.user_data,
                                                mutation_name,
                                                m.priority,
                                                m.reserved_handle);
        ok = (h == m.reserved_handle && h != TIMEPOP_INVALID_HANDLE);
        break;

      case timepop_dispatch_mutation_kind_t::ARM_ANCHORED_ISR_COUNTER32:
        h = arm_anchored_recurring_isr_from_counter32_internal(m.gnss0,
                                                               m.u32_0,
                                                               m.ns0,
                                                               m.callback,
                                                               m.user_data,
                                                               mutation_name,
                                                               m.priority,
                                                               m.reserved_handle);
        ok = (h == m.reserved_handle && h != TIMEPOP_INVALID_HANDLE);
        break;

      case timepop_dispatch_mutation_kind_t::CANCEL_HANDLE: {
        const bool cancelled = timepop_cancel(m.cancel_handle);
        ok = true;  // cancel is idempotent at the dispatch barrier
        if (cancelled) diag_dispatch_mutation_cancel_applied++;
        else diag_dispatch_mutation_cancel_noop++;
        break;
      }

      case timepop_dispatch_mutation_kind_t::CANCEL_NAME: {
        const uint32_t cancelled = timepop_cancel_by_name(m.name);
        ok = true;  // cancel-by-name postcondition is satisfied even if empty
        if (cancelled != 0) diag_dispatch_mutation_cancel_applied++;
        else diag_dispatch_mutation_cancel_noop++;
        break;
      }

      default:
        ok = true;
        break;
    }

    if (ok) {
      diag_dispatch_mutation_applied++;
    } else {
      diag_dispatch_mutation_apply_failures++;
      if (dispatch_mutation_is_arm(m.kind)) {
        diag_dispatch_mutation_arm_failures++;
      } else if (m.kind == timepop_dispatch_mutation_kind_t::CANCEL_HANDLE ||
                 m.kind == timepop_dispatch_mutation_kind_t::CANCEL_NAME) {
        diag_dispatch_mutation_cancel_failures++;
      }
    }

    uint32_t result_slot = TIMEPOP_DISPATCH_TRACE_NO_SLOT;
    timepop_callback_t result_slot_callback = nullptr;
    void* result_slot_user_data = m.user_data;
    if (h != TIMEPOP_INVALID_HANDLE) {
      for (uint32_t i = 0U; i < MAX_SLOTS; ++i) {
        if (!slots[i].active || slots[i].handle != h) continue;
        result_slot = i;
        result_slot_callback = slots[i].callback;
        result_slot_user_data = slots[i].user_data;
        break;
      }
    }

    const uint32_t result_aux =
        ((uint32_t)m.kind & 0xFFU) |
        (ok ? 0x00000100UL : 0U) |
        ((dispatch_mutation_count & 0xFFFFU) << 16);
    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::MUTATION_RESULT,
        timepop_dispatch_trace_kind_t::MUTATION,
        result_slot,
        h != TIMEPOP_INVALID_HANDLE ? h : mutation_handle,
        m.callback,
        result_slot_callback,
        result_slot_user_data,
        nullptr,
        result_aux);
  }

  const uint32_t schedule_after = diag_schedule_next_calls_total;
  const uint32_t schedule_delta = schedule_after - schedule_before;
  if (schedule_delta != 0) {
    diag_dispatch_mutation_schedule_next_calls += schedule_delta;
    diag_schedule_next_calls_from_dispatch += schedule_delta;
    if (diag_schedule_next_calls_from_other >= schedule_delta) {
      diag_schedule_next_calls_from_other -= schedule_delta;
    } else {
      diag_schedule_next_calls_from_other = 0;
    }
  }

  const uint32_t saved2 = critical_enter();
  dispatch_phase = prior_phase;
  dispatch_applying_mutations = false;
  critical_exit(saved2);

  TIMEPOP_DISPATCH_TRACE(
      timepop_dispatch_trace_stage_t::MUTATION_BARRIER_EXIT,
      timepop_dispatch_trace_kind_t::MUTATION,
      TIMEPOP_DISPATCH_TRACE_NO_SLOT,
      TIMEPOP_INVALID_HANDLE,
      nullptr,
      nullptr,
      nullptr,
      context,
      schedule_delta);
}

// ============================================================================
// Helpers
// ============================================================================

static void timepop_record_anchor_snapshot(const time_anchor_snapshot_t& snap,
                                           const char* context) {
  diag_anchor_snapshot_count++;
  diag_anchor_snapshot_last_context = context;
  diag_anchor_snapshot_last_ok = snap.ok;
  diag_anchor_snapshot_last_valid = snap.valid;
  diag_anchor_snapshot_last_pps_count = snap.pps_count;
  diag_anchor_snapshot_last_dwt_at_pps = snap.dwt_at_pps;
  diag_anchor_snapshot_last_cycles_per_s = snap.dwt_cycles_per_s;
  diag_anchor_snapshot_last_qtimer_at_pps = snap.qtimer_at_pps;
  diag_anchor_snapshot_last_counter32_at_pps_vclock =
      snap.counter32_at_pps_vclock;

  if (snap.ok) {
    diag_anchor_snapshot_ok_count++;
  } else {
    diag_anchor_snapshot_not_ok_count++;
    diag_anchor_snapshot_last_bad_context = context;
  }

  if (!snap.valid) {
    diag_anchor_snapshot_invalid_count++;
    diag_anchor_snapshot_last_bad_context = context;
  }

  if (snap.pps_count < 1) {
    diag_anchor_snapshot_zero_pps_count++;
    diag_anchor_snapshot_last_bad_context = context;
  }

  if (snap.dwt_cycles_per_s == 0) {
    diag_anchor_snapshot_zero_cps_count++;
    diag_anchor_snapshot_last_bad_context = context;
  }
}

static time_anchor_snapshot_t timepop_anchor_snapshot(const char* context) {
  const time_anchor_snapshot_t snap = time_anchor_snapshot();
  timepop_record_anchor_snapshot(snap, context);
  return snap;
}

static inline void update_slot_high_water(void) {
  uint32_t active = 0;
  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active) active++;
  }
  if (active > diag_slots_high_water) diag_slots_high_water = active;
}


static inline bool deferred_entry_occupied(const deferred_slot_t& slot) {
  return slot.pending || slot.dispatching;
}

static inline bool deferred_name_equals(const deferred_slot_t& slot,
                                        const char* name) {
  if (!name || !*name) return false;
  if (slot.pending && slot.name[0] && strcmp(slot.name, name) == 0) return true;
  if (slot.dispatching && slot.dispatch_name[0] &&
      strcmp(slot.dispatch_name, name) == 0) return true;
  return false;
}

static inline void deferred_clear_if_idle(deferred_slot_t& slot) {
  if (slot.pending || slot.dispatching) return;
  slot.handle = TIMEPOP_INVALID_HANDLE;
  slot.callback = nullptr;
  slot.user_data = nullptr;
  slot.name[0] = '\0';
  slot.dispatch_handle = TIMEPOP_INVALID_HANDLE;
  slot.dispatch_name[0] = '\0';
}

static inline timepop_handle_t allocate_handle_unlocked(void) {
  timepop_handle_t h = next_handle++;
  if (next_handle == TIMEPOP_INVALID_HANDLE) next_handle = 1;
  return h;
}

static uint32_t deferred_pending_count(const deferred_slot_t* slots_buf,
                                       uint32_t max_slots) {
  uint32_t n = 0;
  for (uint32_t i = 0; i < max_slots; i++) {
    if (slots_buf[i].pending) n++;
  }
  return n;
}

static uint32_t deferred_dispatching_count(const deferred_slot_t* slots_buf,
                                           uint32_t max_slots) {
  uint32_t n = 0;
  for (uint32_t i = 0; i < max_slots; i++) {
    if (slots_buf[i].dispatching) n++;
  }
  return n;
}

static uint32_t deferred_occupied_count(const deferred_slot_t* slots_buf,
                                        uint32_t max_slots) {
  uint32_t n = 0;
  for (uint32_t i = 0; i < max_slots; i++) {
    if (deferred_entry_occupied(slots_buf[i])) n++;
  }
  return n;
}

static inline bool deferred_any_pending(const deferred_slot_t* slots_buf,
                                        uint32_t max_slots) {
  for (uint32_t i = 0; i < max_slots; i++) {
    if (slots_buf[i].pending) return true;
  }
  return false;
}

static uint32_t deferred_cancel_pending_by_name_unlocked(deferred_slot_t* slots_buf,
                                                         uint32_t max_slots,
                                                         const char* name,
                                                         volatile uint32_t& cancelled_count) {
  if (!name || !*name) return 0;

  uint32_t cancelled = 0;
  for (uint32_t i = 0; i < max_slots; i++) {
    if (!slots_buf[i].pending || !slots_buf[i].name[0]) continue;
    if (strcmp(slots_buf[i].name, name) != 0) continue;

    slots_buf[i].pending = false;
    cancelled++;
    cancelled_count++;
    if (!slots_buf[i].dispatching) {
      deferred_clear_if_idle(slots_buf[i]);
    }
  }
  return cancelled;
}

static bool deferred_cancel_pending_by_handle_unlocked(deferred_slot_t* slots_buf,
                                                       uint32_t max_slots,
                                                       timepop_handle_t handle,
                                                       volatile uint32_t& cancelled_count) {
  if (handle == TIMEPOP_INVALID_HANDLE) return false;

  for (uint32_t i = 0; i < max_slots; i++) {
    if (!slots_buf[i].pending || slots_buf[i].handle != handle) continue;

    slots_buf[i].pending = false;
    cancelled_count++;
    if (!slots_buf[i].dispatching) {
      deferred_clear_if_idle(slots_buf[i]);
    }
    return true;
  }
  return false;
}

static inline void update_deferred_high_water(deferred_slot_t* slots_buf,
                                              uint32_t max_slots,
                                              volatile uint32_t& high_water) {
  const uint32_t active = deferred_occupied_count(slots_buf, max_slots);
  if (active > high_water) high_water = active;
}

static inline int64_t time_anchor_latest_pps_gnss_ns(const time_anchor_snapshot_t& snap) {
  if (!snap.ok || !snap.valid || snap.pps_count < 1) return -1;
  return (int64_t)(snap.pps_count - 1) * NS_PER_SECOND;
}

static bool phase_locked_next_target_gnss_ns(uint64_t period_ns,
                                             const time_anchor_snapshot_t& snap,
                                             int64_t now_gnss_ns,
                                             int64_t& out_target_gnss_ns) {
  if (period_ns == 0) return false;
  if (period_ns > (uint64_t)INT64_MAX) return false;
  if (now_gnss_ns < 0) return false;

  const int64_t anchor_gnss_ns = time_anchor_latest_pps_gnss_ns(snap);
  if (anchor_gnss_ns < 0) return false;

  int64_t offset_ns = now_gnss_ns - anchor_gnss_ns;
  if (offset_ns < 0) offset_ns = 0;

  const uint64_t steps = ((uint64_t)offset_ns / period_ns) + 1ULL;
  const int64_t target = anchor_gnss_ns + (int64_t)(steps * period_ns);
  if (target <= now_gnss_ns) return false;

  out_target_gnss_ns = target;
  return true;
}

static bool configure_phase_locked_recurring_slot(timepop_slot_t& slot,
                                                  uint64_t period_ns) {
  if (period_ns == 0) return false;

  const time_anchor_snapshot_t snap =
      timepop_anchor_snapshot("configure_phase_locked");
  const int64_t now_gnss_ns = time_gnss_ns_now();
  int64_t target_gnss_ns = -1;
  if (!phase_locked_next_target_gnss_ns(period_ns, snap, now_gnss_ns, target_gnss_ns)) {
    return false;
  }

  uint32_t deadline = 0;
  if (!gnss_ns_to_vclock_deadline(target_gnss_ns, snap, deadline)) {
    return false;
  }

  const int64_t anchor_gnss_ns = time_anchor_latest_pps_gnss_ns(snap);

  slot.is_absolute = true;
  slot.recurrence_mode = timepop_recurrence_mode_t::ABSOLUTE;
  slot.recurring_base_counter32_fixed = false;
  slot.recurring_base_counter32 = 0;
  slot.recurring_next_index = 0;
  slot.recurring_base_gnss_ns =
      (anchor_gnss_ns >= 0) ? (anchor_gnss_ns + (int64_t)period_ns) : target_gnss_ns;
  slot.recurring_period_gnss_ns = period_ns;
  slot.target_gnss_ns = target_gnss_ns;
  slot.deadline = deadline;
  return true;
}


static bool anchored_next_target_gnss_ns(int64_t base_gnss_ns,
                                          uint64_t period_ns,
                                          int64_t now_gnss_ns,
                                          int64_t& out_target_gnss_ns,
                                          uint32_t* out_skipped_intervals) {
  if (base_gnss_ns <= 0) return false;
  if (period_ns == 0 || period_ns > (uint64_t)INT64_MAX) return false;
  if (now_gnss_ns < 0) return false;

  uint64_t steps = 0;
  if (now_gnss_ns >= base_gnss_ns) {
    steps = (uint64_t)((now_gnss_ns - base_gnss_ns) / (int64_t)period_ns) + 1ULL;
  }

  const int64_t target = base_gnss_ns + (int64_t)(steps * period_ns);
  if (target <= now_gnss_ns) return false;

  out_target_gnss_ns = target;
  if (out_skipped_intervals) {
    *out_skipped_intervals = (steps > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)steps;
  }
  return true;
}

static bool period_ns_to_exact_ticks(uint64_t period_ns, uint32_t& out_ticks) {
  if (period_ns == 0) return false;
  if ((period_ns % NS_PER_TICK) != 0) return false;

  const uint64_t ticks64 = period_ns / NS_PER_TICK;
  if (ticks64 < MIN_DELAY_TICKS) return false;
  if (ticks64 > MAX_DELAY_TICKS) return false;

  out_ticks = (uint32_t)ticks64;
  return true;
}

static bool configure_anchored_recurring_slot_from_counter32(
  timepop_slot_t& slot,
  int64_t         base_gnss_ns,
  uint32_t        base_counter32,
  uint64_t        period_ns,
  timepop_arm_source_t source
) {
  if (base_gnss_ns <= 0) return false;
  if (period_ns == 0 || period_ns > (uint64_t)INT64_MAX) return false;

  uint32_t period_ticks = 0;
  if (!period_ns_to_exact_ticks(period_ns, period_ticks)) return false;

  slot.is_absolute = true;
  slot.recurrence_mode = timepop_recurrence_mode_t::ABSOLUTE;
  slot.recurring_base_fixed = true;
  slot.recurring_base_counter32_fixed = true;
  slot.recurring_base_counter32 = base_counter32;
  slot.recurring_next_index = 1ULL;
  slot.recurring_base_gnss_ns = base_gnss_ns;
  slot.recurring_period_gnss_ns = period_ns;
  slot.period_ns = period_ns;
  slot.period_ticks = period_ticks;
  slot.target_gnss_ns = base_gnss_ns + (int64_t)period_ns;
  slot.deadline = base_counter32 + period_ticks;
  slot.recurring_last_skipped_intervals = 0;
  slot.predicted_dwt = predict_dwt_at_deadline(slot.deadline, slot.prediction_valid);

  // This substrate arm path deliberately does not ask time_gnss_ns_now(), and
  // it does not require a valid time_anchor_snapshot().  The scheduled grid is
  // defined by the caller-owned base pair: (base_gnss_ns, base_counter32).
  record_slot_arm_diag(slot, source, false, 0, slot.target_gnss_ns);
  return true;
}

static bool rearm_counter32_anchored_recurring_slot_from_event(
  timepop_slot_t& slot,
  uint32_t        fire_vclock_raw,
  timepop_arm_source_t source
) {
  if (!slot.active || !slot.recurring || !slot.recurring_base_counter32_fixed) {
    return false;
  }

  const uint64_t period_ns = slot.recurring_period_gnss_ns
      ? slot.recurring_period_gnss_ns
      : slot.period_ns;
  uint32_t period_ticks = 0;
  if (!period_ns_to_exact_ticks(period_ns, period_ticks)) return false;
  if (slot.recurring_base_gnss_ns <= 0) return false;

  uint64_t index = slot.recurring_next_index ? slot.recurring_next_index : 1ULL;
  uint32_t deadline = slot.recurring_base_counter32 + (uint32_t)(index * period_ticks);

  uint32_t skipped = 0;
  while (deadline_reached_or_passed(deadline, fire_vclock_raw)) {
    index++;
    skipped++;
    deadline = slot.recurring_base_counter32 + (uint32_t)(index * period_ticks);
    if (skipped > 100000U) return false;
  }

  slot.period_ns = period_ns;
  slot.period_ticks = period_ticks;
  slot.expired = false;
  slot.isr_callback_fired = false;
  slot.fire_vclock_raw = 0;
  slot.fire_dwt_cyccnt = 0;
  slot.fire_gnss_ns = -1;
  slot.fire_capture_source = timepop_fire_capture_source_t::NONE;

  slot.recurring_next_index = index;
  slot.deadline = deadline;
  slot.target_gnss_ns = slot.recurring_base_gnss_ns + (int64_t)(index * period_ns);
  slot.is_absolute = true;
  slot.recurrence_mode = timepop_recurrence_mode_t::ABSOLUTE;
  slot.recurring_last_skipped_intervals = skipped;
  slot.recurring_total_skipped_intervals += skipped;
  if (skipped > 1) {
    slot.recurring_immediate_expire_count++;
    slot.recurring_catchup_count += skipped - 1;
  }

  slot.predicted_dwt = predict_dwt_at_deadline(slot.deadline, slot.prediction_valid);
  slot.recurring_rearmed_count++;
  record_slot_arm_diag(slot, source, true, fire_vclock_raw, slot.target_gnss_ns);
  return true;
}

// Ambient VCLOCK observations are provided by process_interrupt.
// These values are scheduling observations only, not event facts.
static inline uint32_t vclock_count(void) {
  return interrupt_vclock_counter32_observe_ambient();
}

static inline bool deadline_exact(uint32_t deadline, uint32_t now) {
  return deadline == now;
}

static inline bool deadline_passed(uint32_t deadline, uint32_t now) {
  return deadline != now && ((deadline - now) > MAX_DELAY_TICKS);
}

static inline bool deadline_reached_or_passed(uint32_t deadline, uint32_t now) {
  return deadline_exact(deadline, now) || deadline_passed(deadline, now);
}

static inline uint32_t deadline_lateness_ticks(uint32_t deadline, uint32_t now) {
  return deadline_exact(deadline, now) ? 0U : (now - deadline);
}

static inline void update_max_u32(volatile uint32_t& target, uint32_t value) {
  if (value > target) target = value;
}

static inline uint32_t slot_index_for(const timepop_slot_t& slot) {
  const timepop_slot_t* base = &slots[0];
  const timepop_slot_t* ptr = &slot;
  if (ptr < base || ptr >= base + MAX_SLOTS) return UINT32_MAX;
  return (uint32_t)(ptr - base);
}

static inline int32_t signed_deadline_delta_ticks(uint32_t deadline,
                                                  uint32_t now,
                                                  bool& already_past) {
  already_past = deadline_passed(deadline, now);
  if (already_past) {
    const uint32_t late = deadline_lateness_ticks(deadline, now);
    return (late > (uint32_t)INT32_MAX) ? INT32_MIN : -(int32_t)late;
  }
  const uint32_t distance = deadline - now;
  return (distance > (uint32_t)INT32_MAX) ? INT32_MAX : (int32_t)distance;
}

static void record_slot_arm_diag(timepop_slot_t& slot,
                                 timepop_arm_source_t source,
                                 bool has_now,
                                 uint32_t now,
                                 int64_t target_gnss_ns) {
  bool already_past = false;
  int32_t delta_ticks = 0;
  if (has_now) {
    delta_ticks = signed_deadline_delta_ticks(slot.deadline, now, already_past);
  }

  slot.last_arm_source = source;
  slot.last_arm_now = has_now ? now : 0;
  slot.last_arm_deadline = slot.deadline;
  slot.last_arm_delta_ticks = has_now ? delta_ticks : 0;
  slot.last_arm_target_gnss_ns = target_gnss_ns;
  slot.last_arm_dwt = ARM_DWT_CYCCNT;
  slot.last_arm_already_past = already_past;
  slot.last_arm_had_now = has_now;
  if (already_past) slot.arm_already_past_count++;

  diag_arm_last_slot = slot_index_for(slot);
  diag_arm_last_handle = slot.handle;
  timepop_copy_owned_name(diag_arm_last_name, slot.name);
  diag_arm_last_source = arm_source_str(source);
  diag_arm_last_now = slot.last_arm_now;
  diag_arm_last_deadline = slot.last_arm_deadline;
  diag_arm_last_delta_ticks = slot.last_arm_delta_ticks;
  diag_arm_last_target_gnss_ns = slot.last_arm_target_gnss_ns;
  diag_arm_last_dwt = slot.last_arm_dwt;
  diag_arm_last_already_past = already_past;
  diag_arm_last_had_now = has_now;
  if (already_past) diag_arm_already_past_count++;
}

static inline bool slot_name_equals(const timepop_slot_t& slot, const char* name) {
  return slot.active && slot.name[0] && name && strcmp(slot.name, name) == 0;
}

static inline bool slot_is_one_hz_recurring(const timepop_slot_t& slot) {
  return slot.active && slot.recurring && slot.period_ticks == ONE_HZ_TICKS;
}

static inline uint32_t ns_to_ticks(uint64_t ns) {
  uint64_t ticks = ns / NS_PER_TICK;
  if (ticks < MIN_DELAY_TICKS) ticks = MIN_DELAY_TICKS;
  if (ticks > MAX_DELAY_TICKS) ticks = MAX_DELAY_TICKS;
  return (uint32_t)ticks;
}

static uint32_t predict_dwt_at_deadline(uint32_t deadline, bool& valid) {
  valid = false;
  time_anchor_snapshot_t snap =
      timepop_anchor_snapshot("predict_dwt_at_deadline");
  if (!snap.ok || !snap.valid) return 0;
  if (snap.dwt_cycles_per_s == 0) return 0;

  const uint32_t qtimer_elapsed = deadline - snap.qtimer_at_pps;
  if (qtimer_elapsed > PREDICT_MAX_QTIMER_ELAPSED) return 0;

  const uint64_t ns_elapsed =
    (uint64_t)qtimer_elapsed * NS_PER_TICK;

  const uint64_t dwt_elapsed =
    (ns_elapsed * (uint64_t)snap.dwt_cycles_per_s + 500000000ULL) / 1000000000ULL;

  valid = true;
  return snap.dwt_at_pps + (uint32_t)dwt_elapsed;
}

static bool configure_anchored_recurring_slot(timepop_slot_t& slot,
                                               int64_t base_gnss_ns,
                                               uint64_t period_ns,
                                               timepop_arm_source_t source) {
  if (period_ns == 0) return false;

  const time_anchor_snapshot_t snap =
      timepop_anchor_snapshot("configure_anchored_recurring");
  const int64_t now_gnss_ns = time_gnss_ns_now();
  int64_t target_gnss_ns = -1;
  uint32_t skipped = 0;
  if (!anchored_next_target_gnss_ns(base_gnss_ns,
                                    period_ns,
                                    now_gnss_ns,
                                    target_gnss_ns,
                                    &skipped)) {
    return false;
  }

  uint32_t deadline = 0;
  if (!gnss_ns_to_vclock_deadline(target_gnss_ns, snap, deadline)) {
    return false;
  }

  slot.is_absolute = true;
  slot.recurrence_mode = timepop_recurrence_mode_t::ABSOLUTE;
  slot.recurring_base_fixed = true;
  slot.recurring_base_counter32_fixed = false;
  slot.recurring_base_counter32 = 0;
  slot.recurring_next_index = 0;
  slot.recurring_base_gnss_ns = base_gnss_ns;
  slot.recurring_period_gnss_ns = period_ns;
  slot.period_ns = period_ns;
  slot.period_ticks = ns_to_ticks(period_ns);
  slot.target_gnss_ns = target_gnss_ns;
  slot.deadline = deadline;
  slot.recurring_last_skipped_intervals = skipped;
  slot.recurring_total_skipped_intervals += skipped;
  slot.predicted_dwt = predict_dwt_at_deadline(slot.deadline, slot.prediction_valid);
  record_slot_arm_diag(slot, source, true, vclock_count(), slot.target_gnss_ns);
  return true;
}

// Re-author a recurring timed slot after a VCLOCK epoch change.  No old
// deadline survives the boundary.  Phase-locked recurring slots are placed on
// the new PPS/VCLOCK grid; if a lawful time anchor is not yet available, the
// slot falls back to a relative period from the new ambient VCLOCK coordinate.
static bool rearm_recurring_slot_for_epoch(timepop_slot_t& slot) {
  if (!slot.active || !slot.recurring) return false;

  const uint64_t period_ns = slot.recurring_period_gnss_ns
      ? slot.recurring_period_gnss_ns
      : slot.period_ns;
  if (period_ns == 0) return false;

  slot.expired = false;
  slot.isr_callback_fired = false;
  slot.fire_vclock_raw = 0;
  slot.fire_dwt_cyccnt = 0;
  slot.fire_gnss_ns = -1;
  slot.fire_capture_source = timepop_fire_capture_source_t::NONE;
  slot.first_expire_now = 0;
  slot.first_expire_recorded = false;

  if (configure_phase_locked_recurring_slot(slot, period_ns)) {
    slot.period_ticks = ns_to_ticks(period_ns);
    slot.period_ns = period_ns;
    slot.predicted_dwt = predict_dwt_at_deadline(
        slot.deadline, slot.prediction_valid);
    slot.recurring_rearmed_count++;
    record_slot_arm_diag(slot,
                         timepop_arm_source_t::EPOCH_REARM,
                         true,
                         vclock_count(),
                         slot.target_gnss_ns);
    return true;
  }

  const uint32_t ticks = ns_to_ticks(period_ns);
  const uint32_t now = vclock_count();
  slot.period_ticks = ticks;
  slot.period_ns = period_ns;
  slot.deadline = now + ticks;
  slot.arm_vclock_raw = now;
  slot.arm_delta_ticks = ticks;
  slot.target_gnss_ns = -1;
  slot.recurrence_mode = timepop_recurrence_mode_t::RELATIVE;
  slot.is_absolute = false;
  slot.predicted_dwt = predict_dwt_at_deadline(
      slot.deadline, slot.prediction_valid);
  if (slot.prediction_valid) {
    slot.target_gnss_ns = time_gnss_ns_at_dwt(slot.predicted_dwt);
  }
  slot.recurring_rearmed_count++;
  record_slot_arm_diag(slot,
                       timepop_arm_source_t::EPOCH_REARM_FALLBACK,
                       true,
                       now,
                       slot.target_gnss_ns);
  return true;
}



// Re-arm a critical recurring ISR slot before schedule_next() chooses the next
// CH2 compare.  This path must not depend on foreground dispatch.  It uses the
// already-authored CH2 fire facts from the current scheduler pass and falls back to a
// relative deadline from the captured VCLOCK identity if the absolute GNSS
// anchor is not yet usable.
static bool rearm_recurring_slot_from_irq(timepop_slot_t& slot,
                                          uint32_t fire_vclock_raw,
                                          int64_t fire_gnss_ns,
                                          const time_anchor_snapshot_t& snap) {
  if (!slot.active || !slot.recurring || !slot.rearm_in_isr) return false;

  const uint64_t period_ns = slot.recurring_period_gnss_ns
      ? slot.recurring_period_gnss_ns
      : slot.period_ns;
  if (period_ns == 0) return false;

  const uint32_t period_ticks = ns_to_ticks(period_ns);

  slot.period_ns = period_ns;
  slot.period_ticks = period_ticks;
  slot.expired = false;
  slot.isr_callback_fired = false;
  slot.fire_vclock_raw = 0;
  slot.fire_dwt_cyccnt = 0;
  slot.fire_gnss_ns = -1;
  slot.fire_capture_source = timepop_fire_capture_source_t::NONE;

  if (slot.recurring_base_counter32_fixed) {
    return rearm_counter32_anchored_recurring_slot_from_event(
        slot, fire_vclock_raw, timepop_arm_source_t::ISR_REARM);
  }

  bool rearmed = false;
  timepop_arm_source_t rearm_source = timepop_arm_source_t::ISR_REARM_FALLBACK;

  if (slot.recurrence_mode == timepop_recurrence_mode_t::ABSOLUTE &&
      slot.target_gnss_ns > 0 && fire_gnss_ns >= 0) {
    int64_t next_target_gnss_ns = -1;
    uint32_t skipped = 0;

    if (slot.recurring_base_fixed && slot.recurring_base_gnss_ns > 0) {
      if (anchored_next_target_gnss_ns(slot.recurring_base_gnss_ns,
                                       period_ns,
                                       fire_gnss_ns,
                                       next_target_gnss_ns,
                                       &skipped)) {
        if (next_target_gnss_ns > slot.target_gnss_ns + (int64_t)period_ns) {
          slot.recurring_immediate_expire_count++;
          slot.recurring_catchup_count += skipped;
        }
        slot.recurring_last_skipped_intervals = skipped;
        slot.recurring_total_skipped_intervals += skipped;
      }
    } else {
      next_target_gnss_ns = slot.target_gnss_ns + (int64_t)period_ns;
      if (next_target_gnss_ns <= fire_gnss_ns) {
        const uint64_t missed =
            (uint64_t)((fire_gnss_ns - next_target_gnss_ns) /
                       (int64_t)period_ns) + 1ULL;
        next_target_gnss_ns += (int64_t)(missed * period_ns);
        slot.recurring_immediate_expire_count++;
        slot.recurring_catchup_count += (uint32_t)missed;
        slot.recurring_last_skipped_intervals = (uint32_t)missed;
        slot.recurring_total_skipped_intervals += (uint32_t)missed;
      }
    }

    uint32_t next_deadline = 0;
    if (next_target_gnss_ns > 0 &&
        gnss_ns_to_vclock_deadline(next_target_gnss_ns, snap, next_deadline)) {
      slot.target_gnss_ns = next_target_gnss_ns;
      slot.deadline = next_deadline;
      slot.is_absolute = true;
      slot.recurrence_mode = timepop_recurrence_mode_t::ABSOLUTE;
      rearm_source = timepop_arm_source_t::ISR_REARM;
      rearmed = true;
    }
  }

  if (!rearmed) {
    slot.deadline = fire_vclock_raw + period_ticks;
    slot.arm_vclock_raw = fire_vclock_raw;
    slot.arm_delta_ticks = period_ticks;
    slot.is_absolute = false;
    slot.recurrence_mode = timepop_recurrence_mode_t::RELATIVE;
    slot.target_gnss_ns = (fire_gnss_ns >= 0)
        ? (fire_gnss_ns + (int64_t)period_ns)
        : -1;
    rearmed = true;
  }

  slot.predicted_dwt = predict_dwt_at_deadline(slot.deadline,
                                               slot.prediction_valid);
  slot.recurring_rearmed_count++;
  record_slot_arm_diag(slot,
                       rearm_source,
                       true,
                       fire_vclock_raw,
                       slot.target_gnss_ns);
  return rearmed;
}

static bool timepop_quarantine_missed_deadline(timepop_slot_t& slot,
                                               uint32_t now,
                                               uint32_t dwt,
                                               const char* source,
                                               bool too_close) {
  const uint32_t idx = slot_index_for(slot);
  const uint32_t old_deadline = slot.deadline;
  const uint32_t late_ticks = deadline_passed(old_deadline, now)
      ? deadline_lateness_ticks(old_deadline, now)
      : 0U;

  if (slot.service_when_due) {
    if (!slot.recurring || slot.isr_callback || slot.rearm_in_isr) __builtin_trap();
    // A future appointment inside the compare-arm margin must not run early.
    // Leave it intact; the scheduler heartbeat will discover it once due.
    if (!deadline_reached_or_passed(old_deadline, now)) return true;

    // Retain the work, not an invented physical edge. Normal foreground
    // dispatch runs it once and authors a future appointment afterward.
    slot.fire_vclock_raw = 0U;
    slot.fire_dwt_cyccnt = 0U;
    slot.fire_gnss_ns = -1;
    slot.fire_capture_source = timepop_fire_capture_source_t::NONE;
    slot.isr_callback_fired = false;
    slot.expired = true;
    slot.service_late_count++;
    update_max_u32(slot.service_late_max_ticks, late_ticks);
    expired_count++;
    timepop_pending = true;
    return true;
  }

  // A too-close deadline is still in the future, but not far enough into the
  // future to arm safely.  Re-author recurring grids past the scheduler race
  // window, not merely past the ambient observation.
  const uint32_t rearm_now = too_close ? (now + SCHEDULE_MIN_ARM_LEAD_TICKS) : now;

  diag_missed_deadline_slots++;
  if (too_close) diag_missed_deadline_too_close_count++;
  update_max_u32(diag_missed_deadline_late_max_ticks, late_ticks);
  diag_missed_deadline_last_slot = idx;
  diag_missed_deadline_last_handle = slot.handle;
  timepop_copy_owned_name(diag_missed_deadline_last_name, slot.name);
  diag_missed_deadline_last_source = source;
  diag_missed_deadline_last_deadline = old_deadline;
  diag_missed_deadline_last_now = now;
  diag_missed_deadline_last_late_ticks = late_ticks;
  diag_missed_deadline_last_dwt = dwt;

  if (!slot.first_expire_recorded) {
    slot.first_expire_now = now;
    slot.first_expire_recorded = true;
  }

  slot.schedule_next_expired_count++;
  slot.schedule_next_last_late_ticks = late_ticks;
  slot.schedule_next_last_now = now;
  slot.schedule_next_last_deadline = old_deadline;
  slot.schedule_next_last_dwt = dwt;
  if (late_ticks > slot.schedule_next_late_max_ticks) {
    slot.schedule_next_late_max_ticks = late_ticks;
  }

  slot.expired = false;
  slot.isr_callback_fired = false;
  slot.fire_vclock_raw = 0;
  slot.fire_dwt_cyccnt = 0;
  slot.fire_gnss_ns = -1;
  slot.fire_capture_source = timepop_fire_capture_source_t::NONE;

  if (!slot.recurring) {
    slot = {};
    diag_missed_deadline_one_shot_cancelled++;
    return true;
  }

  bool rearmed = false;

  if (slot.recurring_base_counter32_fixed) {
    rearmed = rearm_counter32_anchored_recurring_slot_from_event(
        slot, rearm_now, timepop_arm_source_t::MISSED_DEADLINE_REARM);
  }

  if (!rearmed &&
      slot.recurrence_mode == timepop_recurrence_mode_t::ABSOLUTE &&
      slot.recurring_period_gnss_ns > 0 &&
      slot.recurring_base_fixed &&
      slot.recurring_base_gnss_ns > 0) {
    const time_anchor_snapshot_t snap =
        timepop_anchor_snapshot("missed_deadline_rearm");
    const int64_t now_gnss_ns = vclock_to_gnss_ns(rearm_now, snap);
    int64_t next_target_gnss_ns = -1;
    uint32_t skipped = 0;
    if (anchored_next_target_gnss_ns(slot.recurring_base_gnss_ns,
                                     slot.recurring_period_gnss_ns,
                                     now_gnss_ns,
                                     next_target_gnss_ns,
                                     &skipped)) {
      uint32_t next_deadline = 0;
      if (gnss_ns_to_vclock_deadline(next_target_gnss_ns, snap, next_deadline)) {
        slot.target_gnss_ns = next_target_gnss_ns;
        slot.deadline = next_deadline;
        slot.is_absolute = true;
        slot.recurrence_mode = timepop_recurrence_mode_t::ABSOLUTE;
        slot.recurring_last_skipped_intervals = skipped;
        slot.recurring_total_skipped_intervals += skipped;
        slot.predicted_dwt = predict_dwt_at_deadline(slot.deadline,
                                                     slot.prediction_valid);
        slot.recurring_rearmed_count++;
        record_slot_arm_diag(slot,
                             timepop_arm_source_t::MISSED_DEADLINE_REARM,
                             true,
                             rearm_now,
                             slot.target_gnss_ns);
        rearmed = true;
      }
    }
  }

  if (!rearmed) {
    const uint64_t period_ns = slot.recurring_period_gnss_ns
        ? slot.recurring_period_gnss_ns
        : slot.period_ns;
    uint32_t period_ticks = 0;
    if (period_ns_to_exact_ticks(period_ns, period_ticks)) {
      slot.period_ns = period_ns;
      slot.period_ticks = period_ticks;
      slot.deadline = rearm_now + period_ticks;
      slot.arm_vclock_raw = rearm_now;
      slot.arm_delta_ticks = period_ticks;
      slot.is_absolute = false;
      slot.recurrence_mode = timepop_recurrence_mode_t::RELATIVE;
      slot.target_gnss_ns = -1;
      slot.predicted_dwt = predict_dwt_at_deadline(slot.deadline,
                                                   slot.prediction_valid);
      slot.recurring_rearmed_count++;
      record_slot_arm_diag(slot,
                           timepop_arm_source_t::MISSED_DEADLINE_REARM_FALLBACK,
                           true,
                           rearm_now,
                           slot.target_gnss_ns);
      rearmed = true;
    }
  }

  if (rearmed) {
    diag_missed_deadline_recurring_rearmed++;
    return true;
  }

  slot = {};
  diag_missed_deadline_recurring_rearm_failures++;
  return false;
}

// ============================================================================
// Absolute GNSS nanosecond → VCLOCK deadline (pure arithmetic)
// ============================================================================
//
// Converts a target GNSS nanosecond to a VCLOCK deadline using the time
// anchor.  No ambient counter read.  No "what time is it now?"
//
// The arithmetic:
//   anchor_pps_gnss_ns = (pps_count - 1) * 1,000,000,000
//   ns_from_anchor     = target_gnss_ns - anchor_pps_gnss_ns
//   ticks_from_anchor  = ns_from_anchor / 100
//   deadline           = qtimer_at_pps + ticks_from_anchor
//
// Returns true if the conversion succeeded (anchor valid, target in range).
// On success, writes the VCLOCK deadline to *out_deadline.
static bool gnss_ns_to_vclock_deadline(int64_t target_gnss_ns,
                                       const time_anchor_snapshot_t& snap,
                                       uint32_t& out_deadline) {
  diag_deadline_convert_count++;
  diag_deadline_last_target_gnss_ns = target_gnss_ns;
  diag_deadline_last_anchor_ok = snap.ok;
  diag_deadline_last_anchor_valid = snap.valid;
  diag_deadline_last_anchor_pps_count = snap.pps_count;
  diag_deadline_last_anchor_qtimer_at_pps = snap.qtimer_at_pps;
  diag_deadline_last_anchor_dwt_at_pps = snap.dwt_at_pps;
  diag_deadline_last_anchor_cycles_per_s = snap.dwt_cycles_per_s;
  diag_deadline_last_failure = "ok";

  if (!snap.ok) {
    diag_deadline_fail_no_anchor++;
    diag_deadline_last_failure = "anchor_not_ok";
    return false;
  }

  if (!snap.valid) {
    diag_deadline_fail_invalid_anchor++;
    diag_deadline_last_failure = "anchor_invalid";
    return false;
  }

  if (snap.pps_count < 1) {
    diag_deadline_fail_zero_pps_count++;
    diag_deadline_last_failure = "anchor_zero_pps_count";
    return false;
  }

  const int64_t anchor_pps_gnss_ns =
    (int64_t)(snap.pps_count - 1) * (int64_t)1000000000LL;

  const int64_t ns_from_anchor = target_gnss_ns - anchor_pps_gnss_ns;

  diag_deadline_last_anchor_pps_gnss_ns = anchor_pps_gnss_ns;
  diag_deadline_last_ns_from_anchor = ns_from_anchor;

  if (ns_from_anchor < 0) {
    diag_deadline_negative_offset++;
    diag_deadline_last_failure = "negative_offset";
    return false;
  }

  const uint64_t ticks64 = (uint64_t)ns_from_anchor / NS_PER_TICK;
  if (ticks64 > 0xFFFFFFFFULL) {
    diag_deadline_fail_range++;
    diag_deadline_last_failure = "deadline_range";
    return false;
  }

  out_deadline = snap.qtimer_at_pps + (uint32_t)ticks64;
  diag_deadline_last_deadline = out_deadline;
  diag_deadline_convert_success_count++;
  return true;
}

// ============================================================================
// Named singleton replacement
// ============================================================================

static inline void note_named_replacement(const char*) {
  diag_named_replacements++;
}
static bool retire_existing_named_slots(const char* name) {
  if (!name || !*name) return false;

  bool retired_any = false;

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].active) continue;
    if (!slots[i].name[0]) continue;
    if (strcmp(slots[i].name, name) != 0) continue;

    slots[i].active = false;
    slots[i].expired = false;
    retired_any = true;
    note_named_replacement(name);
  }

  const uint32_t asap_cancelled =
      deferred_cancel_pending_by_name_unlocked(asap_slots,
                                               MAX_ASAP_SLOTS,
                                               name,
                                               diag_asap_cancelled);
  const uint32_t alap_cancelled =
      deferred_cancel_pending_by_name_unlocked(alap_slots,
                                               MAX_ALAP_SLOTS,
                                               name,
                                               diag_alap_cancelled);
  if (asap_cancelled || alap_cancelled) {
    retired_any = true;
    for (uint32_t i = 0; i < asap_cancelled + alap_cancelled; i++) {
      note_named_replacement(name);
    }
  }

  return retired_any;
}

// ============================================================================
// VCLOCK-exact GNSS nanosecond computation
// ============================================================================

static int64_t vclock_to_gnss_ns(uint32_t vclock_raw,
                                 const time_anchor_snapshot_t& snap) {
  if (!snap.ok || !snap.valid || snap.pps_count < 1) return -1;

  const uint32_t ticks_since_pps = vclock_raw - snap.qtimer_at_pps;

  return (int64_t)(snap.pps_count - 1) * (int64_t)1000000000LL
       + (int64_t)((uint64_t)ticks_since_pps * NS_PER_TICK);
}

// ============================================================================
// Dispatch timing validation — landed DWT domain
// ============================================================================

// ============================================================================
// CH2 compare management
// ============================================================================
//
// process_interrupt owns QTimer1 CH2 hardware.  TimePop computes the next
// desired VCLOCK deadline and asks process_interrupt to program the compare.

static inline void ch2_arm_compare(uint32_t target_counter32) {
  interrupt_qtimer1_ch2_arm_compare(target_counter32);
}

// ============================================================================
// Passive transport-deadline witness (boot-lifetime, foreground-owned)
// ============================================================================
//
// A recurring 2 ms transport service must not acquire a seconds-long future
// deadline. Observe only slots that schedule_next() has already accepted as
// future, AFTER quarantine/rearm. No timer, callback, or policy is changed.
// Keep the first record through report reads, slot reuse and epoch changes.
// Ordinary RAM only: a CPU reset/power loss clears this experiment's evidence.
static constexpr uint32_t TRANSPORT_WITNESS_PERIOD_TICKS = 20000U;
static constexpr uint32_t TRANSPORT_WITNESS_LEAD_TICKS = ONE_HZ_TICKS;

struct timepop_transport_future_record_t {
  timepop_slot_t slot{};  // Copy owned name/state; never dereference saved pointers.
  time_anchor_snapshot_t anchor{};
  interrupt_clock_snapshot_t clocks[3]{};  // VCLOCK, OCXO1, OCXO2; NOT simultaneous.
  uint32_t clock_snapshot_mask = 0U;       // successful reads: bits 0, 1, 2
  uint32_t slot_index = 0U;
  uint32_t scheduler_now = 0U;
  uint32_t scheduler_dwt = 0U;
  uint32_t forward_ticks = 0U;
  uint32_t capture_begin_dwt = 0U;
  uint32_t capture_end_dwt = 0U;
  uint32_t uptime_ms = 0U;
  uint32_t epoch_change_count = 0U;
  uint32_t epoch_sequence = 0U;
  uint32_t schedule_calls = 0U;
  uint32_t ch2_foreground_calls = 0U;
  uint32_t dispatch_calls = 0U;
  uint32_t dispatch_callbacks = 0U;
  uint32_t missed_deadlines = 0U;
};

struct timepop_transport_future_witness_t {
  uint32_t checks[2]{};             // RX, TX; modulo-32 observer liveness counters
  uint32_t max_forward_ticks[2]{};
  bool captured = false;
  timepop_transport_future_record_t first{};
};

static timepop_transport_future_witness_t g_transport_future{};
static_assert(sizeof(g_transport_future) <= 640U,
              "transport witness must remain a small fixed RAM record");

static FLASHMEM void timepop_capture_transport_future(
    uint32_t slot_index, uint32_t now, uint32_t scheduler_dwt,
    uint32_t forward_ticks) {
  auto& r = g_transport_future.first;
  r.capture_begin_dwt = ARM_DWT_CYCCNT;
  r.uptime_ms = millis();
  r.slot = slots[slot_index];
  r.slot_index = slot_index;
  r.scheduler_now = now;
  r.scheduler_dwt = scheduler_dwt;
  r.forward_ticks = forward_ticks;
  r.epoch_change_count = diag_epoch_change_count;
  r.epoch_sequence = diag_epoch_last_sequence;
  r.schedule_calls = diag_schedule_next_calls_total;
  r.ch2_foreground_calls = diag_ch2_direct_call_count;
  r.dispatch_calls = diag_dispatch_calls;
  r.dispatch_callbacks = diag_dispatch_callbacks;
  r.missed_deadlines = diag_missed_deadline_slots;
  // This is the anchor OBSERVED at the scheduling decision, not a claim that
  // it is the historical basis of last_arm. Bypass the diagnostic wrapper so
  // the capture does not replace TimePop's existing last-anchor testimony.
  r.anchor = time_anchor_snapshot();
  if (interrupt_clock_snapshot(interrupt_subscriber_kind_t::VCLOCK, &r.clocks[0]))
    r.clock_snapshot_mask |= 1U;
  if (interrupt_clock_snapshot(interrupt_subscriber_kind_t::OCXO1, &r.clocks[1]))
    r.clock_snapshot_mask |= 2U;
  if (interrupt_clock_snapshot(interrupt_subscriber_kind_t::OCXO2, &r.clocks[2]))
    r.clock_snapshot_mask |= 4U;
  r.capture_end_dwt = ARM_DWT_CYCCNT;
  g_transport_future.captured = true;
}

static inline void timepop_note_transport_future(
    uint32_t slot_index, uint32_t now, uint32_t scheduler_dwt,
    uint32_t forward_ticks) {
  const timepop_slot_t& slot = slots[slot_index];
  if (!slot.recurring || slot.period_ticks != TRANSPORT_WITNESS_PERIOD_TICKS)
    return;
  uint32_t lane;
  if (strcmp(slot.name, "TRANSPORT_RX") == 0) lane = 0U;
  else if (strcmp(slot.name, "TRANSPORT_TX") == 0) lane = 1U;
  else return;
  g_transport_future.checks[lane]++;
  if (forward_ticks > g_transport_future.max_forward_ticks[lane])
    g_transport_future.max_forward_ticks[lane] = forward_ticks;
  if (!g_transport_future.captured && forward_ticks > TRANSPORT_WITNESS_LEAD_TICKS)
    timepop_capture_transport_future(slot_index, now, scheduler_dwt, forward_ticks);
}

// ============================================================================
// schedule_next
// ============================================================================
//
// This is the ONE place in TimePop that legitimately reads the ambient
// VCLOCK counter.  It determines how far away the nearest deadline is and
// arms CH2 accordingly.  It does not claim exact equality; equality belongs
// to the CH2 IRQ event.  If this foreground path ever finds an already-past
// deadline, it quarantines that slot as missed.  It never authors a
// precision fire fact from foreground/scheduler context.

static void schedule_next(void) {
  const uint32_t schedule_body_start_dwt = ARM_DWT_CYCCNT;
  diag_schedule_next_calls_total++;

  const uint32_t now = vclock_count();
  const uint32_t scheduler_dwt = ARM_DWT_CYCCNT;
  const bool scheduler_time_valid = time_valid();

  uint32_t soonest = 0;
  bool found = false;

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].active || slots[i].expired) continue;

    // During SmartZero / epoch reacquisition, the public TIME anchor is
    // intentionally invalid.  Old absolute deadlines are old-coordinate facts;
    // they must not survive as precision timers.  Keep relative recurring
    // services alive, and re-author absolute recurring services into a safe
    // relative future without firing their callbacks.
    if (!scheduler_time_valid &&
        slots[i].is_absolute &&
        !slots[i].recurring_base_counter32_fixed) {
      diag_schedule_next_invalid_time_count++;
      diag_schedule_next_last_pressure_source = "schedule_next_invalid_time";
      timepop_copy_owned_name(diag_schedule_next_last_pressure_name, slots[i].name);
      diag_schedule_next_last_pressure_deadline = slots[i].deadline;
      diag_schedule_next_last_pressure_now = now;
      diag_schedule_next_last_pressure_distance_ticks = slots[i].deadline - now;
      diag_schedule_next_last_pressure_late_ticks = 0;

      timepop_quarantine_missed_deadline(slots[i],
                                         now,
                                         scheduler_dwt,
                                         "schedule_next_invalid_time",
                                         false);
      if (!slots[i].active || slots[i].expired) continue;
    }

    const bool exact = deadline_exact(slots[i].deadline, now);
    const bool passed = deadline_passed(slots[i].deadline, now);
    const uint32_t distance = slots[i].deadline - now;
    const bool too_close = !exact && !passed &&
        distance < SCHEDULE_MIN_ARM_LEAD_TICKS;

    if (exact || passed || too_close) {
      // schedule_next() is not an event source.  It cannot supply a lawful DWT
      // edge coordinate for a deadline that has already been reached, nor can
      // it safely program a compare that is already at/inside the hardware race
      // window.  Quarantine the missed slot: recurring slots are re-authored
      // onto their next lawful deadline, one-shots are cancelled.
      const char* pressure_source = too_close
          ? "schedule_next_too_close"
          : (exact ? "schedule_next_exact_no_irq" : "schedule_next_passed");
      const uint32_t pressure_distance = slots[i].deadline - now;
      const uint32_t pressure_late =
          passed ? deadline_lateness_ticks(slots[i].deadline, now) : 0U;

      diag_schedule_next_expired_passes++;
      if (too_close) {
        diag_schedule_next_too_close_count++;
        if (pressure_distance > diag_schedule_next_too_close_max_ticks) {
          diag_schedule_next_too_close_max_ticks = pressure_distance;
        }
      } else if (exact) {
        diag_schedule_next_exact_no_irq_count++;
      } else {
        diag_schedule_next_passed_count++;
        if (pressure_late > diag_schedule_next_passed_late_max_ticks) {
          diag_schedule_next_passed_late_max_ticks = pressure_late;
        }
      }

      diag_schedule_next_last_pressure_source = pressure_source;
      timepop_copy_owned_name(diag_schedule_next_last_pressure_name, slots[i].name);
      diag_schedule_next_last_pressure_deadline = slots[i].deadline;
      diag_schedule_next_last_pressure_now = now;
      diag_schedule_next_last_pressure_distance_ticks = pressure_distance;
      diag_schedule_next_last_pressure_late_ticks = pressure_late;

      if (passed) {
        diag_schedule_next_expired_slots++;
        const uint32_t late_ticks = pressure_late;
        update_max_u32(diag_schedule_next_late_max_ticks, late_ticks);
        diag_schedule_next_last_expired_slot = i;
        diag_schedule_next_last_expired_handle = slots[i].handle;
        timepop_copy_owned_name(diag_schedule_next_last_expired_name, slots[i].name);
        diag_schedule_next_last_expired_deadline = slots[i].deadline;
        diag_schedule_next_last_expired_now = now;
        diag_schedule_next_last_expired_late_ticks = late_ticks;
        diag_schedule_next_last_expired_dwt = scheduler_dwt;
      }

      timepop_quarantine_missed_deadline(slots[i],
                                         now,
                                         scheduler_dwt,
                                         pressure_source,
                                         too_close);
      if (!slots[i].active || slots[i].expired) continue;
    }

    const uint32_t post_distance = slots[i].deadline - now;
    if (deadline_reached_or_passed(slots[i].deadline, now) ||
        post_distance < SCHEDULE_MIN_ARM_LEAD_TICKS) {
      continue;
    }

    timepop_note_transport_future(i, now, scheduler_dwt, post_distance);

    if (!found || (post_distance < (soonest - now))) {
      soonest = slots[i].deadline;
      found = true;
    }
  }

  uint32_t target;
  if (!found) {
    target = now + HEARTBEAT_TICKS;
    diag_heartbeat_rearms++;
  } else {
    const uint32_t distance = soonest - now;
    if (distance > HEARTBEAT_TICKS) {
      target = now + HEARTBEAT_TICKS;
      diag_heartbeat_rearms++;
    } else {
      target = soonest;
    }
  }

  // Final safety net: never program CH2 at or inside the scheduler race window.
  // If the chosen target became too close while we were scanning, use a
  // heartbeat compare instead of risking an immediate/missed-compare storm.
  if ((target - now) < SCHEDULE_MIN_ARM_LEAD_TICKS) {
    target = now + HEARTBEAT_TICKS;
    diag_heartbeat_rearms++;
    diag_schedule_next_final_safety_count++;
  }

  const uint32_t final_margin = target - now;
  diag_schedule_next_arm_margin_ticks_last = final_margin;
  if (final_margin < diag_schedule_next_arm_margin_ticks_min) {
    diag_schedule_next_arm_margin_ticks_min = final_margin;
  }
  if (final_margin > diag_schedule_next_arm_margin_ticks_max) {
    diag_schedule_next_arm_margin_ticks_max = final_margin;
  }

  ch2_arm_compare(target);
  diag_rearm_count++;

  const uint32_t schedule_body_cycles =
      (uint32_t)(ARM_DWT_CYCCNT - schedule_body_start_dwt);
  diag_schedule_next_body_cycles_last = schedule_body_cycles;
  if (schedule_body_cycles > diag_schedule_next_body_cycles_max) {
    diag_schedule_next_body_cycles_max = schedule_body_cycles;
  }
}

// ============================================================================
// Captured-fire helpers (legacy ISR field names retained in diagnostics)
// ============================================================================

static inline void slot_capture(
  timepop_slot_t& slot,
  uint32_t fire_vclock_raw,
  uint32_t fire_dwt_cyccnt,
  int64_t fire_gnss_ns,
  const time_anchor_snapshot_t& snap,
  timepop_fire_capture_source_t source
) {
  slot.fire_vclock_raw         = fire_vclock_raw;
  slot.fire_dwt_cyccnt         = fire_dwt_cyccnt;
  slot.fire_gnss_ns            = fire_gnss_ns;
  slot.fire_capture_source     = source;
  slot.anchor_dwt_at_pps       = snap.dwt_at_pps;
  slot.anchor_dwt_cycles_per_s = snap.dwt_cycles_per_s;
  slot.anchor_qtimer_at_pps    = snap.qtimer_at_pps;
  slot.anchor_pps_count        = snap.pps_count;
  slot.anchor_valid            = snap.ok && snap.valid;
}

static inline void expire_slot_with_capture(timepop_slot_t& slot,
                                            uint32_t fire_vclock_raw,
                                            uint32_t fire_dwt_cyccnt,
                                            const time_anchor_snapshot_t& snap,
                                            timepop_fire_capture_source_t source) {
  const int64_t fire_gnss_ns = vclock_to_gnss_ns(fire_vclock_raw, snap);
  slot_capture(slot, fire_vclock_raw, fire_dwt_cyccnt, fire_gnss_ns, snap, source);

  slot.expired = true;
  expired_count++;
  timepop_pending = true;
}

static inline void slot_build_ctx(
  const timepop_slot_t& slot,
  timepop_ctx_t& ctx
) {
  // deadline is the one authoritative scheduled VCLOCK target.
  // fire_gnss_error_ns compares the shared captured event against that target.
  ctx.handle              = slot.handle;
  ctx.fire_vclock_raw     = slot.fire_vclock_raw;
  ctx.fire_dwt_cyccnt     = slot.fire_dwt_cyccnt;
  ctx.deadline            = slot.deadline;
  ctx.fire_gnss_error_ns  = (int32_t)(slot.fire_vclock_raw - slot.deadline) * (int32_t)NS_PER_TICK;
  ctx.fire_gnss_ns        = slot.fire_gnss_ns;
}

static inline void slot_build_diag(
  const timepop_slot_t& slot,
  uint32_t dwt_at_isr_entry,
  timepop_diag_t& diag
) {
  diag.dwt_at_isr_entry        = dwt_at_isr_entry;
  diag.dwt_at_fire             = slot.fire_dwt_cyccnt;
  diag.predicted_dwt           = slot.predicted_dwt;
  diag.prediction_valid        = slot.prediction_valid;
  diag.spin_error_cycles       = (int32_t)(slot.fire_dwt_cyccnt - slot.predicted_dwt);
  diag.anchor_pps_count        = slot.anchor_pps_count;
  diag.anchor_qtimer_at_pps    = slot.anchor_qtimer_at_pps;
  diag.anchor_dwt_at_pps       = slot.anchor_dwt_at_pps;
  diag.anchor_dwt_cycles_per_s = slot.anchor_dwt_cycles_per_s;
  diag.anchor_valid            = slot.anchor_valid;
}

static inline bool slot_priority_before(uint32_t candidate, uint32_t incumbent) {
  if (incumbent >= MAX_SLOTS) return true;
  if (candidate >= MAX_SLOTS) return false;

  // Lower numeric priority runs first only for callbacks that share the same
  // captured physical CH2 fire fact. Equal priorities, or different captured
  // fire facts, retain the old stable slot-index order.
  if (slots[candidate].fire_vclock_raw == slots[incumbent].fire_vclock_raw &&
      slots[candidate].priority != slots[incumbent].priority) {
    return slots[candidate].priority < slots[incumbent].priority;
  }
  return candidate < incumbent;
}

static uint32_t select_next_irq_callback_slot_by_priority(
  const bool expired_this_pass[MAX_SLOTS],
  const bool already_dispatched[MAX_SLOTS]
) {
  uint32_t best = MAX_SLOTS;
  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!expired_this_pass[i] || already_dispatched[i]) continue;
    if (!slots[i].active || !slots[i].expired) continue;
    if (!slots[i].isr_callback) continue;
    if (slot_priority_before(i, best)) best = i;
  }
  return best;
}

static uint32_t select_next_scheduled_callback_slot_by_priority(
  const bool already_dispatched[MAX_SLOTS]
) {
  uint32_t best = MAX_SLOTS;
  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (already_dispatched[i]) continue;
    if (!slots[i].active || !slots[i].expired) continue;
    if (slot_priority_before(i, best)) best = i;
  }
  return best;
}

// ============================================================================
// QTimer1 CH2 foreground ingress — TimePop priority queue scheduler
// ============================================================================
//
// Foreground scheduler pass called by process_interrupt after Priority 16 has
// captured/defused CH2 and Priority 32 has transferred the immutable fact into
// foreground custody.  DWT and counter32 are already normalized.  TimePop
// authors fire_gnss_ns from that counter identity; any GNSS value in the
// interrupt payload remains diagnostic.  TimePop touches QTimer hardware only
// through schedule_next() after callback and recurrence policy is complete.
//
static void timepop_process_ch2_event_foreground(
    const interrupt_event_t& event,
    const interrupt_capture_diag_t& /*diag*/) {

  const uint32_t dwt_entry      = event.dwt_at_event;
  const uint32_t now            = event.counter32_at_event;
  const time_anchor_snapshot_t anchor =
      timepop_anchor_snapshot("qtimer1_ch2_foreground");
  bool expired_this_pass[MAX_SLOTS] = {};

  diag_isr_count++;

  bool any_expired = false;
  bool needs_scheduled_dispatch = false;

  // Pre-scan audit: capture the state of the 1 Hz grid and WITNESS_SCHEDULER
  // before the IRQ expiry pass mutates any slot.  This tells us whether a
  // witness timer that is later caught by schedule_next() was visible at the
  // shared one-second IRQ boundary.
  uint32_t audit_onehz_due_count = 0;
  uint32_t audit_witness_slot = UINT32_MAX;
  uint32_t audit_witness_handle = 0;
  bool audit_witness_seen = false;
  bool audit_witness_active = false;
  bool audit_witness_expired_before = false;
  bool audit_witness_reached_before = false;
  bool audit_witness_passed_before = false;
  uint32_t audit_witness_deadline = 0;
  uint32_t audit_witness_distance_ticks = 0;
  uint32_t audit_witness_late_ticks = 0;

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].active) continue;

    if (slot_name_equals(slots[i], WITNESS_SCHEDULER_NAME)) {
      audit_witness_seen = true;
      audit_witness_slot = i;
      audit_witness_handle = slots[i].handle;
      audit_witness_active = true;
      audit_witness_expired_before = slots[i].expired;
      audit_witness_deadline = slots[i].deadline;
      if (!slots[i].expired) {
        audit_witness_reached_before = (slots[i].deadline == now);
        audit_witness_passed_before = deadline_passed(slots[i].deadline, now);
        if (audit_witness_passed_before) {
          audit_witness_late_ticks = deadline_lateness_ticks(slots[i].deadline, now);
        } else {
          audit_witness_distance_ticks = slots[i].deadline - now;
        }
      }
    }

    if (slot_is_one_hz_recurring(slots[i]) &&
        !slots[i].expired &&
        slots[i].deadline == now) {
      audit_onehz_due_count++;
    }
  }

  const bool audit_grid_this_irq =
      audit_onehz_due_count > 0 || audit_witness_reached_before;

  // Pre-pass: quarantine missed timed slots.  A slot whose deadline is already
  // behind this CH2 event did not fire at this edge.  Do not attach this DWT
  // coordinate to that old deadline; re-author recurring slots and cancel
  // one-shots instead.
  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].active || slots[i].expired) continue;
    if (!deadline_passed(slots[i].deadline, now)) continue;

    const uint32_t late_ticks = deadline_lateness_ticks(slots[i].deadline, now);
    slots[i].irq_reached_count++;
    slots[i].irq_last_now = now;
    slots[i].irq_last_dwt = dwt_entry;
    slots[i].irq_last_late_ticks = late_ticks;
    slots[i].irq_last_exact = false;
    if (late_ticks > slots[i].irq_late_max_ticks) {
      slots[i].irq_late_max_ticks = late_ticks;
    }

    diag_irq_late_deadline_slots++;
    update_max_u32(diag_irq_late_max_ticks, late_ticks);
    timepop_quarantine_missed_deadline(slots[i],
                                       now,
                                       dwt_entry,
                                       "irq_late_deadline",
                                       false);
  }

  // Phase 1: author the shared fire facts for every slot that exactly matches
  // this physical CH2 compare event before any user callback is allowed to run.
  // This guarantees simultaneous clients receive the same DWT/VCLOCK/GNSS
  // context; callback serialization is logical only.
  //
  // TimePop trusts the VCLOCK compare identity.  GNSS is therefore authored
  // from VCLOCK arithmetic here, even if process_interrupt also supplied a
  // DWT-bridge GNSS diagnostic in the event payload.
  const int64_t event_fire_gnss_ns = vclock_to_gnss_ns(now, anchor);
  if (event.gnss_ns_at_event != 0 && event_fire_gnss_ns >= 0) {
    const int64_t delta = (int64_t)event.gnss_ns_at_event - event_fire_gnss_ns;
    if (delta != 0) {
      diag_irq_event_gnss_mismatch_count++;
      diag_irq_event_gnss_last_delta_ns = delta;
    }
  }

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].active || slots[i].expired) continue;
    if (slots[i].deadline != now) continue;

    const uint32_t late_ticks = 0;
    if (late_ticks == 0) {
      diag_irq_exact_deadline_slots++;
    } else {
      diag_irq_late_deadline_slots++;
      update_max_u32(diag_irq_late_max_ticks, late_ticks);
    }
    diag_irq_expired_slots++;

    slots[i].irq_reached_count++;
    slots[i].irq_last_now = now;
    slots[i].irq_last_dwt = dwt_entry;
    slots[i].irq_last_late_ticks = late_ticks;
    slots[i].irq_last_exact = (late_ticks == 0);
    if (late_ticks > slots[i].irq_late_max_ticks) {
      slots[i].irq_late_max_ticks = late_ticks;
    }

    const bool is_critical_scheduler_recurring =
        slots[i].isr_callback && slots[i].rearm_in_isr && slots[i].recurring;

    slot_capture(slots[i],
                 now,
                 dwt_entry,
                 event_fire_gnss_ns,
                 anchor,
                 timepop_fire_capture_source_t::IRQ_CH2);
    slots[i].expired = true;
    slots[i].irq_expired_by_irq_count++;
    slots[i].isr_callback_fired = false;
    expired_this_pass[i] = true;
    expired_count++;
    if (!is_critical_scheduler_recurring) {
      timepop_pending = true;
      needs_scheduled_dispatch = true;
    }
    any_expired = true;
  }

  if (audit_grid_this_irq) {
    uint32_t audit_onehz_expired_count = 0;
    for (uint32_t i = 0; i < MAX_SLOTS; i++) {
      if (slot_is_one_hz_recurring(slots[i]) && expired_this_pass[i]) {
        audit_onehz_expired_count++;
      }
    }

    const bool witness_expired_by_irq =
        audit_witness_seen &&
        audit_witness_slot < MAX_SLOTS &&
        expired_this_pass[audit_witness_slot];

    diag_irq_grid_audit_count++;
    diag_irq_grid_last_now = now;
    diag_irq_grid_last_dwt = dwt_entry;
    diag_irq_grid_onehz_due_count = audit_onehz_due_count;
    diag_irq_grid_onehz_expired_count = audit_onehz_expired_count;
    diag_irq_grid_witness_slot = audit_witness_slot;
    diag_irq_grid_witness_handle = audit_witness_handle;
    diag_irq_grid_witness_seen = audit_witness_seen;
    diag_irq_grid_witness_active = audit_witness_active;
    diag_irq_grid_witness_expired_before = audit_witness_expired_before;
    diag_irq_grid_witness_reached_before = audit_witness_reached_before;
    diag_irq_grid_witness_passed_before = audit_witness_passed_before;
    diag_irq_grid_witness_expired_by_irq = witness_expired_by_irq;
    diag_irq_grid_witness_deadline = audit_witness_deadline;
    diag_irq_grid_witness_distance_ticks = audit_witness_distance_ticks;
    diag_irq_grid_witness_late_ticks = audit_witness_late_ticks;

    if (audit_witness_seen && audit_witness_reached_before && !witness_expired_by_irq) {
      diag_irq_grid_witness_missed_count++;
    }
    if (audit_onehz_due_count > 0 && (!audit_witness_seen || !audit_witness_active)) {
      diag_irq_grid_witness_not_active_count++;
    }
    if (audit_onehz_due_count > 0 && audit_witness_seen && audit_witness_expired_before) {
      diag_irq_grid_witness_already_expired_count++;
    }
  }

  // Phase 2: now that the fire facts are stable for all simultaneous slots,
  // dispatch critical scheduler callbacks in foreground.  The legacy
  // isr_callback flag now means "before schedule_next", not handler execution.
  // Other slots are dispatched later by timepop_dispatch() from the same facts.
  // Priority affects callback order only after Phase 1 has captured the
  // shared physical CH2 fire fact for every exact-match slot.
  bool irq_callback_dispatched[MAX_SLOTS] = {};
  for (;;) {
    const uint32_t i = select_next_irq_callback_slot_by_priority(
        expired_this_pass, irq_callback_dispatched);
    if (i >= MAX_SLOTS) break;
    irq_callback_dispatched[i] = true;

    const timepop_callback_t callback = slots[i].callback;
    void* const callback_user_data = slots[i].user_data;
    const timepop_handle_t callback_handle = slots[i].handle;

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::IRQ_SELECTED,
        timepop_dispatch_trace_kind_t::ISR_TIMED,
        i,
        callback_handle,
        callback,
        slots[i].callback,
        callback_user_data,
        nullptr,
        slots[i].deadline);

    timepop_ctx_t ctx;
    slot_build_ctx(slots[i], ctx);

    timepop_diag_t diag;
    slot_build_diag(slots[i], dwt_entry, diag);

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::CALLBACK_ENTER,
        timepop_dispatch_trace_kind_t::ISR_TIMED,
        i,
        callback_handle,
        callback,
        slots[i].callback,
        callback_user_data,
        nullptr,
        timepop_dispatch_trace_slot_flags(slots[i]));

    callback(&ctx, &diag, callback_user_data);

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::CALLBACK_RETURN,
        timepop_dispatch_trace_kind_t::ISR_TIMED,
        i,
        slots[i].handle,
        callback,
        slots[i].callback,
        callback_user_data,
        nullptr,
        timepop_dispatch_trace_slot_flags(slots[i]));

    slots[i].isr_callback_fired = true;
    diag_isr_callbacks++;

    if (slots[i].recurring && slots[i].rearm_in_isr) {
      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::REARM_BEGIN,
          timepop_dispatch_trace_kind_t::REARM,
          i,
          slots[i].handle,
          callback,
          slots[i].callback,
          slots[i].user_data,
          slots[i].name,
          slots[i].deadline);

      const bool rearmed =
          rearm_recurring_slot_from_irq(slots[i],
                                        now,
                                        event_fire_gnss_ns,
                                        anchor);
      if (rearmed) {
        diag_isr_recurring_rearmed++;
      } else {
        slots[i] = {};
        diag_isr_recurring_rearm_failures++;
      }

      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::REARM_END,
          timepop_dispatch_trace_kind_t::REARM,
          i,
          slots[i].handle,
          callback,
          slots[i].callback,
          slots[i].user_data,
          slots[i].name,
          rearmed ? slots[i].deadline : 0U);
    }
  }

  if (any_expired) {
    isr_fire_count++;
    if (needs_scheduled_dispatch) {
      timepop_pending = true;
    }
  } else {
    phantom_count++;
  }

  // All critical callbacks and rearms for this captured event are complete.
  // Keep their arm/cancel requests queued until here: applying between callbacks
  // could reuse an index still named by expired_this_pass for another client.
  timepop_apply_dispatch_mutations("after_ch2_callbacks");
  diag_schedule_next_calls_from_other++;
  schedule_next();
}


void timepop_accept_ch2_event_foreground(
    const interrupt_event_t& event,
    const interrupt_capture_diag_t& diag) {
  const uint32_t ipsr = timepop_current_ipsr();
  if (ipsr != 0U) {
    diag_ch2_handler_reject_count++;
    diag_ch2_handler_last_ipsr = ipsr;
    return;
  }
  if (dispatch_depth != 0U || dispatch_applying_mutations ||
      foreground_ready_evaluating) {
    diag_ch2_reentry_reject_count++;
    return;
  }

  // Legacy "direct" diagnostic field names are retained for report ABI.  The
  // call is now direct foreground delivery from process_interrupt's fact mailbox.
  diag_ch2_direct_call_count++;
  diag_ch2_direct_last_event_counter32 = event.counter32_at_event;
  diag_ch2_direct_last_event_dwt = event.dwt_at_event;

  const uint32_t body_start = ARM_DWT_CYCCNT;
  // CH2 ingress invokes client callbacks too. Claim the same foreground
  // transaction as ordinary dispatch so callbacks cannot recursively dispatch
  // or mutate the slot table that this captured event still owns.
  timepop_dispatch_enter(timepop_dispatch_phase_t::TIMED);
  timepop_process_ch2_event_foreground(event, diag);
  timepop_dispatch_leave();
  const uint32_t body_cycles = ARM_DWT_CYCCNT - body_start;
  diag_ch2_direct_body_cycles_last = body_cycles;
  if (body_cycles > diag_ch2_direct_body_cycles_max) {
    diag_ch2_direct_body_cycles_max = body_cycles;
  }
}

void timepop_ch2_capture_lost_foreground(void) {
  const uint32_t ipsr = timepop_current_ipsr();
  if (ipsr != 0U) {
    diag_ch2_handler_reject_count++;
    diag_ch2_handler_last_ipsr = ipsr;
    return;
  }
  if (dispatch_depth != 0U || dispatch_applying_mutations ||
      foreground_ready_evaluating) {
    diag_ch2_reentry_reject_count++;
    return;
  }

  // A lost captured edge cannot be reconstructed.  Re-establish only future
  // scheduler custody; schedule_next() quarantines deadlines whose exact edge
  // has already passed and programs the next lawful compare.
  diag_ch2_capture_loss_recover_count++;
  diag_schedule_next_calls_from_other++;
  schedule_next();
}



static inline void build_deferred_ctx(timepop_handle_t handle, timepop_ctx_t& ctx) {
  ctx.handle = handle;
  ctx.fire_vclock_raw = 0;
  ctx.fire_dwt_cyccnt = 0;
  ctx.deadline = 0;
  ctx.fire_gnss_error_ns = 0;
  ctx.fire_gnss_ns = -1;
}

static void dispatch_deferred_phase(deferred_slot_t* slots_buf,
                                    uint32_t max_slots,
                                    volatile uint32_t& dispatched_count,
                                    volatile uint32_t& last_dispatch_dwt) {
  const timepop_dispatch_trace_kind_t trace_kind =
      (slots_buf == asap_slots)
          ? timepop_dispatch_trace_kind_t::ASAP
          : timepop_dispatch_trace_kind_t::ALAP;

  for (uint32_t i = 0; i < max_slots; i++) {
    timepop_callback_t callback = nullptr;
    void* user_data = nullptr;
    timepop_handle_t handle = TIMEPOP_INVALID_HANDLE;
    uint32_t generation = 0U;

    {
      const uint32_t saved = critical_enter();
      if (slots_buf[i].pending) {
        callback = slots_buf[i].callback;
        user_data = slots_buf[i].user_data;
        handle = slots_buf[i].handle;
        generation = slots_buf[i].generation;

        slots_buf[i].pending = false;
        slots_buf[i].dispatching = true;
        slots_buf[i].dispatch_handle = handle;
        timepop_copy_owned_name(slots_buf[i].dispatch_name, slots_buf[i].name);
        slots_buf[i].name[0] = '\0';
      }
      critical_exit(saved);
    }

    if (!callback || handle == TIMEPOP_INVALID_HANDLE) continue;

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::DEFERRED_SELECTED,
        trace_kind,
        i,
        handle,
        callback,
        slots_buf[i].callback,
        user_data,
        nullptr,
        generation);

    timepop_ctx_t ctx;
    build_deferred_ctx(handle, ctx);

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::CALLBACK_ENTER,
        trace_kind,
        i,
        handle,
        callback,
        slots_buf[i].callback,
        user_data,
        nullptr,
        generation);

    const uint32_t start = ARM_DWT_CYCCNT;
    callback(&ctx, nullptr, user_data);
    const uint32_t end = ARM_DWT_CYCCNT;

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::CALLBACK_RETURN,
        trace_kind,
        i,
        handle,
        callback,
        slots_buf[i].callback,
        user_data,
        nullptr,
        end - start);

    diag_dispatch_callbacks++;
    dispatched_count++;
    last_dispatch_dwt = end;

    timepop_apply_dispatch_mutations("deferred_callback");

    {
      const uint32_t saved = critical_enter();
      if (slots_buf[i].dispatching &&
          slots_buf[i].dispatch_handle == handle) {
        slots_buf[i].dispatching = false;
        slots_buf[i].dispatch_handle = TIMEPOP_INVALID_HANDLE;
        slots_buf[i].dispatch_name[0] = '\0';
      }
      if (!slots_buf[i].pending && !slots_buf[i].dispatching) {
        deferred_clear_if_idle(slots_buf[i]);
      }
      critical_exit(saved);
    }

    const uint32_t cleanup_flags =
        (slots_buf[i].pending ? 1U : 0U) |
        (slots_buf[i].dispatching ? 2U : 0U) |
        ((slots_buf[i].generation & 0xFFFFU) << 16);
    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::DEFERRED_CLEANUP,
        trace_kind,
        i,
        slots_buf[i].handle,
        callback,
        slots_buf[i].callback,
        slots_buf[i].user_data,
        slots_buf[i].name,
        cleanup_flags);
  }
}

static timepop_handle_t arm_deferred(deferred_slot_t* slots_buf,
                                     uint32_t max_slots,
                                     deferred_slot_t* other_slots_buf,
                                     uint32_t other_max_slots,
                                     volatile uint32_t& arm_failures,
                                     volatile uint32_t& armed_count,
                                     volatile uint32_t& last_armed_dwt,
                                     char* last_armed_name,
                                     volatile uint32_t& high_water,
                                     volatile uint32_t& replacements,
                                     volatile uint32_t& other_cancelled_count,
                                     volatile uint32_t& arm_while_dispatching_count,
                                     timepop_callback_t callback,
                                     void* user_data,
                                     const char* name) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;

  char owned_name[MAX_TIMEPOP_NAME + 1] = {};
  if (!timepop_copy_name(owned_name, name)) {
    const uint32_t saved = critical_enter();
    arm_failures++;
    diag_name_too_long++;
    critical_exit(saved);
    return TIMEPOP_INVALID_HANDLE;
  }
  const char* const owned_name_ptr = timepop_name_or_null(owned_name);

  const uint32_t saved = critical_enter();

  // Deferred callbacks are intentionally not timed slots.  Arming ASAP/ALAP
  // from ISR context must not mutate the timed slot table and must not call
  // schedule_next().  Named replacement is therefore restricted to the
  // dedicated deferred lanes.
  if (owned_name_ptr && other_slots_buf && other_max_slots > 0) {
    const uint32_t cancelled =
        deferred_cancel_pending_by_name_unlocked(other_slots_buf,
                                                 other_max_slots,
                                                 owned_name_ptr,
                                                 other_cancelled_count);
    if (cancelled != 0) {
      for (uint32_t i = 0; i < cancelled; i++) note_named_replacement(owned_name_ptr);
    }
  }

  if (owned_name_ptr) {
    for (uint32_t i = 0; i < max_slots; i++) {
      if (!deferred_name_equals(slots_buf[i], owned_name_ptr)) continue;

      const timepop_handle_t h = allocate_handle_unlocked();
      slots_buf[i].pending = true;
      slots_buf[i].handle = h;
      slots_buf[i].callback = callback;
      slots_buf[i].user_data = user_data;
      timepop_copy_owned_name(slots_buf[i].name, owned_name);
      slots_buf[i].generation++;

      if (slots_buf[i].dispatching) {
        arm_while_dispatching_count++;
      } else {
        replacements++;
      }
      note_named_replacement(owned_name_ptr);

      timepop_pending = true;
      armed_count++;
      last_armed_dwt = ARM_DWT_CYCCNT;
      timepop_copy_owned_name(last_armed_name, owned_name);
      update_deferred_high_water(slots_buf, max_slots, high_water);

      critical_exit(saved);
      return h;
    }
  }

  for (uint32_t i = 0; i < max_slots; i++) {
    if (deferred_entry_occupied(slots_buf[i])) continue;

    const timepop_handle_t h = allocate_handle_unlocked();

    slots_buf[i] = {};
    slots_buf[i].pending = true;
    slots_buf[i].handle = h;
    slots_buf[i].callback = callback;
    slots_buf[i].user_data = user_data;
    timepop_copy_owned_name(slots_buf[i].name, owned_name);
    slots_buf[i].generation = 1;

    timepop_pending = true;
    armed_count++;
    last_armed_dwt = ARM_DWT_CYCCNT;
    timepop_copy_owned_name(last_armed_name, owned_name);

    update_deferred_high_water(slots_buf, max_slots, high_water);

    critical_exit(saved);
    return h;
  }

  arm_failures++;
  critical_exit(saved);
  return TIMEPOP_INVALID_HANDLE;
}

// ============================================================================
// QTimer1 hardware initialization moved to process_interrupt
// ============================================================================
//
// CH0 passive VCLOCK counter and CH2 scheduler channel are initialized by
// process_interrupt_init_hardware().  TimePop only requests CH2 compare
// updates as it schedules slots; the channel mode/control setup is no longer
// TimePop's responsibility.

// ============================================================================
// Initialization
// ============================================================================

FLASHMEM void timepop_init(void) {
  // Execution Trace live banks initialize lazily in their owning contexts.

  for (uint32_t i = 0; i < MAX_SLOTS; i++) slots[i] = {};
  for (uint32_t i = 0; i < MAX_ASAP_SLOTS; i++) asap_slots[i] = {};
  for (uint32_t i = 0; i < MAX_ALAP_SLOTS; i++) alap_slots[i] = {};
  for (uint32_t i = 0; i < MAX_DISPATCH_MUTATIONS; i++) dispatch_mutations[i] = {};
  dispatch_mutation_count = 0;
  dispatch_depth = 0;
  dispatch_phase = timepop_dispatch_phase_t::IDLE;
  dispatch_applying_mutations = false;

  g_timepop_idle_witness_shadow_dwt = 0;
  g_timepop_idle_witness_running = false;
  diag_idle_witness_enter_count = 0;
  diag_idle_witness_exit_count = 0;
  diag_idle_witness_pending_exit_count = 0;
  diag_idle_witness_yield_count = 0;
  diag_idle_witness_last_enter_dwt = 0;
  diag_idle_witness_last_exit_dwt = 0;

  diag_ch2_direct_call_count = 0;
  diag_ch2_direct_body_cycles_last = 0;
  diag_ch2_direct_body_cycles_max = 0;
  diag_ch2_direct_last_event_counter32 = 0;
  diag_ch2_direct_last_event_dwt = 0;
  diag_ch2_handler_reject_count = 0;
  diag_ch2_handler_last_ipsr = 0;
  diag_ch2_reentry_reject_count = 0;
  diag_ch2_capture_loss_recover_count = 0;

  diag_asap_armed = 0;
  diag_asap_dispatched = 0;
  diag_asap_arm_failures = 0;
  diag_asap_last_armed_dwt = 0;
  diag_asap_last_dispatch_dwt = 0;
  diag_asap_last_armed_name[0] = '\0';
  diag_asap_replacements = 0;
  diag_asap_cancelled = 0;
  diag_asap_arm_while_dispatching = 0;

  diag_alap_armed = 0;
  diag_alap_dispatched = 0;
  diag_alap_arm_failures = 0;
  diag_alap_last_armed_dwt = 0;
  diag_alap_last_dispatch_dwt = 0;
  diag_alap_last_armed_name[0] = '\0';
  diag_alap_replacements = 0;
  diag_alap_cancelled = 0;
  diag_alap_arm_while_dispatching = 0;

  diag_name_too_long = 0;

  diag_dispatch_depth_max = 0;
  diag_dispatch_mutation_queued = 0;
  diag_dispatch_mutation_applied = 0;
  diag_dispatch_mutation_apply_failures = 0;
  diag_dispatch_mutation_overflow = 0;
  diag_dispatch_mutation_high_water = 0;
  diag_dispatch_mutation_apply_passes = 0;
  diag_dispatch_mutation_schedule_next_calls = 0;
  diag_dispatch_mutation_last_kind = nullptr;
  diag_dispatch_mutation_last_context = nullptr;
  diag_dispatch_mutation_last_phase = nullptr;
  diag_dispatch_mutation_last_handle = 0;
  diag_dispatch_mutation_last_queue_depth = 0;
  diag_dispatch_timed_arm_queued = 0;
  diag_dispatch_cancel_queued = 0;
  diag_dispatch_mutation_coalesced = 0;
  diag_dispatch_mutation_cancel_applied = 0;
  diag_dispatch_mutation_cancel_noop = 0;
  diag_dispatch_mutation_cancel_failures = 0;
  diag_dispatch_mutation_arm_failures = 0;
  diag_dispatch_mutation_name_copies = 0;
  diag_dispatch_mutation_name_too_long = 0;

  diag_schedule_next_body_cycles_last = 0;
  diag_schedule_next_body_cycles_max = 0;
  diag_schedule_next_arm_margin_ticks_last = 0;
  diag_schedule_next_arm_margin_ticks_min = UINT32_MAX;
  diag_schedule_next_arm_margin_ticks_max = 0;
  diag_schedule_next_final_safety_count = 0;
  diag_schedule_next_too_close_count = 0;
  diag_schedule_next_exact_no_irq_count = 0;
  diag_schedule_next_passed_count = 0;
  diag_schedule_next_invalid_time_count = 0;
  diag_schedule_next_too_close_max_ticks = 0;
  diag_schedule_next_passed_late_max_ticks = 0;
  diag_schedule_next_last_pressure_source = nullptr;
  diag_schedule_next_last_pressure_name[0] = '\0';
  diag_schedule_next_last_pressure_deadline = 0;
  diag_schedule_next_last_pressure_now = 0;
  diag_schedule_next_last_pressure_distance_ticks = 0;
  diag_schedule_next_last_pressure_late_ticks = 0;

  diag_timed_dispatch_latency_count = 0;
  diag_timed_dispatch_latency_last_cycles = 0;
  diag_timed_dispatch_latency_max_cycles = 0;
  diag_timed_dispatch_latency_cycles_sum = 0;
  diag_timed_dispatch_callback_body_last_cycles = 0;
  diag_timed_dispatch_callback_body_max_cycles = 0;
  diag_timed_dispatch_last_name[0] = '\0';

  diag_schedule_next_last_expired_name[0] = '\0';
  diag_missed_deadline_last_name[0] = '\0';
  diag_arm_last_name[0] = '\0';

  diag_deadline_negative_offset = 0;
  diag_deadline_last_target_gnss_ns = -1;
  diag_deadline_last_anchor_pps_gnss_ns = -1;
  diag_deadline_last_ns_from_anchor = 0;
  diag_anchor_snapshot_count = 0;
  diag_anchor_snapshot_ok_count = 0;
  diag_anchor_snapshot_not_ok_count = 0;
  diag_anchor_snapshot_invalid_count = 0;
  diag_anchor_snapshot_zero_pps_count = 0;
  diag_anchor_snapshot_zero_cps_count = 0;
  diag_anchor_snapshot_last_context = nullptr;
  diag_anchor_snapshot_last_bad_context = nullptr;
  diag_anchor_snapshot_last_ok = false;
  diag_anchor_snapshot_last_valid = false;
  diag_anchor_snapshot_last_pps_count = 0;
  diag_anchor_snapshot_last_dwt_at_pps = 0;
  diag_anchor_snapshot_last_cycles_per_s = 0;
  diag_anchor_snapshot_last_qtimer_at_pps = 0;
  diag_anchor_snapshot_last_counter32_at_pps_vclock = 0;
  diag_deadline_convert_count = 0;
  diag_deadline_convert_success_count = 0;
  diag_deadline_fail_no_anchor = 0;
  diag_deadline_fail_invalid_anchor = 0;
  diag_deadline_fail_zero_pps_count = 0;
  diag_deadline_fail_range = 0;
  diag_deadline_last_deadline = 0;
  diag_deadline_last_failure = nullptr;
  diag_deadline_last_anchor_ok = false;
  diag_deadline_last_anchor_valid = false;
  diag_deadline_last_anchor_pps_count = 0;
  diag_deadline_last_anchor_qtimer_at_pps = 0;
  diag_deadline_last_anchor_dwt_at_pps = 0;
  diag_deadline_last_anchor_cycles_per_s = 0;
  diag_epoch_last_anchor_ok = false;
  diag_epoch_last_anchor_valid = false;
  diag_epoch_last_anchor_pps_count = 0;
  diag_epoch_last_anchor_dwt_at_pps = 0;
  diag_epoch_last_anchor_cycles_per_s = 0;
  diag_epoch_last_anchor_qtimer_at_pps = 0;
  diag_epoch_last_anchor_counter32_at_pps_vclock = 0;
  diag_epoch_last_schedule_next_calls_before = 0;
  diag_epoch_last_schedule_next_calls_after = 0;
  // QTimer1 hardware and both interrupt tiers are owned by process_interrupt.
  // The ordinary loop delivers immutable CH2 facts through
  // timepop_accept_ch2_event_foreground(); TimePop registers no interrupt or
  // handoff callback.

  const uint32_t saved = critical_enter();
  diag_schedule_next_calls_from_other++;
  schedule_next();
  critical_exit(saved);
}

static timepop_handle_t arm_absolute_slot_internal(
  int64_t             target_gnss_ns,
  bool                recurring,
  uint64_t            recurring_period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  bool                isr_callback,
  uint32_t            target_dwt,
  timepop_priority_t  priority,
  timepop_handle_t    forced_handle
) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (target_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;

  char owned_name[MAX_TIMEPOP_NAME + 1] = {};
  if (!timepop_copy_name(owned_name, name)) {
    diag_arm_failures++;
    diag_name_too_long++;
    return TIMEPOP_INVALID_HANDLE;
  }
  const char* const owned_name_ptr = timepop_name_or_null(owned_name);

  const time_anchor_snapshot_t snap =
      timepop_anchor_snapshot("arm_absolute");
  uint32_t deadline = 0;
  if (!gnss_ns_to_vclock_deadline(target_gnss_ns, snap, deadline)) {
    return TIMEPOP_INVALID_HANDLE;
  }

  const uint32_t saved = critical_enter();

  const bool retired_named = retire_existing_named_slots(owned_name_ptr);
  if (retired_named) {
    diag_schedule_next_calls_from_other++;
    schedule_next();
  }

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active) continue;

    const timepop_handle_t h =
        (forced_handle != TIMEPOP_INVALID_HANDLE)
            ? forced_handle
            : allocate_handle_unlocked();

    slots[i] = {};
    slots[i].active         = true;
    slots[i].expired        = false;
    slots[i].recurring      = recurring;
    slots[i].is_absolute    = true;
    slots[i].recurrence_mode =
        (recurring && recurring_period_gnss_ns > 0)
            ? timepop_recurrence_mode_t::ABSOLUTE
            : timepop_recurrence_mode_t::NONE;
    slots[i].handle         = h;
    slots[i].period_ns      = recurring_period_gnss_ns;
    slots[i].period_ticks   = (recurring_period_gnss_ns > 0) ? ns_to_ticks(recurring_period_gnss_ns) : 0;
    slots[i].deadline       = deadline;
    slots[i].target_gnss_ns = target_gnss_ns;
    slots[i].callback       = callback;
    slots[i].user_data      = user_data;
    timepop_copy_owned_name(slots[i].name, owned_name);
    slots[i].priority       = priority;
    slots[i].fire_gnss_ns   = -1;
    slots[i].isr_callback   = isr_callback;
    slots[i].rearm_in_isr  = false;
    slots[i].recurring_rearmed_count = 0;
    slots[i].recurring_base_fixed = false;
    slots[i].recurring_base_counter32_fixed = false;
    slots[i].recurring_base_counter32 = 0;
    slots[i].recurring_next_index = 0;
    slots[i].recurring_last_skipped_intervals = 0;
    slots[i].recurring_total_skipped_intervals = 0;
    slots[i].recurring_immediate_expire_count = 0;
    slots[i].recurring_catchup_count = 0;
    slots[i].recurring_base_gnss_ns = target_gnss_ns;
    slots[i].recurring_period_gnss_ns = recurring_period_gnss_ns;
    slots[i].arm_vclock_raw = deadline;
    slots[i].arm_delta_ticks = 0;
    slots[i].first_expire_now = 0;
    slots[i].first_expire_recorded = false;

    if (target_dwt != 0) {
      slots[i].predicted_dwt    = target_dwt;
      slots[i].prediction_valid = true;
    } else {
      slots[i].predicted_dwt = predict_dwt_at_deadline(deadline, slots[i].prediction_valid);
    }

    record_slot_arm_diag(slots[i],
                         (target_dwt != 0)
                             ? timepop_arm_source_t::EXACT_ARM
                             : timepop_arm_source_t::ABSOLUTE_ARM,
                         true,
                         vclock_count(),
                         slots[i].target_gnss_ns);

    diag_schedule_next_calls_from_other++;
    schedule_next();
    update_slot_high_water();
    critical_exit(saved);
    return h;
  }

  diag_arm_failures++;
  critical_exit(saved);
  return TIMEPOP_INVALID_HANDLE;
}


static timepop_handle_t arm_anchored_recurring_isr_internal(
  int64_t             base_gnss_ns,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority,
  timepop_handle_t    forced_handle
) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (base_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;
  if (period_gnss_ns == 0) return TIMEPOP_INVALID_HANDLE;

  char owned_name[MAX_TIMEPOP_NAME + 1] = {};
  if (!timepop_copy_name(owned_name, name)) {
    diag_arm_failures++;
    diag_name_too_long++;
    return TIMEPOP_INVALID_HANDLE;
  }
  const char* const owned_name_ptr = timepop_name_or_null(owned_name);

  const uint32_t saved = critical_enter();

  const bool retired_named = retire_existing_named_slots(owned_name_ptr);
  if (retired_named) {
    diag_schedule_next_calls_from_other++;
    schedule_next();
  }

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active) continue;

    const timepop_handle_t h =
        (forced_handle != TIMEPOP_INVALID_HANDLE)
            ? forced_handle
            : allocate_handle_unlocked();

    slots[i] = {};
    slots[i].active = true;
    slots[i].expired = false;
    slots[i].recurring = true;
    slots[i].handle = h;
    slots[i].callback = callback;
    slots[i].user_data = user_data;
    timepop_copy_owned_name(slots[i].name, owned_name);
    slots[i].priority = priority;
    slots[i].fire_gnss_ns = -1;
    slots[i].isr_callback = true;
    slots[i].isr_callback_fired = false;
    slots[i].rearm_in_isr = true;
    slots[i].recurring_rearmed_count = 0;
    slots[i].recurring_immediate_expire_count = 0;
    slots[i].recurring_catchup_count = 0;

    if (!configure_anchored_recurring_slot(slots[i],
                                           base_gnss_ns,
                                           period_gnss_ns,
                                           timepop_arm_source_t::ANCHORED_RECURRING_ISR_ARM)) {
      slots[i] = {};
      diag_arm_failures++;
      critical_exit(saved);
      return TIMEPOP_INVALID_HANDLE;
    }

    diag_schedule_next_calls_from_other++;
    schedule_next();
    update_slot_high_water();
    critical_exit(saved);
    return h;
  }

  diag_arm_failures++;
  critical_exit(saved);
  return TIMEPOP_INVALID_HANDLE;
}

static timepop_handle_t arm_anchored_recurring_isr_from_counter32_internal(
  int64_t             base_gnss_ns,
  uint32_t            base_counter32,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority,
  timepop_handle_t    forced_handle
) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (base_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;
  if (period_gnss_ns == 0) return TIMEPOP_INVALID_HANDLE;

  char owned_name[MAX_TIMEPOP_NAME + 1] = {};
  if (!timepop_copy_name(owned_name, name)) {
    diag_arm_failures++;
    diag_name_too_long++;
    return TIMEPOP_INVALID_HANDLE;
  }
  const char* const owned_name_ptr = timepop_name_or_null(owned_name);

  const uint32_t saved = critical_enter();

  const bool retired_named = retire_existing_named_slots(owned_name_ptr);
  if (retired_named) {
    diag_schedule_next_calls_from_other++;
    schedule_next();
  }

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active) continue;

    const timepop_handle_t h =
        (forced_handle != TIMEPOP_INVALID_HANDLE)
            ? forced_handle
            : allocate_handle_unlocked();

    slots[i] = {};
    slots[i].active = true;
    slots[i].expired = false;
    slots[i].recurring = true;
    slots[i].handle = h;
    slots[i].callback = callback;
    slots[i].user_data = user_data;
    timepop_copy_owned_name(slots[i].name, owned_name);
    slots[i].priority = priority;
    slots[i].fire_gnss_ns = -1;
    slots[i].isr_callback = true;
    slots[i].isr_callback_fired = false;
    slots[i].rearm_in_isr = true;
    slots[i].recurring_rearmed_count = 0;
    slots[i].recurring_immediate_expire_count = 0;
    slots[i].recurring_catchup_count = 0;

    if (!configure_anchored_recurring_slot_from_counter32(
            slots[i],
            base_gnss_ns,
            base_counter32,
            period_gnss_ns,
            timepop_arm_source_t::ANCHORED_RECURRING_ISR_ARM)) {
      slots[i] = {};
      diag_arm_failures++;
      critical_exit(saved);
      return TIMEPOP_INVALID_HANDLE;
    }

    diag_schedule_next_calls_from_other++;
    schedule_next();
    update_slot_high_water();
    critical_exit(saved);
    return h;
  }

  diag_arm_failures++;
  critical_exit(saved);
  return TIMEPOP_INVALID_HANDLE;
}

// ============================================================================
// Arm — relative scheduling ("from now")
// ============================================================================
//
// This is the ONLY arming path that reads the ambient VCLOCK counter,
// because "from now" inherently requires knowing "now."

static timepop_handle_t arm_relative_slot_internal(
  uint64_t            delay_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  bool                isr_callback,
  bool                rearm_in_isr,
  timepop_priority_t  priority,
  timepop_handle_t    forced_handle,
  bool                service_when_due
) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (rearm_in_isr && (!recurring || !isr_callback)) return TIMEPOP_INVALID_HANDLE;
  if (service_when_due && (!recurring || isr_callback || rearm_in_isr)) __builtin_trap();

  char owned_name[MAX_TIMEPOP_NAME + 1] = {};
  if (!timepop_copy_name(owned_name, name)) {
    diag_arm_failures++;
    diag_name_too_long++;
    return TIMEPOP_INVALID_HANDLE;
  }
  const char* const owned_name_ptr = timepop_name_or_null(owned_name);

  const uint32_t saved = critical_enter();

  const bool retired_named = retire_existing_named_slots(owned_name_ptr);
  if (retired_named) {
    diag_schedule_next_calls_from_other++;
    schedule_next();
  }

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active) continue;

    const timepop_handle_t h =
        (forced_handle != TIMEPOP_INVALID_HANDLE)
            ? forced_handle
            : allocate_handle_unlocked();

    slots[i] = {};
    slots[i].active       = true;
    slots[i].expired      = false;
    slots[i].recurring    = recurring;
    slots[i].is_absolute  = false;
    slots[i].service_when_due = service_when_due;
    slots[i].recurrence_mode = timepop_recurrence_mode_t::NONE;
    slots[i].handle       = h;
    slots[i].period_ns    = delay_gnss_ns;
    slots[i].callback     = callback;
    slots[i].user_data    = user_data;
    timepop_copy_owned_name(slots[i].name, owned_name);
    slots[i].priority     = priority;
    slots[i].fire_gnss_ns = -1;
    slots[i].target_gnss_ns = -1;
    slots[i].isr_callback = isr_callback;
    slots[i].isr_callback_fired = false;
    slots[i].rearm_in_isr = rearm_in_isr;
    slots[i].recurring_rearmed_count = 0;
    slots[i].recurring_base_fixed = false;
    slots[i].recurring_base_counter32_fixed = false;
    slots[i].recurring_base_counter32 = 0;
    slots[i].recurring_next_index = 0;
    slots[i].recurring_last_skipped_intervals = 0;
    slots[i].recurring_total_skipped_intervals = 0;
    slots[i].recurring_immediate_expire_count = 0;
    slots[i].recurring_catchup_count = 0;
    slots[i].recurring_base_gnss_ns = 0;
    slots[i].recurring_period_gnss_ns = 0;
    slots[i].arm_vclock_raw = 0;
    slots[i].arm_delta_ticks = 0;
    slots[i].first_expire_now = 0;
    slots[i].first_expire_recorded = false;

    const uint32_t ticks = ns_to_ticks(delay_gnss_ns);
    slots[i].period_ticks = ticks;

    // Relative scheduling: "from now" requires reading the counter.
    const uint32_t now = vclock_count();
    slots[i].deadline = now + ticks;
    slots[i].arm_vclock_raw = now;
    slots[i].arm_delta_ticks = ticks;

    if (recurring) {
      // Recurring timers are phase-locked to the PPS/VCLOCK grid implied by
      // their period.  The first fire snaps to the next legal grid boundary;
      // subsequent fires advance by the exact period.  Critical ISR recurring
      // slots keep this phase grid when possible, but will rearm from the
      // captured IRQ event if the anchor is temporarily unavailable.
      if (!configure_phase_locked_recurring_slot(slots[i], delay_gnss_ns)) {
        slots[i].recurrence_mode = timepop_recurrence_mode_t::RELATIVE;
        slots[i].recurring_period_gnss_ns = delay_gnss_ns;
      }
    }

    slots[i].predicted_dwt = predict_dwt_at_deadline(
      slots[i].deadline, slots[i].prediction_valid);

    if (slots[i].prediction_valid && slots[i].target_gnss_ns < 0) {
      slots[i].target_gnss_ns = time_gnss_ns_at_dwt(slots[i].predicted_dwt);
    }

    record_slot_arm_diag(slots[i],
                         slots[i].is_absolute
                             ? timepop_arm_source_t::RELATIVE_ARM_PHASE_LOCKED
                             : timepop_arm_source_t::RELATIVE_ARM,
                         true,
                         vclock_count(),
                         slots[i].target_gnss_ns);

    diag_schedule_next_calls_from_other++;
    schedule_next();

    update_slot_high_water();
    critical_exit(saved);
    return h;
  }

  diag_arm_failures++;
  critical_exit(saved);
  return TIMEPOP_INVALID_HANDLE;
}

timepop_handle_t timepop_arm(
  uint64_t            delay_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  return timepop_arm_with_priority(delay_gnss_ns,
                                   recurring,
                                   callback,
                                   user_data,
                                   name,
                                   TIMEPOP_PRIORITY_DEFAULT);
}

timepop_handle_t timepop_arm_recurring_service(
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  if (timepop_current_ipsr() != 0U || foreground_ready_evaluating) __builtin_trap();
  uint32_t period_ticks = 0U;
  if (!period_ns_to_exact_ticks(period_gnss_ns, period_ticks)) {
    return TIMEPOP_INVALID_HANDLE;
  }
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_relative_arm(period_gnss_ns, true, callback, user_data,
                                       name, false, false,
                                       TIMEPOP_PRIORITY_DEFAULT, true);
  }
  return arm_relative_slot_internal(period_gnss_ns, true, callback, user_data,
                                    name, false, false, TIMEPOP_PRIORITY_DEFAULT,
                                    TIMEPOP_INVALID_HANDLE, true);
}

timepop_handle_t timepop_arm_with_priority(
  uint64_t            delay_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
) {
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_relative_arm(delay_gnss_ns,
                                       recurring,
                                       callback,
                                       user_data,
                                       name,
                                       false,
                                       false,
                                       priority);
  }

  return arm_relative_slot_internal(delay_gnss_ns,
                                    recurring,
                                    callback,
                                    user_data,
                                    name,
                                    false,
                                    false,
                                    priority);
}

timepop_handle_t timepop_arm_recurring_isr(
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  return timepop_arm_recurring_isr_with_priority(period_gnss_ns,
                                                 callback,
                                                 user_data,
                                                 name,
                                                 TIMEPOP_PRIORITY_DEFAULT);
}

timepop_handle_t timepop_arm_recurring_isr_with_priority(
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
) {
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_relative_arm(period_gnss_ns,
                                       true,
                                       callback,
                                       user_data,
                                       name,
                                       true,
                                       true,
                                       priority);
  }

  return arm_relative_slot_internal(period_gnss_ns,
                                    true,
                                    callback,
                                    user_data,
                                    name,
                                    true,
                                    true,
                                    priority);
}


timepop_handle_t timepop_arm_recurring_isr_from_base(
  int64_t             base_gnss_ns,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  return timepop_arm_recurring_isr_from_base_with_priority(base_gnss_ns,
                                                           period_gnss_ns,
                                                           callback,
                                                           user_data,
                                                           name,
                                                           TIMEPOP_PRIORITY_DEFAULT);
}

timepop_handle_t timepop_arm_recurring_isr_from_base_with_priority(
  int64_t             base_gnss_ns,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
) {
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_anchored_isr_arm(base_gnss_ns,
                                           period_gnss_ns,
                                           callback,
                                           user_data,
                                           name,
                                           priority);
  }

  return arm_anchored_recurring_isr_internal(base_gnss_ns,
                                             period_gnss_ns,
                                             callback,
                                             user_data,
                                             name,
                                             priority);
}

timepop_handle_t timepop_arm_recurring_isr_from_base_counter32(
  int64_t             base_gnss_ns,
  uint32_t            base_counter32,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  return timepop_arm_recurring_isr_from_base_counter32_with_priority(base_gnss_ns,
                                                                     base_counter32,
                                                                     period_gnss_ns,
                                                                     callback,
                                                                     user_data,
                                                                     name,
                                                                     TIMEPOP_PRIORITY_DEFAULT);
}

timepop_handle_t timepop_arm_recurring_isr_from_base_counter32_with_priority(
  int64_t             base_gnss_ns,
  uint32_t            base_counter32,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
) {
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_anchored_isr_counter32_arm(base_gnss_ns,
                                                     base_counter32,
                                                     period_gnss_ns,
                                                     callback,
                                                     user_data,
                                                     name,
                                                     priority);
  }

  return arm_anchored_recurring_isr_from_counter32_internal(base_gnss_ns,
                                                           base_counter32,
                                                           period_gnss_ns,
                                                           callback,
                                                           user_data,
                                                           name,
                                                           priority);
}

timepop_handle_t timepop_arm_asap(
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  return arm_deferred(asap_slots,
                      MAX_ASAP_SLOTS,
                      alap_slots,
                      MAX_ALAP_SLOTS,
                      diag_asap_arm_failures,
                      diag_asap_armed,
                      diag_asap_last_armed_dwt,
                      diag_asap_last_armed_name,
                      diag_asap_slots_high_water,
                      diag_asap_replacements,
                      diag_alap_cancelled,
                      diag_asap_arm_while_dispatching,
                      callback,
                      user_data,
                      name);
}

timepop_handle_t timepop_arm_alap(
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  return arm_deferred(alap_slots,
                      MAX_ALAP_SLOTS,
                      asap_slots,
                      MAX_ASAP_SLOTS,
                      diag_alap_arm_failures,
                      diag_alap_armed,
                      diag_alap_last_armed_dwt,
                      diag_alap_last_armed_name,
                      diag_alap_slots_high_water,
                      diag_alap_replacements,
                      diag_asap_cancelled,
                      diag_alap_arm_while_dispatching,
                      callback,
                      user_data,
                      name);
}

// ============================================================================
// Arm — absolute scheduling (deterministic, no ambient "now")
// ============================================================================
//
// Converts the target GNSS nanosecond to a VCLOCK deadline using the time
// anchor via pure arithmetic.  No call to vclock_count().  No call to
// time_gnss_ns_now().  The deadline is geared from the anchor, not measured
// from ambient time.

timepop_handle_t timepop_arm_at(
  int64_t             target_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  // Public absolute timers remain one-shot unless a future API supplies an
  // explicit absolute recurrence period.
  (void)recurring;
  return timepop_arm_at_with_priority(target_gnss_ns,
                                      false,
                                      callback,
                                      user_data,
                                      name,
                                      TIMEPOP_PRIORITY_DEFAULT);
}

timepop_handle_t timepop_arm_at_with_priority(
  int64_t             target_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
) {
  // Public absolute timers remain one-shot unless a future API supplies an
  // explicit absolute recurrence period.
  (void)recurring;
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_absolute_arm(target_gnss_ns,
                                       false,
                                       0,
                                       callback,
                                       user_data,
                                       name,
                                       false,
                                       0,
                                       priority);
  }

  return arm_absolute_slot_internal(target_gnss_ns,
                                    false,
                                    0,
                                    callback,
                                    user_data,
                                    name,
                                    false,
                                    0,
                                    priority);
}

// ============================================================================
// Arm — anchor-relative GNSS scheduling
// ============================================================================

timepop_handle_t timepop_arm_from_anchor(
  int64_t             anchor_gnss_ns,
  int64_t             offset_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (anchor_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;

  const int64_t target_gnss_ns = anchor_gnss_ns + offset_gnss_ns;
  if (target_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;
  if (target_gnss_ns <= anchor_gnss_ns && offset_gnss_ns > 0) {
    return TIMEPOP_INVALID_HANDLE;
  }

  return timepop_arm_from_anchor_with_priority(anchor_gnss_ns,
                                               offset_gnss_ns,
                                               recurring,
                                               callback,
                                               user_data,
                                               name,
                                               TIMEPOP_PRIORITY_DEFAULT);
}

timepop_handle_t timepop_arm_from_anchor_with_priority(
  int64_t             anchor_gnss_ns,
  int64_t             offset_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
) {
  if (!callback) return TIMEPOP_INVALID_HANDLE;
  if (anchor_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;

  const int64_t target_gnss_ns = anchor_gnss_ns + offset_gnss_ns;
  if (target_gnss_ns <= 0) return TIMEPOP_INVALID_HANDLE;
  if (target_gnss_ns <= anchor_gnss_ns && offset_gnss_ns > 0) {
    return TIMEPOP_INVALID_HANDLE;
  }

  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_absolute_arm(target_gnss_ns,
                                       recurring,
                                       recurring ? 1000000000ULL : 0ULL,
                                       callback,
                                       user_data,
                                       name,
                                       false,
                                       0,
                                       priority);
  }

  return arm_absolute_slot_internal(target_gnss_ns,
                                    recurring,
                                    recurring ? 1000000000ULL : 0ULL,
                                    callback,
                                    user_data,
                                    name,
                                    false,
                                    0,
                                    priority);
}

// ============================================================================
// Arm — caller-owned exact target path (deterministic, no ambient "now")
// ============================================================================
//
// The caller provides both the GNSS nanosecond target and the DWT prediction.
// The VCLOCK deadline is computed from the time anchor — no ambient read.

timepop_handle_t timepop_arm_ns(
  int64_t             target_gnss_ns,
  uint32_t            target_dwt,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  bool                isr_callback
) {
  return timepop_arm_ns_with_priority(target_gnss_ns,
                                      target_dwt,
                                      callback,
                                      user_data,
                                      name,
                                      isr_callback,
                                      TIMEPOP_PRIORITY_DEFAULT);
}

timepop_handle_t timepop_arm_ns_with_priority(
  int64_t             target_gnss_ns,
  uint32_t            target_dwt,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  bool                isr_callback,
  timepop_priority_t  priority
) {
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_absolute_arm(target_gnss_ns,
                                       false,
                                       0,
                                       callback,
                                       user_data,
                                       name,
                                       isr_callback,
                                       target_dwt,
                                       priority);
  }

  return arm_absolute_slot_internal(target_gnss_ns,
                                    false,
                                    0,
                                    callback,
                                    user_data,
                                    name,
                                    isr_callback,
                                    target_dwt,
                                    priority);
}

// ============================================================================
// Cancel
// ============================================================================

bool timepop_cancel(timepop_handle_t handle) {
  if (handle == TIMEPOP_INVALID_HANDLE) return false;
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_cancel_handle(handle);
  }

  const uint32_t saved = critical_enter();
  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active && slots[i].handle == handle) {
      slots[i].active = false;
      diag_schedule_next_calls_from_other++;
      schedule_next();
      critical_exit(saved);
      return true;
    }
  }
  if (deferred_cancel_pending_by_handle_unlocked(asap_slots,
                                                 MAX_ASAP_SLOTS,
                                                 handle,
                                                 diag_asap_cancelled)) {
    critical_exit(saved);
    return true;
  }
  if (deferred_cancel_pending_by_handle_unlocked(alap_slots,
                                                 MAX_ALAP_SLOTS,
                                                 handle,
                                                 diag_alap_cancelled)) {
    critical_exit(saved);
    return true;
  }
  critical_exit(saved);
  return false;
}

uint32_t timepop_cancel_by_name(const char* name) {
  if (!name) return 0;
  if (timepop_should_queue_dispatch_mutation()) {
    return queue_dispatch_cancel_name(name) ? 1U : 0U;
  }

  uint32_t timed_cancelled = 0;
  uint32_t deferred_cancelled = 0;
  const uint32_t saved = critical_enter();

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active && slots[i].name[0] && strcmp(slots[i].name, name) == 0) {
      slots[i].active = false;
      timed_cancelled++;
    }
  }

  deferred_cancelled +=
      deferred_cancel_pending_by_name_unlocked(asap_slots,
                                               MAX_ASAP_SLOTS,
                                               name,
                                               diag_asap_cancelled);
  deferred_cancelled +=
      deferred_cancel_pending_by_name_unlocked(alap_slots,
                                               MAX_ALAP_SLOTS,
                                               name,
                                               diag_alap_cancelled);

  if (timed_cancelled > 0) {
    diag_schedule_next_calls_from_other++;
    schedule_next();
  }
  if (deferred_cancelled > 0 &&
      (deferred_any_pending(asap_slots, MAX_ASAP_SLOTS) ||
       deferred_any_pending(alap_slots, MAX_ALAP_SLOTS))) {
    timepop_pending = true;
  }

  critical_exit(saved);
  return timed_cancelled + deferred_cancelled;
}

// ============================================================================
// Dispatch
// ============================================================================

void timepop_dispatch(void) {
  if (timepop_current_ipsr() != 0U || dispatch_depth != 0U ||
      foreground_ready_evaluating) __builtin_trap();

  // The high-rate registered-service path neither allocates a deferred slot
  // nor enters the priority-16 mask used by ordinary scheduler mutations.
  // An ISR arriving after this read is observed by the service/idle checks;
  // this branch never clears its pending testimony.
  if (!timepop_pending) {
    if (!timepop_service_foreground_clients()) {
      timepop_idle_witness_spin_until_pending();
    }
    return;
  }
  {
    const uint32_t saved = critical_enter();
    timepop_pending = false;
    critical_exit(saved);
  }

  diag_dispatch_calls++;

  TIMEPOP_DISPATCH_TRACE(
      timepop_dispatch_trace_stage_t::DISPATCH_ENTER,
      timepop_dispatch_trace_kind_t::DISPATCH,
      TIMEPOP_DISPATCH_TRACE_NO_SLOT,
      TIMEPOP_INVALID_HANDLE,
      nullptr,
      nullptr,
      nullptr,
      nullptr,
      diag_dispatch_calls);

  timepop_dispatch_enter(timepop_dispatch_phase_t::ASAP);

  TIMEPOP_DISPATCH_TRACE(
      timepop_dispatch_trace_stage_t::PHASE_ASAP,
      timepop_dispatch_trace_kind_t::DISPATCH,
      TIMEPOP_DISPATCH_TRACE_NO_SLOT,
      TIMEPOP_INVALID_HANDLE,
      nullptr,
      nullptr,
      nullptr,
      nullptr,
      deferred_pending_count(asap_slots, MAX_ASAP_SLOTS));

  dispatch_deferred_phase(asap_slots,
                          MAX_ASAP_SLOTS,
                          diag_asap_dispatched,
                          diag_asap_last_dispatch_dwt);

  timepop_apply_dispatch_mutations("after_asap");
  timepop_dispatch_set_phase(timepop_dispatch_phase_t::TIMED);

  TIMEPOP_DISPATCH_TRACE(
      timepop_dispatch_trace_stage_t::PHASE_TIMED,
      timepop_dispatch_trace_kind_t::DISPATCH,
      TIMEPOP_DISPATCH_TRACE_NO_SLOT,
      TIMEPOP_INVALID_HANDLE,
      nullptr,
      nullptr,
      nullptr,
      nullptr,
      expired_count);

  const uint32_t dispatch_now = vclock_count();
  (void)dispatch_now;

  bool scheduled_callback_dispatched[MAX_SLOTS] = {};
  for (;;) {
    const uint32_t i = select_next_scheduled_callback_slot_by_priority(
        scheduled_callback_dispatched);
    if (i >= MAX_SLOTS) break;
    scheduled_callback_dispatched[i] = true;

    // Keep the slot quarantined as expired while its scheduled-context
    // callback runs.  A callback is allowed to arm/cancel other TimePop work,
    // and those operations may call schedule_next().  If we clear expired
    // before the recurring rearm has installed a new deadline, schedule_next()
    // can rediscover this same slot with its old, already-past deadline and
    // manufacture a false SCHEDULE_NEXT expiry.  The slot remains expired until
    // its next appointment is fully authored below.
    const bool callback_already_ran = slots[i].isr_callback_fired;
    const bool service_when_due = slots[i].service_when_due;
    const timepop_handle_t callback_handle = slots[i].handle;
    const timepop_callback_t callback = slots[i].callback;
    void* const callback_user_data = slots[i].user_data;
    const char* const callback_name = timepop_name_or_null(slots[i].name);
    const uint32_t selected_flags =
        timepop_dispatch_trace_slot_flags(slots[i]) |
        (callback_already_ran ? 0x00000100UL : 0U);

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::TIMED_SELECTED,
        timepop_dispatch_trace_kind_t::TIMED,
        i,
        callback_handle,
        callback,
        slots[i].callback,
        callback_user_data,
        callback_name,
        selected_flags);

    slots[i].isr_callback_fired = false;

    if (!callback_already_ran) {
      // ── Timed scheduled-context callback ──
      timepop_ctx_t ctx{};
      timepop_diag_t diag{};
      if (!service_when_due) {
        slot_build_ctx(slots[i], ctx);
        slot_build_diag(slots[i], 0, diag);
      }

      const uint32_t start = ARM_DWT_CYCCNT;

      if (slots[i].fire_dwt_cyccnt != 0) {
        const uint32_t latency = start - slots[i].fire_dwt_cyccnt;
        diag_timed_dispatch_latency_count++;
        diag_timed_dispatch_latency_last_cycles = latency;
        diag_timed_dispatch_latency_cycles_sum += (uint64_t)latency;
        if (latency > diag_timed_dispatch_latency_max_cycles) {
          diag_timed_dispatch_latency_max_cycles = latency;
        }
        timepop_copy_name(diag_timed_dispatch_last_name, callback_name);
      }

      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::CALLBACK_ENTER,
          timepop_dispatch_trace_kind_t::TIMED,
          i,
          callback_handle,
          callback,
          slots[i].callback,
          callback_user_data,
          callback_name,
          timepop_dispatch_trace_slot_flags(slots[i]));

      // The local target is the exact pointer recorded immediately above.
      // If it is corrupt, the retained CALL_ENTER entry survives the resulting
      // instruction-access fault.  If return state is corrupt, CALL_RETURN is
      // absent even though the recorded callback target was executable.
      callback(service_when_due ? nullptr : &ctx,
               service_when_due ? nullptr : &diag, callback_user_data);

      const uint32_t end = ARM_DWT_CYCCNT;
      const uint32_t body_cycles = end - start;

      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::CALLBACK_RETURN,
          timepop_dispatch_trace_kind_t::TIMED,
          i,
          slots[i].handle,
          callback,
          slots[i].callback,
          callback_user_data,
          callback_name,
          body_cycles);

      diag_timed_dispatch_callback_body_last_cycles = body_cycles;
      if (body_cycles > diag_timed_dispatch_callback_body_max_cycles) {
        diag_timed_dispatch_callback_body_max_cycles = body_cycles;
      }

      diag_dispatch_callbacks++;

      timepop_apply_dispatch_mutations("timed_callback");
    }

    const bool handle_matches = slots[i].handle == callback_handle;
    const bool callback_matches = slots[i].callback == callback;
    const uint32_t post_callback_flags =
        timepop_dispatch_trace_slot_flags(slots[i]) |
        (callback_already_ran ? 0x00000100UL : 0U) |
        (handle_matches ? 0x00000200UL : 0U) |
        (callback_matches ? 0x00000400UL : 0U);

    TIMEPOP_DISPATCH_TRACE(
        timepop_dispatch_trace_stage_t::TIMED_SLOT_AFTER_CALLBACK,
        timepop_dispatch_trace_kind_t::TIMED,
        i,
        slots[i].handle,
        callback,
        slots[i].callback,
        slots[i].user_data,
        slots[i].name,
        post_callback_flags);

    // The callback may have cancelled or otherwise retired this slot.  Do not
    // resurrect it by performing the normal recurring rearm path afterward.
    if (!slots[i].active) {
      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::SLOT_RETIRED,
          timepop_dispatch_trace_kind_t::TIMED,
          i,
          callback_handle,
          callback,
          slots[i].callback,
          callback_user_data,
          callback_name,
          1U);  // callback/mutation retired the slot
      slots[i].expired = false;
      slots[i].isr_callback_fired = false;
      continue;
    }
    if (slots[i].handle != callback_handle) {
      // A dispatch-time mutation replaced this table entry at a safe barrier.
      // Do not let the completed callback clean up or rearm the new occupant.
      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::SLOT_REPLACED,
          timepop_dispatch_trace_kind_t::TIMED,
          i,
          slots[i].handle,
          callback,
          slots[i].callback,
          slots[i].user_data,
          slots[i].name,
          callback_handle);
      continue;
    }

    // Services coalesce overdue work into this one callback. Always choose a
    // future appointment; never replay the missed intervals. Anchor loss must
    // not retire transport/publication while CLOCKS reacquires its epoch.
    if (slots[i].service_when_due) {
      timepop_slot_t& slot = slots[i];
      if (!slot.recurring || slot.isr_callback || slot.rearm_in_isr ||
          slot.period_ticks == 0U) __builtin_trap();
      const uint32_t old_deadline = slot.deadline;
      const bool phase_locked =
          configure_phase_locked_recurring_slot(slot, slot.period_ns);
      const uint32_t now = vclock_count();
      const uint32_t skipped = deadline_passed(old_deadline, now)
          ? (now - old_deadline) / slot.period_ticks : 0U;
      slot.recurring_last_skipped_intervals = skipped;
      slot.recurring_total_skipped_intervals += skipped;
      if (!phase_locked || deadline_reached_or_passed(slot.deadline, now)) {
        slot.deadline = now + slot.period_ticks;
        slot.arm_vclock_raw = now;
        slot.arm_delta_ticks = slot.period_ticks;
        slot.is_absolute = false;
        slot.recurrence_mode = timepop_recurrence_mode_t::RELATIVE;
        slot.target_gnss_ns = -1;
      }
      slot.recurring_rearmed_count++;
      slot.predicted_dwt = predict_dwt_at_deadline(
          slot.deadline, slot.prediction_valid);
      slot.expired = false;
      record_slot_arm_diag(slot,
                           slot.is_absolute
                               ? timepop_arm_source_t::DISPATCH_PHASE_LOCKED_REARM
                               : timepop_arm_source_t::DISPATCH_RELATIVE_REARM,
                           true, now, slot.target_gnss_ns);
      const uint32_t saved = critical_enter();
      diag_schedule_next_calls_from_dispatch++;
      schedule_next();
      critical_exit(saved);
      continue;
    }

    // ── Recurring rearm ──
    if (slots[i].recurring) {
      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::REARM_BEGIN,
          timepop_dispatch_trace_kind_t::REARM,
          i,
          slots[i].handle,
          callback,
          slots[i].callback,
          slots[i].user_data,
          slots[i].name,
          slots[i].deadline);

      if (slots[i].recurrence_mode == timepop_recurrence_mode_t::ABSOLUTE &&
          slots[i].recurring_period_gnss_ns > 0 &&
          slots[i].target_gnss_ns > 0) {
        int64_t next_target_gnss_ns =
            slots[i].target_gnss_ns +
            (int64_t)slots[i].recurring_period_gnss_ns;
        const int64_t now_gnss_ns = time_gnss_ns_now();
        if (slots[i].recurring_base_fixed &&
            slots[i].recurring_base_gnss_ns > 0) {
          uint32_t skipped = 0;
          if (!anchored_next_target_gnss_ns(
                  slots[i].recurring_base_gnss_ns,
                  slots[i].recurring_period_gnss_ns,
                  now_gnss_ns,
                  next_target_gnss_ns,
                  &skipped)) {
            slots[i].active = false;
            slots[i].expired = false;
            slots[i].isr_callback_fired = false;
            TIMEPOP_DISPATCH_TRACE(
                timepop_dispatch_trace_stage_t::SLOT_RETIRED,
                timepop_dispatch_trace_kind_t::REARM,
                i,
                callback_handle,
                callback,
                slots[i].callback,
                slots[i].user_data,
                slots[i].name,
                2U);  // absolute grid could not author a next target
            continue;
          }
          if (next_target_gnss_ns >
              slots[i].target_gnss_ns +
                  (int64_t)slots[i].recurring_period_gnss_ns) {
            slots[i].recurring_immediate_expire_count++;
            slots[i].recurring_catchup_count += skipped;
          }
          slots[i].recurring_last_skipped_intervals = skipped;
          slots[i].recurring_total_skipped_intervals += skipped;
        } else if (now_gnss_ns >= 0 &&
                   next_target_gnss_ns <= now_gnss_ns) {
          const uint64_t missed =
              (uint64_t)((now_gnss_ns - next_target_gnss_ns) /
                         (int64_t)slots[i].recurring_period_gnss_ns) +
              1ULL;
          next_target_gnss_ns +=
              (int64_t)(missed * slots[i].recurring_period_gnss_ns);
          slots[i].recurring_immediate_expire_count++;
          slots[i].recurring_catchup_count += (uint32_t)missed;
          slots[i].recurring_last_skipped_intervals = (uint32_t)missed;
          slots[i].recurring_total_skipped_intervals += (uint32_t)missed;
        }

        const time_anchor_snapshot_t snap =
            timepop_anchor_snapshot("dispatch_rearm");
        uint32_t next_deadline = 0;
        if (!gnss_ns_to_vclock_deadline(
                next_target_gnss_ns, snap, next_deadline)) {
          slots[i].active = false;
          slots[i].expired = false;
          slots[i].isr_callback_fired = false;
          TIMEPOP_DISPATCH_TRACE(
              timepop_dispatch_trace_stage_t::SLOT_RETIRED,
              timepop_dispatch_trace_kind_t::REARM,
              i,
              callback_handle,
              callback,
              slots[i].callback,
              slots[i].user_data,
              slots[i].name,
              3U);  // GNSS target could not convert to a VCLOCK deadline
        } else {
          slots[i].target_gnss_ns = next_target_gnss_ns;
          slots[i].deadline = next_deadline;
          slots[i].recurring_rearmed_count++;
          slots[i].predicted_dwt = predict_dwt_at_deadline(
              slots[i].deadline, slots[i].prediction_valid);
          slots[i].expired = false;
          record_slot_arm_diag(slots[i],
                               timepop_arm_source_t::DISPATCH_ABSOLUTE_REARM,
                               true,
                               vclock_count(),
                               slots[i].target_gnss_ns);
          const uint32_t saved = critical_enter();
          diag_schedule_next_calls_from_dispatch++;
          schedule_next();
          critical_exit(saved);

          TIMEPOP_DISPATCH_TRACE(
              timepop_dispatch_trace_stage_t::REARM_END,
              timepop_dispatch_trace_kind_t::REARM,
              i,
              slots[i].handle,
              callback,
              slots[i].callback,
              slots[i].user_data,
              slots[i].name,
              slots[i].deadline);
        }
      } else if (slots[i].period_ticks == 0) {
        slots[i].active = false;
        slots[i].expired = false;
        slots[i].isr_callback_fired = false;
        TIMEPOP_DISPATCH_TRACE(
            timepop_dispatch_trace_stage_t::SLOT_RETIRED,
            timepop_dispatch_trace_kind_t::REARM,
            i,
            callback_handle,
            callback,
            slots[i].callback,
            slots[i].user_data,
            slots[i].name,
            4U);  // recurring slot had no lawful period
      } else {
        // Relative recurring is only a bootstrap/fallback state.  As soon as a
        // lawful time anchor is available, promote it onto the PPS/VCLOCK phase
        // grid for its period.
        const uint64_t period_ns = slots[i].recurring_period_gnss_ns
            ? slots[i].recurring_period_gnss_ns
            : slots[i].period_ns;
        if (configure_phase_locked_recurring_slot(slots[i], period_ns)) {
          slots[i].recurring_rearmed_count++;
        } else {
          // Last-resort relative recurrence: advance deadline by one period.
          slots[i].deadline += slots[i].period_ticks;
          slots[i].recurring_rearmed_count++;

          // Catch-up: if we fell behind, skip forward.  Equality belongs to the
          // hardware compare path; foreground catch-up only handles already-
          // past deadlines.
          uint32_t now = vclock_count();
          if (deadline_passed(slots[i].deadline, now)) {
            slots[i].recurring_immediate_expire_count++;
            slots[i].deadline = now + slots[i].period_ticks;
            slots[i].recurring_catchup_count++;
          }
        }

        slots[i].predicted_dwt = predict_dwt_at_deadline(
            slots[i].deadline, slots[i].prediction_valid);

        if (slots[i].prediction_valid && slots[i].target_gnss_ns < 0) {
          slots[i].target_gnss_ns =
              time_gnss_ns_at_dwt(slots[i].predicted_dwt);
        }

        slots[i].expired = false;
        record_slot_arm_diag(
            slots[i],
            slots[i].is_absolute
                ? timepop_arm_source_t::DISPATCH_PHASE_LOCKED_REARM
                : timepop_arm_source_t::DISPATCH_RELATIVE_REARM,
            true,
            vclock_count(),
            slots[i].target_gnss_ns);
        const uint32_t saved = critical_enter();
        diag_schedule_next_calls_from_dispatch++;
        schedule_next();
        critical_exit(saved);

        TIMEPOP_DISPATCH_TRACE(
            timepop_dispatch_trace_stage_t::REARM_END,
            timepop_dispatch_trace_kind_t::REARM,
            i,
            slots[i].handle,
            callback,
            slots[i].callback,
            slots[i].user_data,
            slots[i].name,
            slots[i].deadline);
      }
    } else {
      slots[i].active = false;
      slots[i].expired = false;
      slots[i].isr_callback_fired = false;
      TIMEPOP_DISPATCH_TRACE(
          timepop_dispatch_trace_stage_t::SLOT_RETIRED,
          timepop_dispatch_trace_kind_t::TIMED,
          i,
          callback_handle,
          callback,
          slots[i].callback,
          slots[i].user_data,
          slots[i].name,
          5U);  // normal one-shot completion
    }
  }

  timepop_apply_dispatch_mutations("after_timed");
  timepop_dispatch_set_phase(timepop_dispatch_phase_t::ALAP);

  TIMEPOP_DISPATCH_TRACE(
      timepop_dispatch_trace_stage_t::PHASE_ALAP,
      timepop_dispatch_trace_kind_t::DISPATCH,
      TIMEPOP_DISPATCH_TRACE_NO_SLOT,
      TIMEPOP_INVALID_HANDLE,
      nullptr,
      nullptr,
      nullptr,
      nullptr,
      deferred_pending_count(alap_slots, MAX_ALAP_SLOTS));

  dispatch_deferred_phase(alap_slots,
                          MAX_ALAP_SLOTS,
                          diag_alap_dispatched,
                          diag_alap_last_dispatch_dwt);

  timepop_apply_dispatch_mutations("after_alap");

  if (deferred_any_pending(asap_slots, MAX_ASAP_SLOTS) ||
      deferred_any_pending(alap_slots, MAX_ALAP_SLOTS) ||
      dispatch_mutation_count != 0) {
    timepop_pending = true;
  }

  timepop_dispatch_leave();

  TIMEPOP_DISPATCH_TRACE(
      timepop_dispatch_trace_stage_t::DISPATCH_LEAVE,
      timepop_dispatch_trace_kind_t::DISPATCH,
      TIMEPOP_DISPATCH_TRACE_NO_SLOT,
      TIMEPOP_INVALID_HANDLE,
      nullptr,
      nullptr,
      nullptr,
      nullptr,
      timepop_pending ? 1U : 0U);

  // Finish the ordinary scheduler transaction before servicing registered
  // clients. Each gets at most one service per pass, after ASAP/timed/ALAP work.
  if (!timepop_pending && !timepop_service_foreground_clients()) {
    timepop_idle_witness_spin_until_pending();
  }
}

// ============================================================================
// Epoch boundary
// ============================================================================
//
// A VCLOCK epoch change rebases the synthetic counter coordinate system used
// by every timed TimePop deadline.  No pre-existing timed deadline may survive
// that boundary.  Recurring slots are re-authored into the new epoch so core
// services such as transport polling can continue; one-shot timed slots are
// cancelled because their old-epoch target cannot be interpreted safely.

void timepop_epoch_changed(uint32_t epoch_sequence) {
  // Release hardware, not the owner's result. Old-epoch actions cannot replay.
  (void)timepop_action_cancel();
  const uint32_t saved = critical_enter();
  const time_anchor_snapshot_t epoch_anchor =
      timepop_anchor_snapshot("epoch_changed");
  diag_epoch_last_anchor_ok = epoch_anchor.ok;
  diag_epoch_last_anchor_valid = epoch_anchor.valid;
  diag_epoch_last_anchor_pps_count = epoch_anchor.pps_count;
  diag_epoch_last_anchor_dwt_at_pps = epoch_anchor.dwt_at_pps;
  diag_epoch_last_anchor_cycles_per_s = epoch_anchor.dwt_cycles_per_s;
  diag_epoch_last_anchor_qtimer_at_pps = epoch_anchor.qtimer_at_pps;
  diag_epoch_last_anchor_counter32_at_pps_vclock =
      epoch_anchor.counter32_at_pps_vclock;
  diag_epoch_last_schedule_next_calls_before = diag_schedule_next_calls_total;

  uint32_t timed_seen = 0;
  uint32_t recurring_rearmed = 0;
  uint32_t recurring_failures = 0;
  uint32_t one_shot_cancelled = 0;
  uint32_t expired_cleared = 0;
  uint32_t asap_active = 0;
  uint32_t alap_active = 0;

  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].active && !slots[i].expired) continue;
    timed_seen++;
    if (slots[i].expired) expired_cleared++;

    if (slots[i].active && slots[i].recurring) {
      if (rearm_recurring_slot_for_epoch(slots[i])) {
        recurring_rearmed++;
      } else {
        slots[i] = {};
        recurring_failures++;
      }
    } else {
      slots[i] = {};
      one_shot_cancelled++;
    }
  }

  asap_active = deferred_occupied_count(asap_slots, MAX_ASAP_SLOTS);
  alap_active = deferred_occupied_count(alap_slots, MAX_ALAP_SLOTS);

  // Timed expirations from the old epoch are invalid.  Deferred ASAP/ALAP
  // callbacks are not VCLOCK-deadline facts, so leave them in place.
  timepop_pending =
      deferred_any_pending(asap_slots, MAX_ASAP_SLOTS) ||
      deferred_any_pending(alap_slots, MAX_ALAP_SLOTS);

  diag_epoch_change_count++;
  diag_epoch_last_sequence = epoch_sequence;
  diag_epoch_timed_slots_seen += timed_seen;
  diag_epoch_recurring_rearmed += recurring_rearmed;
  diag_epoch_recurring_rearm_failures += recurring_failures;
  diag_epoch_one_shot_cancelled += one_shot_cancelled;
  diag_epoch_expired_cleared += expired_cleared;
  diag_epoch_asap_left_active += asap_active;
  diag_epoch_alap_left_active += alap_active;

  diag_schedule_next_calls_from_other++;
  schedule_next();
  diag_epoch_last_schedule_next_calls_after = diag_schedule_next_calls_total;
  update_slot_high_water();

  critical_exit(saved);
}

// ============================================================================
// Introspection
// ============================================================================

timepop_handle_custody_t timepop_handle_custody(timepop_handle_t handle) {
  if (handle == TIMEPOP_INVALID_HANDLE) {
    return timepop_handle_custody_t::NONE;
  }

  // TimePop scheduler state has one foreground owner.  This is deliberately a
  // read-only scan rather than an interrupt-masked ownership substitute.
  for (uint32_t i = 0U; i < MAX_SLOTS; ++i) {
    if (slots[i].active && slots[i].handle == handle) {
      return timepop_handle_custody_t::TIMED_SLOT;
    }
  }

  for (uint32_t i = 0U; i < MAX_ASAP_SLOTS; ++i) {
    if (asap_slots[i].pending && asap_slots[i].handle == handle) {
      return timepop_handle_custody_t::DEFERRED_PENDING;
    }
    if (asap_slots[i].dispatching &&
        asap_slots[i].dispatch_handle == handle) {
      return timepop_handle_custody_t::DEFERRED_DISPATCHING;
    }
  }

  for (uint32_t i = 0U; i < MAX_ALAP_SLOTS; ++i) {
    if (alap_slots[i].pending && alap_slots[i].handle == handle) {
      return timepop_handle_custody_t::DEFERRED_PENDING;
    }
    if (alap_slots[i].dispatching &&
        alap_slots[i].dispatch_handle == handle) {
      return timepop_handle_custody_t::DEFERRED_DISPATCHING;
    }
  }

  // Arms requested from inside a dispatch callback reserve their public handle
  // before the mutation barrier installs the corresponding timed slot.  Treat
  // that queued arm as real custody so a caller cannot falsely conclude that a
  // just-returned handle has already been orphaned.
  for (uint32_t i = 0U; i < dispatch_mutation_count; ++i) {
    if (dispatch_mutation_is_arm(dispatch_mutations[i].kind) &&
        dispatch_mutations[i].reserved_handle == handle) {
      return timepop_handle_custody_t::DISPATCH_MUTATION_ARM;
    }
  }

  return timepop_handle_custody_t::NONE;
}

uint32_t timepop_active_count(void) {
  uint32_t n = 0;
  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].active) n++;
  }
  n += deferred_occupied_count(asap_slots, MAX_ASAP_SLOTS);
  n += deferred_occupied_count(alap_slots, MAX_ALAP_SLOTS);
  return n;
}

FLASHMEM void timepop_health_snapshot(timepop_health_snapshot_t* out) {
  if (!out) return;

  out->active_count = timepop_active_count();
  out->pending = timepop_pending;
  out->dispatch_depth = dispatch_depth;
  out->dispatch_phase = (uint32_t)dispatch_phase;

  out->isr_count = diag_isr_count;
  out->isr_callbacks = diag_isr_callbacks;
  out->expired_count = expired_count;
  out->dispatch_calls = diag_dispatch_calls;
  out->dispatch_callbacks = diag_dispatch_callbacks;

  out->arm_failures = diag_arm_failures;
  out->schedule_next_calls_total = diag_schedule_next_calls_total;
  out->schedule_next_too_close_count = diag_schedule_next_too_close_count;
  out->schedule_next_passed_count = diag_schedule_next_passed_count;
  out->missed_deadline_slots = diag_missed_deadline_slots;

  out->dispatch_mutation_count = dispatch_mutation_count;
  out->dispatch_mutation_overflow = diag_dispatch_mutation_overflow;

  out->idle_witness_running = g_timepop_idle_witness_running;
  out->idle_witness_shadow_dwt = g_timepop_idle_witness_shadow_dwt;
  out->idle_witness_enter_count = diag_idle_witness_enter_count;
  out->idle_witness_exit_count = diag_idle_witness_exit_count;
  out->idle_witness_pending_exit_count = diag_idle_witness_pending_exit_count;
  out->idle_witness_yield_count = diag_idle_witness_yield_count;
  out->idle_witness_last_residency_cycles = diag_idle_witness_last_residency_cycles;
}

bool timepop_idle_witness_snapshot(timepop_idle_witness_snapshot_t* out) {
  if (!out) return false;

  out->supported = true;
  out->enabled = TIMEPOP_IDLE_DWT_WITNESS_ENABLED;
  out->running = g_timepop_idle_witness_running;
  out->shadow_dwt = g_timepop_idle_witness_shadow_dwt;
  out->enter_count = diag_idle_witness_enter_count;
  out->exit_count = diag_idle_witness_exit_count;
  out->pending_exit_count = diag_idle_witness_pending_exit_count;
  out->last_enter_dwt = diag_idle_witness_last_enter_dwt;
  out->last_exit_dwt = diag_idle_witness_last_exit_dwt;
  out->total_cycles = diag_idle_witness_total_cycles;
  out->last_residency_cycles = diag_idle_witness_last_residency_cycles;
  out->snapshot_dwt = ARM_DWT_CYCCNT;
  timepop_idle_witness_note_wall_cycles(out->snapshot_dwt);
  out->snapshot_total_cycles = out->total_cycles;
  if (out->running) {
    out->snapshot_total_cycles +=
        (uint64_t)(uint32_t)(out->snapshot_dwt - out->last_enter_dwt);
  }
  out->snapshot_wall_cycles = diag_idle_witness_wall_cycles;
  return true;
}

// ============================================================================
// Short-deadline action API and diagnostics
// ============================================================================

// BEGIN CH1 GNSS
// Separate losses before hardware programming from the backend's counters.
static uint32_t action_pair_misses, action_anchor_misses, action_lead_misses;

// The same epoch as ordinary TimePop, but no CH2 slots or foreground dispatch.
// Anchor writers and callers are serialized in foreground. Never truncate a
// far-away GNSS deadline into a plausible 16-bit match or a DWT revolution.
static bool action_anchor_fresh(const time_anchor_snapshot_t& a, uint32_t now) {
  return a.ok && a.valid && a.pps_count &&
      a.dwt_cycles_per_s >= DWT_INTERVAL_MIN_CYCLES &&
      a.dwt_cycles_per_s <= DWT_INTERVAL_MAX_CYCLES &&
      now - a.qtimer_at_pps <= PREDICT_MAX_QTIMER_ELAPSED;
}

int64_t timepop_action_gnss_at_dwt(uint32_t recent_dwt) {
  const auto a = time_anchor_snapshot();
  uint32_t now, dwt;
  if (!interrupt_timepop_action_sample(now, dwt)) {
    ++action_pair_misses;
    return -1;
  }
  if (!action_anchor_fresh(a, now)) {
    ++action_anchor_misses;
    return -1;
  }
  // Estimate the phase inside the observed 100 ns cell by its centre. Project
  // back only the short interval to the actual MOD write, not ~1 s of DWT
  // oscillator error since the last anchor. Never wait for a VCLOCK edge.
  const uint32_t elapsed = dwt - recent_dwt;
  if (elapsed > a.dwt_cycles_per_s / 1000U) return -1;
  const uint32_t back_ns = (uint32_t)(
      ((uint64_t)elapsed * NS_PER_SECOND + a.dwt_cycles_per_s / 2U) /
      a.dwt_cycles_per_s);
  const int64_t stamp = time_anchor_latest_pps_gnss_ns(a) +
      (int64_t)(now - a.qtimer_at_pps) * 100 + 50 - back_ns;
  return stamp < 0 ? -1 : stamp;
}

static bool action_deadline(const time_anchor_snapshot_t& a, int64_t target,
                            uint32_t& offset_ns) {
  const uint32_t now = interrupt_qtimer1_counter32_now();
  if (target < 0 || !action_anchor_fresh(a, now)) return false;
  const int64_t offset = target - time_anchor_latest_pps_gnss_ns(a);
  const int64_t lead = offset - (int64_t)(now - a.qtimer_at_pps) * 100;
  if (lead < 2000 || lead > 1000000) {
    ++action_lead_misses;
    return false;
  }
  offset_ns = (uint32_t)offset;
  return true;
}

bool timepop_action_arm_at(int64_t target_gnss_ns, uint32_t max_lateness_ns,
                           timepop_action_callback_t callback, void* user_data) {
  const auto a = time_anchor_snapshot();
  uint32_t offset;
  if (!callback || max_lateness_ns > 1000U ||
      !action_deadline(a, target_gnss_ns, offset)) return false;
  // Preserve sub-tick callback deadlines on the anchored DWT projection.
  const uint32_t cycles = (uint32_t)(
      ((uint64_t)offset * a.dwt_cycles_per_s + NS_PER_SECOND - 1) / NS_PER_SECOND);
  const uint32_t tolerance = (uint32_t)(
      (uint64_t)max_lateness_ns * a.dwt_cycles_per_s / NS_PER_SECOND);
  return interrupt_timepop_action_arm_dwt(a.dwt_at_pps + cycles, tolerance,
                                         callback, user_data, target_gnss_ns);
}

bool timepop_action_arm_write_at(int64_t target_gnss_ns,
                                 volatile uint32_t& destination, uint32_t value) {
  const auto a = time_anchor_snapshot();
  uint32_t offset;
  if (!action_deadline(a, target_gnss_ns, offset)) return false;
  const uint32_t ticks = (offset + 99U) / 100U;
  return interrupt_timepop_action_arm_write(a.qtimer_at_pps + ticks,
      target_gnss_ns, ticks * 100U - offset, destination, value);
}
// END CH1 GNSS

bool timepop_action_cancel(void) {
  return interrupt_timepop_action_cancel();
}

bool timepop_action_take(timepop_action_result_t* out) {
  return interrupt_timepop_action_take(out);
}

void timepop_action_snapshot(timepop_action_snapshot_t* out) {
  interrupt_timepop_action_snapshot(out);
}

static const char* timepop_action_outcome_name(timepop_action_outcome_t outcome) {
  switch (outcome) {
    case timepop_action_outcome_t::NONE: return "NONE";
    case timepop_action_outcome_t::DISPATCHED: return "DISPATCHED";
    case timepop_action_outcome_t::MISSED: return "MISSED";
    case timepop_action_outcome_t::CANCELLED: return "CANCELLED";
    case timepop_action_outcome_t::WRITTEN: return "WRITTEN";
    case timepop_action_outcome_t::DMA_STALLED: return "DMA_STALLED";
  }
  __builtin_trap();
}

static FLASHMEM void timepop_action_add_result(
    Payload& out, const timepop_action_result_t& result) {
  out.add("outcome", timepop_action_outcome_name(result.outcome));
  out.add("target_gnss_ns", result.context.target_gnss_ns);
  if (result.context.write) {
    out.add("compare_counter32", result.context.compare_counter32);
    out.add("rounding_ns", result.context.rounding_ns);
    out.add("observed_dwt", result.finished_dwt);
    return;
  }
  out.add("target_dwt", result.context.target_dwt);
  out.add("latest_dwt", result.context.latest_dwt);
  out.add("isr_entry_dwt", result.context.isr_entry_dwt);
  out.add("dispatch_dwt", result.context.dispatch_dwt);
  out.add("finished_dwt", result.finished_dwt);
  if (result.outcome == timepop_action_outcome_t::DISPATCHED) {
    out.add("dispatch_lateness_cycles",
            result.context.dispatch_dwt - result.context.target_dwt);
    out.add("callback_wall_cycles",
            result.finished_dwt - result.context.dispatch_dwt);
  }
}

static FLASHMEM Payload timepop_action_report(void) {
  timepop_action_snapshot_t s;
  timepop_action_snapshot(&s);
  Payload out;
  out.add("context", "QTIMER1_CH1_GNSS_CALLBACK_OR_DMA");
  out.add("state", s.state == timepop_action_state_t::IDLE ? "IDLE" :
                   s.state == timepop_action_state_t::ARMED ? "ARMED" :
                   s.state == timepop_action_state_t::WRITE_ARMED ? "WRITE_ARMED" : "COMPLETE");
  out.add("write_tick_ns", 100U);
  out.add("min_lead_ns", 2000U);
  out.add("max_lead_ns", 1000000U);
  out.add("pair_read_misses", action_pair_misses);
  out.add("anchor_misses", action_anchor_misses);
  out.add("lead_misses", action_lead_misses);
  out.add("write_arm_count", s.write_arm_count);
  out.add("written_count", s.written_count);
  out.add("write_error_count", s.write_error_count);
  out.add("dwt_cycles_per_second", DWT_EXPECTED_PER_PPS);
  out.add("min_lead_cycles", s.min_lead_cycles);
  out.add("max_lead_cycles", s.max_lead_cycles);
  out.add("wake_advance_cycles", s.wake_advance_cycles);
  out.add("max_spin_cycles", s.max_spin_cycles);
  out.add("max_lateness_cycles", s.max_lateness_cycles);
  out.add("arm_count", s.arm_count);
  out.add("arm_too_late_count", s.arm_too_late_count);
  out.add("dispatched_count", s.dispatched_count);
  out.add("missed_count", s.missed_count);
  out.add("cancelled_count", s.cancelled_count);
  out.add("dispatch_lateness_max_cycles", s.dispatch_lateness_max_cycles);
  out.add("callback_wall_max_cycles", s.callback_wall_max_cycles);
  timepop_action_add_result(out, s.last);
  return out;
}

// Only this private, cache-line-isolated marker can be targeted over RPC.
// This proves CH1 compare -> refill -> link -> write, not the ADC aperture.
struct alignas(32) timepop_write_marker_t { volatile uint32_t word; };
DMAMEM static timepop_write_marker_t g_action_marker;

static FLASHMEM Payload cmd_write_witness(const Payload& args) {
  Payload out;
  uint32_t delay_ns = 20000U;
  if ((args.has("delay_ns") && !args.tryGetUInt("delay_ns", delay_ns)) ||
      delay_ns < 4000U || delay_ns > 500000U) {
    out.add("error", "delay_ns must be 4000..500000");
    return out;
  }
  timepop_action_snapshot_t snapshot;
  timepop_action_snapshot(&snapshot);
  if (snapshot.state != timepop_action_state_t::IDLE ||
      snapshot.last.outcome == timepop_action_outcome_t::DMA_STALLED) {
    out.add("error", "CH1 occupied or DMA stalled");
    return out;
  }
  constexpr uint32_t marker = 0x43483121U;
  g_action_marker.word = 0;
  arm_dcache_flush_delete(&g_action_marker, sizeof(g_action_marker));
  const uint32_t start = ARM_DWT_CYCCNT;
  const int64_t base = timepop_action_gnss_at_dwt(start);
  if (base < 0 || !timepop_action_arm_write_at(base + delay_ns, g_action_marker.word, marker)) {
    out.add("error", "cannot arm CH1; check GNSS anchor and lead");
    return out;
  }
  const uint32_t budget = (uint32_t)(
      (uint64_t)(delay_ns + 20000U) * DWT_EXPECTED_PER_PPS / NS_PER_SECOND);
  // Deliberate foreground probe only. Interrupts remain enabled.
  while (ARM_DWT_CYCCNT - start < budget) __asm__ volatile ("nop");
  timepop_action_result_t result;
  if (!timepop_action_take(&result)) {
    (void)timepop_action_cancel();
    if (!timepop_action_take(&result)) __builtin_trap();
  }
  timepop_action_add_result(out, result);
  out.add("delay_ns", delay_ns);
  if (result.outcome != timepop_action_outcome_t::DMA_STALLED) {
    arm_dcache_delete(&g_action_marker, sizeof(g_action_marker));
    out.add("marker_match", g_action_marker.word == marker);
  }
  return out;
}

static FLASHMEM Payload cmd_action_report(const Payload&) {
  return timepop_action_report();
}

// Explicit hardware witness: no ADC, GPIO, launch, or flight-statistics changes.
// Capture the real callback entry, independently of the scheduler's dispatch
// timestamp. The command holds foreground for the delay + 20 us (<= 1.02 ms),
// with interrupts enabled; it is never invoked automatically by REPORT/boot.
struct timepop_action_witness_t {
  volatile uint32_t entry_dwt = 0;
};

static void timepop_action_witness_callback(const timepop_action_context_t&, void* data) {
  const uint32_t now = ARM_DWT_CYCCNT;
  static_cast<timepop_action_witness_t*>(data)->entry_dwt = now;
}

static FLASHMEM Payload cmd_action_witness(const Payload& args) {
  Payload out;
  uint32_t delay_us = 100U;
  uint32_t max_lateness_ns = 250U;
  if ((args.has("delay_us") && !args.tryGetUInt("delay_us", delay_us)) ||
      (args.has("max_lateness_ns") &&
       !args.tryGetUInt("max_lateness_ns", max_lateness_ns)) ||
      delay_us < 3U || delay_us > 1000U || max_lateness_ns > 1000U) {
    out.add("error", "delay_us must be 3..1000; max_lateness_ns must be 0..1000");
    return out;
  }
  const bool gnss = args.has("delay_ns");
  uint32_t delay_ns = delay_us * 1000U;
  if (gnss && (args.has("delay_us") || !args.tryGetUInt("delay_ns", delay_ns) ||
               delay_ns < 3000U || delay_ns > 1000000U)) {
    out.add("error", "use delay_ns=3000..1000000 without delay_us");
    return out;
  }
  timepop_action_snapshot_t snapshot;
  timepop_action_snapshot(&snapshot);
  if (snapshot.state != timepop_action_state_t::IDLE) {
    out.add("error", "action lane belongs to an outstanding client; consume its result first");
    return out;
  }
  timepop_action_witness_t witness;
  const uint32_t delay_cycles = (uint32_t)(
      (uint64_t)delay_ns * DWT_EXPECTED_PER_PPS / NS_PER_SECOND);
  const uint32_t lateness_cycles =
      (uint32_t)((uint64_t)max_lateness_ns * DWT_NS_DEN / DWT_NS_NUM);
  const uint32_t target = ARM_DWT_CYCCNT + delay_cycles;
  // Legacy delay_us remains a local unanchored diagnostic.
  const int64_t base = gnss ? time_gnss_ns_now() : -1;
  const bool armed = gnss
      ? base >= 0 && timepop_action_arm_at(base + delay_ns, max_lateness_ns,
                                           timepop_action_witness_callback, &witness)
      : interrupt_timepop_action_arm_dwt(target, lateness_cycles,
                                         timepop_action_witness_callback, &witness, -1);
  if (!armed) {
    out.add("status", gnss ? "GNSS_ARM_REJECTED" : "TOO_LATE_TO_ARM");
  } else {
    const uint32_t finish = target + 20U * (DWT_EXPECTED_PER_PPS / 1000000U);
    // No repeated take()/snapshot() masks while measuring the action path.
    while ((int32_t)(ARM_DWT_CYCCNT - finish) < 0) __asm__ volatile ("nop");
    timepop_action_result_t result;
    if (!timepop_action_take(&result)) {
      // A stopped external clock must not retain a pointer to this stack.
      (void)timepop_action_cancel();
      if (!timepop_action_take(&result)) __builtin_trap();
    }
    timepop_action_add_result(out, result);
    if (result.outcome == timepop_action_outcome_t::DISPATCHED) {
      out.add("callback_entry_dwt", (uint32_t)witness.entry_dwt);
      out.add("callback_entry_lateness_cycles", (uint32_t)witness.entry_dwt - result.context.target_dwt);
    }
  }
  if (gnss) out.add("delay_ns", delay_ns);
  else out.add("delay_us", delay_us);
  out.add("max_lateness_ns", max_lateness_ns);
  out.add("dwt_cycles_per_second", DWT_EXPECTED_PER_PPS);
  return out;
}

// ============================================================================
// REPORT
// ============================================================================

static FLASHMEM Payload cmd_report(const Payload&) {
  Payload out;
  out.add_object("action", timepop_action_report());
  out.add("transport_future_captured", g_transport_future.captured);
  out.add("transport_future_rx_checks", g_transport_future.checks[0]);
  out.add("transport_future_tx_checks", g_transport_future.checks[1]);

  out.add("isr_fires",         isr_fire_count);
  out.add("isr_count",         diag_isr_count);
  out.add("isr_callbacks",     diag_isr_callbacks);
  out.add("isr_recurring_rearmed", diag_isr_recurring_rearmed);
  out.add("isr_recurring_rearm_failures", diag_isr_recurring_rearm_failures);
  out.add("phantom_count",     phantom_count);
  out.add("expired",           expired_count);
  out.add("rearm_count",       diag_rearm_count);
  out.add("heartbeat_rearms",  diag_heartbeat_rearms);
  out.add("race_recoveries",   diag_race_recoveries);
  out.add("vclock_raw_now",    vclock_count());
  out.add("time_valid",        time_valid());
  timepop_idle_witness_snapshot_t idle_witness{};
  timepop_idle_witness_snapshot(&idle_witness);
  out.add("idle_dwt_witness_supported", idle_witness.supported);
  out.add("idle_dwt_witness_enabled", idle_witness.enabled);
  out.add("idle_dwt_witness_running", idle_witness.running);
  out.add("idle_dwt_shadow_dwt", idle_witness.shadow_dwt);
  out.add("idle_dwt_witness_enter_count", idle_witness.enter_count);
  out.add("idle_dwt_witness_exit_count", idle_witness.exit_count);
  out.add("idle_dwt_witness_pending_exit_count", idle_witness.pending_exit_count);
  out.add("idle_dwt_witness_yield_count", diag_idle_witness_yield_count);
  out.add("idle_dwt_witness_last_enter_dwt", idle_witness.last_enter_dwt);
  out.add("idle_dwt_witness_last_exit_dwt", idle_witness.last_exit_dwt);
  out.add("idle_dwt_witness_total_cycles", idle_witness.snapshot_total_cycles);
  out.add("idle_dwt_witness_completed_cycles", idle_witness.total_cycles);
  out.add("idle_dwt_witness_last_residency_cycles", idle_witness.last_residency_cycles);
  out.add("idle_dwt_witness_snapshot_dwt", idle_witness.snapshot_dwt);
  out.add("idle_dwt_witness_wall_cycles", idle_witness.snapshot_wall_cycles);
  out.add("time_pps_count",    time_pps_count());

  out.add("slot_priority_supported", true);
  out.add("slot_priority_ordering_enabled", TIMEPOP_SLOT_PRIORITY_ORDERING_ENABLED);
  out.add("slot_priority_first", (uint32_t)TIMEPOP_PRIORITY_FIRST);
  out.add("slot_priority_default", (uint32_t)TIMEPOP_PRIORITY_DEFAULT);
  out.add("slot_priority_last", (uint32_t)TIMEPOP_PRIORITY_LAST);

  out.add("anchor_snapshot_count", diag_anchor_snapshot_count);
  out.add("anchor_snapshot_ok_count", diag_anchor_snapshot_ok_count);
  out.add("anchor_snapshot_not_ok_count", diag_anchor_snapshot_not_ok_count);
  out.add("anchor_snapshot_invalid_count", diag_anchor_snapshot_invalid_count);
  out.add("anchor_snapshot_zero_pps_count", diag_anchor_snapshot_zero_pps_count);
  out.add("anchor_snapshot_zero_cps_count", diag_anchor_snapshot_zero_cps_count);
  out.add("anchor_snapshot_last_context",
          (const char*)(diag_anchor_snapshot_last_context
                            ? diag_anchor_snapshot_last_context
                            : ""));
  out.add("anchor_snapshot_last_bad_context",
          (const char*)(diag_anchor_snapshot_last_bad_context
                            ? diag_anchor_snapshot_last_bad_context
                            : ""));
  out.add("anchor_snapshot_last_ok", diag_anchor_snapshot_last_ok);
  out.add("anchor_snapshot_last_valid", diag_anchor_snapshot_last_valid);
  out.add("anchor_snapshot_last_pps_count", diag_anchor_snapshot_last_pps_count);
  out.add("anchor_snapshot_last_dwt_at_pps", diag_anchor_snapshot_last_dwt_at_pps);
  out.add("anchor_snapshot_last_cycles_per_s", diag_anchor_snapshot_last_cycles_per_s);
  out.add("anchor_snapshot_last_qtimer_at_pps", diag_anchor_snapshot_last_qtimer_at_pps);
  out.add("anchor_snapshot_last_counter32_at_pps_vclock",
          diag_anchor_snapshot_last_counter32_at_pps_vclock);

  out.add("slots_active_now",       timepop_active_count());
  out.add("slots_high_water",       diag_slots_high_water);
  out.add("slots_max",              (uint32_t)MAX_SLOTS);
  out.add("arm_failures",           diag_arm_failures);
  out.add("named_replacements",     diag_named_replacements);
  out.add("name_storage_owned",       true);
  out.add("name_max_length",         (uint32_t)MAX_TIMEPOP_NAME);
  out.add("name_too_long",           diag_name_too_long);
  out.add("epoch_change_count",     diag_epoch_change_count);
  out.add("epoch_last_sequence",    diag_epoch_last_sequence);
  out.add("epoch_timed_slots_seen", diag_epoch_timed_slots_seen);
  out.add("epoch_recurring_rearmed", diag_epoch_recurring_rearmed);
  out.add("epoch_recurring_rearm_failures", diag_epoch_recurring_rearm_failures);
  out.add("epoch_one_shot_cancelled", diag_epoch_one_shot_cancelled);
  out.add("epoch_expired_cleared",  diag_epoch_expired_cleared);
  out.add("epoch_asap_left_active", diag_epoch_asap_left_active);
  out.add("epoch_alap_left_active", diag_epoch_alap_left_active);
  out.add("epoch_last_anchor_ok", diag_epoch_last_anchor_ok);
  out.add("epoch_last_anchor_valid", diag_epoch_last_anchor_valid);
  out.add("epoch_last_anchor_pps_count", diag_epoch_last_anchor_pps_count);
  out.add("epoch_last_anchor_dwt_at_pps", diag_epoch_last_anchor_dwt_at_pps);
  out.add("epoch_last_anchor_cycles_per_s", diag_epoch_last_anchor_cycles_per_s);
  out.add("epoch_last_anchor_qtimer_at_pps", diag_epoch_last_anchor_qtimer_at_pps);
  out.add("epoch_last_anchor_counter32_at_pps_vclock",
          diag_epoch_last_anchor_counter32_at_pps_vclock);
  out.add("epoch_last_schedule_next_calls_before",
          diag_epoch_last_schedule_next_calls_before);
  out.add("epoch_last_schedule_next_calls_after",
          diag_epoch_last_schedule_next_calls_after);

  out.add("asap_armed",             diag_asap_armed);
  out.add("asap_dispatched",        diag_asap_dispatched);
  out.add("asap_arm_failures",      diag_asap_arm_failures);
  out.add("asap_slots_high_water",  diag_asap_slots_high_water);
  out.add("asap_slots_max",         (uint32_t)MAX_ASAP_SLOTS);
  out.add("asap_pending_now",       deferred_pending_count(asap_slots, MAX_ASAP_SLOTS));
  out.add("asap_dispatching_now",   deferred_dispatching_count(asap_slots, MAX_ASAP_SLOTS));
  out.add("asap_replacements",      diag_asap_replacements);
  out.add("asap_cancelled",         diag_asap_cancelled);
  out.add("asap_arm_while_dispatching", diag_asap_arm_while_dispatching);
  out.add("asap_non_slot_deferred", true);
  out.add("asap_last_armed_dwt",    diag_asap_last_armed_dwt);
  out.add("asap_last_dispatch_dwt", diag_asap_last_dispatch_dwt);
  out.add("asap_last_armed_name",
          diag_asap_last_armed_name);

  out.add("alap_armed",             diag_alap_armed);
  out.add("alap_dispatched",        diag_alap_dispatched);
  out.add("alap_arm_failures",      diag_alap_arm_failures);
  out.add("alap_slots_high_water",  diag_alap_slots_high_water);
  out.add("alap_slots_max",         (uint32_t)MAX_ALAP_SLOTS);
  out.add("alap_pending_now",       deferred_pending_count(alap_slots, MAX_ALAP_SLOTS));
  out.add("alap_dispatching_now",   deferred_dispatching_count(alap_slots, MAX_ALAP_SLOTS));
  out.add("alap_replacements",      diag_alap_replacements);
  out.add("alap_cancelled",         diag_alap_cancelled);
  out.add("alap_arm_while_dispatching", diag_alap_arm_while_dispatching);
  out.add("alap_non_slot_deferred", true);
  out.add("alap_last_armed_dwt",    diag_alap_last_armed_dwt);
  out.add("alap_last_dispatch_dwt", diag_alap_last_dispatch_dwt);
  out.add("alap_last_armed_name",
          diag_alap_last_armed_name);

  out.add("dispatch_calls",         diag_dispatch_calls);
  out.add("dispatch_callbacks",     diag_dispatch_callbacks);
  out.add("dispatch_depth_now",     dispatch_depth);
  out.add("dispatch_depth_max",     diag_dispatch_depth_max);
  out.add("dispatch_phase",
          (const char*)dispatch_phase_str(dispatch_phase));
  out.add("dispatch_mutation_supported", true);
  out.add("dispatch_mutation_queue_depth", dispatch_mutation_count);
  out.add("dispatch_mutation_queue_max", (uint32_t)MAX_DISPATCH_MUTATIONS);
  out.add("dispatch_mutation_high_water", diag_dispatch_mutation_high_water);
  out.add("dispatch_mutation_queued", diag_dispatch_mutation_queued);
  out.add("dispatch_mutation_applied", diag_dispatch_mutation_applied);
  out.add("dispatch_mutation_apply_failures", diag_dispatch_mutation_apply_failures);
  out.add("dispatch_mutation_overflow", diag_dispatch_mutation_overflow);
  out.add("dispatch_mutation_apply_passes", diag_dispatch_mutation_apply_passes);
  out.add("dispatch_mutation_schedule_next_calls",
          diag_dispatch_mutation_schedule_next_calls);
  out.add("dispatch_timed_arm_queued", diag_dispatch_timed_arm_queued);
  out.add("dispatch_cancel_queued", diag_dispatch_cancel_queued);
  out.add("dispatch_mutation_coalesced", diag_dispatch_mutation_coalesced);
  out.add("dispatch_mutation_cancel_applied", diag_dispatch_mutation_cancel_applied);
  out.add("dispatch_mutation_cancel_noop", diag_dispatch_mutation_cancel_noop);
  out.add("dispatch_mutation_cancel_failures", diag_dispatch_mutation_cancel_failures);
  out.add("dispatch_mutation_arm_failures", diag_dispatch_mutation_arm_failures);
  out.add("dispatch_mutation_name_copies", diag_dispatch_mutation_name_copies);
  out.add("dispatch_mutation_name_too_long", diag_dispatch_mutation_name_too_long);
  out.add("dispatch_mutation_last_kind",
          (const char*)(diag_dispatch_mutation_last_kind
                            ? diag_dispatch_mutation_last_kind
                            : ""));
  out.add("dispatch_mutation_last_context",
          (const char*)(diag_dispatch_mutation_last_context
                            ? diag_dispatch_mutation_last_context
                            : ""));
  out.add("dispatch_mutation_last_phase",
          (const char*)(diag_dispatch_mutation_last_phase
                            ? diag_dispatch_mutation_last_phase
                            : ""));
  out.add("dispatch_mutation_last_handle", diag_dispatch_mutation_last_handle);
  out.add("dispatch_mutation_last_queue_depth",
          diag_dispatch_mutation_last_queue_depth);
  out.add("schedule_next_calls_total",         diag_schedule_next_calls_total);
  out.add("schedule_next_calls_from_dispatch", diag_schedule_next_calls_from_dispatch);
  out.add("schedule_next_calls_from_other",    diag_schedule_next_calls_from_other);
  out.add("schedule_pressure_supported", diag_schedule_pressure_supported);
  out.add("schedule_next_body_cycles_last", diag_schedule_next_body_cycles_last);
  out.add("schedule_next_body_cycles_max", diag_schedule_next_body_cycles_max);
  out.add("schedule_next_arm_margin_ticks_last",
          diag_schedule_next_arm_margin_ticks_last);
  out.add("schedule_next_arm_margin_ticks_min",
          diag_schedule_next_arm_margin_ticks_min == UINT32_MAX
              ? 0U
              : diag_schedule_next_arm_margin_ticks_min);
  out.add("schedule_next_arm_margin_ticks_max",
          diag_schedule_next_arm_margin_ticks_max);
  out.add("schedule_next_final_safety_count",
          diag_schedule_next_final_safety_count);
  out.add("schedule_next_too_close_count", diag_schedule_next_too_close_count);
  out.add("schedule_next_exact_no_irq_count",
          diag_schedule_next_exact_no_irq_count);
  out.add("schedule_next_passed_count", diag_schedule_next_passed_count);
  out.add("schedule_next_invalid_time_count",
          diag_schedule_next_invalid_time_count);
  out.add("schedule_next_too_close_max_ticks",
          diag_schedule_next_too_close_max_ticks);
  out.add("schedule_next_passed_late_max_ticks",
          diag_schedule_next_passed_late_max_ticks);
  out.add("schedule_next_last_pressure_source",
          (const char*)(diag_schedule_next_last_pressure_source
                            ? diag_schedule_next_last_pressure_source
                            : ""));
  out.add("schedule_next_last_pressure_name",
          diag_schedule_next_last_pressure_name);
  out.add("schedule_next_last_pressure_deadline",
          diag_schedule_next_last_pressure_deadline);
  out.add("schedule_next_last_pressure_now",
          diag_schedule_next_last_pressure_now);
  out.add("schedule_next_last_pressure_distance_ticks",
          diag_schedule_next_last_pressure_distance_ticks);
  out.add("schedule_next_last_pressure_late_ticks",
          diag_schedule_next_last_pressure_late_ticks);

  out.add("timed_dispatch_latency_count", diag_timed_dispatch_latency_count);
  out.add("timed_dispatch_latency_last_cycles",
          diag_timed_dispatch_latency_last_cycles);
  out.add("timed_dispatch_latency_max_cycles",
          diag_timed_dispatch_latency_max_cycles);
  out.add("timed_dispatch_latency_mean_cycles",
          diag_timed_dispatch_latency_count
              ? (uint32_t)(diag_timed_dispatch_latency_cycles_sum /
                           (uint64_t)diag_timed_dispatch_latency_count)
              : 0U);
  out.add("timed_dispatch_callback_body_last_cycles",
          diag_timed_dispatch_callback_body_last_cycles);
  out.add("timed_dispatch_callback_body_max_cycles",
          diag_timed_dispatch_callback_body_max_cycles);
  out.add("timed_dispatch_last_name",
          diag_timed_dispatch_last_name);
  out.add("ch2_service_context", TIMEPOP_CH2_SERVICE_CONTEXT);
  out.add("ch2_direct_call_count", diag_ch2_direct_call_count);
  out.add("ch2_direct_body_cycles_last", diag_ch2_direct_body_cycles_last);
  out.add("ch2_direct_body_cycles_max", diag_ch2_direct_body_cycles_max);
  out.add("ch2_direct_last_event_counter32", diag_ch2_direct_last_event_counter32);
  out.add("ch2_direct_last_event_dwt", diag_ch2_direct_last_event_dwt);
  out.add("ch2_foreground_call_count", diag_ch2_direct_call_count);
  out.add("ch2_foreground_body_cycles_last",
          diag_ch2_direct_body_cycles_last);
  out.add("ch2_foreground_body_cycles_max",
          diag_ch2_direct_body_cycles_max);
  out.add("ch2_foreground_last_event_counter32",
          diag_ch2_direct_last_event_counter32);
  out.add("ch2_foreground_last_event_dwt",
          diag_ch2_direct_last_event_dwt);
  out.add("ch2_handler_reject_count", diag_ch2_handler_reject_count);
  out.add("ch2_handler_last_ipsr", diag_ch2_handler_last_ipsr);
  out.add("ch2_reentry_reject_count", diag_ch2_reentry_reject_count);
  out.add("ch2_capture_loss_recover_count",
          diag_ch2_capture_loss_recover_count);

  out.add("schedule_next_expired_passes",      diag_schedule_next_expired_passes);
  out.add("schedule_next_expired_slots",       diag_schedule_next_expired_slots);
  out.add("schedule_next_late_max_ticks",      diag_schedule_next_late_max_ticks);
  out.add("schedule_next_last_expired_slot",   diag_schedule_next_last_expired_slot);
  out.add("schedule_next_last_expired_handle", diag_schedule_next_last_expired_handle);
  out.add("schedule_next_last_expired_name",
          diag_schedule_next_last_expired_name);
  out.add("schedule_next_last_expired_deadline",
          diag_schedule_next_last_expired_deadline);
  out.add("schedule_next_last_expired_now",
          diag_schedule_next_last_expired_now);
  out.add("schedule_next_last_expired_late_ticks",
          diag_schedule_next_last_expired_late_ticks);
  out.add("schedule_next_last_expired_dwt",
          diag_schedule_next_last_expired_dwt);

  out.add("missed_deadline_slots", diag_missed_deadline_slots);
  out.add("missed_deadline_one_shot_cancelled", diag_missed_deadline_one_shot_cancelled);
  out.add("missed_deadline_recurring_rearmed", diag_missed_deadline_recurring_rearmed);
  out.add("missed_deadline_recurring_rearm_failures", diag_missed_deadline_recurring_rearm_failures);
  out.add("missed_deadline_too_close_count", diag_missed_deadline_too_close_count);
  out.add("missed_deadline_late_max_ticks", diag_missed_deadline_late_max_ticks);
  out.add("missed_deadline_last_slot", diag_missed_deadline_last_slot);
  out.add("missed_deadline_last_handle", diag_missed_deadline_last_handle);
  out.add("missed_deadline_last_name",
          diag_missed_deadline_last_name);
  out.add("missed_deadline_last_source",
          (const char*)(diag_missed_deadline_last_source
                            ? diag_missed_deadline_last_source
                            : ""));
  out.add("missed_deadline_last_deadline", diag_missed_deadline_last_deadline);
  out.add("missed_deadline_last_now", diag_missed_deadline_last_now);
  out.add("missed_deadline_last_late_ticks", diag_missed_deadline_last_late_ticks);
  out.add("missed_deadline_last_dwt", diag_missed_deadline_last_dwt);

  out.add("arm_already_past_count",            diag_arm_already_past_count);
  out.add("arm_last_slot",                     diag_arm_last_slot);
  out.add("arm_last_handle",                   diag_arm_last_handle);
  out.add("arm_last_name",
          diag_arm_last_name);
  out.add("arm_last_source",
          (const char*)(diag_arm_last_source ? diag_arm_last_source : ""));
  out.add("arm_last_now",                      diag_arm_last_now);
  out.add("arm_last_deadline",                 diag_arm_last_deadline);
  out.add("arm_last_delta_ticks",              diag_arm_last_delta_ticks);
  out.add("arm_last_target_gnss_ns",           diag_arm_last_target_gnss_ns);
  out.add("arm_last_dwt",                      diag_arm_last_dwt);
  out.add("arm_last_already_past",             diag_arm_last_already_past);
  out.add("arm_last_had_now",                  diag_arm_last_had_now);

  out.add("irq_grid_audit_count",              diag_irq_grid_audit_count);
  out.add("irq_grid_last_now",                 diag_irq_grid_last_now);
  out.add("irq_grid_last_dwt",                 diag_irq_grid_last_dwt);
  out.add("irq_grid_onehz_due_count",          diag_irq_grid_onehz_due_count);
  out.add("irq_grid_onehz_expired_count",      diag_irq_grid_onehz_expired_count);
  out.add("irq_grid_witness_slot",             diag_irq_grid_witness_slot);
  out.add("irq_grid_witness_handle",           diag_irq_grid_witness_handle);
  out.add("irq_grid_witness_seen",             diag_irq_grid_witness_seen);
  out.add("irq_grid_witness_active",           diag_irq_grid_witness_active);
  out.add("irq_grid_witness_expired_before",   diag_irq_grid_witness_expired_before);
  out.add("irq_grid_witness_reached_before",   diag_irq_grid_witness_reached_before);
  out.add("irq_grid_witness_passed_before",    diag_irq_grid_witness_passed_before);
  out.add("irq_grid_witness_expired_by_irq",   diag_irq_grid_witness_expired_by_irq);
  out.add("irq_grid_witness_deadline",         diag_irq_grid_witness_deadline);
  out.add("irq_grid_witness_distance_ticks",   diag_irq_grid_witness_distance_ticks);
  out.add("irq_grid_witness_late_ticks",       diag_irq_grid_witness_late_ticks);
  out.add("irq_grid_witness_missed_count",     diag_irq_grid_witness_missed_count);
  out.add("irq_grid_witness_not_active_count", diag_irq_grid_witness_not_active_count);
  out.add("irq_grid_witness_already_expired_count",
          diag_irq_grid_witness_already_expired_count);

  out.add("irq_expired_slots",                 diag_irq_expired_slots);
  out.add("irq_exact_deadline_slots",          diag_irq_exact_deadline_slots);
  out.add("irq_late_deadline_slots",           diag_irq_late_deadline_slots);
  out.add("irq_late_max_ticks",                diag_irq_late_max_ticks);
  out.add("irq_event_gnss_mismatch_count",     diag_irq_event_gnss_mismatch_count);
  out.add("irq_event_gnss_last_delta_ns",      diag_irq_event_gnss_last_delta_ns);

  out.add("deadline_convert_count",            diag_deadline_convert_count);
  out.add("deadline_convert_success_count",    diag_deadline_convert_success_count);
  out.add("deadline_fail_no_anchor",           diag_deadline_fail_no_anchor);
  out.add("deadline_fail_invalid_anchor",      diag_deadline_fail_invalid_anchor);
  out.add("deadline_fail_zero_pps_count",      diag_deadline_fail_zero_pps_count);
  out.add("deadline_negative_offset",          diag_deadline_negative_offset);
  out.add("deadline_fail_range",               diag_deadline_fail_range);
  out.add("deadline_last_target_gnss_ns",      diag_deadline_last_target_gnss_ns);
  out.add("deadline_last_anchor_pps_gnss_ns",  diag_deadline_last_anchor_pps_gnss_ns);
  out.add("deadline_last_ns_from_anchor",      diag_deadline_last_ns_from_anchor);
  out.add("deadline_last_deadline",            diag_deadline_last_deadline);
  out.add("deadline_last_failure",
          (const char*)(diag_deadline_last_failure
                            ? diag_deadline_last_failure
                            : ""));
  out.add("deadline_last_anchor_ok",           diag_deadline_last_anchor_ok);
  out.add("deadline_last_anchor_valid",        diag_deadline_last_anchor_valid);
  out.add("deadline_last_anchor_pps_count",    diag_deadline_last_anchor_pps_count);
  out.add("deadline_last_anchor_qtimer_at_pps", diag_deadline_last_anchor_qtimer_at_pps);
  out.add("deadline_last_anchor_dwt_at_pps",   diag_deadline_last_anchor_dwt_at_pps);
  out.add("deadline_last_anchor_cycles_per_s", diag_deadline_last_anchor_cycles_per_s);

  out.add("qtmr1_ch2_cntr",   (uint32_t)interrupt_qtimer1_ch2_counter_now());
  out.add("qtmr1_ch2_comp1",  (uint32_t)interrupt_qtimer1_ch2_comp1_now());
  out.add("qtmr1_ch2_csctrl", (uint32_t)interrupt_qtimer1_ch2_csctrl_now());

  // Detailed per-slot diagnostics are intentionally excluded from REPORT.
  // Use TIMEPOP.SLOTS when the full slot table is needed.


  return out;
}

// ============================================================================
// QTimer1 vector ownership moved to process_interrupt
// ============================================================================
//
// process_interrupt owns IRQ_QTIMER1 and dispatches CH2 to TimePop's
// registered handler.  VCLOCK cadence and any other white-glove substrate
// maintenance clients are represented as TimePop slots; critical recurring
// ISR-named slots can callback and rearm inside this CH2 scheduler pass before the next
// compare is selected.


static FLASHMEM void add_timers_array(Payload& out) {
  PayloadArray timers;
  for (uint32_t i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].active) continue;

    Payload entry;

    // Compact operational slot table.
    //
    // Keep this intentionally small: TIMEPOP.REPORT carries the global
    // forensic counters, while TIMEPOP.SLOTS should survive the transport /
    // Payload element ceiling even when the table is crowded.  The fields
    // below identify the slot, its next deadline, its scheduling class, and
    // the only remaining per-slot health signals we need after the witness
    // quarantine bug was found.
    entry.add("slot",      i);
    entry.add("handle",    slots[i].handle);
    entry.add("name",      slots[i].name);
    entry.add("priority",  (uint32_t)slots[i].priority);
    entry.add("deadline_policy", slots[i].service_when_due
        ? "SERVICE_WHEN_DUE" : "EXACT_EVENT");
    entry.add("service_late_count", slots[i].service_late_count);
    entry.add("service_late_max_ticks", slots[i].service_late_max_ticks);
    entry.add("deadline",  slots[i].deadline);
    entry.add("expired",   slots[i].expired);

    entry.add("period_ns", slots[i].period_ns);
    entry.add("ticks",     slots[i].period_ticks);
    entry.add("target_gnss_ns", slots[i].target_gnss_ns);

    entry.add("recurring", slots[i].recurring);
    entry.add("recurring_base_fixed", slots[i].recurring_base_fixed);
    entry.add("recurring_base_counter32_fixed", slots[i].recurring_base_counter32_fixed);
    entry.add("recurring_base_counter32", slots[i].recurring_base_counter32);
    entry.add("recurring_next_index", (uint32_t)(slots[i].recurring_next_index & 0xFFFFFFFFULL));
    entry.add("recurring_base_gnss_ns", slots[i].recurring_base_gnss_ns);
    entry.add("recurring_last_skipped_intervals", slots[i].recurring_last_skipped_intervals);
    entry.add("recurring_total_skipped_intervals", slots[i].recurring_total_skipped_intervals);
    entry.add("is_absolute", slots[i].is_absolute);
    entry.add("isr_cb",    slots[i].isr_callback);
    entry.add("rearm_in_isr", slots[i].rearm_in_isr);

    entry.add("schedule_next_expired_count", slots[i].schedule_next_expired_count);
    entry.add("schedule_next_late_max_ticks", slots[i].schedule_next_late_max_ticks);
    entry.add("irq_expired_by_irq_count", slots[i].irq_expired_by_irq_count);
    entry.add("last_arm_delta_ticks", slots[i].last_arm_delta_ticks);

    timers.add(entry);
  }
  out.add_array("timers", timers);
}

static FLASHMEM Payload cmd_slots(const Payload&) {
  Payload out;
  out.add("slots_active_now", timepop_active_count());
  out.add("dispatch_mutation_queue_depth", dispatch_mutation_count);
  out.add("dispatch_mutation_queued", diag_dispatch_mutation_queued);
  out.add("dispatch_mutation_applied", diag_dispatch_mutation_applied);
  out.add("dispatch_mutation_apply_failures", diag_dispatch_mutation_apply_failures);
  out.add("dispatch_mutation_arm_failures", diag_dispatch_mutation_arm_failures);
  out.add("dispatch_mutation_name_copies", diag_dispatch_mutation_name_copies);
  out.add("dispatch_mutation_name_too_long", diag_dispatch_mutation_name_too_long);
  out.add("name_storage_owned", true);
  out.add("name_max_length", (uint32_t)MAX_TIMEPOP_NAME);
  out.add("name_too_long", diag_name_too_long);
  out.add("dispatch_mutation_cancel_failures", diag_dispatch_mutation_cancel_failures);
  out.add("dispatch_mutation_cancel_noop", diag_dispatch_mutation_cancel_noop);
  out.add("dispatch_mutation_coalesced", diag_dispatch_mutation_coalesced);
  out.add("dispatch_mutation_overflow", diag_dispatch_mutation_overflow);
  out.add("slots_high_water", diag_slots_high_water);
  out.add("slots_max", (uint32_t)MAX_SLOTS);
  out.add("vclock_raw_now", vclock_count());
  out.add("time_valid", time_valid());
  out.add("time_pps_count", time_pps_count());
  out.add("anchor_snapshot_last_ok", diag_anchor_snapshot_last_ok);
  out.add("anchor_snapshot_last_valid", diag_anchor_snapshot_last_valid);
  out.add("anchor_snapshot_last_pps_count", diag_anchor_snapshot_last_pps_count);
  out.add("anchor_snapshot_zero_pps_count", diag_anchor_snapshot_zero_pps_count);
  out.add("deadline_fail_zero_pps_count", diag_deadline_fail_zero_pps_count);
  out.add("deadline_last_failure",
          (const char*)(diag_deadline_last_failure
                            ? diag_deadline_last_failure
                            : ""));
  out.add("epoch_change_count", diag_epoch_change_count);
  out.add("epoch_last_anchor_pps_count", diag_epoch_last_anchor_pps_count);
  out.add("schedule_next_expired_passes", diag_schedule_next_expired_passes);
  out.add("schedule_next_too_close_count", diag_schedule_next_too_close_count);
  out.add("schedule_next_passed_count", diag_schedule_next_passed_count);
  out.add("schedule_next_final_safety_count", diag_schedule_next_final_safety_count);
  out.add("schedule_next_body_cycles_max", diag_schedule_next_body_cycles_max);
  out.add("schedule_next_arm_margin_ticks_min",
          diag_schedule_next_arm_margin_ticks_min == UINT32_MAX
              ? 0U
              : diag_schedule_next_arm_margin_ticks_min);
  out.add("timed_dispatch_latency_max_cycles",
          diag_timed_dispatch_latency_max_cycles);
  out.add("ch2_service_context", TIMEPOP_CH2_SERVICE_CONTEXT);
  out.add("ch2_direct_call_count", diag_ch2_direct_call_count);
  out.add("ch2_direct_body_cycles_max", diag_ch2_direct_body_cycles_max);
  out.add("ch2_foreground_call_count", diag_ch2_direct_call_count);
  out.add("ch2_foreground_body_cycles_max",
          diag_ch2_direct_body_cycles_max);
  out.add("ch2_handler_reject_count", diag_ch2_handler_reject_count);
  out.add("ch2_reentry_reject_count", diag_ch2_reentry_reject_count);
  out.add("ch2_capture_loss_recover_count",
          diag_ch2_capture_loss_recover_count);
  out.add("schedule_next_expired_slots", diag_schedule_next_expired_slots);
  out.add("schedule_next_late_max_ticks", diag_schedule_next_late_max_ticks);
  out.add("missed_deadline_slots", diag_missed_deadline_slots);
  out.add("missed_deadline_recurring_rearmed", diag_missed_deadline_recurring_rearmed);
  out.add("missed_deadline_one_shot_cancelled", diag_missed_deadline_one_shot_cancelled);
  out.add("missed_deadline_last_name",
          diag_missed_deadline_last_name);
  out.add("missed_deadline_last_late_ticks", diag_missed_deadline_last_late_ticks);
  out.add("irq_expired_slots", diag_irq_expired_slots);
  out.add("irq_exact_deadline_slots", diag_irq_exact_deadline_slots);
  out.add("irq_late_deadline_slots", diag_irq_late_deadline_slots);
  out.add("isr_recurring_rearmed", diag_isr_recurring_rearmed);
  out.add("isr_recurring_rearm_failures", diag_isr_recurring_rearm_failures);
  add_timers_array(out);
  return out;
}

// Compact on-demand report: do not add this full record to periodic REPORT or
// SLOTS payloads. Reporting never clears/rearms the latch. The saved slot name
// is owned, so later cancellation/reuse cannot change the first testimony.
static FLASHMEM Payload cmd_rollover(const Payload&) {
  const time_anchor_snapshot_t anchor_now = time_anchor_snapshot();
  const uint32_t vclock_now = vclock_count();
  const uint32_t dwt_now = ARM_DWT_CYCCNT;
  Payload out;
  out.add("schema", "TIMEPOP_TRANSPORT_FUTURE_V1");
  out.add("retention", "FIRST_UNTIL_CPU_RESET");
  out.add("witness_bytes", (uint32_t)sizeof(g_transport_future));
  out.add("period_ticks", TRANSPORT_WITNESS_PERIOD_TICKS);
  out.add("threshold_ticks", TRANSPORT_WITNESS_LEAD_TICKS);
  out.add("captured", g_transport_future.captured);
  out.add("rx_checks", g_transport_future.checks[0]);
  out.add("tx_checks", g_transport_future.checks[1]);
  out.add("rx_max_forward_ticks", g_transport_future.max_forward_ticks[0]);
  out.add("tx_max_forward_ticks", g_transport_future.max_forward_ticks[1]);
  out.add("schedule_calls_now", (uint32_t)diag_schedule_next_calls_total);
  out.add("ch2_foreground_calls_now", (uint32_t)diag_ch2_direct_call_count);
  out.add("epoch_change_count_now", (uint32_t)diag_epoch_change_count);
  out.add("epoch_sequence_now", (uint32_t)diag_epoch_last_sequence);
  out.add("vclock_now", vclock_now);
  out.add("dwt_now", dwt_now);
  out.add("uptime_ms_now", millis());
  out.add("anchor_ok_now", anchor_now.ok);
  out.add("anchor_valid_now", anchor_now.valid);
  out.add("anchor_pps_count_now", anchor_now.pps_count);
  out.add("anchor_vclock_now", anchor_now.qtimer_at_pps);
  out.add("anchor_dwt_now", anchor_now.dwt_at_pps);
  out.add("anchor_cps_now", anchor_now.dwt_cycles_per_s);
  if (!g_transport_future.captured) return out;

  const auto& r = g_transport_future.first;
  const auto& s = r.slot;
  out.add("first_slot", r.slot_index);
  out.add("first_handle", s.handle);
  out.add("first_name", s.name);
  out.add("first_period_ns", s.period_ns);
  out.add("first_period_ticks", s.period_ticks);
  out.add("first_deadline", s.deadline);
  out.add("first_scheduler_now", r.scheduler_now);
  out.add("first_scheduler_dwt", r.scheduler_dwt);
  out.add("first_forward_ticks", r.forward_ticks);
  out.add("first_target_gnss_ns", s.target_gnss_ns);
  out.add("first_is_absolute", s.is_absolute);
  out.add("first_recurrence_mode", (uint32_t)s.recurrence_mode);
  out.add("first_base_fixed", s.recurring_base_fixed);
  out.add("first_base_counter32_fixed", s.recurring_base_counter32_fixed);
  out.add("first_base_counter32", s.recurring_base_counter32);
  out.add("first_next_index", s.recurring_next_index);
  out.add("first_base_gnss_ns", s.recurring_base_gnss_ns);
  out.add("first_last_arm_source", arm_source_str(s.last_arm_source));
  out.add("first_last_arm_now", s.last_arm_now);
  out.add("first_last_arm_had_now", s.last_arm_had_now);
  out.add("first_last_arm_deadline", s.last_arm_deadline);
  out.add("first_last_arm_delta_ticks", s.last_arm_delta_ticks);
  out.add("first_last_arm_target_gnss_ns", s.last_arm_target_gnss_ns);
  out.add("first_last_arm_dwt", s.last_arm_dwt);
  out.add("first_rearmed_count", s.recurring_rearmed_count);
  out.add("first_skipped_intervals", s.recurring_last_skipped_intervals);
  out.add("first_capture_begin_dwt", r.capture_begin_dwt);
  out.add("first_capture_end_dwt", r.capture_end_dwt);
  out.add("first_capture_span_cycles", r.capture_end_dwt - r.capture_begin_dwt);
  out.add("first_uptime_ms", r.uptime_ms);
  out.add("first_epoch_change_count", r.epoch_change_count);
  out.add("first_epoch_sequence", r.epoch_sequence);
  out.add("first_schedule_calls", r.schedule_calls);
  out.add("first_ch2_foreground_calls", r.ch2_foreground_calls);
  out.add("first_dispatch_calls", r.dispatch_calls);
  out.add("first_dispatch_callbacks", r.dispatch_callbacks);
  out.add("first_missed_deadlines", r.missed_deadlines);
  out.add("first_anchor_ok", r.anchor.ok);
  out.add("first_anchor_valid", r.anchor.valid);
  out.add("first_anchor_pps_count", r.anchor.pps_count);
  out.add("first_anchor_vclock", r.anchor.qtimer_at_pps);
  out.add("first_anchor_dwt", r.anchor.dwt_at_pps);
  out.add("first_anchor_cps", r.anchor.dwt_cycles_per_s);
  out.add("first_clock_snapshot_mask", r.clock_snapshot_mask);
  out.add("first_vclock_counter32", r.clocks[0].counter32);
  out.add("first_vclock_hardware16", (uint32_t)r.clocks[0].hardware16);
  out.add("first_ocxo1_counter32", r.clocks[1].counter32);
  out.add("first_ocxo1_hardware16", (uint32_t)r.clocks[1].hardware16);
  out.add("first_ocxo2_counter32", r.clocks[2].counter32);
  out.add("first_ocxo2_hardware16", (uint32_t)r.clocks[2].hardware16);
  return out;
}

static const process_command_entry_t TIMEPOP_COMMANDS[] = {
  { "ACTION_REPORT",          cmd_action_report          },
  { "WRITE_WITNESS",          cmd_write_witness          },
  { "ACTION_WITNESS",         cmd_action_witness         },
  { "ROLLOVER",               cmd_rollover               },
  { "REPORT",                 cmd_report                 },
  { "SLOTS",                  cmd_slots                  },
  { nullptr,                  nullptr                    }
};

static const process_vtable_t TIMEPOP_PROCESS = {
  .process_id = "TIMEPOP",
  .commands   = TIMEPOP_COMMANDS,
};

void process_timepop_register(void) {
  process_register("TIMEPOP", &TIMEPOP_PROCESS);
}
