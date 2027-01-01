// ============================================================================
// process_timepop.h
// ============================================================================
//
// TimePop process interface.
//
// TimePop owns:
//   • priority-queue slot scheduling
//   • PPS/VCLOCK phase-locked recurring series
//   • shared captured fire facts for same-event timed clients
//   • critical recurring scheduler clients that callback/rearm in foreground
//     before schedule_next
//   • fixed non-slot foreground deferred callback dispatch
//   • instrumentation / reports
//   • scheduler policy for QTimer1 CH2 compare deadlines
//
// TimePop does not own:
//   • PPS/GPIO interrupt custody
//   • OCXO interrupt custody
//   • QTimer1 vector custody — process_interrupt owns IRQ_QTIMER1, transfers
//     CH2 into an immutable foreground fact mailbox, and invokes TimePop only from
//     the ordinary loop
//   • QTimer1 CH0/CH2 hardware mode init — process_interrupt does
//     the one-time CTRL/SCTRL/CSCTRL/COMP1/CMPLD1 setup
//
// Those are owned by process_interrupt. TimePop also does not own a private
// scheduler IRQ / priority-handoff tier; P0 captures QTimer1, P16 queues the events,
// P32 transfers immutable facts, and all TimePop scheduler processing runs in
// foreground after process_interrupt drains its mailbox.
//
// QTimer1 CH2 foreground-ingress API (TimePop is the hosted client):
//
//   QTimer1 has only one IRQ vector shared across all four channels.
//   process_interrupt owns the P0 vector for native VCLOCK CH0 and
//   TimePop CH1/CH2, the P16 follow-on and the P32 continuation.  VCLOCK
//   cadence remains a native QTimer1 CH0 compare path; TimePop owns CH2 policy.
//
//   Foreground ingress receives a normalized DWT-at-edge capture for CH2.
//
//   For timed TimePop clients, all slots reached by one physical CH2 event
//   receive the same fire_vclock_raw, fire_dwt_cyccnt, and fire_gnss_ns.
//   Equality with the compare target is the normal fire condition.  Callback
//   order is logical only.  ASAP/ALAP are intentionally excluded from this
//   guarantee because they are fixed scheduled-context deferred lanes,
//   not timed CH2 clients.
//
//   For CH2, the dispatcher authors the synthetic counter32_at_event and a
//   latency-normalized DWT event coordinate, then packages them into a standard
//   interrupt_event_t (kind = TIMEPOP) and interrupt_capture_diag_t.  TimePop
//   treats counter32_at_event as the authoritative VCLOCK identity and authors
//   fire_gnss_ns from VCLOCK arithmetic.  DWT-derived GNSS values remain
//   diagnostic/cross-check material, not event identity.
//
//   The PPS epoch consumed through time_anchor_snapshot() is already
//   process_interrupt's canonical VCLOCK-selected epoch.  TimePop does
//   not reinterpret physical PPS GPIO timing; it schedules in that
//   canonical VCLOCK/GNSS coordinate system.
//
//   TimePop is responsible for:
//     • accepting immutable CH2 facts from process_interrupt in foreground
//     • requesting CH2 compare target updates from process_interrupt as
//       slots are scheduled
//
//   process_interrupt is responsible for:
//     • initializing CH0/CH2 hardware (one-time mode/control)
//     • disabling/clearing CH2 at P0 and forwarding its capture at P16
//     • normalizing and storing its immutable event identity in Priority 32
//     • building the event/diag payloads passed to TimePop in foreground
//
//   TimePop does not defensively second-guess exact compare fires.  Exact
//   equality between a slot deadline and the process_interrupt-authored CH2
//   event counter is the only condition that can produce a timed callback fire.
//   If IRQ scan or schedule_next() discovers an already-past timed slot, that
//   deadline is quarantined as missed: one-shots are cancelled, recurring slots
//   are advanced to their next lawful grid point, and no callback receives the
//   current event DWT under the old deadline's identity.  schedule_next() is
//   not an event source: it may choose the next compare target, quarantine
//   missed/too-close slots, or re-author recurring work, but it never authors
//   a timed fire fact.
//
//   TimePop also refuses to arm CH2 at-or-inside the scheduler race window.
//   A too-close deadline is treated as missed before hardware programming,
//   preventing immediate/missed-compare storms.  While CLOCKS/SmartZero is
//   intentionally invalidating the public TIME anchor for epoch acquisition,
//   old absolute deadlines are degraded/cancelled without callback rather than
//   allowed to survive as old-coordinate facts.
//
//   ASAP/ALAP:
//
//   timepop_arm_asap() and timepop_arm_alap() keep their public API, but are
//   implemented as fixed foreground deferred mailboxes rather than scheduled
//   slots.  Under the execution-class doctrine they are requested and dispatched
//   only in foreground.  ASAP drains before timed slots; ALAP drains after them.
//
//   ASAP/ALAP callbacks are normal scheduled-context code and may call the
//   public timed TimePop arm/cancel APIs.  TimePop serializes those requests
//   internally: while a dispatch pass is running, timed-slot arms/cancels are
//   copied into a fixed, allocation-free mutation queue and applied at dispatch
//   barriers immediately after the current callback returns.  Clients do not
//   need to know whether they are running inside ASAP, ALAP, or an ordinary
//   timed scheduled callback.  The active timed-slot table and CH2 compare
//   target are mutated only at those safe barriers, never while user callback
//   code is still on the stack.  Cancel operations are idempotent at the
//   mutation barrier: cancelling an already-absent handle or name is a
//   successful no-op, not a scheduler failure.
//
//   Critical recurring scheduler clients are the white-glove exception for tiny
//   substrate-maintenance work.  They are still ordinary TimePop slots and
//   share CH2 fire facts, but their callbacks and recurring rearm happen in the
//   foreground CH2 scheduler pass before schedule_next() selects the next compare.
//   The legacy ISR API names remain source-compatible; these CH2 callbacks do
//   not execute in Priority 0, Priority 16, or Priority 32. The explicitly
//   separate CH1 action API in timepop.h runs its tiny hardware action at P16.
//   The complete CH2 foreground pass holds dispatch ownership. Critical callback
//   arm/cancel requests use the ordinary mutation queue and commit after all
//   critical callbacks and recurring rearms for that captured event, before the
//   final schedule_next(). Cancelling/replacing a same-event peer therefore does
//   not suppress its already-captured critical callback. Recursive dispatch and
//   CH2 ingress from another active dispatch or foreground service are prohibited.
//
//   Timed slots may also carry a service priority. Lower numeric priority runs
//   first when multiple timed slots share one exact CH2 fire fact. Priority
//   never changes compare scheduling and never applies to ASAP/ALAP. Existing
//   callers use TIMEPOP_PRIORITY_DEFAULT and retain stable slot-index order.
//
//   Name ownership:
//
//   TimePop copies every accepted name into fixed internal storage before an
//   arm operation returns.  Timed slots never retain caller pointers.  Each
//   deferred mailbox has separate owned pending and dispatching name buffers,
//   because a callback may re-arm the same mailbox while the prior request is
//   still executing.  Names longer than 63 characters are rejected rather
//   than truncated.
//
// ============================================================================

#pragma once

#include "timepop.h"
#include "process_interrupt.h"
#include "execution_trace.h"
#include <stdint.h>

void timepop_bootstrap(void);
void timepop_init(void);
void process_timepop_register(void);

// Foreground-only CH2 ingress. process_interrupt captures the shared QTimer1
// event at P0, queues it at P16 and stores one immutable fire fact at P32;
// process_interrupt_foreground_service() calls this before
// timepop_dispatch().  The capture-loss service restores only future compare
// custody and never invents the missing physical edge.
void timepop_accept_ch2_event_foreground(
    const interrupt_event_t& event,
    const interrupt_capture_diag_t& diag);
void timepop_ch2_capture_lost_foreground(void);

// Global idle DWT witness.  TimePop updates this foreground/thread-mode
// shadow whenever scheduled-context dispatch is fully drained and the runtime
// would otherwise be idle.  g_timepop_idle_witness_running remains true across
// an interrupt and any exception tail-chain until thread mode actually resumes,
// allowing a later ISR to distinguish a genuine SpinIdle breadcrumb from a stale
// shadow left before ordinary foreground work.  ISR clients may read these two
// exported volatile scalars directly; command/report code should use the snapshot
// helper.
extern volatile uint32_t g_timepop_idle_witness_shadow_dwt;
extern volatile bool g_timepop_idle_witness_running;

struct timepop_idle_witness_snapshot_t {
  bool supported = false;
  bool enabled = false;
  bool running = false;
  uint32_t shadow_dwt = 0;
  uint32_t enter_count = 0;
  uint32_t exit_count = 0;
  uint32_t pending_exit_count = 0;
  uint32_t last_enter_dwt = 0;
  uint32_t last_exit_dwt = 0;
  uint64_t total_cycles = 0;
  uint64_t snapshot_total_cycles = 0;
  uint32_t last_residency_cycles = 0;
  uint32_t snapshot_dwt = 0;
  uint64_t snapshot_wall_cycles = 0;
};

bool timepop_idle_witness_snapshot(timepop_idle_witness_snapshot_t* out);

// Read-only foreground custody query for a previously returned TimePop handle.
//
// A valid timed one-shot handle is an exact-event appointment, not a promise
// that its callback will eventually run: missed/too-close exact deadlines may
// be quarantined and removed without callback.  Clients that cache a handle as
// their own logical "armed" state may use this court to verify that TimePop
// still owns the appointment before suppressing a replacement arm.
//
// Custody includes active/expired timed slots, pending or currently-dispatching
// ASAP/ALAP mailboxes, and arm mutations that have reserved a handle but have
// not yet reached the timed-slot table.  This function does not mutate TimePop.
enum class timepop_handle_custody_t : uint8_t {
  NONE = 0U,
  TIMED_SLOT = 1U,
  DEFERRED_PENDING = 2U,
  DEFERRED_DISPATCHING = 3U,
  DISPATCH_MUTATION_ARM = 4U,
};

timepop_handle_custody_t timepop_handle_custody(timepop_handle_t handle);

// ============================================================================
// Execution Trace ABI
// ============================================================================
//
// Generic execution-trace ownership moved to execution_trace.*.  TimePop
// retains only its scheduling API and emits foreground breadcrumbs through
// the shared ABI declared by execution_trace.h.

typedef uint8_t timepop_priority_t;
static constexpr timepop_priority_t TIMEPOP_PRIORITY_FIRST   = 0U;
static constexpr timepop_priority_t TIMEPOP_PRIORITY_DEFAULT = 128U;
static constexpr timepop_priority_t TIMEPOP_PRIORITY_LAST    = 255U;

// Priority-capable overloads for timed TimePop slots. These are intentionally
// absent for ASAP/ALAP because those lanes are fixed deferred mailboxes, not
// scheduled CH2 deadline slots. Existing non-priority arms remain available
// through timepop.h and continue to use TIMEPOP_PRIORITY_DEFAULT.
timepop_handle_t timepop_arm_with_priority(
  uint64_t            delay_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
);

timepop_handle_t timepop_arm_recurring_isr_with_priority(
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
);

timepop_handle_t timepop_arm_at_with_priority(
  int64_t             target_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
);

timepop_handle_t timepop_arm_from_anchor_with_priority(
  int64_t             anchor_gnss_ns,
  int64_t             offset_gnss_ns,
  bool                recurring,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
);

timepop_handle_t timepop_arm_ns_with_priority(
  int64_t             target_gnss_ns,
  uint32_t            target_dwt,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  bool                isr_callback,
  timepop_priority_t  priority
);

// Arm a critical recurring ISR slot on a fixed GNSS nanosecond grid:
//
//   target_k = base_gnss_ns + k * period_gnss_ns
//
// The first target is the first grid point strictly after current GNSS time.
// Later rearms remain on the original base grid; missed intervals are skipped
// rather than accumulated from the late service time.  Callback/rearm run in
// the CH2 scheduler pass, matching timepop_arm_recurring_isr().
timepop_handle_t timepop_arm_recurring_isr_from_base(
  int64_t             base_gnss_ns,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
);

timepop_handle_t timepop_arm_recurring_isr_from_base_with_priority(
  int64_t             base_gnss_ns,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
);

// Arm a critical recurring ISR slot from an explicit GNSS/VCLOCK base pair.
//
//   target_k_counter32 = base_counter32 + k * (period_gnss_ns / 100)
//   target_k_gnss_ns   = base_gnss_ns   + k * period_gnss_ns
//
// This substrate-grade path does not require time_gnss_ns_now() or a valid
// time_anchor_snapshot() at arm time.  It is intended for bootstrap clients
// such as VCLOCK_CADENCE where the caller already owns the selected VCLOCK
// counter identity of the base edge.
timepop_handle_t timepop_arm_recurring_isr_from_base_counter32(
  int64_t             base_gnss_ns,
  uint32_t            base_counter32,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name
);

timepop_handle_t timepop_arm_recurring_isr_from_base_counter32_with_priority(
  int64_t             base_gnss_ns,
  uint32_t            base_counter32,
  uint64_t            period_gnss_ns,
  timepop_callback_t  callback,
  void*               user_data,
  const char*         name,
  timepop_priority_t  priority
);

// Notify TimePop that the VCLOCK synthetic coordinate system has been rebased.
// Existing timed deadlines are old-epoch coordinates and must be re-authored
// or cancelled before scheduling continues.
void timepop_epoch_changed(uint32_t epoch_sequence);


