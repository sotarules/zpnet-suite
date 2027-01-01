// ============================================================================
// process_interrupt.h — observed-edge custody ABI
// ============================================================================
// process_interrupt publishes only raw, latency-adjusted DWT-at-edge facts
// paired with authored compare-target identities.  OCXO compare custody is 1 Hz;
// the native VCLOCK heartbeat extends each 16-bit OCXO timer and arms its next
// one-second compare only after the target enters the safe programming window.
//
// Execution tiers:
//   Priority 0  — PPS, OCXO1/2, guarded PHOTODIODE and QTimer1 capture
//   Priority 16 — QTimer1 follow-on + opt-in CH1 callback
//   Priority 32 — CLOCKS continuation/handoff and compare rearm
//   Priority 48 — reserved (ADC2 IRQ disabled; foreground collects HIGH)
//   Foreground  — TimePop policy and all application callbacks, including PHOTONS
// ============================================================================

#pragma once

#include "timepop.h"
#include "photons_nor14.h"
#include "photons_vclock_quiet.h"
#include <stdint.h>
#include <stdbool.h>

static constexpr uint32_t INTERRUPT_PRIORITY_ADC_HIGH = 48U;

// Foreground loop service.  Call once per loop() pass before timepop_dispatch().
// It drains immutable CH2 fire facts and complete subscriber SPSC values, executes
// application callbacks while foreground owns the read slots, and flushes scalar
// feature state. The opt-in CH1 callback runs at Priority 16; it may not
// mutate the TimePop scheduler or run ordinary application processing.
// A CH1 DMA action has no interrupt or application callback.
void process_interrupt_foreground_service(void);

// Optional TimePop pressure marker.  The recorder itself remains owned by
// process_interrupt, but TimePop may attach the exact scheduler evidence that
// caused a passed/too-close/expired decision to the currently active foreground
// black-box record.  Calls are foreground-only; ISR calls are rejected and
// counted.  The recorder is passive and never changes scheduler behavior.
enum class interrupt_timepop_forensic_source_t : uint8_t {
  NONE = 0,
  SELECTED_PAST_AT_ENTRY = 1,
  BECAME_PAST_IN_SCHEDULE_NEXT = 2,
  ARM_REQUEST_ALREADY_PAST = 3,
  SCHEDULE_NEXT_PASSED = 4,
  SCHEDULE_NEXT_TOO_CLOSE = 5,
  SCHEDULE_NEXT_EXPIRED = 6,
  OTHER = 255,
};

void interrupt_forensics_note_timepop_pressure(
    interrupt_timepop_forensic_source_t source,
    uint32_t now_counter32,
    uint32_t deadline_counter32,
    int32_t signed_now_minus_deadline_ticks,
    uint32_t slot,
    uint32_t handle,
    uint32_t phase);

// Scalar wake bit set by the interrupt tiers whenever foreground work exists.
// TimePop's foreground idle witness reads it directly so pending custody yields
// the loop without a cross-translation-unit function call.
extern volatile bool g_process_interrupt_foreground_pending;
static inline bool process_interrupt_foreground_pending(void) {
  return g_process_interrupt_foreground_pending;
}

// Compatibility TimePop callback.  It flushes feature state only and never
// re-enters the CH2/subscriber foreground bridge from inside TimePop dispatch.
void interrupt_prespin_service(timepop_ctx_t*, timepop_diag_t*, void*);

enum class interrupt_subscriber_kind_t : uint8_t {
  NONE = 0,
  VCLOCK,
  OCXO1,
  OCXO2,
  TIMEPOP,
  PHOTODIODE,
};

struct interrupt_ocxo_overlap_snapshot_t {
  uint32_t capture_depth;
  uint32_t front_capture_isr_dwt;
  uint32_t dispatch_depth;
  uint32_t front_dispatch_edge_dwt;
};

interrupt_ocxo_overlap_snapshot_t interrupt_ocxo_overlap_snapshot(
    interrupt_subscriber_kind_t lane);

enum class interrupt_provider_kind_t : uint8_t {
  NONE = 0,
  QTIMER1,
  QTIMER2,
  QTIMER3,
  GPIO6789,
  GPIO2,
};

enum class interrupt_lane_t : uint8_t {
  NONE = 0,
  QTIMER1_CH0_COMP,
  QTIMER1_CH1_COMP,
  QTIMER1_CH2_COMP,
  QTIMER1_CH3_COMP,
  QTIMER2_CH0_COMP,
  QTIMER2_CH1_COMP,
  QTIMER3_CH0_COMP,
  QTIMER3_CH1_COMP,
  QTIMER3_CH3_COMP,
  GPIO_EDGE,               // compatibility/generic GPIO identity
  GPIO_PPS_EDGE,
  GPIO_PHOTODIODE_EDGE,
};

enum class interrupt_event_status_t : uint8_t {
  OK = 0,
  HOLD,
  FAULT,
};

// Per-endpoint ISR service verdict.  The interrupt layer integrates SpinIdle,
// predecessor/tail-chain and priority evidence. UNKNOWN means the entry evidence
// cannot settle the question. A later QTimer read cannot prove an earlier entry
// was delayed; its offset remains separately available as service telemetry.
enum class interrupt_delay_verdict_t : uint8_t {
  UNKNOWN = 0,
  ON_TIME = 1,
  DELAYED = 2,
};

enum class interrupt_delay_cause_t : uint8_t {
  NONE = 0,
  VCLOCK_TIMEPOP = 1,
  OCXO1 = 2,
  OCXO2 = 3,
  PPS = 4,
  CONTINUATION = 5,
  MASKING_OR_UNKNOWN_CPU = 6,  // Legacy wire value; no longer inferred from CNTR.
  MULTIPLE_ISR = 7,
  PHOTODIODE = 8,
  ADC_HIGH = 9,
  UNKNOWN = 255,
};

enum class interrupt_delay_confidence_t : uint8_t {
  NONE = 0,
  LOW_CONFIDENCE = 1,
  MEDIUM_CONFIDENCE = 2,
  HIGH_CONFIDENCE = 3,
  EXACT_CONFIDENCE = 4,
};

// Stable execution-source identities and bit assignments used by the raw
// arrival transcript.  These values are published into TIMEBASE verbatim.
enum class interrupt_execution_source_t : uint8_t {
  NONE = 0,
  QTIMER1 = 1,
  OCXO1 = 2,
  OCXO2 = 3,
  PPS = 4,
  CONTINUATION = 5,
  PHOTODIODE = 6,
  ADC_HIGH = 7,
};

static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_QTIMER1 = 1U << 0;
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_OCXO1 = 1U << 1;
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_OCXO2 = 1U << 2;
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_PPS = 1U << 3;
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_CONTINUATION = 1U << 4;
// Dedicated identity for the Priority-0 PHOTODIODE GPIO2[29] source. Equal
// priority captures can serialize one another; pending-at-exit names the blocker.
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_PHOTODIODE = 1U << 5;
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_ADC_HIGH = 1U << 6;
// Additional evidence for the VCLOCK CH0 compare on the shared QTimer1 vector.
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_VCLOCK_CH0 = 1U << 7;
static constexpr uint32_t INTERRUPT_DELAY_SOURCE_BIT_QTIMER1_FOLLOWON = 1U << 8;

// First-instruction testimony captured before handler work.  This is intentionally
// scalar-only so Priority 0 can preserve it without allocation or borrowed state.
struct interrupt_arrival_capture_t {
  bool spinidle_running = false;
  uint32_t spinidle_shadow_dwt = 0;
  uint32_t pending_mask_at_entry = 0;
  interrupt_execution_source_t blocker =
      interrupt_execution_source_t::NONE;
  uint32_t blocker_exit_dwt = 0;
  uint32_t blocker_wall_cycles = 0;
  bool target_pending_at_blocker_entry = false;
  uint32_t lower_context_active_mask = 0;
};

// Lossless public rendering of the raw arrival capture plus the derived SpinIdle
// quantities used by the classifier.  The adjudicated delay verdict remains a
// separate object so downstream consumers can inspect both evidence and verdict.
struct interrupt_arrival_forensics_t {
  bool valid = false;
  interrupt_arrival_capture_t capture{};
  bool spinidle_shadow_valid = false;
  uint32_t spinidle_age_cycles = 0;
  uint32_t spinidle_valid_threshold_cycles = 0;
  uint32_t spinidle_excess_cycles = 0;
  bool preempted_after_entry = false;
};

// Immutable arm->ISR compare transcript.  Software target identity, physical
// COMP1/CMPLD1 readbacks, and ambient CNTR are kept distinct so a misprogrammed
// compare can never masquerade as an on-time service of the intended target.
struct interrupt_ocxo_compare_forensics_t {
  bool valid = false;
  uint32_t capture_sequence = 0;
  bool lane_active_at_capture = false;
  bool compare_owned_at_capture = false;
  bool active_at_capture = false;
  uint32_t target_counter32 = 0;

  uint32_t arm_dwt = 0;
  uint32_t arm_counter32 = 0;
  uint16_t arm_hardware16 = 0;
  uint32_t arm_remaining_ticks = 0;
  uint16_t arm_counter_low16 = 0;
  uint16_t arm_software_target_low16 = 0;
  uint16_t arm_comp1_low16 = 0;
  uint16_t arm_cmpld1_low16 = 0;
  bool arm_comp1_matches_software_target = false;
  bool arm_cmpld1_matches_software_target = false;
  uint32_t arm_comp1_mismatch_count = 0;
  uint32_t arm_cmpld1_mismatch_count = 0;
  uint32_t arm_counter_minus_comp1_ticks = 0;
  uint32_t arm_comp1_remaining_ticks = 0;

  uint32_t arm_to_isr_ticks = 0;
  uint32_t arm_to_isr_dwt_cycles = 0;

  uint16_t isr_counter_low16 = 0;
  uint16_t isr_software_target_low16 = 0;
  uint16_t isr_comp1_low16 = 0;
  uint16_t isr_cmpld1_low16 = 0;
  bool isr_comp1_matches_software_target = false;
  bool isr_cmpld1_matches_software_target = false;
  uint32_t isr_comp1_mismatch_count = 0;
  uint32_t isr_cmpld1_mismatch_count = 0;
  uint32_t isr_counter_minus_comp1_ticks = 0;
  int32_t isr_counter_minus_comp1_signed_ticks = 0;
  uint32_t isr_counter_minus_software_target_ticks = 0;
  int32_t isr_counter_minus_software_target_signed_ticks = 0;
};

// Endpoint delay plus the signed contamination it contributes to the current
// one-second interval.  interval_delay_cycles is:
//
//   current_endpoint_delay - previous_endpoint_delay
//
// so a positive value lengthens the current observed interval and a negative
// value is the rebound from a previously delayed endpoint.  Raw DWT remains
// immutable testimony; this is a parallel causal explanation surface.
struct interrupt_delay_forensics_t {
  bool valid = false;
  interrupt_delay_verdict_t verdict = interrupt_delay_verdict_t::UNKNOWN;
  bool delayed = false;
  interrupt_delay_cause_t delayed_by = interrupt_delay_cause_t::NONE;
  interrupt_delay_confidence_t confidence =
      interrupt_delay_confidence_t::NONE;
  bool delay_cycles_valid = false;
  uint32_t delay_cycles = 0;
  uint32_t uncertainty_cycles = 0;

  bool previous_endpoint_valid = false;
  bool previous_endpoint_delayed = false;
  interrupt_delay_cause_t previous_delayed_by =
      interrupt_delay_cause_t::NONE;
  uint32_t previous_delay_cycles = 0;

  bool interval_delay_valid = false;
  int32_t interval_delay_cycles = 0;
  interrupt_delay_cause_t interval_delayed_by =
      interrupt_delay_cause_t::NONE;

  // raw_cycles residuals are current_interval - previous_interval.  Their ISR
  // contamination is therefore the second difference of endpoint delay:
  //
  //   residual_delay = current_interval_delay - previous_interval_delay
  bool previous_interval_delay_valid = false;
  int32_t previous_interval_delay_cycles = 0;
  interrupt_delay_cause_t previous_interval_delayed_by =
      interrupt_delay_cause_t::NONE;
  bool residual_delay_valid = false;
  int32_t residual_delay_cycles = 0;
  interrupt_delay_cause_t residual_delayed_by =
      interrupt_delay_cause_t::NONE;
};

// Historical publication-court bit assignments retained for wire/source
// compatibility.  The observed-only implementation authors only
// INTERRUPT_DWT_PUBLICATION_VERDICT_OK; all alternative-estimator bits remain
// zero and no publication court can replace an observed edge.
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_OK = 0U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_ZERO_DWT = 1u << 0;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_SOURCE_MISMATCH = 1u << 1;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_COUNTER_LOW16 = 1u << 5;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_SERVICE_OFFSET = 1u << 6;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_COUNTER_DELTA = 1u << 7;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_OBSERVED_INTERVAL = 1u << 8;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_PUBLISHED_INTERVAL = 1u << 9;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_CROSS_RAIL = 1u << 10;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_GNSS_PROJECTION = 1u << 11;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_COUNTER_ADJACENCY = 1u << 12;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_YARDSTICK_EXCURSION = 1u << 13;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_VERDICT_RULER_UNQUALIFIED = 1u << 14;

// Final DWT publication court reason IDs.  These are stable scalar IDs carried
// through diagnostic structs; reports translate them to strings at the final
// Payload emission site so no borrowed const char* crosses interrupt/Alpha/Beta
// custody boundaries.
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_OK = 0U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_ZERO_DWT = 1U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_SOURCE_MISMATCH = 2U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_LOW16 = 6U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_SERVICE_OFFSET = 7U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_DELTA = 8U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_OBSERVED_INTERVAL = 9U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_PUBLISHED_INTERVAL = 10U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_CROSS_RAIL = 11U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_GNSS_PROJECTION = 12U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_ADJACENCY = 13U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_YARDSTICK_EXCURSION = 14U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_RULER_UNQUALIFIED = 15U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_LAUNCH_ACQUISITION_HARD_QUARANTINE = 16U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_STRICT_PUBLICATION_QUARANTINE = 17U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_STARTUP_HARD_QUARANTINE = 18U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_LAUNCH_ACQUISITION_RELAXED_DIAGNOSTIC = 19U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_STARTUP_RELAXED_DIAGNOSTIC = 20U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_SIDE_RAIL_DIAGNOSTIC = 21U;
static constexpr uint32_t INTERRUPT_DWT_PUBLICATION_REASON_UNKNOWN = 22U;


static inline uint32_t interrupt_dwt_publication_reason_id_from_verdict_mask(
    uint32_t verdict_mask) {
  if (verdict_mask == INTERRUPT_DWT_PUBLICATION_VERDICT_OK) {
    return INTERRUPT_DWT_PUBLICATION_REASON_OK;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_ZERO_DWT) {
    return INTERRUPT_DWT_PUBLICATION_REASON_ZERO_DWT;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_SOURCE_MISMATCH) {
    return INTERRUPT_DWT_PUBLICATION_REASON_SOURCE_MISMATCH;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_COUNTER_LOW16) {
    return INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_LOW16;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_SERVICE_OFFSET) {
    return INTERRUPT_DWT_PUBLICATION_REASON_SERVICE_OFFSET;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_COUNTER_DELTA) {
    return INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_DELTA;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_OBSERVED_INTERVAL) {
    return INTERRUPT_DWT_PUBLICATION_REASON_OBSERVED_INTERVAL;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_PUBLISHED_INTERVAL) {
    return INTERRUPT_DWT_PUBLICATION_REASON_PUBLISHED_INTERVAL;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_CROSS_RAIL) {
    return INTERRUPT_DWT_PUBLICATION_REASON_CROSS_RAIL;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_GNSS_PROJECTION) {
    return INTERRUPT_DWT_PUBLICATION_REASON_GNSS_PROJECTION;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_COUNTER_ADJACENCY) {
    return INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_ADJACENCY;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_YARDSTICK_EXCURSION) {
    return INTERRUPT_DWT_PUBLICATION_REASON_YARDSTICK_EXCURSION;
  }
  if (verdict_mask & INTERRUPT_DWT_PUBLICATION_VERDICT_RULER_UNQUALIFIED) {
    return INTERRUPT_DWT_PUBLICATION_REASON_RULER_UNQUALIFIED;
  }
  return INTERRUPT_DWT_PUBLICATION_REASON_UNKNOWN;
}

static inline const char* interrupt_dwt_publication_reason_name(
    uint32_t reason_id) {
  switch (reason_id) {
    case INTERRUPT_DWT_PUBLICATION_REASON_OK:
      return "ok";
    case INTERRUPT_DWT_PUBLICATION_REASON_ZERO_DWT:
      return "zero_dwt";
    case INTERRUPT_DWT_PUBLICATION_REASON_SOURCE_MISMATCH:
      return "source_mismatch";
    case INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_LOW16:
      return "counter_low16";
    case INTERRUPT_DWT_PUBLICATION_REASON_SERVICE_OFFSET:
      return "service_offset";
    case INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_DELTA:
      return "counter_delta";
    case INTERRUPT_DWT_PUBLICATION_REASON_OBSERVED_INTERVAL:
      return "observed_interval";
    case INTERRUPT_DWT_PUBLICATION_REASON_PUBLISHED_INTERVAL:
      return "published_interval";
    case INTERRUPT_DWT_PUBLICATION_REASON_CROSS_RAIL:
      return "cross_rail";
    case INTERRUPT_DWT_PUBLICATION_REASON_GNSS_PROJECTION:
      return "gnss_projection";
    case INTERRUPT_DWT_PUBLICATION_REASON_COUNTER_ADJACENCY:
      return "counter_adjacency";
    case INTERRUPT_DWT_PUBLICATION_REASON_YARDSTICK_EXCURSION:
      return "yardstick_excursion";
    case INTERRUPT_DWT_PUBLICATION_REASON_RULER_UNQUALIFIED:
      return "ruler_unqualified";
    case INTERRUPT_DWT_PUBLICATION_REASON_LAUNCH_ACQUISITION_HARD_QUARANTINE:
      return "launch_acquisition_hard_quarantine";
    case INTERRUPT_DWT_PUBLICATION_REASON_STRICT_PUBLICATION_QUARANTINE:
      return "strict_publication_quarantine";
    case INTERRUPT_DWT_PUBLICATION_REASON_STARTUP_HARD_QUARANTINE:
      return "startup_hard_quarantine";
    case INTERRUPT_DWT_PUBLICATION_REASON_LAUNCH_ACQUISITION_RELAXED_DIAGNOSTIC:
      return "launch_acquisition_relaxed_diagnostic";
    case INTERRUPT_DWT_PUBLICATION_REASON_STARTUP_RELAXED_DIAGNOSTIC:
      return "startup_relaxed_diagnostic";
    case INTERRUPT_DWT_PUBLICATION_REASON_SIDE_RAIL_DIAGNOSTIC:
      return "side_rail_diagnostic";
    default:
      return "unknown";
  }
}


struct interrupt_event_t {
  interrupt_subscriber_kind_t kind     = interrupt_subscriber_kind_t::NONE;
  interrupt_provider_kind_t   provider = interrupt_provider_kind_t::NONE;
  interrupt_lane_t            lane     = interrupt_lane_t::NONE;
  interrupt_event_status_t    status   = interrupt_event_status_t::OK;

  uint32_t dwt_at_event = 0;

  uint64_t gnss_ns_at_event = 0;

  uint32_t counter32_at_event = 0;

  // Physical PPS row that owns this event.  VCLOCK and the first OCXO
  // one-second edges after PPS carry the same sequence so CLOCKS can defer
  // publication without inferring freshness from callback order.
  uint32_t pps_sequence = 0;

  uint32_t pps_coincidence_cycles = 0;
  bool     pps_coincidence_valid  = false;
};

// VCLOCK CH0's entry DWT is sampled before the live counter. The elapsed
// cycles bound the part of the observed service offset incurred after entry.
struct interrupt_vclock_service_t {
  uint32_t pps_sequence = 0;
  uint32_t entry_to_counter_cycles = 0;
  uint16_t target_low16 = 0;
  uint16_t compare_low16 = 0;
  uint16_t counter_low16 = 0;
  bool preempted_after_entry = false;
  bool ch2_compare_pending = false;
};

struct interrupt_capture_diag_t {
  bool enabled = true;

  interrupt_provider_kind_t   provider = interrupt_provider_kind_t::NONE;
  interrupt_lane_t            lane     = interrupt_lane_t::NONE;
  interrupt_subscriber_kind_t kind     = interrupt_subscriber_kind_t::NONE;

  uint32_t dwt_at_event       = 0;
  uint64_t gnss_ns_at_event   = 0;
  uint32_t counter32_at_event = 0;

  bool     spinidle_shadow_valid = false;
  uint32_t spinidle_shadow_dwt = 0;
  uint32_t spinidle_shadow_to_isr_entry_cycles = 0;
  uint32_t spinidle_shadow_valid_threshold_cycles = 0;

  // Lossless first-instruction evidence.  The legacy SpinIdle fields above remain
  // compatibility aliases of this transcript's derived members.
  interrupt_arrival_forensics_t arrival{};

  interrupt_vclock_service_t vclock_service{};

  // Lossless OCXO arm/compare transcript.  VCLOCK/PPS diagnostics leave this
  // defaulted; OCXO diagnostics carry both software intent and hardware readback.
  interrupt_ocxo_compare_forensics_t ocxo_compare{};

  // Integrated endpoint/interval verdict delivered through the ordinary
  // subscriber diagnostic callback object.
  interrupt_delay_forensics_t interrupt_delay{};

  bool     dwt_synthetic = false;
  bool     dwt_repair_candidate = false;
  uint32_t dwt_original_at_event = 0;
  uint32_t dwt_predicted_at_event = 0;
  uint32_t dwt_used_at_event = 0;

  uint32_t dwt_isr_entry_raw = 0;

  uint32_t dwt_event_from_isr_entry_raw = 0;
  int32_t  dwt_isr_entry_to_event_correction_cycles = 0;
  int32_t  dwt_published_minus_event_cycles = 0;
  int32_t  dwt_used_minus_event_cycles = 0;

  int32_t  dwt_synthetic_error_cycles = 0;
  uint32_t dwt_synthetic_threshold_cycles = 0;
  const char* dwt_synthetic_reason = nullptr;

  // Compatibility surface.  Observed edges are always published directly;
  // verdict_mask is always OK and no candidate can repair or replace DWT.
  uint32_t dwt_publication_verdict_mask = 0;
  uint32_t dwt_publication_verdict_reason_id = INTERRUPT_DWT_PUBLICATION_REASON_OK;
  uint32_t dwt_publication_watchdog_count = 0;
  uint32_t dwt_publication_gate_cycles = 0;
  uint32_t dwt_publication_cross_rail_gate_cycles = 0;
  uint32_t dwt_publication_service_offset_gate_ticks = 0;
  uint32_t dwt_publication_expected_counter_delta_ticks = 0;
  uint32_t dwt_publication_observed_counter_delta_ticks = 0;
  uint32_t dwt_publication_expected_interval_cycles = 0;
  uint32_t dwt_publication_published_interval_cycles = 0;
  uint32_t dwt_publication_observed_interval_cycles = 0;
  int32_t  dwt_publication_published_interval_error_cycles = 0;
  int32_t  dwt_publication_observed_interval_error_cycles = 0;
  int32_t  dwt_publication_published_minus_observed_cycles = 0;
  int32_t  dwt_publication_service_offset_signed_ticks = 0;
  int64_t  dwt_publication_vclock_gnss_error_ns = 0;

  bool     dwt_interval_gate_valid = false;
  bool     dwt_interval_sample_accepted = false;
  bool     dwt_interval_sample_rejected = false;
  bool     dwt_interval_ema_updated = false;  // retired predictor compatibility
  uint32_t dwt_interval_observed_cycles = 0;
  uint32_t dwt_interval_prediction_cycles = 0;
  uint32_t dwt_interval_effective_cycles = 0;
  int32_t  dwt_interval_residual_cycles = 0;
  uint32_t dwt_interval_gate_threshold_cycles = 0;
  uint32_t dwt_interval_accept_count = 0;
  uint32_t dwt_interval_reject_count = 0;
  bool     dwt_interval_resync_applied = false;
  uint32_t dwt_interval_resync_count = 0;
  uint32_t dwt_interval_reject_streak = 0;

  bool     dwt_interval_adjacency_gate_valid = false;
  bool     dwt_interval_adjacency_ok = false;
  bool     dwt_interval_adjacency_rejected = false;
  uint32_t dwt_interval_counter_delta_ticks = 0;
  uint32_t dwt_interval_expected_counter_delta_ticks = 0;
  uint32_t dwt_interval_adjacency_reject_count = 0;

  bool     dwt_yardstick_valid = false;
  bool     dwt_yardstick_stale = false;
  bool     dwt_yardstick_seeded = false;
  bool     dwt_yardstick_excursion = false;
  uint32_t dwt_yardstick_pps_sequence = 0;
  uint32_t dwt_yardstick_pps_seq_delta = 0;
  uint32_t dwt_yardstick_g_now_cycles = 0;
  uint32_t dwt_yardstick_g_prev_cycles = 0;
  uint32_t dwt_yardstick_inferred_interval_cycles = 0;
  uint32_t dwt_yardstick_observed_interval_cycles = 0;
  int32_t  dwt_yardstick_inferred_minus_observed_cycles = 0;
  uint32_t dwt_yardstick_inferred_endpoint_dwt = 0;
  uint32_t dwt_yardstick_inferred_endpoint_frac_q16 = 0;
  int32_t  dwt_yardstick_endpoint_minus_observed_cycles = 0;
  uint32_t dwt_yardstick_gate_threshold_cycles = 0;
  uint32_t dwt_yardstick_gate_agree_count = 0;
  uint32_t dwt_yardstick_gate_excursion_count = 0;

  bool     dwt_yardstick_authority = false;
  uint32_t dwt_ema_dwt_at_event = 0;  // retired predictor compatibility
  uint32_t dwt_yardstick_auth_endpoint_dwt = 0;
  uint32_t dwt_yardstick_auth_endpoint_frac_q16 = 0;
  int32_t  dwt_yardstick_auth_error_cycles = 0;
  bool     dwt_yardstick_auth_anchor_applied = false;


  uint32_t anchor_sequence_used = 0;
  uint32_t anchor_age_slots = 0;
  uint32_t anchor_selection_kind = 0;
  uint32_t anchor_dwt_at_edge = 0;
  int64_t  anchor_gnss_ns_at_edge = -1;
  uint32_t anchor_cps = 0;
  uint64_t anchor_ns_delta = 0;
  uint32_t anchor_failure_mask = 0;

  uint32_t pps_edge_sequence          = 0;
  uint32_t pps_edge_dwt_isr_entry_raw = 0;   // carries pvc.dwt_at_edge
  int64_t  pps_edge_gnss_ns           = -1;
  int64_t  pps_edge_minus_event_ns    = 0;

  uint32_t pps_edge_dwt_cycles_from_vclock = 0;
  int64_t  pps_edge_ns_from_vclock         = 0;
  uint32_t pps_edge_vclock_event_count     = 0;

  uint32_t pps_coincidence_cycles = 0;
  bool     pps_coincidence_valid  = false;

  uint32_t ocxo_service_class = 0;
  int32_t  ocxo_service_offset_signed_ticks = 0;
  uint32_t ocxo_service_offset_abs_ticks = 0;
  uint32_t ocxo_interpreted_late_ticks = 0;
  uint32_t ocxo_early_ticks = 0;
  uint32_t ocxo_target_delta_mod65536_ticks = 0;
  uint32_t ocxo_arm_remaining_ticks = 0;
  uint32_t ocxo_arm_to_isr_ticks = 0;
  uint32_t ocxo_arm_to_isr_dwt_cycles = 0;

  // Compatibility aliases for the lossless ocxo_compare transcript above.
  // The current implementation uses one count/compare channel per OCXO lane;
  // software target identity and physical COMP1 readback remain distinct.
  uint16_t ocxo_arm_counter_low16 = 0;
  uint16_t ocxo_arm_compare_low16 = 0;
  uint32_t ocxo_arm_counter_minus_compare_ticks = 0;
  uint32_t ocxo_arm_compare_remaining_ticks = 0;
  uint16_t ocxo_isr_counter_low16 = 0;
  uint16_t ocxo_isr_compare_low16 = 0;
  uint32_t ocxo_isr_counter_minus_compare_ticks = 0;
  uint32_t ocxo_compare_delta_mod65536_ticks = 0;
  int32_t  ocxo_compare_service_offset_signed_ticks = 0;
  uint32_t ocxo_compare_interpreted_late_ticks = 0;
  uint32_t ocxo_compare_early_ticks = 0;
  uint32_t ocxo_compare_arm_to_isr_ticks = 0;

  uint32_t ocxo_perishable_fact_sequence = 0;
  int32_t  ocxo_service_correction_cycles = 0;
  uint32_t ocxo_service_corrected_dwt_at_event = 0;
  uint32_t ocxo_fact_ring_overflow_count = 0;
  uint32_t ocxo_counter_delta_violation_count = 0;
  uint32_t ocxo_last_bad_counter_delta = 0;
  uint32_t ocxo_last_counter_delta_ticks = 0;
  uint32_t ocxo_expected_counter_delta_ticks = 0;
  bool     ocxo_counter_adjacency_valid = false;
  bool     ocxo_counter_adjacency_ok = false;
  bool     ocxo_counter_adjacency_rejected = false;
  uint32_t ocxo_counter_adjacency_reject_count = 0;

  bool     ocxo_sample_phase_valid = false;
  uint32_t ocxo_sample_phase_ticks = 0;     // 10 MHz ticks; 2500 = +250 us
  uint32_t ocxo_sample_phase_ns = 0;
  uint32_t ocxo_sample_phase_us = 0;
  uint32_t ocxo_sample_period_ticks = 0;    // one-second compare: 10,000,000 ticks
  uint32_t ocxo_sample_dwt_at_event = 0;
  uint32_t ocxo_sample_counter32_at_event = 0;

  uint32_t ocxo_boundary_dwt_at_event = 0;
  uint32_t ocxo_boundary_counter32_at_event = 0;
  int32_t  ocxo_boundary_correction_cycles = 0;

  // Retired SlipLedger compatibility fields.  process_interrupt no longer
  // owns or updates a SlipLedger state machine; these fields remain in the
  // public diagnostic ABI so existing CLOCKS/TIMEBASE/raw_cycles consumers
  // compile unchanged and observe default zero/null values.
  bool     slipledger_active = false;
  bool     slipledger_event_corrected = false;
  bool     slipledger_event_violation = false;
  int32_t  slipledger_ticks = 0;
  int32_t  slipledger_event_ticks = 0;
  uint32_t slipledger_generation = 0;
  uint32_t slipledger_observe_count = 0;
  uint32_t slipledger_ok_count = 0;
  uint32_t slipledger_violation_count = 0;
  uint32_t slipledger_correction_count = 0;
  uint32_t slipledger_noop_violation_count = 0;
  uint32_t slipledger_early_count = 0;
  uint32_t slipledger_late_count = 0;
  uint32_t slipledger_one_second_observe_count = 0;
  uint32_t slipledger_one_second_ok_count = 0;
  uint32_t slipledger_one_second_violation_count = 0;
  uint32_t slipledger_one_second_correction_count = 0;
  uint32_t slipledger_last_expected_dwt = 0;
  uint32_t slipledger_last_observed_dwt = 0;
  uint32_t slipledger_last_authored_dwt = 0;
  uint32_t slipledger_last_expected_interval_cycles = 0;
  uint32_t slipledger_last_observed_interval_cycles = 0;
  int32_t  slipledger_last_dwt_error_cycles = 0;
  uint32_t slipledger_last_target_counter32 = 0;
  uint16_t slipledger_last_hardware_target_low16 = 0;
  uint16_t slipledger_last_ambient_low16 = 0;
  uint32_t slipledger_last_tick_mod = 0;
  uint32_t slipledger_reason_code = 0;
  uint32_t slipledger_last_correction_reason_code = 0;
  int32_t  slipledger_last_correction_ticks = 0;
  int32_t  slipledger_last_correction_dwt_error_cycles = 0;
  const char* slipledger_reason = nullptr;

  uint32_t anomaly_count = 0;
};

static constexpr int32_t DWT_PPS_COINCIDENCE_THRESHOLD_CYCLES = 10000;

static constexpr uint32_t SMARTZERO_LANE_COUNT = 3;
static constexpr uint32_t SMARTZERO_SAMPLE_RATE_HZ = 1;
static constexpr uint32_t SMARTZERO_COUNTER_DELTA_TICKS = 10000000;
static constexpr int32_t  SMARTZERO_DEFAULT_TOLERANCE_CYCLES = 32;

enum class interrupt_smartzero_phase_t : uint8_t {
  IDLE     = 0,
  RUNNING  = 1,
  COMPLETE = 2,
  ABORTED  = 3,
};

enum class interrupt_smartzero_lane_state_t : uint8_t {
  IDLE      = 0,
  ACQUIRING = 1,
  LOCKED    = 2,
};

enum class interrupt_smartzero_decision_t : uint8_t {
  NONE             = 0,
  WAITING_FOR_CPS  = 1,
  FIRST_SAMPLE     = 2,
  ACCEPTED         = 3,
  REJECTED_DWT     = 4,
  REJECTED_COUNTER = 5,
};

struct interrupt_smartzero_lane_snapshot_t {
  interrupt_subscriber_kind_t kind = interrupt_subscriber_kind_t::NONE;
  interrupt_smartzero_lane_state_t state = interrupt_smartzero_lane_state_t::IDLE;
  interrupt_smartzero_decision_t last_decision = interrupt_smartzero_decision_t::NONE;

  uint32_t sample_count = 0;
  uint32_t interval_attempt_count = 0;
  uint32_t accepted_count = 0;
  uint32_t rejected_count = 0;
  uint32_t waiting_for_cps_count = 0;

  uint32_t expected_interval_cycles = 0;
  int32_t  tolerance_cycles = SMARTZERO_DEFAULT_TOLERANCE_CYCLES;
  uint32_t required_counter_delta_ticks = SMARTZERO_COUNTER_DELTA_TICKS;
  uint32_t cps_used = 0;

  uint32_t last_sample_dwt = 0;
  uint32_t last_sample_counter32 = 0;
  uint16_t last_sample_hardware16 = 0;

  uint32_t previous_sample_dwt = 0;
  uint32_t previous_sample_counter32 = 0;
  uint16_t previous_sample_hardware16 = 0;

  uint32_t last_interval_cycles = 0;
  int32_t  last_interval_error_cycles = 0;
  uint32_t max_abs_interval_error_cycles = 0;
  uint32_t last_counter_delta_ticks = 0;

  uint32_t anchor_dwt = 0;
  uint32_t anchor_counter32 = 0;
  uint16_t anchor_hardware16 = 0;
  uint32_t anchor_pair_previous_dwt = 0;
  uint32_t anchor_pair_previous_counter32 = 0;

  uint32_t arm_count = 0;
  uint32_t fire_count = 0;
  uint32_t next_target_counter32 = 0;
};

struct interrupt_smartzero_snapshot_t {
  // Snapshot acquisition is independent of SmartZero lifecycle validity.
  bool snapshot_ok = false;
  interrupt_smartzero_phase_t phase = interrupt_smartzero_phase_t::IDLE;
  bool running = false;
  bool complete = false;
  bool aborted = false;
  uint32_t sequence = 0;
  uint32_t begin_count = 0;
  uint32_t complete_count = 0;
  uint32_t abort_count = 0;
  uint32_t current_lane_index = 0;
  interrupt_subscriber_kind_t current_lane = interrupt_subscriber_kind_t::NONE;
  uint32_t tolerance_cycles = SMARTZERO_DEFAULT_TOLERANCE_CYCLES;
  uint32_t sample_rate_hz = SMARTZERO_SAMPLE_RATE_HZ;
  uint32_t counter_delta_ticks = SMARTZERO_COUNTER_DELTA_TICKS;
  interrupt_smartzero_lane_snapshot_t lanes[SMARTZERO_LANE_COUNT];
};

bool interrupt_smartzero_begin(void);
void interrupt_smartzero_abort(void);
bool interrupt_smartzero_running(void);
bool interrupt_smartzero_complete(void);

// Boolean return means a coherent snapshot was acquired.  Lifecycle state is
// carried separately by running/complete/aborted and snapshot_ok.
bool interrupt_smartzero_live_snapshot(interrupt_smartzero_snapshot_t* out);

bool interrupt_smartzero_snapshot(interrupt_smartzero_snapshot_t* out);

// RECOVER publication-custody reset.
//
// CLOCKS/Alpha deliberately cuts OCXO measurement custody during RECOVER so no
// previous/pending OCXO edge can bridge an outage.  process_interrupt owns an
// independent DWT-publication courtroom with per-lane previous-publication and
// cross-rail memory; that courtroom must be cut at the same boundary or the
// first post-recovery OCXO event can be judged against stale pre-recovery
// evidence and trip a false WATCHDOG_ANOMALY.
void interrupt_recover_reset_publication_custody(void);
uint32_t interrupt_recover_publication_custody_reset_count(void);

// ============================================================================
// Reporting-only integrity counters
// ============================================================================
//
// These counters are deliberately passive.  They never repair, re-author,
// reject, delay, or otherwise mutate the clock rails.  They count whether the
// edge facts already authored by the system satisfy draconian invariants made
// reasonable by the stability of the GF-8802/AOCJY1A-derived timing rails.

struct interrupt_integrity_interval_check_t {
  bool     valid = false;
  bool     last_ok = false;
  uint32_t test_count = 0;
  uint32_t ok_count = 0;
  uint32_t bad_count = 0;
  uint32_t skipped_count = 0;

  uint32_t sequence = 0;
  uint32_t gate_cycles = 0;
  bool     pps_interval_valid = false;
  bool     vclock_interval_valid = false;
  uint32_t pps_interval_cycles = 0;
  uint32_t vclock_interval_cycles = 0;
  int32_t  vclock_minus_pps_cycles = 0;
};

struct interrupt_integrity_counter_check_t {
  bool     valid = false;
  bool     last_ok = false;
  bool     last_sample_counted = false;
  uint32_t test_count = 0;
  uint32_t ok_count = 0;
  uint32_t bad_count = 0;
  uint32_t skipped_count = 0;

  // Recovery boundary.  Lifetime bad_count is diagnostic evidence; launch
  // readiness is based on a current clean streak after the lane has locked.
  bool     locked = false;
  uint32_t lock_sequence = 0;
  uint32_t lock_count = 0;
  uint32_t lock_streak_required = 0;
  uint32_t consecutive_ok_count = 0;
  uint32_t prelock_ok_count = 0;
  uint32_t prelock_bad_count = 0;
  uint32_t post_lock_ok_count = 0;
  uint32_t post_lock_bad_count = 0;
  uint32_t first_bad_sequence = 0;
  uint32_t last_bad_sequence = 0;
  uint32_t last_bad_observed_delta_ticks = 0;
  uint32_t last_bad_expected_delta_ticks = 0;
  int32_t  last_bad_observed_minus_expected_ticks = 0;

  uint32_t sequence = 0;
  uint32_t expected_delta_ticks = 0;
  uint32_t observed_delta_ticks = 0;
  int32_t  observed_minus_expected_ticks = 0;
  uint32_t current_counter32 = 0;
  uint32_t previous_counter32 = 0;
};

struct interrupt_integrity_gnss_ns_check_t {
  bool     valid = false;
  bool     computed_valid = false;
  bool     last_ok = false;
  uint32_t test_count = 0;
  uint32_t match_count = 0;       // within gate_ns
  uint32_t exact_match_count = 0; // exactly 0 ns error
  uint32_t mismatch_count = 0;
  uint32_t skipped_count = 0;

  int64_t  gate_ns = 0;
  uint32_t sequence = 0;
  uint32_t dwt_at_edge = 0;
  uint32_t counter32_at_edge = 0;
  int64_t  computed_gnss_ns = -1;
  int64_t  expected_gnss_ns = -1;
  int64_t  error_ns = 0;
  int64_t  anchor_sequence_delta = 0;

  uint32_t anchor_sequence_used = 0;
  uint32_t anchor_age_slots = 0;
  uint32_t anchor_selection_kind = 0;
  uint32_t anchor_dwt_at_edge = 0;
  int64_t  anchor_gnss_ns_at_edge = -1;
  uint32_t anchor_cps = 0;
  uint64_t anchor_ns_delta = 0;
  uint32_t anchor_failure_mask = 0;
};

struct interrupt_integrity_qtimer_cntr_match_check_t {
  bool     valid = false;
  bool     last_ok = false;
  uint32_t test_count = 0;
  uint32_t match_count = 0;       // delta_signed_ticks == expected_offset_ticks
  uint32_t mismatch_count = 0;

  // Lock boundary: startup/pre-grid transients remain in lifetime/prelock
  // accounting, while post_lock_* answers whether the invariant has ever
  // failed after a lane produced a sustained run of clean observations.
  bool     locked = false;
  uint32_t lock_sequence = 0;
  uint32_t lock_count = 0;
  uint32_t lock_streak_required = 0;
  uint32_t consecutive_ok_count = 0;
  uint32_t prelock_match_count = 0;
  uint32_t prelock_mismatch_count = 0;
  uint32_t post_lock_match_count = 0;
  uint32_t post_lock_mismatch_count = 0;
  uint32_t first_mismatch_sequence = 0;
  uint32_t last_mismatch_sequence = 0;
  int32_t  last_mismatch_delta_signed_ticks = 0;
  int32_t  last_mismatch_observed_minus_expected_offset_ticks = 0;

  uint32_t sequence = 0;
  uint32_t target_counter32 = 0;
  uint16_t expected_low16 = 0;
  uint16_t ambient_low16 = 0;
  int32_t  expected_offset_ticks = 0;
  uint32_t delta_mod65536_ticks = 0;
  int32_t  delta_signed_ticks = 0;
  int32_t  observed_minus_expected_offset_ticks = 0;
  uint32_t abs_delta_ticks = 0;
  uint32_t isr_entry_dwt_raw = 0;
};


struct interrupt_integrity_qtimer_dwt_interval_check_t {
  bool     valid = false;
  bool     previous_valid = false;
  bool     ruler_qualified = false;
  uint32_t ruler_wait_count = 0;
  uint32_t first_qualified_sequence = 0;
  uint32_t ruler_qualification_count = 0;
  bool     last_ok = false;
  uint32_t test_count = 0;
  uint32_t match_count = 0;       // |error_cycles| <= gate_cycles
  uint32_t mismatch_count = 0;
  uint32_t skipped_count = 0;
  uint32_t too_short_count = 0;   // observed_cycles < expected_cycles - gate
  uint32_t too_long_count = 0;    // observed_cycles > expected_cycles + gate

  bool     locked = false;
  uint32_t lock_sequence = 0;
  uint32_t lock_count = 0;
  uint32_t lock_streak_required = 0;
  uint32_t consecutive_ok_count = 0;
  uint32_t prelock_match_count = 0;
  uint32_t prelock_mismatch_count = 0;
  uint32_t post_lock_match_count = 0;
  uint32_t post_lock_mismatch_count = 0;

  uint32_t first_mismatch_sequence = 0;
  uint32_t last_mismatch_sequence = 0;
  int32_t  last_mismatch_error_cycles = 0;
  uint32_t last_mismatch_observed_cycles = 0;
  uint32_t last_mismatch_expected_cycles = 0;

  uint32_t sequence = 0;
  uint32_t target_counter32 = 0;
  uint32_t dwt_at_match = 0;

  // Previous accepted match used to form the most recent interval.
  uint32_t previous_sequence = 0;
  uint32_t previous_target_counter32 = 0;
  uint32_t previous_dwt_at_match = 0;

  // Report copy of the previous endpoint used for the most recent interval.
  uint32_t interval_previous_sequence = 0;
  uint32_t interval_previous_target_counter32 = 0;
  uint32_t interval_previous_dwt_at_match = 0;

  uint32_t target_delta_ticks = 0;
  uint32_t observed_cycles = 0;
  uint32_t expected_cycles = 0;
  int32_t  error_cycles = 0;      // observed_cycles - expected_cycles
  uint32_t abs_error_cycles = 0;
  uint32_t gate_cycles = 0;
};

struct interrupt_integrity_qtimer_dwt_match_check_t {
  bool     valid = false;
  uint32_t sequence = 0;
  uint32_t target_counter32 = 0;
  uint32_t dwt_at_match = 0;
  bool     one_second_boundary = false;

  interrupt_integrity_qtimer_dwt_interval_check_t hz1k;
  interrupt_integrity_qtimer_dwt_interval_check_t one_second;
};

struct interrupt_integrity_snapshot_t {
  bool     valid = false;
  uint32_t snapshot_count = 0;

  // VCLOCK selected-edge DWT -> GNSS ns projection must reconstruct the
  // CLOCKS-labeled PPS/VCLOCK GNSS timeline.  The expected value is anchored
  // to the labeled anchor sequence, not to process_interrupt's local sequence
  // zero, because CLOCKS owns the campaign GNSS label epoch.
  interrupt_integrity_gnss_ns_check_t vclock_gnss_ns;

  // Immediate QuadTimer CNTR read after ISR-entry DWT must observe the
  // compare target plus the deterministic hardware/CPU read offset.  This
  // checks compare-service timing/custody without changing the compare-
  // generation gate or publishing policy.
  interrupt_integrity_qtimer_cntr_match_check_t vclock_qtimer_cntr;
  interrupt_integrity_qtimer_cntr_match_check_t ocxo1_qtimer_cntr;
  interrupt_integrity_qtimer_cntr_match_check_t ocxo2_qtimer_cntr;

  // Raw first-instruction DWT intervals between accepted one-second compares.
  // The historical hz1k member remains an ABI shell and is never authored.
  interrupt_integrity_qtimer_dwt_match_check_t vclock_qtimer_dwt;
  interrupt_integrity_qtimer_dwt_match_check_t ocxo1_qtimer_dwt;
  interrupt_integrity_qtimer_dwt_match_check_t ocxo2_qtimer_dwt;

  // VCLOCK selected-edge DWT interval must agree with the physical PPS DWT
  // interval within the configured diagnostic gate.
  interrupt_integrity_interval_check_t vclock_pps_interval;

  // Counter32 lineage: each one-second authored edge must advance by exactly
  // the lane's expected 10 MHz tick count.
  interrupt_integrity_counter_check_t vclock_counter;
  interrupt_integrity_counter_check_t ocxo1_counter;
  interrupt_integrity_counter_check_t ocxo2_counter;
};

bool interrupt_integrity_snapshot(interrupt_integrity_snapshot_t* out);

void interrupt_integrity_note_vclock_pps_interval(uint32_t sequence,
                                                  bool pps_interval_valid,
                                                  uint32_t pps_interval_cycles,
                                                  bool vclock_interval_valid,
                                                  uint32_t vclock_interval_cycles);

void interrupt_integrity_note_counter32(interrupt_subscriber_kind_t kind,
                                        uint32_t sequence,
                                        bool interval_valid,
                                        uint32_t observed_delta_ticks,
                                        uint32_t expected_delta_ticks,
                                        uint32_t current_counter32);

static constexpr int32_t VCLOCK_EPOCH_TICK_OFFSET = -2;

struct pps_t {
  uint32_t sequence          = 0;

  uint32_t dwt_at_edge       = 0;

  uint32_t counter32_at_edge = 0;
  uint16_t ch3_at_edge       = 0;
};

struct pps_vclock_t {
  uint32_t sequence          = 0;

  uint32_t dwt_at_edge       = 0;

  uint32_t counter32_at_edge = 0;
  uint16_t ch3_at_edge       = 0;

  int64_t  gnss_ns_at_edge   = -1;
};

// PPS/VCLOCK edge authority courtroom.  process_interrupt publishes the
// selected VCLOCK edge's observed QTimer DWT coordinate so VCLOCK and OCXO
// subscriber intervals share one measured-edge species. The physical PPS GPIO
// edge plus the learned PPS->VCLOCK lower-phase estimate remain diagnostic
// witnesses.
static constexpr uint32_t PPS_VCLOCK_EDGE_DECISION_NONE = 0;
static constexpr uint32_t PPS_VCLOCK_EDGE_DECISION_LOWER_LAWFUL = 1;
static constexpr uint32_t PPS_VCLOCK_EDGE_DECISION_PREDICTION_FALLBACK = 2;
static constexpr uint32_t PPS_VCLOCK_EDGE_DECISION_PPS_PHASE_FALLBACK = 3;
static constexpr uint32_t PPS_VCLOCK_EDGE_DECISION_OBSERVED_FALLBACK = 4;

static constexpr uint32_t PPS_VCLOCK_EDGE_INVALID_NONE = 0;
static constexpr uint32_t PPS_VCLOCK_EDGE_INVALID_NO_PPS = 1u << 0;
static constexpr uint32_t PPS_VCLOCK_EDGE_INVALID_NO_OBSERVED = 1u << 1;
static constexpr uint32_t PPS_VCLOCK_EDGE_INVALID_NO_PREDICTION = 1u << 2;
static constexpr uint32_t PPS_VCLOCK_EDGE_INVALID_NO_PHASE = 1u << 3;
static constexpr uint32_t PPS_VCLOCK_EDGE_INVALID_AGREEMENT = 1u << 4;
static constexpr uint32_t PPS_VCLOCK_EDGE_INVALID_OBSERVED_EARLY = 1u << 5;

struct pps_vclock_edge_authority_t {
  bool     valid = false;
  uint32_t sequence = 0;
  uint32_t update_count = 0;
  uint32_t reject_count = 0;

  uint32_t authority_dwt_at_edge = 0;       // published observed VCLOCK DWT
  uint32_t pps_dwt_at_edge = 0;
  uint32_t vclock_observed_dwt_at_edge = 0; // raw observed witness / authority
  uint32_t vclock_predicted_dwt_at_edge = 0;
  uint32_t pps_projected_vclock_dwt_at_edge = 0; // PPS+learned-phase witness

  bool     observed_phase_valid = false;
  bool     learned_phase_valid = false;
  uint32_t observed_phase_cycles = 0;
  uint32_t learned_phase_cycles = 0;

  uint32_t gate_cycles = 0;
  uint32_t agreement_span_cycles = 0;
  uint32_t decision = PPS_VCLOCK_EDGE_DECISION_NONE;
  uint32_t invalid_mask = PPS_VCLOCK_EDGE_INVALID_NONE;

  int32_t  authority_minus_pps_cycles = 0;
  int32_t  authority_minus_vclock_observed_cycles = 0;
  int32_t  authority_minus_prediction_cycles = 0;
  int32_t  prediction_minus_pps_projected_cycles = 0;
  int32_t  pps_projected_minus_observed_cycles = 0;
  int32_t  observed_minus_prediction_cycles = 0;

  uint32_t counter32_at_edge = 0;
  uint16_t ch3_at_edge = 0;
  uint32_t dwt_cycles_per_second = 0;
};

struct pps_vclock_phase_estimate_t {
  bool     valid = false;

  uint32_t lattice_dwt_at_edge = 0;
  uint32_t estimated_dwt_at_edge = 0;
  int32_t  correction_cycles = 0;

  uint32_t phase_mod_scaled_cycles = 0;
  uint32_t tick_scaled_cycles = 0;
  uint32_t scale = 0;
  uint32_t dwt_cycles_per_second = 0;

  uint32_t pps_sequence = 0;
  uint32_t pvc_sequence = 0;
  uint32_t pps_dwt_at_edge = 0;
  uint32_t pps_counter32_at_edge = 0;
  uint32_t pvc_counter32_at_edge = 0;
};

struct pps_edge_snapshot_t {
  bool     snapshot_ok       = false;
  uint32_t sequence          = 0;

  uint32_t dwt_at_edge       = 0;
  uint32_t dwt_raw_at_edge   = 0;   // legacy alias; carries pvc.dwt_at_edge
  uint32_t counter32_at_edge = 0;
  uint16_t ch3_at_edge       = 0;
  int64_t  gnss_ns_at_edge   = -1;

  uint32_t physical_pps_dwt_raw_at_edge        = 0;   // carries pps.dwt_at_edge
  uint32_t physical_pps_dwt_normalized_at_edge = 0;   // carries pps.dwt_at_edge
  uint32_t physical_pps_counter32_at_read      = 0;
  uint16_t physical_pps_ch3_at_read            = 0;

  // Lossless physical-PPS first-instruction testimony.  The legacy SpinIdle
  // aliases and verdict below mirror this object for compatibility.
  interrupt_arrival_forensics_t physical_pps_arrival{};

  bool     spinidle_shadow_valid = false;
  uint32_t spinidle_shadow_dwt = 0;
  uint32_t spinidle_shadow_to_isr_entry_cycles = 0;
  uint32_t spinidle_shadow_valid_threshold_cycles = 0;
  interrupt_delay_forensics_t interrupt_delay{};

  uint32_t vclock_epoch_counter32              = 0;
  uint16_t vclock_epoch_ch3                    = 0;
  uint32_t vclock_epoch_ticks_after_pps        = 0;
  int32_t  vclock_epoch_counter32_offset_ticks = 0;
  int32_t  vclock_epoch_dwt_offset_cycles      = 0;
  bool     vclock_epoch_selected               = false;

  // PPS/VCLOCK edge authority courtroom copied from process_interrupt.
  pps_vclock_edge_authority_t vclock_edge_authority{};
};

struct interrupt_epoch_capture_t {
  bool     snapshot_ok = false;
  bool     valid = false;
  uint32_t sequence = 0;

  uint32_t capture_dwt_start_raw = 0;
  uint32_t capture_dwt_after_vclock_raw = 0;
  uint32_t capture_dwt_end_raw = 0;
  uint32_t capture_window_cycles = 0;
  uint32_t vclock_read_offset_cycles = 0;

  uint32_t vclock_dwt_at_edge = 0;

  bool     vclock_capture_valid = false;
  bool     ocxo1_capture_valid = false;
  bool     ocxo2_capture_valid = false;
  bool     all_lanes_capture_valid = false;

  uint16_t vclock_hardware16_observed = 0;
  uint16_t vclock_hardware16_selected = 0;
  uint16_t ocxo1_hardware16 = 0;
  uint16_t ocxo2_hardware16 = 0;

  uint32_t vclock_counter32 = 0;
  uint32_t ocxo1_counter32 = 0;
  uint32_t ocxo2_counter32 = 0;
};

// Boolean return means a coherent copy was acquired; out->valid describes
// whether that copy contains a completed epoch capture.
bool interrupt_last_epoch_capture(interrupt_epoch_capture_t* out);

void interrupt_ocxo_logical_grid_epoch(uint32_t ocxo1_epoch_counter32,
                                       uint32_t ocxo2_epoch_counter32);

struct interrupt_pps_edge_heartbeat_t {
  uint32_t edge_count = 0;
  uint32_t last_dwt = 0;       // pps_vclock.dwt_at_edge of most recent edge
  int64_t  last_gnss_ns = -1;  // pps_vclock.gnss_ns_at_edge of most recent edge
  uint32_t gpio_irq_count = 0;
  uint32_t gpio_miss_count = 0;
};

interrupt_pps_edge_heartbeat_t interrupt_pps_edge_heartbeat(void);

// ============================================================================
// High-rate photodiode edge subscription
// ============================================================================
//
// The PD200T comparator is not an ordinary foreground subscriber.  The physical
// pin-34 GPIO ISR captures the immutable first-instruction DWT/arrival testimony,
// then release-publishes accepted edges to a bounded raw SPSC ring. Foreground
// copies each packet before releasing its slot and invokes the PHOTODIODE
// callback synchronously. Optical callbacks never run at interrupt priority;
// CLOCKS capture/continuation may preempt them. process_interrupt owns the
// physical interrupt and capture coordinate; process_photons owns optical races.
//
// dwt_at_edge is the latency-adjusted physical-edge coordinate.  Until the
// PD200T GPIO path has its own measured floor calibration, the correction is
// zero; isr_entry_dwt_raw is always preserved so later calibration cannot erase
// the original observation.
enum class fall_witness_t : uint8_t { NONE, MASKED, REARM, PEER, HIGH_PIN, PENDING, BUDGET };

#include "photons_forensics.h"
extern volatile bool photodiode_forensics_enabled;
pf::Range photodiode_foreground_record_range();
struct interrupt_photodiode_edge_t {
  pf::Frame saved[2]{};
  // Foreground-only copy from the existing rising packet. Meaningful
  // only with Frame::PEER. Neither the ISR nor the raw ring changes.
  uint32_t rise_peer_gap = 0;
  bool rise_pending_at_peer_entry = false;
  bool fresh_spin = false;
  bool during_launch = false;
  bool spin_shadow = false;
  bool lower_active = false;
  fall_witness_t fall = fall_witness_t::NONE;
  interrupt_delay_cause_t fall_peer = interrupt_delay_cause_t::NONE;
  nor14_tail_t tail{};
  uint32_t sequence = 0;
  uint32_t dwt_at_edge = 0;
  uint32_t isr_entry_dwt_raw = 0;
  int32_t  isr_entry_to_edge_correction_cycles = 0;
  uint32_t pps_sequence = 0;

  // Entry-delay testimony for this exact optical endpoint.  A delayed edge is
  // never repaired here; PHOTONS may exclude the corresponding race instead.
  interrupt_delay_forensics_t interrupt_delay{};
};

struct interrupt_photodiode_diag_t {
  bool subscribed = false;
  bool active = false;

  interrupt_subscriber_kind_t kind =
      interrupt_subscriber_kind_t::PHOTODIODE;
  interrupt_provider_kind_t provider =
      interrupt_provider_kind_t::GPIO2;
  interrupt_lane_t lane =
      interrupt_lane_t::GPIO_PHOTODIODE_EDGE;

  uint32_t start_count = 0;
  uint32_t stop_count = 0;
  uint32_t irq_count = 0; // Retain the leading-edge population for existing reports.
  uint32_t fall_irq_count = 0;
  uint32_t fall_missing_count = 0;
  uint32_t fall_delayed_count = 0;
  uint32_t last_fall_entry_dwt_raw = 0;
  uint32_t callback_count = 0;
  uint32_t callback_missing_count = 0;
  uint32_t inactive_edge_count = 0;

  // ISR-owned boot-lifetime edge counts. SPURIOUS is exactly the sum of EARLY,
  // DUPLICATE (in-window after a winner), LATE, and UNARMED (no launch window).
  // These describe observed ISR timestamps, not a diagnosis of electrical noise.
  // Rejected edges never occupy raw queue slots. Snapshot all 64-bit values
  // together through interrupt_photodiode_snapshot(), never by live reference.
  uint64_t spurious_count = 0;
  uint64_t spurious_early_count = 0;
  uint64_t spurious_duplicate_count = 0;
  uint64_t spurious_late_count = 0;
  uint64_t spurious_unarmed_count = 0;

  uint32_t source_pin = 0;
  uint32_t last_sequence = 0;
  uint32_t last_pps_sequence = 0;
  uint32_t last_isr_entry_dwt_raw = 0;
  uint32_t last_dwt_at_edge = 0;
  int32_t  isr_entry_to_edge_correction_cycles = 0;

  bool previous_edge_valid = false;
  uint32_t last_interval_cycles = 0;
  uint32_t min_interval_cycles = 0;
  uint32_t max_interval_cycles = 0;

  uint32_t last_callback_wall_cycles = 0;
  uint32_t min_callback_wall_cycles = 0;
  uint32_t max_callback_wall_cycles = 0;

  uint32_t last_isr_entry_basepri = 0;
  uint32_t last_isr_entry_primask = 0;
  uint32_t last_isr_entry_ipsr = 0;

  // Priority-0 entry-delay testimony. PPS, OCXO and QTimer1 capture
  // can serialize detector entry. Follow-on and continuation can be preempted.
  bool last_entry_delay_valid = false;
  interrupt_delay_verdict_t last_entry_delay_verdict =
      interrupt_delay_verdict_t::UNKNOWN;
  interrupt_delay_cause_t last_entry_delayed_by =
      interrupt_delay_cause_t::NONE;
  bool last_entry_delay_cycles_valid = false;
  uint32_t last_entry_delay_cycles = 0;
  uint32_t last_entry_delay_uncertainty_cycles = 0;
  uint32_t delayed_entry_count = 0;
  uint32_t delayed_by_qtimer1_count = 0;
  uint32_t delayed_by_ocxo1_count = 0;
  uint32_t delayed_by_ocxo2_count = 0;
  uint32_t delayed_by_pps_count = 0;
  uint32_t delayed_by_continuation_count = 0;
  uint32_t delayed_by_unknown_count = 0;

  // Post-entry preemption is distinct from endpoint delay. With all capture
  // sources at priority 0 this retained compatibility count remains zero.
  uint32_t preempted_after_entry_count = 0;
  uint32_t last_isr_wall_cycles = 0;
  uint32_t max_isr_wall_cycles = 0;

  // Physical targets still pending at detector exit, excluding active targets
  // the detector merely preempted. Quiet scheduling should prevent PPS/OCXO
  // collisions; retain direct evidence when the prediction margin was exceeded.
  uint32_t blocker_trace_count = 0;
  uint32_t blocked_qtimer1_count = 0;
  uint32_t blocked_ocxo1_count = 0;
  uint32_t blocked_ocxo2_count = 0;
  uint32_t blocked_pps_count = 0;
  uint32_t last_blocker_wall_cycles = 0;
  uint32_t max_blocker_wall_cycles = 0;
  uint32_t last_qtimer_pending_at_entry_mask = 0;
  uint32_t last_qtimer_pending_at_exit_mask = 0;
};

// Both arguments are foreground-owned values stable until this call returns.
// Diagnostics are a coherent delivery-time snapshot, not a live ISR reference
// or a reconstruction of every counter at the earlier physical capture time.
// The snapshot guard is released before callback entry. Do not retain references.
using interrupt_photodiode_edge_fn =
    void (*)(const interrupt_photodiode_edge_t& edge,
             const interrupt_photodiode_diag_t& diag,
             void* user_data);

struct interrupt_photodiode_subscription_t {
  interrupt_photodiode_edge_fn on_edge = nullptr;
  void* user_data = nullptr;
};

bool interrupt_photodiode_subscribe(
    const interrupt_photodiode_subscription_t& subscription);
void interrupt_photodiode_unsubscribe(void);

// Copies capture/foreground diagnostics with only the detector IRQ excluded.
// Restores its prior enable state; PPS/OCXO capture remains enabled throughout.
bool interrupt_photodiode_snapshot(interrupt_photodiode_diag_t* out);

// Authoritative ambient level for the remapped detector pin.  Pin 34 is moved
// from Arduino's fast GPIO7[29] alias to ordinary GPIO2[29], so callers must not
// assume the stock digitalRead(34) metadata follows that runtime remap.
bool interrupt_photodiode_level_high(void);

// Subscriber callbacks run synchronously in foreground, never at Priority 32.
// Drain only the raw records present at entry; new arrivals wait for the next
// service pass. May be called by a serialized foreground acquisition/fragment
// transaction. Recursive service or service from an ISR traps.
void interrupt_photodiode_service_pending(void);

// Paired foreground acquisition boundary. Begin disables ONLY the detector IRQ,
// drains captured records against the old launch, and clears uncaptured GPIO
// pending state, and withdraws the preceding capture permit. No captured record
// is discarded. For a launch, capture_begin re-enables the IRQ BEFORE MOD HIGH;
// one raw timestamp may queue before the launch record/window is complete. Publish
// and arm that window before end allows foreground delivery. STOP can omit
// capture_begin/arm. End enables NVIC but never reopens the GPIO source gate;
// only capture_begin opens it. No foreground service may run between
// capture_begin and end. Masked pending status is cleared at the next launch.
// CLOCKS and Priority 32 remain enabled. Nested/unpaired boundaries trap.
void interrupt_photodiode_boundary_begin(void);
void interrupt_photodiode_boundary_capture_begin(bool observe_tail = false);
// Only between boundary_begin/end on an isolated probe. No capture permit.
uint32_t interrupt_photodiode_scope_enter(void);
void interrupt_photodiode_scope_leave(uint32_t saved);
void interrupt_photodiode_boundary_end(void);

// One candidate per launch, admitted in foreground AFTER raw capture. Foreground
// may arm only inside the existing detector boundary, after old packets drain.
// Bounds are inclusive elapsed DWT cycles: 0 < minimum <= maximum < 2^31.
// Foreground alone owns the launch/window and acknowledges a consumed permit.
// The ISR never reads partially assembled launch state. A cadence QFI rise
// reserves the packet for exactly one falling IRQ. Missing/late falls preserve
// that same raw rise. Other launches close the gate after the first rise.
// EARLY (including prelaunch) or LATE rejects that shot; an in-window first
// edge consumes the permit. No second edge is selected to replace a rejection.
// Extra edges while masked are not individually counted as SPURIOUS. Existing
// reason fields describe captured edges only. Timing rejection never rewrites
// science. The queue overflow integrity trap remains, but ordinary input bursts
// cannot fill the queue: every rearm requires draining the preceding capture.
static constexpr const char* INTERRUPT_PHOTODIODE_CAPTURE_POLICY =
    "FIRST_RISE_OPTIONAL_FALL_IRQ_V2";
// The pre-write sample brackets MOD HIGH with the original launch timestamp.
// It is a launch-quality witness, not a corrected optical launch coordinate.
// The provisional budget admits the observed three-cycle normal bracket with
// margin. It is not an optical timing precision or an ISR-duration estimate.
static constexpr uint32_t INTERRUPT_PHOTODIODE_LAUNCH_BRACKET_MAX_CYCLES = 8U;

enum class interrupt_photodiode_launch_kind_t : uint8_t {
  CADENCE,
  WAVE,
  PULSE,
};

// Foreground only, after boundary_begin drains and withdraws the shot.
bool interrupt_photodiode_early_miss(uint32_t launch_dwt, int32_t& rise,
                                      nor14_tail_t& tail);

void interrupt_photodiode_arm_window(uint32_t launch_dwt,
                                     uint32_t minimum_cycles,
                                     uint32_t maximum_cycles,
                                     uint32_t before_mod_high_dwt,
                                     interrupt_photodiode_launch_kind_t launch_kind);

static constexpr uint32_t INTERRUPT_PHOTONS_QUIET_GUARD_NS = 5000U;
static constexpr uint32_t INTERRUPT_PHOTONS_QUIET_LAUNCH_BUDGET_NS = 1000U;

// Foreground cadence transaction. Enter holds P32 continuation so the selected
// CH0 target and hardware-counter mapping stay coherent; P0 capture and P16 follow-on can run.
// The quiet check tightens to BASEPRI 16 before admitting a physical launch.
// After receive arming, allow_qtimer1 restores P16 during shot bookkeeping.
// Exit restores the original mask on every admission or rejection path.
uint32_t interrupt_photons_launch_guard_enter(void);
void interrupt_photons_launch_guard_allow_qtimer1(uint32_t prior_basepri);
void interrupt_photons_launch_guard_exit(uint32_t prior_basepri);

// PPS, OCXOs and selected CH0 seconds protect the entire acquisition.
// Other CH0 and TimePop compares protect the optical interval only. A
// nonzero wait requires a fresh foreground decision with all guards live.
photons_launch_plan_t interrupt_photons_launch_plan(
    uint32_t acquisition_cycles, uint32_t optical_cycles);

// Compatibility/synthetic custody boundary.  The installed physical pin-34 path
// is GPIO2[29] on IRQ_GPIO2_16_31 at Priority 0 and enters through its dedicated
// ISR, which queues immutable raw entry evidence for foreground classification.
// Direct callers queue only first-instruction DWT and therefore carry UNKNOWN
// delay ancestry; this function never rereads DWT as event identity.
void process_interrupt_photodiode_gpio_irq(uint32_t isr_entry_dwt_raw);

// event and diag are members of one immutable foreground-owned SPSC read slot.
// They remain valid only for the synchronous duration of the callback. Consumers
// must copy any fact they intend to retain; no producer-owned runtime pointer is
// exposed through this ABI.
using interrupt_subscriber_event_fn =
    void (*)(const interrupt_event_t& event,
             const interrupt_capture_diag_t* diag,
             void* user_data);

struct interrupt_subscription_t {
  interrupt_subscriber_kind_t  kind     = interrupt_subscriber_kind_t::NONE;
  interrupt_subscriber_event_fn on_event = nullptr;
  void*                         user_data = nullptr;
};

using pps_edge_dispatch_fn = void (*)(const pps_edge_snapshot_t& snap);

// Earliest boot electrical-safety boundary.  Call before TimePop or interrupt
// hardware initialization.  It establishes inactive levels for outputs whose
// reset/input state can otherwise permit hardware activity that crowds out
// later initialization.  The active-HIGH DRV200 modulation path is preloaded
// LOW before output drive is enabled.  This is temporary boot custody; subsystem
// runtime ownership begins later.
void process_interrupt_init_safe_outputs(void);

void process_interrupt_init_hardware(void);
void process_interrupt_init(void);
void process_interrupt_enable_irqs(void);
void process_interrupt_register(void);

bool interrupt_subscribe(const interrupt_subscription_t& sub);
bool interrupt_start(interrupt_subscriber_kind_t kind);

// Idempotent recovery service assertion.  Unlike interrupt_start(), this leaves
// healthy subscriber, VCLOCK-anchor, one-second compare, and publication
// custody untouched.  It performs a narrow restart only when the requested
// runtime or lane-local compare service is actually inactive.
bool interrupt_ensure_service(interrupt_subscriber_kind_t kind);

// Shared START/ZERO/RECOVER physical-grid rephase custody.
//
// prepare() quiesces both OCXO lanes before either replacement grid is
// installed.  It clears capture/deferred/delay custody and disables active
// compares, but preserves each synthetic logical clock and its installed zero.
//
// install_lane() is called by CLOCKS/Alpha at the TimePop-authored physical
// installation instant.  NEW_LOGICAL_EPOCH maps the supplied logical counter
// coordinate onto the live hardware counter.  PRESERVE_LOGICAL_EPOCH advances
// the existing logical clock to the live hardware coordinate.  Both modes
// author the next one-second target from that instant and restart the lane.
enum class interrupt_ocxo_grid_rephase_mode_t : uint8_t {
  NEW_LOGICAL_EPOCH      = 0,
  PRESERVE_LOGICAL_EPOCH = 1,
};

bool interrupt_ocxo_grid_rephase_prepare(void);
bool interrupt_ocxo_grid_rephase_install_lane(
    interrupt_subscriber_kind_t kind,
    interrupt_ocxo_grid_rephase_mode_t mode,
    uint32_t logical_counter32);

// Compatibility wrapper for older callers.  New lifecycle code must use the
// two-stage shared rephase API above.
bool interrupt_recover_rebootstrap_ocxo_service(
    interrupt_subscriber_kind_t kind);

bool interrupt_stop(interrupt_subscriber_kind_t kind);

void interrupt_request_pps_rebootstrap(void);
bool interrupt_pps_rebootstrap_pending(void);

void interrupt_pps_edge_register_dispatch(pps_edge_dispatch_fn fn);

// Boolean return means the shared PPS/VCLOCK store was copied coherently.
bool interrupt_last_pps_vclock(pps_vclock_t* out);

void interrupt_pps_vclock_label_anchor(uint32_t sequence,
                                       uint32_t counter32_at_edge,
                                       uint64_t gnss_ns_at_edge,
                                       uint32_t dwt_cycles_per_second);

// CLOCKS/Beta brackets the private START prologue with this launch-acquisition
// window. While active, process_interrupt may pass non-poisonous DWT
// publication facts to Alpha so OCXO public-origin/projection evidence can
// form, but it still quarantines impossible source/DWT facts. Once PPS1 is
// released, Beta ends the window and the publication court returns to strict
// campaign law.
void interrupt_dwt_publication_launch_acquisition_begin(void);
void interrupt_dwt_publication_launch_acquisition_end(void);
bool interrupt_dwt_publication_launch_acquisition_active(void);

bool interrupt_last_pps_vclock_phase_estimate(
    pps_vclock_phase_estimate_t* out);

// Boolean return means the shared PPS/VCLOCK store was copied coherently.
bool interrupt_last_pps_edge(pps_edge_snapshot_t* out);

using interrupt_pps_entry_latency_handler_fn =
    void (*)(uint32_t sequence, uint32_t isr_entry_dwt_raw);

void interrupt_register_pps_entry_latency_handler(
    interrupt_pps_entry_latency_handler_fn cb);

struct interrupt_qtimer1_ch1_compare_event_t {
  uint32_t sequence = 0;
  uint32_t target_counter32 = 0;
  uint32_t counter32_at_event = 0;
  int32_t  counter32_residual_ticks = 0;

  uint32_t isr_entry_dwt_raw = 0;

  uint32_t dwt_at_event = 0;
  int64_t  gnss_ns_at_event = -1;
};

using interrupt_qtimer1_ch1_handler_fn =
    void (*)(const interrupt_qtimer1_ch1_compare_event_t& event);

void interrupt_register_qtimer1_ch1_handler(interrupt_qtimer1_ch1_handler_fn cb);
bool interrupt_qtimer1_ch1_arm_compare(uint32_t target_counter32);
void interrupt_qtimer1_ch1_disable_compare(void);

uint16_t interrupt_qtimer1_ch1_counter_now(void);
uint16_t interrupt_qtimer1_ch1_comp1_now(void);
uint16_t interrupt_qtimer1_ch1_csctrl_now(void);

// Same guarded foreground observation as interrupt_qtimer1_counter32_now().
uint32_t interrupt_vclock_counter32_observe_ambient(void);

// Request the next TimePop CH2 deadline.  process_interrupt separates requested,
// deferred, and physically armed identities.  The shared QTimer1 vector captures
// at P0 before handing the event to P16. A CH2 flag requires TCF1EN,
// software arm custody, matching COMP1 and no outstanding fire.
void     interrupt_qtimer1_ch2_arm_compare(uint32_t target_counter32);

// TimePop's separate short-deadline action. Hardware and ISR custody stay here.
// Foreground API contracts and result types are declared in timepop.h.
bool interrupt_timepop_action_sample(uint32_t& counter, uint32_t& midpoint_dwt);
bool interrupt_timepop_action_arm_write(uint32_t counter, int64_t target_gnss_ns,
                                        uint32_t rounding, volatile uint32_t& dest,
                                        uint32_t value);
bool interrupt_timepop_action_arm_dwt(uint32_t target_dwt,
                                     uint32_t max_lateness_cycles,
                                     timepop_action_callback_t callback,
                                     void* user_data, int64_t target_gnss_ns);
bool interrupt_timepop_action_cancel(void);
bool interrupt_timepop_action_take(timepop_action_result_t* out);
void interrupt_timepop_action_snapshot(timepop_action_snapshot_t* out);

struct interrupt_clock_snapshot_t {
  uint16_t hardware16 = 0;
  uint32_t counter32 = 0;
  uint64_t ns64 = 0;
};

bool interrupt_clock_snapshot(interrupt_subscriber_kind_t kind,
                              interrupt_clock_snapshot_t* out);

uint32_t interrupt_clock32_from_ns(uint64_t ns);
bool     interrupt_clock32_zero_from_ns(interrupt_subscriber_kind_t kind,
                                        uint64_t ns);
// VCLOCK compatibility request: foreground is the sole producer; continuation
// consumes the immutable value at a heartbeat. A second request before that
// handoff completes is an integrity violation. OCXO calls remain compatibility
// no-ops; their epochs use the explicit grid-rephase transaction instead.
bool     interrupt_clock32_request_zero_from_ns(interrupt_subscriber_kind_t kind,
                                                uint64_t ns);

uint16_t interrupt_qtimer1_ch2_counter_now(void);
uint16_t interrupt_qtimer1_ch2_comp1_now(void);
uint16_t interrupt_qtimer1_ch2_csctrl_now(void);

void process_interrupt_gpio6789_irq  (uint32_t isr_entry_dwt_raw);

uint16_t interrupt_qtimer2_ch0_counter_now(void);
uint16_t interrupt_qtimer3_ch0_counter_now(void);
uint16_t interrupt_qtimer3_ch3_counter_now(void);
// Foreground observation: sample hardware and project from the current anchor
// under the Priority-0-preserving guard, restoring the caller's prior mask.
// This does not grant a higher-priority ISR permission to read an interrupted
// continuation writer's partly updated anchor; capture ISRs retain raw facts.
uint32_t interrupt_qtimer1_counter32_now (void);

uint32_t interrupt_dynamic_cps(void);

const char* interrupt_subscriber_kind_str(interrupt_subscriber_kind_t kind);
const char* interrupt_provider_kind_str  (interrupt_provider_kind_t   provider);
const char* interrupt_lane_str           (interrupt_lane_t            lane);
const char* interrupt_delay_verdict_str  (interrupt_delay_verdict_t verdict);
const char* interrupt_delay_cause_str    (interrupt_delay_cause_t cause);
const char* interrupt_execution_source_str(
    interrupt_execution_source_t source);
const char* interrupt_delay_confidence_str(
    interrupt_delay_confidence_t confidence);