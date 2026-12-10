#include "integer_only.h"
// ============================================================================
// process.cpp — ZPNet Process Framework
// ============================================================================
//
// Process registry:
//   • command handlers only
//   • formal pub/sub topology is owned statically by process_pubsub
//
// Instrumentation:
//   • RPC command pipeline is fully counted
//   • process_get_rpc_info() provides snapshot for PROCESS_INFO report
//
// ============================================================================

#include "process.h"
#include "transport.h"
#include "process_pubsub.h"

#include <Arduino.h>
#include <string.h>

// ============================================================================
// Configuration
// ============================================================================

static constexpr size_t MAX_PROCESSES = 30;

// ============================================================================
// Registry Entry
// ============================================================================

typedef struct {
    const char*             id;
    const process_vtable_t* vtable;
} process_entry_t;

// ============================================================================
// Registry State (commands only)
// ============================================================================

static process_entry_t registry[MAX_PROCESSES];
static size_t registry_count = 0;

// ============================================================================
// RPC Pipeline Counters
// ============================================================================

static volatile uint32_t rpc_received              = 0;
static volatile uint32_t rpc_routed                = 0;
static volatile uint32_t rpc_handler_invoked       = 0;
static volatile uint32_t rpc_handler_completed     = 0;
static volatile uint32_t rpc_response_sent         = 0;
static volatile uint32_t rpc_error_missing_fields  = 0;
static volatile uint32_t rpc_error_unknown_subsys  = 0;
static volatile uint32_t rpc_error_unknown_command = 0;
static volatile uint32_t rpc_error_response_sent   = 0;

static volatile uint32_t ps_dispatched             = 0;

// ============================================================================
// Helpers
// ============================================================================

static process_entry_t* find_process(const char* process_id) {
    if (!process_id) return nullptr;

    for (size_t i = 0; i < registry_count; i++) {
        if (strcmp(registry[i].id, process_id) == 0) {
            return &registry[i];
        }
    }
    return nullptr;
}

static const process_command_entry_t*
find_command(const process_vtable_t* vtable, const char* name) {
    if (!vtable || !vtable->commands || !name) return nullptr;

    for (const process_command_entry_t* e = vtable->commands;
         e->name;
         ++e) {
        if (strcmp(e->name, name) == 0) {
            return e;
        }
    }

    return nullptr;
}

static bool parse_positive_decimal_u64(const char* text, uint64_t& value) {
    if (!text || !*text) return false;
    value = 0ULL;
    for (const char* p = text; *p; ++p) {
        if (*p < '0' || *p > '9') return false;
        const uint64_t digit = (uint64_t)(*p - '0');
        if (value > (UINT64_MAX - digit) / 10ULL) return false;
        value = value * 10ULL + digit;
    }
    return value != 0ULL;
}

// ============================================================================
// Canonical helpers
// ============================================================================

Payload ok_payload() {
    Payload p;
    p.add("status", "ok");
    return p;
}

static Payload make_error_payload(const char* msg) {
    Payload p;
    p.add("error", msg ? msg : "unknown error");
    return p;
}

static bool copy_request_metadata_into_response(const Payload& request,
                                                Payload& response,
                                                uint32_t* out_req_id = nullptr,
                                                uint64_t* out_req_ts_ms = nullptr) {
    uint32_t req_id = 0U;
    if (!request.tryGetUInt("req_id", req_id) || req_id == 0U) {
        return false;
    }

    uint64_t req_ts_ms = 0ULL;
    if (!request.tryGetUInt64("req_ts_ms", req_ts_ms)) {
        return false;
    }

    // Request identity is a protocol invariant. Never manufacture a fallback
    // identity (especially req_id=0) from malformed input. Payload construction
    // is itself infallible from the client point of view: if either add() cannot
    // complete, Payload publishes its fatal WATCHDOG_ANOMALY and does not return.
    response.add("req_id", req_id);
    response.add("req_ts_ms", req_ts_ms);
    if (out_req_id) *out_req_id = req_id;
    if (out_req_ts_ms) *out_req_ts_ms = req_ts_ms;

    return true;
}

static void send_overflow_response(const Payload& request) {
    Payload response;
    (void)copy_request_metadata_into_response(request, response);
    response.add("success", false);
    response.add("message", "OVERFLOW");
    response.add_object("payload", make_error_payload("payload_overflow"));
    transport_send(TRAFFIC_REQUEST_RESPONSE, response);
    rpc_error_response_sent++;
}

static bool response_serializes(const Payload& response) {
    if (response.empty()) {
        return true;
    }

    // Payload already owns an allocation-free exact-size court.  Do not create
    // a temporary Arduino String merely to ask whether the response serializes;
    // that would introduce an unowned newlib allocation beside Payload/transport.
    const size_t json_len = response.json_size();
    if (json_len == 0U || json_len == 2U) {
        return false;
    }

    return json_len <= TRANSPORT_MAX_MESSAGE;
}

static void send_response_or_overflow(const Payload& request, const Payload& response) {
    if (!response_serializes(response)) {
        send_overflow_response(request);
        return;
    }

    transport_send(TRAFFIC_REQUEST_RESPONSE, response);
}

// ============================================================================
// Lifecycle
// ============================================================================

void process_init(void) {
    registry_count = 0;
}

// ============================================================================
// Registration (commands + handler capability only)
// ============================================================================

bool process_register(
    const char*             process_id,
    const process_vtable_t* vtable
) {
    if (!process_id || !vtable || !vtable->process_id) {
        return false;
    }

    if (strcmp(process_id, vtable->process_id) != 0) {
        return false;
    }

    if (registry_count >= MAX_PROCESSES) {
        return false;
    }

    if (find_process(process_id)) {
        return false;
    }

    registry[registry_count].id     = process_id;
    registry[registry_count].vtable = vtable;
    registry_count++;

    return true;
}

// ============================================================================
// Registry Introspection (READ-ONLY)
// ============================================================================

size_t process_get_count(void) {
    return registry_count;
}

const char* process_get_name(size_t idx) {
    if (idx >= registry_count) return nullptr;
    return registry[idx].id;
}

const process_vtable_t* process_get_vtable(size_t idx) {
    if (idx >= registry_count) return nullptr;
    return registry[idx].vtable;
}

const process_vtable_t* process_get_vtable_by_name(const char* name) {
    if (!name) return nullptr;

    for (size_t i = 0; i < registry_count; i++) {
        if (strcmp(registry[i].id, name) == 0) {
            return registry[i].vtable;
        }
    }
    return nullptr;
}

// ============================================================================
// REQUEST / RESPONSE Command Processor (INSTRUMENTED)
// ============================================================================

// RPC dispatch runs in foreground; reserve ITCM for timing-sensitive work.
FLASHMEM void process_command(const Payload& request) {

    rpc_received++;

    uint32_t req_id = 0U;
    uint64_t req_ts_ms = 0ULL;
    Payload response;
    if (!copy_request_metadata_into_response(
            request, response, &req_id, &req_ts_ms)) {
        // Defenseless protocol boundary: malformed request identity is itself
        // the failure. Do not invoke a subsystem handler and do not synthesize
        // req_id=0. The Pi will log the identity-less response immediately.
        response.clear();
        response.add("success", false);
        response.add("message", "RPC_METADATA_INVALID");
        response.add_object("payload",
                            make_error_payload("invalid request metadata"));
        transport_send(TRAFFIC_REQUEST_RESPONSE, response);
        rpc_error_response_sent++;
        return;
    }

    const char* subsystem_c = request.getString("subsystem");
    const char* command_c   = request.getString("command");

    // ---- Error path: missing routing fields ----

    if (!subsystem_c || !command_c) {
        rpc_error_missing_fields++;
        response.add("success", false);
        response.add("message", "BAD");
        response.add_object("payload",
                            make_error_payload("missing routing fields"));
        send_response_or_overflow(request, response);
        return;
    }

    // ---- Error path: unknown subsystem ----

    process_entry_t* proc = find_process(subsystem_c);
    if (!proc) {
        rpc_error_unknown_subsys++;
        response.add("success", false);
        response.add("message", "BAD");
        response.add_object("payload",
                            make_error_payload("unknown subsystem"));
        send_response_or_overflow(request, response);
        return;
    }

    // PHOTONS alone admits the operator shorthand `tc photons laps=N`.
    // Normalize the command token here; the ordinary LAPS handler owns the
    // rate limits and mutation, exactly as for structured {"laps": N} args.
    const bool inline_laps = strcmp(subsystem_c, "PHOTONS") == 0 &&
                             strncmp(command_c, "LAPS=", 5) == 0;
    uint64_t inline_laps_value = 0ULL;
    if (inline_laps) {
        if (!parse_positive_decimal_u64(command_c + 5, inline_laps_value)) {
            rpc_error_unknown_command++;
            response.add("success", false);
            response.add("message", "BAD");
            response.add_object("payload", make_error_payload(
                "PHOTONS LAPS= requires a positive decimal integer"));
            send_response_or_overflow(request, response);
            return;
        }
        command_c = "LAPS";
    }

    // ---- Error path: unknown command ----

    const process_command_entry_t* entry =
        find_command(proc->vtable, command_c);

    if (!entry || !entry->handler) {
        rpc_error_unknown_command++;
        response.add("success", false);
        response.add("message", "BAD");
        response.add_object("payload",
                            make_error_payload("unknown command"));
        send_response_or_overflow(request, response);
        return;
    }

    Payload args;
    if (request.has("args")) {
        args = request.getPayload("args");
    }
    if (inline_laps) {
        uint64_t structured_laps = 0ULL;
        if (args.has("laps")) {
            if (!args.tryGetUInt64("laps", structured_laps) ||
                structured_laps != inline_laps_value) {
                rpc_error_unknown_command++;
                response.add("success", false);
                response.add("message", "BAD");
                response.add_object("payload", make_error_payload(
                    "PHOTONS LAPS= conflicts with structured laps argument"));
                send_response_or_overflow(request, response);
                return;
            }
        } else {
            args.add("laps", inline_laps_value);
        }
    }

    // ---- Happy path ----

    rpc_routed++;

    rpc_handler_invoked++;

    Payload payload = entry->handler(args);

    rpc_handler_completed++;

    // The handler Payload may be large. Do not copy it into a second Payload
    // merely to add the RPC envelope: transport writes the four small metadata
    // fields and the handler JSON directly into the final queued wire image.
    // This keeps peak RAM2 demand to the handler Payload plus one TX allocation.
    // Rate-setting and heater command rejections reach the operator/RPC surface.
    // Preserve the existing envelope convention for every other command.
    const bool rejected = strcmp(subsystem_c, "PHOTONS") == 0 &&
        (strcmp(command_c, "LAPS") == 0 || strcmp(command_c, "ENABLE") == 0 ||
         strcmp(command_c, "HEATER_START") == 0 ||
         strcmp(command_c, "HEATER_TARGET") == 0) && payload.has("error");
    if (!transport_send_response(req_id, req_ts_ms, !rejected,
                                 rejected ? "BAD" : "OK", payload)) {
        send_overflow_response(request);
    }

    rpc_response_sent++;
}

// ============================================================================
// RPC Info Snapshot
// ============================================================================

void process_get_rpc_info(process_rpc_info_t* out) {
    if (!out) return;

    out->received              = rpc_received;
    out->routed                = rpc_routed;
    out->handler_invoked       = rpc_handler_invoked;
    out->handler_completed     = rpc_handler_completed;
    out->response_sent         = rpc_response_sent;
    out->error_missing_fields  = rpc_error_missing_fields;
    out->error_unknown_subsys  = rpc_error_unknown_subsys;
    out->error_unknown_command = rpc_error_unknown_command;
    out->error_response_sent   = rpc_error_response_sent;
    out->ps_dispatched         = ps_dispatched;
}

// ============================================================================
// PUB / SUB Dispatch — delegated to PUBSUB
// ============================================================================

void process_publish_dispatch(
    const char* topic,
    const Payload& payload
) {
    if (!topic || !*topic) return;

    ps_dispatched++;

    process_pubsub_fanout(topic, payload);
}
