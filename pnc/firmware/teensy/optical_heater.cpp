#include "integer_only.h"
#include "optical_heater.h"
#include "optical_heater_control.h"
#include "config.h"
#include "max31865.h"
#include "payload.h"

namespace {
OpticalHeaterControl control;
bool pin_on = false;
uint32_t pin_changed_ms = 0;
uint32_t checked_ms = 0;

void apply_output(uint32_t now) {
  if (pin_on == control.relay_on()) return;
  pin_on = control.relay_on();
  digitalWriteFast(OPTICAL_HEATER_EN_PIN, pin_on ? HIGH : LOW);
  pin_changed_ms = now;
}

FLASHMEM Payload set_temperature(const Payload& args, bool start) {
  // Reconciliation of the Pi's absolute target may never arm a stopped or
  // faulted heater. A monitoring-only target can be outside the heater range.
  if (!start && !control.armed()) return optical_heater_report();
  const uint32_t now = millis();
  Double target;
  const char* error = nullptr;
  if (!Double::tryParse(args.getString("target_c"), target) ||
      !OpticalHeaterControl::accepts_target(target)) {
    control.stop(now);
    error = "Heater target_c must be between 15 and 40 C inclusive";
  } else {
    const auto& rtd = max31865_snapshot();
    const bool accepted = start ? control.arm(target, rtd, now)
                                : control.set_target(target, rtd, now);
    if (!accepted) error = control.status();
  }
  apply_output(now);
  Payload p = optical_heater_report();
  if (error) p.add("error", error);
  return p;
}
} // namespace

void optical_heater_service() {
  if (!control.armed()) return;
  const uint32_t now = millis();
  // Check the cached RTD independently of both the 1 Hz conversion and Pi.
  // This also cuts the command if conversions stop while foreground is alive.
  if (now - checked_ms < 50U) return;
  checked_ms = now;
  control.service(max31865_snapshot(), now);
  apply_output(now);
}

void optical_heater_stop() {
  const uint32_t now = millis();
  control.stop(now);
  apply_output(now);
}

FLASHMEM Payload optical_heater_report() {
  Payload p;
  p.add("schema", "PHOTONS_OPTICAL_HEATER_V1");
  p.add("status", control.status());
  p.add("armed", control.armed());
  p.add("relay_on", pin_on);
  p.add("relay_state_ms", (uint32_t)millis() - pin_changed_ms);
  if (control.armed()) p.add("target_c", toFixedDecimal(control.target_c(), 4));
  return p;
}

FLASHMEM Payload cmd_heater_start(const Payload& args) {
  return set_temperature(args, true);
}

FLASHMEM Payload cmd_heater_target(const Payload& args) {
  return set_temperature(args, false);
}

FLASHMEM Payload cmd_heater_stop(const Payload&) {
  optical_heater_stop();
  return optical_heater_report();
}

FLASHMEM Payload cmd_heater_info(const Payload&) {
  return optical_heater_report();
}
