#pragma once

#include "max31865.h"

// Foreground only. One normally-off relay and the existing 1 Hz RTD acquisition.
// The campaign reporting tolerance has no role in the mechanical relay hysteresis.
class OpticalHeaterControl {
 public:
  static constexpr Double MIN_TARGET_C = 15_D;
  static constexpr Double MAX_TARGET_C = 40_D;
  static constexpr Double TRIP_C = 42_D;
  static constexpr Double REHEAT_BELOW_C = 0.05_D;
  static constexpr uint32_t MIN_OFF_MS = 30000;
  static constexpr uint32_t MAX_SAMPLE_AGE_MS = 3000;

  bool armed() const { return state_ == State::HOLD || relay_on(); }
  bool relay_on() const { return state_ == State::HEATING; }
  Double target_c() const { return target_c_; }

  const char* status() const {
    switch (state_) {
      case State::OFF:       return "OFF";
      case State::HOLD:      return "HOLD";
      case State::HEATING:   return "HEATING";
      case State::RTD_FAULT: return "RTD_FAULT";
      case State::RTD_STALE: return "RTD_STALE";
      case State::OVERTEMP:  return "OVERTEMP";
    }
    __builtin_unreachable();
  }

  static bool accepts_target(Double target_c) {
    return MIN_TARGET_C <= target_c && target_c <= MAX_TARGET_C;
  }

  bool arm(Double target_c, const rtd_snapshot_t& rtd, uint32_t now_ms) {
    if (!accepts_target(target_c) || !check_sample(rtd, now_ms)) return false;
    target_c_ = target_c;
    if (!armed()) state_ = State::HOLD;
    steer(rtd, now_ms); // A changed target takes effect even on the same sample.
    return armed();
  }

  bool set_target(Double target_c, const rtd_snapshot_t& rtd, uint32_t now_ms) {
    return armed() && arm(target_c, rtd, now_ms);
  }

  void stop(uint32_t now_ms) { transition(State::OFF, now_ms); }

  void service(const rtd_snapshot_t& rtd, uint32_t now_ms) {
    if (resting_ && now_ms - last_off_ms_ >= MIN_OFF_MS) resting_ = false;
    if (!armed() || !check_sample(rtd, now_ms)) return;
    if (rtd.sampled_at_ms != last_sample_ms_) steer(rtd, now_ms);
  }

 private:
  enum class State : uint8_t { OFF, HOLD, HEATING, RTD_FAULT, RTD_STALE, OVERTEMP };
  State state_ = State::OFF;
  Double target_c_;
  uint32_t last_sample_ms_ = 0;
  uint32_t last_off_ms_ = 0;
  bool resting_ = false;

  void transition(State next, uint32_t now_ms) {
    if (relay_on() && next != State::HEATING) {
      last_off_ms_ = now_ms;
      resting_ = true;
    }
    state_ = next;
  }

  bool check_sample(const rtd_snapshot_t& rtd, uint32_t now_ms) {
    if (rtd.status != rtd_status_t::OK) {
      transition(State::RTD_FAULT, now_ms);
      return false;
    }
    // Also detect a foreground stall followed by a new, apparently fresh sample.
    if (now_ms - rtd.sampled_at_ms > MAX_SAMPLE_AGE_MS ||
        (armed() && now_ms - last_sample_ms_ > MAX_SAMPLE_AGE_MS)) {
      transition(State::RTD_STALE, now_ms);
      return false;
    }
    return true;
  }

  void steer(const rtd_snapshot_t& rtd, uint32_t now_ms) {
    last_sample_ms_ = rtd.sampled_at_ms;
    if (rtd.temperature_c >= TRIP_C) {
      transition(State::OVERTEMP, now_ms);
    } else if (rtd.temperature_c >= target_c_) {
      transition(State::HOLD, now_ms);
    } else if (!relay_on() && rtd.temperature_c <= target_c_ - REHEAT_BELOW_C &&
               (!resting_ || now_ms - last_off_ms_ >= MIN_OFF_MS)) {
      transition(State::HEATING, now_ms);
    }
  }
};
