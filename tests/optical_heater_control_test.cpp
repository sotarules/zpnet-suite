#include "optical_heater_control.h"
#include <cassert>
#include <cstring>

// Exercise the firmware's actual decimal temperatures and 32-bit millisecond clock.
struct Bench {
  OpticalHeaterControl heater;
  rtd_snapshot_t rtd;
  uint32_t now = 1000;

  void read(Double temperature) {
    ++rtd.sample_sequence;
    rtd.status = rtd_status_t::OK;
    rtd.sampled_at_ms = now;
    rtd.temperature_c = temperature;
    heater.service(rtd, now);
  }

  void advance(Double temperature, unsigned seconds = 1) {
    for (unsigned i = 0; i < seconds; ++i) {
      now += 1000;
      read(temperature);
    }
  }

  bool arm(Double target = 29.5_D) { return heater.arm(target, rtd, now); }
  void expect(const char* status) const { assert(std::strcmp(heater.status(), status) == 0); }
};

int main() {
  Bench b;
  b.expect("OFF");
  assert(!b.arm());
  b.expect("RTD_FAULT");
  b.read(21_D);
  assert(!b.heater.armed() && !b.heater.relay_on());
  assert(!b.arm(14.99_D) && !b.arm(40.01_D));
  assert(b.arm());
  b.advance(29.49_D, 20);  // Keep heating until the upper threshold.
  b.expect("HEATING");
  assert(!b.heater.set_target(60_D, b.rtd, b.now));
  assert(b.heater.target_c() == 29.5_D && b.heater.relay_on());
  b.advance(29.5_D);
  b.expect("HOLD");
  b.advance(29.44_D, 10);
  assert(b.arm());  // A repeated command cannot bypass the relay rest time.
  b.heater.stop(b.now);
  assert(b.arm());
  b.advance(29.45_D, 19);
  b.expect("HOLD");
  b.advance(29.45_D);
  b.expect("HEATING");

  // A lower absolute target releases the relay immediately on the same sample.
  assert(b.heater.set_target(29_D, b.rtd, b.now));
  b.expect("HOLD");
  b.advance(33_D, 60);  // A warm enclosure needs no heat.
  b.expect("HOLD");
  b.advance(28.95_D);
  b.expect("HEATING");
  b.advance(42_D);
  b.expect("OVERTEMP");
  assert(!b.heater.armed() && !b.heater.relay_on() && !b.arm());
  b.advance(25_D, 40);
  b.expect("OVERTEMP");
  assert(!b.heater.set_target(30_D, b.rtd, b.now));
  assert(b.arm(30_D));
  b.expect("HEATING");

  b.rtd.status = rtd_status_t::SPI_ERROR;  // Successful sample timestamp is retained.
  b.heater.service(b.rtd, b.now);
  b.expect("RTD_FAULT");
  b.advance(25_D, 60);
  b.expect("RTD_FAULT");
  assert(b.arm());
  b.heater.service(b.rtd, b.now + 3000);
  b.expect("HEATING");
  b.now += 3001;
  b.heater.service(b.rtd, b.now);
  b.expect("RTD_STALE");
  assert(!b.arm());
  b.read(25_D);
  b.expect("RTD_STALE");
  assert(b.arm());
  b.advance(25_D, 30);
  b.expect("HEATING");
  b.now += 5000;  // Delayed foreground loop resumes to a *new* sensor value.
  b.read(25_D);
  b.expect("RTD_STALE");

  Bench wrap;
  wrap.now = UINT32_MAX - 2000;
  wrap.read(20_D);
  assert(wrap.arm());
  wrap.advance(30_D);
  wrap.advance(20_D, 29);
  wrap.expect("HOLD");
  wrap.advance(20_D);
  wrap.expect("HEATING");
  wrap.heater.stop(wrap.now);
  wrap.advance(20_D, 60);
  wrap.expect("OFF");

  // Near-target raw-code jitter does not switch a resting mechanical relay.
  wrap.read(29.5_D);
  assert(wrap.arm());
  for (unsigned second = 0; second < 600; ++second) {
    wrap.advance(second % 2 ? 29.48_D : 29.51_D);
    wrap.expect("HOLD");
  }
}
