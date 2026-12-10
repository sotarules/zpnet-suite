#pragma once

class Payload;

// Foreground-only, always-on MAX31865 thermostat for the PHOTONS enclosure.
void optical_heater_service();
void optical_heater_stop();
Payload optical_heater_report();

Payload cmd_heater_start(const Payload& args);
Payload cmd_heater_stop(const Payload& args);
Payload cmd_heater_target(const Payload& args);
Payload cmd_heater_info(const Payload& args);
