# PHOTONS optical heater on the Pi

PI.PHOTONS owns the 6 × 8 inch pad. The Teensy still samples MAX31865 on SPI1.
SYSTEM exposes the latest **raw** conversion on a separate local SYSTEM_RTD
socket, so a long location command cannot block the thermostat. The worker
reads that cache twice a second without additional USB requests. It sends
the current relay command back to SYSTEM for the existing rtd.heater field
in REPORT, campaigns, STATS and metrics. HEATER_INFO reads PHOTONS directly.
The relay state is a command. There is no physical contact feedback.

## Cutover from Teensy pin 30

1. Unplug the pad. On the old software run `pc photons heater_stop` and check
   that the relay is off. Power down before changing the control wiring.
   Disconnect the old Teensy output completely. Never join the two outputs.
2. Check the deployed Pi overlays and header against zpnet/shared/pi_pins.py.
   Leave the existing serial, PPS and I²C wiring alone. Use GPIO27 on header
   pin 13 for orange to OONO F-1085 CH1 (+) and GND on pin 14 for black to
   CH1 (−). Use an external pull-down on the control input. Reserve GPIO13
   (pin 33, blue) for fan PWM and GPIO6 (pin 31, green) for fan TACH.
   The fan uses +5 V from the backplane (yellow factory wire, white ZPNet
   rail) and GND on pin 34 (black). Use a transistor interface for PWM and
   a 3.3 V pull-up for TACH. Fan control software is pending. CH2 is unused.
3. In the PHOTONS Python environment install the libgpiod 2.x bindings
   with `python -m pip install 'gpiod>=2.2,<3'` if needed. The service account
   needs access to the GPIO character devices. The driver requires a unique
   GPIO27 line at offset 27. A missing, busy or ambiguous line prevents arming.
4. Flash the matching Teensy firmware and restart Pi PUBSUB, SYSTEM and
   PHOTONS. Keep the pad disconnected. An old Teensy reporting its own heater
   blocks Pi control. The Pi requests LOW and starts disarmed.

## First check with the pad unplugged

```sh
pc photons heater_info
pc system report | jq '.payload.rtd | {status,raw_temperature_c,age_ms,heater}'
pc photons temperature_target
```

Expect owner PI.PHOTONS, status OFF, relay_on false, and RTD status OK.
Check the saved absolute target. For a 29.5 °C test use the following
sequence while observing CH1. Allow the initial 30 seconds of relay rest
to elapse. With a cold probe at or below 29.45 °C, verify HEATING and CH1
on. With a warm probe at or above 29.5 °C, expect HOLD and CH1 off.

```sh
pc photons temperature_target target_c=29.5
pc photons heater_start
pc photons heater_info
pc photons heater_stop
```

Check CH1 goes off on STOP. With the pad still disconnected, repeat from
HEATING and stop SYSTEM. Confirm CH1 goes off and stays off after SYSTEM
returns, until an explicit HEATER_START. Check a PHOTONS restart also
leaves it off. Use only the CH1 **normally OFF** outlet and independent
overtemperature protection. A software watchdog cannot cut power during
a host lockup or if the relay contacts weld shut.

## Operating limits

Targets of 15–40 °C are eligible. A live edit outside that range saves the
monitoring reference and disarms the pad. The reporting tolerance and campaign
START/STOP never steer the relay. Heating cuts off at target and may resume
0.05 °C below it after 30 seconds off. That hysteresis does not guarantee
0.05 °C stability. A reading of 42 °C or higher trips the controller.
RTD faults, stale samples over three seconds old, lost exchanges and GPIO
failures disarm it. Resolve the cause before rearming. For a GPIO claim
failure, correct the dependency or wiring conflict and restart PHOTONS.
