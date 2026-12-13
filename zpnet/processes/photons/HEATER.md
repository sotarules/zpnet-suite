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
   rail) and GND on pin 34 (black). See [FAN.md](FAN.md) for manual cooling,
   PWM polarity and the 3.3 V tach pull-up. CH2 is unused.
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
Stale samples over three seconds old pause heating while preserving the
operator's armed target. A fresh conversion automatically returns the
thermostat to normal control, including the 30-second minimum off time.
HEATER_STOP cancels that pending recovery. A disarmed heater still requires
an explicit HEATER_START with a fresh sample. RTD faults, lost exchanges,
overtemperature and GPIO failures disarm it. Resolve the cause before
rearming. For a GPIO claim
failure, correct the dependency or wiring conflict and restart PHOTONS.

## Investigating missed readings

SYSTEM uses the age reported by the Teensy to aim its next poll about 100 ms
after the next expected conversion. It can advance one poll per distinct sample
to as little as 250 ms between request starts. PHOTONS counts the time spent
on each local exchange toward its 500 ms period. Neither schedule changes
the conversion rate, sample timestamps or three-second limit. The watchdog
runs separately from both polling loops.

Use `pc photons heater_info` to check the relay command and `rtd_watchdog`.
The sample age includes communication time. The exchange age measures time
since PHOTONS last processed an exchange result, including a repeated sample.
A low exchange age with an old conversion can indicate repeated cached data.
A high exchange age suggests a delay getting updates to the thermostat.
The latest stale trip while armed stays in `last_stale_trip` until PHOTONS
restarts, even if new conversions subsequently arrive. This information is
local to HEATER_INFO. An armed heater reports RTD_STALE with relay_on false
until fresh data returns. Fresh samples alone never arm a stopped or
fault-disarmed heater.

For a recorded campaign, run `zt photons_heater_history NOR-H2 18951` with
the campaign name and approximate campaign second. The report compares the
raw MAX31865 and BME PD readings up to 180 seconds on either side and shows
the first recorded stale heater state in that interval. A missing campaign
row leaves both readings unknown. A sequence jump between snapshots need
not mean a failed conversion. Brief timeouts can fall between snapshots.
BME PD measures a different location and has no authority to enable heat.

## Coordinated heating and cooling

Use the PHOTONS THERMAL_START command with the same temperature target to
enlist the optical fan. The coordinated controller can inhibit heating
before applying cooling or when the measured temperature trend predicts
an overshoot. The existing thermostat retains the raw temperature cutoff,
minimum off time and independent watchdog. See [FAN.md](FAN.md) for commands
and the initial control parameters.
