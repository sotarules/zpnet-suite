# PHOTONS optical heater on the Pi

PI.PHOTONS owns the power relay feeding the Auber controller.
AUTO requires an external PID in line; do not connect the pad directly.
See [AUTO operation](FAN.md#auto-supervise-auber-power-not-pad-duty)
before upgrading a system with remembered AUTO permission. PI.SYSTEM owns the BME280 PD on I2C1,
address 0x77. SYSTEM exposes its latest **raw** conversion on the separate
local SYSTEM_THERMAL socket, so a long location command cannot block the
thermostat. The worker reads that cache twice a second without USB requests.
It sends the current relay command back to SYSTEM for environment.pd.heater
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
4. Disconnect heater power for commissioning. Restart Pi PUBSUB, SYSTEM,
   PHOTONS and STATS. Check for a saved automatic regulation request before
   restoring power: PHOTONS can resume regulation on startup.

## MAX31865 telemetry

Flash the Teensy firmware to enable the 1 Hz PT1000 sampler on SPI1.
PI.SYSTEM polls RTD_REPORT independently of the BME samplers. PHOTONS and
CLOCKS carry the result under `rtd`: `raw_temperature_c` is the latest
conversion and `temperature_c` is the trailing mean (up to 30 samples).
The TEMP rows and STATS use that mean. Faults and stale samples leave the
current reading blank (---); earlier observations remain in the period means.
Neither RTD health nor temperature controls the heater, fan or campaign target.

```sh
tc system rtd_report
pc photons report | jq '.payload.latest_photons | {rtd, temperature_monitor}'
```

## Manual thermostat check with the pad unplugged

```sh
pc photons heater_info
pc system report | jq '.payload.environment.pd | {status,raw_temperature_c,age_ms,heater}'
pc photons temperature_target
```

Expect owner PI.PHOTONS, status OFF, relay_on false, and BME PD status OK.
The manual test below uses a BME PD target of 33.0 °C;
the old RTD target is preserved. Test while observing CH1. Allow the initial
30 seconds of relay rest to elapse. With BME PD at or below 32.95 °C, verify
HEATING and CH1 on. At or above 33.0 °C, expect HOLD and CH1 off.

```sh
pc photons temperature_target target_c=33
pc photons heater_start
pc photons heater_info
pc photons heater_stop
```

Check CH1 goes off on STOP. With the pad still disconnected, repeat from
HEATING and stop SYSTEM. Confirm CH1 goes off during the outage and
resumes thermostat control when fresh BME PD conversions return, subject
to the minimum off dwell. STOP cancels recovery. Check a PHOTONS restart
leaves it off. BME PD measures local enclosure temperature and is not a
heater-pad surface limit. Use the CH1 **normally OFF** outlet and independent
overtemperature protection at the heater. A software watchdog cannot cut power during
a host lockup or if the relay contacts weld shut.

## Manual thermostat limits

Targets of 15–40 °C are eligible. A live edit outside that range saves the
monitoring reference and disarms the pad. The reporting tolerance and campaign
START/STOP never steer the relay. Heating cuts off at target and may resume
0.05 °C below it after 30 seconds off. That hysteresis does not guarantee
0.05 °C stability. A reading of 42 °C or higher trips the controller.
Stale samples over three seconds old, BME PD sample faults and lost
exchanges pause heating while preserving the operator's armed target.
A new healthy conversion returns to normal control, including the
30-second minimum off time. Repeated or reordered conversions cannot
clear a fault. HEATER_STOP cancels pending recovery. A disarmed heater
requires explicit HEATER_START with a fresh sample. Overtemperature and
GPIO failures disarm it; resolve the cause before rearming. For a GPIO claim
failure, correct the dependency or wiring conflict and restart PHOTONS.

## Investigating missed readings

SYSTEM acquires BME PD at 1 Hz and stamps conversions with Pi monotonic
time. PHOTONS counts exchange time toward its 500 ms polling period.
The independent watchdog retains the three-second sample age limit.
Use `pc photons heater_info` to check the command and `temperature_watchdog`.
The sample age includes communication time. The exchange age measures time
since PHOTONS last processed an exchange result, including a repeated sample.
A low exchange age with an old conversion can indicate repeated cached data.
A high exchange age suggests a delay getting updates to the thermostat.
The latest stale trip while armed stays in `last_stale_trip` until PHOTONS
restarts, even if new conversions subsequently arrive. This information is
local to HEATER_INFO. An armed heater reports PD_STALE or PD_FAULT with
relay_on false until fresh data returns. Fresh samples alone never arm a stopped or
fault-disarmed heater.

For a recorded campaign, run `zt photons_heater_history NOR-H2 18951` with
the campaign name and approximate campaign second. The report compares the
raw MAX31865 and BME PD readings up to 180 seconds on either side and shows
the first recorded stale heater state in that interval. A missing campaign
row leaves both readings unknown. A sequence jump between snapshots need
not mean a failed conversion. Brief timeouts can fall between snapshots.
The old RTD-based calibration and campaign temperature populations remain
unchanged. New campaigns explicitly identify BME PD as their thermal source;
a continuing old campaign retains its previous error statistics without
adding BME PD observations to that RTD population.

## Automatic supervision

THERMAL_START enables external PID supervision, not HEATER_START.
The saved target remains a reporting reference in AUTO; changing it
does not program the PID. The 15–40 °C target eligibility check remains.
PID ON in the readouts means controller power commanded, not pad activity.
See [FAN.md](FAN.md) for emergency cooling, recovery and shutdown.
