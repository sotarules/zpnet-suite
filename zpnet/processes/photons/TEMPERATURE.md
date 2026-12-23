# PHOTONS optical temperature monitoring

The Auber stays powered and regulates the pad from its own probe. The
enclosure fan is unplugged. Set the temperature on the Auber. ZPNet has
no connection to its output or setpoint. Stopping a campaign, disabling
PHOTONS or shutting down the Pi leaves the Auber powered.

## Changeover between campaigns

1. With the previous installation still running, issue `pc photons thermal_stop`.
   Check for success, AUTO cleared, relay off and zero fan duty. This clears
   the old startup request in case of a rollback. The new code ignores it.
2. Disconnect power before changing the hardware. Remove the switched outlet
   from the Auber supply path. Keep the pad on the Auber's controlled output
   and verify independent overtemperature protection. ZPNet can no longer
   cut power on sensor failure, start emergency cooling or trip at 42 °C.
3. Unplug the fan connector including PWM and tach. Linux may retain the last
   PWM setting until reboot. The Pi boot configuration is unchanged. If
   `dtoverlay=pwm,pin=13,func=4` was dedicated to this fan, it can be removed.
4. Deploy the Pi changes together and restart PUBSUB, SYSTEM, PHOTONS and
   STATS or reboot the Pi. No firmware flash or database migration is needed.

## Check the measurements

After new PHOTONS rows arrive, run these commands on the Pi.

```sh
pc system report | jq '.payload | {pd: .environment.pd, rtd}'
pc photons report | jq '.payload.latest_photons | {sequence, temperature_monitor, rtd, laser_dac}'
pc photons temperature_target
```

Confirm that the sequence advances and both sensors report fresh readings.
SYSTEM retains raw conversions and trailing means. The PHOTONS target and
tolerance are reporting references for BME PD. New campaigns freeze them
at START. Existing campaign records and NOR14 profiles are unchanged.

New readings omit the relay, PWM and RPM fields. Historical readings
remain available through `zt photons_heater_history` and `zt photons_dropout`.
