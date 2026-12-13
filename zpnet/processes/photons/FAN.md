# Manual optical fan on Raspberry Pi 4B

PI.PHOTONS controls the Noctua NF-F12 5V PWM. The motor uses the 5 V
backplane and shared ground. BCM13 (header 33, fan pin 4) carries
non-inverted 25 kHz PWM. BCM6 (header 31, fan pin 3) reads the open-collector
tach with a Pi 3.3 V pull-up. No Teensy flash, heater rewiring or database
migration are needed to commission the fan.

## Observe first

Restart PHOTONS after updating the Pi code. Restart STATS and reopen METRICS
for the displays. A PHOTONS restart disarms the heater as before. Check the
target and heater state before resuming a heating test.

```sh
pc photons heater_info
pc photons fan_info
pinctrl get 13
ls -l /sys/class/pwm/
```

Startup and FAN_INFO inspect the kernel settings without exporting or
writing PWM. Tach sampling uses the heater's existing libgpiod 2.x dependency
and works even if the PWM overlay is absent. Allow two seconds for a reading.
Check both pwm_error and tach_error. A successful FAN_INFO means the report
was retrieved. A missing overlay can coexist with a spinning fan.

## Before enabling the output

[Noctua's guide](https://www.noctua.at/en/support/faqs/microcontroller-guide-pwm-setup-and-rpm-monitoring)
specifies 3.3 V or 5 V logic HIGH. The Pi accepts only 3.3 V on its GPIOs.
The [PWM specification](https://cdn.noctua.at/media/Noctua_PWM_specifications_white_paper.pdf)
lists both internal pull-up levels. Verify the high-impedance voltage for
direct drive or use a 3.3 V-safe, non-inverting interface. Neither pinctrl
nor RPM can measure this voltage. A single inverting transistor stage would
reverse the requested duty.

On Pi 4B, check the active section of /boot/firmware/config.txt for this
[single-channel overlay](https://github.com/raspberrypi/firmware/blob/master/boot/overlays/README).

```ini
dtoverlay=pwm,pin=13,func=4
```

If needed, add the line once and reboot between runs. Plan for airflow to
change when the pin switches function. Do not use the default PWM overlay,
which routes to GPIO18 (PPS). Check for conflicts with analogue audio and
other PWM consumers first. Reserve PWM0 channel 1 exclusively for PHOTONS.
The service account needs pinctrl, access to the gpiochip devices and write
access to PWM export and the exported attributes. Check for GPIO13 mode a0
and the fe20c000.pwm controller. The pwmchip number can vary.

## Characterize airflow

```sh
pc photons fan_speed percent=100
sleep 5
pc photons fan_info
pc photons fan_speed percent=50
sleep 5
pc photons fan_info
```

Repeat at 20% while monitoring temperature. For a supervised stop use
`pc photons fan_stop` or `pc photons fan_speed percent=0`. Restore the desired
airflow afterward. Zero duty keeps the output actively low. The fan can run
at full speed with its PWM wire floating. Linux retains the last command
across PHOTONS exits and restarts, including a stop. Recheck after a reboot.
In manual mode, campaign transitions and heater commands do not change fan
duty. Coordinated heating and cooling require explicit THERMAL_START below.

FAN_SPEED accepts whole percentages from 0 through 100. It verifies the
kernel configuration. Compare RPM separately. The [model specifications](https://www.noctua.at/en/products/nf-f12-5v-pwm/specifications)
give 1500 RPM maximum, 300 RPM at 20%, and 0 RPM at 0%. Characterize
1–19% empirically. FAN_INFO derives RPM from falling-edge intervals with
two pulses per revolution. A window crossing a speed change is discarded.
NO_PULSES means no edges were seen. Check feedback if the fan is moving.

PHOTONS records optical_fan at fragment receipt. The sample age is relative
to that observation. Compare stable duty intervals against temperature,
HIGH1, LOW1, RAW and corrected LAP scatter. Allow time for spin-up and
thermal settling before comparing intervals.

## Inspect the tachometer

At a steady duty, wait 20 seconds and run `pc photons fan_info trace=15`.
Choose 1–15 complete windows, oldest first. Each row gives the first edge's
monotonic timestamp and GPIO sequence number, plus every subsequent
falling-edge interval in nanoseconds. The separate gap_ns bridges to the
previous nonempty row and is excluded from the RPM calculation. The trace
starts over after a duty change or missed window. It stays in memory and
appears only in explicit trace requests. Ordinary reports and campaign
records keep their existing format.

Compare the speed estimate with the original count-based reading after
the fan settles at 100%, 50% and 20% duty. Allow 25 seconds after each
change to collect 15 settled windows.

```sh
pc photons fan_info trace=15 | jq -c '.payload.tach_trace[] | [.rpm,.raw_rpm,.tach_pulses]'
```

`rpm` is the same estimate used in PHOTONS reports. Each window stands
alone. The estimator tries observed spacings up to 1800 RPM (20% above
the rated maximum). It joins adjacent gaps that add up to one period
within 5% and selects the cadence covering the most elapsed time.
Clean windows retain the original first-to-last calculation. For a
mixed window, at least two periods must occur unsplit and the fit must
cover more than half the time between the first and last edges.
Unresolved windows and GPIO sequence gaps give INCOMPLETE.

The diagnostic `raw_rpm` counts every falling edge. `tach_pulses` and
the recorded intervals also stay raw. In the 20% bench capture, one
window had 23 edges in 874.926 ms. Its raw 754.3 RPM became 308.6 RPM
from nine complete periods. A perfectly regular train at twice the true
pulse rate is indistinguishable from a faster fan using timestamps alone.

## Coordinated thermal servo

The existing FAN_SPEED and HEATER_START remain manual controls. To let a
single controller coordinate both actuators at the stored PHOTONS target:

    pc photons temperature_target target_c=33
    pc photons thermal_start
    pc photons thermal_info

THERMAL_START requires a fresh BME280 PD conversion, a working heater GPIO
and a confirmed PWM configuration. It is explicit and is not persisted
across a PHOTONS restart. Campaign START/STOP do not arm or disarm it.

The servo uses each distinct raw BME PD conversion, an approximately five-second
current mean and a least-squares slope over up to 30 seconds of Pi monotonic
sample time. Every ten seconds it requests a temperature slope proportional
to the temperature error (limited to 0.65 C/min), tapered within 0.5 C and
zero within 0.05 C. Rate feedback and a slowly adjusted fan bias regulate
cooling with whole-percent duty commands. The bias accommodates steady
external heat. Initial gains and lookahead are commissioning values, not
measured thermal constants.

The requested fan duty is zero or 20–100%, with hysteresis at the minimum
running speed. The controller forecasts 30 seconds ahead to reduce cooling
early and to cut heat before reaching the setpoint. It never allows automatic
heater HIGH and nonzero PWM together. It waits for the opposite actuator
to coast, and the heater retains the existing 30-second off dwell, raw
temperature cutoff, 42 C trip and independent three-second freshness guard.
Stale or unavailable BME PD readings pause heat and fan but retain the
armed target. A new healthy conversion resumes control. Failed PWM/relay
commands still cancel AUTO; an overtemperature trip stops heating and requests full fan speed.

THERMAL_INFO returns the filtered and raw temperatures, requested and measured
temperature slopes (C/min), forecast, fan bias, desired duty, and the existing
fan and heater snapshots. FAN_INFO and PHOTONS records also expose the servo
state while active or faulted. METRICS and STATS already display temperature,
target, actual heater command and measured RPM.

    pc photons thermal_stop

This stops both actuators and cancels recovery. Explicit FAN_SPEED, FAN_STOP,
HEATER_START or HEATER_STOP cancel AUTO before performing the manual command.
PHOTONS subsystem DISABLE and service shutdown also cancel AUTO. Manual fan
duty is still retained across a service restart when AUTO was inactive.
