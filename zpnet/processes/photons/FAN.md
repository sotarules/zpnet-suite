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

## AUTO: supervise Auber power, not pad duty

CH1 must supply the external Auber PID, **not a bare pad**. Configure
the PID on the instrument. The Pi cannot read its setpoint or output.
Before migrating, issue `pc photons thermal_stop` on the old installation:
a saved AUTO request is honored on startup. Verify the downstream PID
and independent heater protection before enabling AUTO.

    pc photons thermal_start
    pc photons thermal_info
    pc photons thermal_stop

With fresh raw BME PD readings and confirmed PWM, AUTO normally requests
Auber power and zero fan even above the saved campaign reference. At
35.0 °C or above the heater worker drops the relay immediately; the fan
worker requests 100% after the relay command is LOW. Cooling persists
until 33.5 °C or below. Resuming power requires 20 seconds since stopping
the fan and 30 seconds since dropping the relay. No slope, HIGH1, LAP,
MAX31865 or campaign error enters this decision. The thresholds are
provisional BME PD temperatures, not calibrated detector temperatures.

THERMAL_INFO reports AUBER_ON, POWER_WAIT or COOLING in ordinary AUTO.
The measured slope is diagnostic only. The legacy heat_requested field
means permission to power the controller, not actual heat. The relay
command does not confirm physical power. PD_STALE or PD_FAULT pauses both
outputs without canceling AUTO. The 42 °C trip revokes AUTO and requests
full cooling. PWM and GPIO failures also revoke AUTO.

Service shutdown stops AUTO outputs but preserves permission across
restarts and power cycles. THERMAL_STOP, subsystem DISABLE and manual
fan or heater commands cancel AUTO. Campaign START/STOP do not.
