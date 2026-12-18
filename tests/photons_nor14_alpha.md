# NOR14-alpha paired-edge preview

The Pi can show a second lap estimate while PHOTONS continues to use RAW
for the campaign, statistics, bookends and recovery. The preview has no
control over the laser, pulse width, HIGH1, temperature or firmware.
No rebuild, flash, database migration or campaign boundary is required.

## Try it during collection

With the patch on the Pi, leave the running service alone. Run the offline
test and then read ten ordinary PHOTONS publications.

```sh
zt photons_nor14_alpha_test
zt photons_nor14_alpha --live 10
```

The watcher prints LOCAL when the running service predates the patch. It
computes the preview from each published fragment. PI means the watcher
checked the published preview against the same row's firmware sums.
An explicit weight always runs locally and leaves PHOTONS unchanged.

```sh
zt photons_nor14_alpha --live 10 --fall-weight 0.33
```

If there are no usable pairs, check `tc photons nor14`. The existing Teensy
NOR14 switch is volatile. The preview never turns acquisition on or off.

## Use the live Pi setting

After the next planned PHOTONS restart, `pc photons nor14_alpha_info`
shows the requested weights and the latest processed sequence, RAW and
preview. To try a different share for the falling edge, run

```sh
pc photons nor14_alpha_set fall_weight=0.33
```

Check `pc photons nor14_alpha_info` once a new fragment has been processed.
The request takes effect at Pi ingress. Previously queued fragments retain
their original weight. Use `pc photons nor14_alpha_set fall_weight=0.50`
to restore the mean. Every PHOTONS process starts at 0.50. Old recorded
rows keep their recorded settings, including after checkpoint recovery.

## Interpret the numbers

Each one-second PHOTONS payload gains a top-level `nor14_alpha` object.
The firmware sums remain under `photons.nor14`. The preview uses only the
`n` paired returns after seeding and before the CORE cut. The watcher
shows `n/input`. Published RAW can use a different population.

| Field | Meaning in ns |
| --- | --- |
| `rise_ns` (R) | Average time from the rising MOD write to the rising return |
| `fall_ns` (F) | Average time from the falling MOD write to the falling return |
| `mid_ns` (MID) | Fixed (R + F) / 2, the NOR14-A value on the same pairs |
| `lap_ns` (ALPHA) | (1 − w) R + w F, where w is the stored `fall_weight` in [0, 1] |

The default calculation uses the original sums, including half cycles on
the falling edge. It adds no voltage, phase, offset or RTD correction.
Temperature readings are optional here. The offline `--compare` report
has additional selection criteria for thermal analysis.

An absent or disabled acquisition reports OFF. A mode or pulse change
reports TRANSITION. NO_PAIRS, UNSUPPORTED and INCONSISTENT distinguish
empty, incompatible and incomplete or conflicting observations. In each
case timing fields are null. No result is carried forward.

Compare changes over time at a fixed weight. The two capture paths have
different delays, so an absolute separation from RAW does not measure
accuracy. Keep the 50/50 midpoint available for every comparison.
