# NOR14-Q production LAP

> **Historical R500 instructions.** These notes describe the 500 ns
> acquisition. For 4 µs falling interrupts, the fresh `ClosedQH1FI`
> profile and rollback, see [NOR14-QFI commissioning](photons_nor14_qfi.md).

PHOTONS uses the paired returns for the instrument LAP and for new LANTERN
campaigns. The Pi publishes the decision in the existing `nor12r` slot,
with schema `PI_PHOTONS_NOR14Q_V1` and model `NOR14-Q`. Laser drive,
pulse width, comparator threshold and thermal control are unchanged.
The firmware's `measurement`, race, buckets and recovery proofs retain RAW.
The original `nor14_alpha` fields still describe the paired-edge calculation.
Read `nor12r.lap_ns` and `nor12r.source` together for the authoritative LAP.

## Watch the live predictions

    zt photons_nor14
    zt photons_nor14_alpha --live 10
    zt photons_nor14 --coefficients

The first command shows the live calibration and learning conditions.
The watcher checks the Pi's published weights and lap calculations
against the same fragment's paired sums. The final command reads the
latest saved q and HIGH1 grids from PostgreSQL.

The service uses directional Welford means in `ClosedQH1`. It learns
automatically when parked at Peninsula between campaigns. Every named
campaign keeps its pinned revision, including after a PHOTONS restart.
See [automatic calibration](photons_nor14_calibration.md) for the
parking checks, quality reports and stationary replay.

## Interpret the numbers

The table describes `nor14_alpha`. The firmware sums remain under
`photons.nor14`. The paired population includes the `n` returns after seeding
and before the CORE cut. The watcher shows `n/input`. Firmware RAW can use
a different population.

| Field | Meaning in ns |
| --- | --- |
| `rise_ns` (R) | Average time from the rising MOD write to the rising return |
| `fall_ns` (F) | Average time from the falling MOD write to the falling return |
| `mid_ns` (MID) | Fixed (R + F) / 2 on the same pairs |
| `lap_ns` (ALPHA) | R + wF × (F − R), using the effective `fall_weight` |

The q index is (270 mV − LOW1) / (HIGH1 − LOW1). It sets the fall
weight through the directional lookup in `ClosedQH1`.

| Pi source | Meaning |
| --- | --- |
| `APPLIED` | q uses a learned level or the interval between adjacent learned levels. |
| `INTERPOLATED` | q uses a straight line across one to four missing levels bounded by learned means in the same direction. |
| `CLAMPED` | q holds the nearest endpoint mean up to 0.020 outside its directional range. HIGH1 independently permits up to 4 mV. |
| `FIXED` | The pairs are usable. PHOTONS uses wF = 0.33 and records WARMUP, NO_DIRECTION, NO_COVERAGE, ADC or THRESHOLD as the reason. |
| `UNAVAILABLE` | No LAP for this second. Inspect the reason for missing or unhealthy pairs, no accepted races, or a calibration fault such as a lost pin. |

The NOR12 controller's FIXED label refers to the laser drive. Only the
Pi LAP source identifies a timing fallback. Either lookup can produce
exactly 0.33. RAW and the independent `nor14_calibration.high1` prediction
remain available for comparison.
Neither fills a missing Q observation. The signed adjustment is Q minus RAW.
These populations can have different counts.

## Compare a campaign

    zt photons_nor14 CAMPAIGN --fast
    zt lantern_laps CAMPAIGN --every 60
    zt photons_voltage_witness --campaign CAMPAIGN --require-nor14q

Replace CAMPAIGN with the name of a new run. The first report counts
sources before diagnostic cuts and compares q, HIGH1 and RAW on the same
seconds. The witness independently reconstructs Q from the paired sums and
recorded weights. The live watcher retains its existing command name.

The rolling LAP, campaign mean and bookends weight each observed second by
its paired count. These operational means include INTERPOLATED, CLAMPED and
FIXED. The rolling SD uses the observed one-second means.
`lap_scatter.raw_windows` retains RAW scatter for the same Q epoch. The first Q second starts fresh Q windows.
The original RAW buckets still cover the firmware epoch.

Check `applied_seconds`, `interpolated_seconds`, `clamped_seconds`, `fixed_seconds`,
`unavailable_seconds` and `missing_seconds` in the rolling buckets and
campaign `nor14_population`. Earlier rows count zero for sources introduced
later. Metrics shows **FIXED N**, **INTERP N** and **CLAMP N** for each
window and **FIX/INTERP/CLAMP** in campaign summaries.
The APPLIED-only population excludes all three.
Use `applied_mean_lap_ns` and the separate complete APPLIED blocks in
`stability.windows` for calibrated comparisons. A rolling START or END can
include time before a campaign started. Check for adequate coverage and
a single `applied_revision` equal to the campaign pin at both ends. Stats
withholds the calibrated delta across mixed or different revisions.
A new campaign can collect observations while a table still has gaps.

## Local fixed-weight check

    zt photons_nor14_alpha --live 10 --fall-weight 0.33

This calculation runs only in the watcher and prints LOCAL. The Pi profile
and published results stay unchanged. Capture paths can have different
offsets, so compare changes over time against a consistent reference.
