# LANTERN NOR14 stationary heat cycle

The question is whether a 50/50 average of the two edge times rejects the
temperature-dependent movement seen in the leading LAP. Start with no fitted
weight. Keep RAW R500 as the published measurement for the whole experiment.

## Check the installation

Apply the unified patch at the zpnet-suite root on 02436fbf. Deploy the new
tests to the Pi and build and flash the Teensy 4.1 at 600 MHz as usual. The
host tests and self-tests can run before flashing.

```sh
zt timepop_precise_test
zt timepop_ch1_dma_test
zt photons_pd_out_host_test
zt photons_raw500_test
zt photons_ch1_sweep --self-test
zt photons_low_high --self-test
zt photons_nor14_host_test
zt photons_nor14 --self-test
```

After normal recovery, check the existing pulse, ADC and thermal settings.
Keep the car parked, the same spool and comparator setting, 500 ns MOD,
4700 ns CH1 request, fixed cadence and DAC code 45875 (nominal 1.75 V).
Record the physical comparator setting and any external control changes
separately. The Pi cannot read the threshold from the scope.

```sh
tc photons pulse_width
tc photons high_delay
pc photons dac_info
pc photons thermal_info
zt photons_cadence_witness --adc-high --fragments 5
tc timepop action_report
tc photons nor14 enable=1
sleep 3
tc photons nor14
zt photons_nor14 --live 10
zt photons_cadence_witness --adc-high --fragments 5
tc timepop action_report
```

Capture defaults off at boot. It only observes 500 ns autonomous races.
The command shows the current switch and the last completed fragment.
After settling, look for almost every admitted leading return to have a
pair. Check continuous sequences, comparable HIGH sample counts, busy
edges and changes in the DMA error counters. Compare received width and
its movement against the scope if possible. The software width has an
offset because the two capture methods differ.

If the first read is often LOW, there are timeouts, widths jump in steps,
or capture disturbs normal acquisition, save the live output and disable
with `tc photons nor14 enable=0` before committing to a long run. A large
sample count alone cannot fix capture bias.

## Collect one cycle

Start when PHOTONS is idle. START during another campaign would cut it.

```sh
pc photons start campaign=NOR14Heat1
```

Begin at a settled cool temperature. Warm gradually, hold at a stable high
temperature, cool back through the same range, then hold near the starting
temperature. Aim for about an hour at each plateau where practical. Use
the normal temperature controls. This patch never operates the heater, fan,
DAC or laser. Avoid timing sweeps and threshold changes during the cycle.

During the initial hold verify persistence with `zt photons_nor14 NOR14Heat1`.
A single hold should report pairs even though two-way coverage is incomplete.
Repeat `zt photons_nor14 --live 10` near both extremes. Save scope captures
at the same scales for cool, hot and returned cool, including the rising and
falling crossings. Note any changes to the setup and their times.

### Baseline noise on the terminal

During the initial hold, run the first command after 600 seconds and the
second after 1,800 seconds. Both read the campaign directly and print to
stdout. The campaign can stay active.

```sh
zt photons_nor14 NOR14Heat1 --noise --seconds 600 --fast
zt photons_nor14 NOR14Heat1 --noise --fast
```

`--noise` always starts at campaign second one. Later heating or cooling
cannot change the selected interval. A short recording, excluded second,
gap, reset or change of acquisition settings stops the report. Use a
stationary hold because the calculation includes any drift in that interval.

Each row reports sample SD in ps across nonoverlapping block means for
1, 2, 5, 10, 30, 60 or 120 seconds. Seconds have equal weight. Incomplete
trailing blocks are dropped. Fewer than two blocks give `n/a` for measured
scatter. If either polling group is missing in a used second, only the
phase-gap statistic is unavailable. Compare `mid_ps` with `iid_mid_ps`,
the one-second midpoint SD divided by the square root of the block length.
That prediction assumes independent seconds. It does not establish accuracy.

### Finish the campaign

At the end run `pc photons stop`. Wait for the final campaign fragment to
persist before disabling capture and reading the results.

```sh
tc photons nor14 enable=0
zt photons_nor14 NOR14Heat1 --fast
zt photons_nor14 NOR14Heat1 --sensor pd --fast
zt photons_nor14 NOR14Heat1 --fast --csv > NOR14Heat1.csv
```

Omit `--fast` for a paced database read. The CSV has one row per usable
second. Exclusion counts go to stderr. Original fragment records, including
empty and transition seconds, remain in PHOTONS campaign_detail JSONB.
Existing Pi ingestion copies the full instrument. No migration is needed.

## What is measured

- R is the original leading pin 34 interrupt entry time minus the MOD HIGH
  timestamp. Both launch timestamps are DWT reads just after their GPIO writes.
- TX is the observed MOD LOW minus MOD HIGH interval for that shot.
- The same interrupt samples the TTL level. The last HIGH read start and
  first LOW read end bracket the software observation. RX is their midpoint
  relative to rising ISR entry. Polling has a deadline 900 cycles from entry
  (1.5 microseconds). The 128-cycle span limit and 300 to 364 cycle TX window
  affect pair membership only. LOW_FIRST, TIMEOUT, WIDE and TX_OUT are counted.
- F = R + RX − TX is the falling observation relative to MOD LOW.
  M = (R + F) / 2 compares the centers of the returning and transmitted pulses.
  F − R = RX − TX measures width change. A common delay moves R, F and M together.
- These are electrical timing observations. The ISR and GPIO reads have
  different delays and quantization. The interval is a software bracket,
  with no calibration of pad latency, ADC aperture or optical transit time.
  HIGH1 and LOW1 are independent one-second voltage witnesses. There is no
  analog waveform digitizer or second ADC conversion per return.

The `photons.nor14` object holds counts and integer sums for paired accepted
physical returns after reference acquisition, before the fragment CORE cut.
For each pair in cycles, r is R, f2 is 2F and tx is TX. The sums rr, ff4,
rf2, tx_sq and rx2_sq retain R², (2F)², R·2F, TX² and (2RX)². The measured
DWT rate for that fragment converts times to ns. Seed replay and unmatched
returns can still feed the ordinary leading science path. No trailing or
ADC test can veto a leading LAP.

## Decide whether equal weights suffice

1. Inspect pair coverage, the shift of paired R from the full pre-CORE R,
   TX, bracket span and phase gap. The phase gap compares F − R under two
   interleaved polling offsets. Temperature-dependent changes in these
   checks can mimic the effect. Investigate them before interpreting M.
2. Compare warming and cooling slopes, total excursion, quiet scatter and
   return to the starting temperature. Check the same movements against
   HIGH1 minus LOW1. The RTD is primary. The PD air sensor may lag.
3. The report uses equal-weight seconds in consecutive 60-second blocks.
   A fitted temperature rate outside ±0.03 °C/min determines direction.
   Use `--block` and `--deadband` to test sensitivity. The gap compares
   legs at identical temperatures on a 0.25 °C grid, interpolating only
   between adjacent same-leg blocks at most 1 °C apart. No extrapolation.
   Quiet SD measures the scatter of one-second means within steady blocks.
   Grid points and nearby seconds are correlated.
4. Equal weighting is promising if R and F move oppositely, M stays inside
   the chosen timing tolerance on both legs, revisits the same values at
   matched temperatures and adds acceptable noise. Repeat on another cycle.
   If M drifts reproducibly, distinguish unequal edge movement from a shared
   delay or thermal lag. Only then compare a preselected weight on held-out
   data with `--fall-weight W` for (1 − W)R + WF. No weight changes live LAP.
