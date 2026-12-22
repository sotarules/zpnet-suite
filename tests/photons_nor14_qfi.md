# NOR14-QFI commissioning and rollback

This change pairs two GPIO interrupts from a single optical shot. It changes
the Teensy firmware and the Pi software together. Use the 600 MHz Teensy 4.1
build. The normal cadence remains 1,000 opportunities/s. At that cadence the
nominal MOD high fraction goes from 0.05% to 0.4%. The quiet reservation
includes another 5 µs for the falling edge, limiting cadence to 4,166/s.
The standalone scope PULSE still defaults to 500 ns.

## Before changing the instrument

1. Finish any named campaign and wait for its final row. Confirm STOPPED.
   A reflash interrupts any open campaign. The acquisition change starts new
   instrument windows. Save the old firmware image and matching Pi revision.
2. Keep the enclosure, drive and comparator settings unchanged. At Peninsula,
   collect a baseline with the receiver thermally settled. Record coverage,
   pair yield, drift and scatter. Save the old coefficient report.

```sh
zt photons_nor14
zt photons_nor14 --live 30
zt photons_nor14 --coefficients ClosedQH1 > ClosedQH1-before.txt
```

3. Apply the complete patch at the repository root. The following tests are
   offline. The build command compiles the firmware without flashing.

```sh
zt photons_nor14_fi_irq_test
zt photons_nor14_host_test
zt photons_pd_out_host_test
zt photons_nor14_qfi_profile_test
zt photons_nor14_auto_test
zt photons_nor14_production_test
zt photons_nor14_witness_test
make -C pnc/firmware/teensy build CPU=600 CLEAN=1
```

4. Deploy the matching Pi code and firmware in the same maintenance window
   using the usual flash-teensy workflow. Restart the Pi consumers of PHOTONS,
   including Metrics and STATS. The Pi and Teensy must agree on QFI4
   (0x51464934) before starting a fresh acquisition. No calibration import,
   table reset or manual enable is needed on QFI4.

## First checks at Peninsula

```sh
tc photons nor14
tc interrupt report_photodiode | grep -E 'photodiode_(irq_count|fall_|callback_count|gpio2_route)'
zt photons_nor14 --live 30
zt photons_nor14_alpha --live 10
zt photons_nor14
```

* Expect enabled 1, pulse_ns 4000, high_delay_ns 4700 and a completed
  NOR14_GPIO_FALL_IRQ_V1 fragment. Both interrupt counts should advance.
  The callback remains once per admitted rise. Pin 34 switches from rising
  to falling sense for that launch, then returns to rising sense. Missing
  falls leave the leading RAW witness independent. They never form a pair
  with the next shot. Timestamps are DWT reads at ISR entry, so differential
  interrupt latency still matters.
* Verify MOD on pin 35 and TTL OUT on pin 34 with the scope. Check the actual
  high width, separation of the two returned edges and return to idle. Verify
  HIGH1 against PD OUT. CH1 is armed during MOD HIGH. Its 4.7 µs request
  offset is relative to MOD HIGH and the ADC samples later. Check for a
  representative high plateau, LOW1 below 270 mV and HIGH1 above it.
* Inspect pair yield and missing_fall, delayed_fall, width_outlier and
  tx_outlier. At 600 MHz the accepted TX span is 2,400–2,464 cycles and
  RX is 1,800–3,000 cycles. Inspect PHOTONS race health, launch rejections
  and changes in high_arm_miss_total, high_dma_miss_total and high_timeout_total
  alongside the pre-change baseline. A few unpaired seed races can occur.
  Investigate persistent losses or degraded RAW before judging the curve.

After at least 120 complete QFI seconds have been stored, verify the database
rows and paired windows. This checks the recorded measurements and arithmetic.
It cannot establish physical edge timing.

```sh
zt photons_voltage_witness --rows 120 --show 5 --fast --require-nor14qfi
zt photons_nor14 --coefficients ClosedQH1 > ClosedQH1-after.txt
diff -u ClosedQH1-before.txt ClosedQH1-after.txt
```

If the old learner committed visits between saving the first report and
stopping the old build, compare the final old revision instead.

## Learning and acceptance

For the same set of pairs, R is RX rise minus MOD rise and F is RX fall
minus MOD fall. Firmware uses each shot's measured MOD duration. The Pi
computes q = (270 − LOW1) / (HIGH1 − LOW1) with voltages in mV, then
LAP = R + wF × (F − R). The falling weight is dimensionless. HIGH1
is a separate comparison on the same pairs.

ClosedQH1FI starts at revision 0 on first use. Expect FIXED 0.33 until
coverage develops. A healthy paired LAP can be fixed even during warmup.
A failed pair measurement remains unavailable. Leave the instrument parked
at Peninsula with no named campaign. Allow 300 s of qualifying dwell and
two complete eligible minutes for the first held minute to commit. The
first accepted reference uses the new paired data. Grid crossings then
populate the q and HIGH1 directional means. Only after the first saved
revision will the new coefficient report be available.

```sh
zt photons_nor14
zt photons_nor14 --coefficients ClosedQH1FI
```

For each crossing the required weight is (reference − R) / (F − R).
Inspect F − R across the signal range. The learner requires at least
1 ns absolute separation at the reference and each fit. It rejects
weights outside [0, 1]. Near-zero separation can amplify noise even
before a fit fails. Smaller weights and a flatter curve are hypotheses.
Welford means, directional lookup, four-hole interpolation, four-step
endpoint clamping and frozen named campaigns retain their existing rules.

Compare matched parked seconds and full minutes over similar temperature
and q ranges, using the same coverage classes. Check scatter, drift, repeat
visits, rejected fits and usable pair fraction. The FI reference has its
own zero point. A change in absolute LAP between builds alone cannot
establish better precision. Both pulse width and capture method changed.

## Back out

Finish any named campaign and confirm STOPPED. Restore the original
Pi software and its matching R500 firmware together. For an otherwise
unchanged checkout with this patch still applied, from the repo root use
`git apply --reverse --check NOR14-QFI.patch` followed by
`git apply --reverse NOR14-QFI.patch` before rebuilding and reflashing.
If the patch has been committed, revert its dedicated commit instead.
Restart the consumers. Check the old firmware with `tc photons nor14`.
Expect 500 ns. If the old volatile observer is disabled, run
`tc photons nor14 enable=1`. Confirm ClosedQH1 and its saved revision
with `zt photons_nor14`. No database rollback is required. Leave both
profiles in place. A later QFI deployment resumes its own saved revision.

### Direction-independent calibration (V6)

On startup, the current `ClosedQH1FI` V5 revision is automatically pooled into
one V6 revision. For each q or HIGH1 grid key, Welford counts, means and M2 are
combined exactly, including the difference between the two original means.
The LAP/RAW reference, seed, acquisition and DAC settings remain unchanged.
Historical directional revisions (including `ClosedQH1`) remain immutable;
existing named campaigns continue to use their original model and lookup
semantics. The automatic migration is transactional and is not repeated on
subsequent restarts. There is no reset or operator command required.

Directional visit error histories do not describe pooled predictions, so
these scores start empty in V6; the preceding revision retains the originals.
For a key learned in both directions, the latest individual visit is unknown
(sequence counters may restart), so Last is blank until the next visit.
A one-sided key retains its last visit. The pooled mean, count, SD and SE
still contain every saved visit.

Current-second q and HIGH1 predictions use their single curve immediately,
without directional warmup, reversal detection or crossfade. APPLIED,
INTERPOLATED (up to four missing internal nodes), CLAMPED (four steps beyond
an endpoint), FIXED 0.33 and UNAVAILABLE retain their existing meanings.
The legacy direction field is ALL for V6, solely for publication compatibility.

Training continues to require the existing Peninsula dwell, clean contiguous
60-second blocks and a subsequent clean holdback minute. A visit is an exact
grid crossing between adjacent minute means (within the previous maximum
step), or a minute measured within one tenth of one grid step of its centre.
A node rearms after a half-step departure, so an extended hold cannot inflate
its count. Near-centre admission approximates the grid value; verify the
residuals and pooled SD before field use. SE is nominal: visits can be
correlated. Pooled calibration does not establish that hysteresis is absent.

The N panel, `zt photons_nor14`, `--coefficients ClosedQH1FI` and
`zt photons_nor14_alpha --live 10` show the pooled tables or predictions.
Historical directional snapshots retain their original representation.
QFI stationary replay uses the pooled learner; old R500 replay stays
directional.

After deploying, restart PHOTONS and the Metrics client. Do not run
`nor14_cal_reset` unless a new physical calibration is actually intended.
Prefer deploying between campaigns. The producer firmware is unchanged.

### Progressive learning on the Pi

Keep the existing `ClosedQH1FI` profile. Restart PHOTONS and reopen Metrics
between campaigns. No reset, firmware flash, database DDL change or new
operating command is needed. The saved reference, precise coefficients,
visit counts and Welford moments carry forward.

* **Parking.** The 300-second dwell counts consecutive stationary GNSS
  observations at Peninsula. HEALTH, PAIRS and unavailable HIGH1 ADC
  readings discard unfinished and held samples while parking continues.
  Collection resumes with fresh samples once the optics recover and the
  dwell is complete. A missing LOW1 alone breaks the q track independently.
  A brief `zr photons` can keep the last committed dwell, including a
  partial count. A fresh parked fix must confirm it on the same producer
  within 60 seconds. No offline time or unfinished samples carry forward.
  Movement, loss of GNSS evidence, ordinary gaps during live acquisition
  or a campaign still require a new dwell.
* **Discovery.** For each ten committed seconds, average q and HIGH1
  separately and fit their weights from the corresponding paired R and F
  means against the same saved LAP reference. Only empty levels qualify.
  Use the nearest level and crossings between consecutive short means
  no more than 0.0125 q or 2.5 mV apart. The separation and weight limits
  still apply. A 60-second holdback means an existing reference can yield
  the first estimate after 70 eligible seconds. A fresh profile needs the
  first full reference minute plus its holdback (120 eligible seconds).
  The six original short windows are then processed with that reference.
* **Precision.** The minute learner keeps its existing criteria. A first
  precision visit replaces any estimate with a single Welford observation.
  SD starts at the second precision visit. A provisional estimate persists
  through restart until replaced or explicitly reset. An update to either
  grid advances the shared revision only after storage succeeds.

AUTO and FROZEN use the same lookup order independently for q and HIGH1.
APPLIED takes priority, followed by PROVISIONAL, INTERPOLATED and CLAMPED.
A provisional level can supply the nearest half step or blend with an
immediate neighbour. Wider interpolation and clamping use precision means.
An uncovered q still uses FIXED 0.33 when usable pairs are available.
HIGH1 remains a comparison and has no fixed fallback.

Deploy between campaigns. A named campaign pins the entire committed
revision, including provisional estimates, through restart and the final
observation. The selected weight can change as the measured index moves.
Discovery, precision visits, promotions and calibration scoring stay paused.
PROVISIONAL seconds count toward the campaign mean and have their own PROV
count. APPLIED-only statistics exclude them. Rolling START and END windows
can also contain earlier ambient seconds.

Press **W** for the fixed q table and **N** for both grids. P marks an early
estimate with zero precision visits. PHOTONS shows PROV N and the campaign
footer lists FIX/INTERP/CLAMP/PROV. The live and saved reports separate
discovery from learned coverage. Offline fitting remains a precision-only
baseline.

```sh
zt photons_nor14_auto_test
zt photons_nor14_production_test
zt photons_nor14_rolling_test
zt photons_nor14_metrics_test
zt photons_nor14_reports_test
zt photons_nor14
zt photons_nor14 --coefficients ClosedQH1FI
zt photons_nor14_alpha --live 10
```

The rolling LAP checkpoint advances to V7 for the new source counter.
This reader restores V4 through V6 with zero provisional seconds. Older
readers cannot restore V7 directly. Keep a compatible checkpoint reader
when rolling back. Calibration snapshots remain pooled V6.
