# NOR14-HIGH1 on QFI4

This Pi update keeps QFI4 acquisition, the paired edges, the RAW witness and
the DAC configuration. There is no firmware change. New and reset profiles
use HIGH1. Existing profiles keep their own axis until explicitly converted.
Each campaign retains its pinned axis, revision, lookup policy and endpoint
medians through restarts. A q campaign can finish while a converted HIGH1
profile learns in the background at the qualified site. The first publication
on a different axis starts a new Pi LAP window to avoid mixing the two.

## Convert saved calibrations

Apply the patch at the repository root. Run the following on the Pi. The
converter defaults to a read-only preview of the selected profile. Pass
specific names, such as `Peninsula1 Peninsula3`, in place of `--all` to
limit the operation.

```sh
zt photons_nor14_high1_test -v
zt photons_nor14_convert_test -v --postgres
zt photons_nor14_convert --all
```

The PostgreSQL test uses temporary tables. After a successful preview,
stop the PHOTONS writer for the conversion. Its active model is cached
and must be reloaded before the next calibration write.

```sh
sudo systemctl stop zpnet-photons.service
zt photons_nor14_convert --all --apply
sudo systemctl start zpnet-photons.service
zt photons_nor14 --status
```

Check the converter's result before starting PHOTONS. A failed batch leaves
all selected profiles unchanged. An already converted profile is skipped.
Restart any running Metrics and STATS viewers to load the new display code.

The converter appends a revision using each profile's own HIGH1 millivolt
grid. It preserves the baseline, precision visit moments, provisional
weights, site selection and acquisition settings. It never estimates a
voltage from a q key. The original revisions and campaign data stay in place.
The new crossover fit uses retained observations from the current reference
epoch, including eligible background AUTO seconds. Gaps break the 60 s holdback.
Only the offset evidence is replayed, so visits are never counted twice.

If history is missing or the profile is still directional V5, use
`zt photons_nor14_convert NAME --weights-only` to preview that profile.
To save it, repeat with `--apply` while the writer is stopped. This retains
the HIGH1 weights, pooling V5 directions, and starts offset learning empty.
Then repeat `--all --apply` for the remaining profiles. Reverting the code
alone cannot turn a saved HIGH1 revision into a q revision.

## Reading the result

The PHOTONS view and W table show HIGH1 in mV. N shows the q diagnostic too.
`zt photons_nor14 --status` shows the primary axis, signed FL-RL, crossover
state and applied b. A campaign that started on q still shows NOR14-QFI.
The new published model is NOR14-HIGH1. Missing LOW1 or an undefined q
affects the comparison only. Missing HIGH1 retains the seed-weight fallback
on sound pairs. A failed pair measurement remains unavailable.

Each fragment uses D = FL − RL in ns. With h = HIGH1 in mV, the published
LAP is RL + wF(h) × D + g(D) × b0(h). The crossover factor g decreases
linearly from one at equal edges to zero at |D| = 1 ns, the existing minimum
separation for learning a precision weight. It stays zero beyond that limit.
The table shows b0, the correction at equal edges. The live b already
includes g. In the crossover, released residuals teach b0 while instantaneous
weight discovery pauses. Precision visits still use the separation of the
minute fit. The fit for b0 accumulates g times the residual and g squared
per mV node, with ten seconds of prior support at zero correction. Neither
the HIGH1 weight nor its crossover correction needs a q value.

`zt photons_nor14_bands` still groups identical observations by measured q.
For HIGH1 profiles it compares the original q method against the new D-based
method using only the history released at each freeze. The older cells and
crossover experiments retain their historical definitions.

---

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

ClosedQH1FI starts at revision 0 with the configured prior.
A failed pair measurement remains unavailable. Leave the instrument parked
at the selected profile's site. Allow 300 s of qualifying dwell and
two complete eligible minutes for the first held minute to commit. The
first accepted reference uses the new paired data. Grid crossings then
populate the q and HIGH1 pooled means. Only after the first saved
revision will the new coefficient report be available.

```sh
zt photons_nor14
zt photons_nor14 --coefficients ClosedQH1FI
```

For each crossing the required weight is (reference − R) / (F − R).
Inspect F − R across the signal range. The precision learner requires at least
1 ns absolute separation at the reference and each fit. It rejects
weights outside [0, 1]. Near-zero separation can amplify noise even
before a fit fails. Smaller weights and a flatter curve are hypotheses.
See continuous discovery below for the current lookup policy.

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
without directional warmup, reversal detection or crossfade.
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
  observations at the selected profile's site. HEALTH, PAIRS and unavailable HIGH1 ADC
  readings discard unfinished and held samples while parking continues.
  Collection resumes with fresh samples once the optics recover and the
  dwell is complete. A missing LOW1 alone breaks the q track independently.
  A brief `zr photons` can keep the last committed dwell, including a
  partial count. A fresh parked fix must confirm it on the same producer
  within 60 seconds. No offline time or unfinished samples carry forward.
  Movement, loss of GNSS evidence and ordinary gaps during live acquisition
  require a new dwell. Starting or ending a campaign preserves earned
  dwell and any pending samples while the same observations qualify.
* **Continuous discovery.** Each eligible second updates the nearest
  nonprecision cell on each available axis. Writes still batch ten seconds
  after a clean 60-second holdback. A new reference needs 120 seconds.
  Let d = F − R and y = target − R. With a prior w0 from the existing
  provisional value or current curve, use (10 w0 + Σdy)/(10 + Σd²)
  in ns units. Bound only the resulting weight to [0,1]. Coincident
  edges provide zero information. Small separations have little leverage.
  Stored sums survive restart. Ten ns² is a trial prior strength.
* **Precision.** The minute learner keeps its existing criteria. A first
  precision visit replaces any estimate with a single Welford observation.
  SD starts at the second precision visit. A provisional estimate persists
  through restart until replaced or explicitly reset. An update to either
  grid advances the shared revision only after storage succeeds.

AUTO and new FROZEN pins use CONTINUOUS_V1 on both axes. Linear
interpolation joins directly observed cells across any gap. Beyond either
end taper toward the axis median, reaching halfway at four steps. An
entirely empty axis starts with the configured prior. A missing optical
index is a separate acquisition condition. Old pins retain their lookup.

### Background learning during a campaign

START pins the entire committed revision, including provisional estimates,
offsets and endpoint medians, through restart and the final observation.
The weight can change as the measured index moves along this frozen curve.
The next START takes the latest committed revision. No reset is needed.

Check **W**, **N** or `zt photons_nor14 --status`. The displayed tables
belong to the campaign. **Background AUTO** shows the selected profile,
its independent revision and its actual parking gate. An ENDPOINT can
remain cyan for the rest of the campaign even after AUTO learns that level.
Use `zt photons_nor14 --coefficients Peninsula3` to inspect the saved
coefficients when Peninsula3 is selected.

AUTO learns both axes from committed paired measurements and evaluates its
own predictions. It never scores a campaign correction as its own. Visiting
another location does not switch profiles. Profile selection, reset and
manual backfill remain between-campaign operations.

PROVISIONAL seconds count toward the campaign mean and have their own PROV
count. APPLIED-only statistics exclude them. Rolling START and END windows
can also contain earlier ambient seconds.

The operating display says APPLIED for a successful lookup. Recorded
source counts retain the distinction for analysis. A failed acquisition
still reports its reason. W shows the q grid and N includes HIGH1.
ENDPOINT and BRIDGE are estimates. LEGACY is an older provisional fit.
WEAK and DIRECT indicate less than or at least 10 ns² of direct evidence.
SINGLE and REPEATED indicate one or more than one precision visit.
These grades describe evidence, not accuracy. Fast seconds never count as
precision visits. Restart PHOTONS, Metrics and STATS after deployment.

Run the read-only comparison before restarting PHOTONS. It reconstructs
both policies from the original stationary reference minute, using the
measured edges on eligible AUTO rows. The archive must include that minute and
its holdback. Compare RMS and bias for all rows and separately for previous
gaps. Use --freeze-after N to stop learning after N retained seconds and
evaluate only subsequent rows. This simulates a frozen stationary test.
It cannot establish accuracy at altitude.

```sh
zt photons_nor14_continuous_test
zt photons_nor14_continuous
zt photons_nor14_continuous --freeze-after 6000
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

## Campaign readiness

Before starting a campaign, check the latest saved ClosedQH1FI revision.
The default range is q = 0.200 through 0.600, inclusive. Change either bound
to check a different range.

```sh
zt photons_nor14 --readiness
zt photons_nor14 --readiness --q-min 0.235 --q-max 0.575
```

Check the evidence grades, especially long bridges and held endpoints.
The report applies the new policy to the selected revision. For a
campaign pinned before this upgrade, consult its recorded decisions.

Grid counts describe the exact 0.005 levels inside your range. The share
of q span also includes the spaces between them. It measures how wide each
source's coverage is. Actual usage depends on the q values during the trip.
The report uses the live pooled lookup at grid points, half steps and in
each intervening interval. HIGH1 cannot fill a q gap. This check assumes
valid q and usable paired edges and does not assess calibration accuracy.

Training can advance the revision before START. To check an existing
campaign, read its pinned revision with `zt photons_nor14 --status`, then
use that number in `zt photons_nor14 --readiness --revision 128`.
Revision 0 represents an empty pin. Older directional tables depend on
the input history and cannot provide a single q coverage map.
The report is read-only and does not start a campaign or train the model.

## Backfill provisional coefficients from retained history

Deploy the Python changes between campaigns. Run the offline tests, restart
PHOTONS once, wait for AUTO, then request a read-only preview.

```sh
zt photons_nor14_backfill_test
zt photons_nor14_backfill_cli_test
zt photons_nor14_target --self-test
zr photons
sleep 15
zt photons_nor14_backfill
```

The legacy preview lists new q and HIGH1 levels and old-policy q FIXED intervals
before and after the proposed merge. For a nonempty preview, run the printed
`zt photons_nor14_backfill --apply TOKEN` command to save it. Check the result
with `zt photons_nor14 --readiness` and
`zt photons_nor14 --coefficients ClosedQH1FI`. A new preview, calibration
reset or service restart invalidates the previous token. A repeated save
of the same current token returns its receipt. No new slots means no revision.

The scan starts at the original reference minute and checks that retained
measurements reproduce it. It uses committed AUTO learning rows, including
usable FIXED seconds. During a campaign the row must carry an explicit
background AUTO session and segment. Older campaign rows cannot qualify.
Keep the source details for replay, including any campaign that supplied
the reference minute or its holdback. Each continuous run releases 10-second
slices after 60 more eligible seconds. A break discards the tail. Missing q
leaves HIGH1 independent. Both axes use the original ten-second discovery rules and the
original LAP target. No precision visits or scores are replayed. This can
leave different gaps from a target study that rebuilds precision as well.

PHOTONS merges only still-empty provisional slots into the latest live
revision. Previously saved weights, the reference, seed, precision moments,
campaign pins and historical LAPs stay intact. The command refuses an active
or closing campaign. A successful save appends one revision with a BACKFILL
audit record, available via `pc photons nor14_cal_info session=TOKEN`.

## Filled crossover offsets

Between campaigns, run `zt photons_nor14_backfill --offsets`. Review the
signed offsets in ps and use the printed apply command to activate them.
The existing reference, seed, wF values, Welford moments and prior pins
remain intact. A calibration reset clears this feature with the profile.
Run the preview again after establishing a new reference.

The preview scans earlier AUTO sessions. The current session contributes
its own released moments once, including releases while reviewing the
preview. Applying refits against the latest committed weights. Subsequent
AUTO releases update both tables in the same revision as the weight fit.
Even a release with unchanged weights adds offset evidence. The history
is cumulative, so established cells respond more slowly to new evidence.

The Pi adds b to the weighted pair mean. The alpha record retains the
original pair calculation. Each released second contributes fractionally
to adjacent nodes. Each node averages target minus weighted pair mean
with ten seconds of prior support at zero. Coincident edges contribute
to b. On the q grid b is zero through .315 and from .355 onward, reaching
full strength one step inside. HIGH1 learns the average crossover fraction
at each mV node and subsequently uses mV alone. At most four missing
interior nodes are bridged. All other missing offsets are zero.

A campaign reads both tables from its pinned revision. STATS shows
the signed q correction applied this second. Metrics shows both the live
correction and grid values. The displayed SD and visit counts describe
wF alone. Check the first rolling hour for mixed revisions after activation.
