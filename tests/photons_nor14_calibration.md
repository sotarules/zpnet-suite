# NOR14 automatic calibration

> **Historical R500 instructions.** These notes describe the 500 ns
> acquisition. For 4 µs falling interrupts, the fresh `ClosedQH1FI`
> profile and rollback, see [NOR14-QFI commissioning](photons_nor14_qfi.md).

PHOTONS loads `ClosedQH1` from PostgreSQL at startup. It applies the q
calibration to the production NOR14-Q LAP and evaluates HIGH1 alongside it.
Both use the Welford mean at each directional grid point. The Pi preserves
the firmware RAW witness and stores each published weight and source.

## Check the instrument

This release assumes GNSS already publishes fresh navigation evidence.
Restart PHOTONS to load the existing profile and reopen Metrics and Stats. No calibration command or
weight selection is needed. Check the saved Peninsula location and live
state from the zpnet environment.

    pc gnss list_locations
    zt photons_nor14
    zt photons_nor14 --coefficients
    zt photons_nor14_alpha --live 10

`zt photons_nor14` and `zt photons_nor14 --status` show the live revision,
campaign, reason for learning or holding, dwell, pending minute, current
predictions and available quality statistics. The Metrics race table keeps
the effective weights, Q source, RAW and HIGH1. The reports are read-only.

PHOTONS reads the Peninsula profile once at startup. If the name is
missing, the report shows `NO_SITE`. Only while parked at the intended
site, use `pc gnss profile_location location=Peninsula` to create the
missing location. Verify the saved coordinates and restart PHOTONS.
Check for an existing entry first, since profiling replaces a named location.

## NOR14 training panel

Press **N** in Metrics to open the read-only NOR14 screen and stay there.
Use **PgDn** and **PgUp** for the detailed tables. **N** returns to the
top and **L** resumes rotation. The screen also follows PHOTONS in the
normal rotation.

Read the first two sections separately. **LEARNING** means PHOTONS is
collecting parked observations. **LAP NOW** shows how PHOTONS calculated
this second's travel time. **APPLIED** uses direct coverage. **INTERPOLATED**
uses measured weights on either side of a short gap. **CLAMPED** holds
the nearest learned weight up to four grid steps outside a curve.
Wider gaps and more distant readings still give **FIXED 0.33** for q.
**FROZEN** means a campaign has locked
its revision. The panel follows that revision even if a newer one exists.

Each map symbol counts visits to one level in one direction. A dot
means unseen, `o` means one visit, `+` means two to four and `#` means
five or more. Repeated visits tell you how often a level was sampled.
Use the matched timing tables to check stability. Compare drift over
the same time span and look at the number of matches before drawing
conclusions. HIGH1 is a comparison only.

The detailed tables show nearby Welford means, visit counts, SD, SE
and the rising minus falling mean. The final rows show how the last
recorded visit changed each mean, ordered by saved sequence number.
An older coefficient can have a mean without an individual visit record.

## What changes a coefficient

PHOTONS learns **between named campaigns**. The stored Peninsula
coordinates define the center of a 100 m radius. Any parking spot inside
that circle qualifies for the distance check. Leave the receiver
navigating. Selecting a fixed SYSTEM location requests time-only operation
and inhibits learning. GNSS contributes position, speed and fix time from
navigation observations. The receiver must supply a fresh, checksummed
fix with UTC synchronization. The parking checks in
[`nor14_site.py`](../zpnet/processes/photons/nor14_site.py) require fresh
evidence, speed below 0.5 mph, NAV, FINE_LOCK, no discipline alarm, TRAIM OK,
at least 12 satellites and HDOP above zero and at most 1.5.

1. Accumulate 300 qualifying seconds at Peninsula.
2. Collect a contiguous 60-second block of committed paired observations.
3. Hold that block for another 60 qualifying seconds. This next minute
   also supplies the next candidate block. Allow about seven minutes from
   arrival for the first possible update.
4. Discard incomplete and pending training data on loss of parking
   evidence, movement, campaign entry or a PHOTONS restart.

After a brief `zr photons`, the first fresh parked fix can restore partial
or complete dwell from the last committed AUTO observation. Both fixes must
qualify at Peninsula, the producer must be unchanged and the gap must be
at most 60 seconds. Time offline earns no credit. For example, 124/300
resumes at 124/300. A completed dwell permits learning as soon as the
optics are ready. Every training window starts with fresh observations.
Movement, a campaign, a calibration reset or an expired handoff clears dwell.

The first eligible block of a new profile sets a relative LAP reference
L0 with a seed fall weight of 0.33 and a separate RAW reference. Resuming
the saved profile retains those references. A new revision requires a
change to the model. A steady signal may cross no new grid points for hours.

## Science campaigns

Every ordinary PHOTONS campaign start pins a revision. This includes
`NOR14Cal1` and any other named campaign, even when parked at Peninsula.
An older RAW campaign finishes under its original LAP model. For new
campaigns the same revision applies through the final firmware fragment.
A contiguous restart restores the pinned table and the trailing q and
HIGH1 direction history. A gap restarts the direction windows. Restart
never replays historical data into the learner. Keep departure and return in the same campaign to
use one calibration throughout a trip.

To resume background learning, finish the campaign in the usual way
when data collection for it is complete. PHOTONS continues measuring
Q and RAW. When the car is back at Peninsula the parking checks run again.
A change to GNSS availability affects learning eligibility. Predictions
can still apply away from Peninsula wherever their own grids have coverage.

## Operator recalibration

After a physical change such as receiver wiring, finish any named campaign
and wait for the final row. With usable QFI pairs and settled DAC ownership:

    pc photons nor14_cal_reset
    zt photons_nor14
    zt photons_nor14 --coefficients ClosedQH1FI

The reset appends a new empty revision of ClosedQH1FI and returns the prior
and new revision numbers. It clears both directional tables, their reference,
session comparisons, held minute, and direction history. Reference acquisition
and learning still require 300 seconds of continuous qualifying parking and
two complete minutes. The seed remains 0.33.

The reset does not delete previous snapshots, the legacy ClosedQH1 profile,
or instrument/campaign statistics. Inspect the prior revision with
`pc photons nor14_cal_info profile=ClosedQH1FI revision=N`.
Rolling instrument windows retain earlier LAPs until they age out.
The reset revision uses source_detail_id zero because no detail row was
fitted; its session report records the preceding revision and observed
sequence. If a calibration write is already in flight, retry shortly.
This command requires no firmware change or PHOTONS restart after deployment.

## Reading the reports

    zt photons_nor14 --coefficients ClosedQH1
    pc photons nor14_cal_info
    pc photons nor14_cal_info profile=ClosedQH1 revision=68
    pc photons nor14_cal_info session=ID

Between campaigns, the calibration tables use campaign ID zero. Each
new revision identifies its session and the last source detail of the
accepted minute. The calibration worker saves the report in the same
transaction. A storage error pauses learning, and the last committed
coefficients remain available. Resolve the reported error before restarting
PHOTONS. A missing pinned campaign revision raises a visible fault.
The canonical LAP is unavailable until the pin can be restored. Neither
the current profile nor the fixed weight may replace a missing pin.

The coefficient report reads the latest saved profile. Use the revision
shown by live status in place of 68 to inspect a campaign pin. Replace
ID with a recorded session identifier to retrieve its saved report.

* **wF** is the running mean of accepted visits to that cell. **Last** is
  the latest individual visit, if recorded. ASC minus DESC compares
  observations at the same input value. The two directions remain separate.
* **Repeat** counts cells with at least two visits. SD measures visit
  scatter. SE is SD divided by the square root of the visit count and
  describes the mean under independence. Visits can be correlated.
  **Visit RMS** measures the error of the prior mean at scored revisits.
  Check the count and the grid holes before judging convergence.
* **Matched seconds** require both predictors to return APPLIED,
  INTERPOLATED or CLAMPED in the same second of a completed block.
  **Matched minutes** require both throughout all
  60 seconds. Compare RAW, fixed, q and HIGH1 on those same observations.
  `scores.alpha_ps` also covers complete q minutes when HIGH1 has gaps.
* Check bias, SD, RMS and fitted drift in ps/hour together with matched
  coverage and elapsed span. A small slope can hide a round trip or reflect
  very sparse coverage. Assess a frozen revision on an independent parked
  campaign before drawing conclusions about field stability.
* During a campaign the live report counts APPLIED, INTERPOLATED and CLAMPED
  predictions separately since attachment. It suspends stationary scoring
  because real changes to LAP may be the signal under study. Counts reset
  when PHOTONS restarts.

The service reads the stored visit moments in V3 and V4 profiles and uses
their means immediately. New V5 revisions retain visit history and the
reference. Earlier revisions and previously published laps remain intact.
A V4 publication may have used the latest individual visit. Use its stored
effective weight to reproduce it. Keep the source observations for audits.

## How the grids work

    q = (270.0 mV - LOW1) / (HIGH1 - LOW1)
    wF at a crossing = (L0 - R) / (F - R)
    LAP = R + wF * (F - R)

HIGH1 and LOW1 must come from the current fragment and satisfy ADC checks.
The nominal 270 mV threshold must lie between them. Verify the physical
threshold separately. If LOW1 fails, HIGH1 can still predict independently.
Temperature remains available for thermal control and diagnostics.

| Predictor | Spacing | Reversal from extreme | Largest step between training minutes |
| --- | ---: | ---: | ---: |
| q | 0.005 | 0.0025 | 0.0125 |
| HIGH1 | 1 mV | 0.5 mV | 2.5 mV |

The current second selects the lookup position. A trailing 60-second mean
drives each predictor's direction separately. After a reversal the two
branches blend over 60 seconds. Each branch with a nonzero share must
cover the reading independently. An exact learned point or a position
between two adjacent learned points gives APPLIED.

For a gap, take the two nearest learned means on the same branch.
With one through four consecutive missing levels, interpolate linearly
at the actual signal value. Four missing levels span five intervals
between endpoints (0.025 in q or 5 mV in HIGH1). This gives INTERPOLATED.
A wider internal gap always gives NO_COVERAGE.

Outside a branch's learned range, CLAMPED holds the nearest endpoint
mean for up to four grid steps inclusive (0.020 in q or 4 mV in HIGH1).
For example, if the last rising q level is 0.465, a rising q of 0.485
uses its weight. At 0.486 that branch has NO_COVERAGE. A single learned
level can serve as both endpoints. An empty branch has no coverage.
The report lists these limits separately for each direction.

During a reversal the blend retains its usual shares. If either contributing
branch lacks coverage, q falls back to 0.33 or HIGH1 withholds its comparison,
according to which predictor lacks coverage. Otherwise CLAMPED takes
precedence over INTERPOLATED, which takes precedence over APPLIED.
Warmup and direction checks still run before lookup.

Estimates never become endpoints, visits or samples for SD and SE.
They leave holes visible in the grid. The coefficient report lists
estimated weights separately. A real crossing can fill a hole, and the
next lookup uses the newly committed mean. Campaigns use their pinned
revision throughout.

Training uses the mean of individual q ratios. It interpolates R and F
at crossings between successive minute means, counts at most one visit
per point per confirmed leg and skips separations below 1 ns or weights
outside [0, 1]. Each accepted visit updates the Welford moments once.
Predictions are scored before updating. New coefficients become visible
after commit. See [paired-edge timing](photons_nor14_alpha.md) for the
fallback behavior and payload fields.

## Offline comparison

Select a known stationary interval with the same instrument settings.

    zt photons_nor14 NOR14Cal1 --q --seq-start 104159 --seq-end 108950 --fast

This exploratory replay starts empty, learns from the selected rows in
sequence and writes nothing. It assumes stationarity and does not reproduce
the live parking checks, holdback or campaign pin. `--high1` aliases `--q`.
The separate `--compare` report evaluates fixed models.

## Acceptance

    zt photons_nor14_metrics_test
    zt photons_nor14_production_test
    zt photons_nor14_rolling_test
    zt photons_nor14_campaign_test
    zt photons_nor14_continuity_test
    zt photons_nor14_witness_test
    zt photons_nor14_site_test
    zt photons_nor14_auto_test
    zt photons_nor14_reports_test
    zt photons_nor14_calibration_test
    zt photons_nor14_calibration_test --postgres
    zt photons_nor14_replay_test
    zt photons_nor14_alpha_test
    zt photons_metrics_alpha_test
    zt photons_nor14 --self-test
    zt photons_raw500_test
    zt photons_checkpoint10_test
    zt ten_min_population_symmetry_test --nor12
