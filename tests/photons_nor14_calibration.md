# NOR14 Adaptive Calibration technology preview

Pi-only. PHOTONS always publishes the existing RAW LAP, campaign bookends,
and recovery state. The calibration changes only the separate NOR14-alpha
preview. No changes to laser drive, heater, firmware, or physical timing.
For a Metrics-only display update, quit and reopen Metrics. The PHOTONS
campaign and calibration session can keep running. Restarting PHOTONS
itself turns learning OFF and restores the manual weight default (0.5).
The profile remains in PostgreSQL across restarts.

## Acceptance

Run from the zpnet environment. The PostgreSQL tests use connection-local
temporary tables. The first test also works offline with SQLite.

    zt photons_nor14_calibration_test
    zt photons_nor14_calibration_test --postgres
    zt photons_nor14_replay_test
    zt photons_nor14_alpha_test
    zt photons_metrics_alpha_test
    zt photons_nor14 --self-test
    zt photons_raw500_test
    zt photons_checkpoint10_test
    zt ten_min_population_symmetry_test --nor12

## Compare q with HIGH1 before restarting

Run this on the Pi with the patched code and a stationary interval. The
second command includes any later returns from the same campaign. Use it
only while the instrument remains stationary with unchanged settings.

    zt photons_nor14 NOR14Cal1 --q --seq-start 104159 --seq-end 108950 --fast
    zt photons_nor14 NOR14Cal1 --q --seq-start 104159 --fast

Replay reads paired timing and ADC evidence and prints to stdout. It starts
empty, scores predictions before each update, and writes nothing. Each new
revision is available for the next block. Live persistence can introduce
a delay. The default seed is 0.33. Use `--fall-weight` for another seed.
`--high1` is an alias for `--q`. Omit `--sensor` in this mode. Ordinary
thermal reports still accept `--sensor pd` and `--sensor rtd`.

## Start a stationary q profile

Keep the car parked at the same reference site. Use stable settings for
the optical path, enclosure, threshold, drive and timing. Stationarity is
an operator promise. There is no GPS motion interlock. Stop the existing
learning session before restarting PHOTONS and Metrics.

    pc photons nor14_cal_stop

After the restart confirm that NOR14Cal1 is still active and producing
paired RAW500 seconds, then set the seed and start or resume a profile. Use the
actual live campaign name. There is no need to cut the campaign. If the
Teensy was also restarted, check paired acquisition and re-enable it with
`tc photons nor14 enable=1` if needed.

    tc photons nor14
    pc photons dac_info
    pc photons nor14_alpha_set fall_weight=0.33
    pc photons nor14_cal_start mode=learn campaign=NOR14Cal1 profile=ClosedQH1 sensor=q stationary=1
    pc photons nor14_cal_info
    zt photons_nor14_alpha --live 10

q is the primary NOR14-alpha predictor. HIGH1 always runs alongside it.
BME PD and MAX31865 remain in telemetry and thermal control. Their readings
and sensor ages play no role in this calibration. RAW continues unchanged.

The first LEARN creates photons_nor14_calibration and photons_nor14_runs
if absent. Existing installations reuse those PostgreSQL tables without
migration. V1 and V2 temperature profiles remain available through INFO,
for example `pc photons nor14_cal_info profile=ClosedPDH1`. They are
read-only. Both q and HIGH1 use the same reference and persist together.
Only committed revisions can be resumed. The profile binds the
nominal threshold, grids, seed, DAC mode and code, HIGH delay and cadence.
Use a different profile after changing the apparatus or reference site.

A new session starts on subsequent fragment ingress. Manual weight changes
are refused during a session. Stop explicitly before moving, cutting the
campaign, or changing hardware settings.

    pc photons nor14_cal_stop
    pc photons nor14_cal_info profile=ClosedQH1

CAL_STOP leaves the ordinary campaign running and restores the manual
preview. Incomplete minutes and rows still waiting for ordinary persistence
do not train after STOP. A submitted complete minute finishes before STOP
returns. Campaign boundaries, DAC writes, producer resets, and database
faults inhibit further learning. Check error, stop the session, then rearm
explicitly. Each activation uses a new session ID. After restarting PHOTONS,
reapply the original seed before rearming. Partial blocks and direction are
always reacquired. Calibration never scans historical campaign rows.

## Current weights and visit history

    zt photons_nor14 --coefficients ClosedQH1

The report reads the latest committed profile while learning or stopped.
Each q and HIGH1 bucket has independent ASC and DESC histories. The wF
columns show the coefficients used for interpolation. Mean, sample SD
and SE describe the full history of accepted visits. The final columns
compare ASC minus DESC for the current coefficients and the historical
means separately. Missing directions have no difference.

V3 saved the running mean and Welford moments. Its active weight remains
that mean until a new visit replaces it. The first update saves a new V4
revision without changing the reference, counts or previous revisions.
FROZEN and VALIDATE still reproduce a pinned V3 profile. Update PHOTONS,
Metrics and the report together before resuming learning. Older software
cannot read a V4 revision.

## Validation and field use

For validation, start a separate stationary campaign at the reference site.
For field work, bind FROZEN to the field campaign. Replace 17 below with the
chosen saved revision. Each example assumes that the named campaign is
already live and the manual seed matches. Use one mode at a time.

    pc photons nor14_cal_info profile=ClosedQH1 revision=17
    pc photons nor14_cal_start mode=validate campaign=NOR14Check1 profile=ClosedQH1 revision=17 stationary=1
    pc photons nor14_cal_info
    pc photons nor14_cal_stop

    pc photons nor14_cal_start mode=frozen campaign=NOR14Field1 profile=ClosedQH1 revision=17
    zt photons_nor14_alpha --live 10
    pc photons nor14_cal_stop

VALIDATE refuses campaigns that contributed to that model. It records
prediction errors without modifying coefficients. FROZEN is read-only and
makes no assumption of a constant reference during travel. Neither mode
can follow future revisions. Each predictor needs two adjacent
learned nodes on at least one branch.
With a session ID from LEARN or VALIDATE, use
`pc photons nor14_cal_info session=ID` to recover the last full-block report.
The summary tables are independent of campaign retention. Keep source rows
for reproducibility. Retiring campaign rows does not erase learned profiles.

## What the predictors measure

For each eligible second compute the dimensionless threshold fraction

    q = (270.0 mV - LOW1) / (HIGH1 - LOW1)

The shared threshold constant is nominal. Verify the physical comparator
setting separately. Both inputs come from this fragment's PD OUT record.
HIGH1 must agree with the ADC moments and the voltage witness, with no busy
edges. LOW1 must agree with its independent prelaunch median-of-three
moments. Sample counts can differ. Neither value can be at an ADC rail.
HIGH5, LOW5 and temperature never substitute for a missing input.

* Require LOW1 < threshold < HIGH1. A missing or inconsistent voltage
  produces ADC and a failed crossing condition produces THRESHOLD. In
  either case q has no value, its direction history restarts, and it cannot
  train across the gap. HIGH1 can still run when only LOW1 is unavailable.
  If HIGH1 is missing both predictors must reacquire direction.
* Lookup uses the current second. The trailing 60-second mean establishes
  direction. ASC means the predictor itself is increasing. For example,
  q can rise as HIGH1 falls. The last confirmed direction persists inside
  the deadband. After a reversal, blend over 60 seconds where both branches
  have coverage. The two grids have independent visits and coefficients.

| Predictor | Grid spacing | Reversal from extreme | Break leg above this change between minute means |
| --- | ---: | ---: | ---: |
| q | 0.005 | 0.0025 | 0.0125 |
| HIGH1 | 1 mV | 0.5 mV | 2.5 mV |

At 146 mV swing, a 0.005 step corresponds to a 0.73 mV vertical translation
of the whole waveform. These settings are starting values for testing.
Metrics keeps the effective weights and preview laps in the one-second
race table. For calibration progress use `pc photons nor14_cal_info`.
Use `zt photons_nor14 --coefficients ClosedQH1` for the directional grids,
visit counts and signed ASC-DESC weight differences at shared nodes.

## Interpretation

* The first eligible minute containing both inputs sets a fixed alpha
  reference L0 from the seed weight and a separate RAW reference. These
  are relative baselines. Learning absorbs repeatable changes of the parked
  instrument, including its fiber. It cannot establish absolute flight time.
* Training uses contiguous, nonoverlapping 60-second blocks of committed
  paired observations. Bad race health, pair yield below 99% and sequence
  gaps break continuity. Average the 60 individual q ratios within a
  complete minute. Infer R and F at each grid crossing between adjacent
  minute means. Count at most one visit per node per confirmed leg.
  Neighboring nodes on one leg are correlated.
* Each visit solves w = (L0 - R) / (F - R). Skip separations below 1 ns
  and weights outside [0,1]. Score the previous active coefficient first.
  Each accepted crossing replaces that node's active coefficient and adds
  its weight once to the node's Welford moments. The new value becomes
  visible only after its PostgreSQL revision commits. The old mean makes
  a useful comparison when checking how much the latest visit moved.
* Linear interpolation needs neighboring nodes on the selected curve.
  WARMUP, NO_DIRECTION, NO_COVERAGE, ADC, THRESHOLD, HEALTH, PAIRS and
  FAULT never enter adaptive windows. When paired timing exists, these
  rows show the fixed preview. No edge substitution or extrapolation.
  Expect coverage mostly on revisits. A perfectly steady start cannot
  establish direction. On a cold start wait for coverage before comparing.
* PHOTONS.nor14_alpha contains the actual effective weight and its LAP.
  PHOTONS.nor14_calibration accompanies it with status, session, revision,
  direction, q, threshold_mv, low1_mv and fixed_ns. The independent
  HIGH1 preview lives under nor14_calibration.high1. Require APPLIED
  separately for each. Gaps in q leave the effective weight at the seed.
  A missing HIGH1 prediction has no weight or lap.
  The tap's --fall-weight argument explicitly requests a local fixed
  computation. The older photons_nor14 --compare report fits no adaptive
  table and always reports fixed-weight models.
* In CAL_INFO, `nodes` counts populated directional cells and `visits`
  counts accepted crossings. `weight_sd` is the nearest node's sample SD
  across visits in the selected direction. `weight_se` is the SD divided by
  the square root of the visit count. Both require at least two visits.
  Correlated visits can make SE optimistic.
  These statistics do not measure the uncertainty of the newest weight,
  an interpolation or a blended LAP. INFO includes current_wf, weight
  (n, mean, sd, se) and prior_error_ps for each node.
  `scored` counts full minutes of applied predictions over eligible minutes.
  `bias_ps` and `sd_ps` give the mean and sample SD of those differences from
  L0. Compare scores.alpha_ps, fixed_ps and raw_ps on the same minutes.
  A missing SD means fewer than two observations. Review seconds by status,
  both directions and independent validation runs before drawing conclusions.
  A small SD over sparse coverage cannot certify a scientific error budget.
* `comparison_seconds` scores only seconds when both apply in completed
  blocks. `comparison` requires both predictions for all 60 seconds.
  Compare q_ps, high1_ps, fixed_ps and raw_ps on this matched population.
  `scores.alpha_ps` covers q on its own.
  FROZEN produces predictions without stationary scoring.
* Compare bias, scatter, coverage and direction gaps on an independent
  stationary campaign before ranking predictors. A real delay could shift
  the scheduled HIGH1 sample along the waveform. Test with a known timing
  shift on the instrument before adopting a correction for field science.
