# NOR14 Adaptive Calibration technology preview

Pi-only. PHOTONS always publishes the existing RAW LAP, campaign bookends,
and recovery state. The calibration changes only the separate NOR14-alpha
preview. No changes to laser drive, heater, firmware, or physical timing.
Restart PHOTONS and Metrics using the normal deployment procedure. PHOTONS
always boots with learning OFF and the original manual weight default (0.5).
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

## Compare HIGH1 with temperature

For an existing **stationary** campaign, replay both calibrations before
restarting PHOTONS. This reads the saved paired moments and ADC evidence.
It writes nothing, requires no live calibration session and prints to stdout.

    zt photons_nor14 NOR14Cal1 --high1 --sensor pd --fast

The default sensor is BME PD and the default seed is 0.33. Use
`--sensor rtd` for MAX31865 or `--fall-weight` for another seed.
Use `--seq-start` and `--seq-end` to isolate a stationary interval with
unchanged equipment and thermal controls. Each replay starts from empty
curves. A new range starts a new fit. The replay scores each block before
updating and makes the learned revision available for the following block.
Live persistence can delay availability. Use a separate campaign and a
pinned revision for independent validation.

To **watch both live**, stop any active learning session before the planned
PHOTONS and Metrics restart. No firmware update or new campaign is needed.
Confirm the existing campaign is still live, stationary and producing RAW500
paired returns. Start a fresh comparison profile after the restart.

    pc photons nor14_alpha_set fall_weight=0.33
    pc photons nor14_cal_start mode=learn campaign=NOR14Cal1 profile=ClosedPDH1 sensor=pd high1=1 stationary=1
    pc photons nor14_cal_info
    zt photons_nor14_alpha --live 10

Use a new name for the first dual profile. This preserves ClosedPD and
starts both predictors on the same footing. Temperature-only profiles keep
their V1 schema. A dual profile saves both axes together in the existing
PostgreSQL tables as a V2 revision. On resume the profile remembers HIGH1.
Use the same STOP, VALIDATE and FROZEN commands described below with the
dual profile name and a revision containing adjacent nodes on both axes.
Stop learning before moving the car.

* Temperature continues to supply NOR14-alpha. HIGH1 has its own preview
  under `nor14_calibration.high1`. Both use the same R and F and the
  same first eligible temperature minute for the fixed reference. A
  missing ADC reading can never substitute for a temperature or vice versa.
* HIGH1 uses the actual one-second `pd_out.high1_mv` for lookup. The
  existing ADC moment check must pass, with samples present, no busy edges
  and a mean strictly between the rails. An ADC gap clears voltage history.
  HIGH5 and LOW1 do not enter either weight.
* The 11 voltage columns show whole mV around the current HIGH1. ASC means
  voltage rising and DESC means voltage falling, independent of the thermal
  direction. A trailing 60 s voltage mean must move 0.5 mV from its extreme
  to establish or reverse direction. The transition blends over 60 seconds
  where both branches cover the reading. Missing coverage leaves the HIGH1
  prediction blank. Nodes come from directed crossings of adjacent minute
  means with jumps over 2.5 mV breaking the leg. These are starting settings.
* MATCHED reports overlapping applied seconds and complete 60/60 minutes.
  The displayed bias and sample SD are from matched minute means in ps.
  `comparison_seconds` gives the one-second scores and `comparison` gives
  the minute scores. Both use completed blocks, exclude fixed fallbacks,
  and include RAW and fixed-weight controls. RAW uses its own first-minute
  reference. The original alpha rolling windows still use all temperature
  APPLIED seconds. FROZEN makes predictions without stationary scoring.
* Check coverage before ranking scatter. On an independent stationary
  cycle compare bias, SD and the ASC–DESC gap. A change in the actual
  flight time might also affect the scheduled ADC sample. Verify the
  response to a known timing shift before adopting a voltage correction.

## Stationary training

Use the same parked reference site, instrument, comparator, enclosure, and
sensor configuration for all training and stationary validation for a profile.
Use a new profile when those conditions change. Start with a settled minute.
Stationarity is an operator promise. There is no GPS motion interlock.
Leave the drive and timing settings alone during a session.

    tc photons nor14
    pc photons dac_info
    pc photons nor14_alpha_set fall_weight=0.33

If paired acquisition is off, enable it with `tc photons nor14 enable=1`.
Choose a fresh campaign name or use the name of an existing stationary
campaign. Starting a new campaign cuts an active one. Only run the following
START if a new campaign is wanted.

    pc photons start campaign=NOR14Cal1
    sleep 3
    pc photons nor14_cal_start mode=learn campaign=NOR14Cal1 profile=ClosedPD sensor=pd stationary=1
    pc photons nor14_cal_info
    zt photons_nor14_alpha --live 10

The first LEARN creates photons_nor14_calibration and photons_nor14_runs
in the application's PostgreSQL schema (the role needs CREATE there).
No bootstrap or migration runs on startup. Existing profiles resume the
latest committed revision. Use sensor=rtd with a different profile for
MAX31865. Profiles bind the manual seed, sensor, DAC mode/code, timing and
cadence. CAL_START requires a live named RAW500 campaign with paired returns.
A new session starts on subsequent fragment ingress. Manual weight changes
are refused during a session. Stop explicitly before moving, cutting the
campaign, or changing hardware settings.

    pc photons nor14_cal_stop
    pc photons nor14_cal_info profile=ClosedPD

CAL_STOP leaves the ordinary campaign running and restores the manual
preview. Incomplete minutes and rows still waiting for ordinary persistence
do not train after STOP. A submitted complete minute finishes before STOP
returns. Campaign boundaries, DAC writes, producer resets, and database
faults inhibit further learning. Check error, stop the session, then rearm
explicitly. Each activation uses a new session ID. After restarting PHOTONS,
reapply the original seed before rearming. Partial blocks and direction are
always reacquired. Calibration never scans historical campaign rows.

## Validation and field use

For validation, start a separate stationary campaign at the reference site.
For field work, bind FROZEN to the field campaign. Replace 17 below with the
chosen saved revision. Each example assumes that the named campaign is
already live and the manual seed matches. Use one mode at a time.

    pc photons nor14_cal_info profile=ClosedPD revision=17
    pc photons nor14_cal_start mode=validate campaign=NOR14Check1 profile=ClosedPD revision=17 stationary=1
    pc photons nor14_cal_info
    pc photons nor14_cal_stop

    pc photons nor14_cal_start mode=frozen campaign=NOR14Field1 profile=ClosedPD revision=17
    zt photons_nor14_alpha --live 10
    pc photons nor14_cal_stop

VALIDATE refuses campaigns that contributed to that model. It records
prediction errors without modifying coefficients. FROZEN is read-only and
makes no assumption of a constant reference during travel. Neither mode
can follow future revisions. A revision needs adjacent learned nodes.
With a session ID from LEARN or VALIDATE, use
`pc photons nor14_cal_info session=ID` to recover the last full-block report.
The summary tables are independent of campaign retention. Keep source rows
for reproducibility. Retiring campaign rows does not erase learned profiles.

## Interpretation

* The first eligible 60-second block sets a fixed alpha reference L0 from
  the seed weight, and its own RAW reference. These are relative baselines.
  The policy absorbs reproducible stationary path changes, including the
  fiber. It cannot establish absolute flight time.
* The input is a trailing 15-s mean of fresh raw sensor samples. A 60-s
  mean and a 0.05 C excursion identify direction in the live path. Hold
  the last confirmed direction through small fluctuations. Blend across
  60 seconds after a reversal when both curves cover the observation.
* Training uses complete, contiguous, nonoverlapping minutes of committed
  paired observations. Bad race health, pair yield below 99%, stale sensors,
  and gaps break continuity. Infer R and F at each 0.1 C grid crossing
  between adjacent minute means. A change over 0.25 C between minutes breaks
  a leg. A visit counts at most once per node per confirmed leg. Grid points
  from one leg are correlated. A stationary hold cannot create extra visits.
* Each visit solves w = (L0 - R) / (F - R). Skip separations below 1 ns
  and weights outside [0,1]. The stored coefficient is the running mean of
  visit weights. This anchors both curves to one baseline despite the
  R/F offset. It is a reference fit, not a local derivative fit. Every
  update produces a new PostgreSQL revision. Only a successful commit makes
  a revision visible. A learning series can include several revisions.
* Linear interpolation needs neighboring nodes on the selected curve.
  WARMUP, NO_DIRECTION, NO_COVERAGE, SENSOR, HEALTH, PAIRS and FAULT never
  enter adaptive windows. When paired timing exists, these rows show the
  original fixed-weight preview. No edge substitution or extrapolation.
  Expect coverage mostly on revisits. A perfectly steady start cannot
  establish direction. On a cold start wait for coverage before comparing.
* PHOTONS.nor14_alpha contains the actual effective weight and its LAP.
  PHOTONS.nor14_calibration accompanies it with status, session, revision,
  direction, temperature and fixed_ns. Require APPLIED for analysis.
  The tap's --fall-weight argument explicitly requests a local fixed
  computation. The older photons_nor14 --compare report fits no adaptive
  table and always reports fixed-weight models.
* Metrics N counts APPLIED seconds observed by that subscriber. NODES counts
  populated directional cells. VISITS counts accepted crossings. NODE wF SD
  is the nearest node's sample SD across visits. INFO also shows each node's
  prior_error_ps (scored against its previous mean before updating).
  SCORED counts full minutes of applied predictions over eligible minutes.
  BIAS and SD are the mean and sample SD of those minute differences from
  L0. Compare scores.alpha_ps, fixed_ps and raw_ps on the same minutes.
  A missing SD means fewer than two observations. Review seconds by status,
  both directions and independent validation runs before drawing conclusions.
  A small SD over sparse coverage cannot certify a scientific error budget.
