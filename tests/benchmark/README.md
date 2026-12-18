# Reproducible navigation benchmarks

Run the evaluator from an independently reviewed checkout. Keep its revision
and the printed SHA-256 digest outside the candidate checkout. Review a change
to the evaluator or baseline separately. Never refresh a pin to make a failing
candidate pass. Local hashes identify content and do not authenticate the reviewer.

The CI script checks run the [offline tool tests](../tools/test_benchmark.py)
with Ubuntu's NumPy, SciPy and pyproj packages. Full campaigns run separately
with the [pinned Python dependencies](requirements.txt).

## S-02 scorer regression

Use the [PX4 SIH instructions](../system/px4/README.md#s-02-gnss-interruption-and-recovery)
to produce a flight with correction snapshots. From the evaluator checkout,
freeze one run in a new directory. Save the printed digest independently.

```bash
python3 tests/benchmark/baseline.py freeze "$RUN_DIR" "$BASELINE"
python3 tests/benchmark/baseline.py check "$BASELINE" --sha256 "$REVIEWED_SHA256"
```

The frozen flight record fixes command times and status snapshots. The ULog
contains the sensor, estimate and truth streams. The scorer fixes the time
windows and limits. Checking verifies the entire inventory and reproduces the
numerical report in a temporary directory without updating the original run.
A different result, missing input or changed evaluator fails the check.
A fresh closed-loop flight has different inputs and needs its own assessment.
Rechecking an archived flight exercises the scorer only.

## Core attitude regression

Run the [two synthetic cases](test_attitude.cpp) through the native test runner
for AHRS and INS, each with binary32 and binary64. No flight data are needed.

```bash
python3 scripts/verify_tests.py --case TC-SW-CORE-body-motion --case TC-SW-CORE-compass-outage
```

Both use 20 ms steps, fixed zero biases and the existing
[rotating core fixture](../core/test_sequence.cpp) regression limits. Each checked
rotation coefficient must differ by less than 0.01, with quaternion squared-norm
error at most 32 scalar epsilons. Each INS position and velocity component must
stay below 0.02 m and 0.02 m/s in magnitude. Check finite symmetric covariance.

- **Body motion.** Rotate about successive body axes at 0.2 rad/s for one second
  each, then undo them in reverse order. Evaluate the reference matrix directly
  from the three elapsed angles. Check each prediction before supplying endpoint
  observations and again after the two corrections.
- **Compass outage.** The vehicle is stationary. During a one-second outage,
  inject 0.2 rad/s of false yaw rate. Gravity alone must leave the expected yaw
  drift visible. Reject a NaN field without changing state or covariance. The
  first healthy field must reduce the absolute yaw quaternion component. After
  one second of healthy corrections, check against the stationary orientation.

These are finite synthetic core regressions. They leave the separate frozen
six-case navigation baseline and its service and accuracy criteria unchanged.

## Portable INS regression

The [250 Hz profile](../../docs/spec/profiles/px4-sih-250hz.md) provides the
PX4 Matrix headers, timing and deployment configuration. This host test runs
[InsSession](../../docs/spec/requirements/runtime/ins-session.md) directly with
binary64, direct IMU and generated arithmetic. It exercises neither PX4 flight
control nor a physical sensor. Use GCC 11 and a configured PX4 host tree from
the [PX4 setup guide](../../apps/px4/README.md#setup-and-build).

```bash
python3 -m pip install -r tests/benchmark/requirements.txt
python3 tests/tools/test_benchmark.py
python3 tests/benchmark/run.py freeze "$INS_BASELINE" --px4 "$PX4_ROOT"
```

Review the six runs before retaining the last printed line as the baseline
digest. To test a different checkout, run the following from the original
evaluator. Use a new output directory for every attempt.

```bash
python3 tests/benchmark/run.py compare "$INS_BASELINE" \
    --sha256 "$INS_SHA256" --px4 "$PX4_ROOT" \
    --candidate "$CANDIDATE" --output "$RESULTS"
```

Only the candidate's included estimator headers may vary. The build record
identifies the compiled headers, executable, compiler version, flags and
numerical package versions. A changed profile, host header set or evaluator
requires separate review. The digest check assumes a trusted evaluator and
cooperative local processes. It does not sandbox candidate code.

| Exit | Meaning |
|---|---|
| 0 | Freeze completed or all six traces and scores reproduced exactly |
| 1 | Invalid evidence, execution failure or scenario check failed |
| 2 | Changed output needs review. Inspect candidate minus reference in `comparison.json`, then inspect both `scores.json` files and the raw traces |

Exact reproduction detects change. A changed last bit does not by itself
establish a performance regression. Freezing records a development reference
and grants no new physical accuracy budget.

Both commands enforce the [noiseless peak limits](../../docs/spec/verification/navigation-benchmark.md#current-output-and-service)
before accepting a freeze or comparing traces. A violation leaves the raw
traces and scores for inspection and exits with code 1.

### Inputs and scoring

- [Trajectory generation](trajectory.py) starts stationary at 25° N, 120° E,
  zero ellipsoid height. It accelerates north from 18 to 26 s to 12 m/s.
  The straight case continues north. The turn case follows a level 90° right
  arc from 31 to 36 s and continues east. Time stamps in the files start at
  1,000,000 µs. Scenario times are elapsed from that epoch.
- Both paths use noiseless 250 Hz integrated IMU, 50 Hz magnetic field and
  10 Hz GNSS with zero delivery delay. Omit 0, 50 or 100 fixes after the
  common 31 s fix. First returns are at 31.1, 36.1 and 41.1 s respectively.
  The [host driver](ins.cpp) receives only sensor and context records. It uses
  normal startup, synthetic quality metadata, no pressure input and a constant
  north/down field of 20/40 µT. The motion assumes constant gravity, a fixed
  initial tangent frame, zero geoid separation and no Earth rotation.
- [Scoring](score.py) checks every current output from 17 through 56 s,
  the delayed fusion clock, GNSS admissions and selections, and unchanged
  traces through the common fix. It checks [capability](../../docs/spec/requirements/runtime/ins-capabilities.md)
  withdrawal and recovery separately from [corrections and resets](../../docs/spec/requirements/runtime/gnss/lifecycle.md)
  using the session's [diagnostics](../../docs/spec/requirements/runtime/diagnostics.md).
- Fixed comparison windows are [17, 31], (31, 41], (41, 51] and (51, 56] s
  for every run. The interruption window also applies to uninterrupted controls.
  Errors include withdrawn estimates for diagnostics. Separate valid-only 3D
  metrics require both horizontal and vertical availability. Report time lost
  and the longest gap independently. Each of the six attitude, position
  and velocity components also has its own valid-sample statistics. Equal
  weighting uses the required uniform 4 ms grid.
- On interrupted traces, report the error just before the first returned
  fix, the first limit crossing during loss, and the delay to first valid
  3D service after withdrawal measured from that fix. Report the start
  epoch of uninterrupted valid, in-limit service through the final sample.
  This observed suffix does not impose a recovery dwell time. Count valid
  over-limit samples and their held duration across the whole scoring window.
  A final-sample violation has zero duration and still fails the peak check.
- On this aligned tape each counted correction, rejection or reset must
  identify the fix at the fusion epoch. A reset and correction may share a
  fix. The trace has no full pre-gate innovation covariance for NIS.
- Position uses PROJ to map the output back to the initial tangent frame.
  Velocity, tilt and heading use instantaneous local NED. The scorecard retains
  RMSE, nearest-rank absolute P95, peak and epoch, and signed endpoint where
  applicable. The test does not establish real-world accuracy, covariance
  calibration or AHRS coverage.

### Pre-gate innovations

Use a 56-second direct-input tape from the six scenarios and a new output directory.

```bash
python3 tests/benchmark/nis.py "$INS_BASELINE/straight-0.txt" "$NIS_OUTPUT" --px4 "$PX4_ROOT"
```

The [scorer](nis.py) retains the build identity, input digest and raw trace.
Each scored evaluation includes the outcome and one normalized innovation
squared (NIS) per axis. Rejections remain in the sample. Missing output,
invalid gates or inconsistent counters prevent a score. A successful run
establishes trace consistency only. Use the original evaluator revision
for previously sealed collections, since adding a driver mode changes its hash.

## Recovery during sustained turns

Use the [same host setup](#portable-ins-regression) for the separate
[turning experiment](turns.py). Choose a new output directory.

```bash
python3 tests/benchmark/turns.py "$TURN_RESULTS" --px4 "$PX4_ROOT"
```

After the common straight approach, fly three level figure eights from 31 to
151 s, then continue north for 30 s. Each 20 s circle covers one full rotation
at 12 m/s. The analytic IMU includes the lateral acceleration of the turn.

Cross continuous GNSS or a 10 s gap after 61 s with normal, missing or fourfold
magnetic field on (58, 78] s. Each of the six sensor tapes runs twice on the
same binary, first with the profile default and then with gravity aiding
disabled. Gravity in the motion model is unchanged. The two extra trace
columns report the actual aiding setting and cumulative gravity corrections.
`gravity.before_return` counts corrections on the delayed fusion clock between
the last pre-gap fix and the first returning fix, excluding both endpoints.

The turn trace includes delayed snapshots on GNSS resets. Each
`reset_errors` entry compares the completed state and the current output
against truth at their respective timestamps. Reset and availability can
occur on different ticks.

Check [service and recovery](../../docs/spec/verification/navigation-benchmark.md#recovery-during-sustained-turns)
before interpreting errors. In `scores.json`, compare the raw 3D error at first
horizontal recovery with the first usable 3D error under `position.recovery`
and `velocity.recovery`. Each group reports peaks and distributions for the
first second, all later available samples and the final five seconds.
Keep subsequent unavailable sample counts and the full raw trace visible. These measurements have no approved
accuracy limit. Preserve the tapes, traces and manifest for review.

## Recording inventory

Check the [physical benchmark plan](../../docs/spec/verification/dataset-admission.md)
before opening recordings. The checker reads only a JSON array of metadata.
Keep a cumulative inventory including previous assignments and derivatives.

```bash
python3 tests/benchmark/admission.py "$MANIFEST"
python3 tests/benchmark/admission.py "$MANIFEST" --sha256 "$REVIEWED_SHA256"
```

Each entry contains these fields. Use lowercase SHA-256 for all fingerprints.

| Field | Value |
|---|---|
| `id`, `revision`, `family` | Unique recording name, source version and shared experiment group |
| `split`, `exposed` | `calibration`, `development`, `regression` or `validation`, and a boolean for prior developer exposure |
| `inputs` | Signal name to nonempty list of channel hashes including raw ancestors. Include channels used at initialization. |
| `evidence` | Evidence hashes for `rights`, `profile`, `calibration`, `timing`, `frames` and `diversity`. Record archive and member hashes and the provenance of frozen calibration parameters. |
| `claims` | Each intended quantity maps to a `reference` channel lineage and an `evidence` object with `independence`, `mask`, `uncertainty` and `criteria` hashes. |

Claim keys are `tilt`, `heading`, `horizontal_position`, `vertical_position`,
`horizontal_velocity` and `vertical_velocity`. Use JSON `null` for unavailable
references or evidence hashes. A shared reference and input ancestor blocks
that quantity. Missing common evidence affects every claim on the recording.

Exit 1 rejects invalid metadata, exposed validation data, cross-split overlap
or a changed manifest. Exit 2 reports missing pins or unresolved claims.
Exit 0 confirms only structural completeness under the supplied pin. The
owner must check evidence files, historical assignments, omitted channels
and access controls separately.

## Producer checks

Run `python3 tests/benchmark/producer.py "$IMU_CSV" --hz 250` on one ordered
stream in the common monotonic clock. Use integer microseconds in the required
`sample_us` column and, where available, `angle_us`, `velocity_us` and
`arrival_us`. Keep a digest of the original and the clock transformation.
Leave unknown periods and arrivals blank. Publication time cannot stand in
for arrival. No field is inferred from nominal rate or endpoint spacing.

The [screen](producer.py) reports direct, held, incomplete and rejected
adjacent intervals under the [direct profiles](../../docs/spec/profiles/sensor-input.md).
Each pair requires two usable endpoints. A known violation takes precedence
over missing metadata. Count the held part only for a bounded gap. Check
every full rolling span against 200–300 ms independently, even in incomplete
records. Do not infer uninterrupted operation by summing valid intervals.
This diagnostic never resamples, starts a session or approves a deployment.

For selected observations, compare the stored selection with the raw time
less residual delay and the frozen half-period. Report delivery age and
selection age separately. Bound mismatch to physical time by adding absolute
alignment, synchronization and residual-delay errors, without cancellation.
Multiplying by speed, acceleration or angular-rate bounds gives only the
timing contribution at the same point in compatible axes. Add independent
reference and mounting uncertainty before any accuracy decision.

For white raw samples with declared variance, convolve normalized producer
FIR coefficients with the interval average. The squared coefficient norm
scales mean variance. The overlapping dot product determines adjacent
covariance. Multiplying mean variance by duration squared gives increment
variance. Calculate each channel over its actual interval. A nonzero lag
covariance needs a separate correlation analysis. This conversion does not
apply to an unspecified spectral density or to the separate
[bias driving noise](../../docs/spec/requirements/core/process-noise.md).

## Geographic and model sensitivity

Use a fresh output directory with the [same INS driver](#portable-ins-regression).
Run `python3 tests/benchmark/envelope.py "$RESULTS" --px4 "$PX4_ROOT"`.
The [route definitions](envelope.py) prescribe east or west travel at constant
latitude and ellipsoidal height across the dateline. A 2.5 s ramp reaches 50,
95 or 100 m/s. Selected runs add a half-second 180 or 360 deg/s yaw pulse.
These are kinematic stimuli. A declared endpoint at a profile limit does not
ensure the estimated point or the delayed state stays inside it.

All five input models include transport around the parallel and its inward
acceleration. Compare constant gravity and zero Earth spin against isolated
gravity, gyroscope spin, Coriolis and combined inputs. Gravity uses
[normal gravity and the height expansion](https://ahrs.readthedocs.io/en/latest/geodesy/wgs84.html#normal-gravity-above-the-surface)
with negative heights extrapolated for stress tests. The ideal gyro measures
the sum of Earth and transport rates along the polar axis plus body rotation.
For signed east speed `v`, polar-axis distance `rho` and spin `omega`, the
inward acceleration in the combined specific force is `v²/rho + 2 omega v`.
The synthetic geoid separation, sensor biases and sensor noise are zero.
The estimator receives only observations and context. No compensation is added.

Cross six routes and five models with the three GNSS schedules. Four more
routes use the combined model to separate latitude, height and speed limits
from an interior control. Compare service, ECEF distance, local velocity,
attitude, estimated biases and working-frame changes in `scores.json`.
Bias and frame samples use completed fusion seconds. Other quantities use
current output. Compare `mapping` with `service.global`. The first tracks
whether geographic coordinates can be computed. The second tracks whether
the estimator grants global position. Count fallback epochs but exclude their
axes from geographic comparisons. Keep raw and valid-only errors separate. A missing score means
no comparable sample. Success checks execution, common prefixes, GNSS
admission/selection and clock integrity. The noiseless regression limits do
not apply to these different motions. Preserve the printed manifest digest.

Use the [frame profile](../../docs/spec/profiles/px4-origin-rebasing.md)
for fixed-map distortion, datum limits and out-of-domain behavior. The
[repeated transaction test](../../docs/spec/verification/tests/runtime/origin-rebasing.md)
isolates long-distance coordinate transport from filter drift. None of
these checks establishes a geographic operating radius or a physical budget.

## Monte Carlo covariance assessment

Use the same host setup. Select a model and two new directories per campaign.
Collection records the model and seeds before execution and prints a SHA-256
digest of the completed bundle. Save that digest independently as `MC_SHA256`.
Use the same evaluator revision to score it. A changed collector requires a
separate bundle and review.

| Model | Question |
|---|---|
| `stress` (default) | What happens when filter weights are used directly as independent sensor errors? |
| `correlated` | With the same random draws, what changes when startup biases and GNSS position increments follow the recorded scales? |
| `log-scaled` | On independent seeds, what happens when magnetic and velocity noise also use recorded scales? |
| `independent-after-ramp` | With the same startup as `log-scaled`, how sensitive are the estimates to persistent GNSS position errors? |

```bash
python3 tests/benchmark/monte_carlo.py "$MC_RUN" --model correlated --px4 "$PX4_ROOT" --jobs 8
python3 tests/benchmark/nees.py "$MC_RUN" --sha256 "$MC_SHA256" --output "$MC_REPORT" --jobs 8
```

Each collection runs 1,536 sessions. Allow about 3 GiB for traces and bias histories.
Use `--candidate` on the collector to select other estimator headers. For a
smoke test, add `--pilot` to collect six separate seeds. A pilot always leaves
the statistical comparisons incomplete.

To [isolate position correlation](../../docs/spec/verification/navigation-benchmark.md#isolating-gnss-position-correlation),
run both `log-scaled` and `independent-after-ramp` with separate directories and
pins. Check that both `build.json` files match. Compare the same scenario,
epoch and state group in both reports. The scorer regenerates each planned
sensor input and bias history to detect mislabeled trials.

The [campaign design](../../docs/spec/verification/navigation-benchmark.md#monte-carlo-campaign)
defines input distributions, delayed epochs, group scores and review limits.
The model changes the synthetic observations only. Estimator settings, service
windows and statistical thresholds stay fixed. Never pool or substitute results
across models. Raw logs are unnecessary for running these synthetic fixtures.
The driver records current outputs as usual. With `--snapshots`, lines beginning
with `#` also record the delayed state, covariance and working frame at whole
fusion seconds. Times in the files include the 1,000,000 µs starting offset.

Inspect `report.json` for service failures and all 144 comparisons. A high
score indicates larger errors than the covariance predicts. A low score
indicates smaller errors. The six scenario files retain per-seed results,
including unavailable estimates.
Collector success only establishes driver completion. Scoring exits with 1
for execution, evidence or required-service failures or incomplete comparisons,
2 for statistical excursions alone, and 0 when all criteria are met. A failed
service check does not exclude otherwise usable delayed states from NEES.

## Recorded service coverage

After a [replay](../../docs/guides/validation-data.md), inspect each capability
separately with the replay profile's maximum step in microseconds.

```bash
python3 tests/benchmark/service.py "$RESULT_DIR/status.csv" --max-step-us 50000
```

Each status applies until the next sample in its segment. The last sample
has zero duration but remains visible in the counts and loss events. Report
the time between segments separately. Missing rows before the first output
or after the last require a separate comparison with the source schedule.

With independent, time-matched truth, use `service.accuracy` on one continuous
segment per capability. It weights RMSE and absolute-error p95 by usable
duration and retains instantaneous peaks. No usable duration gives null
duration-based statistics. Supply an error limit only for a profile with
a defined bound. Service coverage alone establishes no physical accuracy.

For matched-input studies, first verify the delivered sensor tapes, units,
configuration and truth alignment independently. Pass the expected publication
timeline and two tuples of sample times, usable flags and errors to
`service.paired`. Report each estimator's own score alongside both scores
during common service. The `first_only` and `second_only` scores show how
accurate each estimate was while its peer was unavailable. Together with
common service and `neither_us`, these durations partition the entire grid.
A different delayed fusion schedule needs its own
truth comparison. Never relabel delayed samples as current output or treat
two closed-loop flights as identical sensor inputs.
