# Synthetic INS benchmark acceptance

**Status:** Draft

**Scope:** Host regression of [R-INS-SESSION](../requirements/runtime/ins-session.md).
The benchmark owns these limits under the
[application acceptance boundary](../requirements/runtime/ins-capabilities.md#application-acceptance-boundary).
They do not qualify flight modes, real sensors or
[S-02](px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery).

**Setup:** Use the [pinned 250 Hz host profile and input recipe](../../../tests/benchmark/README.md#portable-ins-regression).
Cross straight travel and a level turn with 0, 5 and 10 s GNSS interruptions.
Start each session normally. Give the estimator only sensor and context data.
Freeze truth, required-service windows and scoring independently of the candidate.

**Regression:** Repeat the six noiseless cases after changes to the estimator,
profile or evaluator. Repeat the statistical campaign for a covariance calibration
claim. Review changes to the evaluator, data model or baseline independently.
Exact reproduction cannot override a failed acceptance check.

## Current output and service

Check all 9,751 current output epochs from 17 through 56 s inclusive, at 4 ms
intervals. Keep withdrawal, reset and recovery samples. Evaluate service first.

- Require tilt and heading throughout. Require horizontal and vertical position,
  horizontal and vertical velocity, and global position through 31 s and from
  51 s onward, or throughout if GNSS is uninterrupted. Retain the
  [GNSS correction and recovery checks](../../../tests/benchmark/score.py).
  Missing, duplicate, off-grid or non-finite output and any loss of required
  service fail the case.
- Report raw error through outages, horizontal and vertical errors, time
  unavailable and longest gap per capability. Never substitute zero for an
  unavailable estimate. A missing or unusable reference leaves the affected
  comparison inconclusive and cannot erase an observed failure.
- For each quantity separately, apply its 3D limit whenever both its horizontal
  and vertical components are available. Retain directional errors during partial
  service. Do not apply a 3D decision to an incomplete vector.

For the **six noiseless cases only**, compare the unrounded Euclidean norm of
estimate minus truth at each matching epoch. Use absolute limits with zero
relative tolerance. Equality passes. One larger error fails the case regardless
of RMSE, duration or agreement with a frozen trace.

| Quantity | Comparison frame | Maximum error | Basis |
|---|---|---|---|
| Position | Fixed initial tangent frame | 0.048 m | Distance at 12 m/s in 4 ms |
| Velocity | Local NED at the reference point | 0.0151 m/s | Speed-vector change over 4 ms at 12 m/s in a 90° turn over 5 s, rounded up |

These are regression limits on the scale of one sample of motion. A timing
error can produce a smaller residual, so the clock checks remain independent.

## Recovery during sustained turns

The [paired turn experiment](../../../tests/benchmark/README.md#recovery-during-sustained-turns)
uses a separate 181 s motion. Check every current epoch from 17 s onward and
the corresponding delayed clock. Identical sensor prefixes under the same
gravity setting must produce identical output up to each fault.

- Require tilt throughout. With continuous GNSS require translation throughout.
  For a GNSS outage require translation through the final pre-loss fix and for
  the last five seconds. Horizontal position and velocity must be withdrawn
  before the returning fix and cannot recover before their own correction or reset.
- Match each magnetic correction to a delivered compass sample on the delayed
  fusion clock. This exact match assumes the zero-delay, grid-aligned 50 Hz
  input used here. With normal input require heading throughout. With missing or strong
  field require withdrawal during the affected fusion interval, no magnetic
  correction in that interval, no heading restoration before a later magnetic
  correction, and restored heading for the last five seconds.
- Record error at the first horizontal recovery separately from later error
  and from peak error over valid 3D samples. For position and velocity separately,
  start the recovery clock at the first jointly valid horizontal and vertical
  output at or after the returning fix. Score valid samples in the first second
  (excluding its upper endpoint), the remaining valid samples and the last
  five seconds (excluding the lower endpoint). Report unavailable samples after
  restoration separately. The last five seconds must have uninterrupted service.
- Match changes in GNSS position or velocity reset counters to a single
  completed state per output epoch. Evaluate that state against truth at
  fusion time and the published estimate against truth at output time.
  Simultaneous resets share a snapshot. Reject missing, duplicated or
  incorrectly timed snapshots. An accurate delayed reset alone cannot
  establish the accuracy of the first usable output.
- Reconcile the requested gravity setting with diagnostics. Check cumulative
  gravity corrections for unit increments or holds and require zero when disabled.
  A gravity-on outage control must exercise a correction strictly between the
  last pre-gap and first returning fix on the delayed fusion clock.
  Do not transfer the short-trajectory limits or select a gravity policy from
  this comparison alone.

### Checks shared by both experiments

Use the [staged profile](../profiles/staged-ins.md) on the delayed fusion clock.
On these tapes there is no alternative translation source. Five seconds after
the last possible GNSS fix, translation must be unavailable until new support
arrives. With no usable magnetic field, heading must expire within one second
of the last possible magnetic correction. Check equality at both boundaries.
Retained geographic coordinates cannot grant global position without usable
horizontal position. Every nonzero GNSS evaluation or reset timestamp must
identify a delivered fix no later than the fusion epoch, including rows where
the event counters are unchanged.

## Delayed state and covariance

At each selected **completed fusion epoch**, pair the delayed nominal state
and full covariance with truth at the same time, reference point and frame.
Check the session, frame and [clock identities](../requirements/runtime/diagnostics.md#time-binding)
after all corrections and resets. The current predictor output has a different
epoch. Pairing it with the delayed covariance, even by relabeling its time,
invalidates the comparison.

Form the [INS error](../requirements/core/state.md#ins-true-state-relationship)
as truth minus nominal for additive states. For attitude use the principal
rotation vector of the inverse nominal rotation composed with the true rotation,
in body coordinates. Equivalent quaternion signs shall give the same error.

Require exactly one output at the matching fusion time and exactly one at
the corresponding current time. The driver emits clocks, counters, identities
and flags as unsigned decimal integers. Validate these fields before conversion
to binary64. Reject fractional tokens and values at or above 2⁵³, where
neighbouring integers can alias. Check flag values separately.

Compute normalized estimation error squared (NEES) by solving `P x = e` and
taking `eᵀ x`. Here `e` is the error being tested and `P` its covariance.
The offline scorer scales the binary inputs to integers and eliminates
`P` from the bordered matrix with rows `[P, e]` and `[eᵀ, 0]`. Each leading
minor of `P` must be strictly positive. The negative Schur complement gives
the score after undoing the scale. Only the final quotient rounds to binary64.
This tests the recorded covariance and error, including any upstream rounding.

- Test position, velocity, attitude, accelerometer bias and gyroscope bias
  separately using their respective 3 × 3 principal covariance blocks.
- Test the joint 15-dimensional error with the full 15 × 15 covariance.
  Keep all cross-covariances. Summing the five marginal scores loses them.

As a control, use unit variances and a single correlation of 0.5 between the
first position and velocity axes. Set both corresponding errors to one standard
deviation and all other errors to zero. Each affected marginal NEES is 1.
The joint NEES is 4/3, since the error lies along the eigenvector with
eigenvalue 1.5 in standardized coordinates.

Retain all trials irrespective of published capability. Missing or mismatched
truth, an undefined error coordinate, non-finite inputs or a covariance that
cannot support a positive-definite solve leave the affected statistic
inconclusive. Report the cause and any independent contract failure. Do not
regularize, use a pseudoinverse or reduce the dimension to obtain a score.

## Pre-gate innovations

For the [direct 250 Hz driver](../../../tests/benchmark/README.md#pre-gate-innovations),
use the innovation before limiting or rejection and the corresponding diagonal
of the innovation covariance. For each axis compute `NIS_i = r_i² / S_ii`.
Retain the evaluation order and the outcome, including rejected measurements.
Record horizontal GNSS position, NED velocity, GNSS height and body magnetic
field separately. Check the reported ratio against the profile gate (5 for
GNSS and 3 for the magnetic field) and reconcile cumulative counts at each
tick. Match the sensor, source generation and delayed assessment epoch.
On the aligned tape the raw and fusion times coincide.

A rejected observation must exceed the gate on at least one axis. A corrected
observation may exceed it only for [vertical limiting](../requirements/runtime/gnss/vertical-recovery.md).
The trace can rule out impossible outcomes but cannot establish the vertical
health condition that authorized limiting. A check without a correction
attempt does not imply acceptance or rejection.

The driver exposes no off-diagonal innovation covariance. Correlated axes
cannot be combined into a joint statistic by summing their marginal scores.
A valid trace alone establishes neither independence nor calibration.

## Monte Carlo campaign

Before execution, freeze the generator revision, random streams, seed list,
initial-error model and sensor distributions. Specify units, correlations,
per-sample variances and noise densities at their actual sample intervals.
Vary IMU, magnetic and GNSS measurement noise, both IMU bias random walks and
initial errors consistently with the profile. Retain true bias histories.
Keep the same inputs for paired revision comparisons.

### Sensor models

The [development generator](../../../tests/benchmark/monte_carlo.py) uses
one NumPy PCG64 stream per trial. Innovations are independent zero-mean Gaussian
draws per axis. The following scales define the `stress` control.

| Source | Per-axis standard deviation or variance density |
|---|---|
| Initial residual bias | Accelerometer 0.2 m/s², gyroscope 0.1 rad/s |
| IMU rate samples | Specific force 1 m/s², angular rate 0.05 rad/s at 250 Hz |
| Bias walk variance per second | Accelerometer 10⁻⁶ (m/s²)²/s, gyroscope 10⁻⁸ (rad/s)²/s |
| Magnetic field | 5 µT at 50 Hz |
| GNSS position | 0.7, 0.7, 1 m in the initial NED frame at 10 Hz |
| GNSS velocity | 0.3, 0.3, 0.45 m/s in local NED at 10 Hz |

These values exercise [startup priors](../profiles/staged-ins.md) and
[deployment weights](../../../apps/px4/module/DeploymentProfile.hpp).
The velocity model uses the configured noise floor and vertical multiplier.
Each IMU increment integrates rate noise and the preceding bias over 4 ms.
Bias walk variance scales with elapsed time. Initial alignment and navigation
errors arise from the noisy observations during normal startup.

The configured weights have no established physical noise interpretation.
Independent position errors can trigger stationary drift rejection. Large
residual biases can prevent startup. Retain all attempts, including those
without output. Do not infer calibration from the subset that initialized.

The `correlated` model changes only the initial residual standard deviations
(0.023 m/s² and 0.00266 rad/s) and GNSS position correlation. Keep the same
position standard deviations `s` as in the control. For each axis, set `r`
to the RMS position increment over 0.2 s, respectively 0.02016, 0.02075 and
0.03729 m for North, East and Down. Use a
[first-order Gauss–Markov process](https://www.mitre.org/sites/default/files/pdf/10_3026.pdf#page=6).
For elapsed seconds `dt` between delivered fixes and independent standard
normal draws `z`, generate the position error `x` in metres.

~~~text
x[0] = s × z[0]
a = (1 − r² / (2 s²)) ^ (dt / 0.2)
x[k] = a × x[k−1] + s × sqrt(1 − a²) × z[k]
~~~

This preserves variance `s²` and gives increment variance `r²` at 0.2 s.
Advance across a GNSS interruption using the full elapsed time, including the
next fix interval. Neither restart the process nor supply the withheld fixes.

The `log-scaled` model also changes magnetic noise to (0.230, 0.189, 0.456) µT
in body axes and GNSS velocity noise to (0.0314, 0.0286, 0.0590) m/s in NED.
All models retain the same estimator, observation metadata, gates, service
windows and scoring limits.

### Isolating GNSS position correlation

Pair `log-scaled` with `independent-after-ramp` on the same build and seeds.
Keep every input identical through 26 s, the end of acceleration. On each
later delivered fix, the control sets `a = 0` in the position recurrence.
This preserves the marginal variance and reuses the same random draws.
IMU, bias histories, magnetic field, GNSS velocity and outage timing must
match throughout. Changing correlation at startup would also test the
stationary drift checks and could prevent navigation from starting.

Compare corresponding epochs and groups. Check aiding availability,
rejections and resets before attributing a change to covariance weighting.
Both campaigns retain their own verdicts. A result from this diagnostic
control cannot qualify the receiver model or clear a failed baseline.

### Basis and limitations

- Use the first four elapsed seconds of each of the three local recordings
  `fengyuan_20210705.csv`, `nycu_engineer_building_fifth_20210707.csv` and
  `nycu_running_track_20210709.csv`, with equal weight per recording.
  Assume near rest. Use the RMS of the nine per-axis gyro means and the RMS
  of the three mean acceleration magnitude residuals relative to 9.80665 m/s².
  Applying the latter scale isotropically is a modeling assumption.
- For magnetic noise, take the square root of the mean within-record population
  variance per axis. For velocity, take the RMS per axis with consecutive
  repeated velocity triples counted once and equal weighting across records.
- For position increments use the [PX4 flight recording](../../guides/validation-data.md#px4-ulog).
  For every adjacent pair of `vehicle_gps_position` fixes, subtract trapezoidal
  velocity displacement from the ECEF position difference. Rotate each velocity
  to ECEF at its own fix and the residual to NED at the earlier fix. Take
  per-axis RMS over 1,424 intervals with median spacing 0.200003 s.
- These are short-window proxies. The displacement residual includes velocity
  error, motion, quantization and timing effects from the same receiver.
  Assigning it entirely to position and choosing a single exponential decay
  imposes long correlation times. For example, the North coefficient above
  gives about 482 s to decay to `1/e`, longer than the synthetic flight.
  The recording does not establish that time constant.
- Before using these models for calibration, check residuals at several lags,
  separate position and velocity errors using an independent reference and
  evaluate on held-out recordings. Treat measurements used to select scales
  as development inputs only.

### Sampling and decisions

Use seeds 0–1535 for the paired `stress` and `correlated` campaigns and
3072–4607 for the position correlation pair, allocated by motion, outage
duration and trial index. Pilot seeds are disjoint from full runs. Regenerate
each planned input digest and bias history before scoring. Reject a mismatch.

Use 256 independent trials per scenario, 1,536 runs in total. For every
scenario use delayed fusion times **30, 36, 41 and 55 s** from the scenario
start. These sample pre-loss, both nominal outage ends and settled operation.
The first fixes after the two outages arrive at 36.1 and 41.1 s.

Each of the 144 comparisons covers one scenario, one epoch and one of the six
error groups. Use one score per trial. Do not pool times, discard unsuccessful
runs or replace failed seeds. Fewer than 256 usable scores leave that comparison
incomplete. Keep failures visible even if other comparisons can be evaluated.

Let `N = 256`, `d` be the group dimension, and `Q(k, p)` the lower-tail
chi-square quantile with `k` degrees of freedom at probability `p`.
For each comparison compute the mean NEES per dimension.

~~~text
A = sum(NEES over N trials) / (N d)
q = 0.05 / (2 × 144)
lower = Q(N d, q) / (N d)
upper = Q(N d, 1 − q) / (N d)
~~~

| Group | Degrees of freedom | Approximate interval for A |
|---|---:|---:|
| Each 3D marginal | 768 | 0.82761–1.19286 |
| Joint 15D state | 3,840 | 0.92040–1.08369 |

Use full-precision limits, endpoints included. Any excursion requires **review**.
An in-range score means no discrepancy was detected by this test.
Under the [Gaussian NEES model](https://www.cis.upenn.edu/~kostas/mypub.dir/mariottini08ro.pdf#page=8),
independent trials with centered errors whitened to standard normal by their
reported covariances give an expected value of one. The
[Bonferroni adjustment](https://itl.nist.gov/div898/handbook/prc/section4/prc473.htm)
bounds the chance of any false alarm by 5% under that model, even with dependent
epochs and groups. With 256 trials, a true covariance of 1.3 times the reported
covariance in a single 3D group gives about 95% detection probability in that
comparison under the Gaussian model. Check the assumptions before interpreting
the intervals. Nonlinearity, gating and resets can invalidate the model.

## Acceptance cases

The historical IDs TC-TOOL-BENCHMARK-08 and TC-TOOL-BENCHMARK-09 in this
document refer to the two service cases below, now qualified with `-SERVICE`.
The [dataset admission cases](dataset-admission.md) retain the original IDs.
Resolve older results by document and revision before reuse.

| Case ID | Check and oracle | Executable binding |
|---|---|---|
| TC-TOOL-BENCHMARK-01 | Compare the six traces with analytic motion. Reject a missing epoch, early withdrawal or horizontal recovery before the corresponding [GNSS correction or reset](../requirements/runtime/gnss/lifecycle.md). | [Service and scoring](../../../tests/benchmark/score.py), `assess` via [freeze or compare](../../../tests/benchmark/run.py) |
| TC-TOOL-BENCHMARK-02 | Exercise equality and one valid sample above each bound. Withdraw one component during permitted loss and verify that drift stays visible and the other quantity remains independently checked. | [Peak checks](../../../tests/benchmark/score.py), [SyntheticTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-03 | Use known correlated covariance and an independently constructed error to distinguish joint and marginal NEES. Check quaternion sign, a displaced or duplicate epoch, a frame change and malformed attachment. For two identical covariance rows of twos, reject equality and a one-step decrease in the final diagonal. A one-step increase must score 1/2 for error [1, 1]. A nonzero error whose score underflows to zero leaves the affected groups inconclusive. | [Delayed snapshots](../../../tests/benchmark/ins.cpp), [group scores](../../../tests/benchmark/nees.py), [CalibrationTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-04 | Check both interval endpoints and excursions against independent quantiles. Detect missing or duplicate trials and time pooling. Report all 144 comparisons. A finite mean above the interval requires review even if the unscaled sum overflows. | [Collection and scoring](../../../tests/benchmark/README.md#monte-carlo-covariance-assessment), [CalibrationTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-05 | Recover marginal and increment variances from independent impulses, including both outage lengths. Check paired inputs, disjoint streams and rejection of mixed models. | [Generator](../../../tests/benchmark/monte_carlo.py), [CalibrationTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-06 | Match the complete startup prefix and every non-position channel across the correlation pair. Check the last ramp fix, first independent fix and return after an outage. Reject swapped input digests and altered bias histories even when seed and label match. | [Trial generation](../../../tests/benchmark/monte_carlo.py), [trial checks](../../../tests/benchmark/nees.py), [CalibrationTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-07 | Check parallel motion across the dateline using ECEF differences, known equatorial rates and opposite directions. Keep unavailable position out of valid error scores. Record loss of mapping separately from loss of global service. Reject global service without horizontal position and a change of origin or axes within a sampled frame epoch. | [Sensitivity cases](../../../tests/benchmark/README.md#geographic-and-model-sensitivity), [EnvelopeTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-08-SERVICE | For exploratory runs outside the six tapes, check an irregular 95/5 time split, missing service, an end-only error and a restart. Reject reversed, duplicate or oversized internal time steps. Count the inter-session interval separately. | [Service metrics](../../../tests/benchmark/service.py), [ServiceTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-09-SERVICE | Use the declared output grid and independent truth for each capability. Retain errors outside common service, account for loss on both sides, and reject shifts or omissions even if both traces omit the same epoch. | [Paired metrics](../../../tests/benchmark/service.py), [ServiceTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-11 | Check signed turn increments, arc displacements and injected sensor faults. Compare service and recovery across the paired runs. | [SyntheticTests](../../../tests/tools/test_benchmark.py), [turn experiment](../../../tests/benchmark/turns.py) |
| TC-TOOL-BENCHMARK-12 | Falsify global validity, retained GNSS epochs and support at expiry. Reject early recovery and corrections during a magnetic fault. | [SyntheticTests](../../../tests/tools/test_benchmark.py), [clock and service checks](../../../tests/benchmark/score.py), [heading checks](../../../tests/benchmark/turns.py) |
| TC-TOOL-BENCHMARK-14 | Preserve rejected observations and gate equality. For a residual of 12 and variance of 4 expect 36, even after rejection. Reject invalid flags and missing, stale, duplicated, malformed or miscounted records. Reject impossible gate outcomes even when counters agree. Allow a possible vertical override and score the original residual. | [Marginal NIS](../../../tests/benchmark/nis.py), [InnovationTests](../../../tests/tools/test_benchmark.py) |

## Gaps and review

The [synthetic baseline](../../roadmap.md#t-13) supports regression checks.
[T-12](../../roadmap.md#t-12) covers statistical scoring and
[T-14](../../roadmap.md#t-14) covers independent service and accuracy trials.
Review the startup domain, temporal correlation
of GNSS errors and applicability of the Gaussian assumptions before acceptance.
See [physical dataset admission](dataset-admission.md) for the separate T-11 criteria.
