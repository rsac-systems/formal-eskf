# Physical navigation benchmark admission

**Status:** Draft

**Scope:** [T-11](../../roadmap.md#t-11) defines the evidence needed to assess
[R-INS-SESSION](../requirements/runtime/ins-session.md) under the
[application acceptance boundary](../requirements/runtime/ins-capabilities.md#application-acceptance-boundary).
Admit a recording for a specific profile, quantity, interval and purpose.
Keep [synthetic limits](navigation-benchmark.md) separate.

## Before evaluation

1. Inventory the source, revision, usage rights, raw files and signal lineage.
   Group related runs by experiment, site, day and rig. Keep sibling vehicles,
   slices, reprocessed signals and labels in the same partition. Assign each
   group to calibration, visible development, regression or independent validation.
2. Record sensor units, axes, lever arms, height datum, clock domains, delays,
   integration times, filtering and calibration. Check [producer timing](../../../tests/benchmark/README.md#producer-checks)
   against the selected profile. Segment or invalidate excessive gaps and
   account for lost time. Document and bound any resampling. Assumed timing,
   noise or missing sensor metadata restrict a run to development or replay.
3. Establish the reference independently for each quantity. Trace shared GNSS
   corrections, sensors, timing and processing. Keep reference poses, derived
   biases, smoothed labels and future data out of initialization and fusion.
   Freeze reference quality masks, interpolation limits and exclusion reasons
   independently of estimator output. Missing truth cannot erase known failures.
4. An independent evaluator freezes the cumulative [split manifest](../../../tests/benchmark/README.md#recording-inventory),
   sensor profiles, scenarios, evaluator revision, minimum coverage, physical
   limits and paired regression criteria before opening validation data. Check
   prior assignments and access history. Keep holdouts outside the development
   checkout. Move exposed failures used for fixes to regression with their
   entire family and reserve new unseen data for reassessment.

## Scenario coverage

Exercise the same INS with IMU alone, with magnetometer, with barometer, with
both, with magnetometer and GNSS, and with all three aids. Test IMU plus GNSS
separately with an independent, trusted initial heading. Record expected
service per phase. Never create observations for an absent sensor.

Pair uninterrupted inputs with 1, 5, 10, 30 and 60 s interruptions of each
available external aid and all external aids together. Avoid duplicate cases
when only one aid exists. Keep all other data and startup conditions fixed.
Missing duration, recovery time or reference coverage leaves that case open.
Report vehicle, dynamics, environment and geographic coverage by scenario.

| Candidate | First use | Check before any physical claim |
|---|---|---|
| [MILUV](https://arxiv.org/html/2504.14376v1) | Indoor tilt and heading | Optical coverage, body alignment and clock error. Exclude reference-derived bias estimates. |
| [UrbanNav](https://github.com/IPNL-POLYU/UrbanNavDataset/blob/e53717a40c94803cd479a140433f6d803b1a0876/README.md) | Ground position and velocity in degraded GNSS | Causal receiver inputs, shared errors, reference quality flags, body velocity axes and independent time alignment. |
| Outdoor flight | Separate airborne validation | Obtain permission, independent tracking, sensor timing and manoeuvre coverage. Ground and indoor results cannot qualify this domain. |

KITTI and PX4 ULog examples remain replay regressions. Closed-loop simulation
assesses consumer behavior separately from measured navigation accuracy.

## Reference coverage

Freeze the required epochs independently of estimator availability. In a
common integer clock, classify each epoch against the original reference
sequence for that quantity. Retain masked rows. An exact match needs a valid
row. Interpolation needs two adjacent valid rows within the inclusive span
limit. A zero limit permits only exact matches. Keep masked, out-of-range
and excessive-span epochs in the coverage denominator. A usable bracket
still needs a justified interpolation error bound.

## Decision per quantity

Report tilt angle and wrapped heading error in degrees, horizontal position
and velocity norms, and absolute vertical errors in metres or metres per
second. Pair outputs at their actual epoch in compatible frames. For each
quantity and phase report availability, time falsely marked usable, coverage,
time-weighted RMSE and 95th percentile, and peak including endpoints. Retain
missing required service as a failure even if valid-only errors are small.

Measure drift, end error, time to exceed the limit and service withdrawal.
After sensor return distinguish first accepted fusion, usable output and
sustained accuracy over a frozen dwell interval. Check motion-adjusted jumps,
resets, notifications, premature validity and missed recovery deadlines.

For a measured peak `e` and a uniform absolute comparison error bound `u`,
use `[max(0, e − u), e + u]`. Include reference error, timing, alignment,
lever-arm, datum and interpolation effects in the same units. Sum worst-case
bounds unless a tighter combination is justified. A standard deviation alone
cannot serve as this bound. Require a separate derivation for other metrics.

- Pass a limit only if the entire interval meets the frozen comparison.
- Fail if the entire interval violates it. Otherwise report inconclusive.
- Missing evidence or thresholds cannot yield a pass. Check absolute limits
  and matched baseline changes independently. Preserve decisive failures.

Physical bounds, supported profiles and recovery criteria still need review.
Review reference quality, evidence content and access separation independently.

## Offline test cases

| Case ID | Check and oracle | Executable binding |
|---|---|---|
| TC-TOOL-BENCHMARK-08 | Vary sample spacing, integration periods, arrival and delay independently. Check inclusive boundaries, missing values, lag violations and FIR overlap. | [Producer checks](../../../tests/benchmark/producer.py), [ProducerTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-09 | Reject changed metadata, leaked families, shared derivatives across splits and exposed validation data. Distinguish common gaps from a single compromised reference. | [Inventory](../../../tests/benchmark/admission.py), [AdmissionTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-10 | Exercise strict and inclusive comparisons at each endpoint. Include uncertainty below one floating-point step, missing bounds and invalid inputs. | [Peak comparison](../../../tests/benchmark/admission.py), [AdmissionTests](../../../tests/tools/test_benchmark.py) |
| TC-TOOL-BENCHMARK-13 | Preserve masked references and unavailable epochs. Reject ambiguous clocks. Test exact matches, adjacent brackets and excessive gaps. | [Reference support](../../../tests/benchmark/producer.py), [ProducerTests](../../../tests/tools/test_benchmark.py) |
