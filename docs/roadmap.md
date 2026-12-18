# Unified Project Plan

The [execution order](#execution-order) covers **17 main items**, including
one blocked target. Another item is paused.
[14 deferred items and nine decisions](#deferred-features-and-pending-decisions)
are outside the current queue. Across T-01 through T-77 this leaves **41 open**,
[24 complete within scope](#completed-work) and
[12 consolidated](#consolidated-implementation-items). These counts describe work items only.

## Inventory and closure rules

- Keep each ID, anchor and legacy reference. Each open ID has one outcome.
  When tasks share a trial, retain the inputs once and score each
  applicable criterion. Follow a consolidated ID to its named owners.
- Before execution, freeze the inputs, profile, applicable cases, expected results
  and limits. Close only the stated scope after review against retrievable
  evidence. Record exclusions, failed and inconclusive results. A required
  failure, missing result or unapproved limit prevents a pass.
- Complete records a demonstrated result. Consolidated transfers remaining
  work without claiming it passed. Declining work requires an owner and rationale.
  Preserve the original ID and record cancellation separately.
- Reassess only affected claims when inputs, assumptions or consumers change.
  Route new findings to an existing owner or append a new ID. Do not extend
  a finished task to cover a later deployment or relax its criteria.
- [Specifications](spec/README.md) own behavior. Task closure, self-review and
  test results do not approve Draft requirements, change risk decisions or
  authorize a release.

## Execution order

Select the candidate profile before testing. The final release decision comes
last. Follow the rows in order where prerequisites permit. Skip a blocked step
and continue independent work. A target or recording is required only for
claims that depend on it. Retain prior results when their inputs still match.

| Order | Work | Start with | Needs an external input or decision |
|---|---|---|---|
| 1 | [T-24](#t-24), [T-25](#t-25) | Resolve remaining test obligations and apply approved limits to session and caller builds. | Owner disposition of Draft behavior, numerical limits and the T-06 reset discrepancy. |
| 2 | [T-28](#t-28), [T-74](#t-74) | Define one release manifest and test rejection and exchange against it. | Release profile, archive and exchange policy. |
| 3 | [T-12](#t-12) | Check scorer decisions on known inputs and faults. | Reviewed statistical domains and criteria. |
| 4 | [T-49](#t-49), [T-50](#t-50) | Set budgets, establish flight-image fit, then measure the linked target. | Board, service set, load and HIL access. |
| 5 | [T-09](#t-09), [T-10](#t-10), [T-11](#t-11) | Freeze the operating envelope, producer parameters and admission criteria. | Calibrated sensors, independent truth and a protected split. |
| 6 | [T-01](#t-01), [T-06](#t-06) | Establish precision limits and resolve the binary32 reset discrepancy. | Approved error budgets and reset disposition. |
| 7 | [T-14](#t-14), [T-17](#t-17), [T-18](#t-18) | Run the required independent trials. Reuse admitted height records for both height decisions. | Admitted recordings, truth uncertainty and predeclared limits. |
| 8 | [T-22](#t-22), [T-51](#t-51) | Assess affected controls throughout development. Assemble the selected release last. | Safety owners and release authority. |

[T-48](#t-48) remains paused. An evidence gap cannot be removed by changing
behavior, numerical premises or the selected profile after observing results.
For authorized work, inspect source and callers, test the affected configurations,
review the full change and refactor where needed before committing.

## Formal and numerical assurance

Reuse T-33–T-47 only for their recorded properties, profiles and assumptions.
A helper proof does not cover a new producer, caller or deployment.
[Runtime composition](spec/verification/runtime-composition.md) identifies
producers and callers. [Lean allocation](analysis/lean-proof-gaps.md) identifies
exact mathematics. Recheck the [T-76 inputs](spec/verification/proofs/px4-replay.md#revalidation-after-deployment-changes)
after deployment changes. Preserve T-77 output protections.

| ID | Status | Completion condition | Legacy references |
|---|---|---|---|
| <a id="t-48"></a>T-48 | Paused | **Numerical and dependency bounds.** Resume only by owner decision. Freeze scalar domains, covariance and solve criteria, and the [deployed library premises](spec/architecture/numerics.md#numerical-premises-and-proof-readiness). Discharge each required rounding, repeated-step and backend bound on the selected build. Retain the counterexample to exact PSD preservation and decide the acceptance rule explicitly. Sampled libm errors cannot prove uniform bounds. | V-01 open boundaries; V-05; F-05.2; F-07 |

## Validation and analysis

| ID | Status | Completion condition | Legacy references |
|---|---|---|---|
| <a id="t-09"></a>T-09 | Open | **Operating envelope.** Publish reviewed limits for distance, latitude, height, speed and motion. Bound projection, derivative, curvature, geoid and fixed-gravity errors against the allocated budget. Exercise rebase thresholds on both sides and at equality, including unavailable outputs. Preserve Cartesian propagation and the fixed PX4 frame. | F-05.2; F-05.3; F-05.4 qualification |
| <a id="t-10"></a>T-10 | Open | **Producer calibration.** Use the [producer checks](../tests/benchmark/README.md#producer-checks) to screen inputs. For each admitted sensor and rate, bind units, clock offsets, residual delays, half-period centering, integration periods, dropout limits and noise to measured data. Verify bandwidth, averaging, correlation, window skew and source transitions against the [input profile](spec/profiles/sensor-input.md). Review direct and aggregate calibrations separately before rate or numerical acceptance. | A-05.6 |
| <a id="t-11"></a>T-11 | Open | **Physical benchmark admission.** An independent evaluator freezes the [split manifest and criteria](spec/verification/dataset-admission.md) before validation. For each admitted quantity, interval and profile, verify rights, diversity, timing, frames, reference independence, coverage, uncertainty, dwell times and absolute and regression limits. Require usable protected data for every claimed scenario. A rejected candidate stays excluded. | F-07.1 step 1 |
| <a id="t-24"></a>T-24 | Open | **Requirement and test acceptance.** The [test index](spec/verification/tests/README.md) covers all case families. Keep each case bound to its requirement, partitions, independent oracle and applicable methods. Obtain owner disposition of applicable Draft requirements and resolve partial, delegated and analysis obligations with evidence from the responsible layer. Check nominal, fault and boundary cases, including represented thresholds, against justified scalar limits and critical negative controls. Justify each exclusion. | V-02 step 1 |
| <a id="t-22"></a>T-22 | Open | **Safety assessment.** For the selected use and configuration, apply the [input policy](analysis/safety-input-policy.md) and [reuse decisions](analysis/scenarios/baseline.md#reuse-of-verification-evidence) from T-23. Trace each changed premise to affected [FHA](analysis/fha/README.md), [FMEA](analysis/fmea/README.md) and [FTA](analysis/fta/README.md) cases. Document reuse or reassessment, response failure, shared causes and [mitigation evidence](analysis/mitigations.md). Require physical and consumer evidence where applicable and owner decisions on severity and residual risk. Keep the FMEA-A01 resolution scoped to that action. Retain historical fingerprints and exposure labels. | V-04 analysis scope |

## Tests, tools, evidence and documentation

| ID | Status | Completion condition | Legacy references |
|---|---|---|---|
| <a id="t-12"></a>T-12 | Open | **Statistical scoring and false-pass controls.** Retain the [pinned benchmarks](../tests/benchmark/README.md) and [service controls](spec/verification/navigation-benchmark.md#checks-shared-by-both-experiments). For each claimed profile, justify startup, independence, sensor correlation and distribution assumptions. Use independent trials with matching epochs and frames for [joint and block NEES](spec/verification/navigation-benchmark.md#delayed-state-and-covariance) and pre-gate NIS where defined, including rejected observations. Reconcile covariance discrepancies against independent controls. Require known-answer, stale, missing and inconsistent inputs to produce the expected decisions. Require agreement with the declared reference results within reviewed tolerances. T-10 and T-14 own physical calibration and validation. | F-07.1 step 2 |
| <a id="t-25"></a>T-25 | Open | **Configuration coverage.** The [host regression matrix](spec/verification/tests/profiles.md#cross-build-regression) covers both compilers, three adapters, scalar variants, kernels, rate, accumulation and ZUPT selections. Preserve [registration and execution identity](spec/verification/tests/profiles.md#scope-and-configurations) for every required case and reject unsupported builds. Justify the interactions and exclusions for each platform. For each proposed supported build, apply [T-01 limits](#t-01-remaining-qualification-work) to full sessions and callers with independent oracles. Resolve [T-06](#t-06) before accepting the affected float reset path. Cite T-31 only for covered proofs. | V-02 step 2 |
| <a id="t-28"></a>T-28 | Open | **Release evidence and rejection.** Reproduce the [retained run](guides/verification.md#retain-a-local-run) from the selected archive and verify its identity. Pin source, configuration, compiler, libraries, solver/tool identities, fixtures, review inputs, commands, durations, selections, raw results and digests. Preserve native, proof and agent outcomes separately. Require T-29 substitution controls to reject changed dependencies, profiles, inputs, selections and summaries. Missing, failed or incomplete results must survive round-trip without promotion. | V-02 step 3 |
| <a id="t-74"></a>T-74 | Open | **SPDX exchange.** Recheck version compatibility after the [3.1-RC1 E-PRED pilot](analysis/spdx-adoption.md#e-pred-pilot-mapping). Validate the selected serialization against its schema and reconcile canonical IDs, bindings, premises, safety baselines and outcomes with T-28. Demonstrate CI and release consumption, including failed, incomplete and substituted records. Preserve the original approval authority and reject incompatible input. | SPDX adoption request |

## Functional specification and implementation

Use the [runtime catalog](spec/index/runtime.md#design-and-acceptance) for
implemented behavior. The reference remains direct binary64 at 250 Hz.
Mixed precision, accumulation and higher rates retain their qualification limits.

| ID | Status | Completion condition | Legacy references |
|---|---|---|---|
| <a id="t-01"></a>T-01 | Open | **Mixed precision.** Local binary32 and binary64 paths exist. Complete the [precision cases](spec/verification/tests/runtime/navigation-precision.md) against the reviewed limits below. Report pass or exclusion for each proposed combination and retain binary64 geography. A core build alone cannot qualify a session. | A-01.13 |
| <a id="t-06"></a>T-06 | Open | **Reset accuracy.** Local and global outputs and reset deltas exist. Reproduce the extra binary32 attitude notification on a velocity-only reset. Review the fix before adoption. Require zero spurious attitude resets with unchanged orientation and preserve genuine attitude and frame changes. Check [outputs](spec/verification/tests/runtime/navigation-output.md), epochs, counters, deltas, consumers and affected proof bindings. Use T-09 and T-48–T-50 for geographic, numerical and resource claims. Current covariance and independent odometry are outside this scope. | N6; N6-A1-A7 |
| <a id="t-14"></a>T-14 | Open | **Independent navigation trials.** Apply the frozen T-11 masks and limits to the [held-out campaign](#independent-campaign-under-t-14). Report every required capability and trial, including accuracy, availability, false rejection, recovery time, wrong-but-valid output, unsuccessful recovery, failures and exclusions. Resolve failures or restrict the supported claim through explicit review. Require both absolute and regression criteria for each accepted claim. | F-07.1 step 4; F-01/F-02 physical acceptance |
| <a id="t-17"></a>T-17 | Open | **Barometric height.** Compare pressure conversion, bias, drift, mounting and datum error against independent height truth. Test separate and concurrent GNSS and barometer input, relative startup, loss of each and both, reference recovery and attachment. Require bounded offsets and output jumps with GNSS preferred. Keep the existing QNH and lever-arm scope. | A-04.5 |
| <a id="t-18"></a>T-18 | Open | **Ground effect.** Evaluate frozen on/off settings on matched takeoff, hover, descent and landing records with independent height truth outside tuning data. Check PX4 requests, false activation, fixed-wing and landed clearing and the reference profile's 10 s hold. Report benefit and harm against declared limits and record the enablement decision. Keep the default off without evidence and approval. Terrain remains T-57. | F-03.2; NB-G4 |

### T-01 remaining qualification work

- Derive and review [per-quantity limits](spec/profiles/navigation-precision.md)
  for conversions over the admitted domains in T-09 through T-11, quaternion, covariance and
  solve residuals, end-to-end errors and threshold decisions. Document units
  and independent oracles before running acceptance cases.
- Use T-25 for complete session and caller coverage against these limits.
  A target claim additionally requires T-49 and T-50 evidence for that exact
  build. The [precision contract](spec/requirements/runtime/navigation-precision.md)
  remains unchanged.

### T-08 remaining qualification work

The [rate design](spec/architecture/navigation-rate.md) and
[rate cases](spec/verification/tests/runtime/navigation-rate.md) retain
the three direct profiles. The following entries route the T-08 work list
to the owners that accept each result. They are not additional tasks.

| Original scope | Completion evidence and accepting owner |
|---|---|
| T-08.1 Timing and storage | T-10 checks measured jitter, gaps and periods against the configured limits, including the ±5% period envelope. T-25 checks capacity boundaries and startup rejection. |
| T-08.2 Physical-time coefficients | T-14 measures transient and nonlinear feedback errors under jitter and source changes. Retain mean-period pole matching and actual-duration and gravity interval checks. |
| T-08.3 Noise conversion | T-10 binds bandwidth, filtering and correlation to noise units. Retain E-NOISE scaling and wrong-unit controls. T-12 checks statistics and T-14 checks recorded errors. |
| T-08.4 Board references | T-49 publishes budgets, load, timing and memory measurements for each T-50 board build. A tested board is a reference for that build only. |
| T-08.5 Acceptance | T-25 binds builds, T-26 checks Run and publications, T-31 covers applicable proofs. Keep TC-R-NAV-RATE-04 pending until T-49 and T-50 provide hardware results. |

### Independent campaign under T-14

Use [the admission protocol](spec/verification/dataset-admission.md) for
sensor combinations, interruption durations, validity and recovery metrics.
Use the same frozen recordings for the following comparisons where applicable.

- **T-02, T-08, T-13 and T-19.** Check startup, noise, correlated errors,
  heading availability, jitter, filtering and source or calibration changes.
  Cover direct and accumulated operation, unequal integration windows, holds,
  missing, repeated and out-of-order samples, overflow and concurrent recovery.
  Score the delayed state and current output at their own epochs. Check the
  [turn recovery transient](spec/verification/navigation-benchmark.md#recovery-during-sustained-turns)
  separately from sustained error before any T-53 change.
- **T-15.** Match raw values, sample and arrival epochs, delays, noise and
  faults before native conversion. Compare each estimator against the same
  truth with its own validity and processing. Compare formal-eskf at 250 Hz
  with EKF2 at requested 10 ms and 4 ms intervals. Record actual cadence,
  configuration, noise mapping, one-sided service and missing outputs.
- **T-16.** Vary motion, noise, free fall, clipping, magnetic disturbance,
  WMM epoch, calibration, GNSS controls and aid order. Check partial service,
  bias stability, ZUPT effectiveness and false rest. Compare enabled and
  disabled paths where applicable. T-17 and T-18 own the height decisions.

## Target and release acceptance

| ID | Status | Completion condition | Legacy references |
|---|---|---|---|
| <a id="t-49"></a>T-49 | Open | **Resource qualification.** Freeze budgets per board, build and load. Measure processor time, queue wait, end-to-end response, jitter, missed inputs and deadlines, flash, peak RAM, heap and full-chain stack margin. Include ground effect, full histories, geographic scratch, rebase, simultaneous aids, faults, resets, readers, logging and stop. Require each measured result to meet its budget. Verify synchronization, bounded startup allocation, zero steady-state allocation and non-throwing dependencies. Publish configurations and measurements against limits. [Host probes](../tests/integration/px4/README.md#real-scheduling-and-dependency-checks) and [SITL storage limits](spec/verification/px4-integration-tests.md#i-12--ground-effect-producer-to-height-path) do not qualify a board. | F-07.2 |
| <a id="t-50"></a>T-50 | Blocked | **Flight image and HIL.** Select hardware and a retained service set with flash margin. Satisfy the [NuttX prerequisites](../apps/px4/README.md#nuttx-port-prerequisites), including C++20 dependencies, checked queue attachment and timer retirement. Link the registered module, parameters and startup into the real image. Within the approved envelope, pass on-board startup, data, diagnostic delivery, fault, recovery and stop tests under HIL load with T-49 measurements. Both tested flight configurations exceeded flash. The delivered module remains POSIX-only. | F-07.3 |
| <a id="t-51"></a>T-51 | Open | **Release decision.** Verify the frozen release profile and applicability list. Reconcile software, proof, analysis, test, benchmark and archive evidence with source and configuration. Include hardware results only for target claims. Retain failures, unknowns and exclusions. Require explicit release authority and T-22 risk dispositions. Record approval or rejection with reasons. A rejection grants no release credit and keeps corrective work assigned. | F-07; V-04 release scope |

## Deferred features and pending decisions

These rows are outside the current queue. A decision closes when the owner
records the choice, scope and rationale. For an adopted proposal, assign the
implementation and acceptance work before closing the decision. Deferring
again leaves it open. For a deferred feature, require the stated evidence
and review before closure, or an explicit owner decision against adoption.

### Deferred work

| ID | Status | Completion condition if resumed | Legacy references |
|---|---|---|---|
| <a id="t-21"></a>T-21 | Deferred | **SIH contact.** Reproduce the landing failure across timestep, oblique motion and contact boundaries. Check takeoff regressions and record the decision on local handling or upstream reporting. Keep the failed evidence and original landing criteria. After an approved remedy, rerun the case against those criteria without estimator workarounds. | F-07.1 SIH contact |
| <a id="t-52"></a>T-52 | Deferred | **Magnetic states and AUTO/3D.** Review state dimension, observability and proof impact. Demonstrate mode transitions, resets, disturbance rejection and terrain-dependent realignment under the selected model. WMM lookup alone is insufficient. | D-01 |
| <a id="t-53"></a>T-53 | Deferred | **Gravity innovation gate.** Quantify effective noise, cadence, prior uncertainty and shared IMU errors. Compare candidate gates with the unchanged baseline on independent turns and valid gravity updates. Require reviewed rejection, tilt and recovery limits before adopting a threshold. | D-02 |
| <a id="t-54"></a>T-54 | Deferred | **Wind, air data and dynamic pressure.** Validate wind, airspeed and airflow assumptions for the admitted vehicle. Compare compensated pressure and wind errors against independent truth, including invalid air data and any adopted drag or sideslip input. | D-03 |
| <a id="t-55"></a>T-55 | Deferred | **Emergency yaw.** Demonstrate detection, recovery source validity, reset deltas and downstream continuity during loss, false alarms and reacquisition. Distinguish this path from ordinary compass resets. | D-04 |
| <a id="t-56"></a>T-56 | Deferred | **Redundancy.** Specify the supported IMU, GNSS or estimator selection, voting and blending policy. Inject individual and common faults. Verify failover, source identity, isolation and recovery without discontinuities beyond approved limits. | D-05 |
| <a id="t-57"></a>T-57 | Deferred | **Range and terrain.** Bind range geometry, datum, uncertainty and lifecycle. Check slopes, invalid returns, dropout and reacquisition against independent terrain and height-above-ground measurements and consumer validity. | D-06 |
| <a id="t-58"></a>T-58 | Deferred | **Long-range navigation.** Use T-09 to establish the missing domain. Require model approval, comparison with independent geodetic truth over that domain, frame and covariance transport and continuity at fixed-reference consumers. Retain the Cartesian baseline until approved. | D-07 |
| <a id="t-59"></a>T-59 | Deferred | **Automatic fault recovery.** Define when recovery can replace restart. Inject numerical and required-history faults. Verify invalidation, atomic reinitialization, fresh history, reset notifications and safe failure on a second fault. | D-08 |
| <a id="t-60"></a>T-60 | Deferred | **Ongoing heading or attitude observations.** Specify source quality, time, covariance and observability. Verify delayed updates, rejection, source change, outage and recovery, including dual antennas if selected. A one-time seed does not qualify ongoing fusion. | LATER-01 |
| <a id="t-61"></a>T-61 | Deferred | **External pose or velocity.** Validate selected VIO, LiDAR or wheel inputs with frame, lever arm, lag, uncertainty and shared-input correlation. Exercise source resets, dropout, recovery and rejection without double counting. | LATER-02 |
| <a id="t-62"></a>T-62 | Deferred | **Innovation covariance and NIS publication.** Identify a consumer. Match pre-gate covariance, residual and NIS to independent calculations, including rejected and singular cases. Demonstrate bounded memory and time. Offline T-12 scoring requires no new public topic. | N4-A5 |
| <a id="t-64"></a>T-64 | Deferred | **AHRS code generation and specialization.** Demonstrate target benefit against the existing path. Verify the derivation, generated/dense equivalence, numerical limits and stack and timing costs before inclusion. | V-05 conditional generation |
| <a id="t-65"></a>T-65 | Deferred | **Closed-form ECEF inverse.** Compare with the iterative inverse on the T-47 domain and axis cases. Require accuracy, stack, timing, proof-cost and library-premise review before adoption. Preserve the requested local research note outside Git. | F-05.3 analytic-inverse option |

### Pending decisions

| ID | Status | Decision record must resolve | Legacy references |
|---|---|---|---|
| <a id="t-63"></a>T-63 | Decision pending | **Stationary gyro-bias observation.** Decide whether to add an update during operation. Resolve rest evidence, Earth rate, interval statistics, prediction noise reuse and independence from ZUPT and bias monitoring. | N5-A6-A7 |
| <a id="t-66"></a>T-66 | Decision pending | **Output uncertainty.** Decide which consumer needs installation or datum uncertainty, covariance transport or current-time products. Define frames, epochs, correlations and validity separately from nominal T-06 output. | F-05.1/N6 conditional uncertainty |
| <a id="t-67"></a>T-67 | Decision pending | **Gravity cadence.** Decide whether to support another sampling period. Specify timing, accumulated noise, phase and response criteria separately from direct IMU rates and T-53 gating. | A-05 conditional gravity rate |
| <a id="t-68"></a>T-68 | Decision pending | **Optical flow.** Decide the use case, range or terrain dependency, observation uncertainty and source lifecycle. Allocate any shared velocity path once under T-61. | PX4 comparison option; D-06/LATER-02 relationship |
| <a id="t-69"></a>T-69 | Decision pending | **Auxiliary global position.** Decide source authority, provenance, reference frame, datum, lag, uncertainty, resets, validity and correlation with the primary receiver. | PX4 comparison option |
| <a id="t-70"></a>T-70 | Decision pending | **Live parameters.** Identify mutable settings, atomic application time, restart-only changes, history compatibility, configuration identity and evidence invalidation. Preserve frozen settings until approved. | PX4 comparison option; F-06.2 boundary |
| <a id="t-71"></a>T-71 | Decision pending | **Vehicle commands.** Select supported origin, external-position and wind requests. Determine authority, acknowledgments, failure, reset and continuity behavior separately from mathematical reset APIs. | PX4 comparison option |
| <a id="t-72"></a>T-72 | Decision pending | **Unaided integrated heading.** Identify a consumer and decide drift or duration bounds, validity and resets separately from EKF yaw and emergency recovery. | PX4 comparison option |
| <a id="t-73"></a>T-73 | Decision pending | **Installable CMake package.** Decide install, export and find_package support, dependencies and version policy. Define a clean downstream configure, build and execution test independent of the source tree. | INS-library audit proposal |

## Closed implementation scopes

Completion is scoped, not whole-system verification or requirement approval.
The following items retain their acceptance boundaries and open dependencies.
Do not schedule their completed scope again merely to refresh counts.

### Completed work

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-13"></a>T-13 | Complete | **Synthetic regression baseline.** [AHRS and INS core cases](../tests/benchmark/README.md#core-attitude-regression) cover reversal, compass loss, drift and reacquisition. [Six INS cases](../tests/benchmark/README.md#portable-ins-regression), [paired GNSS controls](spec/verification/navigation-benchmark.md#isolating-gnss-position-correlation) and [turn recovery](../tests/benchmark/README.md#recovery-during-sustained-turns) separate outages, disturbance and recovery windows. See `e6654b3`, `7d4fc87` and `c17e526`. T-10 owns measured noise, T-12 covariance discrepancies and T-14 independent validation before any T-53 change. | F-07.1 step 3 |
| <a id="t-26"></a>T-26 | Complete (pinned host and SIH) | **PX4 integration.** The [I-01–I-18 allocations](spec/verification/px4-integration-tests.md) cover the [hosted default](https://github.com/rsac-systems/formal-eskf/actions/runs/49854781719) and [local profiles](../tests/integration/px4/README.md#alternate-module-profiles), including targeted disabled-learning cases. The [hosted workflow](../.github/workflows/px4.yml) exercised the same module and host patch. The additional nested checkout and temporary-directory checks ran locally. See [consumer and flight scope](#px4-acceptance-under-t-26). T-49 and T-50 retain target qualification. | V-02 step 5 |
| <a id="t-30"></a>T-30 | Complete | **Portable AST baseline.** The [declaration map](../formal/agent-review/function-map.tsv) binds 858 identities to roles and requirement ownership. The [profile check](spec/verification/source-inventory.md#offline-function-report-check) enforces comparable flags. The 25-profile comparison preserved prior identities and lexical call sites. See `4f5a9d6` and `fa02af5`. T-31 owns change review, unresolved calls, external owners and semantic coverage. A declaration alone does not establish execution. | V-03 mapping |
| <a id="t-31"></a>T-31 | Complete (fixed review set) | **Semantic review and proof coverage.** The [function review](spec/verification/source-inventory.md#offline-function-report-check) covers 858 portable identities across 25 compilation profiles. All 109 directly [mapped requirements](../formal/agent-review/traceability-map.json) have scoped dispositions. The 35 separately allocated requirements inherit no verdict. The 11 caller and producer groups added 74 ESBMC profiles to 7,914 applicable results. Recheck affected evidence when sources, contracts or profiles change. T-48 retains deployed numerical bounds. | V-03 enforcement |
| <a id="t-33"></a>T-33 | Complete | **Document, issue and local-work reconciliation.** Canonical catalogs and [issue lineage](spec/README.md#github-design-lineage) replace duplicate drafts and distinguish implementation from open qualification. Local research/data remain outside the baseline. Proof inventory/binding preparation is retained under T-34/T-35. | DOC-02 |
| <a id="t-34"></a>T-34 | Complete (inventory) | **Proof inventory and evidence identities.** Registered profiles, sources, tool/configuration identities and historical records are inventoried under the [reuse rules](spec/verification/runtime-composition.md#inventory-and-reuse-decisions). Unregistered drafts are unclaimed. Selected direct-session and current-caller contracts are recorded under T-38–T-44; scoped dependency acceptance is recorded under T-45. Inventory is not proof acceptance. | V-01/P01 |
| <a id="t-35"></a>T-35 | Complete (preparation) | **Session/PX4/replay source binding.** Verbatim definitions and historical caller destinations have source/configuration identities and offline controls. Legacy Flow execution is blocked. Scoped T-38–T-44 results exist; scoped dependency acceptance is recorded under T-45. | V-01/P02 |
| <a id="t-36"></a>T-36 | Complete (scoped prediction) | **Non-integrated output prediction.** Binary32/binary64 owners, startup/configuration, all 64 storage/frame positions and matching producers have scoped results and mutation controls; see the [boundary](spec/verification/proofs/output-predictor.md). Direct session contracts are recorded under T-40–T-43. Current caller contracts are recorded under T-44; integrated profiles retain T-02/T-25 obligations; scoped dependency acceptance is recorded under T-45. Non-integrated feedback/reset results are recorded under T-41. | V-01/P03 |
| <a id="t-37"></a>T-37 | Complete (scoped source processing) | **Flat barometer/GNSS processing.** Binary32/binary64 owners and matching producers have scoped results and mutation controls, including authority, reporting and partial commits; see the [boundary](spec/verification/proofs/height-aiding.md#flat-source-processing-boundary). Selected session/geographic contracts are recorded under T-40–T-43. Current callers are recorded under T-44; direct-session public-owner/producer acceptance is recorded under T-45. | V-01/P04 |
| <a id="t-38"></a>T-38 | Complete (scoped startup) | **Direct binary64 initialization/seed protocol.** Construction/admission, configuration copies, ordinary/prior routing, common-epoch seed and partial-failure/retained-owner frames have scoped evidence under the [startup boundary](spec/verification/proofs/ins-startup.md). Producer dependencies, geographic accuracy and full graph acceptance remain explicit; complete current-field history evidence is a separate T-40 producer result. | V-01/P05 |
| <a id="t-39"></a>T-39 | Complete (scoped caller protocol) | **Direct binary64 configuration and phases.** Setting/view/timing frames, independent validation, phase ordering, selected IMU/common epochs, failures, optional stationary-update routing and once-only completion have scoped evidence under the [session boundary](spec/verification/proofs/ins-session.md). Selected downstream/geographic source contracts are recorded under T-40–T-43; current platform callers are recorded under T-44 and scoped graph acceptance is recorded under T-45. | V-01/P06 |
| <a id="t-40"></a>T-40 | Complete (scoped source) | **Direct binary64 prediction and aiding-sequence contracts.** The [prediction boundary](spec/verification/proofs/ins-prediction.md) covers current selected-IMU handoff, complete phase/row partitions, generated covariance transaction, GNSS/height/gravity/magnetic sequencing and ground-effect forwarding, with matching session-type quality/filter/reference/heading/gravity producers. Current history fields and retained storage have their [component boundary](spec/verification/proofs/imu-history.md#complete-input-and-interval-fields). Feedback/reset and geographic/attachment source contracts are recorded under T-41–T-43; current platform callers are recorded under T-44; scoped dependency acceptance is recorded under T-45; deployed numerical qualification and other profiles remain T-48 and T-25; T-47 supplies conditional geographic bounds. | V-01/P07 |
| <a id="t-41"></a>T-41 | Complete (scoped source) | **Direct binary64 feedback, reset and capability contracts.** The [feedback boundary](spec/verification/proofs/ins-feedback.md) covers reset reporting and routing, heading qualification/reset, numerical-intervention provenance, bias permissions, capability/output reports and matching session-type output prediction/feedback/reset producers, with all physical history slots. Coordinate-only heading/tilt changes retain real qualification. [Diagnostics](spec/verification/proofs/ins-diagnostics.md) and [bias stability](spec/verification/proofs/bias-stability.md) retain their owner boundaries. Geographic transaction contracts are recorded under T-42/T-43; current platform callers are recorded under T-44; scoped producer-graph/invariant acceptance is recorded under T-45; other profiles, numerical and target qualification remain separate. | V-01/P08 |
| <a id="t-42"></a>T-42 | Complete (scoped source) | **Direct binary64 geographic/frame/datum producer contracts.** The [geographic boundary](spec/verification/proofs/ins-geography.md) covers frame construction/preparation/commit, observation and fixed-reference output routing, paired height datum, complete two-source height-reference transport and output-history rebase with all physical slots. Coordinated origin transactions are recorded under T-43; current callers are recorded under T-44; scoped dependency acceptance and conditional inverse bounds are recorded under T-45/T-47; numerical/deployed-library qualification remains T-48. | V-01/P09 |
| <a id="t-43"></a>T-43 | Complete (scoped source) | **Direct binary64 coordinated origin transactions.** The [origin boundary](spec/verification/proofs/ins-origin-transaction.md) covers selection, first attachment and rebase preparation/publication, main state/P, height/datum, attitude/continuity and output participants, retained histories, failure precedence and the fixed consumer reference. Matching local geographic/output producers are allocated separately. Current PX4/replay callers are recorded under T-44; scoped graph acceptance is recorded under T-45; physical Earth-model accuracy, numerical bounds and target/concurrent publication remain separate. | V-01/P10 |
| <a id="t-44"></a>T-44 | Complete (scoped callers) | **Current PX4/replay caller proofs.** The [caller boundary](spec/verification/proofs/px4-replay.md) covers direct binary64 PX4 startup/ingress/protocol/providers/publications and explicit replay configuration/readers/tick/output projections. All historical obligations have current owners; native production fixtures and named negative controls accompany the source checks. Matching scoped producer/layout acceptance is recorded under T-45, alternate profiles T-25, and external-library/target qualification separate. Legacy Flow execution remains blocked. | V-01/P11 |
| <a id="t-46"></a>T-46 | Complete (scoped INS kernels) | **Generated/dense equivalence.** Exact-real identities, matching source kernel/caller/producer evidence and finite-record numerical acceptance cover exercised INS profiles; see the [boundary](spec/verification/proofs/codegen.md). This is not universal IEEE equality or generator correctness. Uniform numerical/library bounds and target resources remain T-48/T-49. | V-05 |
| <a id="t-45"></a>T-45 | Complete (scoped composition) | **Proof dependency and traceability closure.** The [direct binary64 source graph](spec/verification/runtime-composition.md#p12-direct-session-source-graph) has matching construction, startup, history, prediction/correction, height, frame, feedback/reporting and caller contracts, with source/tool identity and complete-result reconciliation. Exact models cover initialization, constrained guards, height, frames, output tracking and direct/aggregate committed operations. This is reviewed contract composition under admitted pre-states, not unconditional IEEE reachability or a machine-checked whole-session refinement. Optional source profiles remain T-25; numerical/backend premises T-48; target and release qualification retain their owners. | V-01/P12; A-03.8; A-04.6; A-05/N4/NB-G formal impacts |
| <a id="t-47"></a>T-47 | Complete (conditional numerical) | **Geodesy convergence and numerical proofs.** The exact WGS84 inverse has a proved global contraction, an eight-step truncation bound and separate axis cases. Explicit arithmetic/libm error premises imply the agreed binary64 height and independent Cartesian reconstruction budgets over global latitude and ellipsoidal height −12,000–100,000 m; the [mathematical boundary](spec/verification/proofs/math.md) states every premise and additional ECEF/NED domain. This is the accepted conditional claim, not deployed-library qualification; discharge of those premises remains T-48. | F-05.3 formal scope |
| <a id="t-77"></a>T-77 | Complete (reviewed paths) | **Output protection and redundant work.** Replay replacements, generated-file checks and extraction destinations have ownership guards. Header checks collect dependencies during compilation. Validated reset/rebase paths avoid repeated covariance scans. Ground-effect accounting stops at the first future event while hold expiry still runs. Keep the independent gate and correction checks pending target evidence that sharing intermediates warrants the extra stack and proof obligations. See [verification limits](guides/verification.md) and [delayed-update composition](spec/verification/proofs/ins-prediction.md#delayed-update-composition). | T-25, T-27, T-28, T-29, T-49 |
| <a id="t-75"></a>T-75 | Complete (bounded pilot) | **TLA+ lifecycle evaluation.** The [PX4 model](analysis/tla-evaluation.md) checks ownership, callbacks, stop and restart under explicit synchronization assumptions. Retain the separate conditional cleanup check and adverse traces. Reassess source correspondence on lifecycle changes. T-26 covers pinned host synchronization. Target timing and synchronization remain under T-49–T-50. | TLA+ evaluation request |
| <a id="t-76"></a>T-76 | Complete (direct callers) | **PX4 source bindings and proof selection.** Rechecked the 39 current T-44 queries against the pinned interface, including callback join failure and owner retention. [Reuse conditions](spec/verification/proofs/px4-replay.md#revalidation-after-deployment-changes) separate caller results from producer changes, scheduling and other deployment profiles. | T-28, T-29, T-44, T-45 |
| <a id="t-27"></a>T-27 | Complete (host checks) | **Tool and replay review.** [Supplemental test acceptance](spec/verification/tests/README.md) checks actual CTest results. Keep tool failure controls, decoded sensor selection and timestamp/unit tests, session sequencing and output preservation separate. Recorded ULog parsing and physical accuracy need their own data and validation under T-11–T-15. | V-02 step 6 |
| <a id="t-32"></a>T-32 | Complete | **Replay documentation.** The [replay guide](guides/validation-data.md) owns setup, sample data, commands, output replacement and validation limits for PX4 ULog and KITTI Raw. | DOC-01 |

### PX4 acceptance under T-26

- **T-15 comparison.** Nine [S-01–S-06 scenarios](../tests/system/px4/README.md)
  paired the project and EKF2 on the same vehicle, mission, controller and
  environment with range aiding off. The comparison covers tracking, jumps,
  attitude and altitude stability, oscillations, mode changes, failsafes and
  completion in the applicable phases. The IMU history fault requires explicit
  restart here. EKF2 resumed publication without that restart. Rates and
  trajectories can differ under feedback. T-14 owns matched input trials.
- **T-16 service.** [I-05](spec/verification/px4-integration-tests.md#i-05--staged-startup-partial-service-and-first-attachment)
  and related host fixtures cover startup orders, live GNSS controls, ZUPT,
  manual heading reset, continuity and combined outages. The flights include
  [S-02](spec/verification/px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery)
  and exercise withdrawal, recovery and reset handling with the actual
  Commander and controllers under normal health checks.
- **T-20 delivery.** API, uORB and ULog checks follow source, frame, timestamps,
  capabilities, health, rejection, innovation, variance, gate, bias, stability
  and reset fields where exposed. [VehicleIMU](spec/verification/px4-integration-tests.md#i-16--diagnostics-and-external-bias-calibration-consumer)
  tests cover missing, stale and replaced inputs, retained candidates and
  disarmed parameter writes independently of logger delivery. The bias flight
  required explicit topic logging. Physical calibration remains outside this scope.

### Consolidated implementation items

Reuse the retained results within their scope. Follow the links for each
remaining acceptance decision. No transfer waives a failed or missing check.

| ID | Status | Retained scope | Remaining owners | Legacy references |
|---|---|---|---|---|
| <a id="t-02"></a>T-02 | Consolidated | [IMU accumulation](spec/architecture/imu-aggregate-prediction.md) and [two-rate cases](spec/verification/tests/runtime/imu-accumulation.md) use actual durations and one main covariance prediction per consumed window with a truncated transition. Replay stays direct. No fine-step covariance or full nominal Jacobian extension. | [T-10](#t-10) producer noise and window skew, [T-14](#t-14) hold and motion errors, [T-25](#t-25) configurations, [T-31](#t-31) proof profiles, [T-49](#t-49)/[T-50](#t-50) targets. | A-05.8 |
| <a id="t-03"></a>T-03 | Consolidated | GNSS live fusion/quality controls and selected-stream PX4 binding; [software cases](spec/verification/tests/runtime/gnss-controls.md). | [T-10](#t-10) timing, [T-14](#t-14) physical behavior, [T-26](#t-26) live service, [T-49](#t-49)/[T-50](#t-50) targets. | A-05.9 |
| <a id="t-04"></a>T-04 | Consolidated | Bias monitors, session lifecycle, PX4 publication and VehicleIMU binding; [cases](spec/verification/tests/runtime/bias-stability.md) and [scoped source proofs](spec/verification/proofs/bias-stability.md). | [T-14](#t-14) physical decisions, [T-25](#t-25) composition, [T-26](#t-26) consumer delivery, [T-49](#t-49)/[T-50](#t-50) targets. | F-06.3 |
| <a id="t-05"></a>T-05 | Consolidated | Default-ON optional ZUPT, delayed eligibility, correction and diagnostics; [software cases](spec/verification/tests/runtime/zero-velocity.md). | [T-14](#t-14) false rest and efficacy, [T-25](#t-25) configurations, [T-26](#t-26) service, [T-48](#t-48) numerical bounds, [T-49](#t-49)/[T-50](#t-50) targets. | N5; N5-A1-A5, N5-A8 |
| <a id="t-07"></a>T-07 | Consolidated | Validated/frozen startup settings, live GNSS receipts and package/replay identity; [software cases](spec/verification/tests/runtime/navigation-configuration.md). | [T-10](#t-10)/[T-14](#t-14) physical tuning; [T-25](#t-25)/[T-26](#t-26) configuration/adapter acceptance; [T-49](#t-49)/[T-50](#t-50) target qualification. | F-06.2 |
| <a id="t-08"></a>T-08 | Consolidated | Direct rate software, fixed capacities, pole binding, explicit noise and storage budgets, native and actual adapter cases. Keep 250 Hz as default and 400/500 Hz experimental. See the [five allocations](#t-08-remaining-qualification-work). | [T-10](#t-10) timing and noise, [T-12](#t-12) statistics, [T-14](#t-14) tracking, [T-25](#t-25) builds, [T-26](#t-26) publications, [T-31](#t-31) proofs, [T-49](#t-49)/[T-50](#t-50) boards. | A-05.3 |
| <a id="t-15"></a>T-15 | Consolidated | The [paired scorer](../tests/benchmark/service.py) separates common and one-sided service. Development checks covered 24 synthetic pairs and three separate S-01 [simulated flights](../tests/system/px4/README.md). Keep actual rates and one-sided results. No flight ranking is implied. | [T-14](#t-14) independent matched inputs, [T-26](#t-26) closed-loop acceptance, [T-49](#t-49) target cost. | F-07.1 step 5 |
| <a id="t-16"></a>T-16 | Consolidated | Staged startup, partial capabilities and continuity are implemented. [I-05](spec/verification/px4-integration-tests.md#i-05--staged-startup-partial-service-and-first-attachment) checks compass return before GNSS. [S-02](spec/verification/px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery) checks airborne recovery. | [T-14](#t-14) recorded loss and return, [T-26](#t-26) actual service and reset behavior, [T-25](#t-25)/[T-31](#t-31) other profiles, [T-49](#t-49)/[T-50](#t-50) targets. | A-03.7 |
| <a id="t-19"></a>T-19 | Consolidated | [Source handoff](../tests/runtime/history/test_observation_history.cpp) has native coverage. [Separate delayed and output epochs](spec/verification/navigation-benchmark.md#recovery-during-sustained-turns) isolate the turn transient. A successful delayed reset can coexist with current output error. | [T-10](#t-10) real timing and source changes, [T-14](#t-14) physical tracking and recovery, [T-25](#t-25) mode and backend composition, [T-31](#t-31) changed caller evidence. | F-04.2; A-05.7 |
| <a id="t-20"></a>T-20 | Consolidated | [S-02](spec/verification/px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery) checks logged bias delivery. [I-16](spec/verification/px4-integration-tests.md#i-16--diagnostics-and-external-bias-calibration-consumer) checks the calibration consumer separately. | [T-26](#t-26) diagnostic delivery, consumer and persistence, [T-49](#t-49) cost and synchronization, [T-50](#t-50) deployment. | N4-A6 |
| <a id="t-23"></a>T-23 | Consolidated | Stable safety IDs, original fingerprints, exposure rules and [change impact checks](analysis/scenarios/baseline.md#reuse-of-verification-evidence) exist. A structural pass cannot renew validity. | [T-22](#t-22) reuse, reassessment and risk decisions, [T-51](#t-51) release disposition. | V-04 version validity |
| <a id="t-29"></a>T-29 | Consolidated | [Local evidence checks](guides/verification.md#retain-a-local-run) reject inconsistent revisions, configured tools, archived builds, commands, selections, supplemental results and review inventories. Changed inputs cannot inherit a pass. | [T-28](#t-28) release dependency and profile substitution, [T-74](#t-74) exchange failures. | V-02 step 4 |

### Earlier implementation boundaries

Legacy entries retain historical implementation scope. Their follow-ups refer to
open tasks or scoped completed results above; they are not independent queues.

| Legacy scope | Retained completed/implemented boundary | Follow-up / scoped evidence |
|---|---|---|
| F-01.1-F-01.3; F-02.1 | IMU/clipping/noise/bias policies and gravity sampling/eligibility/correction are integrated. Startup/gyro clipping remains rejected; gravity gate is not implemented. | T-14, T-19, T-49; T-53 for the gate |
| F-03.1; NB-G1-NB-G3, NB-G5 | Vertical recovery and default-OFF ground-effect event/policy/native composition exist; no terrain estimate or physical landing qualification is claimed. | T-18, T-21, T-37, T-40-T-45, T-49-T-50, T-57 |
| F-04.1; implemented part of F-04.2 | Bounded IMU/observation/context buffering, delayed fusion and current-time prediction are connected at the declared profile. | T-10, T-19, T-34-T-45, T-49 |
| F-05.1 | Nominal fixed lever-arm compensation and body-point output/reset deltas exist; installation uncertainty/covariance transport are not included. | T-66 |
| Implemented part of F-05.3 | Binary64 WGS84/ECEF/NED conversion and replay/module use exist with native/scoped formal evidence. | T-09, T-42, T-47-T-50, T-65 |
| F-05.4.1-F-05.4.11 | Datum/frame foundation, observations, directional statistics, histories, session/PX4 transactions, automatic rebase selection and scoped native checks are implemented. Cartesian equations and fixed PX4 output are retained. | T-09, T-42-T-44, T-47-T-50 |
| F-06.1; N4-A1-N4-A4 | Existing validity/reset/status and expanded bounded diagnostic producers/readouts/publications are implemented. Bias-stability software exists under T-04; physical qualification and complete target delivery remain open. | T-04, T-14, T-20, T-26, T-41, T-44, T-49-T-50. T-62 is optional. |
| A-01.1-A-01.12; A-02.1-A-02.2; A-03.1-A-03.6 | Portable ownership extraction, numerical-policy review, staged seed/capabilities/continuity, first attachment and actual consumer bindings are implemented at their recorded scopes. | T-01, T-14, T-16, T-24-T-26, T-34-T-45, T-49-T-50 |
| A-04.1-A-04.4 | Pressure conversion, shared height preparation and optional barometer/session/PX4 composition have native implementations. | T-17, T-24, T-37-T-45, T-48-T-50 |
| A-05.1-A-05.2; A-05.4-A-05.5 | Profile validation, input/context timing and selected-source continuation exist for declared profiles. Optional aggregate software exists under T-02; no qualified aggregate deployment or new direct-rate support is implied. | T-02-T-03, T-08, T-10, T-19, T-24, T-40, T-44-T-45, T-49 |
| Implemented part of V-02 | Canonical core/runtime per-file native cases, registration and selectable runner exist. Integration and release-evidence acceptance remain separate. | T-24-T-29 |
| Implemented part of V-05 | INS generated covariance prediction/reset, innovation products and Joseph kernels, derivation separation, certificates and native dispatch checks exist; generated arithmetic is the default. | T-46, T-48-T-49, T-64 |
| RF-01-RF-05; RT-01-RT-11; legacy A-01 PX4 refactor | Core/runtime/module refactors and file/ownership consolidation are complete within their accepted implementation scopes. | Relevant changed-source and target obligations above |
| DC-01-DC-08; DC-09 | Core defensive-check/call-graph review and reusable extraction/review-queue tooling exist. This is not automatic semantic review or removal of all retained checks. | T-30-T-31 |

## Canonical contracts and evidence

Use the affected contract and its dependencies rather than loading the full spec tree.
These references define scope/acceptance; they are not additional work lists.

| Area | Canonical entry |
|---|---|
| Runtime ownership, startup and capabilities | [Navigation architecture](spec/architecture/navigation-runtime.md), [session](spec/requirements/runtime/ins-session.md), [runtime guide](guides/navigation-runtime.md) |
| Input/timing/IMU and bias | [Sensor profile](spec/profiles/sensor-input.md), [input tests](spec/verification/sensor-input-tests.md), [PX4 IMU/bias binding](spec/requirements/integration/px4/imu-bias.md), [250 Hz profile](spec/profiles/px4-sih-250hz.md) |
| Staged operation | [Staged profile](spec/profiles/staged-ins.md), [portable acceptance](spec/verification/staged-ins-tests.md), [PX4 consumer acceptance](spec/verification/px4-staged-ins-tests.md) |
| Height and gravity | [Barometric profile](spec/profiles/barometric-height.md), [barometer tests](spec/verification/barometric-height-tests.md), [ground-effect tests](spec/verification/barometer-ground-effect-tests.md), [gravity observation](spec/requirements/core/gravity-observation.md) |
| Frames/geodesy/output | [Geodesy](spec/architecture/geodesy.md), [rebase architecture](spec/architecture/origin-rebasing.md), [reviewed decisions](analysis/origin-rebasing.md#reviewed-decisions), [origin profile](spec/profiles/px4-origin-rebasing.md), [sensor positions](spec/requirements/integration/px4/sensor-positions.md), [output frames](spec/requirements/integration/px4/output-frames.md) |
| Diagnostics/configuration | [Diagnostics](spec/requirements/runtime/diagnostics.md), [diagnostic tests](spec/verification/diagnostic-reporting-tests.md), [PX4 status](spec/requirements/integration/px4/status.md), [configuration inventory](guides/configuration.md) |
| Native verification | [Test design](spec/verification/tests/README.md), [implemented per-file scope](spec/verification/tests/implementation.md), [test runner](../scripts/verify_tests.py), [validation-data guidance](guides/validation-data.md) |
| Formal verification | [Evidence policy](spec/verification/assurance.md), [verification boundaries/resource limits](guides/verification.md), [runtime composition](spec/verification/runtime-composition.md), [traceability](../formal/agent-review/traceability-map.json), [codegen scope](../codegen/README.md#generation-scope) |
| AST/review | [Inventory design](spec/verification/source-inventory.md), [call-graph guide](guides/call-graph.md), [extractor](../scripts/call_graph.py) |
| PX4/target | [Integration guide](../apps/px4/README.md), [module architecture](spec/architecture/px4-module.md), [real-time contract](spec/requirements/integration/px4/real-time.md) |

## Legacy ID and link compatibility

Old IDs in existing documents are aliases into this inventory, not separate open
queues. One broad legacy task can map to several T-IDs; completion of one mapped
item does not close its siblings. Historical implementation scopes resolve to
the table above. Do not rename requirement or verifier-profile identifiers merely
to match this task numbering.

| Legacy reference | Current disposition |
|---|---|
| <a id="using-this-roadmap"></a>Planning rules | Inventory and closure rules above |
| <a id="work-sequence-and-ownership"></a>Execution order | Execution-order table; IDs are stable, not priorities |
| <a id="functional-work"></a>F-01-F-07 overview | T-01-T-23, T-46-T-51 and the closed implementation scopes |
| <a id="f-01--imu-and-bias-protection"></a>F-01 | Closed implementation; T-14, T-19, T-49 |
| <a id="f-02--gravity-aiding"></a>F-02 | Closed implementation; T-14, T-53, T-67 |
| <a id="f-03--height-protection"></a>F-03; NB-G | T-18, T-21, T-37, T-40-T-45, T-49-T-50, T-57 |
| <a id="f-04--timing"></a>F-04 | T-10, T-19, T-34-T-45, T-49 |
| <a id="f-05--sensor-location-and-frames"></a>F-05 | T-06, T-09, T-42-T-43, T-47-T-50, T-58, T-65-T-66 |
| <a id="f-054-implementation-order"></a>F-05.4.1-F-05.4.11 | Closed implementation; T-09, T-42-T-44, T-47-T-50 |
| <a id="f-06--diagnostics-and-configuration"></a>F-06 | T-04, T-07, T-20, T-26, T-62, T-70 |
| <a id="f-07--deployment-validation"></a>F-07 | T-09-T-21, T-48-T-51 |
| <a id="architecture-verification-and-tooling"></a>Architecture/verification/tools | T-01-T-04, T-22-T-48 |
| <a id="a-01--portable-navigation-runtime"></a>A-01 | T-01, T-34-T-45; extraction remains implemented |
| <a id="a-02--staged-ins-numerical-policy-review"></a>A-02 | Closed policy review. T-16 maps to T-14 and T-26 for physical and consumer qualification. Retain T-38-T-45 proof scopes. |
| <a id="a-03--staged-ins-service"></a>A-03 | T-14, T-16, T-26, T-38-T-45, T-49-T-50 |
| <a id="a-04--optional-barometric-height"></a>A-04 | T-17, T-37-T-45, T-48-T-50 |
| <a id="a-05--sensor-input-and-rate-qualification"></a>A-05 | T-02-T-03, T-08, T-10, T-19, T-40, T-44-T-45, T-49, T-67 |
| <a id="n4--health-and-diagnostic-reporting"></a>N4 | T-20, T-26, T-41, T-44, T-49-T-50, T-62 |
| <a id="n5--optional-stationary-updates"></a>N5-A1-N5-A8 | T-05; T-63 owns A6/A7 |
| <a id="n6--continuous-local-and-global-output"></a>N6-A1-N6-A7 | T-06, T-66 |
| <a id="v-01--remaining-proof-boundaries"></a>V-01/P01-P12 | T-34-T-45 respectively; numerical boundaries T-48 |
| <a id="v-02--design-and-execution-evidence-pilot"></a>V-02 | T-24-T-29 |
| <a id="v-03--ast-mapping-and-review-completeness"></a>V-03 | T-30-T-31 |
| <a id="v-04--analysis-inventory-and-version-validity"></a>V-04 | T-22-T-23, T-51 |
| <a id="dc-09--reusable-call-graph-review-script"></a>DC-09 | Tooling and T-30 baseline complete. T-31 owns semantic review. |
| <a id="v-05--generateddense-equivalence-proof"></a>V-05 | T-46, T-48-T-49, T-64 |
| <a id="doc-01--replay-documentation-entry-points"></a>DOC-01 | T-32 |
| <a id="doc-02--plan-and-document-reconciliation"></a>DOC-02 | T-33; proof bindings T-34-T-35 |
| <a id="completed-refactors"></a>RF/RT/DC completed scopes | Closed implementation scopes above |
| <a id="deferred-and-optional-decisions"></a>D-01-D-08; LATER-01-LATER-02; conditional options | T-52-T-73; open, not completed |
