# Unified Project Plan

This is the inventory of identified work for the portable INS library, integrations
and assurance. **T-01 through T-77 remain stable IDs.** Priority is the execution
order below, not the ID number. Requirement IDs, proof-profile IDs and approval
states are unchanged. Current behavior belongs to the [specifications](spec/README.md).

The open tables contain **53 work items**: 30 main work items and 23 deferred or
decision-pending items. 20 completed scopes and four
consolidated implementation items are retained in the closure record, outside the
open queue. These counts describe planning units, not proof coverage or readiness.

## Inventory and closure rules

- Keep every identified unresolved item in the open tables, including partial,
  blocked, deferred and unapproved choices. No open obligation may exist only in
  prose, another draft or a closing report without an owning T-ID here.
- The inventory covers the known scope; it is not proof that undiscovered defects
  or requirements cannot exist. Register a newly found gap immediately. An omission
  is a planning defect to correct, never evidence that the work was completed.
- Close an item only with reviewed scope and retrievable acceptance evidence, or
  an explicit owner decision not to adopt it. Preserve the ID and closure reason
  in the closed-work record; do not silently delete, waive or relabel unresolved
  work. Cancellation is distinct from technical completion.
- Never reuse or renumber these IDs when priority changes or an item closes. Append
  new IDs; use the displayed order and dependencies for scheduling. The legacy
  reference column and compatibility anchors preserve existing links.
- Consolidated means existing software acceptance is retained and every remaining
  obligation has an explicit owner elsewhere in this plan; it is not whole-feature
  completion or cancellation.
- Planned means queued work; Design means behavior/acceptance needs review;
  Partial means a scoped implementation/evidence exists with listed gaps;
  Review pending means prepared work is not accepted; Blocked names an external
  prerequisite; Deferred retains postponed scope; Decision pending retains an
  unapproved option. None is a requirement approval or deployment certificate.
- Requirements remain Draft until explicit owner approval. Goal/commit permission,
  agent self-review and passing checks do not approve an unresolved behavior.

## Execution order

The six proof-readiness steps and scoped direct binary64 packages T-33–T-44
are complete at their recorded boundaries. PX4 and replay callers retain
explicit producer and platform contracts. T-45 covers the selected source-contract
graph and exact models. T-47 covers conditional geodesy. Numerical premises,
additional profiles and target qualification stay open. Reuse accepted packages
where their inputs and assumptions still hold.

Preserve the output protections in T-77. Apply the [T-76 reuse checks](spec/verification/proofs/px4-replay.md#revalidation-after-deployment-changes)
when PX4 adapter or producer inputs change.

Prioritize work that can finish on the development host. Each row names the
next deliverable and the separate condition for accepting the wider claim.
The first three rows can advance without a board or new flight data. Earlier
host campaigns already cover baseline behavior. Repeat them only for changed
inputs, a new comparison or a failed control. When a prerequisite is missing,
keep its gap visible and move to the next independent deliverable.

| Order | IDs | Next deliverable | Acceptance still requires |
|---|---|---|---|
| 1 | T-24, T-25, T-26, T-30, T-31 | Review remaining oracle and profile partitions. Recheck changed callers and prioritize required methods in the [open layers](../formal/agent-review/open-layers.tsv). | Hosted results, applicable proof coverage and review of remaining criteria and Draft requirements. |
| 2 | T-28, T-29, T-74 | Specify a release dependency manifest and test substitutions beyond the recorded host selectors. Define how to exchange failed or incomplete results before expanding the pilot. | A selected release profile, archive and exchange policy. |
| 3 | T-13, T-12 | Investigate the [first usable position error](spec/verification/navigation-benchmark.md#recovery-during-sustained-turns) under T-14/T-19. Compare recovery and sustained error against independent truth when available. | Independent recordings and qualified statistics for calibration claims. |
| 4 | T-49, T-50 | Recheck host response and Cortex-M7 storage and stack estimates when the profile, compiler or adapter changes. Resolve the NuttX library and shutdown prerequisites before board integration. | Reviewed target budgets, a supported board build, full dependency and call-chain measurements, HIL and hardware. |
| 5 | T-09, T-10, T-11 | Establish operating margins, producer calibration, independent truth and held-out inputs before physical scoring. | Reviewed service limits, sensor timing, accuracy bounds and admissible data. |
| 6 | T-01, T-02, T-06, T-08 | Qualify precision, accumulation, output continuity and rates on the admitted profiles. Retain the binary32 reset reproducer for a separate fix review. | Accepted numerical and physical criteria, reset disposition and target resources. |
| 7 | T-14, T-15, T-16, T-17, T-18, T-19, T-20 | Run held-out disturbance, matched-input and consumer trials. Separate physical effect, validity, diagnostic delivery and closed-loop behavior. | Admitted recordings, reference uncertainty, actual consumer and target evidence. |
| 8 | T-22, T-23, T-51 | Reassess affected controls throughout development. Assemble release evidence, exclusions and unresolved risks for the selected profile. | Impact dispositions and owner decisions on severity, residual risk and release. |
| Paused | T-48 | Preserve numerical premises and counterexamples. | Explicit decision to resume. |
| Deferred | T-21, T-52–T-73 | Retain the SIH contact investigation and optional directions separately. | Each item's own prerequisite or decision. |

For authorized work, inspect actual source/callers, test the affected scope,
self-review and perform necessary refactoring before a coherent commit. This plan
does not itself authorize execution or commits. Do not change behavior or numerical
premises to make a proof pass. The [runtime composition plan](spec/verification/runtime-composition.md)
owns the proof profile and dependency allocation; the [Lean allocation](analysis/lean-proof-gaps.md)
owns mathematical subproblems. Numerical and target gaps do not block independent
control-flow or transaction properties.

T-01–T-08 software already exists at the scopes in the
[runtime catalog](spec/index/runtime.md#design-and-acceptance). The unchanged
baseline is direct binary64 at 250 Hz; mixed precision, aggregation and 400/500 Hz
retain their qualification limits. PX4 comparisons use the revision pinned by the
[module architecture](spec/architecture/px4-module.md). Alignment does not authorize
unsupported observations, fabricated sensor metadata or changed allocation policy.

## Formal and numerical assurance

Existing exact/source results remain scoped to their revisions and assumptions.
Barometric helpers, staged numerical guards/attachment, source continuation,
ground-effect events/storage and diagnostics must be allocated to actual
producers/callers; reusing a helper does not prove a new composition.

The [Lean allocation](analysis/lean-proof-gaps.md) retains exact models and
change-impact review units. T-45 records scoped source/exact-model composition;
T-47 records conditional inverse accuracy. T-48 retains deployed numerical
premise discharge. Optional aggregate/configuration claims retain T-02/T-25
qualification. Reuse existing theorems; this inventory is not an execution report.

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-48"></a>T-48 | Partial | **Numerical and dependency assurance boundaries.** [Premise ownership and claim boundaries](spec/architecture/numerics.md#numerical-premises-and-proof-readiness) are defined. Select and review the actual domains/budgets, then discharge required deployed linalg/libm contracts, scalar-format error bounds and repeated-step invariants for the accepted profile. Separate formal bounds, native high-precision checks and physical-model evidence; finite outputs and exact-real theorems do not establish library accuracy. Full proof of every Eigen/libm execution is not assumed. | V-01 open boundaries; V-05; F-05.2; F-07 |

## Validation and analysis

Define acceptance before measuring it. Apply relevant safety actions to each
affected work package; full analysis/release closure is not a prerequisite for
unrelated source properties.

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-09"></a>T-09 | Partial | **Geographic and model operating envelope.** Qualify geographic, projection/derivative, curvature, datum/geoid and physical-model limits over admitted distance, latitude, height and speed. Review automatic-rebase thresholds and out-of-envelope behavior. Finite-grid/host checks do not establish uniform numerical bounds or flight qualification; preserve the Cartesian model and fixed PX4 publication contract. | F-05.2; F-05.3; F-05.4 qualification |
| <a id="t-10"></a>T-10 | Partial | **Sensor noise and timing qualification.** [Producer checks](../tests/benchmark/README.md#producer-checks) screen recorded intervals and declared noise models. Establish producer noise/averaging, clock synchronization, independent truth, residual delay/half-period centering, source-transition effects and target budgets. Review calibrated profile inputs before rate or numerical acceptance; actual timing/noise calibration remains distinct from input-domain checks. | A-05.6 |
| <a id="t-11"></a>T-11 | Partial | **Benchmark requirements and dataset admission.** [Admission checks](spec/verification/dataset-admission.md) screen split metadata, signal lineage, reference coverage and peak uncertainty. Allocate capabilities, scenarios, metrics, physical error/response budgets, truth uncertainty and supported profiles. Admit data by calibration, timing, input/reference independence, diversity and license. Freeze tuning versus validation splits; proposed datasets and thresholds are not accepted evidence. | F-07.1 step 1 |
| <a id="t-24"></a>T-24 | Partial | **Requirement and test acceptance review.** Scaled vector and correlated tilt tests check independent identities. Review remaining Draft requirements, partitions and numerical criteria. Existing core/runtime per-file test implementation is complete within its recorded scope; passing tests or agent self-review do not approve requirements. | V-02 step 1 |
| <a id="t-22"></a>T-22 | Partial | **FHA/FMEA/FTA analysis baseline.** Detailed [FMEA](analysis/fmea/README.md), [FHA](analysis/fha/README.md) and [FTA](analysis/fta/README.md) records and [shared controls](analysis/mitigations.md) identify open actions. Complete physical and consumer qualification, assess response failures and obtain owner decisions on severity and residual risk. FMEA-A01 has a scoped resolution; other actions are not closed by it. No certification or accepted aircraft safety baseline is implied. | V-04 analysis scope |
| <a id="t-23"></a>T-23 | Partial | **Analysis inventory and change validity.** Stable scenario/case IDs, input fingerprints, contamination rules and offline structural checks exist. Apply the [evidence reuse limits](analysis/scenarios/baseline.md#reuse-of-verification-evidence) to the selected release. Reassess changed inputs and obtain residual-risk decisions. Preserve original baselines; a structural pass or updated fingerprint does not renew analysis validity. | V-04 version validity |

## Tests, tools, evidence and documentation

Existing test implementations and evidence tools remain the starting point.
These rows own missing acceptance, configuration or review behavior, not a request
to recreate the test suite.

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-12"></a>T-12 | Partial | **Benchmark scorer and false-pass controls.** [S-02](spec/verification/px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery) checks paired outputs, reported uncertainty and GNSS correction counts. [Pinned assessments](../tests/benchmark/README.md) cover noiseless INS peaks and delayed covariance scoring. The [service checks](spec/verification/navigation-benchmark.md#checks-shared-by-both-experiments) reject stale availability and impossible GNSS epochs. Turn checks also reconcile gravity activity and grid-aligned magnetic updates. Qualify the statistical assumptions and additional profiles before claiming calibration. | F-07.1 step 2 |
| <a id="t-13"></a>T-13 | Partial | **Independent synthetic regression baseline.** [Six deterministic INS cases](../tests/benchmark/README.md#portable-ins-regression) and [paired GNSS controls](spec/verification/navigation-benchmark.md#isolating-gnss-position-correlation) cover straight travel and a level turn with continuous GNSS and two outage durations. Validate error correlation, sensor scales and heading availability on independent recordings. Resolve covariance discrepancies before calibration. The [AHRS and INS core regressions](../tests/benchmark/README.md#core-attitude-regression) cover multi-axis reversal, lost compass observations, yaw drift and reacquisition. The [sustained turn comparison](../tests/benchmark/README.md#recovery-during-sustained-turns) separates restoration, first-second, later and final-window errors during GNSS loss and magnetic disturbances. Investigate the first usable position error after recovery with gravity aiding under T-14 and T-19 before choosing any T-53 policy. | F-07.1 step 3 |
| <a id="t-25"></a>T-25 | Partial | **Scalar/backend/configuration test coverage.** [Build identity checks](spec/verification/tests/profiles.md#scope-and-configurations) bind backend and switches at registration and execution. The [cross-build regression](spec/verification/tests/profiles.md#cross-build-regression) exercises all 16 core combinations, dispatch in ten of them, selected backend interactions, rates and both ZUPT builds. Complete remaining independent oracle, alternate build and platform-specific partitions before qualifying a supported matrix. | V-02 step 2 |
| <a id="t-26"></a>T-26 | Partial | **PX4 integration acceptance.** The [family plan](spec/verification/px4-integration-tests.md) allocates all 23 child contracts to I-01–I-18. The [manual host job](../.github/workflows/px4.yml) checks the pinned default package, module and scheduling results. The [alternate module runner](../tests/integration/px4/README.md#alternate-module-profiles) checks designated module witnesses and scheduler callbacks and resources for each named configuration. Disabled-learning module selections stay targeted. Confirm hosted execution and review remaining per-profile assertions and dependencies before release. S-series flights and Q-series target qualification have separate owners. | V-02 step 5 |
| <a id="t-28"></a>T-28 | Partial | **Execution evidence and release retention.** [Local retention](guides/verification.md#retain-a-local-run) binds source, tool roles, dependency search settings, selected cases or review commands, elapsed time and artifact digests. Qualify external dependencies, solver packages, fixtures, release profiles and storage independently. Keep native execution, exact mathematics and scoped source proofs distinct; review the accepted release profile. | V-02 step 3 |
| <a id="t-29"></a>T-29 | Partial | **Evidence rejection and offline negative controls.** Reject inconsistent revisions, configured tools, archived build files, command inputs, selections, supplemental results and review inventories. Review release-specific profile and dependency substitutions beyond local build, log, JUnit and host-profile consistency checks. Preserve historical artifacts; a changed source/profile cannot inherit a prior PASS. This is evidence acceptance, not another estimator test campaign. | V-02 step 4 |
| <a id="t-74"></a>T-74 | Partial | **SPDX requirements and evidence exchange.** The [3.1-RC1 pilot](analysis/spdx-adoption.md#e-pred-pilot-mapping) checks one retained E-PRED time-domain result per graph across INS and AHRS in both scalar formats. Reassess serialization compatibility before expansion to canonical bindings, failure and safety records, CI and release exchange. Preserve authority, IDs, approval states, analysis baselines and T-28/T-29 identity and rejection rules. No general conformance claim. | SPDX adoption request |
| <a id="t-30"></a>T-30 | Partial | **AST-to-requirement baseline.** The [portable declaration map](spec/verification/source-inventory.md) records function roles and requirement IDs. Require comparable compiler flags across the minimum set. Inspect changed callers and keep unclassified and external owners visible. Observed declarations do not establish execution coverage. | V-03 mapping |
| <a id="t-31"></a>T-31 | Partial | **Agent-review completeness.** The [offline report check](spec/verification/source-inventory.md#offline-function-report-check) rejects missing identities, stale inputs and profile mismatches. Open method decisions prevent an aggregate pass even for integration-only owners. Complete semantic review and resolve [open layer obligations](../formal/agent-review/open-layers.tsv) per property and profile. Keep agent judgment distinct from machine evidence. | V-03 enforcement |

## Functional specification and implementation

The remaining work here is qualification of existing software. T-03/T-04/T-05/T-07
are consolidated below: their source proofs, physical behavior, consumer delivery
and target costs have explicit owners in the open queue.

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-01"></a>T-01 | Partial | **Mixed-precision navigation runtime.** Five behavioral principles reviewed; [specification](spec/requirements/runtime/navigation-precision.md), [qualification profile](spec/profiles/navigation-precision.md) and [acceptance cases](spec/verification/tests/runtime/navigation-precision.md) define complete-session scope. Local binary32/binary64 paths with binary64 geography and scoped native tests are implemented; existing deployment profiles remain binary64 at 250 Hz. Numerical limits, admitted build combinations and target resource qualification remain open before binary32 deployment acceptance. | A-01.13 |
| <a id="t-02"></a>T-02 | Partial | **IMU integration and downsampling.** [Runtime/core contracts](spec/architecture/imu-aggregate-prediction.md) define one main F/P prediction per consumed aggregate, PX4-style accumulation and truncated covariance in local error coordinates. Accumulator, aggregate core, two-rate history/output/session binding and optional PX4 package are implemented with [native cases](spec/verification/tests/runtime/imu-accumulation.md). Replay retains direct producer profiles. Qualify producer noise, window skew, source/hold/motion errors, supported builds and target budgets. Preserve actual durations and direct defaults; no fine-input main covariance or full nominal-Jacobian extension. | A-05.8 |
| <a id="t-06"></a>T-06 | Partial (qualification) | **Corrected local/global outputs implemented.** Review the extra binary32 attitude-reset notification on a velocity-only reset with unchanged orientation. Preserve real frame-change notifications and recheck affected consumers and proof bindings before adopting a fix. Portable body and delayed-covariance views identify session/reference/frame/sample epochs; PX4 global/reference publication follows the admitted reference/heading gates. Session, replay and actual PX4 position-controller/Commander fixtures cover geometry, resets and partial service. [Acceptance](spec/verification/tests/runtime/navigation-output.md); geographic/error/resource qualification remains open under T-09/T-48–T-50; scoped caller/dependency acceptance and conditional geographic bounds are recorded under T-44/T-45/T-47. No independent odometry or current covariance. | N6; N6-A1-A7 |
| <a id="t-08"></a>T-08 | Implemented; experimental | Complete 250/400/500 Hz direct software profiles, fixed capacities, filter-pole binding, explicit noise, explicit default object budget, native and actual PX4 adapter tests. Physical sensor/trajectory and board qualification remain T-08.3/T-08.4; no flight-support claim. | A-05.3 |
| <a id="t-14"></a>T-14 | Partial | **Recorded-data disturbance and accuracy validation.** Add qualified recorded subsets and held-out runs for magnetic disturbance/WMM epoch/calibration, dynamics/free fall, clipping, outages and recovery. Include GNSS control/recovery, bias-stability decisions and ZUPT false-rest/efficacy under calibrated settings. Measure accuracy, availability, false rejection, recovery and wrong-but-valid outputs; compare enabled/disabled features where useful and retain failed/excluded cases. | F-07.1 step 4; F-01/F-02 physical acceptance |
| <a id="t-15"></a>T-15 | Partial | **Matched-input estimator and closed-loop comparisons.** The [paired scorer](../tests/benchmark/service.py) separates common and one-sided service. Repeat matched-input and separate closed-loop trials on frozen profiles and independent scenarios. Distinguish preprocessing, controller and simulator effects, synchronized publications and target cost. | F-07.1 step 5 |
| <a id="t-16"></a>T-16 | Partial | **Staged-service qualification.** [I-05](spec/verification/px4-integration-tests.md#i-05--staged-startup-partial-service-and-first-attachment) isolates compass return before GNSS. [S-02](spec/verification/px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery) exercises airborne GNSS recovery. Extend existing native/replay checks across motion/noise, aiding loss/recovery and actual consumer combinations, including live GNSS controls, ZUPT/continuity interaction and the manual-heading-reset transient. Functional startup, partial capabilities, numerical continuity and first attachment already exist. Target and full dependency acceptance remain T-49/T-50 and T-45; current caller contracts are recorded under T-44; nondefault proof profiles remain T-25. | A-03.7 |
| <a id="t-17"></a>T-17 | Partial | **Barometric-height qualification.** Qualify pressure/model-altitude physics, mounting/reference uncertainty, GNSS-preferred concurrent height, source recovery and staged attachment. Conversion and source integration already exist. Preserve reviewed QNH handling; no new QNH-specific watcher or barometer lever-arm model is implied. | A-04.5 |
| <a id="t-18"></a>T-18 | Planned | **Ground-effect efficacy and tuning.** Compare matched near-ground sequences with independent truth and predeclared bounds, separating tuning from validation. Retain default-OFF packaging and existing delayed-event/native coverage. Synthetic dips do not establish physical benefit; terrain/HAGL remains T-57 and enabled-profile/caller/dependency proof acceptance remains T-25/T-44/T-45. | F-03.2; NB-G4 |
| <a id="t-19"></a>T-19 | Partial | **Delayed-fusion and input-composition qualification.** Use [separate reset and output epochs](spec/verification/navigation-benchmark.md#recovery-during-sustained-turns) to check sustained turns on independently timed recordings. Qualify real input timing, tracking, source handoff and mode/backend composition. Fixed buffers, continuations and live caller integration already exist. Do not repeat implementation or inherit stale caller proofs; current caller contracts are recorded under T-44 and full dependency acceptance remains T-45; nondefault proof profiles remain T-25. | F-04.2; A-05.7 |
| <a id="t-20"></a>T-20 | Partial | **Diagnostic delivery and consumer qualification.** [S-02](spec/verification/px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery) checks logged IMU bias delivery. [I-16](spec/verification/px4-integration-tests.md#i-16--diagnostics-and-external-bias-calibration-consumer) tests the calibration consumer separately. Confirm end-to-end source, frame, epoch, outcome, reset and persistence behavior on the selected deployment. Embedded cost and synchronization require T-49/T-50; current caller contracts are recorded under T-44 and full dependency acceptance remains T-45. Diagnostic availability does not itself prove estimator accuracy. | N4-A6 |

### T-01 remaining qualification work

These are explicit completion tasks within T-01, not new top-level IDs or waived
acceptance criteria. The [precision profile](spec/profiles/navigation-precision.md)
owns the resulting values; this plan owns their completion tracking.

| Work | Status | Required output and completion boundary | Dependencies |
|---|---|---|---|
| Quantify tolerances | Planned | Inventory conversion boundaries and admitted magnitudes; derive per-quantity cast allowances, quaternion/covariance/solve residual limits and end-to-end/threshold-decision bounds. Record units, derivations and independent oracles; freeze and review criteria before acceptance runs. | T-09 geographic envelope; T-10 sensor/noise/timing; T-11 accuracy criteria |
| Qualify supported combinations | Planned | Define the candidate scalar/backend/codegen/algorithm/compiler/target matrix. Exercise complete-session and caller paths with justified interaction coverage; publish only combinations with reviewed criteria and matching evidence. Core compilation alone does not establish support. | T-01 implementation; quantified tolerances; T-25 profile coverage |
| Establish target time and memory budgets | Planned | Select the hardware and declare stage/full-cycle timing, peak stack and RAM limits. Measure normal, failure, full-history and rebase paths, including geographic scratch and adapter costs; review results against the limits. Host-only results cannot qualify an unavailable target. | T-49 resource qualification; T-50 target availability |

Binary32 deployment acceptance remains open until all three are satisfied. The
existing binary64 default and independent specification work remain available.

### T-08 remaining qualification work

The [rate contract/design](spec/architecture/navigation-rate.md) and five
[case families](spec/verification/tests/runtime/navigation-rate.md) define the
baseline. Keep direct 250 Hz default and 400/500 Hz experimental until qualified;
T-02 accumulation remains separate. The following details must be resolved before
new-rate acceptance; no concrete tolerance, coefficient or target budget is
inferred from approval of the design.

| Action | Status | Completion boundary |
|---|---|---|
| T-08.1 — Timing and storage | Implemented; physical admission qualification open | Explicit +/-5% software envelopes, fixed backing/active capacities and startup preflight. Native endpoint/exact-capacity tests and actual adapter rate tests. Measured producer jitter/load and supported hardware combinations remain open. |
| T-08.2 — Physical-time coefficients | Implemented; extended response qualification open | Mean-period pole matching, owned actual-dt/sample-time bindings and gravity whole-interval checks; analytic yaw and steady qualification scenarios. Full transient, jitter/source and nonlinear feedback error domains remain to qualify. |
| T-08.3 — Noise-unit and calibration binding | Partial | Units and ideal boxcar white-noise conversion documented; actual E-NOISE and independent stochastic fixture tested, with wrong-scaling controls. Actual sensor bandwidth/filtering/correlation, calibration and full navigation covariance/error statistics remain open. |
| T-08.4 — Tested board references | Planned; hardware dependent | With T-49/T-50, choose available boards/builds and declared sensor/system load, then set response deadlines/margins and full RAM/staging/call-chain stack budgets. Provide reproducible board configurations and corresponding results, including missed inputs/deadlines and fault/reset/aiding load. Other boards remain usable with their own qualification; no whitelist or universal rate guarantee. |
| T-08.5 — Implementation and acceptance | Software implemented; physical/target acceptance open | Native cases and actual PX4 Run/publication bindings cover three direct profiles. Keep 250 Hz default; 400/500 Hz experimental. TC-R-NAV-RATE-04 remains Pending without a tested board/deadline/stack result; formal evidence deferred. |

## Target and release acceptance

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-49"></a>T-49 | Partial | **Real-time and resource qualification.** The [host timing probes](../tests/integration/px4/README.md#real-scheduling-and-dependency-checks) match consumed IMU generations with phase and callback completion. Establish non-throwing dependency behavior and allocation phases. Qualify the deployment RAM budget with ground effect enabled. The [SITL object allowance](spec/verification/px4-integration-tests.md#i-12--ground-effect-producer-to-height-path) covers the host build only. Measure full call-chain CPU, peak RAM/stack, synchronization, response time and history costs under nominal/fault load, including logging, readers and forced stop. Host/SITL or simulator virtual time is not target WCET; required evidence precedes support claims. | F-07.2 |
| <a id="t-50"></a>T-50 | Blocked | **Target build, HIL and hardware validation.** Select a flight image with flash headroom for all retained modules. Resolve [NuttX port prerequisites](../apps/px4/README.md#nuttx-port-prerequisites), including C++20 dependencies, startup failure handling and timer retirement. The module remains POSIX-only. Require a registered, linked board build, approved envelope, timing, hardware and HIL for target claims. | F-07.3 |
| <a id="t-51"></a>T-51 | Planned | **Release acceptance and residual-risk disposition.** Review selected-profile functional, test, numerical, formal, physical and target evidence and analysis validity. Preserve failed/unknown results, limitations and owner risk decisions. This closes applicable T-09-T-50 obligations; it cannot convert an optional feature, unavailable evidence or unapproved requirement into a pass. | F-07; V-04 release scope |

## Deferred features and pending decisions

The SIH investigation remains deferred; it is not an optional estimator feature.

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-21"></a>T-21 | Deferred | **SIH contact failure and upstream disposition.** Review the failed landing/contact case, timestep, oblique motion, contact boundaries and takeoff behavior before choosing a simulator patch or upstream report. Retain original landing acceptance and failed evidence; rerun after an approved remedy. Do not silently exclude the case or change ESKF to mask a simulator defect. | F-07.1 SIH contact |

These decisions stay visible as unresolved work. Inclusion does not enable
the feature or authorize changing the current model.

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-52"></a>T-52 | Deferred | **Estimated magnetic field/bias and AUTO/3D.** Review magnetic-state dimension, observability, reset/proof impact and terrain-based realignment before adoption. WMM lookup alone does not require estimated magnetic states. | D-01 |
| <a id="t-53"></a>T-53 | Deferred | **Gravity innovation gate.** Quantify effective covariance, cadence, prediction/measurement correlation, prior uncertainty, valid rejection and tilt recovery before selecting thresholds. Existing gravity aiding remains unchanged. | D-02 |
| <a id="t-54"></a>T-54 | Deferred | **Wind, air-data and dynamic-pressure compensation.** Requires an admitted vehicle/sensor model and defensible wind/airspeed/airflow inputs, including any sideslip/drag scope. Existing pressure-height conversion does not implement these models. | D-03 |
| <a id="t-55"></a>T-55 | Deferred | **Emergency yaw recovery.** Review a separate estimator/recovery policy and its validity/reset behavior. Ordinary magnetic heading resets already exist and are not reopened as missing. | D-04 |
| <a id="t-56"></a>T-56 | Deferred | **Multiple sensors and estimator redundancy.** Review multi-IMU/GNSS selection, voting, blending, parallel estimators and failover. Continuation after a change to one selected source is already implemented; it is not redundancy. | D-05 |
| <a id="t-57"></a>T-57 | Deferred | **Rangefinder and terrain.** Define distance/reference, terrain/HAGL, uncertainty and lifecycle before adding observations and consumer outputs. GNSS/barometer height and current ground-effect handling do not provide terrain. | D-06 |
| <a id="t-58"></a>T-58 | Deferred | **Long-range/geodetic model extension.** Depends on T-09 and a separate core-model decision. Preserve the Cartesian formulation unless explicitly changed; coordinate conversion/rebasing does not itself add Earth-rate/Coriolis or geodetic-state dynamics. | D-07 |
| <a id="t-59"></a>T-59 | Deferred | **Automatic numerical/history-fault recovery.** Define reinitialization and downstream continuity after numerical or required-history faults. These retain restart behavior; ordinary aiding timeouts and admissible IMU calibration/source continuation are separate existing mechanisms. | D-08 |
| <a id="t-60"></a>T-60 | Deferred | **Independent heading/external attitude observations.** Define ongoing observation, source quality, timing, lifecycle, recovery and covariance, including any dual-antenna GNSS heading scope. One-time attitude/navigation initialization is not this feature. | LATER-01 |
| <a id="t-61"></a>T-61 | Deferred | **External pose/velocity fusion.** Review VIO/LiDAR/wheel or other sources, frames, timing, uncertainty, resets and shared-input correlation. Generic core correction primitives do not establish integrated source support. | LATER-02 |
| <a id="t-62"></a>T-62 | Deferred | **Full innovation covariance/NIS reporting.** Adopt only for a defined consumer with bounded storage/execution and valid statistical interpretation. Existing per-source summaries and diagnostic acceptance do not require full S/NIS export. | N4-A5 |
| <a id="t-63"></a>T-63 | Decision pending | **Running stationary gyro-bias observation.** Review rest evidence, Earth-rate limits, interval statistics and prediction/measurement noise reuse. Select a defensible approximation/correlation model or defer. Implement only if approved; do not block T-05 ZUPT. | N5-A6-A7 |
| <a id="t-64"></a>T-64 | Deferred | **AHRS codegen/additional specialization.** Require measured benefit and accepted derivation/equivalence/target costs before adoption. INS kernels exist; ordinary nominal/SO(3), solve and arbitrary-H paths are not automatically missing codegen. | V-05 conditional generation |
| <a id="t-65"></a>T-65 | Deferred | **Closed-form ECEF inverse adoption.** Retain the current iterative inverse and requested unstaged research note. Adoption requires separate precision, performance, stack and formal-cost review; The current method has the conditional T-47 proof; deployed numerical qualification remains T-48. | F-05.3 analytic-inverse option |
| <a id="t-66"></a>T-66 | Decision pending | **Additional installation/datum/output uncertainty.** Decide consumer claims and correlation handling for installation/datum uncertainty, covariance transport and current-output products. Nominal lever-arm compensation exists. T-06 exports only justified covariance; additional uncertainty models need explicit scope. | F-05.1/N6 conditional uncertainty |
| <a id="t-67"></a>T-67 | Decision pending | **Nondefault gravity-sampling cadence.** Define a behavioral/noise/timing profile and acceptance before supporting another cadence. A legal template instantiation or exposed parameter is insufficient. | A-05 conditional gravity rate |
| <a id="t-68"></a>T-68 | Decision pending | **Optical-flow aiding.** Review a concrete use case, range/terrain dependencies, observation/uncertainty model and source lifecycle. Keep any adoption distinct from generic external velocity and avoid duplicate tasks. | PX4 comparison option; D-06/LATER-02 relationship |
| <a id="t-69"></a>T-69 | Decision pending | **Auxiliary global-position aiding.** Define provenance, frame/datum, timing, uncertainty, reset/validity and shared-input correlation before adding a second global aiding path. | PX4 comparison option |
| <a id="t-70"></a>T-70 | Decision pending | **Live parameter updates.** Review atomicity, restart-required changes, active histories, configuration identity and evidence invalidation. Current startup/frozen settings remain the baseline. | PX4 comparison option; F-06.2 boundary |
| <a id="t-71"></a>T-71 | Decision pending | **Vehicle command integration.** Review supported global-origin/external-position/wind commands, acknowledgment, authority, reset and continuity semantics. Mathematical reset APIs alone do not implement PX4 command handling. | PX4 comparison option |
| <a id="t-72"></a>T-72 | Decision pending | **Unaided integrated-heading output.** Confirm a consumer and bounded integration/validity/reset semantics distinct from EKF yaw and emergency yaw recovery; do not invent another full estimator by default. | PX4 comparison option |
| <a id="t-73"></a>T-73 | Decision pending | **Installable CMake library package.** Decide install/export/find_package support and a standalone downstream-consumer acceptance case. Build-tree targets already exist. This is an unapproved delivery proposal, not a missing INS equation or an implementation authorization. | INS-library audit proposal |

## Closed implementation scopes

Completion is scoped, not whole-system verification or requirement approval.
The following items retain their acceptance boundaries and open dependencies.
Do not schedule their completed scope again merely to refresh counts.

### Completed work

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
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
| <a id="t-75"></a>T-75 | Complete (bounded pilot) | **TLA+ lifecycle evaluation.** The [PX4 model](analysis/tla-evaluation.md) checks ownership, callbacks, stop and restart under explicit synchronization assumptions. Retain the separate conditional cleanup check and adverse traces. Reassess source correspondence on lifecycle changes. Hardware timing and real synchronization remain under T-26 and T-49–T-50. | TLA+ evaluation request |
| <a id="t-76"></a>T-76 | Complete (direct callers) | **PX4 source bindings and proof selection.** Rechecked the 39 current T-44 queries against the pinned interface, including callback join failure and owner retention. [Reuse conditions](spec/verification/proofs/px4-replay.md#revalidation-after-deployment-changes) separate caller results from producer changes, scheduling and other deployment profiles. | T-28, T-29, T-44, T-45 |
| <a id="t-27"></a>T-27 | Complete (host checks) | **Tool and replay review.** [Supplemental test acceptance](spec/verification/tests/README.md) checks actual CTest results. Keep tool failure controls, decoded sensor selection and timestamp/unit tests, session sequencing and output preservation separate. Recorded ULog parsing and physical accuracy need their own data and validation under T-11–T-15. | V-02 step 6 |
| <a id="t-32"></a>T-32 | Complete | **Replay documentation.** The [replay guide](guides/validation-data.md) owns setup, sample data, commands, output replacement and validation limits for PX4 ULog and KITTI Raw. | DOC-01 |

### Consolidated implementation items

These four software tasks no longer appear as separate open implementation work.
Their remaining obligations are transferred below, not cancelled.

| ID | Status | Retained implementation and acceptance | Remaining owners | Legacy references |
|---|---|---|---|---|
| <a id="t-03"></a>T-03 | Consolidated | GNSS live fusion/quality controls and selected-stream PX4 binding; [software cases](spec/verification/tests/runtime/gnss-controls.md). | T-14/T-16/T-19 physical and service behavior; T-49/T-50 target qualification. | A-05.9 |
| <a id="t-04"></a>T-04 | Consolidated | Bias monitors, session lifecycle, PX4 publication and VehicleIMU binding; [cases](spec/verification/tests/runtime/bias-stability.md) and [scoped source proofs](spec/verification/proofs/bias-stability.md). | T-14/T-20 physical decisions and consumer delivery; T-25 wider/integrated composition; T-49/T-50 target qualification. | F-06.3 |
| <a id="t-05"></a>T-05 | Consolidated | Default-ON optional ZUPT, delayed eligibility, correction and diagnostics; [software cases](spec/verification/tests/runtime/zero-velocity.md). | T-14/T-16 false-rest, efficacy and service behavior; T-25 configurations; T-48 numerical bounds; T-49/T-50 target qualification. | N5; N5-A1-A5, N5-A8 |
| <a id="t-07"></a>T-07 | Consolidated | Validated/frozen startup settings, live GNSS receipts and package/replay identity; [software cases](spec/verification/tests/runtime/navigation-configuration.md). | T-10/T-14 physical tuning; T-25/T-26 configuration/adapter acceptance; T-49/T-50 target qualification. | F-06.2 |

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
| F-06.1; N4-A1-N4-A4 | Existing validity/reset/status and expanded bounded diagnostic producers/readouts/publications are implemented. Bias-stability software exists under T-04; physical qualification and complete target delivery remain open. | T-04, T-20, T-41, T-44, T-49; T-62 optional |
| A-01.1-A-01.12; A-02.1-A-02.2; A-03.1-A-03.6 | Portable ownership extraction, numerical-policy review, staged seed/capabilities/continuity, first attachment and actual consumer bindings are implemented at their recorded scopes. | T-01, T-16, T-24, T-34-T-45, T-49-T-50 |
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
| <a id="f-06--diagnostics-and-configuration"></a>F-06 | T-04, T-07, T-20, T-62, T-70 |
| <a id="f-07--deployment-validation"></a>F-07 | T-09-T-21, T-48-T-51 |
| <a id="architecture-verification-and-tooling"></a>Architecture/verification/tools | T-01-T-04, T-22-T-48 |
| <a id="a-01--portable-navigation-runtime"></a>A-01 | T-01, T-34-T-45; extraction remains implemented |
| <a id="a-02--staged-ins-numerical-policy-review"></a>A-02 | Closed policy review; T-16, T-38-T-45 qualification |
| <a id="a-03--staged-ins-service"></a>A-03 | T-16, T-38-T-45, T-49-T-50 |
| <a id="a-04--optional-barometric-height"></a>A-04 | T-17, T-37-T-45, T-48-T-50 |
| <a id="a-05--sensor-input-and-rate-qualification"></a>A-05 | T-02-T-03, T-08, T-10, T-19, T-40, T-44-T-45, T-49, T-67 |
| <a id="n4--health-and-diagnostic-reporting"></a>N4 | T-20, T-41, T-44, T-49, T-62 |
| <a id="n5--optional-stationary-updates"></a>N5-A1-N5-A8 | T-05; T-63 owns A6/A7 |
| <a id="n6--continuous-local-and-global-output"></a>N6-A1-N6-A7 | T-06, T-66 |
| <a id="v-01--remaining-proof-boundaries"></a>V-01/P01-P12 | T-34-T-45 respectively; numerical boundaries T-48 |
| <a id="v-02--design-and-execution-evidence-pilot"></a>V-02 | T-24-T-29 |
| <a id="v-03--ast-mapping-and-review-completeness"></a>V-03 | T-30-T-31 |
| <a id="v-04--analysis-inventory-and-version-validity"></a>V-04 | T-22-T-23, T-51 |
| <a id="dc-09--reusable-call-graph-review-script"></a>DC-09 | Closed tooling scope; T-30-T-31 remain open |
| <a id="v-05--generateddense-equivalence-proof"></a>V-05 | T-46, T-48-T-49, T-64 |
| <a id="doc-01--replay-documentation-entry-points"></a>DOC-01 | T-32 |
| <a id="doc-02--plan-and-document-reconciliation"></a>DOC-02 | T-33; proof bindings T-34-T-35 |
| <a id="completed-refactors"></a>RF/RT/DC completed scopes | Closed implementation scopes above |
| <a id="deferred-and-optional-decisions"></a>D-01-D-08; LATER-01-LATER-02; conditional options | T-52-T-73; open, not completed |
