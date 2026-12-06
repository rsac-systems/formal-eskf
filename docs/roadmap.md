# Unified Project Plan

This is the complete inventory of identified open work for the portable INS
library, its integrations and assurance. **T-01 through T-73 are the current work
IDs.** Legacy IDs below are reference aliases only; requirement IDs, proof-profile
IDs and approval states are unchanged. Current behavior belongs to the
[specifications](spec/README.md), not to this plan.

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
- Planned means queued work; Design means behavior/acceptance needs review;
  Partial means a scoped implementation/evidence exists with listed gaps;
  Review pending means prepared work is not accepted; Blocked names an external
  prerequisite; Deferred retains postponed scope; Decision pending retains an
  unapproved option. None is a requirement approval or deployment certificate.
- Requirements remain Draft until explicit owner approval. Goal/commit permission,
  agent self-review and passing checks do not approve an unresolved behavior.

## Execution order

The baseline reconciliation, source-binding preparation and direct binary64
packages **T-33–T-44** are complete at their recorded scopes. Current PX4/replay
callers use explicit producer and platform contracts. **T-45** closes the selected
direct binary64 source-contract graph and exact-model composition. **T-47** supplies
the accepted conditional geodesy bound. Continue with the applicable numerical,
profile and target qualification; these source results do not discharge them.
T-01 through T-08 already have scoped implementations; their remaining work is
qualification, not reimplementation. Subsequent work follows dependencies below.
For authorized changes, preserve behavior/defaults, test the affected scope,
self-review and complete necessary refactoring before a coherent commit. This
plan does not itself authorize implementation or commits.

T-02/T-03/T-04 target the PX4 revision pinned by the
[module architecture](spec/architecture/px4-module.md). Recheck actual producers,
controllers, defaults, failure paths and layer ownership during specification
review. PX4 alignment does not authorize copying allocation choices, adding
unsupported observations or fabricating missing sensor metadata.

The remaining tracks follow the displayed order. Their feature-specific checks,
error/resource budgets, meaningful native/unit/regression/composition tests,
before/after comparisons, documentation and traceability updates accompany each
feature; they are not postponed until the complete track is reached. Reuse
existing tests/tools. Broad document cleanup and a full analysis campaign do not
block independent feature work; an unresolved required behavior or acceptance
bound does block its affected implementation/claim.

Proof work reuses the scoped component and caller results in T-36–T-44 and T-46,
with dependency acceptance under T-45. T-47 is conditional on its explicit
arithmetic/library premises. Complete applicable T-48 obligations before
accepting a deployment claim that needs them; numerical and
target gaps do not block independent source-control or transaction properties.
The [runtime proof plan](spec/verification/runtime-composition.md) owns the
configuration and dependency allocation. No blanket hash refresh or opaque
success assumption closes stale evidence. Unavailable hardware and conditional
features do not block independent work; target evidence remains required before
target support claims.

The [runtime catalog](spec/index/runtime.md#design-and-acceptance) routes T-01
through T-08 to their canonical contracts, designs, profiles and acceptance cases.
T-01's five principles, T-02's six principles/cadence, T-03's six control
clauses, T-04's five bias-stability decisions and T-05's six stationary-update
decisions, plus T-06's output, T-07's configuration and T-08's six rate decisions,
have been reviewed.
T-01's numerical/build/target acceptance details remain open below. T-02's
aggregate path and T-03 through T-07 software behavior are implemented with scoped
native/adapter acceptance. T-08 adds experimental direct-rate software profiles.
Physical sensor/noise/trajectory and target-resource qualification remain open;
software completion is distinct from flight qualification and deferred proofs.

Rows marked Complete retain their closure boundary; other rows remain open. Counts are work items, not proof/test coverage or a
percentage of flight readiness.

## Functional specification and implementation

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-01"></a>T-01 | Partial | **Mixed-precision navigation runtime.** Five behavioral principles reviewed; [specification](spec/requirements/runtime/navigation-precision.md), [qualification profile](spec/profiles/navigation-precision.md) and [acceptance cases](spec/verification/tests/runtime/navigation-precision.md) define complete-session scope. Local binary32/binary64 paths with binary64 geography and scoped native tests are implemented; existing deployment profiles remain binary64 at 250 Hz. Numerical limits, admitted build combinations and target resource qualification remain open before binary32 deployment acceptance. | A-01.13 |
| <a id="t-02"></a>T-02 | Partial | **IMU integration and downsampling.** [Runtime/core contracts](spec/architecture/imu-aggregate-prediction.md) define one main F/P prediction per consumed aggregate, PX4-style accumulation and truncated covariance in local error coordinates. Accumulator, aggregate core, two-rate history/output/session binding and optional PX4 package are implemented with [native cases](spec/verification/tests/runtime/imu-accumulation.md). Replay retains direct producer profiles. Qualify producer noise, window skew, source/hold/motion errors, supported builds and target budgets. Preserve actual durations and direct defaults; no fine-input main covariance or full nominal-Jacobian extension. | A-05.8 |
| <a id="t-03"></a>T-03 | Implemented; software acceptance | **GNSS fusion and quality controls.** Independent live controls, reference/velocity/height transactions and selected-stream PX4 binding are implemented. [Acceptance](spec/verification/tests/runtime/gnss-controls.md) binds native and actual module tests. Physical/target qualification and new caller proofs remain open. | A-05.9 |
| <a id="t-04"></a>T-04 | Implemented; software acceptance | **Bias stability qualification.** Bounded independent monitors, session/reset ordering and actual PX4 publication/VehicleIMU consumer binding are implemented under the [contract/design](spec/architecture/bias-stability.md). [Four case families](spec/verification/tests/runtime/bias-stability.md) bind software acceptance. No monitor state/P writes, bias-use gate or new calibration writer. Scoped [monitor and direct-session source proofs](spec/verification/proofs/bias-stability.md) cover qualification and lifecycle; integrated/PX4 caller closure and physical/target qualification remain open. | F-06.3 |
| <a id="t-05"></a>T-05 | Implemented; software acceptance | **Optional stationary zero-velocity updates.** The default-ON ESKF_ZUPT selection, delayed rest/aid eligibility, correction, continuity separation and separate diagnostic outcome are implemented. [Case families](spec/verification/tests/runtime/zero-velocity.md) bind component/session and actual PX4 configuration/context paths. Physical false-rest/efficacy, general numerical envelopes, target qualification and new caller proofs remain open. | N5; N5-A1-A5, N5-A8 |
| <a id="t-06"></a>T-06 | Partial (qualification) | **Corrected local/global outputs implemented.** Portable body and delayed-covariance views identify session/reference/frame/sample epochs; PX4 global/reference publication follows the admitted reference/heading gates. Session, replay and actual PX4 position-controller/Commander fixtures cover geometry, resets and partial service. [Acceptance](spec/verification/tests/runtime/navigation-output.md); geographic/error/resource qualification and formal evidence remain open. No independent odometry or current covariance. | N6; N6-A1-A7 |
| <a id="t-07"></a>T-07 | Implemented; software acceptance | **Navigation configuration.** Composed startup validation, frozen settings, accepted live GNSS receipts and package/replay identity are bound to [native/adapter cases](spec/verification/tests/runtime/navigation-configuration.md). Physical tuning, target qualification and formal evidence remain separate. | F-06.2 |
| <a id="t-08"></a>T-08 | Implemented; experimental | Complete 250/400/500 Hz direct software profiles, fixed capacities, filter-pole binding, explicit noise, unchanged default object budget, native and actual PX4 adapter tests. Physical sensor/trajectory and board qualification remain T-08.3/T-08.4; no flight-support claim. | A-05.3 |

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

## Validation and analysis

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-09"></a>T-09 | Partial | **Geographic and model operating envelope.** Qualify geographic, projection/derivative, curvature, datum/geoid and physical-model limits over admitted distance, latitude, height and speed. Review automatic-rebase thresholds and out-of-envelope behavior. Finite-grid/host checks do not establish uniform numerical bounds or flight qualification; preserve the Cartesian model and fixed PX4 publication contract. | F-05.2; F-05.3; F-05.4 qualification |
| <a id="t-10"></a>T-10 | Design | **Sensor noise and timing qualification.** Establish producer noise/averaging, clock synchronization, independent truth, residual delay/half-period centering, source-transition effects and target budgets. Review calibrated profile inputs before rate or numerical acceptance; actual timing/noise calibration remains distinct from input-domain checks. | A-05.6 |
| <a id="t-11"></a>T-11 | Design | **Benchmark requirements and dataset admission.** Allocate capabilities, scenarios, metrics, physical error/response budgets, truth uncertainty and supported profiles. Admit data by calibration, timing, input/reference independence, diversity and license. Freeze tuning versus validation splits; proposed datasets and thresholds are not accepted evidence. | F-07.1 step 1 |
| <a id="t-12"></a>T-12 | Planned | **Benchmark scorer and false-pass controls.** Qualify scoring and result manifests with analytic fixtures and wrong-axis/time/unit, frozen/missing-output, skipped-correction and inflated-covariance controls. Keep production inputs separate from scoring truth. A changed estimator must not silently change the scorer or reference mask. | F-07.1 step 2 |
| <a id="t-13"></a>T-13 | Planned | **Independent synthetic regression baseline.** Establish independent INS/AHRS motion, stochastic/noise/fault campaigns, observable-state covariance checks and a frozen baseline. Reuse unit/codegen tests; dense/generated agreement is not an independent physical-model oracle. | F-07.1 step 3 |
| <a id="t-14"></a>T-14 | Partial | **Recorded-data disturbance and accuracy validation.** Add qualified recorded subsets and held-out runs for magnetic disturbance/WMM epoch/calibration, dynamics/free fall, clipping, outages and recovery. Measure accuracy, availability, false rejection, recovery and wrong-but-valid outputs; compare enabled/disabled features where useful and retain failed/excluded cases. | F-07.1 step 4; F-01/F-02 physical acceptance |
| <a id="t-15"></a>T-15 | Planned | **Matched-input estimator and closed-loop comparisons.** Compare estimators with matched inputs, and separately exercise closed-loop PX4 system behavior. Keep estimator accuracy, preprocessing, controller/simulator effects and target cost distinguishable; post-event publications must support cross-topic assertions. | F-07.1 step 5 |
| <a id="t-16"></a>T-16 | Partial | **Staged-service qualification.** Extend existing native/replay checks across motion/noise, aiding loss/recovery and actual consumer combinations, including the manual-heading-reset transient. Functional startup, partial capabilities, numerical continuity and first attachment already exist. Target and source-proof closure remain T-49/T-50 and T-38-T-45. | A-03.7 |
| <a id="t-17"></a>T-17 | Partial | **Barometric-height qualification.** Qualify pressure/model-altitude physics, mounting/reference uncertainty, GNSS-preferred concurrent height, source recovery and staged attachment. Conversion and source integration already exist. Preserve reviewed QNH handling; no new QNH-specific watcher or barometer lever-arm model is implied. | A-04.5 |
| <a id="t-18"></a>T-18 | Planned | **Ground-effect efficacy and tuning.** Compare matched near-ground sequences with independent truth and predeclared bounds, separating tuning from validation. Retain default-OFF packaging and existing delayed-event/native coverage. Synthetic dips do not establish physical benefit; terrain/HAGL remains T-57 and source proofs remain T-40-T-45. | F-03.2; NB-G4 |
| <a id="t-19"></a>T-19 | Partial | **Delayed-fusion and input-composition qualification.** Qualify real input timing, delayed/current-output tracking, selected-source handoff, mode/backend composition and physical effects. Fixed buffers, continuations and live caller integration already exist. Do not repeat implementation or inherit stale caller proofs; source closure remains T-34-T-45. | F-04.2; A-05.7 |
| <a id="t-20"></a>T-20 | Partial | **Diagnostic delivery and consumer qualification.** Confirm external logger delivery, source/frame/evaluation epochs, outcome/counter/reset interpretation and actual consumers. Native snapshots/reporting exist. Embedded cost and synchronization require T-49/T-50; source evidence remains T-41/T-44. Diagnostic availability does not itself prove estimator accuracy. | N4-A6 |
| <a id="t-21"></a>T-21 | Deferred | **SIH contact failure and upstream disposition.** Review the failed landing/contact case, timestep, oblique motion, contact boundaries and takeoff behavior before choosing a simulator patch or upstream report. Retain original landing acceptance and failed evidence; rerun after an approved remedy. Do not silently exclude the case or change ESKF to mask a simulator defect. | F-07.1 SIH contact |
| <a id="t-22"></a>T-22 | Partial | **FHA/FMEA/FTA analysis baseline.** Detailed [FMEA](analysis/fmea/README.md), [FHA](analysis/fha/README.md) and [FTA](analysis/fta/README.md) records and action IDs exist. Complete their open mitigations, physical/consumer qualification, severity applicability and owner residual-risk decisions. FMEA-A01 has a scoped resolution; other actions are not closed by it. No certification or accepted aircraft safety baseline is implied. | V-04 analysis scope |
| <a id="t-23"></a>T-23 | Partial | **Analysis inventory and change validity.** Stable scenario/case IDs, input fingerprints, contamination rules and offline structural checks exist. Review changed-input impacts and establish selected-release dispositions and residual-risk acceptance. Preserve original baselines; a structural pass or updated fingerprint does not renew analysis validity. | V-04 version validity |

## Tests, tools, evidence and documentation

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-24"></a>T-24 | Partial | **Requirement and test acceptance review.** Review applicable Draft requirements, test partitions, independent oracles and numerical criteria, including derived linalg and tilt-alignment obligations. Existing core/runtime per-file test implementation is complete within its recorded scope; passing tests or agent self-review do not approve requirements. | V-02 step 1 |
| <a id="t-25"></a>T-25 | Partial | **Scalar/backend/configuration test coverage.** Review required scalar/backend/macro profiles, structural gaps and registration/execution coverage. Retain meaningful existing cases and fill justified omissions; discovered IDs, AST symbols and raw case counts alone do not establish completeness. | V-02 step 2 |
| <a id="t-26"></a>T-26 | Partial | **PX4 component and module test plan.** Allocate integration requirements to actual component/uORB/module/consumer cases. Record inputs, independent oracle, assertions, profiles and execution entrypoints; identify missing and duplicate behavior. Native components, module fixtures and flight tests are distinct evidence. | V-02 step 5 |
| <a id="t-27"></a>T-27 | Partial | **Tool and replay test review.** Retain distinct defect detection for configuration/false-pass tooling and replay mapping, sequencing, failure propagation and output consistency. Consolidate duplicates only with a retained owner. CSV tests do not qualify ULog preprocessing or physical accuracy, and tool tests are not estimator coverage. | V-02 step 6 |
| <a id="t-28"></a>T-28 | Partial | **Execution evidence and release retention.** Bind native/formal/agent results with complete source, dependency, build, tool, fixture and configuration identities, durations and retrievable artifact hashes. Keep native execution, exact mathematics and scoped source proofs distinct; review the accepted release profile. | V-02 step 3 |
| <a id="t-29"></a>T-29 | Partial | **Evidence rejection and offline negative controls.** Reject missing, unknown, duplicate, stale or modified results and runner-owned outcomes with offline positive/negative fixtures. Preserve historical artifacts; a changed source/profile cannot inherit a prior PASS. This is evidence acceptance, not another estimator test campaign. | V-02 step 4 |
| <a id="t-30"></a>T-30 | Design | **AST-to-requirement baseline.** Establish reviewed versioned symbol-to-requirement/profile mappings, including new, removed, unclassified and configuration-dependent symbols. Reuse existing extraction and call-graph tools; hashes and declaration discovery do not establish semantic coverage. | V-03 mapping |
| <a id="t-31"></a>T-31 | Design | **Agent-review completeness.** Enforce one required conclusion per mapped review item/profile, with missing/duplicate/stale and baseline-change controls. Keep unmapped symbols visible and distinguish machine results from agent judgment. Depends on T-30; do not treat an AI summary as exhaustive review. | V-03 enforcement |
| <a id="t-32"></a>T-32 | Planned | **Replay documentation entrypoints.** Consolidate dependencies, dataset downloads, execution and output handling in one guide. Keep short runnable README commands until a verified replacement exists; link configuration/assumptions/validation limits instead of duplicating them. Test documented commands against actual entrypoints. | DOC-01 |
| <a id="t-33"></a>T-33 | Complete | **Document, issue and local-work reconciliation.** Canonical catalogs replace duplicate extension drafts; the [issue lineage](spec/README.md#github-design-lineage) preserves the ten design topics and identifies obsolete interface/claim text. Existing implementation and open qualification/analysis work are separated. Local research, prototypes, datasets and execution artifacts remain outside the committed baseline; the requested ECEF note is retained. T-34/T-35 own proof-binding reconciliation. | DOC-02 |

## Formal and numerical assurance

Existing exact/source results remain scoped to their revisions and assumptions.
Barometric helpers, staged numerical guards/attachment, source continuation,
ground-effect events/storage and diagnostics must be allocated to actual
producers/callers; reusing a helper does not prove a new composition.

The [Lean proof worklist](analysis/lean-proof-gaps.md) decomposes the mathematical
gaps below into review units, reuses existing theorems, and separates new models
from source-only and numerical obligations. It does not change these task IDs or
claim fresh proof execution.

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-34"></a>T-34 | Complete (inventory) | **Proof inventory and evidence identities.** Registered profiles, command/scalar/macro settings, harness/include candidates, tool identities and retrievable historical records are inventoried under the [reuse rules](spec/verification/runtime-composition.md#inventory-and-reuse-decisions). Unregistered history/output drafts are retained outside proof claims. Scoped owner and caller results are recorded under T-38–T-44; scoped dependency acceptance is recorded under T-45. Inventory alone does not establish proof acceptance or release evidence retention. | V-01/P01 |
| <a id="t-35"></a>T-35 | Complete (preparation) | **Session/PX4/replay source-binding migration.** Current verbatim definitions and all historical caller destinations are extracted with source/configuration identities and offline negative controls. Legacy Flow execution remains blocked before verifier selection; stale sources and obsolete outputs cannot overwrite retained artifacts. Scoped owner and current-caller proofs are recorded under T-38–T-44, with dependency acceptance under T-45. | V-01/P02 |
| <a id="t-36"></a>T-36 | Complete (scoped prediction) | **Output-predictor producer proofs.** The current non-integrated binary32/binary64 prediction owners, startup/configuration, all 64 storage/frame positions and matching nominal/IMU producers have complete checked results and semantic mutation controls. See the [claim boundary](spec/verification/proofs/output-predictor.md); non-integrated feedback/reset and direct session/caller source contracts are recorded under T-40–T-44. Integrated/additional profiles remain T-25; scoped dependency acceptance is recorded under T-45. | V-01/P03 |
| <a id="t-37"></a>T-37 | Complete (scoped source processing) | **Height-process producer proofs.** Current flat barometer/GNSS processing in binary32/binary64 and matching producers have complete checked results and semantic mutation controls, including authority, reporting and preservation of earlier writes after later failures. See the [claim boundary](spec/verification/proofs/height-aiding.md#flat-source-processing-boundary); selected session/geographic/caller contracts are recorded under T-40–T-44; current direct-session public-owner and producer closure is recorded under T-45. | V-01/P04 |
| <a id="t-38"></a>T-38 | Complete (scoped startup) | **Initialization and seed composition proofs.** The pinned direct-input binary64 layout has construction/admission, profile copies, ordinary and supplied-prior routing, common-epoch seeding, partial-failure publication and retained-owner/history allocation. Matching producer contracts, source-level composition and numerical exclusions are stated in the [startup boundary](spec/verification/proofs/ins-startup.md). Geographic source contracts are recorded under T-42; numerical accuracy remains T-47/T-48. Full dependency acceptance and deployment alternatives do not follow from this local result. | V-01/P05 |
| <a id="t-39"></a>T-39 | Complete (scoped caller protocol) | **Session configuration and phase proofs.** The pinned direct-input binary64 layout has setting/view and timing-coordinator frames, independent timing/capacity/domain checks and matching configure effects. Begin/completion queries cover actual receivers, selected IMU, common epochs, ordered failures, optional stationary updates, completion publication and duplicate-call refusal. See the [session boundary](spec/verification/proofs/ins-session.md). Producer, geographic and actual-caller contracts are recorded under T-40–T-44; scoped dependency acceptance is recorded under T-45. | V-01/P06 |
| <a id="t-40"></a>T-40 | Complete (scoped source) | **Direct binary64 prediction and aiding-sequence contracts.** The [prediction boundary](spec/verification/proofs/ins-prediction.md) covers current selected-IMU handoff, complete phase/row partitions, generated covariance transaction, GNSS/height/gravity/magnetic sequencing and ground-effect forwarding, with matching session-type quality/filter/reference/heading/gravity producers. Current history fields and retained storage have their [component boundary](spec/verification/proofs/imu-history.md#complete-input-and-interval-fields). Feedback/reset, geographic/attachment and actual-caller contracts are recorded under T-41–T-44; scoped dependency acceptance is recorded under T-45; numerical refinement/error bounds and other profiles remain T-47/T-48 and T-25. | V-01/P07 |
| <a id="t-41"></a>T-41 | Complete (scoped source) | **Direct binary64 feedback, reset and capability contracts.** The [feedback boundary](spec/verification/proofs/ins-feedback.md) covers reset reporting and routing, heading qualification/reset, numerical-intervention provenance, bias permissions, capability/output reports and matching session-type output prediction/feedback/reset producers, with all physical history slots. Coordinate-only heading/tilt changes retain real qualification. [Diagnostics](spec/verification/proofs/ins-diagnostics.md) and [bias stability](spec/verification/proofs/bias-stability.md) retain their owner boundaries. Geographic transactions and actual-caller contracts are recorded under T-42–T-44; scoped producer-graph/invariant acceptance is recorded under T-45; other profiles, numerical and target qualification remain separate. | V-01/P08 |
| <a id="t-42"></a>T-42 | Complete (scoped source) | **Direct binary64 geographic/frame/datum producer contracts.** The [geographic boundary](spec/verification/proofs/ins-geography.md) covers frame construction/preparation/commit, observation and fixed-reference output routing, paired height datum, complete two-source height-reference transport and output-history rebase with all physical slots. Coordinated origin transactions and current callers are recorded under T-43/T-44; scoped dependency acceptance and conditional inverse bounds are recorded under T-45/T-47; numerical/deployed-library qualification remains T-48. | V-01/P09 |
| <a id="t-43"></a>T-43 | Complete (scoped source) | **Direct binary64 coordinated origin transactions.** The [origin boundary](spec/verification/proofs/ins-origin-transaction.md) covers selection, first attachment and rebase preparation/publication, main state/P, height/datum, attitude/continuity and output participants, retained histories, failure precedence and the fixed consumer reference. Matching local geographic/output producers are allocated separately. Current PX4/replay callers are recorded under T-44; scoped graph acceptance is recorded under T-45; physical Earth-model accuracy, numerical bounds and target/concurrent publication remain separate. | V-01/P10 |
| <a id="t-44"></a>T-44 | Complete (scoped callers) | **Current PX4/replay caller proofs.** The [caller boundary](spec/verification/proofs/px4-replay.md) covers direct binary64 PX4 startup/ingress/protocol/providers/publications and explicit replay configuration/readers/tick/output projections. All historical obligations have current owners; native production fixtures and named negative controls accompany the source checks. Matching producer/layout acceptance is recorded under T-45, alternate profiles T-25, and external-library/target qualification separate. Legacy Flow execution remains blocked. | V-01/P11 |
| <a id="t-45"></a>T-45 | Complete (scoped composition) | **Proof dependency and traceability closure.** The [direct binary64 source graph](spec/verification/runtime-composition.md#p12-direct-session-source-graph) has matching construction, startup, history, prediction/correction, height, frame, feedback/reporting and caller contracts, with source/tool identity and complete-result reconciliation. Exact models cover initialization, constrained guards, height, frames, output tracking and direct/aggregate committed operations. This is reviewed contract composition under admitted pre-states, not unconditional IEEE reachability or a machine-checked whole-session refinement. Optional source profiles remain T-25; numerical/backend premises T-48; target and release qualification retain their owners. | V-01/P12; A-03.8; A-04.6; A-05/N4/NB-G formal impacts |
| <a id="t-46"></a>T-46 | Complete (scoped INS kernels) | **Generated/dense equivalence proof.** Pinned INS kernels have reproducible exact-real identities, matching source kernel/caller/producer evidence and finite-record numerical acceptance for exercised scalar/backend/compiler/macro configurations. The [claim boundary](spec/verification/proofs/codegen.md) covers symmetry/mirroring, selected-path statuses, overflow, aliases and failure preservation. This does not establish universal IEEE outcome equality or generator correctness; uniform numerical/library bounds and target resources remain T-48/T-49. | V-05 |
| <a id="t-47"></a>T-47 | Complete (conditional numerical) | **Geodesy convergence and numerical proofs.** The exact WGS84 inverse has a proved global contraction, an eight-step truncation bound and separate axis cases. Explicit arithmetic/libm error premises imply the agreed binary64 height and independent Cartesian reconstruction budgets over global latitude and ellipsoidal height −12,000–100,000 m; the [mathematical boundary](spec/verification/proofs/math.md) states every premise and additional ECEF/NED domain. This is the accepted conditional claim, not deployed-library qualification; discharge of those premises remains T-48. | F-05.3 formal scope |
| <a id="t-48"></a>T-48 | Design | **Numerical and dependency assurance boundaries.** Define and discharge required deployed linalg/libm contracts, scalar-format error budgets and repeated-step invariants for the accepted profile. Separate formal bounds, native high-precision checks and physical-model evidence; finite outputs and exact-real theorems do not establish library accuracy. Full proof of every Eigen/libm execution is not assumed. | V-01 open boundaries; V-05; F-05.2; F-07 |

## Target and release acceptance

| ID | Status | Work and completion boundary | Legacy references |
|---|---|---|---|
| <a id="t-49"></a>T-49 | Planned | **Real-time and resource qualification.** Establish non-throwing dependency behavior and allocation phases. Measure full call-chain CPU, peak RAM/stack, synchronization, response time and history costs under nominal/fault load, including logging, readers and forced stop. Host/SITL or simulator virtual time is not target WCET; required evidence precedes support claims. | F-07.2 |
| <a id="t-50"></a>T-50 | Blocked | **Target build, HIL and hardware validation.** Requires target hardware and an approved operating/test envelope. Establish target builds/interfaces, timing and HIL before hardware/flight qualification. Missing hardware is an explicit blocker for these claims, not for unrelated native or specification work. | F-07.3 |
| <a id="t-51"></a>T-51 | Planned | **Release acceptance and residual-risk disposition.** Review selected-profile functional, test, numerical, formal, physical and target evidence and analysis validity. Preserve failed/unknown results, limitations and owner risk decisions. This closes applicable T-09-T-50 obligations; it cannot convert an optional feature, unavailable evidence or unapproved requirement into a pass. | F-07; V-04 release scope |

## Deferred features and pending decisions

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
| PX4/target | [Integration guide](../integrations/px4/README.md), [module architecture](spec/architecture/px4-module.md), [real-time contract](spec/requirements/integration/px4/real-time.md) |

## Closed implementation scopes

This renumbering closes no work. The following previously completed/implemented
scopes are retained as historical boundaries, not whole-system verification.
Their remaining obligations are explicitly assigned to the open T-IDs above.
Requirement approval is tracked separately. New closures must retain the T-ID,
reviewed acceptance/decision reference and any remaining obligations.

| Legacy scope | Retained completed/implemented boundary | Open follow-up |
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

## Legacy ID and link compatibility

Old IDs in existing documents are aliases into this inventory, not separate open
queues. One broad legacy task can map to several T-IDs; completion of one mapped
item does not close its siblings. Historical implementation scopes resolve to
the table above. Do not rename requirement or verifier-profile identifiers merely
to match this task numbering.

| Legacy reference | Current disposition |
|---|---|
| <a id="using-this-roadmap"></a>Planning rules | Inventory and closure rules above |
| <a id="work-sequence-and-ownership"></a>Execution order | T-01-T-73 in displayed groups |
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
