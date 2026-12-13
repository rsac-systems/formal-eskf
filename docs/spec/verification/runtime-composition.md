# Runtime composition verification plan

**Status:** Scoped source-contract allocation and acceptance boundary. Requirement
approval and numerical/deployment qualification remain separate. Execution
identities and results belong to retained evidence, not this document.

## Scope and acceptance

This is the V-01 allocation for the portable-runtime extraction. Behavior remains
defined by [R-INS-SESSION](../requirements/runtime/ins-session.md) and its linked
component requirements. The [evidence policy](assurance.md) governs acceptance;
the [verification guide](../../guides/verification.md) owns commands and resource
limits. Source extraction, native regression and symbolic proof are distinct.

The runner's `delayed-output`, `height` and `module-flow` inventories retain their
existing profile IDs. A profile is accepted only with its source, harness,
transitive dependencies, tool/models, arguments, assertions and complete result.
Matching an entry-point name or an exit-zero label is insufficient. Historical
results remain historical until these identities and premises are reconciled.
Changed identity requires a rerun unless a reviewed, dependency-specific reuse
argument establishes that the checked program and contract still apply.

Keep the per-profile identity comparison, logs and results in retained evidence,
not this specification. Classify evidence as accepted/reusable, rerun required,
incomplete, stale binding or missing. These categories describe evidence, not
estimator defects. Do not use invocation counts as a functionality percentage.

## Inventory and reuse decisions

The runner owns registration: `./scripts/verify_esbmc.sh all --list` enumerates
unique `(harness file, profile, entry point)` keys without selecting a verifier.
The default `current` inventory excludes only the following ledger rows.

| Excluded scope | Disposition |
|---|---|
| `module-flow` | [Historical allocation](proofs/px4-replay.md#historical-obligation-allocation). Use current caller and producer evidence for matching claims. |
| `delayed-observations` | Legacy consumer bindings are stale. `session-selection` covers its own selected loops only. Unmatched obligations remain open. |
| `height-owner-invariants` selection and transaction | Historical public owner. Check the [height producers](proofs/height-aiding.md) and current session transactions separately. |

An exclusion confers no credit. A current pass covers only the selected profiles.
Never mix shard numbers across scopes. Keep this inventory separate from both
theorem counts and requirement coverage.
Retain command arguments, scalar/macro modes, bounds, runner/harness hashes,
producer contracts, generated-source bindings and the qualified tool/model identity
with each result. Resolve included sources and settings as well as the entry file.
Literal include scanning is only a dependency candidate list; it cannot establish
active preprocessor branches or semantic producer closure.

| Evidence disposition | Required interpretation |
|---|---|
| Reusable | The complete checked program, profile, tool/models, result and required producer evidence still apply, or a reviewed dependency-specific reuse argument is retained. No filename-based or automatic hash-refresh acceptance. |
| Rerun required | An applicable source/profile/dependency identity changed without an accepted reuse argument. Preserve the old result and its original identity. |
| Incomplete | A known owner obligation, failed/unfinished run or missing acceptance dependency remains. Older successes cannot override it. A raw RESULT record is only a candidate. |
| Stale binding | The harness/extractor still models a former owner or source shape. Repair correspondence before running; a successful extraction alone does not close the caller proof. |
| Missing | No applicable retrievable result exists in the declared evidence corpus. This is an evidence gap, not evidence of a production defect. |

Current non-integrated output prediction and flat height processing have the
scoped P03/P04 acceptance below. Remaining integrated/public owner paths and
session composition retain their separate obligations. Current `module-callers`
allocates the legacy P05-P11 obligations to session producers and actual adapters
under the [caller boundary](proofs/px4-replay.md).
The old `module-flow` executions remain blocked. Their current obligations are
allocated to `module-callers` and the session producers below; no legacy Flow
execution is included in the scoped source graph.
Record failed, malformed, negative-control and historical-only results separately;
never combine them into a current pass count.
A matching exact Lean baseline is reusable only for its stated mathematical
scope, not as a C++ result.

Unregistered top-level IMU/observation/output harness drafts remain local research.
Their successor boundaries are the registered `imu_*`, `observation_*` and
`output/` harness families. Some symbol names overlap; others were split or
renamed. Compare premises, properties and write footprints before reuse. Do not
register these drafts merely to enlarge coverage, delete them as presumed
redundant, or silently substitute them for the runner's selected files.

Keep machine-generated inventories, identity comparisons and execution logs in
retrievable local/release evidence. This plan owns disposition rules and closure
work, not a second mutable list of profile hashes. T-28/T-29 own release evidence
retention and enforcement; T-45 owns acceptance of the complete producer graph.

## Configuration boundary

| Family | Initial acceptance domain | Required dependencies |
|---|---|---|
| Output predictor | Existing binary32 and binary64 profiles; 64 physical history/staging slots, including inactive slots; fixed settings captured by the harness. | Actual interval/mean, propagation, initialization, typed ring/storage and frame producers; scalar models and their qualified tool behavior. |
| Height aiding | Existing source/scalar partitions, including barometer and GNSS; the harness's explicit fixed settings and two-source storage model. | Admission/filter/bias, selection, reset/recovery, navigation correction, bias limiting, reporting and storage producers. |
| Portable INS session | First target: binary64, fixed deployment layout/settings, generated core, exact attitude prediction/reset and heading-projected magnetic updates. | Bootstrap, IMU/observation histories, output, height, sensor policies, core transactions, frame/datum and geographic producers. |
| PX4/replay callers | Preserve each historical caller obligation and allocate it to its current owner. PX4 and replay have separate settings and scheduling. | Matching session/component evidence plus actual adapter ingress, provider, publication and replay-loop frames. |

Before a session proof run, capture the resolved `ESKF_CODEGEN=1`,
`ESKF_QUAT_APPROX=0`, `ESKF_RESET_APPROX=0`, `ESKF_MAG_TILT=1`, the complete
deployment feature/threshold definitions, settings values and capacities.
Use the existing profile definitions; do not copy thresholds into another
specification. Do not extend this initial domain to arbitrary runtime settings,
other capacities, AHRS, feature combinations or deployment backends. Component
dense proofs and generated-kernel proofs remain separate mandatory dependencies
when their contracts are composed into the generated session.

### Direct-session execution baseline

Use the existing [session support](../../../formal/cpp/esbmc/session/support.hpp)
and [deployment layout](../../../apps/px4/module/DeploymentProfile.hpp),
not a new set of copied defaults. The first T-40–T-44 acceptance scope is:

| Dimension | Binding and acceptance check |
|---|---|
| Types | INS 15-error state, binary64 local/geographic scalars, 64-bit verifier word model. The fixed-array proof backend is distinct from deployed PX4 matrix/Eigen. |
| Arithmetic | Generated INS products, exact attitude prediction/reset, magnetic Down-axis projection. Matching dense-contract and generated-producer evidence is required where composed; no IEEE equivalence is inferred from exact algebra. |
| Features | Direct IMU, 250 Hz deployment layout; barometer, gravity, magnetic-model support and ZUPT enabled; ground effect disabled. Record resolved build and layout selections, including defaults consumed by headers. |
| Storage | Layout capacities: IMU/output 64, context 128, GNSS 16, magnetic 64 and barometer 128; no IMU aggregation. Active lengths remain governed by the particular owner's premises. |
| Settings and inputs | Preserve each harness's symbolic domains. A fixed layout does not make timestamps, payloads, settings, source identities or callee outcomes fixed constants. Record literal values only where an existing profile actually fixes them. |
| Numerical execution | [C-NUMERICAL-PROFILE](../requirements/common/numerical-profile.md): round-to-nearest/even, no fast-math or FMA contraction, preserved subnormals for current source checks. FTZ portability and deployed libm accuracy are separate obligations. |

Before execution, retain the current runner `--list`, resolved command arguments,
active include paths, preprocessor selections and source/dependency identities.
Compare the actual instantiated types/layout against this boundary; a selected
profile name alone is not the check. Shard ordinals come from that inventory.
Retain the tool binary, patches, solver identity and applicable model qualification.
Existing results are reusable only under the identity and semantic rules above.

The [PX4 build](../../../apps/px4/module/CMakeLists.txt) explicitly disables
fast-math/FMA contraction. The portable CMake interface does not enforce the
complete numerical execution environment. Native acceptance commands must record
and establish their flags and runtime floating-point environment; an embedding
application owns the corresponding deployment obligation. Neither a menu choice
nor successful compilation discharges it. Other precisions, rates, accumulated
IMU and feature combinations retain their own work rather than silently enlarging
this baseline.

### Producer/caller acceptance order

Use this allocation before adding or executing a caller query. The linked proof
boundaries own detailed profile/property allocations; this table owns the edges
between them. An available component result is a candidate dependency, not an
automatic whole-row PASS. Record the selected result identities and unresolved
edges in execution evidence, without duplicating hashes in this document.

| Work / requirement | Premise and authoritative producer | Caller effect and acceptance boundary |
|---|---|---|
| T-40: R-IMU-HISTORY, R-INS-SESSION | `ImuHistory::delayed` selects null or the actual retained interval. The [history source contracts and induction](proofs/imu-history.md) establish valid metadata, chronology, eligibility and view lifetime. Current source contracts also cover [complete input/interval fields](proofs/imu-history.md#complete-input-and-interval-fields), including arrival forwarding and clipping availability/defaults. | The [actual handoff](proofs/ins-prediction.md#actual-selected-imu-handoff) binds `begin_fusion` to the real view/ring producer, exact prediction reference and history preservation up to prediction entry. [Phase](proofs/ins-session.md) and [prediction](proofs/ins-prediction.md) composition still requires matching metadata/epoch invariants and downstream producer effects. |
| T-40: R-IMU-SOURCE, R-BIAS-STABILITY | Ingress validates a source event before selected bias/P reset; history retains the original event/time. [Bias handoff](proofs/bias-stability.md) supplies scoped reset/monitor sequencing. | Current output and later delayed selection must not repeat a historical bias reset or qualify the wrong source. Combine source/reset, history and monitor evidence; physical switch transients remain T-10/T-19. |
| T-40: E-STEP, E-NOISE, R-INS-SESSION | Actual mean-rate/duration, fault-noise and bias-noise producers feed the matching prediction transaction. [Core/generated boundaries](proofs/codegen.md) supply only their stated statuses, results and frames. | Hold precedes real prediction; propagate each outcome and preserve allowed earlier commits. Matching arithmetic dependencies are required; successful finite output does not supply a PSD, libm-error or physical-noise premise. |
| T-40: R-OBSERVATION-HISTORY, R-GNSS-QUALITY | [Selection](proofs/ins-selection.md) supplies actual source/generation, payload and context epochs. GNSS quality, source policies and geographic preparation establish their own admission results. | Real aiding consumes selected data once in declared order. Actual quality/attachment/reset bodies remain dependencies; packet presence or a summary returning success cannot establish them. |
| T-40: R-MAGNETIC-MODEL, R-BARO-GROUND-EFFECT | Magnetic request conditions are captured before the optional provider response. Ground-effect events require their own admission, delayed selection and latch producer. | Preserve request/response fields, original conditions and failure/expiry order. The base layout disables ground effect; an enabled-profile result is required separately, not an assumption added to the base proof. External model accuracy remains a provider obligation. |
| T-41: R-OUTPUT-PREDICTOR, R-GNSS-RESET | [Non-integrated output feedback/reset](proofs/output-predictor.md) supplies exact endpoint checks, candidate/history preparation and commit frames. Core reset and sensor owners supply the actual state/P change and uncertainty. | Main-state reset policy must prepare every affected participant and forward the actual reset once; successful feedback precedes IMU completion. A later failure may retain earlier independent commits. Integrated output and wider reset-policy composition remain separate. |
| T-41: R-INS-CONTINUITY, R-INS-CAPABILITIES | Real-aiding clocks, reference/generation facts, initialized subspaces and regularization provenance come from their actual owners. Numerical guards require their stated valid state/P/basis domain. | Prove protected-state/frame behavior and capability decisions independently of a small variance. Do not use a capability result to assume the very source qualification it checks. Multi-step floating PSD/accuracy remains T-48; each numerical guard still needs its local source contract. |
| T-41: R-INS-DIAGNOSTICS, R-BIAS-STABILITY | [Diagnostics](proofs/ins-diagnostics.md) and [stability](proofs/bias-stability.md) provide scoped read/consume/monitor frames. Operational producers own the reported facts and epochs. | Preserve once-only accounting and non-mutating reads. A copied success flag is not proof of its producer, and reporting progress cannot refresh aiding clocks. |
| T-42: R-FRAME-OBSERVATIONS, R-HEIGHT-DATUM, R-NAV-OUTPUT | Geodesy, frame, precision and datum owners establish admitted conversions and matching frame/point/time identities. [Mathematical/source boundaries](proofs/math.md) separate exact identities from T-47/T-48 numerical obligations. | Actual observation/output preparation must preserve units, signs, rotations, lever arms and failure frames. Check finite-result routing separately from convergence/accuracy. Delayed covariance proxies cannot become current-output uncertainty guarantees. |
| T-43: R-ORIGIN-REBASE, R-INS-ATTACHMENT | T-40–T-42 supply main state/P, output histories, frame/datum, heading/tilt and continuity participant contracts. The session is the single writer. | Prepare all required candidates before coordinated publication, preserve each participant on preparation failure and retain fixed-reference representation. Actual commit footprints must exclude borrowed-record invalidation and unexpected writes. Rebase geometry does not establish Earth-model fidelity. |
| T-44: PX4-TIME, PX4-OUT, R-INS-SESSION | Current adapter/replay ingress, provider and publication paths supply original fields, clocks and invocation order. The [caller boundary](proofs/px4-replay.md) supplies current local contracts and retains the historical allocation. | Bind the actual current callers after applicable runtime producers. Keep external clock, scheduler, uORB and single-writer assumptions explicit; native consumer tests and target execution are separate evidence. |

For each edge, compare types, active macros, input domains, alias permissions,
success/failure cases and write footprints on both sides. A summary may admit
more behavior than its producer, never less. Keep arbitrary failures and permitted
partial writes; complete every required partition before composing the result.
If the caller reads data that a projection omitted, that projection is no longer
applicable. Do not infer dependency closure from matching symbol names.

Base cases come from construction/configuration/seed. Repeated calls require the
matching preservation step and history/loop induction. A valid pre-state assumed
for a local transition is not its own reachability proof. Numerical state/P
invariants and platform assumptions remain explicit open edges until established;
neither mutual summaries nor an older PASS can close a cycle.

## Contract allocation

Each row covers a distinct clause group of R-INS-SESSION. The P identifiers are
V-01 work items, not new requirement IDs or counts of proved features.

| Contract clause | Actual owner/source | Closure item |
|---|---|---|
| Valid settings, copied configuration, freeze and partial configuration commits | `InsSession` configuration and `InsStartup`; adapter validation | P05, P06, P11 |
| Single writer, borrowed views, calibrated inputs and common monotonic clock | Session ownership, history APIs and caller | P06, P07, P11; concurrency/platform premises remain external |
| Startup collection, readiness, attitude/navigation and common seed epoch | `InsStartup` and session startup methods | P05, P06 |
| Current-before-delayed prediction, held-before-real interval, selection/context | Session steps, IMU/observation histories and output predictor | P03, P07 |
| Magnetic consumption, captured conditions and optional provider result | Session magnetic steps and reference/lifecycle owners | P07, P11 |
| Feedback before interval completion, resets, validity and publication epochs | Output predictor, session output/reporting and adapter | P03, P08, P11 |
| Phase misuse, latched faults and retained earlier commits | All session phase transitions and failure paths | P06–P08 |
| Ordered innovation effects and once-only event drain | Session event buffer and caller drain sites | P08, P11 |
| Working frame, fixed consumer projection, MSL datum and coordinated migration | Geographic/frame producers and session frame transaction | P09, P10; valid projection domain remains explicit |

Height process P04 is a dependency of the fusion and reset paths. Geographic
producer gaps that predate extraction remain required for session acceptance.
Existing exact-real geometry/rotation/covariance theorems should be reused;
neither raw libm summaries nor finite-result checks establish numerical accuracy.

## Ordered work and proof boundaries

Source preparation and actual Lean/ESBMC execution are separate acceptance steps.
Do not change production behavior or narrow harness domains during preparation.

| Item | Preparation / acceptance obligation | Proof disposition |
|---|---|---|
| P01 | Inventory every registered profile and its historical/current evidence; classify identity differences and allocate session clauses/dependencies above. | Selected dependency identities, complete results and source-specific reuse decisions are required by P12; unrelated registered profiles are not counted as its acceptance scope. |
| P02 | Extract current session, PX4 and replay sources separately; retain every historical caller's destination; test changed/missing pins and output protection offline. | Current source bindings and caller allocation are recorded under P11. Extraction is correspondence evidence, not a refinement theorem; legacy Flow execution remains blocked. |
| P03 | Complete the output-prediction owner obligations below. | Accepted for the current non-integrated binary32/binary64 prediction scope and matching dependencies; integrated/session composition remains P07-P11. |
| P04 | Complete the height-process owner obligations below. | Accepted for current flat barometer/GNSS processing in both scalar formats and matching dependencies; public-update, geographic and session composition remain P07-P11. See the [claim boundary](proofs/height-aiding.md#flat-source-processing-boundary). |
| P05 | Bootstrap collection/readiness, arguments, exact seed writes and partial failures. | Scoped cold construction, admission, ordinary/supplied-prior routing, common seed and retained-owner/history checks are allocated in the [startup boundary](proofs/ins-startup.md), including matching producer dependencies. The selected graph is reviewed under P12; geographic numerical accuracy and target qualification remain separate. |
| P06 | Session configuration, call-phase protocol, faults and common epoch. | Scoped configuration/fault/refused-phase, independent shared timing arithmetic and timing preflight/coordinator checks are allocated in the [session boundary](proofs/ins-session.md). The actual timing call chain preserves P05 cold facts. Setting/view and timing frames have complete scoped owner/history allocation. Valid begin/completion protocols have independent-outcome checks under explicit producer contracts; matching producer bodies are allocated to P07-P11 and reviewed under P12. |
| P07 | Prediction, observation/context and magnetic-provider composition. | Scoped direct binary64 [prediction/aiding source contracts](proofs/ins-prediction.md) cover the current IMU handoff, complete prediction phases, generated covariance transaction, GNSS/height/gravity/magnetic sequencing and ground-effect event forwarding. Matching session-type quality, filtering, reference, heading and gravity producers accompany these caller results. Feedback, geographic/attachment and numerical-correction summaries retain P08–P12 and T-47/T-48 dependencies; this is not complete numerical or session refinement. |
| P08 | Feedback, real reset deltas/counters, validity and reporting frames. | Direct binary64 [feedback/continuity contracts](proofs/ins-feedback.md) allocate reset reporting and main-state policy, heading admission, numerical-intervention provenance, bias permissions, capability/output reports and matching session-type output prediction/feedback/reset producers. Coordinate-only heading/tilt refreshes retain their qualification rules. [Diagnostics](proofs/ins-diagnostics.md) and [bias stability](proofs/bias-stability.md) keep their separate owner contracts. Requires P06–P07 and matching numerical/geographic producers; P12 reviews the direct source graph; accumulated-input profiles, numerical error bounds and target qualification remain separate. |
| P09 | Geographic, datum and output-history rebase producer contracts. | Direct binary64 [geographic contracts](proofs/ins-geography.md) allocate frame construction/lookup/admission, datum handling, lever-arm/body output, fixed-reference publication, covariance projection and complete output-history rebase preparation/commit. Origin-candidate preparation retains its seven producer stages and disjoint scratch contract. ECEF inverse convergence, libm accuracy and Earth-model fidelity are not inferred from source routing; numerical obligations remain T-47/T-48. |
| P10 | Coordinated main/history/heading/tilt origin transaction. | Direct binary64 [origin transaction contracts](proofs/ins-origin-transaction.md) allocate automatic selection, rebase and first attachment, including main participants, unrelated owner/history frames and output preparation/commit footprints. Preparation failure preserves visible participants while allowing declared scratch changes and earlier independent selection work. Requires P07–P09; actual adapter invocation is allocated to P11 and the selected graph to P12; single-writer and target publication remain deployment premises. |
| P11 | Current PX4 and replay caller bindings, invocation and publication. | Scoped [current caller contracts](proofs/px4-replay.md) allocate startup, ingress, callback order, provider and complete topic bodies, plus explicit host replay projections. Every historical entry has a current owner. Matching layout/producer graph acceptance remains P12; no OS/STL/deployed refinement is inferred. |
| P12 | Review complete dependency/configuration closure and claims. | The direct binary64 source-contract graph is bounded by the acceptance conditions below. Exact mathematics, numerical assumptions, alternate profiles and deployed execution remain distinct. |

## P12: Direct-session source graph

The composed claim concerns ordering, arguments, status propagation, declared
write sets and publication at the direct-session baseline above. Each transition
retains its admitted pre-state and input premises. Arbitrary child failure and
permitted partial writes remain covered; an entire tick is not a rollback
transaction. This is a reviewed composition of source contracts and mathematical
invariants, not a single machine-checked whole-session refinement theorem.

| Edge | Required matching evidence |
|---|---|
| Construction/configuration to startup | Actual cold-owner construction, fixed deployment constants, parameter validation/copies, timing configuration, ordinary/supplied-prior seed and every retained owner/history frame. Constructor results must use a tool with qualified constant initialization. |
| IMU ingress to delayed prediction | Admission, mean rates, typed payload/ring operations and chronology induction, followed by the actual session handoff. The selected interval, history owner and estimator epoch must coincide; source reset occurs once at ingress. |
| Observation/context selection to aiding | Complete physical-slot storage, source/generation changes, selection and captured context; actual quality/lifecycle and observation preparation then supply the consumed decision. Packet presence alone is insufficient. |
| Prediction/correction to publication | Same-session process noise, quaternion/transition input and failure frames, generated/dense kernel contracts, Cholesky, coefficient products and finalizers. Match dimensions, bias masks and each legal alias arrangement; no finite, unit or PSD result is inferred from an unconstrained scalar return. |
| Height sources to public update | Same-session initialization, settings, admission/filter/bias, flat/geographic preparation, process, reset/recovery and all three GNSS authorities. The public update owns complete publication/rollback; private stages may partially change only its candidate. |
| Frame recovery to coordinated migration | Same-type rigid rebase, selected-axis resets, covariance products, geographic/datum conversion, output-history preparation and all transaction participants. All physical slots and unselected covariance cells remain covered. |
| Fusion completion to output/diagnostics | Actual feedback/reset, IMU acknowledgement, continuity, capability and diagnostic producers. Skipped bias monitoring pauses qualification while retaining anchors, elapsed qualification, source identity and consumed epochs. Reporting cannot create real-aiding progress. |
| Session to adapters | Current PX4/replay source bindings, preserved settings/layout and actual call order. Clock, scheduler, provider, publication transport and single-writer obligations stay explicit; no OS or deployed matrix-library proof is implied. |

The IMU-history component and session have different proof-backend type names.
Their direct binary64 binding is justified by the same 3-by-1 scalar storage,
coefficient access, zero/copy operations, mean-rate arithmetic and inherited
finite classifier. No history body invokes the differing transcendental or
Cholesky policies, inspects backend identity or treats payloads as raw bytes.
Corresponding named fields and all 64 physical slots define the relation; the
actual session handoff and seed/configuration contracts remain required. This
source-level transport is not an automatic inference for other backend types,
scalar formats or accumulator layouts.

Geodetic forward/inverse contracts use a separate unrestricted scalar-return
model, not the startup observer's shorter call recorder. The transport to the
session boundary preserves the same binary64 3-by-1 storage, coefficient access,
zero/copy behavior, constants, finite/absolute classifiers and production
arithmetic. Each pure scalar call may return any IEEE value. The inverse producer
checks all eight iterations and every early exit; it does not run through the
startup recorder. Session summaries admit arbitrary successful values and preserve
outputs on failure, matching these producer write sets. The session-type NED and
origin-construction producers remain separately required. This reviewed transport
does not prove libm accuracy or arbitrary backend equivalence.

Pressure conversion and positive-power contracts supplement the height allocation.
The PX4 caller consumes its supplied barometric altitude; it does not execute the
pressure conversion model. Atmospheric validity and pressure calibration remain
physical premises, independent of source status/publication checks.

Construction, configuration and seed establish the control/history base cases.
Preservation steps and temporal induction cover subsequent admitted operations.
Height history/control implications additionally require their matching bias and
source producers. Mathematical state/P invariants use the explicitly stated
algebraic and numerical premises; the source graph does not turn a local valid-P
assumption into an unconditional floating-point reachability theorem. No cycle
is closed merely because two summaries assume each other's success.

The [mathematical boundary](proofs/math.md) separates exact identities and the
conditional geodesy error result from deployed numerical qualification. T-48
retains arithmetic/libm error discharge, long-run IEEE covariance/attitude
bounds and external backend guarantees. Other rates, scalar formats, settings,
feature combinations and accumulated-input source composition remain outside
this first session profile. Target scheduling/resources and release evidence
qualification retain their own acceptance work.

### P03: Output prediction

Target `verify_output_prediction` in `formal/cpp/esbmc/output/prediction.cpp`:
`delayed-output-binary32-prediction` and
`delayed-output-binary64-prediction`. The `output-prediction` selector includes
these current non-integrated owners and their storage/startup/IMU/nominal
frame dependencies without invoking stale feedback/reset extraction.

1. Retain the current epoch/interval/period premises and their IMU producers.
   Check eligibility, mismatch/history-loss precedence and inclusive boundaries.
2. Check hold propagation before real propagation, exact inputs/durations/biases,
   and arbitrary successful or failed callee results. A later failure must retain
   the actual fault/publication semantics, not invented whole-tick rollback.
3. Check publication only after every required propagation succeeds. Cover all
   owner parameters, history/staging slots, metadata and frame/rebase fields.
4. Diagnose symbolic aggregate copies and equation/solver cost separately. Split
   control and frame checks only if they retain the same quantified domain and
   jointly cover the original obligation. Keep all physical-slot partitions.
5. Accept only with actual advance/mean, output-rate arithmetic, typed storage,
   initialization and frame producer evidence. Add semantic mutation controls;
   a parse error or timeout is not an accepted control result.

### P04: Height source processing

Target `verify_height_process` in `formal/cpp/esbmc/height_process.cpp`:
`height-owner-invariants-binary{32,64}-source{0,1}-process`, where source 0 is
barometer and source 1 is GNSS.

1. Preserve admission, barometer preparation, bias update, reset, fusion,
   bias-limit and recovery order, including source-authority decisions.
2. Check exact inputs and the producer-declared write footprint at each stage.
   Preserve arbitrary result/status/state/P outputs and earlier successful writes
   when a later stage rejects; do not assume whole-process atomicity.
3. Include copied settings, origin, source sessions, tick/result/report fields and
   state/P frames. Fixing the profile does not imply arbitrary settings coverage.
4. Review repeated symbolic aggregate snapshots before changing solver budgets.
   Remove a snapshot only after showing that the same pre/post-state relation is
   still checked. No finite-input or successful-callee assumption may replace it.
5. Accept all four profiles with their actual admission/filter/bias,
   reset/recovery, correction/bias-limit, reporting and storage dependencies.
   Retain matching positive baselines and semantic negative controls.

## P05/P06 closure obligations

These property groups fix the T-38/T-39 scope and its producer dependencies. A new
profile or a successful local query does not close the whole group. Preserve these obligations
when splitting queries; record commands and results in evidence, not as a percentage
of requirement coverage.

| Group | Required acceptance | Allocation |
|---|---|---|
| Navigation-prior startup | Actual caller admission/order; exactly six position/velocity diagonal replacements; unchanged remaining seed; prepared frame/datum/height at the endpoint; no geographic publication on rejection. Matching seed and geographic producer contracts remain required. | T-38; geographic numerical claims stay in T-42 rather than being inferred from caller routing. |
| Configuration domain and copies | Independently specify/check every static parameter predicate and precedence; complete profile input frames and constructor/configuration copies, including rejected profiles and component-configuration failures. Cold metadata alone is insufficient. | Static admission/first-diagnostic and complete input frames are checked for the pinned direct-input binary64 layout; constructor profile copies and fault precedence have matching caller/producer checks; T-38 startup and T-39 setter/timing frames have separate retained-owner allocations. |
| Complete owner and history frames | Enumerate each affected owner's write set; check retained configuration, unrelated state, diagnostics and all physical history slots. Include partial child commits before a later failure; do not assume callback-wide rollback. | The four setters and configuration view have complete typed-field/history allocation for the pinned T-39 layout; timing configuration additionally composes complete participant effects with unrelated-owner projections. T-38 startup routes/common seed add typed unrelated-owner projections and complete history checkpoints around their separately checked participants. The valid-phase protocol checks ordering and epoch publication under explicit contracts; its numerical/history/geographic producer bodies remain separate. |
| Timing and capacity formulas | Independent acceptance predicates for IMU, observation, output and height timing; integer bounds/overflow, equality cases, derived capacities and complete configure effects. Preflight-to-commit implication alone is insufficient. | Scoped helper/domain, complete configure effects and timing-coordinator frames are checked under T-39. |
| Valid phase and common epochs | Actual successful and failing phase transitions across begin-fusion, completion and feedback; exact producer arguments and once-only phase/epoch publication. Retain required prediction, aiding, feedback and reporting producer evidence. | T-39 has scoped begin/completion routing with independent producer failure and both stationary-update modes; T-40/T-41 retain prediction/aiding/feedback bodies, T-42/T-43 geographic transactions and T-45 final graph acceptance. |

For the last group, local caller queries may use explicit contracts with arbitrary
producer failure. T-40/T-41 use those protocol premises rather than assuming that
the entire T-39 composition has already passed. Final composition accepts neither
side until both the actual callers and matching producer obligations are checked.
This separates the verification order without deleting the end-to-end obligation.

## Source extraction boundary

`formal/cpp/esbmc/module_source.py` extracts current session, PX4 and replay
function definitions verbatim. The manifest records their file/line spans and
hashes, pinned declarations/settings, and each historical entry's destination.
Replay's former standalone prediction/loop obligations now include its session
caller and the actual runtime owner. No loops, exceptions, publication suffixes
or class names are rewritten into the old harness model. The hash-pinned lexical
reader is not an AST parser, executable harness migration or a refinement proof.

The manifest covers selected review definitions, not every function or active
configuration. Transitive numerical/storage producers and resolved build settings
remain separate acceptance dependencies. Missing/changed sources, unknown or
unallocated groups, obsolete output files and linked/source output destinations
must be rejected before replacement. Offline tests compare original source spans,
all registered caller entry points and negative controls without executing a solver.

Current executable adapters use `module-callers`, including the separately
recorded replay projections and native correspondence controls in the
[caller boundary](proofs/px4-replay.md). The original review-only extraction mode
and its historical allocation remain available; they do not authorize executions.

The legacy `Flow` harnesses do not model the current session owner. The runner
must reject `module-flow` execution before invoking the solver until bindings are
reviewed and migrated. Extraction success and offline fixture success cannot
unlock that proof claim. `--list` remains available for inventory. This also blocks
an `all` run containing the pending suite; component suites remain selectable.

Keep solver runs sequential under the documented aggregate memory/swap limits.
Full target scheduling, WCET/stack, external library accuracy, physical model
validity and machine-checked Lean-to-C++ refinement remain outside this allocation.
