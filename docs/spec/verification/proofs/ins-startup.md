# INS startup

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

The `startup` selector checks the actual `InsStartup` implementation for
[R-INS-STARTUP](../../requirements/runtime/ins-startup.md). Its first acceptance
domain is binary64 with the fixed-array verification backend. Parameters,
pre-state, inputs and summarized arithmetic results retain their full IEEE
domains. Configuration checks do not assume that settings are already valid.
This component boundary does not establish complete session startup or approve
the caller-qualified initial-attitude/navigation routes.

| Boundary | Properties |
|---|---|
| Configuration and reset | Exact finite/positive domain, ratio and norm bounds, threshold-product overflow/underflow, copied settings, borrowed views, cleared filter and readiness. |
| Collection | Separate acceleration/angular periods and weights; first-sample bypass; input/arithmetic rejection; motion may update the filter without making a seed ready; inclusive readiness bounds. Separate and borrowed-filter inputs are both checked. |
| Gravity-derived seed | Readiness guard, force axes/signs, vertical-pitch roll gauge, half angles, scalar-first quaternion coefficients, normalization before covariance and first-failure propagation. |
| Supplied attitude | Finite positive NED variances, no second normalization, zero position/velocity/bias seeds and complete publication/failure frames, including an attitude borrowed from the output state. Unit-norm qualification belongs to the session caller. |
| Covariance construction | Ordered `R^T D R` transport, configured position/velocity/bias diagonal blocks, all cross-block zeros, all-coefficient finite rejection and state/P publication together; candidate/output alias included. |
| Arithmetic producers | Actual vector scaling/addition, ordered norm reduction, 3-by-3 products, scalar-first rotation coefficients and quaternion normalization/division, with input/output frames. |

Collection and seed harnesses use summaries at numerical function boundaries.
They check arguments, call ordering, complete successful outputs and preserved
outputs on failure. Their results are conditional on the separately checked
producer contracts. Unrestricted scalar root/trigonometric returns deliberately
retain failure paths; they do not prove the target math library's accuracy.
Comparisons preserve signed zero and NaN classification, not NaN payloads.
Covariance construction checks every coefficient. Seed publication uses an
independent arbitrary index over all 225 cells: universal quantification proves
the complete equality without duplicating large branch conditions per cell.
The production matrix and all input coefficients remain unrestricted.

`./tests/tools/test_esbmc.sh --startup` exercises reachable positive witnesses,
GCC/Clang unoptimized/optimized builds, and semantic mutations of production
configuration, collection, transport, seed and publication logic. A mutation
must fail at its intended assertion. A parse error or timeout is not detection.
These controls test oracle sensitivity and do not replace arbitrary-input proofs.

## Exact seed mathematics

[Initialization.lean](../../../../formal/lean/FormalESKF/Initialization.lean)
models the actual roll/pitch half-angle coefficients and exact atan2 convention,
including the vertical-pitch zero-roll gauge. The constructed quaternion is unit
and rotates the supplied force to navigation negative Down. This establishes
alignment of that vector, not that the measured force is gravity or that heading
has been observed.

The complete covariance equation is block diagonal in position, velocity,
body-angle, accelerometer bias and gyro bias, with attitude block `R^T D R`.
Nonnegative configured variances imply PSD. The tilt-only seed explicitly has
zero navigation-Down attitude variance; the claim is PSD, not strict positive
definiteness or qualified yaw. Supplied unit attitudes use the same construction.
Zero state fields and seed P establish the exact core unit-attitude/PSD invariant.
Later heading/navigation attachment, source transactions, floating-point norms
and covariance error remain separate obligations.

## Cold construction

`session-construction` checks the actual constructor under the same direct-input
binary64 layout. Parameters and both atmospheric power returns are unrestricted.
It establishes 16 typed startup facts: uninitialized/unconfigured flags, idle
phase, zero estimator/seed/covariance epochs, admission count and context time, fresh 128-slot
context-ring metadata, and unseeded IMU/observation/output/continuity participants.
Invalid configuration may latch a fault; healthy construction is not asserted.

The numerical component validators and barometric configuration execute their
actual bodies. Three explicit boundaries keep encoding bounded:

- The static parameter validator has an arbitrary acceptance/rejection result.
  A matching actual-body query checks its accesses and the declared cold-field
  frame and complete typed input profile on a separate unrestricted owner/profile.
  The input frame covers every setting, identity, scalar/vector coefficient and
  engaged optional noise value, including settings inactive in the direct-input
  layout. Comparisons preserve signed zero and NaN classification, not padding
  or NaN payloads. This does not establish its domain predicate or rejection text.
  The separate domain/first-error composition is described below.
- Four exact storage shapes use complete positive-zero effects: 1x1, 3x1, 3x3
  and 15x15. Both actual and summarized operations are checked for every cell,
  using an independent arbitrary cell index. No old coefficient is constrained.
- The scalar power endpoint supplies two independent IEEE returns. The actual
  `StandardMath` forwarding method preserves both argument pairs/results. Its
  token rename follows the existing libm policy and makes no accuracy claim.

The selector includes all matching dependencies. Native GCC/Clang controls
exercise valid/invalid configuration, both validator decisions, library failures,
every zero-storage coefficient and distinct power arguments/results. Mutations
check premature readiness/timing, nonzero epochs, context capacity and swapped
power operands. An illicit write through the validator's const profile reference
must fail the input-frame control. The constructor profile requires a 6 GiB verifier limit within
the [OS aggregate/no-swap execution policy](../../../guides/verification.md#proof-execution-resources); measurements remain run
evidence rather than a worst-case resource guarantee.

These are initial facts. The actual-chain [timing frame check](ins-session.md#cold-frame-composition)
preserves them through timing configuration, except for the intended
configured-flag update. Complete profile copies are checked below; other initial
owner fields and later configuration frames remain separate;
static cross-owner admission is checked below, while each component retains its
own numerical-domain obligations.

## Constructor profile and fault composition

`verify_session_construction_profile` executes the same actual binary64,
direct-input constructor with unrestricted settings, static-validator decisions
and barometric producer statuses/results. It checks:

- Complete estimator, startup, continuity, observation/filter timing, output,
  height/precision/bias-learning, GNSS, session settings/identities and magnetic
  lookup configuration copies, including rejected profiles.
- The independent map radii and nominal periods, both height-bias initializations,
  and output interval initialization, including non-finite and signed-zero cases.
- Exactly one barometric call on the actual default member with the original
  model/sensor references; complete successful cache publication or default-cache
  retention on rejection.
- Complete input-profile preservation and ordered static/startup/continuity/height
  diagnostics. A barometric failure overrides the diagnostic and latches one
  initialization fault with the exact status and operation; no success is assumed.

The static-validator and zero-storage summaries retain the boundaries above.
The barometric summary allows every status and complete IEEE cache result, without
assuming a physically usable or finite success. Its exact-type producer executes
actual configuration on an arbitrary old cache, preserves the complete input
profile, checks both power requests and every successful field, and retains the
entire old cache on failure. Three disjoint parameter regions exhaust non-finite,
finite-invalid and finite-valid inputs; power returns remain unrestricted. The
shared atmospheric oracle supplies equations and rejection order independently
of the production converter. All caller/producer regions, existing static and
zero-storage dependencies and the qualified power forwarding are required.

Native compiler witnesses and semantic mutations check wrong copied fields,
misrouted source references, diagnostic precedence, fault counting, incomplete
cache publication and failure writes. The reference/initialization preflights
must pass with the qualified tool before execution; a local constructor's object
identity cannot be replaced by an invented copied temporary. These claims do not
establish unrelated session fields, all later setter frames, component-domain
completeness, atmospheric accuracy or repeated-run numerical invariants.

## Static parameter domain

The `parameter-domain` construction profile executes the actual
`InsSession::parameter_error` on unrestricted binary64 parameters. Ordered
acceptance clauses specify the first rejected setting/relation, including timing
and gravity agreement, admitted dt bounds, quaternion limits, legal zero process
noise, positive observation scales and their finite nonzero squares, required
ages, overflow bounds and geographic/field limits. Timing equality is checked
field by field rather than using the production defaulted comparison as the
oracle. The all-accepted case is included. Diagnostic equality quantifies an
arbitrary character through the terminating NUL. Identical storage implies
identical content; otherwise every character is checked, without assuming string
pooling or a matching message.

Three explicit producer boundaries keep the query bounded:

| Boundary | Caller obligation | Required producer |
|---|---|---|
| GNSS-quality validator | Original complete profile, exactly one call after the preceding clauses pass. | `parameter-gnss` executes the actual validator and checks its complete finite/normal, overflow, underflow and nonzero-age domain. |
| Squared observation deviations | All seven original fields, exact range and call count; the actual callback accepts precisely a positive finite rounded square on an independent arbitrary IEEE probe. | `parameter-algorithms` checks the existing standard-library `all_of` model against conjunction over all seven arbitrary values. |
| Required durations | All nineteen original fields, exact range and call count; the actual callback accepts precisely a nonzero arbitrary unsigned probe. | The same algorithm profile checks conjunction over all nineteen arbitrary durations and preserves all supplied values. |

Each caller result is an unrestricted boolean; acceptance is never assumed.
Reaching a boundary first asserts that its preceding admission clauses hold;
only then is that assertion reused as a proof cut. All three matching profiles
and the actual-validator input frame are required for composition. The callback
checks rely on the inspected pure production predicates; they are not a generic
contract for stateful callbacks or a proof of vendor standard-library internals.
Standard finite classification has an independent full-IEEE range check, and
integer minimum has a full-domain order-statistic check before reuse in time
conversion. Neither restricts configuration values. The bounded profiles retain
unwinding assertions, including the complete positive-setting traversal.

This is the direct-input, barometer-enabled, ground-effect-disabled layout above.
It does not replace local startup, continuity, height, output or barometric
validators, nor history-capacity validation. In particular, the static startup
interval and height-cap relations do not themselves establish the component's
complete numerical domain. Constructor copies and error/fault precedence use the
separate composition below. No physical tuning is established.

Native controls include non-finite/subnormal/extreme scalars, zero noise, duration
limits, coupled settings, equality boundaries and multiple simultaneous faults.
Both the actual-body and summarized-caller native witnesses are exercised.
Mutations test omitted predicates, lost zero/equality acceptance, unchecked
squared scales, wrong source fields, overflow, error precedence and incorrect
diagnostic labels. A verifier-level positive/negative control must also show that
a failed prefix assertion is not hidden by its following proof cut.

## Common seed transaction

The `session-seed` selector checks the private `InsSession::seed` transaction
and its IMU, observation, output and continuity participants. The scoped profile
is binary64, fixed-array arithmetic, generated core, exact attitude/reset and
heading-projected magnetic updates. The deployment layout is pinned by compile-time
assertions: 64 IMU/output slots, 16 GNSS, 64 magnetic, 128 context and 128 barometer
slots, direct IMU input and a 10 ms gravity sampler. Other layouts and accumulated
IMU operation do not inherit these results.

| Boundary | Properties and dependencies |
|---|---|
| Context | All fields survive packing/unpacking; independent source clocks select only newer, non-future records; startup age uses the actual strict boundary. The actual first typed ring push preserves the other 127 physical slots. |
| Seed participants | Actual admission predicates and successful writes; failed seeds preserve their declared fields. Output seeding invalidates a pending rebase even on rejection. Continuity starts all three clocks together. |
| Participant frames | Every IMU interval, output history/workspace sample and GNSS/magnetic/barometer slot is retained; configuration, cursors, feedback and staged-rebase payloads are checked separately from seed writes. |
| Private transaction | Height, IMU, observation, output and continuity are ordered; all independently possible child outcomes are retained. Main state/P/readiness and common seed epochs publish only after complete success. Earlier child writes survive later failure, which latches provenance once. |
| Geographic frame | The actual seed and all participants retain the navigation frame, fixed projection/origin, height datum, origin-control fields, MSL readiness and velocity-seed epoch on success and rejection. Only the first typed context push uses its separately checked storage contract; no participant is replaced by a success/failure summary. |
| Height and bias qualification | Ordinary relative-height initialization executes its actual implementation; supplied prepared height is copied completely. Complete seeding alone resets bias qualification and binds the matching IMU identities. |

The private transaction assumes a healthy owner, matching input/context/session
epochs and fresh context-ring metadata. Its state/P/input arguments are separate
from the owner; covariance equality quantifies an independent index over all 225
coefficients. Participant summaries assert owner identity, every argument and call
order, then apply the footprint checked by the corresponding producer and frame
harnesses. Arbitrary child failure outcomes overapproximate admission; they do not
assume successful initialization. Numeric admission checks execute the actual
predicates; their independent mathematical correctness belongs to the existing
IMU and output producer boundaries.

The separate geographic-frame query assumes only fresh context-ring metadata.
It leaves all owner payloads, settings, source clocks and both height routes
arbitrary, including invalid settings and partial child commits. The context push
uses the same complete field/index contract as the observation-seed query, with
its actual typed-storage producer required for acceptance. All 317 navigation-frame scalar
fields, its flags/generation and every field of the other listed geographic owners
are compared. This is retention, not geographic numerical correctness or a complete
unrelated-session frame. Source arguments are separate from the owner.

The shared library models retain the existing height two-source representation,
finite predicate and `any_of` qualification. New bounded `all_of` and homogeneous
array-deduction checks retain ordering, short-circuit behavior and all values.
The gravity-constructor round model accepts only the exact argument two; it does
not model general `round` or sampler updates. IEEE comparisons preserve signed
zero and NaN classification, not NaN payloads.

`./tests/tools/test_esbmc.sh --session-seed` runs native GCC/Clang witnesses at
unoptimized and optimized settings, then semantic mutations of production
publication, ordering, context storage, seed copies, history preservation and
geographic retention on successful and rejected transactions.
It does not run ESBMC. An intended assertion failure is required for each
mutation; compiler failures are not detection. These controls test reachability
and oracle sensitivity, not the arbitrary-input property itself.

## Startup IMU admission

The `session-admission` selector checks the actual `accept_imu` method under the
same binary64 direct-input layout. Owner fields, input payloads, periods and
clocks are arbitrary; valid settings and already accepted input are not premises.
The independent oracle requires increasing, non-future input time, inclusive age
and separate period bounds, and zero reported clipping masks. An unavailable
clipping report with a clear mask is accepted when the other conditions hold.

Rejection increments its counter and discards bias-learning permission/motion
evidence, vertical-health qualifications and pending gravity samples. The checks
include every affected axis, sampler defaults, retained counters, and unchanged
epoch, fault, phase, timing and supplied input. A separate frame check covers all
main state/P coefficients, startup settings/filter/readiness, source/context data,
caller diagnostic clocks/counters and context-ring metadata. It is not a claim
about every unrelated session field or the full `process_imu` caller.

The vertical-health reset uses a complete fieldwise contract whose actual producer
is checked separately. This avoids aggregate-encoding exhaustion when composed
with bias-result reset; it changes neither the production implementation nor the
input domain. All other admission/reset calls execute their actual bodies.

`./tests/tools/test_esbmc.sh --session-admission` runs GCC/Clang native boundary
witnesses and semantic mutations for age equality, reset omissions and frame
violations. The reset witness executes the actual producer. Compilation failures
and timeouts do not count as mutation detection; these native controls do not
replace the arbitrary-input ESBMC checks.

## Ordinary startup routing

The `session-startup` selector adds the actual uninitialized `process_imu` route,
its matching mean-rate producer, and admission-model checks using the same
independent admission/frame oracles as the actual producer. It also selects the
actual admission and reset dependencies above. Matching `startup` and
`session-seed` evidence remains required for component and terminal handoff claims.

The caller starts uninitialized with fresh context-ring metadata. It retains
arbitrary input, settings, source identities, clocks, state/P, readiness and
numerical outcomes. An assertion forbids reaching running-session admission;
no successful collection or seed outcome is assumed.

- Rejected protocol, timestamp/period/clipping, missing identity and non-finite
  rate paths retain distinct admission results and diagnostic provenance.
- Source changes execute the actual startup reset. Collection receives all six
  rate coefficients, both independently converted periods and age-qualified
  context. The rate-call count applies before the private seed transaction;
  that transaction may convert the input again during its own admission.
- A ready collection constructs the seed before handing its complete state/P,
  input, arrival time and common epoch to the private transaction. Before that
  handoff, main state/P, readiness and seed epochs remain unpublished. First
  protocol or numerical failures latch once; rejected input is not a fault.

Collection and numerical seed summaries retain arbitrary outcomes. They do not
claim the component's internal post-filter writes; those belong to its separate
proof. The private seed is a terminal handoff with no post-handoff owner frame
claim here. Its actual partial writes and publication/failure behavior belong
to the common-seed transaction proof above. Covariance equalities use an
independent arbitrary index over all 225 coefficients.

`./tests/tools/test_esbmc.sh --session-startup` runs native GCC/Clang controls at
unoptimized and optimized settings for the caller, admission models and actual
rate producer. Semantic mutations check branch routing, source reset, independent
periods, publication order, handoff, failure propagation, context and rate axes.
An intended assertion failure is required; parse failures/timeouts are not detection.

## External attitude routing

`session-startup` also checks actual `initialize_attitude` / `initialize_prior`
with no navigation prior. The context ring is assumed fresh, as in the ordinary
route. Owner flags, settings, prior coefficients/variances, input and producer
outcomes remain arbitrary. Input objects are separate values; borrowed-owner
aliases are not included. No successful numerical result is assumed.

- The entry guard requires a healthy configured, parameter-valid, uninitialized
  idle owner, no prior IMU admissions, and both source identities.
- The caller requests the original four-coefficient squared norm once, applies
  its finite/residual gate, then requests numerical seeding. An exact-type norm
  producer separately checks all IEEE inputs and the backend evaluation order.
- Successful numerical seeding precedes IMU admission and mean-rate conversion.
  Both finite vectors are required before tilt preparation. Tilt receives the
  prepared quaternion and every entry of the body-error attitude covariance block.
- Only successful tilt preparation reaches the common seed transaction, with
  unchanged state/P, input, arrival, age-qualified context and a null prepared
  height reference. Main state/P, readiness and seed epochs remain unpublished
  before that handoff. Rejection before handoff retains the estimator epoch,
  operation and heading/tilt qualification.
- The caller propagates the seed result. Success publishes the prepared tilt
  value and external true-North heading flags. This does not assert that the
  prepared tilt is aligned or that a supplied prior is physically accurate.

Norm, numerical seed, rate conversion and tilt results are overapproximated by
independent arbitrary values/statuses. The scope is caller gating, data routing
and publication order. The separate [owner-frame allocation](#startup-owner-frames)
covers retained state; it does not follow from these functional abstractions alone.
After the common seed call, only its returned decision and the caller's unconditional heading/tilt writes are checked. Child
effects, partial failures and main-estimate publication remain with the separate
seed transaction proof. The norm and rate producer queries are selected together
with the caller; matching startup/seed evidence is still required for composition.

The native `--session-startup` controls include this caller and its actual norm
producer in GCC/Clang debug/optimized builds. Mutations exercise entry/source/norm
guards, covariance-block routing, height-reference absence, arrival time, seed
failure, early readiness and heading/tilt publication. A mutation must fail its
intended assertion rather than compilation or timeout.

### Matching tilt producer

The selector also executes `TiltAlignment::update` with the session's exact
backend/scalar type and its matching startup rotation/product producers. It
reuses the existing tilt oracle rather than maintaining a second set of rules.
Independent arbitrary rotation and intermediate/final covariance matrices keep
all numerical failure paths reachable; they do not assume successful transport.

The checks cover finite-input admission, ordered `R P R^T` operands, every entry
of the transpose, all-entry finite-result rejection, sum overflow, negative N/E
diagonal rejection, and strict three-degree variance qualification. Alignment is
latched: later variance growth or a rejected update cannot clear it. Every failure
preserves both owner fields; inputs are retained. The exact-type arithmetic
queries establish coefficient order and input frames, not rounded PSD or a
physical tilt-accuracy bound. A unit quaternion and symmetric PSD body covariance
remain the production caller's mathematical premises.

GCC/Clang witnesses cover both prior latch states, threshold equality, signed zero,
overflow and non-finite values in every input/output coefficient. Production
mutations exercise product order, transpose, Down-variance contamination, omitted
finite checks, threshold strictness, latch loss and failure writes.

## Supplied navigation

The navigation-prior profile retains the complete input domain, including failed
preparation. It reuses the attitude-prior admission, tilt and common seed
checks, and executes the actual navigation caller, `NavigationFrame`
initialization wrapper, datum update and fixed-map setup. Height preparation
uses a complete typed-result summary with a matching actual initializer check.
The caller proves its complete route before using that assertion as a cut for
later publication checks; a failing route obligation rejects the query.

The checks cover all six supplied variance diagonals, every retained covariance
coefficient, velocity replacement with other nominal fields retained, prepared
height, and endpoint-consistent frame/datum/origin publication only after a
successful seed. All 317 real-valued frame fields, including inactive rebase
scratch, are compared with concrete oracle indices; flags and generation are
checked explicitly. The success oracle specifies identity transforms/quaternions
and zero inactive scratch without reusing the production defaults. Rejection
retains the geographic owners; successful initialization creates no rebase
attempt or output-axis change. Inputs and unrelated origin-control fields are
retained.

`LocalNed::set_origin` is a separate producer boundary with arbitrary status and
complete typed output, including failure writes to temporary scratch. A matching
exact-type query executes its full actual chain and checks the supplied-position
frame. It assumes no successful conversion, finite basis or geographic accuracy.
Its four-call scalar model is checked independently; every return is an
independent IEEE value. Geographic equations, numerical accuracy and
successful-domain claims remain F-GEO-NED/T-42 obligations. The caller cannot
establish them from this frame query. The actual height initializer is checked
over arbitrary pre-state, configuration, epoch and altitude: accepted
initialization clears both source histories, retains settings/precision and
binds the supplied MSL origin and epoch; rejection preserves all fields. This
checks use of its actual admission predicates and complete effects, not an
independent proof of the full configuration-domain predicate.

The terminal seed summary checks arguments/order and returns either outcome; its
participant effects remain the common seed transaction's obligation. Its
post-handoff geographic checks require the actual seed geographic-frame query
above, in addition to the transaction/participant results. The no-write terminal
summary alone does not establish that callee frame. In particular, prepared-prior
position/bias zeros and cross-block zeros follow from the separately checked
startup producer, not from restricting the caller's arbitrary candidate.
Unrelated fields and history checkpoints use the allocation below. Native controls
cover all 225 covariance cells and all frame fields, producer rejection, invalid/boundary
priors, and mutations of velocity, variance, frame, datum, height, projection
and publication epochs.

## Startup owner frames

The ordinary route, supplied-attitude route, supplied-navigation route and both
common-seed variants have separate field projections. Each uses the same actual
caller and producer result domain as its functional query. No finite-estimate,
successful-initialization or valid-history premise is added. Existing cold-entry
and fresh-context premises remain explicit dependencies of construction and
configuration, rather than assumptions established by native fixtures.

The allocation follows the actual caller write set:

| State | Required evidence |
|---|---|
| Main state/P, seed and covariance epochs, initialization/failure status and bias qualification | Existing functional caller/common-seed queries, including partial child commits and independent failure outcomes. |
| Startup collection, admission reset effects, prepared tilt/heading, context and source diagnostics | Actual startup/admission/tilt producers plus their caller argument, publication and rejection-frame checks. |
| Prepared origin, local frame, height datum and height owner | Navigation-prior publication/frame queries and matching initializer/common-seed dependencies. Geographic numerical accuracy remains separate. |
| Fixed settings, configuration/live masks, unrelated scalar protocol and statistics | Metadata projection; admission owns its permitted average-period reset and rejection count. |
| Other navigation, inertial, aiding and diagnostic owners | Complete typed projections of every retained field, coefficient and physical array slot. A source-field inventory review checks allocation and duplicate/missing paths independently of array sizes. |
| IMU/output/observation history | Caller metadata checkpoints around seed participants and a no-access boundary for all seven backing arrays/workspaces, plus actual producer cell/frame effects. |

Participant effects are allocated at their call boundaries. Their actual receiver
identities and complete relevant arguments are checked, while matching producer
queries own their permitted writes. Caller inspection confirms there is no
unallocated direct write or dependency on an omitted participant result. These
are reviewed source-level composition obligations; no generic machine-checked
contract refinement or whole-session rollback is claimed.

History metadata is checked before its owning participant call and after the
caller returns. Other participants retain that owner under their separate frame
contracts. A checkpoint is renewed after the owning participant; its writes are
accepted only with the matching producer effect/frame proof. This does not assume that
failed participants leave their receivers unchanged. For the common seed, the
output rebase flag can be cleared even on rejection, and observation/context
writes can precede a later output failure.

Symbolic caller queries bind `startup_array.hpp` to the IMU ring, output ring and
workspace, and GNSS/magnetic/barometer/context rings. The model rejects every
index or fill operation and deletes copying; it supplies no payload assumption.
The actual seed producer owns the observation-context cell write, so only that
cell write is omitted from the caller summary. Source inspection establishes that
the callers neither inspect storage layout nor bypass these operations with byte
access. This is a scoped operation boundary, not a general `std::array` or C++
layout/refinement proof. It establishes absence of caller payload access under
that binding; the actual participant frame proofs establish preserved cells.
Native controls retain real arrays and compare their first/last physical slots.

Typed comparisons preserve signed zero and NaN class, excluding padding and NaN
payload identity. Native controls use populated independent owners, successful
and rejected paths, first/last physical slots and deliberate mutations. Symbolic
negative controls must reach the intended frame or no-access assertion; compiler
failures and timeouts do not count as sensitivity evidence.

## Remaining composition

The [closure groups](../runtime-composition.md#p05p06-closure-obligations)
allocate the pinned binary64 startup/caller properties and matching producer
boundaries. Startup routes remain conditional on cold metadata; use the scoped
constructor and configuration dependencies rather than treating a native witness
as their proof. Source-level composition still requires matching evidence for
both sides of each boundary. The private transaction does not qualify the
physical validity of a supplied attitude/navigation prior.

The [exact mathematical proofs](math.md), physical gravity-dominance assumptions,
floating-point covariance PSD/error bounds, deployment backends and target
execution costs have separate evidence boundaries. Finite rounded covariance
entries alone do not establish PSD or a navigation-quality guarantee.
