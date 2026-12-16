# INS session control

[Proof index](README.md). These are scoped claims and dependencies, not a live
pass report. The `session-control` selector checks actual `InsSession` methods
under [R-INS-SESSION](../../requirements/runtime/ins-session.md),
[R-NAV-CONFIG](../../requirements/runtime/navigation-configuration.md) and
[R-GNSS-CONTROL](../../requirements/runtime/gnss/control.md).

The profile uses the binary64 fixed-array verification backend and the direct
input layout declared in the [startup boundary](ins-startup.md#common-seed-transaction).
Barometer aiding is enabled; ground-effect history is disabled. Inputs, settings,
counters, flags and pre-state are arbitrary within their C++ types. No valid
constructor or successful startup is assumed for the configuration predicates.
Input arguments are separate values, not aliases borrowed from the owner.
IEEE frame comparisons preserve signed zero and NaN classification, not NaN
payloads. Results do not transfer to other layouts or target math libraries.

## Checked boundaries

| Boundary | Properties |
|---|---|
| Status and timing faults | Return the producer decision; latch the first failing status/operation and increment counters once. Subsequent successes do not clear the fault. Protocol and estimator epochs are retained. Unsigned counters follow their C++ wraparound semantics. |
| Freshness | Reject zero/future timestamps; accept the exact maximum age without subtracting a future timestamp. |
| Startup settings | Gravity, magnetic settings and all six installation coordinates change only in a healthy valid session before its first epoch. Declination has finite inclusive bounds; installation coordinates are finite. Rejection preserves the selected and other configuration fields. |
| Live GNSS masks | Copy all fusion/check bits together only at a healthy idle boundary. Equal masks do not increment revisions; changed masks record the completed fusion epoch. Installation settings and fault/epoch bookkeeping are retained. |
| Configuration view | Derive effective readiness and freeze without changing stored identity, revisions, error or flags. |
| Refused fusion phases | Under a fault or invalid-phase premise, actual `begin_fusion`/`complete_fusion` refuse processing, latch protocol failure once and retain main state/P, phase, epochs and the pending magnetic-model request. Covariance retention quantifies all 225 coefficients. |
| Timing coordination | Check exact participant identity, arguments, capacity and ordering. Rejected preflights short-circuit before any configure call. Successful configuration increments one revision and clears its error; rejection retains previous session configuration metadata. |

The four setting queries and read-only view also retain every nominal-state and
covariance coefficient, the complete estimator/deployment settings, precision,
aggregate limits, IMU timing and average interval. GNSS quality thresholds and
health duration are retained independently of the permitted check-mask change.
All top-level scalar protocol fields and every statistic are retained, including
failure provenance, pending flags, source-evaluation flags and epoch/counter data.
No finite-state or valid-constructor premise is imposed. Native controls retain
NaNs and signed zero; semantic mutations target rejected-call writes, state/P,
profiles, numerical quality limits, health duration, flags, epochs and statistics.

The history and nested-owner frames below complete this setting-API allocation.
Refused-phase harnesses replace downstream numerical/history operations with failing assertions.
Those calls must be unreachable, rather than assumed to succeed. This does not
prove valid fusion sequencing or output feedback.

## Settings history frames

The four setting APIs and configuration view preserve the complete direct-input
IMU-history, non-integrated output-predictor and observation-history owners.
Pre-state, requests, flags and ring metadata are unrestricted. Retained fields
include input/source/clipping records, all timing/configuration values, each ring's
length/count/oldest/write indices, source generations and watermarks, current
output, biases, tracking and complete rebase state. All physical output workspace
slots are compared, including inactive entries and arbitrary IEEE coefficients.

The ring payload claim uses the existing
[array-operation boundary](#configuration-history-effects). `settings_history.cpp`, through shared `history_frame.hpp` observers,
requires zero whole-array fill operations on each of the six rings. Every indexed
read/write asserts failure; copying is deleted and unsupported array operations
are absent. Static type checks bind each substitution to its exact sample and
capacity. No producer success or finite/valid-history premise is assumed.

For these actual call chains, admission and updates do not depend on ring payloads,
byte access, layout or aliases into storage. The same metadata/control flow is
therefore related to every concrete payload; executing no storage operation
preserves every physical slot. This is source-level composition under the qualified operation
contract, not a new machine-checked container-refinement or target-layout proof.
Changed payload access requires a new review; never suppress the access assertion.
Concrete native controls retain distinct samples, NaNs and signed zero across all
physical slots, with independently constructed fixtures so an earlier bad write
cannot become a later expected value. Matching observer controls reject reads,
writes and fills. Mutations also cover cursors, source identity, receipt epochs,
tracking, rebase preparation and workspace data.

These queries extend only the four setting APIs and read-only view. The separate
timing coordinator may intentionally configure/reset child owners; its surrounding
frame and startup/valid-phase boundaries have separate allocations below.

## Settings nested-owner frames

`settings_owners.cpp` adds four actual-call frame queries alongside
`configuration.cpp` and `settings_history.cpp`. The two frame harnesses share
`settings_request.hpp` to dispatch the four setters and read-only configuration view. Inputs and owner pre-state
are arbitrary; neither successful admission nor initialized/finite data is assumed.

| Projection | Retained owners |
|---|---|
| Navigation | Startup collection/parameters, continuity state, global origin, both local frames, rebase scratch/covariance, height datum and origin-control bookkeeping. |
| Inertial | Tilt qualification, gravity sampler, bias inhibition/qualification, zero-velocity state, bias permissions and vertical health. |
| Aiding | Selected IMU context/barometer input, both height source sessions, pressure model/cache, inert ground-effect storage, magnetic model/lifecycle and GNSS quality/lifecycle. |
| Diagnostics | Resets, innovations, context/model requests, source identities, all reports/admissions, evaluation epochs/quality decisions and pending magnetic work. |

The typed projection enumerates every nested field, all matrix coefficients and
all physical array entries, including inactive slots. It compares IEEE values
with the qualified signed-zero/NaN-class relation and integer/enum/boolean values
exactly, without object padding. Bounds checks and end-cursor assertions check the
projection sizes; source-field allocation is reviewed separately, since counts
alone cannot detect a duplicated field and an omitted one. The existing two-slot
height value-storage model is retained. No successful component summary or new
storage-operation substitution is used for these nested owners.

Only the live GNSS check mask is excluded from its otherwise complete owner
projection: `configuration.cpp` checks its permitted replacement and rejection
frame. Together, the functional/settings, history and nested-owner queries account
for every session field for these five entry points. The history payload portion
retains its explicitly reviewed array-operation dependency above. This scoped
composition is not a proof of arbitrary session methods or container refinement.

Native controls exercise accepted/rejected settings and configuration reads from
independent populated owners, retaining nonfinite values and signed zero. Targeted
mutations cover every projected top-level owner and late diagnostic/array cells.
The timing coordinator, startup transactions and valid fusion phases remain
separate obligations with different allowed writes and partial-failure effects.

## Timing dependencies

The coordinator uses arbitrary preflight decisions. Its successful configure
summaries require all four matching preflights to have succeeded. Separate
queries execute the actual IMU-history, observation-history, output-predictor
and height-owner methods, with the same concrete types and unrestricted
pre-state/settings, to establish:

> A successful preflight implies that the immediately matching configure call succeeds.

This is a one-way implication: a rejected height preflight may still admit its
narrower timing setter. The single writer and disjoint value-owned participants
preserve each participant between preflight and commit; this allocation is also
checked against the actual coordinator source. The summary does not model or
prove internal participant configuration/storage writes. In particular, it must
not be used to claim whole-owner rollback or a successful full-session invariant.
The independent helper formula boundary below does not establish complete participant
configuration/history effects. The selector includes all four producer
queries; a coordinator result without those matching results is incomplete.

## Direct-rate admission

[R-NAV-RATE](../../requirements/runtime/navigation-rate.md) reuses the
arbitrary-capacity arithmetic proof below. Check the following deployment
fixtures separately. The expected IMU length includes the predecessor.
The IMU and context columns give the actual backing capacities.

| Input rate | Period (µs) | Required IMU length | IMU | Context |
|---|---:|---:|---:|---:|
| 250 Hz | 4000 | 54 | 64 | 128 |
| 400 Hz | 2500 | 86 | 86 | 191 |
| 500 Hz | 2000 | 107 | 107 | 238 |

Use a clean copy for each profile. Install the exact `DeploymentConfig.hpp`
from the [PX4 package](../../../../apps/px4/scripts/install.py) for the default,
[400 Hz](../../../../tests/integration/px4/configs/test-400hz.config) or
[500 Hz](../../../../tests/integration/px4/configs/test-500hz.config) fixture
in its module source directory. Match the configuration ID to the requested
fixture independently. In the `session-control` inventory select
`observation-timing`, `timing-configuration` and the IMU, observation, output
and height preflights. Preserve the exact selection and package identity.

Only these six entries opt into the additional layouts. They check the
selected period and capacities at translation, observation admission for
symbolic timings, rejection and commit order in the coordinator, and that an
accepted preflight permits the corresponding real configuration. The
[rate tests](../tests/runtime/navigation-rate.md) independently bind the
requested rate and exercise equal and one-short capacities. Full history
frames, filter performance, noise and board limits retain their own scopes.

## Independent timing arithmetic

The actual `valid_imu_timing` and `configure_timing` helpers are checked with
arbitrary signed requests, every uint32 timing field, a 64-bit capacity and all
five arbitrary output fields. There is no accepted-profile premise or helper
summary. The oracle admits each sensor's arrival age, configured delay and half
maximum period separately, rather than repeating the production maximum reduction.
It checks the ordered profile domain, signed-unit conversion, lag bounds,
capacity equality, worst-period retention and the complete derived configuration.
Every rejected request preserves all five old output fields. Bounds, pointer,
division-by-zero and unsigned-overflow checks remain enabled.

[Exact arithmetic](../../../../formal/lean/FormalESKF/Timing.lean) proves that
Euclidean quotient plus a nonzero-remainder indicator is the smallest interval
count covering the lag. One additional sample retains both endpoints. A uint32
lag and maximum period make the widened duration product fit uint64. The C++
oracle uses this formula; the Lean/C++ correspondence is reviewed, not an
automatic refinement proof. Native controls also use the alternate ceiling
`(lag - 1) / period + 1`, boundary witnesses and semantic mutations of the actual
helper. The C++ observer uses explicit success/failure branches, without
conditional aggregate-reference expressions.

This establishes the shared arithmetic helper, not the full effects of IMU,
observation, output or height configuration. Complete IMU/observation/output
owner/history frames and 32-bit `size_t` targets remain outside this profile.

## IMU configuration admission and publication

The actual session IMU owner is checked with arbitrary pre-state, signed requests
and a separate arbitrary input timing profile. The query executes the shared
`configure_timing` producer and the actual owner `configure`, including allocation
and reset. Neither is replaced with a successful summary. The independently
proved timing helper supplies the numerical domain and expected candidate.

Admission requires an unstarted, fault-free owner and an admitted timing request.
Success publishes all five derived configuration fields, the complete input timing
profile and the active ring length in [2, 64]. Rejection preserves those fields
and the previous length. No valid-history or accepted-profile premise is imposed.
Unsigned-overflow, pointer, bounds and division checks remain enabled for the call.
Native controls include changed/unchanged length, started and faulted owners,
invalid requests/profiles and capacity rejection. Distinct old settings and
mutations test admission, complete copying, length publication and failure retention.

A companion query executes the same complete configure/allocate/reset path with
arbitrary pre-state and requests. It retains every field of the previous IMU
input, including source/calibration identity, clipping availability, both durations
and all IEEE delta coefficients; the fusion epoch and fault are also retained.
A successful length change clears count, oldest and write cursors. Every rejected
or unchanged-length call preserves them, even when old metadata is inconsistent.
No empty/valid-history premise is imposed. Signed zero and NaN classification are
retained, not NaN payloads or padding. Bounds, pointer, division and unsigned-overflow
checks remain enabled. The result and frame queries together account for every
owner field outside the backing sample array.

Native frame controls include nonzero metadata, both length-change paths, failure
paths and retained nonfinite data. Mutations target the prior input, source,
clipping availability, fusion epoch, fault and both cursor branches. This is the
configuration transaction, not the public full-session restart operation.

The typed-reset and history-effect queries below complete the backing-history
frame under the explicit array-operation boundary. The scope is the binary64
session type and its fixed capacity, with value-separated requests and timing
inputs. These checks do not close unrelated whole-session owner frames.

## Output parameter domain and configuration

The exact non-integrated binary64 session output type is checked with arbitrary
parameters, separate retention timing and owner pre-state. Its parameter oracle
uses finite positive/nonnegative sets and an ordered interval chain; it checks
all numerical fields, the IEEE weight sum and the independently proved timing
domain. Both complete parameter profiles are retained by validation, including
ignored aggregate limits and retention fields. Comparisons preserve signed zero
and NaN classification, not NaN payloads or object padding. This is parameter
admission, not a guarantee that arbitrary admitted tuning can propagate safely.

The configure query executes the actual parameter validator, shared timing
producer, ring allocation/reset and owner body. Admission requires an unstarted,
fault-free owner and accepted numerical/retention settings. Success publishes all
five derived timing fields and the active length in [2, 64]; rejection retains
those fields and length. Every attempt cancels prepared rebase, including rejected
requests, as required by the mutating-operation contract. No successful producer
summary, accepted-profile or valid-history premise is introduced. The separately
checked numerical and timing producers are dependencies of the caller result.
Unsigned-overflow, bounds, pointer and division checks remain enabled.

Native controls cover finite extremes, signed zero, NaN/infinities, denormals,
period equality/order, weight endpoints/sum, independently invalid retention,
changed/unchanged length and started/faulted owners. Semantic mutations exercise
the numerical guards, caller admission, rebase cancellation, copying and rejected
configuration retention.

A companion frame query executes the actual configure and its numerical, allocation
and reset callees, without summaries or input restrictions. It retains both complete
parameter profiles, current output, all bias/rate/tracking terms, interval/fusion
state, fault and every rebase payload field. Only the prepared flag is cancelled.
All 64 physical workspace samples are retained, including inactive slots, their
epochs and every quaternion/velocity/position coefficient. Fixed loops compare
all cells as one conjunction; quaternion components are read directly without
constructing temporary matrices. A successful length change clears all three ring
cursors; otherwise they are retained. Both queries retain arithmetic, memory and
bounds checks. The functional profile supplies the configuration/length result;
both profiles are required. These checks together account for
every owner field outside the backing history sample array.

Native frame controls use distinct current/staged states, nonzero tracking and
metadata, retained NaNs and signed zero. Mutations cover parameters, retention,
attitude/translation, biases, tracking, rebase payloads, epochs, the last workspace
cell and both cursor branches. The typed-reset and history-effect queries below
complete the backing-history frame under the explicit array-operation boundary.
Binary32 narrowing, integrated prediction and other layouts remain separate
obligations. This does not establish the complete session configuration
transaction.

## Typed history reset producers

`configuration_storage.cpp` executes the actual `RingBuffer::reset()` for the
exact binary64 session IMU-interval and non-integrated output-sample types, each
with 64 physical slots. Arbitrary input payloads and metadata are permitted;
there is no valid-ring or finite-input premise and no reset summary. Every
physical slot is checked, including inactive storage. IMU epochs, durations,
source/calibration, clipping masks and all twelve vector coefficients obtain
their specified defaults; clipping availability becomes true. Output epochs and
all ten quaternion/velocity/position coefficients obtain zero/identity defaults.
Length is retained and all three cursors become zero. Floating zeros include
the sign; NaN payloads and object padding are outside the value contract.

These producer queries use native Z3 tuple encoding with memory, bounds,
integer-overflow and unwinding checks retained. Native controls cover distinct populated
slots, nonfinite inputs, inactive/invalid lengths and repeated reset. Semantic
mutations target omitted/partial clearing, availability/source defaults, signed
zero, output epochs, length changes and each cursor. These results establish the
reset operation itself; the following caller result is also required to close
either complete configuration-history frame.

## Configuration history effects

`configuration_history.cpp` executes both actual configure methods, parameter/
timing validation, allocation and reset. Only the ring's `std::array` is replaced
by `configuration_array.hpp`: an operation observer that records fill count and
the complete last fill value. It is not a storage implementation. Indexed reads
or writes assert failure, copying is deleted, and other array APIs are absent.
The queries require exactly one whole-array default fill on accepted length
change, and no fills otherwise. All non-payload inputs and metadata remain
arbitrary, including failures and invalid prior lengths.

The composition argument relates arbitrary concrete payloads to the observer
with the same owner metadata and an initially empty operation trace. The reviewed
configure call chains neither inspect payloads nor depend on storage layout or
byte access; all data changes use the observed fill operation. Zero fill events
therefore retain every physical slot. One fill with the checked complete default
value has the all-slot effect established by the actual typed-reset producer.
No equality, finite-value or initialized-history premise is imposed on retained
data. Sample constructors and assignment, timing, allocation and reset bodies
remain actual; admission/publication and non-history frame queries are separate
required dependencies. This is source-level composition under that array contract,
not a machine-checked container-refinement or target-layout theorem.

The abstraction applies only to these configuration paths. It must not replace
constructor, push/selection, prediction or general container evidence. A changed
caller that reads payloads, copies arrays, introduces byte/layout access or uses
another container operation requires a new correspondence review; do not silence
the access assertion. Native controls run the ordinary owner checks and both
observer callers across changed/same length, started/faulted and invalid settings.
Negative controls reject missing/repeated/wrong fills, premature clearing and
same-length clearing. Separate boundary controls ensure individual reads and
writes are rejected. The actual typed-reset controls remain mandatory.

Together with the functional and non-history frame profiles, this closes both
scoped owner configuration transactions. The timing coordinator and
[startup callers](ins-startup.md#startup-owner-frames) allocate the surrounding
owner frames separately; valid-phase/common-epoch composition is not implied.

## Height timing configuration

The actual session height type has unrestricted signed effective timing requests
and arbitrary pre-state, including invalid parameters, both source sessions and
all IEEE values. Its warmup producer computes the minimum of a two-or-more IMU
interval count and a 1.5-times-lag observation count rounded half upward. Exact
Lean theorems justify the shifted ceiling and rounding brackets, including ties.
ESBMC checks the positive time domain, widened arithmetic, reserved unsigned
counts, complete result and unchanged output on rejection. Source delay fields
are irrelevant to this narrow sizing helper; the shared validator still checks
them for complete session timing.

The actual height setter requires an unstarted owner and an admitted count. Only
`barometer_warmup_samples` may change on success; rejection preserves the complete
owner. The frame covers every parameter, both source sessions/biases/diagnostics,
source identity, selected reference, altitude/filter state, precision, counters
and epochs. Comparisons retain signed zero and NaN classification, not payloads.
The existing two-slot value-storage model is reused; there is no deployed
standard-library layout claim. Other height parameter validity remains an
additional coordinator preflight obligation, not a new setter premise.

Native controls include the rounding tie, a final count below the IMU-only
minimum, zero, reserved unsigned limits, widened conversion, already-started
owners and nonfinite retained fields. Mutations target these formulas, admission
and full-frame preservation. This does not prove the public height update or
geographic processing transaction.

## Observation timing admission

The actual session observation owner's `valid_timing` runs with arbitrary input
and filter timing profiles, sensor spacing, age limits and binary64 averaging
weights. The two timing profiles are not assumed equal. Admission requires their
ordered domains, positive ages/spacings, weights in [0, 1] with an IEEE sum of
one, and enough storage for each source and the context history.

The mathematical requirement is duration coverage after reserving two slots per
sensor ring and one endpoint in the context ring. Source retention includes the
filter's maximum lag, observation age and input IMU age; context retention uses
input IMU maximum interval instead of age. Lean `reserved_slots_fit` and
`intervalCount_eq_shifted_div` establish equivalence to the ceiling-count formula.
The C++ observer uses that justified formula. ESBMC checks the actual field
bindings, guards, widened arithmetic and admission against it, including unsigned
overflow and division checks. This is reviewed Lean/C++ correspondence, not a
machine-checked refinement or an independently discharged bit-vector proof of
the division-versus-duration identity.

Native controls use exact duration boundaries and mutations of reserved slots,
equality, source spacing, filter/input selection, weight admission and widening.
The profile uses the session's fixed capacities. It does not establish arbitrary
capacity templates, complete owner retention or configure/history effects on its own.

## Observation configuration frame

The actual session observation `configure` executes `valid_timing` and the shared
`configure_timing` sizing helper; neither is replaced by a successful summary. The
functional query reuses those actual, independently checked producers to establish
admission and the complete candidate delivered to the owner. A separate frame
query executes the same actual configure body over the same arbitrary inputs.
The functional profile includes unsigned-overflow checks for the full production
call; the frame profile retains memory/bounds checks without duplicating those
arithmetic queries. Its observer loops have fixed bounds at most 128. Both
profiles and their timing producer evidence are required. An unseeded owner with
admitted timing publishes all five derived fields and the configured flag. Every rejected call preserves the previous fields and
flag, including an already-configured owner. Requests are separate values.

Success and failure retain both timing profiles, all three source timelines
(including logical stream identity), receipt/seed/fusion/advance clocks and the
IEEE averaging value. Every ring's active length, entry count, oldest index and
write index are retained. Bounded loops compare every physical GNSS, magnetic, barometer and
context slot, including inactive cells. Every typed payload field is compared;
signed zero and NaN classification are preserved, not NaN payloads or padding. No valid-history/empty-buffer or accepted-profile premise is imposed.

Native witnesses include first/repeated success, already-seeded rejection,
invalid requests/profiles, nonzero metadata and retained nonfinite payloads.
Mutations target publication, failure retention, logical identity, every history
kind and cursor preservation. This closes this observation configure frame for
the declared session type; it is not the complete session coordinator frame or
IMU/output configuration/storage proof.

## Cold-frame composition

A separate query executes the complete actual `configure_timing` call chain,
including all participant preflights, configuration methods and storage resets.
It replaces none of these calls with summaries. The owner and request are
unrestricted; constructor validity and successful configuration are not premises.

The [cold constructor projection](ins-startup.md#cold-construction) is shared
with this query. Timing may change the configured flag, and successful return
requires that flag to be set. Every other projected fact is preserved on both
success and rejection: initialization/phase, estimator/seed/covariance epochs,
admissions, context time and all context-ring metadata, and each seed participant's
epoch. This discharges preservation of the declared constructor premises through
timing configuration; it does not assert that IMU/output backing storage is
unchanged when a length change legitimately resets it.

Native controls include fresh/repeated acceptance, invalid timing/profile, frozen
and faulted owners, and each already-started participant. Nonzero pre-states and
mutations of the session epoch, IMU/output epochs and context count test frame
sensitivity. The query uses the same
[6 GiB aggregate/no-swap resource policy](../../../guides/verification.md#proof-execution-resources)
as cold construction. Full configuration copies/history effects and the other participant capacity
formulas remain distinct obligations.

## Timing coordinator frame composition

The same coordinator body is checked against the participant contracts in
`timing_contract.hpp`. Preflight results are independent symbolic decisions.
Matching owner addresses, request fields, IMU bounds, capacity, order and number
of calls are asserted. Successful commit follows the separately checked actual
preflight-to-commit implication; it is not an assumed successful callback.

The frame queries retain the complete nominal state/P, profiles, scalar protocol
and statistics, other settings, live GNSS masks and configuration identity. Four
typed projections retain unrelated navigation, inertial, aiding and diagnostic
owners. Only the height warmup count is omitted from the aiding projection; its
actual setter checks the exact formula and retains the rest of that owner.

| Participant | Allowed configure effects | Required actual producer evidence |
|---|---|---|
| IMU history | Timing/configuration and ring length/cursors; a changed length resets all physical samples | IMU admission, configuration/frame, typed reset and configuration-history queries |
| Observation history | Derived timing configuration and configured flag | Observation admission/configuration and complete metadata/payload frame queries |
| Output predictor | Rebase cancellation, timing/configuration and ring length/cursors; a changed length resets all physical samples | Output admission/configuration/frame, typed reset and configuration-history queries |
| Height aiding | Accepted warmup count | Height warmup and complete timing frame queries |

These participant writes are disjoint from the coordinator's retained fields.
The coordinator reads no modified participant field between preflight and its
matching commit; the exact request and untouched shared inputs are checked at
each call. A projection checks the caller's writes, while the matching actual
producer proves that its own receiver effects cannot invalidate that projection.
Neither result alone establishes the composed frame. The existing actual cold
call-chain query remains an additional check, not a substitute for these effects.

Native witnesses execute the unmodified full call chain with first/repeated
acceptance, all preflight stopping points and rejected profiles. Named mutations
change retained state, profiles, metadata and each nested owner group. Symbolic
negative controls must fail the matching frame assertion. No reachability,
finite-value or valid-history premise is added. The claim retains the pinned
binary64 direct-input layout and typed equality limits described above.

## Valid fusion protocol

`fusion_protocol.cpp` executes the actual `begin_fusion` and `complete_fusion`
coordinators for the pinned direct-input binary64 session. Completion is checked
with stationary updates both disabled and enabled. Refused phases/faulted calls
retain the separate `phase_guards.cpp` proofs.

A valid begin queries the actual delayed IMU owner once and sends the same
selected interval to prediction exactly once. With no delayed interval, the
session stays idle without inventing a prediction. Prediction remains a terminal producer
boundary here. The [direct prediction protocol](ins-prediction.md) separately
checks its source-bound phases through entry to magnetic preparation. Neither
query establishes the numerical transition or successful magnetic output phase.
The [actual selected-IMU handoff](ins-prediction.md#actual-selected-imu-handoff)
additionally executes the history/view producer with this caller; it replaces
the abstract selected-pointer premise for that scoped entry boundary, not the
remaining prediction or completion producer obligations.

Completion assumes that the caller has established a common estimator/covariance
epoch. It checks magnetic, optional stationary, continuity, output-feedback and
IMU-acknowledgement order with independent failure outcomes. Stationary inputs
bind the complete current context, sensor identity, actual state/P, bias mask and
norm threshold. Output feedback receives the final estimate at that epoch; only
accepted feedback allows IMU acknowledgement, and both must accept before the
completion epoch is published. Repeated completion cannot repeat aiding,
feedback or acknowledgement.

Magnetic, stationary and continuity summaries allow arbitrary estimate outputs,
including partial writes on failure. Output feedback may have succeeded before
IMU acknowledgement fails. Early aiding failures and later feedback failures
have different phase/model-request effects; no transaction-wide rollback is
assumed. Missing bias monitoring pauses both qualifications after completion.
Navigation attachment/origin processing follows acknowledgement. A true
completion return does not establish successful geographic attachment or
rebasing: current producers can reject those operations separately. The protocol
model conservatively also permits those abstract producer boundaries to latch a
fault; it does not claim such a fault path exists in the current geographic code.

The summaries retain session epochs, phase, pending request and bias-stability
qualification until the coordinator changes them; actual producer bodies must
establish those frame premises. Estimate results and producer rejection are
independent of the caller's desired outcome. Attachment diagnostics may change
before rejection, and the caller adds its own rejection afterward.

The producer contracts retain their own effect, failure and frame obligations:
T-40 establishes prediction/aiding transitions; T-41 establishes feedback,
continuity, diagnostics and status behavior; T-42/T-43 establish geographic
transactions. T-45 accepts the combined graph only after matching actual producer
and caller results exist. This local protocol proof cannot discharge those
producers or justify cyclic success assumptions.

## Stationary velocity update

The [R-ZUPT](../../requirements/runtime/zero-velocity.md) check runs
`ZeroVelocityUpdate::update` in both scalar formats. The only clock premise is
that the last success is no later than the last admitted sample. Both start
at zero. Every transition preserves this relation. A rest interruption clears
the previous-rest qualification even if the next timestamp is rejected.

The `zero-velocity` selector checks ordering, both source identities and
calibration versions, consecutive rest, the tilt and vertical-aid decision,
strict cadence, and zero or one correction attempt. It checks the zero vector,
both diagonal variance choices, zero cross terms, the minimum norm and each bias
permission. Only success advances the success clock and publishes a posterior.
The check includes the stored sample, status, counters and skip/failure frames.

The in-place velocity contract allows arbitrary successful state and covariance
and preserves both on failure. Use `observations` model 3 Jacobian and alias 3,
plus `bias` observation 3 alias 3 for unrestricted permissions. These producers
delegate numerical correction to the existing core contract. The binary64
`session-control` completion profiles separately check enabled and disabled
dispatch, source/context forwarding, ordering and the response to a failed
operation. These checks do not establish physical rest, tune the observation
variance or prove numerical accuracy of a deployed backend.

## Acceptance and remaining scope

`./scripts/verify_esbmc.sh session-control` runs the scoped symbolic profiles.
It requires the reference, IEEE-frame, initialization, lambda and defaulted-member
comparison tool preflights described in [model qualification](esbmc-models.md).
`./tests/tools/test_esbmc.sh --session-control` runs GCC/Clang debug/optimized
witnesses and production mutations. Controls include all preflight outcome
combinations, equality/boundary/non-finite settings, rejected phases, fault
propagation and defects in each preflight-to-commit implication. Compilation
failure or timeout is not successful mutation detection.

Scoped [cold construction](ins-startup.md#cold-construction) establishes initial
metadata under explicit validator/storage/libm boundaries. Configuration admission,
copies and setter/timing frames have the scoped producer/caller allocation above.
[Startup proofs](ins-startup.md#startup-owner-frames) cover ordinary/supplied-attitude/supplied-navigation routes and common seeding,
with retained-owner and history-checkpoint allocation. Valid begin/completion
protocol queries use the explicit producer contracts above; final multi-stage
acceptance still requires their matching actual bodies. Full callback transactions,
accumulated IMU mode, platform callers, synchronization, target resources and physical model
validity are not established here. The [runtime allocation](../runtime-composition.md)
retains those dependencies without treating a callback as atomic.

The [P05/P06 closure groups](../runtime-composition.md#p05p06-closure-obligations)
fix the property obligations and separate local phase checks from
final acceptance of the T-40/T-41 producer composition.

## Exact operation invariant composition

[RuntimeInvariant.lean](../../../../formal/lean/FormalESKF/RuntimeInvariant.lean)
instantiates the unit-attitude/PSD invariant with committed direct INS prediction,
effective-gain correction, covariance-only guards, selected bias reset, rigid
rebasing, heading reset and the four navigation-reset groups. Velocity limiting
changes only nominal velocity in this model; this proves invariant preservation,
not its physical validity or numerical limit. ZUPT binds the existing 3D velocity
model to a zero measurement. Both correction and Joseph consume the same gain,
including any bias/magnetic constraints; PSD does not require an optimal gain.
The heading reset uses the actual INS attitude offset and full cross blocks.

The seed theorem supplies the initial invariant. Induction covers any finite
sequence of these committed operations and unchanged results. Rebase/reset/rebase
sequences therefore reuse their component theorems. A failed callback may retain
an already committed prefix; the model does not assume transaction-wide rollback.
Noise PSD, nonnegative prediction duration, valid selected bias-reset variances
and unit frame quaternions remain explicit per-operation mathematical premises.

This is the direct exact-real model. It does not establish caller reachability,
C++ refinement, metadata/history induction, numerical covariance bounds, solver
success, physical observation truth or an integrated-IMU profile. T-45 dependency
acceptance and the separate numerical/profile work remain required.
