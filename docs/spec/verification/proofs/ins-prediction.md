# INS direct prediction protocol

[Proof index](README.md). `session-prediction` checks source-bound phases of
`InsSession::predict_and_fuse` in the direct-input binary64
[session profile](ins-startup.md#common-seed-transaction). Barometer aiding and
codegen are selected. Accumulated IMU is outside this scope; enabled ground-effect
component and wiring profiles are allocated separately below. These source
boundaries do not establish numerical accuracy or whole-session acceptance.

## Initialized direct IMU input

The fast-route check runs the initialized input branch, including the
actual latest-slot accessor and fault handling. Admission supplies either
a timing or bias failure, or a nonempty, fault-free post-push ring with
valid cursors. The [history proofs](imu-history.md) own the slot contents.
The caller must pass the newest physical interval by reference to context
recording and then to direct output prediction, without an aggregate.
A context failure leaves admission accepted but skips the predictor.
Both downstream results are arbitrary. The check distinguishes attempted
calls, rejected inputs, the committed context and first-failure diagnostics.
It does not reprove child transactions or roll back an earlier commit.

## Actual selected-IMU handoff

`session-handoff` executes the unmodified `InsSession::begin_fusion`,
`ImuHistory::delayed`, ring accessors and fault latch together in this profile.
The actual history has all 64 physical slots. Every valid length/count/cursor
tuple is admitted, including an unconfigured zero-length history. The runner partitions the oldest position over all 64 slots. Byte witnesses
cover every permitted count/length and are widened into the actual `size_t`
fields. The union covers every valid metadata tuple; no active length or
physical capacity is reduced. Interval
times, payloads, settings and prior faults remain arbitrary. Chronological
admission, equal estimator/covariance epochs, finite inputs and PSD covariance
are not premises of this handoff property.

The check establishes:

- Prediction is called exactly once only for an idle, non-faulted session with
  a full, non-faulted history whose oldest interval is newer than its completed
  fusion cursor. Warmup, completion equality and refusal paths do not predict.
- The prediction argument is the exact oldest stored interval reference, not
  a copied value, a newest-slot substitute or an unrelated interval.
- Before prediction entry, or on return without prediction, complete history
  metadata, configuration, timing, previous input and every stored interval
  remain unchanged. Flat scalar snapshots check all 64 physical slots, including
  inactive slots and original arrival epochs; no physical slot or payload field is sampled. Typed equality
  preserves signed zero and NaN classification, not NaN payloads or padding.
- The caller leaves estimator/covariance/completion epochs and phase unchanged
  before prediction. A refused phase latches one fault; an existing fault retains
  its original status/operation/counts. Current operation is fusion sequence.

Only the terminal `predict_and_fuse` body is replaced by an entry observer.
There is no claimed post-state after that call: its body, borrowed-input lifetime,
numerical effects and subsequent phases retain the obligations below. No history
or view producer is summarized in this check. Valid metadata remains an owner
premise supplied by the [history contracts](imu-history.md); this proof does not
re-establish history admission/induction or the session's common-epoch invariant.
The single-writer contract excludes concurrent mutation during the call.

`./scripts/verify_esbmc.sh session-handoff` selects this source claim with the
applicable tool-model preflights. `./tests/tools/test_esbmc.sh --session-handoff`
runs GCC/Clang debug/optimized witnesses and named source mutations, including
wrong-slot, copied/duplicate input, completion equality, ignored fault and
inactive-slot corruption. Each scenario has an independent storage pre-state
so one mutation cannot contaminate a later oracle. Every oldest-position query
checks routing, faults and the complete history frame together; all 64 queries
are mandatory. Fixed positions avoid symbolic aggregate-address expansion.
The passive frame oracle reads named proof-backend scalar fields, avoiding
repeated matrix-accessor execution. Its conjunction includes every stored field;
it does not substitute a producer result or suppress memory-safety checks.

## Domain and ownership

The entry is idle, not faulted, and has equal state/covariance epochs. Selected
interval fields, IEEE payloads, settings, counters and producer outcomes are
otherwise arbitrary. The caller receives a borrowed delayed IMU interval. Its
arbitrary typed payload is represented by a witness inside the IMU ring owner;
the actual handoff above establishes which physical slot it represents at entry.
The input remains unchanged through the checked sequence. Admission,
delayed-slot eligibility and synchronization retain their own contracts.

The ring-storage operation model permits no indexed access, fill or copy by
this caller. Unexpected indexed/fill operations assert failure; copying is deleted
and unsupported APIs are absent. Source review must independently reject byte or
layout dependence and whole-owner writes; operation counters alone do not detect
those bypasses. Metadata and other session fields,
including complete numerical state/P, retain their original types. Because the
checked caller neither observes storage layout nor reads/writes backing arrays,
the same source behavior relates to every concrete payload and physical slot.
This requires reviewed storage/alias correspondence and matching selection
producers; it is not a machine-checked container refinement or target-layout
claim. Native controls execute real arrays and borrowed first/interior/last slots.

## Properties

| Boundary | Obligation |
|---|---|
| Input and context | Use the selected sample's mean rates, original arrival time and complete interval. Forward the rest-age setting; distinguish source changes, holds and clipping in stationary-update eligibility. |
| Source/hold prelude | Clear the required gravity history/provenance and maneuver evidence, retain gravity lifetime counters and heading innovation/consistency, and invalidate complete vertical-health evidence on unknown clipping or a hold. Only a hold resets the average interval to the configured nominal value. |
| Prediction | Execute at most one hold then one real prediction, with separate durations, rates, clipping and preceding health. Forward the actual state/P and parameters in place. A successful hold advances covariance time without prematurely publishing a real sample epoch. |
| Aiding order | Begin observation selection only after real prediction. Apply bias permissions after selection; use the latest estimate for heading acceleration; then GNSS, health, height, gravity and terminal magnetic preparation. |
| Failures and commits | Stop at the applicable first failure, preserve its status/operation and count it once. Retain earlier producer commits and allowed partial aiding writes. Keep the current-operation field distinct from the latched failure operation. |
| Publication | Count holds, prediction attempts and completed real predictions separately. Publish matching state/P epochs only after real prediction; do not mark fusion completed in this phase. |

The gravity/heading/health prelude and fault latch execute actual bodies. The
independent reset oracle specifies each cleared or retained typed field; it does
not obtain expected values by invoking the same reset again. Equality preserves
signed zero and NaN classification, without a NaN-payload or padding claim.

## Policy inputs at the delayed horizon

Separate binary64 checks cover the two policy calls in the direct layout
and a 32-sample accumulation layout. The latter instantiates just these
methods, without extending the direct session protocol proof. With 250 Hz
timing weights the direct mean clamps the sample duration to 2–8 ms.
The aggregate mean uses the unclamped duration. Both use independent
gyro and force periods for inhibition, the preceding vertical verdict,
known rest and the protection mask. All six permissions and the status
are observed on return, including failure.

Without clipping information the health call is skipped. Invalidation
before bias learning belongs to the prelude. With reporting available,
the health inputs are the three axis bits, estimator epoch, updated mean,
active down velocity and the last usable height diagnostics with reversed
innovation sign. The check observes the current stored evidence. The
prediction protocol supplies GNSS-before-health and height-after-health
ordering. The policy bodies own their internal state changes.

## Source phases and composition

The fail-closed extractor retains the original class/method and adds only
verification entry points, without owner data. Four adjacent fragments account
for the complete original body. Numerical/branch expressions and original member
lookup remain unchanged. A void return becomes a stopped-fragment result;
fallthrough permits the next fragment. Boundary locals retain their exact types.
Source-pin changes require a new correspondence review, not an automatic refresh.

| Phase | Established boundary |
|---|---|
| Prelude | Complete observation interval, real IMU rates, source/hold facts and copied delayed context; no estimate or epoch commit. |
| Prediction | Optional hold followed by bias policy and real prediction. Failure retains earlier permitted commits; success establishes the common sample epoch and unchanged protection input. |
| Selection | Requires the established common epoch. Selection, permissions and heading retain local input bindings and the epoch; a fault prevents the next phase. |
| Aiding | Requires the same common epoch and local inputs. GNSS, health, height and gravity preserve first-failure/partial-commit semantics; only success reaches magnetic preparation. |

Each phase begins with arbitrary state/P and retained metadata subject only to
its preceding boundary. The prelude checks the complete covariance. Later phases partition preservation
by all fifteen rows, with identical input domains and all columns in each query.
Acceptance requires every row for each phase/failure profile.
Every covariance cell is compared through its named backing fields; the passive
oracle avoids duplicating matrix-accessor checks. No subset is sampled. Native
controls perturb every cell independently and check signed-zero/NaN behavior.
Each row query projects summary covariance writes and expected snapshots onto
that same row, while retaining the complete state and arbitrary status results.
The producer record stores only this projected row for a row query; full-matrix native controls retain the complete record. Every selected row of every producer result remains arbitrary. Unobserved rows
cannot influence this caller: it only forwards covariance references, and all
numerical consumers are independent fallible summaries. The pinned body and its
actual helpers must retain this data-independence property. A new direct
covariance read, alias, byte/layout dependence or unsummarized numerical consumer
requires revisiting the projection before accepting results. This is a reviewed
projection argument, not a mechanically proved C++ refinement. Native controls
also execute complete-matrix summaries against the original method.
Expected commits come from the independent producer records, never the actual output. The query
partition includes all-success and every possible first failing producer in each
phase, retaining arbitrary error codes and later unconsumed outcomes. The union
covers the complete scoped sequence, rather than assuming overall success.

Native controls exercise both the unmodified method and composed fragments
against the same independent stage/commit oracle. They additionally evaluate
individual fragment contracts. Source correspondence, every phase result and
all producer premises are required together. Gravity can latch a fault at the
last fragment's fallthrough; its normal function return is not a success status.

## Producer composition

Mean-rate and duration conversion execute in their matching producer query.
Caller summaries admit arbitrary complete rates, context and rotation results.
Each numerical prediction summary admits either failure with preserved state/P
or success with arbitrary complete state/P. The actual prediction/E-STEP and
selected generated-kernel dependencies must establish this contract for the
matching type and configuration; numerical accuracy and target math remain
separate evidence.

Bias policy and vertical health retain their own mutable participants and may
fail. Aiding summaries admit independent status/operation and arbitrary complete
state/P writes on either success or failure. They do not assume transaction-wide
rollback, finite successful results, PSD covariance or accepted measurements.
The bias-permission summary may replace each accelerometer permission. Its
capability policy remains a separate obligation. Producer input purity and the
unchanged session clocks/counters relied upon here need matching frame evidence.
The claim ends at entry to terminal magnetic preparation; it does not constrain
that producer's phase, pending request or post-state.

These are source-level caller and prelude properties, not a full owner/history
frame or closure of quality, attachment, aiding, feedback and reset producers.
Current [observation selection](ins-selection.md), IMU/history admission,
capability policy and numerical producer results remain explicit dependencies.
Missing or stale dependencies are gaps; a caller result alone does not close them.

## Matching producer profiles

The additional `session-prediction` producer profiles use the session's exact
binary64 backend type, not an inferred substitution of a different template
instantiation. They retain the direct layout above. Each local caller claim
remains conditional on its listed producers; registration or a native result
alone is not acceptance.

| Source boundary | Property and remaining dependency |
|---|---|
| IMU noise and bias policy | Ordered variance validation, clipping/fault variance selection, bias-learning thresholds and complete input/failure frames. The actual runtime prediction wrapper forwards the selected noise into an in-place ESKF step; its step summary permits arbitrary success state/P and failure preservation. |
| ESKF step | The actual prediction transaction uses the old nominal state for covariance linearization, distinct nominal scratch, matching input/period/parameters and all-or-nothing state/P publication. Same-type nominal input/output and rotation frame profiles complement it; matching covariance and quaternion producer contracts remain required. |
| GNSS sample conversion | Selected epoch and receiver quality fields, one DOP calculation, optional horizontal displacement from the retained fix, and MSL Down difference with ellipsoid fallback. Projection and scalar returns remain arbitrary; this is routing and representation evidence, not geographic accuracy. |
| GNSS quality admission | Once-only selected-time consumption, source/generation reset, freshness and metadata admission, independent raw-time datum update, enabled-monitor invocation, diagnostics and first-failure accounting. Monitor and datum summaries permit arbitrary mutable outcomes, including failure; they do not assume qualified data or transaction-wide rollback. |
| GNSS fusion sequence | Actual three-group lifecycle update before numerical calls; source/heading/frame readiness, numerical-recovery direction routing, check-only velocity health, velocity-before-position order, first failure and retained child state/P. Frame/heading/subspace and numerical correction/reset producers remain separate dependencies. |
| GNSS availability | Enabled/accepted/current receiver quality and independent position/velocity lifecycle freshness, including future timestamps and inclusive age equality. It does not establish that an admitted receiver measurement is physically accurate. |
| Gravity interval fusion | Tilt-before-sampling order, independent angle/acceleration periods, accumulated clipping availability, current navigation/rest eligibility, complete-interval correction, first failure and retained correction on later bias-limit failure. Tilt, sampler, numerical correction and bias producers remain required. |
| Magnetic selection and begin | Actual selected-sample consumption, strict age equality, body-field admission, interrupted-source resets, selected land/vehicle precedence and current generation. Begin captures conditions after source consumption and clears the request before the terminal model entry. All floating input classes remain in scope; preliminary usable input is not a field-health or finite-norm guarantee. |
| Magnetic completion | Actual completion coordinator and lifecycle update, including partial invalid-call writes, filter clearing, post-feedback reset action, heading revocation, first failure and outcome/reset reporting. Model adoption, observation preparation, filter arithmetic, numerical fusion and numerical reset remain explicit producer boundaries. |
| Magnetic observation preparation | Source/recovery heading revocation, heading-before-field qualification, optional health-model availability, quality-event publication and unchanged state/P. Heading and field results may fail and retain their own writes; coordinate conversion and numerical field checks remain producer obligations. |
| Magnetic fusion caller | In-place numerical correction, complete innovation-event routing, actual lifecycle feedback before numerical status handling, first failure and conditional bias limiting. The numerical correction may change state/P on failure; later failure cannot be treated as transaction-wide rollback. |
| Magnetic request and response | Frame admission before lookup, captured position/origin conditions, coordinate routing, request phase, optional provider delivery, and missing-result bookkeeping. Failed model updates may retain their permitted partial writes. Frame, rotation and model producers retain their own obligations. |

GNSS availability separates receiver quality from position and velocity freshness.
For each group, disjoint `fusion <= reset` and `fusion > reset` partitions cover
all unsigned timestamps and age budgets. The latest named event is fixed within
each partition. An earlier nonfuture event cannot be recent while that later
event is expired; a future latest event invalidates the group. This reduces the
independent two-event native oracle to one selected-event predicate without a
bounded-time or successful-availability premise. All five profiles are mandatory.

Magnetic selection executes the actual lifecycle restart, filter reset and heading
reset, using the separate innovation-clearing contract. The oracle specifies cleared and retained fields
independently, including lifecycle clocks/configuration and heading acceleration
observability. State/P, selected input/context, fusion epochs and correction counts
are preserved. It does not claim a whole-session/history frame. The begin check
ends at model-request entry; the separate request/response contracts supply that
producer's post-state. All three selection profiles are required together.

Magnetic completion executes the actual non-template lifecycle update, with its
established owner invariant required only on paths reaching that update. Its
independent transition oracle is shared with the lifecycle producer checks.
Remaining producer summaries preserve the caller's required frames and admit
arbitrary numerical state/P and permitted failure-side writes; they do not assume
finite successful estimates or tick-wide rollback. The checked properties include
both heading-revocation points and reset selection from the live post-feedback
lifecycle, plus the actual reset status and post-reset frame in diagnostics.
Unobserved child-owned fields and complete numerical producer behavior retain
separate obligations; this is not a whole-session frame or physical fusion claim.

The two `innovation-reset-*` profiles execute the unchanged production
`clear_innovations` range loop for two and three event slots. They establish every
Boolean, timestamp and positive-zero coefficient, and preserve surrounding
storage. GNSS quality and magnetic coordinators use that exact deterministic
contract; they do not independently re-prove its iterator expansion. Both producer
sizes are mandatory, with separate native mutation controls. A passing caller
alone cannot discharge these producers.

GNSS fusion sequencing shares the independent lifecycle oracle with the current
lifecycle producer. Its invariant and borrowed-condition frame include numerical
intervention requests; these cannot bypass qualification/readiness/freshness or
replace a persistent numerical failure. The actual parent executes the real
lifecycle and recent-quality reset. Projected numerical-child summaries allow
arbitrary state/P/lifecycle/vertical-evidence writes even when their status or
boolean return reports failure. Their untouched selected-input/time and
configuration fields are explicit producer premises. This scope does not assert
whole-session rollback, a complete reset-history frame or accuracy of prepared
geographic observations.

GNSS quality admission checks complete result/monitor fields, position/velocity
event invalidation, retained rejection ratios, reference source identity and
state/P/epoch frames. The current [quality caller](../../../../formal/cpp/esbmc/session/gnss_quality.cpp)
checks the decision to forward a pair before the optional monitor. The
[native witnesses](../../../../tests/esbmc/session_gnss_quality_checks.cpp) vary
initialization independently of the three fusion switches and distinguish
reported spoofing, accuracy, absolute separation and change from the held
separation. Forwarding a pair does not establish that the datum producer
accepts it. The caller does not claim a complete untouched-session/history
frame. Its scalar/projection summaries and the magnetic geographic boundary
belong to the matching geographic producer work, not an assumed numerical result.
The independent selected-time, raw-time and evaluation-time fields are not
interchangeable.

## Enabled ground-effect component

The `ground-*` profiles bind the actual 64-slot `GroundEffect` component.
Capacity arithmetic, configure/reset and admission execute the complete methods.
Delayed update uses the complete-source decomposition below, including all
physical fields and inactive slots.
Configuration/reset consume no previous cursor and impose no valid-metadata
premise. Push/update require configured ring metadata; update additionally
requires positive ordered active timestamps and a nonfuture last detection.
These are owner premises, not assumptions that a particular call succeeds.
Push/update represent length, oldest position and count with byte witnesses,
widened into the original `size_t` fields; the write cursor is determined by
that tuple. Capacity sixty-four makes this representation exhaustive over every
valid metadata value. All physical payloads remain arbitrary. Native controls
enumerate every valid tuple and check preservation of noncursor fields; they do
not replace symbolic checks of the actual ring operations.

The push frame uses an independently quantified physical index over all 64
slots. It captures and compares every field at that index before and after the
actual operation; inactive slots remain in the domain. This establishes the
per-slot frame universally, without copying the whole backing array into an
additional symbolic array. Native controls compare every projected index with
the full-storage oracle from independently restored pre-states.

The update oracle scans events in ascending order, independently of the actual
reverse selection. It distinguishes expired, superseded and selected events,
strict sample-age exclusion, inclusive hold equality and renewal only by a newly
selected request. The capacity oracle simplifies the rounded/minimum expression
to a bounded ceiling while retaining the original arithmetic admission domain.
Neither oracle reduces capacity or samples a subset of stored fields.

### Delayed-update composition

`ground_steps.py` pins both the ground owner and ring sources. Its four adjacent
phases reconstruct the complete `update` body: admission/count initialization,
the count-loop body, the guarded ring-selection call with its default age, and
policy publication. The overlay runs one copied iteration. A break returns false
and fallthrough returns true. All original methods remain unchanged. Source or
phase-boundary changes fail closed.

The eight step profiles establish initialization, one arbitrary count iteration,
policy publication, and ring initialization/search/retirement/finalization/empty
selection. Each checks every event field at an independently quantified physical
slot, plus the complete policy and metadata frame. The count step admits every
active index and every reachable eligibility accumulator. It advances exactly
for nonfuture timestamps. An empty due prefix bypasses selection even if the
ring contains future events. Policy publication still runs. Ring retirement and
finalization permit intermediate cursors that need not satisfy the quiescent
write/count relation. They do not assume that selection succeeds.

`FormalESKF.GroundEffect` proves the corresponding list-level counter invariant,
unsigned expired-counter wrap, eligibility bound and equivalence between a
selected event and a positive eligible count. This establishes the premise for
`eligible - 1` in the publication suffix. The existing `FormalESKF.RingBuffer`
search/retirement induction supplies the ring traversal. Ordered admission and
prefix retirement preserve the ordering needed by subsequent updates. No
retained event is newer than the last admitted epoch. The future suffix
contributes no counts. A nonempty expired prefix still requires retirement.
Reset establishes an empty history. Hold renewal records the current evaluation
epoch, preserving the nonfuture-detection premise.

The correspondence between these list models, physical ring indices and C++
step contracts is reviewed; no machine-checked Lean-to-C++ refinement is claimed.
All eight source profiles, the matching ring/count induction and the complete
admission/reset producers are required together. Native controls compare the
composed steps with the unmodified complete update and its independent ascending
oracle; targeted mutations and stale-source controls check that these bindings
cannot silently disappear. Native agreement alone does not discharge composition.

This component claim is separate from the default-OFF session profile. Enabled
session ingress, delayed context/provider provenance and the eventual height
correction require their own matching caller evidence; component success does
not close that chain or establish physical ground-effect benefit.

## Controls

Native GCC/Clang debug and optimized controls use borrowed first/interior/last
slots, distinct hold/real periods and effects, all failure stages, simultaneous
failures, source changes, clipping availability/masks, signed zero and NaNs.
Named semantic mutations target input routing, clocks, source invalidation,
retained fields, ordering and first-failure handling. These controls support
oracle sensitivity; they do not replace symbolic execution.

The separate `ground-wiring-*` profiles check both the base disabled layout and
the otherwise identical 64-slot enabled layout. For a borrowed event disjoint from the mutable owner, actual session ingress requires
an initialized, nonfaulted owner and an event matching the latest IMU endpoint.
It forwards every event field, the observation owner's half-period and the lag
from the available delayed interval (or current seed horizon). The history and
common-epoch producers supply a nonnegative lag; the caller does not infer that
premise from the event itself. Push rejection is consumed without becoming a
session timing fault. The actual delayed-update wrapper forwards the estimator
epoch and latches a timing failure once, preserving a prior failure.

These caller queries use explicit latest/delayed view and period producers and
project the ground-effect owner outcome. Arbitrary visible event/epoch/count
changes are permitted on success and failure. Physical ring storage is neither
represented nor claimed here; the actual 64-slot component profiles above own
that obligation. Producer effects do not change the selected event, state/P or
prediction/completion epochs. Disabled-layout calls are no-ops. Application event
freshness and actual provider provenance remain caller evidence, not a property
inferred from a true ground-effect request.

## Gravity interval caller

The `gravity-fusion` profile executes the actual direct-layout `fuse_gravity`
body. It checks the current 3x3 attitude-error covariance block passed to tilt
alignment, acceleration duration and angle-integral preservation when the two
IMU periods differ, each clipping axis, and source/epoch diagnostics. Runtime
gravity disablement does not skip tilt or sample maintenance in this layout.
A partial interval cannot reach correction. The declared observation weight
remains unnormalized gravity squared; this check does not qualify its tuning.

The current caller checks per-axis gate records and distinguishes rejection
from inhibition and numerical failure. Its interval summary abstracts the
actual eligibility, Jacobian, innovation and correction arithmetic. Earlier
ungated evidence does not cover the new binding.

Tilt, sampler, correction and bias-limit summaries admit arbitrary outcomes and
writes to their respective participants on either success or failure. The parent
must retain an earlier correction when later bias limiting fails; it must not
advance completed-sample accounting on that path. The state/P frame, first fault,
clipping provenance, mode activity and correction count are distinct properties.
Matching component and arithmetic evidence is required before composition. The
borrowed inputs must not alias mutable numerical outputs; this local caller
boundary does not claim a complete untouched session/history frame or physical
validity of gravity aiding during motion.

## Magnetic observation boundaries

The `magnetic-preparation` and `magnetic-fusion` profiles execute the corresponding
session methods. They distinguish the field used for observation from the
optional field used for health checks. A missing health reference remains a null
input; a transformed value is not evidence that a model is available. The
preparation boundary checks the source/calibration and flight/aiding conditions
that revoke heading qualification, and preserves the event when no new source
can be identified. The sample-selection producer still owns freshness and
preliminary usability.

The fusion boundary executes actual lifecycle feedback, including rejected,
failed, invalid-decision and stale-authority paths. Feedback precedes handling of
the correction status. Bias limiting runs only after both feedback and numerical
fusion succeed. Complete state/P effects, all three innovation events, diagnostic
epochs and the first latched fault are checked independently. An existing fault
does not change the local method's return convention; its public caller owns the
entry guard. This scope does not claim a complete untouched session/history frame.

Reference transforms, heading/field arithmetic, numerical correction and bias
limiting retain matching producer obligations. The summaries preserve each
declared input and permit arbitrary participant writes and status outcomes. No
finite-success or successful-observation premise closes those dependencies.

## GNSS velocity observation and check-only health

The `gnss-observation` profile executes the actual session preparation body.
Frame preparation must succeed before receiver-offset/model construction; the
original IMU reaches the offset producer. Receiver velocity uses the rotated
lever-arm offset in the measurement axes. The noise floor is squared and its
vertical multiplier affects the Down variance. Every covariance entry is checked,
including IEEE nonfinite scaling of nominally zero off-diagonal entries. Model
failure remains visible even though local noise/condition preparation continues.
Frame construction and frame-model producers retain their own obligations.

The session lever-arm checks run both real producers. The scalar-first
quaternion oracle observes all three working-frame components at the
current delayed prior. The displacement is antenna minus IMU in body
axes. The angular rate minus gyro bias crosses that displacement before
rotation. The velocity check therefore depends on the state at its own
call, without assuming the same prior for subsequent corrections.

The observation and attachment consumers own the next rotation and the
subtractions in receiver axes. GNSS height adds the Down offset to MSL
altitude. Frame failures and admission remain consumer obligations.
These ordered floating-point expressions do not bound physical sensor
or rotation errors.

The `gnss-health` profile executes check-only velocity evidence handling. It calls
the gate with the original state/P, observation and noise, without correction.
Diagnostics distinguish a check from a fusion attempt and retain independent
reset evidence. Failed checks preserve prior vertical evidence and ratios;
successful checks use the negative Down residual, with unavailable ratios marked
NaN. State/P, selected inputs and prediction epochs remain unchanged. The gate
summary permits every status and diagnostic result; actual gate arithmetic is a
separate producer obligation. Neither boundary assumes valid floating inputs or
claims a complete untouched session/history frame.

The `gnss-feedback` profile executes actual lifecycle feedback before handling
numerical status and bias limiting. It checks group-specific rejection state,
first-failure precedence, conditional counts and limiter effects retained on
failure. It does not invoke correction or advance estimator epochs. The
independent lifecycle oracle is shared with the component property; native
controls distinguish timestamp substitution, reversed failure precedence,
ignored limiter failure and incorrect group routing. Bias limiting remains a
matching numerical producer, not an assumed successful operation.

Feedback, velocity and position each use a full-domain profile. All declared and
other underlying group/action values remain symbolic, as do timestamps, numerical
inputs, producer outcomes and failures. These are not selected successful scenarios.

The `gnss-velocity` caller boundary distinguishes full velocity reset, normal
correction and subsequent Down-only recovery. A reset stages main state/P,
continuity and, for full recovery, lifecycle acknowledgment. Output synchronization
must succeed before those staged owners become live. A later reset failure retains
any earlier correction/feedback effects. Full reset updates the velocity seed and
clears rejection/ratios; Down-only recovery preserves the current correction's
innovation evidence. Diagnostic epochs, reset outcome, first-failure provenance
and prediction clocks are checked independently.

Numerical correction/reset, continuity recovery, height recovery selection,
feedback and output synchronization remain producer contracts. Their summaries
allow arbitrary result/status and permitted partial effects, including writes to
failed scratch transactions. This caller property does not establish output-history
rollback, complete unrelated session frames, geographic accuracy or numerical
error bounds. Matching output/continuity and geographic producers are required
before a composed claim; native controls alone do not close them.

The `gnss-position` boundary checks the corresponding horizontal-position
transaction: rotated receiver offset, two observation rows, bounded noise before
squaring, staged horizontal reset and current-source diagnostic epochs. A reset
must complete continuity recovery, lifecycle acknowledgment and output
synchronization before publishing state/P. Correction and its feedback retain
their permitted earlier writes on later failure. Neither this boundary nor the
velocity boundary supplies output-history or geographic producer evidence.

## Height session transaction

The `height-fusion` caller boundary covers selected GNSS/barometer preparation,
conditional establishment of the MSL reference, the staged `HeightAiding` update,
Down continuity recovery and output synchronization. Receiver correction uses
the Down component of the rotated sensor offset. Source selection time, identity,
generation, quality and independent receipt clocks remain distinct. Height
fusion, reference-only GNSS and disabled GNSS are separate authorities.
The receiver height requires a nonzero held datum epoch matching the raw
fix epoch. Recheck this caller, quality admission and first attachment
together when the screen changes. Earlier proofs of the unscreened path
cannot establish that a refused pair stays unused.

When a new MSL reference is needed in an attached frame, the caller prepares both
current position and working origin, checks their statuses in order and converts
their ellipsoid heights through the held datum. Geographic values and producer
statuses remain arbitrary. These checks establish routing and units, not the
accuracy of Earth or altitude models.

Height owner, main state/P, continuity, publication origin, MSL readiness and
innovation events commit only after the entire transaction succeeds. Attempt
evidence is reported even if the transaction is discarded. The output-reset
producer may have its separately permitted effects; whole-session rollback is
not assumed. Numerical update, datum/reference changes, continuity, output
history and reporting need their matching producer contracts. The caller alone
does not close those dependencies.

The height caller uses the existing two-element storage model for both the
producer's diagnostics and the receiving session field. The pinned overlay
changes exactly that receiving type declaration; it retains both typed slots,
assignment, caller expressions and owner layout responsibilities. Original-array
and modeled native paths run the same complete fixtures. This is reviewed
value-operation correspondence, not a target-layout or general STL refinement.

The GNSS velocity-observation, position and height callers check their ordered noise arguments at the
`square` boundary and accept an arbitrary scalar result, including nonfinite
and negative values. Each checks every required variance/covariance coefficient. A
separate binary64 producer query executes the actual `InsSession::square` body
against its IEEE multiplication contract. Both are required; the arbitrary
caller result alone does not prove the numerical square operation.

## Navigation library binding

The pinned navigation overlay changes only qualified `std::min`/`std::max`
callee names to the existing scoped standard-library contracts. It retains every
body, expression, type and evaluation order; reverse substitution must reproduce
the original source exactly. These contracts select the first operand on equal
or unordered comparisons and preserve its type. The verifier's embedded double
overloads do not implement those semantics reliably.

Native GCC/Clang controls execute both the original and bound preparation paths.
Matching library producer results and source correspondence are required for
acceptance. This is a scoped verification model, not a change to deployed C++ or
a proof of every target standard-library implementation.

The rotated receiver offset has a separate binary64 matrix-vector producer
boundary. Three mandatory row profiles check the actual session backend's
ordered dot product for every row and preserve both complete inputs. Native
floating-point theory is used for these arithmetic profiles; the IEEE relation,
including signed zero and NaN classification, is unchanged. The observation, position and height callers bind the
rotation and lever-arm operands, accept any returned vector, and check its
subtraction, negation or Down-component addition in the measurement. The height
caller also covers the identity frame before geographic initialization and
preserves arbitrary producer outputs through the reference transaction.
Composition requires this producer result;
the substitution alone does not establish numerical equivalence.

Gravity observation weighting likewise separates the actual ordered binary64
squared-norm producer from its caller. The caller binds both dot-product
arguments to the configured gravity vector, permits any scalar result, and
checks all nine scaled noise coefficients. Both producer and caller results
are required; no finite, positive, or calibrated-noise assumption is introduced.

## Exact-type aiding owner producers

The `quality-*`, `filter-*`, `reference-*` and `model-*` profiles in
`session-prediction` instantiate the existing component oracles with the exact
binary64 session backend. Different legacy backend results are not substituted
for these profiles.

- GNSS quality covers construction/reset, parameter and sample validation,
  strict initial/recovery health timing, ordered motion filters and the update
  transaction. Its norm producer checks the actual argument and publication
  around arbitrary scalar-root results. Motion failures and nonfinite diagnostic
  values remain in the caller domain.
- Magnetic filtering covers complete construction/reset and first-sample,
  reseed and running-filter updates, with finite-input and overflow failures.
- Magnetic reference covers checked trigonometry, model admission, atomic
  adoption, all three NED coefficients and increasing-clock update. Successful
  checked-trig coefficients and failure publication are complementary profiles;
  neither assumes numerical accuracy of the raw trigonometric functions.
- Magnetic model covers lookup scheduling, source priority, optional results,
  failed/unchanged adoption, complete owner frames and counter invariants.
  Initialization checks independent level input and both permitted owner-field
  aliases. Observation reference and health-model revisions remain distinct.

The `bias-limits` profile checks the actual in-place six-coefficient limiter
with this same session type: complete consumed-input validation before mutation,
first-error precedence, symmetric per-axis bounds and preservation of non-bias
state, including its nonfinite values. Failure preserves the entire state.

The model composes the reference's clock, finite-field and revision contracts;
all matching reference profiles are required. Raw scalar returns stay arbitrary,
including nonfinite values. These results do not establish WMM accuracy, sensor
calibration, deployment libm behavior or whole-session correctness.

`./tests/tools/test_esbmc.sh --aiding-producers` executes the component fixtures
for both legacy and session types with GCC/Clang at debug and optimized settings.
Named mutations check threshold equality, stale-sample admission, source-history
reset, filter publication, reference revision/Down sign and model source priority.
Each mutation must reach its designated assertion; a compilation failure is not
accepted as a detected semantic defect.

The `gravity-sample-*`, `gravity-clear`, `gravity-owner` and
`gravity-magnitude*`/`gravity-conditions` profiles bind the rotation-aware
10 ms sampler, its magnitude filter and fusion eligibility to the same session
type. They cover construction/reset, ordered integration, complete input frames,
all three division coefficients, interval readiness, accumulated clipping,
clear/publication order and retained state on failure. The owner starts from the
inductive finite-history/timing invariant established by construction and its
component producers. Its numerical replies admit every result allowed by those
contracts; neither a ready interval nor a successful magnitude check is assumed.

The existing binary64 round producer supplies the interval-clear rule. Exp and
inverse rotation retain their declared producer boundaries; raw scalar-library
accuracy and physical gravity eligibility are not established here.
`./tests/tools/test_esbmc.sh --gravity-producers` checks both backend types with
GCC/Clang debug/optimized fixtures and named semantic mutations. Native owner
fixture construction supplies only the separately checked initial clear result;
the checked update installs its actual receiver and all call observers before
execution. That fixture setup is absent from source-verification profiles.

## Complete covariance frame observation

The GNSS velocity/position/coordinator, height and magnetic-completion profiles
retain the complete 15x15 storage and actual assignment operations. Their passive
frame observer quantifies an independent row and column over all 225 coefficients.
Production control flow and summarized producer outcomes never depend on this
selection. Therefore each successful universal assertion establishes its frame
relation for every coefficient, rather than for a representative sampled cell.
The relation distinguishes signed zero and preserves NaN classification; it does
not claim NaN payload or padding preservation.

The opt-in observer requires one initialized, in-range selection. Other profiles
and native transaction controls retain the complete comparison. The mandatory
`covariance-witness` qualification profile proves the selector against the actual
matrix accessor over all coordinates. Native controls exercise every coordinate
with IEEE boundary values; missing/repeated/invalid selection and omitted-row or
omitted-column mutations must fail at their intended assertions.

These caller profiles retain ordinary memory-safety and unwinding assertions.
The runner obtains loop IDs from the same source/configuration/tool's loop
inventory and grants only proof-backend `set_zero` loops a 226 bound, sufficient
for 225 cells and termination. Other loops retain the profile's lower bound.
Unrecognized sources or malformed inventories fail before verification; dynamic
loop IDs are not copied between builds. The inventory and resolved bounds are
recorded with the result. This affects proof execution only, not matrix storage,
production capacities or deployment behavior.

### Heading and magnetic geometry producers

The selected-session field and heading profiles bind the actual binary64 backend
to checked scalar routing, field geometry, optional health-reference handling and
heading state transitions. Geometry success establishes finite published components;
the principal-angle range profile separately requires bounded atan2 results.
Arbitrary finite scalar returns alone do not establish a physical angle or field.

Heading history includes all three filtered force components, even though only
North/East enter the maneuver magnitude. Reset, acceleration update and heading
update preserve or consume the post-rebase seed request according to their
individual contracts. The first complete angular update after rebase seeds its
filtered innovation directly; unaligned, weak-field and failed updates do not
consume that request. Initialization, status/frame, successful-value and bounded-
history profiles are complementary obligations, including both legacy scalar
formats when their shared oracle changes. The rebase transformation itself remains
a separate frame/transaction producer. No deployed libm or physical observability
claim follows from these local state-machine properties.

## Session observation and fusion producers

`session-aiding` binds the current direct binary64 session backend, generated
correction kernels and magnetic tilt protection to the existing independent
observation and fusion oracles. It checks one-, two- and three-axis innovation
diagnostics; same-prior covariance preparation, gating and correction; the
magnetic body-vector gate; projected magnetic gain; and gravity observation,
Jacobian and fusion admission. Geometry, raw residuals, status precedence,
bias permissions, input frames and atomic publication retain their distinct
producer/caller obligations.

The allocation follows the actual session consumers: correction updates the
respective prior state and covariance in place; check-only outputs are disjoint.
It does not replace the wider public-API alias portfolio. The magnetic gate uses
the body-vector model, while its correction uses the separate tilt-projected
transaction. Gravity uses the existing gravity-only observation and does not
inherit the unrestricted magnetic model's disabled-projection assumption.

Root accuracy is not a premise of the fusion routing queries. Their numerical
operations are separate producers; the magnetic transaction asserts that it
makes no direct scalar-root call. Matching correction/Cholesky, injection/reset,
rotation and field-health contracts remain required. Frame-specific velocity
and height exceptions and recovery resets retain their own source allocation.
A local pass does not establish physical observability, gate efficacy or the
complete session producer graph.

`./tests/tools/test_esbmc.sh --session-aiding` supplies independent native
fixtures, GCC/Clang debug and optimized builds, and named mutations of gate
rejection, innovation variance, gravity sign, magnetic residual direction,
premature publication, clipping and raw-field forwarding. These controls test
the oracles and bindings; they are not exhaustive floating-point proofs.

## Accepted source scope and remaining composition

The direct binary64 allocation covers the current IMU handoff and complete
prediction phases, generated covariance transaction, GNSS velocity/position,
height, gravity and magnetic caller sequencing, provider request/completion and
ground-effect event forwarding. Exact session-type quality, filter, reference,
model, heading and gravity producers accompany the local caller contracts above.
Every registered phase/row and enabled/disabled forwarding partition is required;
an inventory or a successful representative query does not close this scope.

The session proof backend now forwards to the production Cholesky solver;
its [exact-type source boundary](math.md#session-cholesky-source-boundary)
checks all registered solver shapes, columns and aliases. This supplies the
solver producer. Matching gain/Joseph, validation and matrix producers are
covered by the [session correction boundary](math.md#session-correction-source-boundary);
nominal injection, reset and observation-specific fusion remain separate
dependencies. Output feedback/reset,
heading/covariance intervention, frame/datum and geographic attachment retain
their named producer obligations under P08–P12 and T-47/T-48. The local source results preserve arbitrary failures and
permitted partial writes; they do not assume that these dependencies succeeded.
Full producer-graph acceptance, alternate layouts and deployed backends remain
separate from this source-control and transaction scope.
