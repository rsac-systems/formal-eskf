# INS direct prediction protocol

[Proof index](README.md). `session-prediction` checks source-bound phases of
`InsSession::predict_and_fuse` in the direct-input binary64
[session profile](ins-startup.md#common-seed-transaction). Barometer aiding and
codegen are selected; accumulated IMU and ground effect are outside this scope.
This boundary does not establish numerical prediction or whole-session acceptance.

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

## Controls

Native GCC/Clang debug and optimized controls use borrowed first/interior/last
slots, distinct hold/real periods and effects, all failure stages, simultaneous
failures, source changes, clipping availability/masks, signed zero and NaNs.
Named semantic mutations target input routing, clocks, source invalidation,
retained fields, ordering and first-failure handling. These controls support
oracle sensitivity; they do not replace symbolic execution.
