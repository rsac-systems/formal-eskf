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

Configuration harnesses check their declared configuration/protocol fields;
they do not claim a complete unrelated-state/history frame. Refused-phase
harnesses replace downstream numerical/history operations with failing assertions.
Those calls must be unreachable, rather than assumed to succeed. This does not
prove valid fusion sequencing or output feedback.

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
Independent correctness of all capacity/timing formulas and complete participant
frames remain separate obligations. The selector includes all four producer
queries; a coordinator result without those matching results is incomplete.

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
as cold construction. Full configuration copies/history effects and numerical
correctness of all capacity formulas remain distinct obligations.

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
metadata under explicit validator/storage/libm boundaries. Full configuration-domain
validation/copies, complete session frames and valid multi-stage
phase/common-epoch composition remain open.
[Startup proofs](ins-startup.md) cover conditional seed epochs and ordinary/external-attitude routing; they do not
establish complete configuration/history frames. Full callback transactions, accumulated
IMU mode, platform callers, synchronization, target resources and physical model
validity are not established here. The [runtime allocation](../runtime-composition.md)
retains those dependencies without treating a callback as atomic.

The [P05/P06 closure groups](../runtime-composition.md#p05p06-closure-obligations)
fix the remaining property obligations and separate local phase checks from
final acceptance of the T-40/T-41 producer composition.
