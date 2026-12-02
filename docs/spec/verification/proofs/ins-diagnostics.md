# INS diagnostic reporting

[Proof index](README.md). The `session-reporting` selector binds
[R-INS-DIAGNOSTICS](../../requirements/runtime/diagnostics.md) to actual diagnostic
methods. This document defines the claim boundary; execution results and tool
identities belong to retained evidence.

## Profile and domain

Session queries use the direct-input binary64 layout in the
[startup boundary](ins-startup.md#common-seed-transaction): barometer enabled,
ground effect disabled, fixed-array verification backend and codegen selected.
The event leaf also instantiates binary32/binary64 residuals of dimension 1, 2
and 3. No arithmetic kernel or deployed matrix library is exercised by copying
those residuals. Supplied inputs are separate values, not aliases borrowed from
the reporting owner. Unsigned counters retain C++ modulo semantics.

Pre-state, result fields, epochs and coefficients are arbitrary within their
C++ types. The three private source indices are
partitioned exhaustively into GNSS, magnetic and barometer; their callers must
supply those indices. No arbitrary alias into an owner, concurrent reader or
reachability invariant is assumed. IEEE preservation distinguishes signed zero
and retains NaN classification, without a NaN-payload or padding claim.

## Checked operations

| Owner | Property |
|---|---|
| `FusionDiagnostic` | Evaluation replaces stale residual/gate evidence, preserves reset evidence, updates the applicable counters and advances the successful correction clock only for a committed correction. |
| Source and reset events | A source replacement clears previous-source evidence while preserving lifetime counts. Reset success/failure has independent accounting and a successful-reset clock. |
| Fusion/check adapters | Copy every admitted residual, variance and ratio; clear unavailable and unused coefficients. Diagnostic-only checks do not count as attempted corrections. Failed or rolled-back work is not reported as a committed correction. |
| Session epochs | Preserve distinct raw, arrival, selection and estimator clocks, frame/source identity and interval; increment evaluation order once, including unsigned wraparound. |
| Admission and selection | Update the chosen source's complete report and aggregate admission counters. Source replacement invalidates only its diagnostic and quality groups. Distinguish superseded records from expired records. |
| Height evidence | Report barometer before GNSS. Preserve attempted evidence after transaction rollback, with reset success conditional on the actual commit and reset status. Unrelated report groups remain unchanged. |
| Snapshot | Forward every diagnostic field, current configuration/occupancy, delayed covariance diagonal and source/quality/reset evidence without changing their epochs. Disabled ground-effect fields remain explicitly unsupported defaults. |
| Innovation consumption | Return the complete pending mailbox and clear it. The universal one-call contract includes an empty input, so its empty post-state composes to a second read without replay. Measurement/reset/clear facts remain independent. |

The snapshot's capability policy is a named producer boundary: it is called once
on the same session at the supplied assessment clock and returns an arbitrary
complete `InsCapabilities` value. The snapshot must forward that value unchanged.
The producer is required to be read-only. Its actual validity decisions and
read-only proof remain a T-41 dependency; these queries do not establish them.

## Retained-state allocation

Snapshot and innovation-drain frame queries retain all main state/P coefficients,
settings and scalar protocol fields. Existing typed projections account for
navigation, inertial, aiding and diagnostic owners. Only the innovation mailbox
is excluded from the drain's generic projection; its complete replacement and
returned value are checked by the actual drain query. Configuration fields
excluded by the reusable setting projections are checked explicitly.

`history_frame.hpp` shares the complete IMU, output and observation-history frame
observers with the existing settings queries. It retains ring metadata, source
watermarks, previous inputs, tracking/rebase state and every output workspace
slot. Owner projections use actual storage, including disabled ground-effect slots.
The separate history queries use the existing
[array-operation contract](ins-session.md#configuration-history-effects): indexed
access fails, copying is unavailable and every whole-array fill is observed and
forbidden here. These actual reporting paths do not depend on payload bytes,
layout or aliases into storage. The absence of storage operations preserves every
physical slot under that reviewed boundary; this is source-level composition, not a
machine-checked general container refinement. Native controls use actual storage.

## Qualification and remaining composition

The [ESBMC model prerequisites](esbmc-models.md), including trivial record-array
copying and complete-subobject memory copies, apply. Native GCC/Clang
debug/optimized witnesses and semantic mutations
check field mapping, distinct clocks, commit accounting, duplicate consumption
and retained state/history. Native controls and tool qualification are separate
from symbolic proof results.

These queries validate diagnostic transformations for supplied result records.
They do not prove that every operational producer supplied truthful evidence,
that a session invoked reporting at the right time, or that an adapter published
it atomically. Actual capability policy, applicable height/fusion producer
results, full session sequencing, other layouts, synchronization and PX4/logger
consumers retain their T-40 through T-45 allocations. No physical sensor-validity,
numerical accuracy or deployed-system assurance follows from reporting checks.
