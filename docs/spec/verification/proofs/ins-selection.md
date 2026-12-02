# INS observation selection

[Proof index](README.md). The `session-selection` selector binds the actual
observation/context selection steps, public wrappers and their INS session caller. This is a
source-contract boundary, not a live result report.

## Profile and premises

The direct-input binary64 [session profile](ins-startup.md#common-seed-transaction)
uses GNSS, magnetic, barometer and context capacities of 16, 64, 128 and 128.
Barometer aiding is enabled and ground effect is disabled. The caller uses the
fixed-array proof backend with codegen selected; selection itself copies numeric
payloads without applying a correction or executing a generated kernel.

Each private observation ring retains its template capacity. Its count, oldest
and write index satisfy the allocated-ring invariant. Construction, reset, append
and admission must establish and preserve these premises; their allocation is in
the [observation-history boundary](observation-history.md). These are not claims
about arbitrary public `RingBuffer` lengths or malformed metadata.

Equality-constrained capacity/cursor metadata is materialized in the harness to
avoid symbolic division, without changing its admitted domain. Search profiles
partition the cursor exhaustively over every physical index of each capacity;
all payload values and the separately watched storage slot remain symbolic.
Retirement instead partitions the observed physical slot, retaining an arbitrary
oldest index. Together these partitions cover every write and retained field.
Wrapper and context owner-frame profiles likewise partition the watched slot over all 128 physical
positions; projection modulo the smaller capacities retains complete coverage.
Acceptance requires the complete partition set, not a representative index.

Record fields, source identities, settings and clocks are otherwise arbitrary
within their types. Output records and supplied producer records do not alias private owner storage.
The production pop wrapper passes its own fusion epoch by const reference.
Preservation compares every typed field, distinguishes signed zero and preserves
NaN classification; it makes no padding or NaN-payload claim.

## Producer properties

| Operation | Checked property |
|---|---|
| GNSS, magnetic and barometer pop | Exact not-ready, duplicate, empty and selected decisions; at most one selection per source/fusion epoch. |
| Ring search | Select the greatest eligible logical ordinal, with a strict maximum-age bound and guarded timestamp subtraction. An independent forward scan specifies the actual reverse search. |
| Retirement | Remove exactly the prefix through that ordinal, including an expired candidate; report unselected retired records separately from a returned record. Clear only retired timestamps and update only the permitted cursor/count. |
| Output | Copy every field of a selected record; preserve the supplied output on every miss. |
| Context lookup | Enforce seed/fusion query bounds, select the latest eligible compact record, apply its strict IMU age limit, and mask land/vehicle availability using their separate original message times. |
| Observation-history frame | Preserve all other settings, source watermarks, counters and physical storage fields. An arbitrary slot over 0 through 127 covers active and inactive slots, modulo the smaller capacities. |

The queries execute actual typed storage. Search, retirement and lookup use the
reviewed `ring_steps.py --selection` extraction: original data members and method bodies remain
intact; added data-free methods contain the original loop bodies. A search
`break` or context `return` is represented by a stop flag. Initialization exposes
the unchanged scalar declarations through a data-free result. Null-output entry,
final metadata publication and public wrappers execute their actual bodies.
Empty histories compose the proved initialization with the zero-iteration Lean
base cases and the actual final suffix; they do not require another whole-loop
ESBMC expansion. Native controls still execute the complete empty path.

Context lookup checks the actual cursor-initialization prefix and composes an
actual const-slot getter proof with the extracted step. The getter returns the exact requested physical record by reference and
preserves its ring. The step checks receiver/index/call count and admits an
arbitrary complete read-only record; it proves cursor, stop, field copying and
age decisions without expanding the same indexed record access repeatedly.
The actual getter result instantiates that arbitrary record. A missing getter
result leaves this composition open; full-loop native controls retain the
unsummarized access.

`RingBuffer.lean` supplies reverse-search and physical-retirement induction;
`ObservationHistory.lean` supplies context-search/age composition. The reviewed
correspondence binds initial cursors, loop bounds, increments, stop paths and
count publication. Counts/cursors remain within the capacities above, so their
C++ arithmetic agrees with natural-number induction; guarded age subtraction
retains unsigned semantics. This is not an automated Lean-to-C++ refinement or
a successful whole-loop ESBMC execution. Native full-loop forward-scan oracles
remain independent controls. No inactive storage slots are removed. No timestamp ordering is assumed
by the local search oracle. The stronger conclusion that the retained suffix is
entirely in the future requires admitted monotonic timestamps. Meaningful context
freshness additionally requires nonfuture original-message provenance. Those
admission/record invariants remain explicit dependencies.

## Session routing

The actual `select_observations` body must query its own history in source order,
retain missed GNSS input for the quality watermark, and clear missed magnetic and
barometer input. It forwards complete returned records and contexts, uses each
sensor's configured context age, applies the magnetic estimator-time fallback,
and records each selection/retirement exactly once with unsigned counter semantics.

Pop/context summaries admit arbitrary complete typed results and selected data;
they do not assume successful fusion, numerical validity or valid source data.
Producer storage effects are established by the separate producer queries. The
routing assertions concern the listed records, contexts, counters and calls and
end at entry to the terminal `update_gps_quality` call. They do not establish a
whole-session frame. They
make no post-state or rollback claim about quality assessment or navigation
attachment; those actual bodies retain their T-40 allocation.

## Acceptance and exclusions

Native controls instantiate GCC/Clang debug and optimized builds and exercise
empty/full/wrapped histories, duplicate selection, exact age boundaries, distinct
source clocks, signed zero and NaNs. Semantic mutations must fail at their named
assertions. These controls support oracle sensitivity; they do not replace the
symbolic queries or [verifier qualification](esbmc-models.md).

Wrapper summaries admit arbitrary complete post-call ring storage. Frame checks
before and after the producer distinguish caller writes from producer effects;
the source-step/induction proof supplies the stronger retirement and payload
relation. The wrapper proof does not assume unchanged producer storage.

Current producer evidence, ring/admission invariants, session phase/caller wiring
and diagnostic counting are separate dependencies. Source admission, ground-effect
selection, aggregate IMU profiles, external synchronization, deployed backend
internals and physical sensor accuracy are outside this package. A missing or
stale dependency remains a gap rather than inheriting a local selection result.
