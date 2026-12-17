# Delayed observations and context

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

The current direct-input binary64 selection package has its own
[actual-body boundary](ins-selection.md). It does not revalidate older admission,
source-extraction or aggregate-profile evidence; stale bindings remain fail-closed.

Observation histories now take copied timing settings and explicit fixed capacities.
Existing source profiles bind the PX4 250 Hz settings and original queue sizes;
constructor and operation frames check those copied settings. These profiles do
not establish arbitrary-setting/rate correctness. PX4 caller binding remains
separate from the portable owner contract.

The observation contracts concern the single-owner `ObservationHistory` and its
actual fixed profile: GNSS 16, magnetic 64, barometer 128 and context 128 slots.
Both scalar formats use the 64-bit word model and qualified reference/IEEE-frame
verifier. Numerical payloads, including inactive storage, remain arbitrary IEEE
values. Copy frames preserve signed zero and NaN classification, not padding or
NaN payload bits. Public inputs/outputs are external to the owner's private
storage. The [module caller obligations](px4-replay.md) connect selection to its consumers;
deployed backends and WCET remain separate.

## Typed ring and context dependencies

The current `sensor-input` storage entries use the live ring with the four
record layouts above. In source order these are GNSS, magnetic, barometric and
compact context records. The source admission proof observes the destination,
record and number of pushes and resets. A source replacement resets the ring
even if the replacement is subsequently rejected. The storage entries establish
the separate write and reset postconditions for that handoff. In particular,
a logical stream ID is independent of the physical device ID.

The push proof checks the live body under a single-access array model. The
physical array query checks that two references alias exactly when their
indices match. Given one in-bounds access, name that cell the destination
and any distinct cell the observer. All remaining elements retain their
types and count. This permutation is independent of payload, does not
change the cursor and requires no ordering premise. The proof checks the
actual index, access count, destination and observer fields. A second
access fails. This argument depends on a nonaliasing input, ordinary
value assignment and no address, layout or byte operations in `push`.
The reset query uses the unmodified array and compares every slot.

The direct binary64 `session-transitions` context caller observes the actual
newest slot by reference. For the referenced compact record, it takes the
full arbitrary unpacked value from `verify_session_context_record` and checks
both timestamp decisions independently. It requires a nonempty
context ring after seeding. It checks the complete append request and the owner
outside the delegated write. The push summary records the call without updating
storage. This cut depends on there being no later ring read in `record_imu`.
The actual storage result comes from the compact record producer above.
Every 16-slot observer block is required. Each includes the owner metadata
and the corresponding physical cells of each ring up to its capacity.
Only the observer changes across blocks. The active cursor stays symbolic.

## Session receivers

The direct binary64 session routes GNSS, magnetic and barometric inputs
to channels 0, 1 and 2 respectively. The receiver checks observe the
source stamp, full payload, arrival clock and one diagnostic per enabled
input for arbitrary queue decisions, including replacement and rejection.
They compose with the typed history and diagnostic owners at their calls.

Supplied altitude and raw pressure each use their own converter once.
The converter supplies an arbitrary value on success and preserves its
destination on failure. Both outcomes reach the barometer history with
the conversion status. The disabled layout makes neither conversion,
history nor reporting calls. These checks do not establish pressure model
accuracy or downstream fusion eligibility.

## Fusion clock

The direct 250 Hz clock uses the same observer blocks. The seed and reset
dependencies supply the initial 4,000 µs mean. Recording a real IMU endpoint
advances only the latest clock and the context history. Prediction requests
context at the candidate endpoint only when both integration periods and
the lag are admissible. The lookup result is arbitrary at this boundary.
The [selection producers](ins-selection.md) own its age and provenance rules.

An accepted begin publishes the delayed endpoint, consumes the latest
endpoint and updates the binary64 mean. Checking the committed clocks
against arbitrary subsequent inputs excludes another advance until a new
record arrives. A separate induction step bounds the mean in 3,800–4,200 µs
and checks the half-period conversion consumed by admission. Neither the
weights nor these bounds transfer to a different rate or accumulation mode.

## Composition obligations

Acceptance composes the following obligations; neither a caller summary nor an
isolated Lean theorem replaces its dependencies.

| Obligation | Source and model boundary |
|---|---|
| Storage | Actual typed push checks every destination, exact metadata, complete input copying and untouched cells. Actual reset clears all slots and retains length. |
| Admission/control | Actual source identity, seed-source guards, timestamp subtraction, raw/arrival/admitted watermarks, generation, next/begin eligibility, binary64 period recurrence, selection and read-only views. Complete owner frames accompany the behavioral equations. |
| Construction/seed/reset | Actual owner construction/reset and seed orchestration check initialization, retained configuration, input preservation, guards and publication. Seed's typed storage contract is a separate dependency. |
| Public enqueue/pop | Actual callers check producer receiver, complete arguments, order, statuses, discard/retirement diagnostics, metadata and input/storage frames. Source changes clear the selected queue even when later admission rejects it. |
| Context | Actual newest-reference identity and snapshot equations support record. The caller retains the real owner alias; it cannot substitute a fresh reference. Lookup steps check every field, original-message age masks and read-only frames; public wrappers check query/sequence guards. |
| Induction | Physical ring stores and retirement refine logical append/drop; reverse search chooses the first nonfuture cell. Temporal/list lemmas preserve bounded metadata, chronology, current source/generation and snapshot provenance through the source contracts. |

Metadata encodings cover every valid oldest/count/write tuple. Legacy caller frame
profiles partition assertions into complete 16-slot chunks; they do not reduce
storage or input values. All chunks, physical destinations and scalar formats are
mandatory. Summaries check their observed receiver frame **before** the call and
preserve arbitrary producer poststates afterward. The complete partition union
supplies the full frame. Actual typed producers supply value equations omitted
from broad summaries; reviewed write footprints justify enclosing-owner locality.
Whole-root havoc follows the [whole-owner frame rule](imu-history.md#owner-operations-and-induction) and restores only
producer-established frames. Actual alias identity plus the complete pre-call
frame supplies the original previous context to the pure snapshot producer.

Large ring/context loops use pinned source extraction. Original methods remain
unchanged; added ring entry points contain no data. Search `break`/context
`return` becomes an explicit stop result; retirement and final metadata statements
are copied. Review extraction against the entire source body, including initial
locals, bounds, increments, early exits and empty/null paths. Typed ESBMC steps,
Lean loop induction and that correspondence review are separate evidence; this is
not an automated C++-to-Lean refinement certificate.

The reviewed source-to-model composition requires:

- Construction/reset establish empty rings and disabled clocks. Seed establishes
  positive equal seed/latest/fusion epochs, source watermarks and one context.
- Actual record guards strictly advance the supplied endpoint. Snapshot retains
  an old message or copies only a strictly newer, nonfuture message; typed push
  preserves every field and supplies the newest slot. Record creates no interior
  gap snapshots; the live caller must supply admitted real IMU intervals.
- Begin advances fusion within latest/lag bounds once per latest endpoint; the
  actual IEEE recurrence preserves the period range needed by half-period casts.
- Valid arrivals may advance arrival time on raw-time rejection. Only a newer raw
  timestamp changes source/generation; `generation <= raw` prevents unsigned
  generation wrap. Effective-time subtraction is guarded before use. Admission
  and event construction read the same unchanged mean through the same pure
  half-period getter, so the frozen offset agrees with the effective epoch.
- Queued effective time is positive and beyond the retained admitted watermark.
  Existing active records are bounded by that watermark, so physical append/drop
  preserves strict order. Source changes first supply an empty old list; unchanged
  sources retain the provenance predicate. Rejections retain the specified frames.
- Pop's inspected counter stays below count, removed never exceeds count, and a
  selected result removes at least one record. The physical retained suffix is
  unchanged and contains only future entries; output on a miss is preserved.
- Context search does not consume data. Snapshot provenance places original
  message time at/before its stored epoch, discharging unsigned-age subtraction;
  missing, stale or explicitly unknown records cannot grant permission.

The boundary needs current positive results and named mutation controls for the
same source/tool/configuration. Timeout, OOM, incomplete partitions or missing
producer evidence remain gaps. No numerical estimator success, sensor validity,
whole-callback atomicity or target timing follows from these queue properties.
