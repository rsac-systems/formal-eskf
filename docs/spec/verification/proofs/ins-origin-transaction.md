# INS coordinated origin transactions

[Proof index](README.md). The `session-origin` selector checks the direct binary64
session's automatic origin selection, coordinated rebase and first navigation
attachment. It uses the [startup profile](ins-startup.md#common-seed-transaction)
and [geographic producers](ins-geography.md). Execution acceptance and producer
matching follow the [composition plan](../runtime-composition.md).

## Transaction properties

| Operation | Required property |
|---|---|
| Selection | Evaluate delayed and current points at the prescribed epoch, distinguish output-axis refresh from a rebase attempt, apply domain/trigger/cadence conditions and count failed attempts without claiming success. |
| Rebase | Establish admission, prepare navigation state/P, check distance and rotation, stage magnetic heading, tilt and continuity, then prepare output history. Publish the navigation state/generation, frame epoch and output in the declared order only after all fallible preparation succeeds. |
| First attachment | Use the qualified geographic anchor and real heading, consume the held datum and preserve its original epoch and anchor, stage height and navigation participants and publish the common coordinate state only after complete preparation. Keep position and direction-only support distinct. |
| Failure | Preserve visible state/P and participant publications when preparation fails. Permit scratch changes where the callee contract allows them; preserve earlier independent selection/output-axis work instead of asserting whole-call rollback. |
| Fixed consumer reference | Retain the established consumer origin during ordinary rebasing. Distinguish initial attachment from moving the working Cartesian frame; do not report coordinate bookkeeping as a physical state reset. |

The proofs retain complete numeric participants and separately check unrelated
configuration/protocol, navigation, inertial, aiding and diagnostic owners.
Raw IMU and observation history retain source identities, metadata and payloads.
Output checks protect settings, biases, rates, ring metadata, current state and
tracking fields outside the declared preparation/commit write footprint.

Input status, scratch, arithmetic and prior participant values are symbolic under
the registered caller premises. Private rebase is checked with an initialized
working frame; the actual selection caller must establish that premise. Covariance
comparison covers every row and column through an independent witness,
including the private navigation candidate. A separate observer proof checks
all noncovariance fields and the arbitrary candidate coefficient against the
complete original relation with only that covariance replaced. Requiring every
row/column choice preserves the full matrix obligation; the witness never
controls production execution or storage. The origin observer copies the selected
row into local values before reading its column; its equivalence profile retains
the complete independent row/column domain. IEEE
retention distinguishes signed zero and preserves NaN classification, not payload
bits or object padding.

Attachment is split at the source statement immediately after successful
navigation preparation. The prefix checks admission, geographic/datum/height
anchor preparation and the exact handoff arguments, including the uninitialized
working frame and prepared navigation workspace. It checks preservation before
calling the suffix and asserts no suffix-owned state after delegation. Reset-report
storage is protected before the reporting producer; that producer may return any
report, which the coordinator must retain afterward. The suffix starts from
arbitrary prepared workspace and handoff values satisfying those established
premises, stages all remaining participants and checks coordinated publication.
Neither segment assumes numerical producer success beyond its explicit entry
contract. [Source-pinned extraction](../../../../formal/cpp/esbmc/session/attachment_steps.py)
retains every statement and qualifies only
the enclosing members/calls; the suffix's incoming status is the success
established at the split. [Native controls](../../../../tests/tools/attachment_proofs.py) check the complete production method,
the extracted composition and both segments against the independent oracle.
This is reviewed source correspondence, not a C++ transformation theorem.

The union of preparation checkpoints 0–11 and publication checkpoints 12–19
protects every pre-commit boundary. Each segment also checks every retained-owner
frame independently. These properties are not multiplied together. Every query
retains its segment's complete failure domain, final state and frame obligations.
Producer-order and final-protocol assertions are checked before their conditions
are used as cuts for later properties; acceptance requires those assertions too.
The cuts neither assume producer success nor remove failure paths.

The origin observer profile compares the direct frame relation against the
complete flattened relation, including inactive covariance scratch. It also
checks the eager height, heading and tilt predicates against their original
short-circuit definitions for arbitrary typed values. This observer equivalence
does not assume successful production operations or finite data.

## Matrix-action boundary

The attachment coordinator checks four matrix actions: the rotated GNSS lever
arm, the height-anchor displacement, current output position and current output
velocity. Each call must use the prescribed matrix and vector at its source
boundary and consume the corresponding result without an extra call. The caller
summary admits arbitrary IEEE outputs, including non-finite values, and retains
its inputs. It assumes neither a valid rotation nor successful later preparation.

The matching `verify_origin_product` profile executes the actual session-typed
matrix operator and fixed-array multiplication. It checks all three ordered IEEE
row expressions and both borrowed-input frames over arbitrary coefficients.
Native controls cover finite, signed-zero, subnormal, overflow and non-finite
fixtures, plus wrong-result, reversed-rotation and wrong-vector mutations. The
coordinator and producer are separate required evidence; an arbitrary-result
summary alone does not verify the matrix action or an external backend.

## Composition and ownership

Navigation, heading, tilt, continuity and output calls have separate producer
obligations. A failed child may modify its private scratch. A successful summary
publishes only the fields its actual contract permits; it does not establish that
the numerical transform is accurate. Pre-call snapshots and checks at producer
boundaries prevent the coordinator from changing fields before the permitted
publication point.

The symbolic coordinator uses the reviewed rejecting storage model for histories
it does not directly inspect. The aiding observer reads the disabled ground-effect
owner's single event, so that event retains physical `std::array` storage in the
aiding-frame profile. Its capacity is checked; native mutations detect an event
write while other history payload access remains rejected. Matching producer
proofs own all physical output-history positions; native controls retain actual
storage. A modeled producer's permitted writes do not allow arbitrary caller writes.

The publication profiles bind the two `clear_innovations` loops to the exact
source/tool inventory and a bound of four, covering both fixed arrays (two and
three events). All unwinding assertions remain enabled; exceeding that bound is
a verification failure. This avoids applying large matrix/observer bounds to
small event loops without changing their source, input domain or assertions.

The transaction assumes the specified single writer and absence of fallible work
between its final commits. This is logical publication ordering, not an atomic
memory operation or proof of lock-free concurrent readers. Actual adapter
invocation, publication and consumer synchronization require separate caller and
target evidence.

## Controls and limits

Native GCC/Clang controls exercise both optimized and unoptimized code, normal and
failed producers, empty/full/wrapped history and preserved owner groups. Mutations
must reach the named assertion for wrong participant ordering, premature state
publication, source/frame metadata changes or unauthorized retained-field writes.
Compile failure, stale-source rejection or timeout is not a passing mutation check.

The event-retention observer passes its publication flag explicitly. The verifier's
captured generic-lambda handling is not used for that observer; native correspondence
and named wrong-event-write controls retain the same typed-field obligations.

Acceptance requires every registered property partition and its matching producer
contract, not only the main transaction status. These claims exclude physical
Earth-model accuracy, geodetic inverse error bounds, integrated-input profiles,
deployed matrix/libm correctness, concurrent publication and flight-control
consumer behavior. The [requirements](../../requirements/runtime/origin-rebasing.md)
remain the behavior authority; a proof result does not approve a Draft requirement.
