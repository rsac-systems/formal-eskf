# IMU input and history

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

<a id="arrival-time-coverage-gap"></a>
## Complete input and interval fields

The source contracts include the original receiver `arrival_time_us` and
`accelerometer_clipping_available`, together with all existing timestamps,
periods, source/calibration identifiers, clipping masks and vector coefficients.
Earlier snapshots omitted these fields; their results cannot be reused as
complete-current-field evidence. Acceptance requires the current constructor,
seed, storage, push, configuration, completion, reset and borrowed-input profiles,
including every registered physical-slot partition and both scalar formats.

| Field obligation | Source boundary |
|---|---|
| Original arrival is forwarded, without retiming. | Actual interval construction in the push caller. |
| Inserted records copy every field; other records retain theirs. | Typed storage and every push/configuration frame partition. |
| Seed, completion and rejected borrowed input preserve retained records. | Complete physical-history snapshots, including inactive slots. |
| Reset restores the actual value-initialized record. | Arrival and other integers are zero; all scalar coefficients are positive zero; clipping availability is **true**, its declared default. |
| Source changes remain admissible to portable history. | Actual push fault/order oracle; session source continuation owns bias/reset coordination. |

The [selected-IMU handoff](ins-prediction.md#actual-selected-imu-handoff) checks
reference identity and preservation up to prediction entry. Its local frame is
complementary to these producers, not a replacement for their construction or
storage obligations. [T-40](../../../roadmap.md#t-40) retains the downstream
session composition work.

## Input, views, seed and storage

`delayed-input` checks the implemented 250 Hz signed timing configuration,
capacity/arrival budget, unchanged output on rejection, and binary32/binary64
input admission using the actual mean-rate and clipping operations. Timing uses
the actual unsigned maximum expression; no initializer-list library model is needed. It does not
prove the history's seed/push/completion or retained payloads. INS in-place nominal
failure frames are checked in `step`; the matching quaternion producer chain is
still required before using that contract in an output-owner proof.

`delayed-views` checks IMU latest/delayed views, output delayed/current/feedback
views, readiness and scalar metadata with the actual 64-slot payload types on
the fixed-array proof backend, binary32/binary64 and the 64-bit word model.
Every valid ring-metadata tuple is
admitted; payloads and timestamps remain arbitrary. This establishes the view
contract under that premise, not that every history mutation preserves it.
No producer body is summarized by these checks. Full payload mutation frames, history induction, numerical output
tracking and module sequencing remain separate obligations.

`delayed-seed` checks actual IMU construction and seed in binary32/binary64 with
64-bit words and the actual 64-slot storage. Construction checks every declared
field and its actual default. Seed checks startup guards, exact
admission arguments/call order, complete external-input publication, failure rollback
and unchanged configuration, fault and ring metadata. Fieldwise snapshots check every backing slot, including inactive
payloads, without a chronological or finite-value premise. Float frames retain
values, signed zero and NaN classification; they do not claim NaN-payload identity.
The admission summary may return either result and supplies no successful-input
assumption. Acceptance requires the matching actual `delayed-input` producer
profiles; the summary alone does not establish the admitted input domain.
Push, completion, reset and history induction require the `delayed-history`
[contracts](#owner-operations-and-induction); live caller sequencing remains separate. Flat homogeneous snapshots avoid the verifier's conditional-reference
and nested array/tuple encoding limitations without narrowing the checked domain.

`delayed-storage` checks the actual `RingBuffer<ImuInterval<Linalg>, 64>::push`
on the same proof backend and word model. It checks every declared field of the
inserted interval, unchanged external input, exact index/count updates and preservation
of every other backing slot, including inactive storage. Valid allocated ring
metadata (active length greater than zero) and a non-aliasing external input are
its premises; payloads and
timestamps remain arbitrary. The frame predicate preserves signed zero and NaN
classification and is separately checked against the existing scalar equality.
All write-position partitions in both scalar formats are mandatory: each retains
the full 64-slot object, and their union covers every valid destination. This
partition avoids the verifier's dynamic aggregate-address expansion; passing a
subset does not discharge the storage contract. IMU owner admission, interval
construction, chronological induction, completion and reset require the
[delayed-history contracts](#owner-operations-and-induction).

## Owner operations and induction

`delayed-history` checks actual IMU configure/push/complete/reset contracts and
chronological induction separately. It requires the same qualified tool,
64-slot payload, 64-bit word model and both scalar formats for source contracts.
The actual mean-rate producer covers every coefficient and the full input frame.
The portable history accepts an explicit timing profile; these source/induction
profiles bind the existing PX4 250 Hz settings and 64-slot capacity. Configuration
checks publication of those settings, and other operations preserve them. New
settings/capacities require their own evidence rather than inheriting this claim.
Typed reset checks all declared storage values and enclosing-owner frames as
separate obligations over the same unrestricted metadata domain: allocation changes
length before reset, so old indices need not fit the new length.

Push and configuration execute their actual bodies with proved typed-storage or
reset boundaries summarized. Behavior profiles check exact eligibility, first
fault, producer arguments/order, publication and metadata. Frame profiles check
every physical slot before the producer and after return, including inactive
storage. The summary havocs the complete owner, restores every non-buffer field
and supplies exact metadata; caller frames preserve its arbitrary payloads.
Actual typed-producer evidence supplies the missing value equations. Every
partition in both formats is mandatory. Completion and owner reset execute
without these summaries and check their complete frames.

In the pinned ESBMC implementation, `__ESBMC_init_object` havocs the enclosing
root object even when given a pointer to one of its members. A producer summary
using it must restore every required frame of that root, after checking the
caller's pre-state. Passing a member pointer does not limit the havoc to that
member. These assumptions require matching actual-producer evidence.

Borrowed-input profiles execute push using each physical stored input, assuming
its timestamp does not exceed the previous endpoint. Rejection preserves every
stored field. Temporal induction and the actual view contracts discharge this
premise for fresh latest/delayed views; expired views are outside the contract.

The integer-only temporal proof is a relation derived from source contracts,
not another execution of the owner. It retains original integer widths and
unsigned arithmetic. Fault, source, rate and clock decisions are overapproximated
by permitting additional success/rejection transitions. Rejection closes by the
proved temporal frame; no success or chronology is assumed for failed calls.

| Temporal relation | Mandatory source bridge |
|---|---|
| Initialization | Complete constructor initialization in `delayed-seed`. |
| Configure | Exact behavior and every frame, typed reset, timing producer and its maximum model. |
| Seed | Complete publication/frame and actual admission's time/period consequences. |
| Push | Necessary success guards, interval/previous-input forwarding, exact metadata, every caller frame and typed-storage partition. |
| Complete | Exact oldest-interval eligibility, cursor update and complete frame. |
| Reset | Full owner reset, retained configuration and cleared previous input/storage. |

Configure, seed and reset establish empty-history metadata; an independent lemma
checks that every slot clause follows regardless of stored values. Successful
push and completion use arbitrary observed, oldest and newest cells, plus the
retained endpoint. Equal physical indices must yield equal reads, including
predecessor endpoints. Every concrete 64-slot array satisfies these consistency
premises; unrelated cells remain arbitrary. This projection avoids symbolic
array-selection cost without reducing capacity or timestamp ranges.

Common metadata and each chronological slot establish positive ordered durations,
adjacency, newest/previous equality, oldest/completion continuity and full-history
lag. The full pre-invariant entails the observed/oldest/newest premises; a universal
observer checks each post-slot. Assert-then-assume metadata cuts retain their
assertion obligation. Source-to-contract inclusion is an explicitly reviewed
compositional boundary, not an automated whole-owner or Lean/C++ refinement
certificate. All source and temporal dependencies need current successful evidence.
These claims do not establish numerical prediction success, output tracking,
module calling order or WCET.

Large aggregate/reference transactions require scoped tool qualification under
ESBMC 8.4.0. Its released build miscompiles address-of reference-returning calls;
such a counterexample is a tool limitation, not an estimator defect. The IMU
contracts use the [model qualification](esbmc-models.md). OOM, timeout and partial property results
remain gaps; do not rewrite production bodies or reduce history capacity to
relabel an obligation as proved.

## Harness controls

Verifier entries receive an arbitrary complete owner by value and call the same
reference-based checker used by native witnesses. This keeps the symbolic root
explicit without adding a production copy, changing owner layout or narrowing
payloads. Native witnesses construct each noncopyable owner directly.

Passive frame/default predicates inspect every named scalar backing field. Reset
combines the complete slot predicates into separate integer, input-metadata,
sample-vector and held-rate assertions; it does not sample slots or replace the
actual reset body. This reduces repeated accessor/path encoding while retaining
positive-zero and declared-Boolean-default obligations.

`./tests/tools/test_esbmc.sh --imu-history` runs GCC/Clang debug/optimized
witnesses in binary32/binary64. Named mutations corrupt arrival forwarding,
storage copies, clipping availability/defaults, source continuation, inactive
seed/completion frames and reset signed zero. Each mutation must reach its
intended assertion; a compilation/resource failure is not a successful control.
Sanitizer execution and verifier negative controls remain separately identified
evidence. These checks establish harness sensitivity, not whole-session or
deployment-backend acceptance.

## Accumulated history

The binary64 `session-transitions` profiles use 32 physical aggregate slots
and a 32-input accumulator. They check producer and retention timing separately,
including configuration before seeding, changed-length cursor reset, first
source and epoch, and clearing every slot on restart. The scheduling, seed,
input-admission and accumulator replies are contracts. See the
[producer profiles](imu-increments.md) for their separate obligations.

Preflight and push start from the same owner. Only a successful push advances
the raw interval and accumulator. Only emission can write the ring. Check
maximum pending lag before accumulation, then overwrite risk, both sensor
windows and the endpoint span. The probes compare the status and fault
even when a discarded candidate has already changed.

For lengths 2 through 32, the search oracle checks each physical index across
wrap. A symbolic prefix represents all retained times at or before fusion.
Only their comparison to the fusion clock matters. The first later endpoint,
if any, is no later than the latest accepted input. Delayed access requires
minimum lag. Completion also requires a matching endpoint and contiguous start.
The storage proof pairs real array alias checks with a single indexed write
and a distinct untouched cell. Read the [output side](output-predictor.md#integrated-output)
under the same chronological and single-owner assumptions.
