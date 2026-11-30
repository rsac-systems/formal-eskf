# FMEA follow-up and negative cases

These actions belong to the [Draft assessment](README.md). Actions remain **Open**
unless a scoped resolution is recorded below. Implemented controls and executed
checks are distinct from proposed verification; a proposed check receives no
execution credit.
Requirements stay in their canonical files; this list does not approve new
behavior, tuning, safety objectives or a development priority order.

For each action, preserve failure/context, output/state/validity/epoch expectations
and oracle independently of the implementation. Before adding tests, reconcile
the proposed property with the existing test plan and concrete assertions. Reuse
adequate evidence rather than duplicating tests; record its source/configuration,
domain, result identity and limits. Do not mark a gap simply because a test name
was not found. Do not treat a test definition as a passing execution.

## Contract and numerical boundaries

### FMEA-A01

**Owner:** Requirement owner. **Cases:** [FMEA-C043-01](cases/fmea-c043-01.md), [FMEA-C068-01](cases/fmea-c068-01.md), [FMEA-C072-02](cases/fmea-c072-02.md).

**Resolved for the clipping contract and identified software defects.**
The owner selected the optional-report policy: missing clipping reports alone do
not prevent use after the other required checks pass. Known clipping still vetoes
gravity-derived startup and any gravity observation containing that report.
[SW-GRAVITY](../../spec/requirements/software/gravity-aiding.md) now agrees with
[R-SENSOR-INPUT](../../spec/requirements/runtime/sensor-input.md#unavailable-accelerometer-clipping).
Unknown metadata does not establish unclipped data or clipping-dependent health.

PX4 v1.16.2 [accumulates reported clipping](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/ekf2/EKF/imu_down_sampler/imu_down_sampler.cpp)
and [vetoes gravity correction](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/ekf2/EKF/aid_sources/gravity/gravity_fusion.cpp#L94).
Its [IMU message](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/msg/VehicleImu.msg)
has no separate unknown-clipping state. The optional-report policy is a project
portability choice; the explicit known-clipping startup veto is an additional
project guard, absent from PX4's [tilt initialization](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/ekf2/EKF/ekf.cpp#L180).

The implemented resolution preserves two independent facts:

- [Gravity fusion](../../../include/formal_eskf/runtime/session/ins_session_attitude.hpp)
  receives the OR of known clipped axes retained by the IMU accumulator, even
  when another constituent has no report. The raw input's unknown/zero convention
  and the existing bias/noise protection remain unchanged.
- The session accumulates report availability across the complete gravity
  observation. [Diagnostics](../../../include/formal_eskf/runtime/session/ins_session_diagnostics.hpp)
  publish that result; emission, gaps and source changes clear partial metadata
  together with sampling history.

The [sensor-input tests](../../spec/verification/tests/runtime/sensor-input.md#clipping-composition-coverage)
retain startup/delayed checks in case 21 and add direct/accumulated observation
checks in cases 22–23. The new cases reproduced the old defects and pass after
repair: direct binary64 and accumulated binary32/binary64. Their independent
raw-input ledger checks unknown-only, known-clear, both mixed orders, all three
clipped axes, real interval duration, gap/source resets, correction outcomes and
recovery. They do not reuse the sampler as the expected-value oracle.

This is an informed follow-up, not blinded discovery. Original case findings and
input fingerprints retain their historical baseline; references to the conflict
there describe that baseline. The software resolution does not establish sensor
health, physical gravity-model validity or risk acceptance. No Lean/ESBMC rerun is
credited. Changed session composition requires fresh
[caller evidence](../../spec/verification/proofs/px4-replay.md); existing sampler
proofs are not proof of this caller repair.

### FMEA-A02

**Owner:** Numerical/backend qualification owner. **Cases:** [FMEA-C002-01](cases/fmea-c002-01.md), [FMEA-C002-02](cases/fmea-c002-02.md), [FMEA-C003-01](cases/fmea-c003-01.md), [FMEA-C005-01](cases/fmea-c005-01.md), [FMEA-C005-02](cases/fmea-c005-02.md), [FMEA-C006-01](cases/fmea-c006-01.md), [FMEA-C006-02](cases/fmea-c006-02.md), [FMEA-C009-02](cases/fmea-c009-02.md), [FMEA-C011-01](cases/fmea-c011-01.md), [FMEA-C011-02](cases/fmea-c011-02.md), [FMEA-C012-01](cases/fmea-c012-01.md), [FMEA-C035-01](cases/fmea-c035-01.md), [FMEA-C042-01](cases/fmea-c042-01.md), [FMEA-C052-01](cases/fmea-c052-01.md), [FMEA-C055-01](cases/fmea-c055-01.md), [FMEA-C061-01](cases/fmea-c061-01.md), [FMEA-C066-01](cases/fmea-c066-01.md).

Establish supported conditioning, scalar/backend/flags/libm and numeric-error
bounds for actual callers. Include the difference between the project's
Cholesky and Eigen LLT; no exact-real proof is transferred to Eigen internals.
Do not add a universal pivot cutoff without a profile decision.

Negative cases: nearly dependent observation rows, tiny/large variances,
indefinite P with positive diagonals, finite underflow, long unaided propagation,
nontrivial cross blocks and allowed aliases. Check solve residual/forward error,
PSD/symmetry and failure preservation separately against high-precision or exact
small-matrix oracles using the **stored floating-point inputs**. Physical error
budgets and conditioning limits are still open; a deliberately invalid caller
premise is not automatically a core defect. Matching deployment evidence is pending.

### FMEA-A03

**Owner:** Frame/geodesy and adapter owners. **Cases:** [FMEA-C001-01](cases/fmea-c001-01.md), [FMEA-C001-02](cases/fmea-c001-02.md), [FMEA-C004-01](cases/fmea-c004-01.md), [FMEA-C004-02](cases/fmea-c004-02.md), [FMEA-C005-01](cases/fmea-c005-01.md), [FMEA-C005-03](cases/fmea-c005-03.md), [FMEA-C012-01](cases/fmea-c012-01.md), [FMEA-C016-01](cases/fmea-c016-01.md), [FMEA-C016-02](cases/fmea-c016-02.md), [FMEA-C017-01](cases/fmea-c017-01.md), [FMEA-C017-02](cases/fmea-c017-02.md), [FMEA-C020-01](cases/fmea-c020-01.md), [FMEA-C021-01](cases/fmea-c021-01.md), [FMEA-C022-01](cases/fmea-c022-01.md), [FMEA-C030-01](cases/fmea-c030-01.md), [FMEA-C033-01](cases/fmea-c033-01.md), [FMEA-C045-01](cases/fmea-c045-01.md), [FMEA-C048-01](cases/fmea-c048-01.md), [FMEA-C050-01](cases/fmea-c050-01.md), [FMEA-C051-01](cases/fmea-c051-01.md), [FMEA-C055-01](cases/fmea-c055-01.md), [FMEA-C056-01](cases/fmea-c056-01.md), [FMEA-C057-01](cases/fmea-c057-01.md), [FMEA-C059-01](cases/fmea-c059-01.md), [FMEA-C061-01](cases/fmea-c061-01.md), [FMEA-C062-01](cases/fmea-c062-01.md), [FMEA-C069-01](cases/fmea-c069-01.md), [FMEA-C071-01](cases/fmea-c071-01.md).

Audit units, error frames, navigation frames, sensor points and datum conversions
at each real boundary. Use independently specified landmarks/rigid-body motions,
including noncommuting rotations, poles/dateline, ellipsoid/MSL pairing, lever
arms and repeated rebase. A forward/inverse round trip with the same formulas
is supplementary, not an independent oracle.

Negative cases: plausible ENU/NED or degree/radian swap, quaternion sign, wrong
origin generation and swapped height datums. Expect correct physical vectors,
coherent state/P/history and declared failure/availability, within approved
profile bounds. Establish those bounds and matching consumer evidence before closure.

### FMEA-A04

**Owner:** Estimation/model owner. **Cases:** [FMEA-C008-01](cases/fmea-c008-01.md), [FMEA-C008-02](cases/fmea-c008-02.md), [FMEA-C009-01](cases/fmea-c009-01.md), [FMEA-C009-02](cases/fmea-c009-02.md), [FMEA-C010-01](cases/fmea-c010-01.md), [FMEA-C010-02](cases/fmea-c010-02.md), [FMEA-C012-02](cases/fmea-c012-02.md), [FMEA-C015-02](cases/fmea-c015-02.md), [FMEA-C019-01](cases/fmea-c019-01.md), [FMEA-C027-01](cases/fmea-c027-01.md), [FMEA-C029-01](cases/fmea-c029-01.md), [FMEA-C032-01](cases/fmea-c032-01.md), [FMEA-C039-01](cases/fmea-c039-01.md), [FMEA-C042-01](cases/fmea-c042-01.md), [FMEA-C050-01](cases/fmea-c050-01.md), [FMEA-C067-01](cases/fmea-c067-01.md), [FMEA-C025-02](cases/fmea-c025-02.md), [FMEA-C029-02](cases/fmea-c029-02.md), [FMEA-C050-02](cases/fmea-c050-02.md).

Qualify approximation and noise assumptions over declared motion, latitude,
duration, rate and sensor bandwidth. Exact Exp does not make truncated covariance
or fixed-gravity dynamics exact. Aggregate prediction needs its own physical
acceptance; comparing it bitwise with direct integration is not the objective.

Negative cases: sustained rotation/acceleration, unequal integration periods,
anisotropic/correlated sampled noise, prolonged aiding loss and rate changes.
Use independently generated physical motion and sensor/noise models with explicit
dependencies. Check state error, uncertainty consistency and elapsed-time policy
behavior. No universal tuning/error threshold is approved by this action.

## Runtime transactions and physical premises

### FMEA-A05

**Owner:** Runtime timing/history owner. **Cases:** [FMEA-C008-01](cases/fmea-c008-01.md), [FMEA-C010-01](cases/fmea-c010-01.md), [FMEA-C013-01](cases/fmea-c013-01.md), [FMEA-C013-02](cases/fmea-c013-02.md), [FMEA-C023-01](cases/fmea-c023-01.md), [FMEA-C024-01](cases/fmea-c024-01.md), [FMEA-C025-01](cases/fmea-c025-01.md), [FMEA-C026-01](cases/fmea-c026-01.md), [FMEA-C027-01](cases/fmea-c027-01.md), [FMEA-C028-01](cases/fmea-c028-01.md), [FMEA-C029-01](cases/fmea-c029-01.md), [FMEA-C038-01](cases/fmea-c038-01.md), [FMEA-C043-01](cases/fmea-c043-01.md), [FMEA-C046-01](cases/fmea-c046-01.md), [FMEA-C053-01](cases/fmea-c053-01.md), [FMEA-C054-01](cases/fmea-c054-01.md), [FMEA-C058-01](cases/fmea-c058-01.md), [FMEA-C067-01](cases/fmea-c067-01.md), [FMEA-C068-01](cases/fmea-c068-01.md), [FMEA-C069-01](cases/fmea-c069-01.md), [FMEA-C070-01](cases/fmea-c070-01.md), [FMEA-C024-02](cases/fmea-c024-02.md), [FMEA-C025-02](cases/fmea-c025-02.md), [FMEA-C026-02](cases/fmea-c026-02.md), [FMEA-C029-02](cases/fmea-c029-02.md).

Reconcile queue/clock evidence through the actual session and adapter sequence.
Use a manually specified event timeline as the oracle, independent of the queue
selection helper. Cover exact boundary timestamps, offset underflow, coherent
clock offsets, newest-eligible selection, capacity wrap, held gaps, mixed sources
and non-emitting aggregate inputs.

Expected properties: no duplicate integration/fusion, no future-context use,
no overwrite of required history, matching main/output endpoints and truthful
drop/fault reasons. An accepted timestamp offset may still cause physical error;
that part needs a synchronization budget, not only an ordering test.

### FMEA-A06

**Owner:** Session/transaction owner. **Cases:** [FMEA-C002-02](cases/fmea-c002-02.md), [FMEA-C003-02](cases/fmea-c003-02.md), [FMEA-C006-02](cases/fmea-c006-02.md), [FMEA-C007-01](cases/fmea-c007-01.md), [FMEA-C007-02](cases/fmea-c007-02.md), [FMEA-C010-02](cases/fmea-c010-02.md), [FMEA-C013-02](cases/fmea-c013-02.md), [FMEA-C014-01](cases/fmea-c014-01.md), [FMEA-C018-01](cases/fmea-c018-01.md), [FMEA-C025-01](cases/fmea-c025-01.md), [FMEA-C027-01](cases/fmea-c027-01.md), [FMEA-C028-01](cases/fmea-c028-01.md), [FMEA-C028-02](cases/fmea-c028-02.md), [FMEA-C029-01](cases/fmea-c029-01.md), [FMEA-C030-01](cases/fmea-c030-01.md), [FMEA-C036-01](cases/fmea-c036-01.md), [FMEA-C037-01](cases/fmea-c037-01.md), [FMEA-C046-01](cases/fmea-c046-01.md), [FMEA-C048-01](cases/fmea-c048-01.md), [FMEA-C049-01](cases/fmea-c049-01.md), [FMEA-C053-01](cases/fmea-c053-01.md), [FMEA-C058-01](cases/fmea-c058-01.md), [FMEA-C059-01](cases/fmea-c059-01.md), [FMEA-C062-01](cases/fmea-c062-01.md), [FMEA-C069-01](cases/fmea-c069-01.md).

Check actual transactions and their caller feedback. At each fallible stage,
establish which objects can already have committed and which publication is still
allowed. Do not demand whole-callback rollback where the contract promises only
component atomicity.

Negative cases: gate pass followed by failed solve; second-source height failure;
failed history preparation after a numerical reset; repeated/missing phase or
feedback. Expected results are unchanged transactional outputs, no fabricated
successful progress, preserved failure evidence and coherent subsequent
history/validity. The oracle is the declared commit boundary and event ledger,
not a copy of the branch structure. Composition evidence is pending reconciliation.

### FMEA-A07

**Owner:** Initialization/continuity and consumer owners. **Cases:** [FMEA-C020-01](cases/fmea-c020-01.md), [FMEA-C031-01](cases/fmea-c031-01.md), [FMEA-C032-01](cases/fmea-c032-01.md), [FMEA-C033-01](cases/fmea-c033-01.md), [FMEA-C034-01](cases/fmea-c034-01.md), [FMEA-C035-01](cases/fmea-c035-01.md), [FMEA-C036-01](cases/fmea-c036-01.md), [FMEA-C044-01](cases/fmea-c044-01.md), [FMEA-C046-01](cases/fmea-c046-01.md), [FMEA-C048-01](cases/fmea-c048-01.md), [FMEA-C071-01](cases/fmea-c071-01.md), [FMEA-C036-02](cases/fmea-c036-02.md).

Verify that unavailable translation/heading never becomes valid solely because
regularization or an initial prior makes P small. Track protected subspaces,
regularization provenance and real-measurement recovery across resets/rebases.

Negative cases: indoor tilt-only startup, wrong external prior, heading dropout,
regularization with cross-covariance, then partial real aiding recovery. Expect
independent capability reasons, preservation of protected marginal uncertainty
under stated algebraic premises, and recovery only of actually supported states.
Use physically declared available information plus independent subspace algebra;
consumer mode/fallback acceptance remains an external decision.

### FMEA-A08

**Owner:** Sensor identity/bias and adapter owners. **Cases:** [FMEA-C026-01](cases/fmea-c026-01.md), [FMEA-C037-01](cases/fmea-c037-01.md), [FMEA-C038-01](cases/fmea-c038-01.md), [FMEA-C039-01](cases/fmea-c039-01.md), [FMEA-C040-01](cases/fmea-c040-01.md), [FMEA-C041-01](cases/fmea-c041-01.md), [FMEA-C045-01](cases/fmea-c045-01.md), [FMEA-C047-01](cases/fmea-c047-01.md), [FMEA-C051-01](cases/fmea-c051-01.md), [FMEA-C057-01](cases/fmea-c057-01.md), [FMEA-C058-01](cases/fmea-c058-01.md), [FMEA-C068-01](cases/fmea-c068-01.md), [FMEA-C070-01](cases/fmea-c070-01.md).

Audit sensor/calibration identities, event ownership and bias transitions through
backlog and current output. Equal metadata does not prove an event was absent.
Confirm producer wrap/restart/missed-update semantics and the allowed live masks.

Negative cases: accel-only/gyro-only switch, rejected first new-source sample,
counter wrap, constant wrong bias that appears stable, takeoff/pause and stale
qualification. Expect only the correct bias/qualification to reset, no repeated
historical reset and no claim that stable or clamped means accurate. Use a known
injected bias/event timeline; real calibration-consumer evidence is required.

### FMEA-A09

**Owner:** Sensor/model qualification owner. **Cases:** [FMEA-C011-01](cases/fmea-c011-01.md), [FMEA-C011-02](cases/fmea-c011-02.md), [FMEA-C013-01](cases/fmea-c013-01.md), [FMEA-C013-02](cases/fmea-c013-02.md), [FMEA-C014-02](cases/fmea-c014-02.md), [FMEA-C026-01](cases/fmea-c026-01.md), [FMEA-C028-01](cases/fmea-c028-01.md), [FMEA-C032-01](cases/fmea-c032-01.md), [FMEA-C039-01](cases/fmea-c039-01.md), [FMEA-C040-01](cases/fmea-c040-01.md), [FMEA-C041-01](cases/fmea-c041-01.md), [FMEA-C042-01](cases/fmea-c042-01.md), [FMEA-C043-01](cases/fmea-c043-01.md), [FMEA-C044-01](cases/fmea-c044-01.md), [FMEA-C045-01](cases/fmea-c045-01.md), [FMEA-C049-01](cases/fmea-c049-01.md), [FMEA-C052-01](cases/fmea-c052-01.md), [FMEA-C054-01](cases/fmea-c054-01.md), [FMEA-C055-01](cases/fmea-c055-01.md), [FMEA-C056-01](cases/fmea-c056-01.md), [FMEA-C057-01](cases/fmea-c057-01.md), [FMEA-C059-01](cases/fmea-c059-01.md), [FMEA-C070-01](cases/fmea-c070-01.md), [FMEA-C072-02](cases/fmea-c072-02.md), [FMEA-C025-02](cases/fmea-c025-02.md), [FMEA-C026-02](cases/fmea-c026-02.md), [FMEA-C050-02](cases/fmea-c050-02.md).

Assess common causes and detector false positives as well as missed faults.
Relevant dependencies include shared IMU prediction/gravity data, one GNSS
receiver's position/velocity/height, estimated attitude in field checks and
externally supplied rest/land facts. Do not multiply detector probabilities or
claim independent corroboration without evidence.

Negative cases: slow coherent GNSS error with good metadata, rotating magnetic
disturbance of unchanged strength, sustained lateral force near gravity magnitude,
moving support falsely declared at rest and healthy aggressive motion. Observe
state error, P, capability/progress and recovery against independent physical
truth. Define accepted operating envelopes and detection/response bounds before
rating effectiveness; component branch tests alone cannot close these modes.

### FMEA-A10

**Owner:** Height/pressure owner. **Cases:** [FMEA-C016-01](cases/fmea-c016-01.md), [FMEA-C050-01](cases/fmea-c050-01.md), [FMEA-C051-01](cases/fmea-c051-01.md), [FMEA-C052-01](cases/fmea-c052-01.md), [FMEA-C053-01](cases/fmea-c053-01.md), [FMEA-C054-01](cases/fmea-c054-01.md), [FMEA-C050-02](cases/fmea-c050-02.md).

Qualify reference/bias learning, pressure model assumptions, lifecycle and optional
ground-effect response as one height chain. Preserve the distinction between raw
gate evidence and applied residual, and between receipt and successful fusion.

Negative cases: fixed-height pressure ramp, GNSS height offset, source change,
QNH/reference change, false ground-effect event and delayed expiry. Include repeated
accepted observations whose applied residual is zero. Check nominal height,
covariance, bias/reference and output reset evidence separately against independent
height/pressure history and a small Joseph calculation. No-mean-change is not a
valid oracle for no covariance change. Physical deadzone/timing adequacy is open.

## Consumers, deployment and assurance

### FMEA-A11

**Owner:** Output and platform-consumer owners. **Cases:** [FMEA-C004-02](cases/fmea-c004-02.md), [FMEA-C005-03](cases/fmea-c005-03.md), [FMEA-C007-01](cases/fmea-c007-01.md), [FMEA-C014-01](cases/fmea-c014-01.md), [FMEA-C021-01](cases/fmea-c021-01.md), [FMEA-C022-01](cases/fmea-c022-01.md), [FMEA-C028-02](cases/fmea-c028-02.md), [FMEA-C030-01](cases/fmea-c030-01.md), [FMEA-C031-01](cases/fmea-c031-01.md), [FMEA-C034-01](cases/fmea-c034-01.md), [FMEA-C036-01](cases/fmea-c036-01.md), [FMEA-C040-01](cases/fmea-c040-01.md), [FMEA-C047-01](cases/fmea-c047-01.md), [FMEA-C048-01](cases/fmea-c048-01.md), [FMEA-C049-01](cases/fmea-c049-01.md), [FMEA-C051-01](cases/fmea-c051-01.md), [FMEA-C059-01](cases/fmea-c059-01.md), [FMEA-C060-01](cases/fmea-c060-01.md), [FMEA-C061-01](cases/fmea-c061-01.md), [FMEA-C062-01](cases/fmea-c062-01.md), [FMEA-C063-01](cases/fmea-c063-01.md), [FMEA-C063-02](cases/fmea-c063-02.md), [FMEA-C064-01](cases/fmea-c064-01.md), [FMEA-C036-02](cases/fmea-c036-02.md).

Trace capabilities, variance epochs, reset deltas/counters and publication failures
into real consumers. Delayed IMU-point covariance is a disclosed proxy, not a
propagated current body-point error bound. A diagnostic from the same state owner
is not independent evidence that the owner is correct.

Negative cases: topic loss/reordering, current output before later fusion failure,
counter wrap, lever-arm motion and heading loss with valid tilt. Expect correct
age/reference/reset interpretation and mode-specific service use. Use an external
publication/event ledger and pinned consumer behavior; required response deadlines,
message-narrowing bounds and proxy-error budgets still need qualification.

### FMEA-A12

**Owner:** Deployment/scheduling and vehicle integrator. **Cases:** [FMEA-C002-01](cases/fmea-c002-01.md), [FMEA-C006-02](cases/fmea-c006-02.md), [FMEA-C007-02](cases/fmea-c007-02.md), [FMEA-C010-02](cases/fmea-c010-02.md), [FMEA-C018-01](cases/fmea-c018-01.md), [FMEA-C024-01](cases/fmea-c024-01.md), [FMEA-C036-01](cases/fmea-c036-01.md), [FMEA-C063-01](cases/fmea-c063-01.md), [FMEA-C063-02](cases/fmea-c063-02.md), [FMEA-C064-01](cases/fmea-c064-01.md), [FMEA-C065-01](cases/fmea-c065-01.md), [FMEA-C067-01](cases/fmea-c067-01.md), [FMEA-C024-02](cases/fmea-c024-02.md), [FMEA-C029-02](cases/fmea-c029-02.md), [FMEA-C036-02](cases/fmea-c036-02.md).

Distinguish a bounded callback, a functioning timeout callback and an independent
watchdog. Bind the actual board/compiler/OS/provider/topic dependencies and
single-writer/lifetime rules. Define required service and fallback per consumer
before accepting protective shutdown.

Negative cases: stopped IMU, blocked shared work queue/model lookup, over-budget
simultaneous aiding/reset/rebase, shutdown with queued callback and false numerical
trip. Measure wall-time age, queue wait, stack/backing storage and consumer reaction
using an observer that does not depend on the blocked queue. Expect no stale valid
use beyond the approved deadline and safe ownership termination; those vehicle
deadlines/fallbacks are presently unknown. Lockstep speed is not WCET evidence.

### FMEA-A13

**Owner:** Configuration/release owner. **Cases:** [FMEA-C003-01](cases/fmea-c003-01.md), [FMEA-C009-01](cases/fmea-c009-01.md), [FMEA-C015-01](cases/fmea-c015-01.md), [FMEA-C047-01](cases/fmea-c047-01.md), [FMEA-C065-01](cases/fmea-c065-01.md), [FMEA-C066-01](cases/fmea-c066-01.md), [FMEA-C067-01](cases/fmea-c067-01.md), [FMEA-C072-01](cases/fmea-c072-01.md), [FMEA-C066-02](cases/fmea-c066-02.md).

Identify supported combinations and effective configuration, including backend,
scalar, direct/aggregate rate, generated/dense products, approximation switches
and optional aiding. Fingerprint generated config, flags and dependencies; retain
runtime readback and frozen/live boundaries. Domain-valid settings need not be
physically valid or a qualified combination.

Negative cases: inconsistent translation-unit flags, unsupported producer/rate,
variance rounded to zero, capacity mismatch and forbidden midflight update.
Compare the built/consumed profile with the approved one; expect rejection or the
specified update behavior without silent fallback. Supported-profile qualification
is separate from accepting the configuration syntax.

### FMEA-A14

**Owner:** Verification/release and analysis-process owner. **Cases:** [FMEA-C001-02](cases/fmea-c001-02.md), [FMEA-C003-02](cases/fmea-c003-02.md), [FMEA-C015-01](cases/fmea-c015-01.md), [FMEA-C015-02](cases/fmea-c015-02.md), [FMEA-C023-01](cases/fmea-c023-01.md), [FMEA-C033-01](cases/fmea-c033-01.md), [FMEA-C060-01](cases/fmea-c060-01.md), [FMEA-C066-01](cases/fmea-c066-01.md), [FMEA-C068-01](cases/fmea-c068-01.md), [FMEA-C069-01](cases/fmea-c069-01.md), [FMEA-C070-01](cases/fmea-c070-01.md), [FMEA-C071-01](cases/fmea-c071-01.md), [FMEA-C072-01](cases/fmea-c072-01.md), [FMEA-C072-02](cases/fmea-c072-02.md), [FMEA-C066-02](cases/fmea-c066-02.md).

Reconcile tests/proofs/replay with each failure property, actual assumptions,
source/profile and execution result. Preserve negative evidence. Record shared
equations, fixture generators, reference sensors and prior-answer exposure; do not
call matching outputs independent merely because two tools produced them.

Negative cases: deliberately stale artifact, excluded input domain, unexecuted
test, timeout/incomplete proof, hidden replay gap and a shared wrong oracle.
Expected result is an explicit gap or bounded claim, not a green summary. Before
new evidence is opened, retain a hypothesis/control snapshot; this does not erase
prior exposure. A genuinely independent discovery needs a fresh context and
controlled access, not a prompt telling the same analyst to forget. Existing
records remain usable informed inputs. No risk is closed by this analysis alone.
