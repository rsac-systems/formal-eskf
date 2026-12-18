# Shared controls and residual exposure

**Status:** Draft. The layer named in each entry owns the software response.
The linked action owners qualify its use. No residual risk has been accepted.

## Assessment boundary

The [portable baseline](scenarios/baseline.md#portable-requirement-approval)
at `8c2d44a0e19b3f20252c357abd047828af56ba6e` is the starting point for this
[informed update](safety-input-policy.md). The same reviewer had access to
prior analyses, implementations, test results and adverse observations.
The pre-existing [FHA effects](fha/README.md), [FMEA paths](fmea/README.md)
and [FTA predicates](fta/README.md) at that revision define the starting
hypotheses. Their original manifests and the control observations at
`98522994ee2290751a521ea2c5d69f30df3fdca3` remain historical.

For current use, apply the [changed control dispositions](scenarios/baseline.md#informed-control-changes-after-the-portable-approval)
to the original assessment. The later review at `5a9cbda` includes the changed
GNSS, gravity and publication paths with their outcomes visible. It reuses
failure hypotheses only. It does not renew earlier execution results.

The reference is a staged INS session with delayed fusion and current output.
Use direct 250 Hz, binary64, generated products and PX4 Matrix on the host
unless a check identifies another selection. Examine startup, operation,
loss, recovery and shutdown. PX4 is a reference consumer. Replay is an
assurance input. Neither supplies independent physical truth. AHRS callers
own their own source, history and service decisions.

The [FHA](fha/inputs.json), [FMEA](fmea/inputs.json) and [FTA](fta/inputs.json)
manifests contain 285 repository input references, counting repeated uses.
At the assessed revision, 138 match at the original path, 7 match after a
move, 19 differ only by approval status and 121 have other content changes.
The 11 local FMEA hypothesis snapshots remain separate historical inputs.
No matching hash establishes that a caller, physical premise or consumer
has remained valid. Use the approved R-INS-SESSION and SW-NAV contracts
for the current review. Earlier exclusions of pending versions apply only
to the original records.

| Change from the original inputs | Reuse boundary |
|---|---|
| Requirement approval and relocated files | Preserve the [inventory dispositions](scenarios/baseline.md#change-impact-review). Resolve moves by content. Compare changed callers and dependencies even when the local requirement is unchanged. |
| Current and delayed datum checks, rotation identity on reset | Recheck both endpoints and actual reset delivery. Earlier single-position and arithmetic checks cannot establish either composition. |
| Metadata, sensor selection and bias controls | Follow known clipping through the whole interval, and distinguish an estimate from authority to learn, publish or persist it. |
| PX4 stop, scheduling and deployment settings | Follow the selected host build and its dependencies. Check stopped service separately from storage lifetime. The SITL object allowance cannot establish board headroom. |
| Replay, test selectors and evidence tooling | Match input identity, profile, producer and observed property before reuse. Bind execution to committed inputs and the identified test changes. Keep the high-load scheduling failure visible even when isolated runs pass. |

The [case review](case-applicability.md) connects each retained failure to the
controls and limitations below. Each MC entry identifies an implemented
response within its stated scope, a check that can challenge it and the remaining
exposure. Test references locate individual assertions. Numbers such as
08.4 identify [PX4 test bindings](../../tests/integration/px4/design-cases.tsv) on the pinned
host integration. Use the [sensor challenges](#shared-sensor-inputs) and
[shared causes](#shared-causes) to check for dependent responses before
deciding [what remains open](#decisions-outside-the-controls).

## Arithmetic and time

### MC-01 · Checked correction

**Core** · [F-SOLVE](../spec/requirements/math/linalg/spd-solve.md)
and [E-CORRECT](../spec/requirements/core/correction.md) prevent a failed
solve from committing a correction. Challenge
[FMEA-C006-02](fmea/cases/fmea-c006-02.md)
with adjacent pivot cases and aliased destinations. Check unchanged outputs on
failure separately from error on a finite success
([solver cases](../../tests/unit/math/test_spd_solve.cpp), [TC-R-INS-DIAGNOSTICS-12](../../tests/runtime/session/test_diagnostics.cpp)).
[TC-R-NAV-PRECISION-05](../spec/verification/tests/runtime/navigation-precision.md#exact-controls-for-case-05)
also checks a correlated observation. Dropping its off-diagonal noise term can
change the velocity correction and posterior even with a positive pivot.
A rejected solve can withdraw service. A successful one does not bound
conditioning or guarantee a physically meaningful covariance.
[FMEA-A02](fmea/actions.md#fmea-a02) and [FHA-A06](fha/actions.md#fha-a06)
need caller-specific numerical and uncertainty budgets.

### MC-02 · Interval admission

**Runtime** · [R-IMU-ACCUMULATION](../spec/requirements/runtime/imu/accumulation.md)
and [E-PRED-AGGREGATE](../spec/requirements/core/aggregate-prediction.md)
separate raw samples from completed prediction intervals. For
[FMEA-C027-01](fmea/cases/fmea-c027-01.md), compare unequal periods, a partial
interval and an interruption against an external endpoint ledger
([accumulation cases](../../tests/runtime/session/test_accumulation.cpp), 07.2–07.4).
No extra main prediction should appear on a partial input. Agreement on time
does not validate high-dynamic motion or noise scaling.
[FMEA-A04](fmea/actions.md#fmea-a04) needs rate-specific physical evidence.

### MC-03 · Delayed selection

**Runtime** ·
[R-OBSERVATION-HISTORY](../spec/requirements/runtime/history/observation-history.md)
keeps source generations and knowledge times distinct. For
[FMEA-C026-01](fmea/cases/fmea-c026-01.md) and
[FMEA-C026-02](fmea/cases/fmea-c026-02.md), replace one source during backlog
and cross the eligibility boundary. Check retirement, unrelated pending inputs
and absence of future context against the supplied timeline
([history cases](../../tests/runtime/history/test_observation_history.cpp), 04.1–04.7).
After a queue drains, a stale arrival still constrains raw sample order.
Replaying that epoch under another device must neither switch receivers nor
defer the next eligible sample. Inspect the selected epoch as well as the
admission result. Correct ordering can still select the wrong physical epoch
if the clock is biased. [FMEA-A05](fmea/actions.md#fmea-a05) needs a synchronization budget.

### MC-04 · Fault containment

**Session** · [R-INS-SESSION](../spec/requirements/runtime/ins-session.md)
and [PX4-LIFE](../spec/requirements/integration/px4/lifecycle.md) distinguish
an individual failed operation from the entire callback.
Inject a later failure after a completed operation in
[FMEA-C028-02](fmea/cases/fmea-c028-02.md). Check retained commits, truthful
failure status, suppression of subsequent successful progress and restart
(17.2–17.4, 15.5). An already delivered attitude cannot be recalled.
[FMEA-A06](fmea/actions.md#fmea-a06) and [FHA-A04](fha/actions.md#fha-a04)
need the receiver's stale-data response and deadline.

## Sensor decisions

### MC-05 · Gravity admission

**Session** · The [gravity caller](../../include/formal_eskf/runtime/session/ins_session_attitude.hpp)
tracks known clipped axes separately from report availability under
[R-SENSOR-INPUT](../spec/requirements/runtime/sensor-input.md).
Mix a missing report and a clipped one in either order. Check that the session
vetoes the observation and preserves incomplete metadata ([FMEA-C043-01](fmea/cases/fmea-c043-01.md),
[TC-R-SENSOR-INPUT-21 through 23](../../tests/runtime/session/test_input_metadata.cpp)).
[FMEA-A01](fmea/actions.md#fmea-a01) resolves this software contract only.
Under [R-ACCELEROMETER-CONDITIONS](../spec/requirements/runtime/gravity/conditions.md),
rest can bypass the magnitude band. Eligible intervals still face the
[session gate](../spec/requirements/runtime/gravity/fusion.md#ins-session-gate).
An eligible sample can be rejected without advancing the correction count.
The [gravity caller](../spec/verification/proofs/ins-prediction.md#gravity-interval-caller)
checks forwarding under a summary. [Replay case 13](../spec/verification/replay-session-tests.md#cases)
exercises the actual gate and report on a known force pulse. Neither shows
that a smaller sustained force is distinguishable from tilt.
See [FHA-A03](fha/actions.md#fha-a03).

### MC-06 · Accelerometer bias permissions

**Session** ·
[R-INS-CONTINUITY](../spec/requirements/runtime/ins-continuity.md) restricts
learning by supported direction outside rest. Remove horizontal aid while
retaining height and vary attitude. Check which gain rows are inhibited and
that inhibition does not erase the estimate
([FMEA-C039-01](fmea/cases/fmea-c039-01.md),
[TC-R-INS-CONTINUITY-05](../../tests/runtime/session/test_continuity.cpp)).
A false rest report removes that extra restriction even with ZUPT disabled.
Clearing the report does not restore the previous estimate.
[FMEA-A09](fmea/actions.md#fmea-a09) owns the common input challenge.

### MC-07 · Stationary update

**Session** · [R-ZUPT](../spec/requirements/runtime/zero-velocity.md)
requires consecutive eligible delayed cycles and a strict success interval.
Active vertical velocity aiding together with aligned tilt blocks the update.
Challenge [FMEA-C044-01](fmea/cases/fmea-c044-01.md) with a gap, stale land
context and moving support. Check the delayed success clock and recovery
([stationary cases](../spec/verification/tests/runtime/zero-velocity.md), 11.4).
[TC-R-ZUPT-03](../spec/verification/tests/runtime/zero-velocity.md) checks
the correlated posterior across the [kernel and reset selections](../spec/verification/tests/profiles.md#cross-build-regression).
A fresh false assertion can still satisfy every condition. The rest producer's
release delay and the correction's residual effect remain under
[FHA-A03](fha/actions.md#fha-a03).

### MC-08 · GNSS admission and recovery

**Runtime** · [R-GNSS-QUALITY](../spec/requirements/runtime/gnss/quality.md),
[E-INNOV](../spec/requirements/core/innovation.md) and
[R-GNSS-FUSION](../spec/requirements/runtime/gnss/lifecycle.md) distinguish
current quality, innovation rejection and successful group progress.
For [FMEA-C045-01](fmea/cases/fmea-c045-01.md) and
[FMEA-C046-01](fmea/cases/fmea-c046-01.md), compare a poor fix, a step and
coherent drift. Inspect the selected sample and each group's correction,
rejection and reset separately (08.1–08.6). Qualification can remain latched
after a bad fix. Repeated rejection can lead to a reset to a displaced
observation. [FMEA-A09](fmea/actions.md#fmea-a09) needs independent truth.

### MC-09 · Magnetic rejection

**Runtime** · [R-MAGNETIC-FIELD](../spec/requirements/runtime/magnetic/field.md) and
[R-MAGNETOMETER-LIFECYCLE](../spec/requirements/runtime/magnetic/lifecycle.md)
can withhold correction while the source remains active. In
[FMEA-C056-01](fmea/cases/fmea-c056-01.md), compare a field-strength violation
with rotation at unchanged strength. Check correction progress, heading
availability and subsequent recovery separately (10.2–10.6, 05.5).
Attitude used to assess the field is itself estimated. A plausible wrong
heading and an unnecessary loss of heading both remain under
[FHA-A03](fha/actions.md#fha-a03).

### MC-10 · Height reference and pressure response

**Runtime** ·
[R-HEIGHT-AIDING](../spec/requirements/runtime/height-aiding.md) coordinates
warmup, bias and reference changes. The optional
[R-BARO-GROUND-EFFECT](../spec/requirements/runtime/barometer-ground-effect.md)
can alter the applied innovation after the raw gate. For
[FMEA-C053-01](fmea/cases/fmea-c053-01.md) and
[FMEA-C054-01](fmea/cases/fmea-c054-01.md), compare refused, expired and
mistimed requests, source changes and delayed reference return (09.1–09.5,
12.1–12.4). Check covariance even at zero applied residual. A response helpful
in hover can increase descent error. [FMEA-A10](fmea/actions.md#fmea-a10)
needs the installed pressure and flight envelope.

## Publication and ownership

### MC-11 · Capability separation

**Session** · [R-INS-CAPABILITIES](../spec/requirements/runtime/ins-capabilities.md)
distinguishes observation support from a bounded state or small covariance.
Challenge [FMEA-C035-01](fmea/cases/fmea-c035-01.md) with tilt-only startup,
loss of heading and partial recovery. Inspect each service separately
([staged cases](../../tests/runtime/session/test_staged.cpp), 05.2–05.5, 15.1).
The [PX4 binding](../../apps/px4/module/FormalEskfOutput.cpp) sets both local
vertical flags from height **or** vertical velocity. Neither wire flag alone
establishes independent speed support. [PX4.output_vertical_mapping](../../tests/integration/px4/ModuleTest.cpp)
exercises the pinned position controller's state ingestion for all four
combinations. It accepts both finite vertical states under either flag pair.
Use independent capabilities for demands requiring separate support.
[FMEA-A07](fmea/actions.md#fmea-a07) and [FHA-A02](fha/actions.md#fha-a02)
still require mode and mission qualification beyond controller input binding.

**Finite coordinates after withdrawal.** For
[FMEA-C034-01](fmea/cases/fmea-c034-01.md), a working map can still return
finite coordinates when either the delayed or the current speed is outside
the admitted range. [PX4.output_speed_domain](../../tests/integration/px4/ModuleTest.cpp)
varies one speed at a time after real startup, holding the GNSS fix and
frame constant. At 100 m/s and immediately below it, supported translation
reaches the position controller. One binary64 step above it, the position
and velocity inputs and odometry translation are NaN. Attitude remains
supported. Restoring the speed restores the inputs at the same sample epoch.

This challenges [false readiness](fha/cases/fha-c013-01.md) and
[unnecessary withdrawal](fha/cases/fha-c014-01.md) at the receiver input.
The [envelope check](../../tests/benchmark/README.md#geographic-and-model-sensitivity)
counts loss of coordinate mapping separately from loss of global service.
A withheld value alone establishes neither reliance on overstated support
([FTA-C008](fta/cases/fta-c008.md)) nor an outage past an allowed deadline
([FTA-C005](fta/cases/fta-c005.md)). The fixture supplies the speed fault
directly. It cannot establish maneuver likelihood, mode response or the
mission's physical margin.

**Datum withdrawal.** [PX4-OUT](../spec/requirements/integration/px4/publication.md#navigation-output-binding)
masks the current altitude even when the retained pair permits arithmetic.
[PX4.output_missing_datum](../../tests/integration/px4/ModuleTest.cpp)
checks age expiry and a 1,100 m displacement of each endpoint separately.
Either withdraws global `alt_valid` and sets `alt` to NaN. Supported relative
height and the fixed reference remain usable. Removing the pair also clears
the reference. Pinned EKF2 writes the
[altitude and flag separately](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/ekf2/EKF2.cpp#L1176-L1183)
and binds [local references to the origin](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/ekf2/EKF2.cpp#L1570-L1588).
Its [commander check](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/commander/HealthAndArmingChecks/checks/estimatorCheck.cpp#L695-L699)
requires both global flags. Withdrawal of altitude can therefore affect
global mode admission even when horizontal position remains available. The
[home receiver](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/commander/HomePosition.cpp#L123-L129)
can take the reference altitude when setting altitude alone. That branch does
not establish that it used the current aircraft altitude. Retain
[FMEA-C051-01](fmea/cases/fmea-c051-01.md) and
[FHA-C023-01](fha/cases/fha-c023-01.md) for this distinction.

### MC-12 · Frame and reset continuity

**Output owner** · [R-NAV-OUTPUT](../spec/requirements/runtime/navigation-output.md) and
[PX4-OUT](../spec/requirements/integration/px4/publication.md) separate
internal origin motion from observable resets. For
[FMEA-C030-01](fmea/cases/fmea-c030-01.md) and
[FMEA-C062-01](fmea/cases/fmea-c062-01.md), compare the physical point,
counter and composed delta against an external event ledger, including
failed preparation, wrap and missed delivery (14.1–14.6, 15.3–15.4).
A second genuine change can require a second count. In the earlier direct
250 Hz binary32
PX4 Matrix observation a velocity reset produced an extra attitude count.
[Reset accounting](../../include/formal_eskf/runtime/session/ins_session_steps.hpp)
now uses identity for equal or sign-opposite coefficients, avoiding the
multiplication residual. An explicit attitude reset still counts. Check
genuine rotation and lever-arm motion separately from this identity case.
[FMEA-A03](fmea/actions.md#fmea-a03), [FMEA-A11](fmea/actions.md#fmea-a11)
and [FHA-A05](fha/actions.md#fha-a05) require review of the affected profile,
consumer compensation and datum. Local zero is not ground contact.

### MC-13 · Diagnostic provenance

**Session and adapter** ·
[R-INS-DIAGNOSTICS](../spec/requirements/runtime/diagnostics.md) distinguishes
selection, rejection and successful progress. Follow a late outlier into the
next prediction and a repeated read. Check the original epoch and counters
([FMEA-C060-01](fmea/cases/fmea-c060-01.md),
[diagnostic cases](../../tests/runtime/session/test_diagnostics.cpp), 16.1–16.2).
The current output and delayed covariance do not share a physical epoch.
A report alone cannot prevent a receiver from acting on stale data.
[FHA-A07](fha/actions.md#fha-a07) and [FMEA-A11](fmea/actions.md#fmea-a11)
need receiver behavior, including partial topic delivery.

### MC-14 · Source and stability

**IMU and calibration owners** · [R-IMU-SOURCE](../spec/requirements/runtime/imu/source-change.md) and
[R-BIAS-STABILITY](../spec/requirements/runtime/imu/bias-stability.md)
separate estimate retention, learning and stability. Check the affected
sensor on replacement and takeoff, then inspect what the receiving calibration
service already holds ([FMEA-C037-01](fmea/cases/fmea-c037-01.md),
[FMEA-C040-01](fmea/cases/fmea-c040-01.md), 06.1–06.4, 16.3–16.4).
A stable wrong bias can pass. Clearing qualification need not recall a
candidate already retained by a consumer. [FMEA-A08](fmea/actions.md#fmea-a08)
needs device-specific evidence through persistence and restart.

### MC-15 · Lifecycle and response

**PX4 adapter** · [PX4-LIFE](../spec/requirements/integration/px4/lifecycle.md) governs stop
and ownership. Challenge [FMEA-C064-01](fmea/cases/fmea-c064-01.md) with a
pending callback, stop timeout and overlapping restart (18.1–18.5). Check
that no reader or callback retains access after destruction. The
[stop command](../../apps/px4/module/FormalEskf.cpp) retains the owner on
timeout. Restart then depends on actual cleanup. A timer sharing
the blocked queue may itself be late. [PX4-RT](../spec/requirements/integration/px4/real-time.md)
and [FMEA-A12](fmea/actions.md#fmea-a12) still need an independent time
observer, target loads, high-water marks and stale-service response.

**Availability remains challenged.** The
[host workload](../../tests/integration/px4/SchedulingTest.cpp) can lose
IMU input and latch `out_of_range` before migration. A later inability
to migrate a stopped session does not identify a frame calculation defect.
This failure occurred even with short measured durations for the paired
responses. Compare producer gaps, missed triggers, work-queue latency and
output receipt separately. A successful repeat cannot clear a failed
history or establish continuous delivery. The logger can drop records even
when the estimator keeps up. In an isolated challenge, pausing the IMU
producer for 120 ms after warmup made the fixed-period producer catch up
in a burst and reproduced the loss and fault. This is a sufficient trigger.
The original miss lacks the producer timing needed to establish its cause.
The [load fixture](../../tests/integration/px4/README.md#real-scheduling-and-dependency-checks)
now starts the logger before the first tick and measures publisher lateness
separately. A late publisher can still produce a burst.

The [I-18 tests](../spec/verification/px4-integration-tests.md#i-18--actual-scheduling-concurrency-and-bounded-dependency-use)
separate publisher gaps, writer response, delivery gaps and age at receipt.
A controlled stall retains an unchanged snapshot beyond sample expiry.
Coalescing the catch-up burst into one input then forces an IMU discontinuity.
I-15 exercises Commander's own timeout without a further estimator dispatch.
This leaves a window between sample expiry and consumer withdrawal. Do not
credit the shared backup or the host observer as an independent flight watchdog.
Require target-specific monitoring, response and fallback evidence for FMEA-A12.

### MC-16 · Effective profile

**Configuration owner** · [R-NAV-CONFIG](../spec/requirements/runtime/navigation-configuration.md)
and [PX4-CONFIG](../spec/requirements/integration/px4/configuration.md)
bind selections to the built module. Compare incompatible translation units,
reinstallation and invalid startup settings to the actual active profile
([FMEA-C066-02](fmea/cases/fmea-c066-02.md), 01.1–01.5).
An internally consistent but inappropriate sensor rate can still pass.
[FMEA-A13](fmea/actions.md#fmea-a13) requires the deployed binary, effective
settings and matching operating evidence.

### MC-17 · Evidence identity

**Verification owner** · The
[retention procedure](../guides/verification.md) supports
[PX4-VERIFY](../spec/requirements/integration/px4/acceptance.md) and
[C-NUMERICAL-ACCEPTANCE](../spec/requirements/common/numerical-acceptance.md).
Challenge [FMEA-C072-01](fmea/cases/fmea-c072-01.md) with an altered artifact,
stale selection or incomplete result. Refuse reuse when identity or coverage
does not match. Resolve each named test owner to an executable case.
For family-level delegation, review the applicable cases individually. [Benchmark identity checks](../spec/verification/navigation-benchmark.md#delayed-state-and-covariance)
must precede rounding so a fractional clock or session cannot match a
different record. Reassess old scores from retained inputs when the evaluator
changes. Correct hashes cannot detect a shared equation error or turn
a fused reference into independent truth.
[FMEA-A14](fmea/actions.md#fmea-a14) needs property and oracle review before
any release decision.

## Verification references

Follow a [case](case-applicability.md) to its control, then compare the actual
failure path with the named assertion and its assumptions. The test and the
[ESBMC entry](../../formal/agent-review/traceability-map.json) can exercise
different parts of a response. These are inspection points. Execution and
reuse require matching producer, profile and [evidence](../spec/verification/assurance.md).
See the [proof boundaries](../spec/verification/proofs/README.md) for exact
mathematics, source models and unproved caller or platform behavior.

| MC | Contract | Test anchor | Source harness | What to check and where the claim stops |
|---|---|---|---|---|
| [01](#mc-01--checked-correction) | [F-SOLVE](../spec/requirements/math/linalg/spd-solve.md) | [TC-F-SOLVE-CONDITIONING](../../tests/unit/math/test_spd_solve.cpp) | [verify_solve_orchestration](../../formal/cpp/esbmc/solve_flow.cpp) | Stored pivots and commit on success. Exact Cholesky needs a positive definite matrix. Bounds for an ill-conditioned solve remain separate. |
| [02](#mc-02--interval-admission) | [R-IMU-ACCUMULATION](../spec/requirements/runtime/imu/accumulation.md) | [TC-R-IMU-ACCUMULATION-05](../../tests/runtime/session/test_accumulation.cpp) | [verify_session_aggregate_cursor](../../formal/cpp/esbmc/session/aggregate_cursor.cpp) | Match each completed interval to raw endpoints. No credit for the truth of held motion. |
| [03](#mc-03--delayed-selection) | [R-OBSERVATION-HISTORY](../spec/requirements/runtime/history/observation-history.md) | [TC-R-OBSERVATION-HISTORY-01](../../tests/runtime/history/test_observation_history.cpp) | [verify_session_selection_routing](../../formal/cpp/esbmc/session/selection_routing.cpp) | Select eligible generations and known context. The source supplies the clock. |
| [04](#mc-04--fault-containment) | [R-INS-SESSION](../spec/requirements/runtime/ins-session.md) | [TC-R-INS-SESSION-01](../../tests/runtime/session/test_session.cpp) | [verify_session_completion_protocol](../../formal/cpp/esbmc/session/fusion_protocol.cpp) | Check completion order and failure status under child contracts. Earlier successful writes can remain. |
| [05](#mc-05--gravity-admission) | [R-ACCELEROMETER-CONDITIONS](../spec/requirements/runtime/gravity/conditions.md) | [TC-R-SENSOR-INPUT-23](../../tests/runtime/session/test_input_metadata.cpp) | [verify_accelerometer_conditions](../../formal/cpp/esbmc/accelerometer_runtime.cpp) | Check gravity admission. The mixed-report test also exercises upstream mask composition outside that leaf. |
| [06](#mc-06--accelerometer-bias-permissions) | [R-INS-CONTINUITY](../spec/requirements/runtime/ins-continuity.md) | [TC-R-INS-CONTINUITY-05](../../tests/runtime/session/test_continuity.cpp) | [verify_session_bias_permissions](../../formal/cpp/esbmc/session/bias_permissions.cpp) | Restrict unsupported directions. Whether the rest flag is physically correct is external. |
| [07](#mc-07--stationary-update) | [R-ZUPT](../spec/requirements/runtime/zero-velocity.md) | [TC-R-ZUPT-01](../../tests/runtime/session/test_zero_velocity.cpp) | [verify_zero_velocity](../../formal/cpp/esbmc/zero_velocity.cpp) | Check eligibility and success timing. A fresh but false rest input can pass. |
| [08](#mc-08--gnss-admission-and-recovery) | [R-GNSS-FUSION](../spec/requirements/runtime/gnss/lifecycle.md) | [TC-R-GNSS-FUSION-02](../../tests/runtime/gnss/test_lifecycle.cpp) | [verify_gnss_lifecycle_fusion](../../formal/cpp/esbmc/gnss_lifecycle.cpp) | Separate permission and group progress. Actual receiver integrity is outside feedback. |
| [09](#mc-09--magnetic-rejection) | [R-MAGNETOMETER-LIFECYCLE](../spec/requirements/runtime/magnetic/lifecycle.md) | [TC-R-MAGNETOMETER-LIFECYCLE-08](../../tests/runtime/magnetic/test_lifecycle.cpp) | [verify_mag_lifecycle_update](../../formal/cpp/esbmc/magnetometer_lifecycle.cpp) | Requalify the source. Field direction and calibration need independent checks. |
| [10](#mc-10--height-reference-and-pressure-response) | [R-HEIGHT-AIDING](../spec/requirements/runtime/height-aiding.md) | [TC-R-BARO-GROUND-EFFECT-13](../../tests/runtime/session/test_ground_effect.cpp) | [verify_session_height_update](../../formal/cpp/esbmc/session/height_update.cpp) | Observe gate order and transaction outcome. A successful commit cannot certify the pressure model. |
| [11](#mc-11--capability-separation) | [R-INS-CAPABILITIES](../spec/requirements/runtime/ins-capabilities.md) | [TC-R-NAV-OUTPUT-01](../../tests/runtime/session/test_navigation_output.cpp) | [verify_session_capabilities](../../formal/cpp/esbmc/session/capabilities.cpp) | Check delayed and current datum eligibility and the other capabilities under supplied frame decisions. No subscriber is modeled. |
| [12](#mc-12--frame-and-reset-continuity) | [R-NAV-OUTPUT](../spec/requirements/runtime/navigation-output.md) | [TC-R-NAV-OUTPUT-02](../../tests/runtime/session/test_navigation_output.cpp) | [verify_session_reset_report](../../formal/cpp/esbmc/session/reset_report.cpp) | Separate requested and incidental changes. The report model cannot guarantee exactly-once consumption. |
| [13](#mc-13--diagnostic-provenance) | [R-INS-DIAGNOSTICS](../spec/requirements/runtime/diagnostics.md) | [TC-R-INS-DIAGNOSTICS-18](../../tests/runtime/session/test_diagnostics.cpp) | [verify_session_reporting_snapshot](../../formal/cpp/esbmc/session/diagnostic_snapshot.cpp) | Check readout and retained provenance. Truth depends on producer updates and the receiver. |
| [14](#mc-14--source-and-stability) | [R-BIAS-STABILITY](../spec/requirements/runtime/imu/bias-stability.md) | [TC-R-BIAS-STABILITY-03](../../tests/runtime/session/test_bias_stability.cpp) | [verify_session_bias_stability](../../formal/cpp/esbmc/session/bias_stability.cpp) | Qualify at the correct completion. No persistence or physical accuracy claim. |
| [15](#mc-15--lifecycle-and-response) | [PX4-LIFE](../spec/requirements/integration/px4/lifecycle.md) | [18.3](../../tests/integration/px4/design-cases.tsv) | None for this response | Exercise timeout while work is pending. No portable proof of actual scheduler progress or target lifetime. |
| [16](#mc-16--effective-profile) | [R-NAV-CONFIG](../spec/requirements/runtime/navigation-configuration.md) | [TC-R-NAV-CONFIG-04](../../tests/runtime/session/test_navigation_configuration.cpp) | [verify_session_timing_formulas](../../formal/cpp/esbmc/session/timing_formulas.cpp) | Check effective settings and timing arithmetic. Compare translation units and the delivered package separately. |
| [17](#mc-17--evidence-identity) | [C-NUMERICAL-ACCEPTANCE](../spec/requirements/common/numerical-acceptance.md) | [test_partial_review_cannot_be_promoted](../../tests/tools/test_release_evidence.py) | None for this response | Refuse promotion of incomplete evidence. No estimator proof can qualify its own evaluator or validate the physical oracle. |

## Response checks

The assessment uses the [test anchors](#verification-references) for local
behavior on the pinned host. Native checks use Clang 14 Release on Eigen
and PX4 Matrix. The default PX4 module and scheduler run under the installed
host profile. Sensor experiments use GCC 11 and the PX4 Matrix session.
The control assessments are limited to exercised paths. The following distinctions govern reuse across cases. A check
on one side of a boundary cannot establish the other side.

| Controls | Containment observed on the host | Remaining way to lose or misuse service |
|---|---|---|
| MC-01, 04 | Solver refusal preserves the immediate destination. A later session failure prevents further valid progress. | Inspect earlier successful writes and the last sample retained by the receiver. Repeating stale data can defeat containment. |
| MC-02, 03 | Partial accumulation and ineligible observation time do not create an extra main prediction or make future context current. | A synchronized but wrong source clock can pass both checks. An expired sample may also remove real aiding. |
| MC-05, 06, 07 | Known clipping can veto gravity despite incomplete metadata. Breaking rest stops new stationary updates. | A fresh false assertion can still change learning and attitude. Release cannot undo earlier corrections. |
| MC-08, 09 | A poor fix or bad field can block new use without erasing all history. | Smooth correlated faults can be accepted. Conversely, a large recoverable step can cause prolonged refusal followed by reset. |
| MC-10, 11 | Deadzone logic cannot release a raw gate rejection. Out-of-range datum support can be withdrawn separately from local height. | Accepted pressure can still be wrong. Verify the payload and reference fields as well as the availability flag. |
| MC-12, 13 | Identity, explicit sign flip, true rotation, wrap and repeated reads exercise distinct changes. | Partial topic delivery can lose or repeat compensation. Receiver state and publication epochs matter. |
| MC-14 | Source replacement or interruption can invalidate qualification while unaffected sensor history survives. | A previously retained candidate may still be used. Inspect the actual persistence boundary. |
| MC-15 | A timed-out stop retains the live owner and denies an overlapping start. | Ownership protection can delay recovery. The host load failure remains adverse evidence. |
| MC-16, 17 | Inconsistent settings, substituted artifacts and incomplete evidence can be rejected. | Correctly packaged but inappropriate models and mutually dependent oracles can still agree. |

## Shared sensor inputs

These dependencies were observed with synthetic inputs to the direct 250 Hz
binary64 session using PX4 Matrix and generated products. Their significance
depends on the mission and actual receiver. Preserve the following contrasts
when qualifying the sensors. The illustrative values below are from the
[assessment profile](#assessment-boundary), with motion truth defined by
the synthetic trajectory. They establish possible software responses,
not physical limits, frequencies, release evidence or acceptable errors.

- **False rest.** The pinned [PX4 land detector](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/land_detector/LandDetector.cpp#L149-L179)
  reports rest only when it also reports landed. During motion without GNSS,
  compare a false landing alone with the same landing plus false rest.
  With ZUPT enabled in straight motion, two seconds of false rest during a 16 s GNSS
  interruption produced five updates while velocity was unavailable.
  Peak horizontal velocity error while available reached 0.94 m/s
  versus 0.08 m/s with false landing alone. With ZUPT disabled, the extra rest
  signal still changed velocity through [bias permissions](#mc-06--accelerometer-bias-permissions)
  in straight motion and also through [gravity admission](#mc-05--gravity-admission)
  in a turn. The peak change from landing alone in the turn was 0.52 m/s.
  These are injected inputs at the session boundary. They do not
  show that the detector itself will generate the fault.
  In [FTA-C003](fta/cases/fta-c003.md), distinguish the enabled update
  (`NAV-REST`) from these effects of other corrections (`NAV-PROP`).
  Disabling ZUPT removes only the former path. [TC-R-FAULT-01](../spec/verification/tests/runtime/sensor-faults.md)
  exercises release and reacquisition and separates the three downstream effects.
- **Shared GNSS error.** Compare a poor fix, a sudden offset and a gradual
  displacement with consistent velocity. The poor fix prevented current use
  despite retained qualification. The step caused innovation rejections and a
  subsequent reset. The gradual error passed both checks while position remained
  available, with either a physical receiver ID or a logical stream.
  In the straight case, a smooth 6 m displacement over 30 s with matching
  velocity produced 300 accepted position corrections and a 5.96 m peak
  available position error. The step input produced 140 rejections and
  one reset in that window. Position and velocity from that receiver
  cannot independently validate one another. [TC-R-FAULT-02](../spec/verification/tests/runtime/sensor-faults.md)
  checks both gates against stationary truth.
  Establishing `NAV-GNSS` requires an error limit. Establishing the top event
  also requires actual use of the affected component.
- **Rotated field.** Doubling field strength blocked the affected observations.
  Rotating the horizontal component at unchanged strength and inclination
  allowed corrections to continue while the available heading diverged from
  truth. In straight motion with GNSS, all 2,500 affected field samples
  were corrected during the 30° rotation challenge. Peak available heading
  error reached 33.04°. At twice the strength, none of the affected samples
  was corrected. Count by selected sample, since older corrections can
  finish inside the disturbance window. For `HEAD-FIELD` in [FTA-C002](fta/cases/fta-c002.md), compare against
  a heading reference independent of the field under test.
  [TC-R-FAULT-03](../spec/verification/tests/runtime/sensor-faults.md) uses
  stationary North as truth. Consistency can remain latched during hover.
  Observability reports excitation, and availability reports service support.
  None supplies a second heading reference. [T-60](../roadmap.md#t-60) tracks
  independent observations.
- **Lateral acceleration before gating.** During a GNSS interruption, a level trajectory
  with horizontal acceleration produced a larger tilt error with gravity
  correction enabled than with it disabled. With 6 m/s² peak lateral
  acceleration the corresponding peaks were 2.57° and below 0.001°.
  Tilt stayed available. For
  `ATT-GRAV` in [FTA-C001](fta/cases/fta-c001.md), check attitude against
  independent motion truth. A plausible force magnitude alone cannot
  establish alignment with gravity.
  [TC-R-FAULT-04](../spec/verification/tests/runtime/sensor-faults.md) checks
  the gated path under separate level and tilt-error controls. Assess peak,
  residual error after motion and rejection of genuine tilt information.
  The same IMU feeds both prediction and correction.

### Paired heights and pressure

For [FMEA-C051-01](fmea/cases/fmea-c051-01.md), separate the mandatory
packet checks from fusion quality. With optional checks disabled,
[TC-R-GNSS-CONTROL-02](../../tests/runtime/session/test_gnss_controls.cpp)
challenges six mandatory faults. A rejected packet must preserve both the
separation and the epoch of the last complete pair. A fresh complete pair
must advance that epoch. Under [R-GNSS-CONTROL](../spec/requirements/runtime/gnss/control.md)
an independently screened pair can update the datum even if ordinary aiding is refused.
Pinned [EKF2](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/ekf2/EKF2.cpp#L2407-L2464)
also filters the separation without waiting for a successful correction.
Its input checks differ from the [session's checks](../../include/formal_eskf/runtime/session/ins_session_navigation.hpp).

The following table preserves the pre-screening counterexample at
`9929db2`. The current [pair screen](../spec/profiles/gnss-controls.md#datum-admission)
rejects these raw steps before smoothing. This does not establish the accuracy
of a plausible initial separation or prevent gradual common drift.
[Replay case 12](../spec/verification/replay-session-tests.md#cases) separates
height refusal from GNSS quality loss. Moving both heights by the same amount
preserves their difference. Require an independent altitude reference before
crediting detection of that fault.

On a synthetic straight trajectory, add 6 m to the receiver's MSL field
for 100 consecutive 10 Hz fixes. Leave ellipsoid height and all other
inputs identical to the control run for that row. Count corrections between
selection of the first and last affected fix, inclusive. Compare local Down
at the body point only when both runs report local height and MSL available.

| Fix and reported vertical accuracy | Pressure | GNSS height corrections | Change in filtered separation at fix 100 | Peak Down difference |
|---|---|---:|---:|---:|
| 2D, 1 m | On | 0 | 0 m | 0 m |
| 3D, 1 m | On | 84 | −3.78 m | 6.10 m |
| 3D, 99 m | On | 0 | −3.78 m | 1.09 m |
| 3D, 99 m | Off | 0 | −3.78 m | 2.32 m |

The [datum recurrence](../spec/requirements/runtime/height-datum.md)
predicts a separation change of −6 × (1 − (10 / 10.1)¹⁰⁰) m for 100 admitted
pairs. After 100 clean pairs, 1.40 m of that change remains. The separation
is only one term in the [output conversion](../../include/formal_eskf/runtime/session/ins_session_frames.hpp).
With pressure the two 99 m runs retained both services throughout the selected
interval. Without pressure they lost availability partway through it, so
the peaks cover different durations. These values cannot rank the sensors.
The injected inconsistency challenges a receiver premise. Verify the pair
independently before crediting a fallback that shares this reference.

### Acquisition versus arrival

In [FTA-C006](fta/cases/fta-c006.md), a single timestamp error can affect
both the freshness check and selection for fusion. Delay the entire GNSS
stream, leaving IMU time correct. For each delay, compare identical reports
delivered at identical times. Change only the reported sample time from
acquisition to arrival. Use prescribed straight motion at 20 m/s to check
the current output over ten seconds of steady travel.

- At 100 ms delay, both runs corrected all 100 corresponding positions.
  With acquisition time the peak horizontal error stayed below 1 mm.
  With arrival time it reached 2.01 m, consistent with 2 m of travel.
- At 200 ms, truthful timestamps failed the
  [profile's 150 ms arrival limit](../../apps/px4/module/DeploymentProfile.hpp).
  No horizontal position became available. Substituting arrival time
  led to 100 corrections in the same comparison window, with a 4.02 m
  peak horizontal error while available.

[TC-R-FAULT-05](../spec/verification/tests/runtime/sensor-faults.md) repeats
the comparison after a qualified stationary start. In this variant a 200 ms
truthful delay withdraws existing position aiding. The injected speed and
delays are test points, not allowed synchronization errors.

The fault was injected at the session input. The [PX4 adapter](../../apps/px4/module/FormalEskf.cpp)
uses `timestamp_sample` with zero residual GNSS delay. Pinned EKF2 uses
`timestamp` with its own [delay treatment](../spec/requirements/integration/px4/status.md#evidence-fields-and-time).
Neither field name establishes physical acquisition time. Check the
[producer clock mapping](../roadmap.md#t-10) and allowable skew before
judging `TIME-COMMON`. The selection record and its diagnostic share a clock.

## Shared causes

Read these dependencies alongside the [fault trees](fta/README.md) and the
[case review](case-applicability.md). The same physical event can enter
several trees. No probability, independent monitor or independent fallback
is credited. A containment check requires the same affected sample, frame,
consumer and response interval as the failure.

| Shared producer and affected controls | What can fail together | Evidence still needed for separation |
|---|---|---|
| IMU increments, clipping report and rest context · MC-02, 05–07, 14 | The predictor and delayed filter integrate the same motion. False rest can influence gravity, learning and stationary correction together. `ATT-GRAV` and `NAV-REST` can share an onset. | Compare with independent motion and contact truth through loss and return. Check the retained error after the indication clears. |
| GNSS receiver, geographic reference and field model · MC-08–10 | A displaced fix can affect navigation, the position used to request a magnetic model and a height reference. Field magnitude alone cannot detect a rotated field. | Check model inputs against independent location and direction. Separate `HEAD-REF` from a local `HEAD-FIELD` disturbance. |
| Height coordinator, paired datum and learned offsets · MC-08, 10–12 | Pressure and GNSS share a vertical state. A wrong available height can contribute to `VERT-GNSS` or `VERT-PRESS`. Loss of MSL alone does not establish `HEIGHT-COMMON-LOST`. | For `HEIGHT-DUAL`, show that either route can actually support the demanded service. Check both at the same outage deadline. Separate shared loss from two source losses. |
| Sample clock, delay settings and output time · MC-02–04, 13 | Selection, propagation and status can agree on the wrong epoch. `TIME-COMMON` requires both a real error and its acceptance. | Use an acquisition and receiver clock outside the suspect time base. Compare age on arrival and on use, including backlog and restart. |
| Frame, lever arm, history and reset record · MC-04, 11–13 | The state, delta and consumer setpoint can all follow a wrong frame. A partial delivery can also break compensation for a correct reset. | Check the physical point and command against independent landmarks. Separate a wrong delta from `RESET-RECEIVER` by recording what arrived and what was applied. |
| Posterior, regularization and capability report · MC-01, 06, 11, 13 | The same `REG-AS-AID` error can drive both confidence and readiness. Agreement between diagnostics and the originating flags adds no independent evidence. | Trace real support to the operation admitted by the consumer. Check `USE-CONFIDENCE` and `USE-READY` separately against the actual decision. |
| Device identity, calibration generation and persistence · MC-03, 14 | A receiver can retain an old candidate after local qualification clears. `CAL-RETAINED` needs `CAL-ADOPT` for the same candidate. | Compare generation, stored value and first use after restart against an independent device reference. |
| Writer, queue, backup wakeup and host workload · MC-04, 15, 16 | One stall can suppress output, delay expiry and prevent recovery. Loss at a receiver does not identify `RT-BLOCK` or `RT-INTERFERENCE` by itself. | Observe delivery and fallback outside that queue. Separate producer gaps from response time. Board resource, power and transport independence remain unverified. |
| Profile, model, generator and comparison oracle · MC-01, 16, 17 | Dense and generated products can share a formulation error. A test and a proof can share an incomplete premise. | Independently derive the property and qualify the artifact and inputs. `ASSURE-ORACLE` needs reliance through `ASSURE-ACCEPT` for the assurance event. |

## Decisions outside the controls

Use one evidence package per shared question. Keep the linked owners and
individual closure criteria. The rows allocate the open actions once each.
A result can support multiple decisions only when the consumer, phase, input
and profile match. A negative result remains part of the package. No row
authorizes a release or assigns a severity.

| Shared question | Actions | What would close it |
|---|---|---|
| What service is required? | [FHA-A01](fha/actions.md#fha-a01) [FTA-A01](fta/actions.md#fta-a01) [FMEA-A13](fmea/actions.md#fmea-a13) | Bind the actual binary and enabled features to a named receiver, operating phase and demanded component. Review each applicable effect and top event against justified error, outage and response limits. Record exclusions explicitly. |
| What may continue? | [FHA-A02](fha/actions.md#fha-a02) [FMEA-A07](fmea/actions.md#fmea-a07) | Exercise each permitted mode before qualification, during loss and after restoration. Show that regularization cannot authorize use and healthy partial service is retained. Check actual interpretation of both local vertical flags. |
| Which measurements are credible? | [FHA-A03](fha/actions.md#fha-a03) [FMEA-A04](fmea/actions.md#fmea-a04) [FMEA-A09](fmea/actions.md#fmea-a09) [FMEA-A10](fmea/actions.md#fmea-a10) | Compare admitted and refused inputs to independent motion, field and pressure truth at the selected rates. Bound missed faults, false refusals and retained effects through recovery, including enabled ground effect and shared rest. |
| Which point and reference is controlled? | [FHA-A05](fha/actions.md#fha-a05) [FMEA-A03](fmea/actions.md#fmea-a03) [FMEA-A11](fmea/actions.md#fmea-a11) | Check independent landmarks and rotating offsets through attachment, datum loss, rebase and reset. Observe the real setpoint through wrap, missed publication and restart. Require separate terrain information for clearance claims. |
| How much confidence is warranted? | [FHA-A06](fha/actions.md#fha-a06) [FMEA-A02](fmea/actions.md#fmea-a02) | Set per-profile conditioning, approximation and uncertainty budgets. Check stored-input error, failure preservation, uncertainty consistency and decisions on either side of each limit. Qualify the delayed variance proxy for its actual use. |
| Who consumes a report? | [FHA-A07](fha/actions.md#fha-a07) [FMEA-A08](fmea/actions.md#fmea-a08) | Trace delayed health and bias reports to the selected operator or writer. Check stale, wrong-device and revoked candidates through recording, adoption and restart. Require a response limit and independent sensor reference. |
| Can service arrive in time? | [FHA-A04](fha/actions.md#fha-a04) [FMEA-A05](fmea/actions.md#fmea-a05) [FMEA-A06](fmea/actions.md#fmea-a06) [FMEA-A12](fmea/actions.md#fmea-a12) [FTA-A03](fta/actions.md#fta-a03) | From a separate clock, reconstruct acquisition, selection, partial commits, publication and use. Bound actual target work, interference, memory and fallback delay under stalls, stop and recovery. Check overlapping intervals for timed conjunctions. |
| What fails together? | [FHA-A08](fha/actions.md#fha-a08) [FTA-A04](fta/actions.md#fta-a04) | Identify the shared producer for each claimed monitor and fallback. Demonstrate surviving detection and timely response under one common disturbance, or remove independence credit and reassess the combined consequence. |
| What does the evidence establish? | [FMEA-A14](fmea/actions.md#fmea-a14) [FTA-A02](fta/actions.md#fta-a02) | For each applicable minimal set, retain an admissible propagation witness or justified exclusion. Compare containment with escape. Verify property, artifact, tool, domain and oracle independence. Mark any missing support explicitly. |

Start with the service definition. Use the resulting profile and budgets
across all other rows. The last row checks the combined argument, including
failures and exclusions. A consumer that never receives a sample can suffer
loss of service without satisfying a wrong-use predicate.

[FMEA-A01](fmea/actions.md#fmea-a01) remains resolved only for the clipping
contract and software composition. The credibility of force measurements
and the response to misleading sensor reports stay in the sensor assessment.
