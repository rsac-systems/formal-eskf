# FHA decisions and follow-up

All actions below are **Open** and belong to the [Draft assessment](README.md).
Owners are responsible roles, not assigned individuals or risk acceptors. These
are proposed acceptance decisions; they do not change requirements or authorize
implementation. Case links identify the concrete perturbations and consequences.

Reuse adequate tests and the existing FMEA actions before creating new work. A
closure record needs the approved context, requirement/consumer allocation and
applicable evidence identity. A source link or a passing arithmetic test alone
does not demonstrate a vehicle response. No action below has credited execution.

## FHA-A01

**Decision:** Define mission and consumer acceptance boundaries.
**Owner:** Vehicle/application integrator with the project requirement owner.

For every case, identify the actual receiving function, required service, phase,
vehicle/environment and remaining services. Set the admissible physical error,
outage, data age or transient for that use. Specify who detects and responds,
including no response, delay and wrong response; do not assume a pilot or second
estimator will intervene. Ground refusal and airborne withdrawal need different
consequences. Only then propose a severity class with an identified reviewing
authority. The generic library cannot supply one universal aircraft classification.

**Closure:** Reviewed deployment context and functional effect/response rationale
for every applicable case; justified acceptance bounds and matched consumer
evidence. Record excluded uses explicitly. Until then all case severities remain
Unassessed and residual exposure is unaccepted.

**Cases:** All 34 cases in the [assessment index](README.md#cases).

## FHA-A02

**Decision:** Qualify partial-service and mode admission semantics.
**Owner:** Runtime capability and platform-consumer owners.

Resolve the actual consumer use of attitude/relative yaw, referenced heading,
horizontal position/velocity, height, vertical velocity and global components.
In particular, qualify the PX4 local z/vz compatibility OR without interpreting
it as independent velocity convergence. Preserve useful service when unrelated
prerequisites disappear; true common faults still require the specified withdrawal.

**Closure:** Mode-by-capability consumer tests with unavailable, premature,
recovered and unnecessarily withheld service; explicit interpretation of the wire
flags and numerical-regularization provenance. Reuse
[FMEA-A07](../fmea/actions.md#fmea-a07) and
[FMEA-A11](../fmea/actions.md#fmea-a11); do not create a second capability policy.

**Cases:** [FHA-C003-01](cases/fha-c003-01.md), [FHA-C005-01](cases/fha-c005-01.md), [FHA-C005-02](cases/fha-c005-02.md), [FHA-C008-02](cases/fha-c008-02.md), [FHA-C009-01](cases/fha-c009-01.md), [FHA-C013-01](cases/fha-c013-01.md), [FHA-C014-01](cases/fha-c014-01.md), [FHA-C017-01](cases/fha-c017-01.md), [FHA-C017-02](cases/fha-c017-02.md), [FHA-C019-01](cases/fha-c019-01.md), [FHA-C022-01](cases/fha-c022-01.md), [FHA-C023-01](cases/fha-c023-01.md).

## FHA-A03

**Decision:** Establish the physical envelope in which aiding is credible.
**Owner:** Estimation/sensor qualification owner and application integrator.

Qualify startup motion, sustained acceleration, IMU bias, magnetic disturbance,
pressure/datum behavior and externally supplied rest/land facts. Include finite
wrong observations that pass numerical and innovation checks. Preserve shared
IMU/GNSS/reference dependencies and false-rejection effects. A norm, small P or
stable bias cannot independently establish physical truth.

**Closure:** Independently specified motion/measurement truth and agreed physical
error/response bounds for the admitted envelope, with retained adverse cases.
Use the reviewed unknown-clipping resolution and scoped software evidence in
[FMEA-A01](../fmea/actions.md#fmea-a01). Physical sensor/model qualification and
the other cases in this action remain open.
Reuse model, correlated-input and pressure work in
[FMEA-A04](../fmea/actions.md#fmea-a04),
[FMEA-A09](../fmea/actions.md#fmea-a09) and
[FMEA-A10](../fmea/actions.md#fmea-a10).

**Cases:** [FHA-C002-01](cases/fha-c002-01.md), [FHA-C002-02](cases/fha-c002-02.md), [FHA-C004-01](cases/fha-c004-01.md), [FHA-C006-01](cases/fha-c006-01.md), [FHA-C007-01](cases/fha-c007-01.md), [FHA-C007-02](cases/fha-c007-02.md), [FHA-C008-01](cases/fha-c008-01.md), [FHA-C009-01](cases/fha-c009-01.md), [FHA-C012-01](cases/fha-c012-01.md), [FHA-C019-01](cases/fha-c019-01.md).

## FHA-A04

**Decision:** Allocate end-to-end freshness and resource response.
**Owner:** Target deployment/scheduling and control-consumer owners.

Bound acquisition-to-consumer age, cross-topic skew, queue delay, due work and
shared-resource interference for the actual board/profile. Include terminal
faults and stalled queues; a timeout callback on the blocked queue is not an
independent watchdog. Establish the receiving system's age observation and
fallback rather than crediting the producer's loss flag alone.

**Closure:** Approved deadlines/load/stack limits, target response evidence and
consumer behavior for delayed, stopped and falsely refreshed outputs. Other
co-resident services must retain their own budgets. Reuse
[FMEA-A05](../fmea/actions.md#fmea-a05) and
[FMEA-A12](../fmea/actions.md#fmea-a12); host speed or a timing percentile is not
a hard real-time bound.

**Cases:** [FHA-C001-01](cases/fha-c001-01.md), [FHA-C010-01](cases/fha-c010-01.md), [FHA-C010-02](cases/fha-c010-02.md), [FHA-C015-01](cases/fha-c015-01.md), [FHA-C015-02](cases/fha-c015-02.md), [FHA-C017-02](cases/fha-c017-02.md), [FHA-C018-01](cases/fha-c018-01.md).

## FHA-A05

**Decision:** Qualify physical reference, reset and global/terrain interpretation.
**Owner:** Frame/output, adapter and navigation/landing-consumer owners.

Follow the actual physical point, axes, sample epoch, global datum and reset
protocol through the receiving function. Specify admitted missed-message and
counter-wrap behavior. Distinguish a representation-only migration from a real
estimate correction. Assign terrain/contact decisions externally; local/MSL zero
is not ground level. Bound the fixed publication map independently of working
origin migration.

**Closure:** Independent landmarks/rigid-body trajectories and actual consumer
setpoint/reset tests, including unavailable datum, projection limits and different
destination terrain. Reuse [FMEA-A03](../fmea/actions.md#fmea-a03),
[FMEA-A06](../fmea/actions.md#fmea-a06) and
[FMEA-A11](../fmea/actions.md#fmea-a11). A round trip using one formula is not
the independent physical oracle.

**Cases:** [FHA-C006-01](cases/fha-c006-01.md), [FHA-C007-01](cases/fha-c007-01.md), [FHA-C008-02](cases/fha-c008-02.md), [FHA-C010-02](cases/fha-c010-02.md), [FHA-C011-01](cases/fha-c011-01.md), [FHA-C011-02](cases/fha-c011-02.md), [FHA-C018-01](cases/fha-c018-01.md), [FHA-C021-01](cases/fha-c021-01.md), [FHA-C023-01](cases/fha-c023-01.md).

## FHA-A06

**Decision:** Bound uses of uncertainty and numerical intervention.
**Owner:** Estimation/numerical and uncertainty-consumer owners.

Separate model-conditional P, regularization/recovery provenance and physical
error. Identify each use of delayed IMU-point proxies in current body/global
outputs; the wire format does not supply a new covariance epoch or installation
uncertainty. Assess correlated updates and zero applied residuals that still
change covariance. Do not shrink P or change recovery rules to gain readiness.

**Closure:** Approved approximation/error-consistency budgets and consumer
false-acceptance/false-rejection evidence for the intended profile, including
observed-subspace recovery. Reuse [FMEA-A02](../fmea/actions.md#fmea-a02),
[FMEA-A07](../fmea/actions.md#fmea-a07),
[FMEA-A09](../fmea/actions.md#fmea-a09) and
[FMEA-A11](../fmea/actions.md#fmea-a11).

**Cases:** [FHA-C008-01](cases/fha-c008-01.md), [FHA-C012-01](cases/fha-c012-01.md), [FHA-C012-02](cases/fha-c012-02.md).

## FHA-A07

**Decision:** Follow diagnostic and calibration decisions to their real owners.
**Owner:** Diagnostic/output, platform-calibration and operator-interface owners.

Identify fields that actually drive automatic or human decisions; display-only
loss has different consequences. Preserve unevaluated, inactive, rejected and
fault meanings and original evidence age. Follow bias candidates through external
retention and optional persistence: clearing a stability flag does not necessarily
revoke a retained candidate. The library itself writes no calibration.

**Closure:** Pinned consumer/procedure behavior with stale/false-pass/false-fault
and source-change cases; justified response times, identity checks and persistence
recovery where used. Reuse [FMEA-A08](../fmea/actions.md#fmea-a08) and
[FMEA-A11](../fmea/actions.md#fmea-a11). No human response is credited merely from
an available log message.

**Cases:** [FHA-C016-01](cases/fha-c016-01.md), [FHA-C016-02](cases/fha-c016-02.md), [FHA-C020-01](cases/fha-c020-01.md).

## FHA-A08

**Decision:** Analyze shared causes and combined functional effects.
**Owner:** System safety/architecture owner and application integrator.

Identify common state, clock, frame, receiver, IMU, calibration, configuration,
execution and power dependencies of outputs and every credited monitor/fallback.
A current predictor is not an independent navigation estimator. Also retain the
distinct assurance dependency when tests/proofs share a model or oracle; it is
not itself an in-flight output failure.

**Closure:** Named dependency identities, agreed top-event predicates and exposure
windows for subsequent FTA, with proposed response for coherent wrong outputs.
No gates, cut sets or failure probabilities are established here. Reuse
[FMEA-A09](../fmea/actions.md#fmea-a09),
[FMEA-A12](../fmea/actions.md#fmea-a12) and
[FMEA-A14](../fmea/actions.md#fmea-a14); never multiply detector probabilities
without a justified dependence model.

**Cases:** [FHA-C015-02](cases/fha-c015-02.md), [FHA-C024-01](cases/fha-c024-01.md).
