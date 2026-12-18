# PX4-OWN: ownership and interfaces

**ID:** `PX4-OWN`

**Status:** Approved

**Applies to:** Single-instance PX4 INS module; linked deployment profile bounds apply.

**Parent:** [SW-PX4](../../software/px4-estimation.md).

**Uses:** [SW-NAV](../../software/navigation-runtime.md).

## Basis

[PX4 module architecture](../../../architecture/px4-module.md) identifies the pinned reference, project adaptations and scope.

## Required behavior

| Responsibility | Owner | Boundary |
|---|---|---|
| Module lifecycle and platform access | PX4 adapter | Work queue, uORB, platform clock, parameter binding and publication |
| Estimation session | One estimator owner, executed by that work item | Initialization/alignment, nominal state, covariance, source policies, fusion order and fault state |
| Time alignment | Estimation session | IMU accumulation, observation/context histories and delayed fusion horizon |
| Current-time output | Output predictor within the same session | Its own propagated output state/history, corrected by the main filter; no independent covariance or fusion decisions |
| Numerical operations | Existing ESKF/SO(3)/linalg/scalar core | Caller-supplied values and explicit results; no platform effects |
| Diagnostics | Snapshot produced by the owner | Readers consume a coherent snapshot, not live mutable estimator fields |

There is exactly one writer of estimator and output-predictor state. Aiding
components own their source history, not copies of the full filter. Alignment,
reset bookkeeping and estimator faults belong to the session, not to one sensor.

These are responsibility boundaries, not a demand for one class per row.
The [ordered session contract](../../runtime/ins-session.md) assigns the numerical
session to the portable INS owner. PX4 retains
invocation and publication; it shall not keep a second main state/covariance.
Use concrete state and direct calls; do not add a generic sensor framework,
virtual policies, callbacks between numerical stages or forwarding-only facades.
PX4 messages are converted at the adapter boundary. Estimation operations receive
explicit values, time and context and can be exercised without a work queue.

The module lifecycle lock protects instance lookup, startup, CLI readers and
destruction. Stop waiters release it between checks and identify the requested
lifetime independently of a reusable allocation address. A timeout retains the
single stopping owner; startup cannot create a concurrent replacement. Timer
and subscription callbacks must release ownership before destruction, as required
by [PX4-LIFE](lifecycle.md).

The module uses unthrottled IMU callbacks. The publisher-side callback only
notifies the work queue; the estimator writer alone reads/updates its subscriber
copy timestamp and consumed generation. Callback interval and queue-threshold
configuration remain fixed while registered. Other PX4 throttled subscription
modes are outside this module's dependency acceptance.
