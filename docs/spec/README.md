# Specification Index

Start with the owning capability or layer. Follow the selected requirement's
Parent and Uses links, then its design, profile and acceptance references.
Directory placement is not derivation. [TEMPLATE.md](TEMPLATE.md) defines writing,
decomposition and approval; [record ownership](verification/assurance.md#record-ownership)
separates required behavior, design, evidence and planned work.

## Layer catalogs

| Area | Contracts |
|---|---|
| [Common](index/common.md) | Language, numerical domain, failure and ownership constraints |
| [Math](index/math.md) | Scalar/linalg, quaternion/SO(3) and geodesy |
| [Core](index/core.md) | State, prediction, observation, correction and reset |
| [Runtime](index/runtime.md) | Session, sensors, histories, frames and output |
| [Integration](index/integration.md) | PX4 and host replay bindings; legacy scope aliases |

## Requirement hierarchy

Start with the relevant software capability, then review its Decomposition table
and linked children. Each child records its Parent; Uses records dependency,
not derivation. The catalogs above locate the same canonical contracts.

| Software requirement | Complete behavior to review |
|---|---|
| [SW-CORE](requirements/software/core-estimation.md) | Portable prediction, correction and coherent state/covariance transactions. |
| [SW-NAV](requirements/software/navigation-runtime.md) | Concrete portable INS ownership and bounded composition. |
| [SW-GNSS](requirements/software/gnss-aiding.md) | GNSS qualification, permission, actual update and recovery feedback. |
| [SW-GRAVITY](requirements/software/gravity-aiding.md) | Real-interval observation preparation and conditional gravity correction. |
| [SW-MAGNETIC](requirements/software/magnetic-aiding.md) | Fixed-field qualification, correction and heading recovery. |
| [SW-IMU](requirements/software/imu-protection.md) | Consistent IMU-health, process-noise and bias-learning controls. |
| [SW-PX4](requirements/software/px4-estimation.md) | Delayed estimation, current-time output and bounded platform execution. |
| [SW-REPLAY](requirements/software/replay-aiding.md) | Recorded sensor-policy decisions and actual replay outcomes. |

These are software-level obligations with explicit scope, not aircraft-level
requirements. Most children are direct contracts. E-PRED, E-OBS and E-STEP retain
their existing subrequirements under SW-CORE; those meaningful subgroups do not
require equivalent extra levels elsewhere.

Common and mathematical requirements remain shared contracts. E-STATE,
R-MEASUREMENT-FUSION, R-RING-BUFFER and R-TILT-ALIGNMENT also remain shared roots:
state conventions, a generic gated transaction, storage and alignment history
serve multiple callers.
Their absence of a Parent does not waive evidence obligations. Integration
requirements use portable contracts without becoming their children; in particular,
PX4 two-source height management does not inherit the GNSS-only height profile.

Each parent adds composition acceptance, not a new proof result. Preserve the
registered evidence scopes and assess parent completeness separately; parent and
child counts must not be combined into a verification percentage. All approval
decisions remain governed by each requirement's Status.

## Design and acceptance

- [Architecture overview](architecture/overview.md): layers, ownership and source boundaries.
- [Math catalog](index/math.md#design-and-acceptance) and [runtime catalog](index/runtime.md#design-and-acceptance): topic-specific design, profile and test routes.
- [Verification index](verification/README.md): assurance, test designs and tool entry points.
- [Configuration guide](../guides/configuration.md): build/runtime settings and their owning profiles.
- [Safety inventories](../analysis/scenarios/README.md): requirement-linked failure scenarios.

## Identity and scope

One canonical file owns each independently reviewable requirement. Named child
clauses may remain in that file when they are one operation's conditions or
transaction frame; file and clause counts are not proof counts. Parent acceptance
requires all applicable children. The current map preserves its registered IDs;
newly separated caller/shared contracts do not automatically add passing rows.
An unmapped requirement remains an obligation whose evidence must be registered
before claiming its verification.

## GitHub design lineage

The original design issues remain discussion references. The tracked owners below
are the current specification route; issue examples are not an API compatibility
promise. Follow each requirement's Status rather than treating an issue as approval.

| Issue | Current owner |
|---|---|
| [#1 Formal Verification Strategy](https://github.com/rsac-systems/formal-eskf/issues/1) | [Assurance policy](verification/assurance.md) |
| [#2 Linear Algebra Abstraction](https://github.com/rsac-systems/formal-eskf/issues/2) | [F-LINALG](requirements/math/linalg/operations.md), [F-SOLVE](requirements/math/linalg/spd-solve.md) |
| [#3 SO(3) and Unit Quaternion](https://github.com/rsac-systems/formal-eskf/issues/3) | [Math catalog](index/math.md) |
| [#4 State Conventions](https://github.com/rsac-systems/formal-eskf/issues/4) | [E-STATE](requirements/core/state.md) |
| [#5 Scalar, IEEE-754 and Failure](https://github.com/rsac-systems/formal-eskf/issues/5) | [Common constraints](index/common.md), [F-SCALAR](requirements/math/scalar/operations.md) |
| [#6 C++ Portability](https://github.com/rsac-systems/formal-eskf/issues/6) | [C-CPP-SUBSET](requirements/common/cpp-subset.md), [coding style](../guides/coding-style.md) |
| [#7 Function Inventory and Review Queue](https://github.com/rsac-systems/formal-eskf/issues/7) | [Source inventory](verification/source-inventory.md); T-30 records the baseline, T-31 owns semantic review |
| [#8 Architecture and Verification Boundaries](https://github.com/rsac-systems/formal-eskf/issues/8) | [Architecture](architecture/overview.md), [C-LAYER-BOUNDARY](requirements/common/layer-boundaries.md) |
| [#9 Static Analysis](https://github.com/rsac-systems/formal-eskf/issues/9) | [Static-analysis policy](verification/static-analysis.md) |
| [#10 Traceability and Review Criteria](https://github.com/rsac-systems/formal-eskf/issues/10) | [Assurance policy](verification/assurance.md), [verification index](verification/README.md) |

Reconcile issue examples before reusing them: old `try_`/element-access names and
`EigenLinalg` are not current interface names; the current C++ subset narrows broad
language permissions. Failure preservation applies to each declared transaction,
not rollback of an entire runtime callback after earlier stages have committed.
Issue-local relative links are not repository navigation. Current source bindings
and complete AI review enforcement must not be inferred from the proposed workflow.
