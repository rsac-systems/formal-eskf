# Mathematical Operations

[Specification index](../README.md). Read the selected contract, its Parent and
Uses dependencies; this catalog does not duplicate approval or execution status.

## Geodesy

| Requirement | Behavior |
|---|---|
| [F-GEO-ECEF](../requirements/math/geodesy/geodetic-ecef.md) | WGS84 geodetic and ECEF position conversion |
| [F-GEO-NED](../requirements/math/geodesy/local-ned.md) | Fixed-origin ECEF and NED transformations |

## Linear algebra

| Requirement | Behavior |
|---|---|
| [F-LINALG](../requirements/math/linalg/operations.md) | Fixed-size linear algebra operations |
| [F-SOLVE](../requirements/math/linalg/spd-solve.md) | Symmetric positive-definite linear solve |

## Quaternion

| Requirement | Behavior |
|---|---|
| [Q-ROT-COMPOSE](../requirements/math/quaternion/composition.md) | Rotation composition |
| [Q-IDENTITY](../requirements/math/quaternion/identity.md) | Identity |
| [Q-INVERSE](../requirements/math/quaternion/inverse.md) | Inverse |
| [Q-MUL](../requirements/math/quaternion/multiplication.md) | Hamilton multiplication |
| [Q-NORMALIZE](../requirements/math/quaternion/normalization.md) | Normalization |
| [Q-ROTATE](../requirements/math/quaternion/rotation-action.md) | Rotation action |
| [Q-ROT-MATRIX](../requirements/math/quaternion/rotation-matrix.md) | Quaternion rotation matrix |
| [Q-SIGN](../requirements/math/quaternion/sign-equivalence.md) | Quaternion sign equivalence |

## Scalar

| Requirement | Behavior |
|---|---|
| [F-SCALAR](../requirements/math/scalar/operations.md) | Checked scalar operations |

## SO(3)

| Requirement | Behavior |
|---|---|
| [SO3-EXP](../requirements/math/so3/exp.md) | Exponential map |
| [SO3-HAT](../requirements/math/so3/hat.md) | Hat operator |
| [SO3-LOG](../requirements/math/so3/log.md) | Logarithmic map |
| [F-JR](../requirements/math/so3/right-jacobian.md) | SO(3) right Jacobian |
| [SO3-SMALL-ANGLE](../requirements/math/so3/small-angle.md) | Small-angle behavior |

## Design and acceptance

| Topic | Design | Acceptance |
|---|---|---|
| Numerical abstractions | [Numerics](../architecture/numerics.md) | [Scalar/linalg](../verification/tests/math/scalar-linalg.md), [quaternion/SO(3)](../verification/tests/math/quaternion-so3.md) |
| Coordinate conversion | [Geodesy](../architecture/geodesy.md) | [Geodesy cases](../verification/tests/math/geodesy.md) |

Source/model/harness bindings belong to the
[traceability map](../../../formal/agent-review/traceability-map.json); proof
premises and exclusions are in the [math proof boundaries](../verification/proofs/math.md).
