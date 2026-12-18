# Binary64 host numerical qualification

**Scope.** T-48 accepts bounded roundoff over a declared finite trace and
empirical qualification of a pinned math library. The
[analytical certificates](proofs/math.md#finite-precision-certificates)
state the assumptions for extending individual properties to other inputs.
The [core caller contracts](../architecture/numerics.md#numerical-premises-and-proof-readiness)
still apply. No flight-time tolerance, covariance repair or solve cutoff is added.

## Profile and reproduction

Use Linux x86-64, GCC 11.4, C++20, `-O2 -fno-fast-math -ffp-contract=off`,
binary64 round-to-nearest/even, gradual underflow, and the
[configured PX4 v1.16.2 checkout](../../../apps/px4/README.md) with its
`px4_sitl_formal_eskf` board header. Run from the project root with MPFR 4.1.0
and GMP development files, binutils, Python 3.10, NumPy 2.2.6 and mpmath 1.3.0.

```bash
python3 tests/integration/numerics/verify.py --px4 /path/to/PX4-Autopilot
```

The [runner](../../../tests/integration/numerics/verify.py) owns the PX4
revision, glibc 2.35 libm SHA-256 and flags. It compiles fresh executables and
emits JSON on success. Retain the output and diagnostics with the candidate
source identity. A modified checkout requires the exact reviewed diff and
untracked input contents. Rerun on changes to these dependencies, CPU, flags,
producer code, probes or numerical assumptions. A different library needs its
own reviewed pin and run. This optional integration family is separate from
the portable CTest registry.

The [native probe](../../../tests/integration/numerics/ins.cpp) uses PX4
Matrix, direct 250 Hz INS, generated covariance kernels, exact attitude and
reset modes, and the [deployment parameters](../../../apps/px4/module/DeploymentProfile.hpp).
It calls the core directly. This excludes session timing and PX4 scheduling.
All comparisons use stored binary64 inputs. Unit roundoff `u = 2⁻⁵³`.
Runtime rejection, nonfinite data, missing operations or inconclusive reference
checks fail the run, except for the specified geographic endpoint cases.

## Cases

| Case ID | Requirement and purpose | Inputs and independent acceptance | Executable binding |
|---|---|---|---|
| TC-E-PCOV-RANK-ONE | [E-PCOV](../requirements/core/covariance-prediction.md) singular prior | Reproduce the [proved negative direction](proofs/math.md#covariance-and-solve) and the entry bounds. A changed witness requires review. Never feed it into a strict PSD consumer. | Native singular control, [rational simulation and bit mutation](../../../codegen/tests/test_codegen.py) |
| TC-E-PCOV-HOST | [E-PCOV](../requirements/core/covariance-prediction.md), [E-CORRECT](../requirements/core/correction.md), [E-RESET](../requirements/core/covariance-reset.md) | Public prediction and correction with in-place writes. Verify the full covariance trace and the cumulative deficit below. | [Covariance checker](../../../tests/integration/numerics/covariance.py), [generated expression verifier](../../../codegen/ins/verify/numerical.py) |
| TC-F-SOLVE-HOST | [F-SOLVE](../requirements/math/linalg/spd-solve.md) | Check innovation conditioning, positive pivots and gain residuals at each correction. | Same checker, `pivots` and `solve` |
| TC-Q-NORMALIZE-HOST | [Q-NORMALIZE](../requirements/math/quaternion/normalization.md), [SO3-EXP](../requirements/math/so3/exp.md), [SO3-LOG](../requirements/math/so3/log.md), [F-JR](../requirements/math/so3/right-jacobian.md) | Check normalization, small-angle transitions and rotation branches against exact arithmetic and high-precision equations. | [Attitude checker](../../../tests/integration/numerics/geometry.py) |
| TC-F-GEO-ECEF-HOST | [F-GEO-ECEF](../requirements/math/geodesy/geodetic-ecef.md) | Check encoded constants, angular factors, ellipsoid conversion and independent reconstruction. | [Geographic checker](../../../tests/integration/numerics/geometry.py) |
| TC-F-SCALAR-HOST | [F-SCALAR](../requirements/math/scalar/operations.md) | Compare the standard backend against directed MPFR references, both paired and separate trigonometric entry points. | [Library probe](../../../tests/integration/numerics/libm.cpp) |

## Finite covariance trace

Use one unit per coordinate in the [INS state order](../requirements/core/state.md)
(m, m/s, rad, m/s² and rad/s). Express both covariance axes and measurement
axes in those units before comparing numerical magnitudes. Start at identity
attitude, zero other state and `P = I/4`. Apply the constant body inputs
`[0.01, -0.02, -9.81] m/s²` and `[0.15, 0.02, 0.4] rad/s` for 250 steps
of 4 ms. Every tenth step correct with `[0.025, -0.01, 0.02] m/s`.
The velocity covariance has diagonal 1/4, adjacent entries +1/32 and
−1/32 respectively, and zero first/last coupling, all in (m/s)².

- Check the deployed discrete noise against its per-sample and density
  scalings. Replay transition, factorization and correction helpers at the
  same prior. Check prediction against the pinned expression order. Require
  the replayed reset to reproduce the public posterior. These checks bind
  intermediate values to this trace without proving operator formation.
- Evaluate the dense update exactly on the recorded operators and prior.
  For each covariance, innovation and solve residual, require absolute
  error at most `128 u max(1, scale)` per entry. Scale is the same product
  sum with absolute operands, including the right-hand side for a solve.
  This engineering screen allows several 15-term dot products and an
  absolute floor for cancellation. The certificate uses actual rational
  errors, not the screen as an assumed forward-error theorem.
- Check symmetry and positive definiteness by exact leading minors on
  every stored covariance. Also check the exact update after subtracting
  `15 e I`, where `e` is its largest absolute entry error. Carry the
  [deficit recurrence](proofs/math.md#covariance-and-solve) from zero
  through prediction, Joseph and reset without restarting it. Use the
  largest absolute row sum of `A Aᵀ` for squared amplification, rounding
  each resulting deficit upward to a multiple of `2⁻⁹⁰`.
  For comparison with an exact recurrence using the **same recorded**
  operators, gains and noise, the covariance difference evolves by congruence
  plus the local error. Applying the same floor bound to both signs of the
  difference with zero process noise bounds its absolute quadratic error.
  This comparison does not include changes in the gains or the trajectory.
- The velocity selector has squared amplification one. Its noise floor
  exceeds 3/16. Keep the deficit below 1/16 throughout, including three
  times the innovation entry error when solving. This reserves a lower
  bound of 1/8. Require both `S − I/8` and `I − S` positive definite.
  This brackets the spectrum between half and four times the measurement
  diagonal and limits the spectral condition number to eight.
- Apply the pivot certificate to each leading block using margin 1/8.
  Check positive roots and squared-root residual at most `4 u` times
  the pivot, allowing rounding through squaring. For each row of the
  computed gain, eight times the row sum of absolute solve residuals
  bounds the Euclidean error against the exact stored system.

## Attitude, geography and scalar checks

Use exact dyadics for the [normalization premises](proofs/math.md#quaternion-and-geography)
and both dot products. Include the norm threshold, subnormal terms and
large finite inputs. Check each committed attitude's squared norm and next
prior residual. Evaluate Exp, principal Log of the supplied quaternion and
the right Jacobian at 100 decimal digits near zero, branch thresholds and
half/full turns. Use absolute coefficient screens of `64 u` for Exp and
`128 u` for the Jacobian. Log uses `128 u max(1, principal angle)` in
radians. These regression allowances cover multiple scalar evaluations at
unit scale. They do not establish accumulated angular accuracy.

Check the [geographic budgets](proofs/math.md#geodesy) at cardinal and
intermediate longitudes and latitudes, adjacent representable values,
height endpoints and near-polar Cartesian inputs. Use independent Newton
iteration on the ellipsoid normal equation at 100 decimal digits. Require
convergence, forward error at most 1e-7 m, accepted reverse height within
2e-7 m, latitude within 7e-15 rad, longitude factors within 1e-15 away
from the axis and reconstructed position within 1e-6 m. The computed
reverse height controls admission. Record disagreements with independent
height at the endpoints. Allow range rejection only within the height
budget of an endpoint and require unchanged outputs.

Enclose sin, cos, acos, atan2, sqrt, hypot and positive-base pow at 256
bits with directed rounding. Test signed zero, exponent extremes, adjacent
values, angle grids and pressure-model powers. Both endpoints must round
to the same binary64 reference. Require the correctly rounded square root,
correct exact zeros and at most two units in the last place (ULPs) otherwise.
Use the spacing in the reference binade, floored at 2⁻¹⁰⁷⁴. Two ULPs allow
a last-place discrepancy with room for reference rounding. This sampled
screen cannot supply the individual uniform error hypotheses in Lean.

## Limits

The conditional results retain explicit libm, compiler and backend premises.
No whole-mission drift, arbitrary trajectory, cumulative sensor-model error,
binary32, alternate build or flight-board guarantee follows. Apply the
[configuration and target gates](../../roadmap.md#execution-order) before
reusing any result outside this profile.
