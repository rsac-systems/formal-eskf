# Mathematical Proof Boundaries

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

## Raw scalar library boundaries

The standard backend's runtime `hypot` and `acos` primitives preserve libm behavior.
Native fixtures cover finite axes, a large diagonal, inverse-cosine anchors
and exceptional values;
the scalar backend source profile checks operand/result forwarding only.
ESBMC 8.4 omits the `hypot` overload declarations, so the proof include overlay
supplies those declarations without a numerical body. Calling harnesses must bind an
explicit scalar summary. Neither that overlay nor an arbitrary-return proof
establishes libm accuracy, its resource bound or finite-result guarantees.

The `power` selector checks positive-base power separately in both scalar formats:
StandardMath's matching overload and operand/result forwarding, wrapper failure
precedence, one library call only after admission, complete output preservation
and separate/base/exponent output aliases. Inputs and the opaque library return
span all IEEE values; finite underflow to zero is accepted. It uses the scalar
boundary's token renaming to prevent an intrinsic from bypassing the observed
production forwarding body. It does not establish a correctly rounded power,
strictly positive floating-point results or target library resource bounds.

## Constructive exact Cholesky

[Cholesky.lean](../../../../formal/lean/FormalESKF/Cholesky.lean) constructs an LLT
factor by recursively eliminating the leading column. SPD input makes each
Schur complement SPD, so every diagonal and square-root residual is strictly
positive. The factor is lower triangular and reconstructs the entire system.
The model also constructs forward/back substitution for multiple right-hand
sides, satisfies the coefficient recurrences in
[Solve.lean](../../../../formal/lean/FormalESKF/Solve.lean), and produces the unique
left solution and the existing `rightSolve` result. The top-level theorem assumes
SPD input, not a supplied factor, successful recurrence or nonzero pivots.

This is dimension-independent exact real arithmetic, including empty dimensions
for the recursion. It imposes no conditioning cutoff or eigenvalue floor. It does
not establish floating-point evaluation order, rounded positive pivots, residual
bounds, C++ failure/aliasing behavior or external backend correctness. Existing
source profiles and backend tests remain separate evidence; no new ESBMC run or
machine-checked Lean-to-C++ refinement is implied.

## Selected bias reset

[BiasReset.lean](../../../../formal/lean/FormalESKF/BiasReset.lean) covers E-BIAS-RESET's
exact INS model: selected bias zeroing, covariance block restriction plus the
supplied diagonal, PSD/symmetry, untouched fields, empty selection, idempotence
and independence from unused variances. It reuses `NavigationReset`'s generic
covariance restriction without applying navigation variance floors. The PSD
theorem permits singular prior P and zero selected variances; unselected reset
variances need no sign premise. Nominal attitude is retained, not renormalized.

This is mathematical evidence for the declared 15-error-state ordering.
The `bias-reset` ESBMC selector executes the actual C++ reset with fixed-array
storage in binary32 and binary64. Both selection flags and all inputs are symbolic:
selected-prior finite/sign validation and precedence, ignored priors, zeroed biases,
diagonal insertion, every complementary covariance entry and the complete failure
frame are checked. The source/frame claim needs no PSD or finite-old-state premise;
those remain the mathematical caller contract. Preservation includes signed zero
and NaN classification, not NaN payloads or padding. Deployed backend behavior and
runtime source-change composition require separate evidence.

## Cartesian origin rebasing

[OriginRebase.lean](../../../../formal/lean/FormalESKF/OriginRebase.lean) covers
R-ORIGIN-REBASE's exact transformation with A represented by a unit frame
quaternion. Left composition commutes with right/body-local error injection,
giving J = diag(A,A,I,I,I). Full covariance congruence retains cross blocks and
the lower-right 9x9 block, preserves symmetry/PSD, and has an exact inverse.
Neither moving the nominal position to zero nor symmetry cleanup adds an
observation or a variance floor. The model also proves identity/composition,
body-vector invariance and unchanged ECEF position under the geographic-frame
premise. It reuses the existing state, injection, block and NED models.

For the direct constant-acceleration predictor, refreshing gravity in the new
NED yields the specified Delta_g velocity/position differences in both attitude
modes. This is not a claim about the separate integrated-increment predictor.
Matrix-to-quaternion reconstruction, IEEE rounding and bit patterns, atomic
failure handling, histories, origin policy and runtime publication remain
separate obligations. No ESBMC execution or Lean-to-C++ refinement is implied.

## Lever-arm geometry

[LeverArm.lean](../../../../formal/lean/FormalESKF/LeverArm.lean) models deterministic
body-fixed sensor and output points for R-PX4-SENSOR-POSITIONS and R-NAV-OUTPUT.
It derives the rotated angular-rate cross product from the exact quaternion Exp
differential, then proves antenna-to-IMU and IMU-to-body compensation, gyro-bias
subtraction, zero-arm/rate cases and reference-point composition. Axes conversion
applies to the entire correction vector; the receiver local-level altitude result
establishes the Down/Up sign, not a finite geodetic height identity. Rigid INS
rebasing commutes with reference-point conversion and preserves the body ECEF
point under the geographic-rotation premise. Physical-point reset deltas include
changes in the rotated position and velocity offsets.

Physical interpretation requires unit attitudes, fixed mounting offsets and
coherent attitude/rate epochs. These exact identities do not establish caller
sample selection, rate accuracy, spherical projection, full body/current
covariance, acceleration transport, reset counters, IEEE error bounds or runtime
transactions. No new ESBMC execution or Lean-to-C++ refinement is implied.

## Geodesy

`./scripts/verify_esbmc.sh geodesy` selects the binary64 WGS84 and fixed-origin
NED profiles for F-GEO-ECEF and F-GEO-NED. Use the qualified reference-address,
IEEE-frame and aggregate-initialization [tool build](esbmc-models.md); the runner
checks those prerequisites before these profiles. Keep execution results and
source/tool identities with the retained evidence, not in this guide.

[Geodesy.lean](../../../../formal/lean/FormalESKF/Geodesy.lean) defines exact-real WGS84
geometry in radians: the ellipsoid surface, normal-height displacement, equator
and poles, the inverse latitude's fixed point and its height projection. It
reuses the geographic NED basis from `MagneticFrame.lean` for orthogonality,
determinant +1, inverse affine maps, axis orientation, vector length and covariance
PSD preservation. A latitude fixed-point identity does not prove convergence of
eight iterations or a floating-point error bound.

The [C++ harness](../../../../formal/cpp/esbmc/geodesy.cpp) executes the production
headers with the actual fixed-array arithmetic/storage and StandardMath finite
classifier. Origin construction composes the separately checked forward producer:
its caller profile forwards the complete input, consumes an arbitrary status and
finite successful position, then checks basis construction and atomic publication.
The forward producer profile, with that substitution disabled, is mandatory.
Each root, sine, cosine or atan2 call may return any IEEE value, independently,
including NaN and infinity. The oracle checks every request
argument, call count, ordered coefficient equation, status and published or
preserved field. Constants are pinned independently of the equation oracle.
NED profiles include both directions and both legal input/output alias cases,
constructor initialization, copying, origin replacement and cached-basis access.
Collectively, they do not assume valid inputs, initialized frames, finite old
outputs or success. All inverse profiles are required: non-finite coordinates,
finite coordinates on the ECEF z axis (including the center and both poles),
and finite coordinates off that axis. These regions are disjoint and exhaustive;
none assumes successful admission or finite libm returns.
An independent model profile checks that recorded math returns remain unrestricted
and correspond to the requested arguments. The inverse observer checks requests
at their call sites, before later iterations merge control-flow paths.
The inverse profiles assert the eight-step source protocol; its mathematical
convergence, principal-angle guarantees and deployed libm accuracy are not
supplied by arbitrary-return models.

Do not name proof helpers after math-library intrinsics such as `finite` or
`sqrt`: ESBMC can substitute them without executing their C++ bodies. The geodesy
helpers avoid that collision, and callable math observers expose the intended
opaque boundary. Retain mutation controls that fail the intended semantic
assertions; parse errors, timeouts and tool crashes are not negative-control
successes.

The runner rejects incomplete multi-property summaries even if ESBMC prints
`VERIFICATION SUCCESSFUL`: every reported property must pass. Solver unknown,
skipped or missing properties remain gaps.

Preservation covers values, signed zeros and NaN classification, not NaN payloads
or object padding. These results do not establish a Lean-to-C++ refinement,
uniform micrometre accuracy, target backend/compiler/ABI behavior, WCET/stack,
replay datum correctness or coordinated estimator origin rebasing. Native
reference comparisons and the separate caller requirements retain their own
acceptance scopes. The requirement status remains Draft.

## Coordinate preparation and precision boundaries

`./scripts/verify_esbmc.sh frame-helpers` checks the actual pure helpers in
[frame_helpers.cpp](../../../../formal/cpp/esbmc/frame_helpers.cpp) and
[frame_geography.cpp](../../../../formal/cpp/esbmc/frame_geography.cpp).
The qualified reference, initialization and IEEE-frame frontend is required.

- Precision profiles cover binary64-to-binary32/binary64 scalar casts, 3x1/3x3
  transactions and corresponding widening. Inputs, error allowances and old
  outputs include all IEEE values. Checks establish ordered rejection, inclusive
  range/error limits, exact selected-format publication and complete failure/input
  frames, including same-format complete aliases. Matrix status is the first
  failing row-major coefficient, not a separate whole-matrix validation policy.
  This does not choose acceptable navigation error budgets or qualify a float session.
- Fixed-frame transformation checks both distinct and identical source/destination
  frames, target-basis/source-transpose rotation, source-minus-target translation,
  initialization, computed finiteness and complete owner/output frames. No valid
  cached rotation or finite prior output is assumed. Exact rigid-frame properties
  require the separately stated geometric premises.
- Position/velocity preparation executes actual arithmetic for one, two and three
  measured axes in both scalar formats. The oracle checks ordered residuals,
  every Jacobian coefficient and every input/output frame. Position includes
  translation; velocity does not. Failure retains the entire observation.
- MSL preparation executes the actual caller and datum conversion, with same-type
  geographic producer summaries admitting arbitrary returns and statuses. It
  checks call order/direction, full argument forwarding, first failure propagation,
  held-datum residual sign, the estimated-location Down row and complete publication
  or preservation. Acceptance requires the matching `geodesy` producers, both
  transform profiles and the `height-datum` conversion evidence. A caller pass
  alone is incomplete. Summaries do not assume accurate geographic results.

These helpers require disjoint output/input storage except the explicitly supported
precision aliases; transform source frames may coincide. Sensor-point, units,
rigid bases, epoch alignment and observation-covariance meaning remain caller
premises. No live session migration, source policy, geographic/libm error budget,
full correction invariance or target backend/compiler claim follows from them.
Preservation covers values, signed zero and NaN classification, not NaN payloads.
