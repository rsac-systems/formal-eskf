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

## Finite-precision certificates

The [numerical profile](../../requirements/common/numerical-profile.md)
and [residual policy](../../requirements/common/numerical-acceptance.md)
apply. Use finite real embeddings of the actual stored operands. Establish
rounding, operator formation, matching time and state, scaling and numerical
domain separately for each configuration. These are sufficient conditions
for checking a trace or a bounded domain. The [host qualification](../numerical-host.md)
exercises one such trace. The bounds introduce no runtime tolerance.

### Covariance and solve

[NumericalCovariance.lean](../../../../formal/lean/FormalESKF/NumericalCovariance.lean)
uses the following bounds in fixed coordinates. For mixed units, specify
state and measurement scaling before interpreting the margins. Express the
map, covariance, noise and residual in those same coordinates.

- Each stored update has the form `A P A^T + Q + E`. Use the stored transition
  or reset matrix, or `I - K H` with the final constrained gain for Joseph.
  Include rounding of the formed map in `E` when comparing against its exact
  expression. The exact noise term `Q` must be PSD. It can be zero.
- If every entry of `E` has magnitude at most `e` in dimension `n`, the
  quadratic error in direction `x` is at most `n e ||x||²`. With a prior
  floor `x^T P x ≥ -d ||x||²` and squared amplification
  `||A^T x||² ≤ g ||x||²`, the next deficit is bounded by `g d + n e`.
  The finite induction requires a seed certificate and every transition
  through the claimed horizon. Symmetry and positive diagonals alone do not
  establish the floor. A negative floor cannot discharge a strict PSD premise.
- For an innovation of dimension `m`, use `A = H` and a measurement noise
  floor `r`. Symmetry and `r > g d + m e` give a positive margin on the
  **stored** system. For each leading block, subtract the outer products
  of earlier computed factor columns and the candidate pivot on the last
  diagonal. The maximum absolute remainder times the block size must be
  below that block's margin. A direction with last coordinate one orthogonal
  to the previous columns then proves the computed pivot positive. The
  square root, divisions and remaining finite results still need evidence.
- For each column of `S X = B`, a positive lower bound `b` on the quadratic
  form of `S` gives `||x_computed - x_exact||₂ ≤ ||S x_computed - rhs||₂ / b`.
  Use the exact residual of stored values. For the gain, transpose the right
  solve first. Error in forming `S` or the right hand side is separate.

The [rank-one control](../../../../codegen/tests/test_codegen.py) binds the
generated binary64 prediction to the Lean witness. The north position and
velocity prior is the outer product of `[1, 3]`, with all other entries and
process noise zero. With identity attitude, zero corrected IMU and the
binary64 encoding of 4 ms, the exact block is PSD. Its rounded entries have
absolute errors below or equal to `1e-16` in their respective units, yet
the stored block has a negative direction. The test checks this expression
order against the rational simulator. Revising that order requires reviewing
the witness. It is not a requirement to reproduce a negative result on other
backends. No diagonal loading, clipping or change to the caller contract follows.

### Quaternion and geography

[NumericalNormalization.lean](../../../../formal/lean/FormalESKF/NumericalNormalization.lean)
models the two sequential four-term dot products in PX4 Matrix and direct
coefficient division. For each finite product, sum, square root and quotient
with stored value `z`, require absolute error at most `2⁻⁵² |z| + 1e-30`.
The relative term covers a full binary64 spacing for normal results. The
absolute term covers subnormal rounding. It contributes at most `1e-16`
relative to the squared norm when the computed norm is at least `1e-7`.
Each product and prefix of the nonnegative sum must lie in magnitude below
or at the final dot value. Check the reduction order and rounding profile.

With these premises and a computed norm of at least `1e-7`, the normalized
squared norm differs from one by at most `3e-14`, and its recomputed dot
by at most `4e-14`. The reference binary64 configuration uses a minimum
norm of `1e-6` and a prior tolerance of `1e-10`. This covers the next check
when the coefficients are unchanged. It gives no angle accuracy guarantee.

[GeodesyConstants.lean](../../../../formal/lean/FormalESKF/GeodesyConstants.lean)
bounds exact dyadic embeddings of the WGS84 and angle constants. The non-cardinal
degree conversion includes coefficient error, multiplication error up to
`3e-16 rad` and sine/cosine error up to `5e-16` at the rounded argument.
Together these supply the `1e-15` trigonometric allocation in [Geodesy](#geodesy).
Bind the encodings to the build, verify cardinal branches separately and
retain the other inverse, projection and library premises.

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

## Session Cholesky source boundary

`session-solve` instantiates the production Cholesky body and public left/right
solve wrappers with `startup_proof::Backend`, the direct binary64 session type.
The backend forwards to `Cholesky<Backend>` without changing instance storage.
The existing coefficient, status, failure-frame and alias oracles are reused;
this is a separate registration, not reuse of a different backend's proof result.

All registered factor sizes, right-hand-side shapes, columns and permitted
aliases are required. Arithmetic producers, ordered factor/substitution
recurrences, symmetry admission, orchestration and wrapper publication remain
separate compositional obligations. Root results span arbitrary IEEE values;
the observer checks that a root is requested only for a finite positive pivot.
Neither successful factorization nor numerical root accuracy is assumed.

`./tests/tools/test_esbmc.sh --solve-producers` exercises both proof backends
with coupled, exactly representable native witnesses and named quotient,
substitution and zero-pivot mutations. These controls complement the symbolic
profiles; they do not prove arbitrary inputs. The matching correction callers
and matrix producers are covered by the
[session correction boundary](#session-correction-source-boundary). This boundary
does not establish deployed backend correctness, rounded SPD preservation or a numerical
solve residual bound.

## Session correction source boundary

`session-correction` instantiates the pre-injection correction contracts with
the direct binary64 session backend and generated arithmetic enabled. The
existing independent oracles check input admission, solve/gain ordering,
residual/Joseph products, complete coefficient unpacking, finite-result
publication and failure preservation. The generated branch additionally checks
all five model dispatches and the actual cross/innovation/Joseph kernel frames.
The same-type [Cholesky boundary](#session-cholesky-source-boundary) supplies
solver status, recurrence and alias premises; root accuracy remains external.

The matrix-entry query checks row/column selection and the unchanged dot result;
its dot arithmetic is a separate producer. Large fixed input shapes use a
complete finite row/column partition to avoid symbolic aggregate-address
expansion. Each partition executes the same production entry body with a
compile-time query index. Every valid coordinate is mandatory; all matrix
coefficients and scalar outcomes remain arbitrary. This neither samples cells
nor imposes finite, symmetric, positive-definite or successful-input premises.
Other shapes retain the unsplit symbolic-index query.

`./tests/tools/test_esbmc.sh --correction-producers` exercises the actual coupled
Cholesky/gain/Joseph path with an independent exactly representable witness in
both proof backends, GCC/Clang debug and optimized configurations, and named
last-state/last-covariance corruption controls. Matrix-index controls use
coordinate-distinct coefficients across every partitioned entry. Native
agreement is an oracle check, not a replacement for symbolic execution.

This boundary ends before nominal injection and covariance reset. Matching
transaction, constrained-gain, sensor-observation and runtime fusion contracts
remain required before session composition. It does not establish universal
IEEE equality with exact algebra, rounded PSD preservation, numerical solve
residuals or deployment-backend qualification.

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

[FrameRecovery.lean](../../../../formal/lean/FormalESKF/FrameRecovery.lean)
models the same positive-trace/dominant-diagonal selection and coefficient
formulas. For a unit-quaternion rotation, the chosen radicand is at least one,
the recovered quaternion is the original or its negation, and normalization
preserves it. Half turns and diagonal ties use the same selection rule. An
explicit unit witness for each geographic NED basis and their pairwise rotation
closes this premise for exact geographic frame construction. This is not a proof
that an arbitrary rounded matrix passing the source tolerance is exactly proper.

For the direct constant-acceleration predictor, refreshing gravity in the new
NED yields the specified Delta_g velocity/position differences in both attitude
modes. This is not a claim about the separate integrated-increment predictor.
The `origin-rebase` ESBMC selector adds binary32/binary64 C++ source evidence:

- Frame admission partitions every finite matrix into the positive-trace branch
  or one of three dominant-diagonal branches, including ties and half turns.
  It checks coefficient bounds, root arguments, quaternion coefficients,
  normalization/reconstruction forwarding, residual rejection and output frames.
  Checked-root, constructor, reconstruction and magnitude-reduction returns are
  arbitrary; the root summary even permits writing its local output on failure,
  so the caller cannot rely on that failed result. Both complete magnitude inputs,
  including every signed residual, are checked. The actual checked scalar wrapper,
  normalization, all three
  rotation-matrix rows and the 3x3 magnitude producer are required dependencies.
- The state/P caller checks all input and domain failures, translated position,
  rotated velocity, left attitude composition, every covariance block, affected
  pair cleanup and the untouched body block. Both outputs commit together;
  all four legal input/output alias combinations and complete failure/input
  frames are covered. Frame admission, normalized composition, vector/block
  products and covariance finite/symmetry classifications are same-type
  summaries with arbitrary results/statuses. Their call order and every argument
  are checked, including both complete covariance classification inputs and zero
  symmetry tolerance. Extraction, insertion, transpose, scalar/vector checks,
  cleanup and publication execute production code.
- Transform conversion checks rotation/position precision allowance forwarding,
  first failure propagation and atomic publication, including the same-format
  complete alias. The actual scalar/matrix conversion producers close this boundary.

Acceptance requires the matching `maps.cpp` checked scalar wrappers,
`normalization.cpp`, `origin_rotation.cpp`, quaternion product,
`linalg.cpp` 3x3/15x15 reductions, 15x15 symmetry and
3x3x1/3x3x15/15x3x3 products, finite covariance-mean and
`frame_helpers.cpp` matrix-conversion evidence. A caller result alone is incomplete.
The rotation dependency uses the exact OpaqueMath backend of this caller; it
checks coefficient equations and input preservation. The separate DefaultMath
`rotation.cpp` profiles also assert bounded-input finiteness, which is not a
premise consumed by this caller and is not established by this evidence.
Use the qualified reference/IEEE-frame/initialization tool models. Preservation
covers values, signed zero and NaN classification, not NaN payloads or padding.

The arbitrary math-return model establishes source decisions, not accurate roots,
a unit quaternion, a proper recovered rotation or a uniform reconstruction bound.
The residual comparison is conditional on those numerical producer guarantees;
it must not be advertised as rejecting every arbitrary nonfinite reconstruction.
Exact PSD preservation remains the Lean claim under its mathematical premises.
IEEE PSD/error bounds, target backends/compiler behavior, histories, origin policy,
live publication and Lean-to-C++ refinement remain separate obligations.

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
PSD preservation.

[GeodesyInverse.lean](../../../../formal/lean/FormalESKF/GeodesyInverse.lean)
proves contraction by at most `1/125` on an outward enclosure of the actual
nonpolar radial shell. It establishes a unique principal fixed latitude, its
exact cylindrical and longitude-parameterized Cartesian reconstruction, and an
eight-step angular error below `7e-17 rad`. Exact iteration truncation contributes
less than `1e-9 m` of height error. The production polar branch remains covered by the existing polar
geometry and source profiles. The height projection has a uniform sensitivity
bound over that shell.

[GeodesyAccuracy.lean](../../../../formal/lean/FormalESKF/GeodesyAccuracy.lean)
propagates explicit primitive and arithmetic allocations to uniform error bounds.
Actual values are real embeddings of finite computed values; the theorem does
not assert that a particular `std::sin`, compiler or matrix backend meets them.
T-48 supplies exact constant bounds and host checks. Uniform arithmetic,
angle conversion and libm accuracy remain premises of the T-47 result.

| Producer allocation | Absolute error premise | Derived consequence |
|---|---|---|
| Encoded eccentricity, sine and radicand arithmetic | `1e-18`, `1e-15`, `2e-16` respectively | Radicand error at most `3e-16`; positive root domain. |
| Backend square root, then normal-radius division | Root evaluation `2e-16`; division `1e-9 m` | Root error `4e-16`; normal-radius error `4e-9 m`. |
| Forward factors and final products | Encoded `1-e2`: `1e-16`; factor arithmetic `1e-9/2e-9 m`; each final product chain `1e-8 m` | Each Cartesian coefficient within `5e-8 m`; Euclidean error at most `1e-7 m`. |
| Forward/basis angle evaluation | Each sine/cosine within `1e-15`, including degree-to-radian and pi representation | Includes all longitude quadrants and cardinal-axis branches. |
| Initial latitude and eight complete inverse steps | Initial atan2 relative to the exact initial estimate: `1e-15 rad`; each step relative to the exact step at its actual input: `5e-15 rad` | Final exported latitude error at most `7e-15 rad`, including `1e-15 rad` export conversion. |
| Inverse height projection | Horizontal radius `2e-9 m`, sine/cosine `1e-15`, root `4e-16`, final arithmetic `4e-9 m` | Projection evaluation error at most `5e-8 m`; final height error at most `2e-7 m`. |
| Inverse longitude export | Its sine and cosine differ from the exact atan2 factors by at most `1e-15` | Independent exact ECEF reconstruction is within `1e-6 m`; no uniform longitude-angle tolerance near poles. |
| Polar branch | Encoded semi-minor axis `3e-9 m`, addition/subtraction `1e-9 m` | Height error at most `4e-9 m`; polar Cartesian error equals height error. |
| Cached NED basis | Trig above and entry-product rounding `5e-16` | Every basis coefficient within `3e-15`; rounded Gram residual within `3e-14` if each three-term dot product contributes at most `2e-15`. |
| Fixed-frame affine conversion | Components bounded by `13e6 m`; input error `1.01e-7 m`, offset error `5e-8 m`, arithmetic `2e-8 m` | Euclidean position error at most `1e-6 m` in either direction. |

The inverse shell theorem establishes the exact reference latitude by contraction;
it does not assume an already accurate inverse. The complete-step premise covers
encoded constants, horizontal-radius calculation (including subnormal underflow),
primitive inputs/results and rounding. It is stronger than a bound on atan2 alone.
The height premise is separately derived from its actual source expression
`p*cos(phi) + z*sin(phi) - a*sqrt(1-e2*sin(phi)^2)`.
Independent reconstruction uses the exact WGS84 forward map, not a second call to
the production conversion. Reported-height admission and the derived height error
bound the exact reference height; boundary acceptance is not silently clamped.

For NED, the input allocation can include *both* point and origin forward errors
plus subtraction rounding. The reverse direction separately includes the origin
addition. The component enclosure is a numerical bound for near-surface geometry,
not a flight range. Arbitrarily large finite Cartesian inputs, chained rebases,
covariance transport and float casts do not inherit this micrometre result; use
the generic affine error theorem with their own magnitudes and producer budgets.
The NED allocations remain conditional. Deployment profiles require separate
qualification. No rounding or libm axiom was added.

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
The inverse profiles assert the eight-step source protocol. Exact convergence
and the principal fixed-latitude range come from the separate Lean model above;
arbitrary-return source models do not establish deployed libm accuracy.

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
unconditional micrometre accuracy, target backend/compiler/ABI behavior, WCET/stack,
replay datum correctness or coordinated estimator origin rebasing. Native
reference comparisons and the separate caller requirements retain their own
acceptance scopes.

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

[FrameObservations.lean](../../../../formal/lean/FormalESKF/FrameObservations.lean)
proves projected position/velocity injection equations, unchanged measured-frame
predictions under a working-frame change, and full innovation covariance, gain,
correction and Joseph congruence. Observation covariance remains in its measured
axes; translations affect position only. The source Jacobians insert the projection
in the position or velocity columns; the exact model uses the equivalent selector
product. The core's existing right-error injection/rebase identities remain required.

[GeodesyDifferential.lean](../../../../formal/lean/FormalESKF/GeodesyDifferential.lean)
derives forward latitude/longitude/height tangents. Their normal components are
zero, zero and one, respectively; this identifies the inverse-height row on a
regular geodetic chart. Negative height uses the geographic Down row expressed
in working axes, with geoid separation held constant. The tangent identities also
hold at poles, but do not assert differentiability of inverse polar longitude or
a globally regular latitude/longitude chart. Actual inverse accuracy and primitive
qualification retain the separate geodesy boundary; sensor/datum truth is not
inferred from these identities.

These helpers require disjoint output/input storage except the explicitly supported
precision aliases; transform source frames may coincide. Sensor-point, units,
rigid bases, epoch alignment and observation-covariance meaning remain caller
premises. No live session migration, source policy, geographic/libm error budget,
full correction invariance or target backend/compiler claim follows from them.
Preservation covers values, signed zero and NaN classification, not NaN payloads.

## Ground-event counting and ordering

`FormalESKF.GroundEffect` defines eligibility and expiry over an ordered event
list. Its theorems establish the complete counter-loop result, uint64 expired
counter wrap, the capacity bound, and selection exactly when the eligible count
is positive. The latter justifies subtracting one selected event when counting
superseded events. Logical enqueue and prefix retirement preserve event ordering.
An ordered suffix starting in the future adds no counts. Searching it in reverse
finds no match and removes nothing.

These are list/integer properties using `FormalESKF.RingBuffer`, with explicit
ordering, capacity and counter-range premises. They do not establish C++ source
refinement, event provenance, real-time behavior or physical ground-effect benefit.
Matching source-step, storage and caller evidence is required separately.

## Output tracking and fixed projection

[OutputFrames.lean](../../../../formal/lean/FormalESKF/OutputFrames.lean)
proves that internal frame changes rotate position/velocity tracking errors and
PI sums together, while the body-relative quaternion error is unchanged. Affine
translation cancels between matching delayed states. Common navigation-reset
deltas preserve those errors without rotating their axes. Payload transforms
commute with selected-slot commit, including untouched inactive storage. Any
fixed consumer map of the physical ECEF point is invariant under internal
rebasing. Existing timing and stage/commit relations remain separate from these
algebraic identities; nonlinear tracking stability is not claimed.

[SphericalProjection.lean](../../../../formal/lean/FormalESKF/SphericalProjection.lean)
models the fixed consumer azimuthal-equidistant map. It establishes the cosine
range, zero origin, removable zero-angle scale, valid division away from the
antipode, and radial distance equal to sphere radius times central angle. This
map is not rigid NED and does not establish ellipsoid distortion, float-output
accuracy or a current-time covariance. The published covariance remains its
specified delayed-state proxy.

## Navigation and runtime invariants

[NavigationFrames.lean](../../../../formal/lean/FormalESKF/NavigationFrames.lean)
takes the supplied attitude, velocity and independent NED prior variances at
one epoch. It proves the initial covariance blocks and PSD, transports a valid
estimate to the first navigation frame and accounts for an existing MSL height.
The magnetic residual and right-error Jacobian are invariant when the admitted
field and nominal attitude rotate together.

[RuntimeTiming.lean](../../../../formal/lean/FormalESKF/RuntimeTiming.lean)
models the magnetic sample count, clipping counter, bias learning time, GNSS
progress and optional checks, output freshness and diagnostic attempt counts.
The counts use arithmetic modulo 2^64. Elapsed times assume ordered clocks.
A fresh output alone cannot establish a capability. Eligibility decisions,
event producers and real consumers still need implementation evidence.

[RuntimeBounds.lean](../../../../formal/lean/FormalESKF/RuntimeBounds.lean)
bounds the two stationary GNSS filters with their distinct clipping sites.
The difference bound assumes each conversion already meets its absolute budget.

Shared references in the [map](../../../../formal/agent-review/traceability-map.json)
cover only the cited mathematics. For example, a replay can reuse an exact
frame identity while still requiring checks on its units, selected source and
epoch. Neither a theorem reference nor a nonempty layer closes that review.

## Optional aggregate prediction and accumulation

[AggregatePrediction.lean](../../../../formal/lean/FormalESKF/AggregatePrediction.lean)
models endpoint-attitude delta velocity, trapezoidal position and held biases.
It proves the unit-attitude invariant, the actual truncated transition's action
on all five error blocks, the rotated accelerometer/gyroscope noise blocks,
and covariance PSD for nonnegative effective variances and elapsed time. Angular,
acceleration and elapsed intervals remain distinct; the covariance uses the
mean angular/acceleration interval and transports the gyro-bias term by Gamma.
It is not the full derivative of the nominal endpoint integrator. The existing
committed-operation invariant includes this separate prediction transition.

[ImuAccumulation.lean](../../../../formal/lean/FormalESKF/ImuAccumulation.lean)
proves ordered quaternion composition, transport of accumulated delta velocity
into the endpoint body frame, and its equality to a sum of endpoint-averaged
increments in a common frame. Independent angular/acceleration periods and angle
travel add; wall elapsed time telescopes only for a contiguous chronological
chain. [LogRoundTrip.lean](../../../../formal/lean/FormalESKF/LogRoundTrip.lean)
proves exact Exp(Log(q)) recovers the selected unit-quaternion representative,
including zero and pi; emission preserves the accumulated rotation. These are
exact discrete relations, not continuous-motion or sensor-noise claims. Taylor
and rounding errors, metadata/admission, source-event policy, emission scheduling
and the optional aggregate C++ profile remain their allocated source/numerical
obligations under T-25. The direct T-48 host trace excludes this mode.

## Session numerical producer composition

`session-numerical` binds the direct binary64, exact-attitude, exact-reset,
codegen-enabled session type to the actual quaternion constructor, Exp, Log,
normalized composition, right Jacobian, attitude-error transition, noise
construction, rotation/admission and matrix-scaling bodies. These profiles
establish complete input frames and the applicable failure-output frames. They
do not assume finite inputs, successful outcomes or numerical accuracy.

Each scalar return consumed by a leaf is an independent arbitrary IEEE value.
The same session scalar-call model records up to two roots and one sine/cosine
or atan2 call where needed. Assertions establish the actual call bounds. These
records are local proof instrumentation, not a two-call limit on navigation.
Cholesky uses its separately checked positive-pivot/root sequence; that premise
is not imposed on normalization, whose squared norm may be zero or overflowed.
Both instrumentations overapproximate a pure scalar library's possible returns.
No instrumented end-to-end execution or deployed-libm refinement is claimed.

`session-noise` additionally checks all INS discretization coefficients, group
validation precedence and failure preservation with the exact session type.
The original noise oracle and storage contract are reused; the mandatory actual
12-by-12 storage profile checks every backing cell, positive-zero initialization,
assignment and source preservation. No transcendental calls occur in these
producers. This closes the noise-initialization boundary used by covariance
prediction; it does not establish physical noise calibration or covariance PSD.

Nominal injection uses the proved pure Exp/composition summaries with arbitrary
scratch results and statuses, including partial scratch writes on failure. It
checks all nominal/error inputs and failure preservation for distinct and
in-place nominal outputs. Reset checks the actual wrapper, exact Jacobian
routing, complete generated-kernel inputs and checked publication in both
covariance alias arrangements. The actual generated reset body establishes its
input frame and mirrored output separately; the publisher/finite-input
contracts retain their matching correction/prediction producer dependencies.

Correction transactions cover arbitrary-H measurements of sizes one through
three and all five generated observation dispatches. Every legal state/P alias
arrangement and all six bias-permission rows remain in scope. The full
correction, injection and reset results/statuses are independent summaries; the
caller must preserve publication order and first-failure behavior for all of
them. Acceptance requires those matching producer results, not only these caller
profiles. This does not prove IEEE PSD preservation, attitude error bounds or
sensor eligibility.

The native controls use GCC and Clang at debug and optimized settings. Independent
success witnesses prevent an always-rejecting body from satisfying preservation
alone. Named source mutations exercise input corruption, premature publication
and the wrong bias row. These controls qualify the oracles; they do not replace
the symbolic input domain or prove numerical library accuracy.
