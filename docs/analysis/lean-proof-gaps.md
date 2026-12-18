# Lean proof gaps and work allocation

This is a mathematical-proof allocation and change-impact inventory under [T-34 through T-48](../roadmap.md#formal-and-numerical-assurance),
not a replacement roadmap or a new specification. The numbered groups below are
review units, not new project task IDs. Requirements retain their approval states.

The audit compares declarations and imports in [FormalESKF](../../formal/lean/FormalESKF.lean),
the [traceability map](../../formal/agent-review/traceability-map.json), canonical
requirements and the corresponding core/runtime implementations. Source inspection
does not establish a fresh successful Lean build, executable refinement or deployment
qualification. Keep execution manifests and census statistics in local evidence,
not in this worklist.

## Existing foundation to reuse

| Area | Existing Lean scope | Limit relevant to this plan |
|---|---|---|
| Quaternion and SO(3) | `Quaternion`, `SO3`, `RotationVector`, `RotationDifferential`, `RightJacobian`, `RightJacobianLimits`, `ResetDifferential`: unit rotations, composition, principal Log, local derivatives and Taylor remainders. | Exact real arithmetic and declared branch/unit premises; not complete rounded-operation bounds. |
| Direct INS/AHRS core | `State`, `Prediction`, `ProcessNoise`, `CovariancePrediction`, `Observations`, `Injection`, `Correction`, `Step`: direct nominal equations, selected transition/noise model, observation derivatives, Joseph/reset PSD and finite-step invariant composition. | The optional integrated-increment predictor has different nominal, transition and noise equations. |
| Algebra and solve | `Blocks`, `LinearAlgebra`, `Covariance`, `Solve`, `Cholesky`: matrix laws, PSD congruence, innovation PD, constructive exact LLT with positive pivots, substitution recurrences and unique left/right solve. | Exact real arithmetic does not establish rounded pivots, deployed backend execution, conditioning or residual bounds. |
| Constrained correction | `ConstrainedGain`, `MagneticGain`: disabled bias rows, Joseph with effective gain and magnetic tilt protection. | Continuity and committed-operation composition are supplied by `CovarianceGuard`, `ContinuityGeometry` and `RuntimeInvariant`; numerical reachability remains separate. |
| Sensor helpers | `ImuPolicies`, `Innovation`, `NavigationRecovery`, `NavigationReset`, `HeightBias`, `AccelerometerFilter`, `AccelerometerSample`, `TiltAlignment`, magnetic helper modules. | Individual algebraic relations; collection, eligibility, adaptive policies and ownership are not all modeled. |
| History and output | `RingBuffer`, `ObservationHistory`, `OutputPredictor`: logical/physical indexing, selection/retirement, ordering, stage/commit preservation, tracking identities. | `OutputPredictor` also has configurable-gain identities; `OutputFrames` covers reset/rebase tracking relations. Nonlinear stability and rounded repeated-step bounds remain separate. |
| Geography | `Geodesy`, `MagneticFrame`: WGS84 forward geometry, inverse fixed-point/height identities, NED round trips, proper bases and 3D covariance congruence. | `GeodesyInverse` and `GeodesyAccuracy` add eight-step convergence and conditional error bounds; `GeodesyDifferential` and `FrameObservations` supply observation geometry. Actual library accuracy remains separate. |
| Generated kernels | `codegen/Properties`, generated entry/row proofs and `codegen/products/Composition`: exact prediction, reset, innovation and Joseph expressions under their structured inputs. `codegen/ErrorBounds` supplies conditional arithmetic error propagation. | Not proof of the generator/compiler, arbitrary input conditioning, deployed IEEE results or the aggregate predictor. |

Read the exact declarations before reusing them. In particular, a generic theorem
with premises is useful evidence; it does not establish that a new producer or
caller satisfies those premises. A map entry without Lean references can instead
be a source-control-flow obligation. Map rows are not a Lean coverage denominator.

## Work order

T-45 completes the applicable exact models and the reviewed direct binary64
source-contract graph. T-47 completes the accepted conditional geodesy scope.
The [mathematical proof boundary](../spec/verification/proofs/math.md) and
[runtime composition boundary](../spec/verification/runtime-composition.md#p12-direct-session-source-graph)
own their assumptions and exclusions. Reuse those results instead of scheduling
unchanged obligations again. No requirement approval or deployed accuracy follows
from this completion.

| Group | Review unit | Available mathematical scope | Remaining owner |
|---|---|---|---|
| 1 | Aggregate INS prediction | `AggregatePrediction`: nominal update, selected truncated transition, noise and PSD | Optional C++ composition and numerical bounds T-25, physical qualification T-10/T-14 |
| 2 | Multi-input IMU accumulation | `ImuAccumulation`, `LogRoundTrip`: ordered frame transport, quaternion accumulation and emission | Optional profile and scheduling T-25, sensor qualification T-10 |
| 3 | Initialization and selected bias reset | `Initialization`, `BiasReset`: tilt/heading construction and seed/reset covariance | Physical prior qualification T-14, initialization arithmetic T-25 |
| 4 | Partial-operation covariance protection | `CovarianceGuard`, `ContinuityGeometry`: projected constraints, protected marginals, PSD and provenance | Physical/consumer qualification T-14/T-26, per-profile numerical bounds T-25 |
| 5 | Origin rebasing and frame observations | `OriginRebase`, `FrameRecovery`, `FrameObservations`: rigid transforms, recovery and covariance congruence | Geographic envelope T-09, profile and target publication T-25/T-50 |
| 6 | Pressure, height datum and height preparation | `BarometricAltitude`, `HeightReference`, `HeightBias`, `GeodesyDifferential`: atmosphere/datum, bias and height derivative identities | Atmospheric/sensor validity T-17, per-profile numerical bounds T-25 |
| 7 | Configurable output-predictor model | `OutputPredictor`, `OutputFrames`: gains, tracking errors, common resets and frame transport | Other source profiles and rounded tracking bounds T-25, service evidence T-26 |
| 8 | Published navigation geometry | `LeverArm`, `SphericalProjection`, `OutputFrames`: reference points, fixed consumer projection and rebase invariance | Distortion/physical acceptance T-06/T-09, numeric/target output T-25/T-50 |
| 9 | Constructive exact Cholesky solve | `Cholesky`, `Solve`: construction, positive pivots, recurrences and unique solution | Conditioning, rounding and deployed backend beyond the T-48 trace T-25/T-50 |
| 10 | Current operations composed into estimator invariants | `RuntimeInvariant`: direct and aggregate committed operations, retained-state and covariance premises; T-45 reviewed source graph | No unconditional IEEE reachability or automatic Lean-to-C++ refinement, T-25/T-50/T-51 |
| 11 | Bounded ECEF inverse convergence | `GeodesyInverse`, `GeodesyAccuracy`: exact convergence and accepted conditional micrometre budgets | Uniform arithmetic/libm assumptions for each deployment T-25/T-50 |
| 12 | Numerical and repeated-operation guarantees | [Covariance, solve, normalization and encoded constants](../spec/verification/proofs/math.md#finite-precision-certificates) | Claims beyond the T-48 host profile T-25/T-50/T-51 |

These groups allocate properties for change-impact review. Their exact and
source claims retain the stated premises. The [T-48 host profile](../spec/verification/numerical-host.md)
checks one finite trace and sampled scalar and geometric inputs. A new build,
mode, duration or backend requires its own evidence.

### 1. Aggregate INS prediction

Contract: [E-PRED-AGGREGATE](../spec/requirements/core/aggregate-prediction.md).
Implementation: [aggregate_prediction.hpp](../../include/formal_eskf/eskf/aggregate_prediction.hpp).

- Define endpoint-attitude velocity, trapezoidal position and separate gyro,
  acceleration and elapsed durations. Establish unit attitude and unchanged biases.
- Derive the selected truncated F and noise injection by global-to-body error-basis
  conversion. Include Gamma in both gyro-bias and gyro-noise blocks. Prove the
  tau-squared rate-noise and elapsed-time bias-noise expression and PSD preservation.
- Close with a model-to-contract/source equation comparison. Do not prove a full
  nominal-map Jacobian instead, propagate P at each fine input, or reuse the direct
  codegen theorem for its different block layout.

### 2. Multi-input IMU accumulation

Contract: [R-IMU-ACCUMULATION](../spec/requirements/runtime/imu/accumulation.md).
Implementation: [accumulator.hpp](../../include/formal_eskf/runtime/sensors/imu/accumulator.hpp).

- Reuse `AccelerometerSample.accumulateForce` for the identical one-input transport
  equation. Prove ordered quaternion composition and the accumulated force's ending
  body-frame interpretation over a list, including noncommuting rotations.
- Connect the unwrapped sum-of-angle bounds to the admitted principal-Log domain;
  prove emitted rotation reconstructs the accumulated rotation on that domain.
  Prove duration/provenance composition for admitted inputs, including held segments.
- Keep scheduling, capacity, source transitions and actual once-only consumption
  in the source/temporal proof allocation. Do not claim equality to continuous motion,
  independent constituent noise, or direct prediction from these algebraic results.

### 3. Initialization and selected bias reset

Contracts: [R-INS-STARTUP](../spec/requirements/runtime/ins-startup.md),
[R-INS-INITIAL-ATTITUDE](../spec/requirements/runtime/ins-initial-attitude.md),
[R-INS-INITIAL-NAVIGATION](../spec/requirements/runtime/ins-initial-navigation.md),
[E-BIAS-RESET](../spec/requirements/core/bias-reset.md).
Implementations: [ins_startup.hpp](../../include/formal_eskf/runtime/session/ins_startup.hpp),
[ins_initialization.hpp](../../include/formal_eskf/runtime/session/ins_initialization.hpp),
[bias_reset.hpp](../../include/formal_eskf/eskf/bias_reset.hpp).

- Prove gravity-based tilt construction and admitted heading composition under
  explicit nonzero-vector/branch premises. For externally supplied priors, retain
  caller qualification instead of proving their physical truth.
- Prove seed P is PSD with the actual navigation-to-body attitude covariance
  transformation and positive configured variances. Account for every off-diagonal
  block's initialization or caller premise; diagonal positivity alone is insufficient.
  Establish the initial core invariant for each admitted seed path.
- [BiasReset.lean](../../formal/lean/FormalESKF/BiasReset.lean) supplies the selected
  bias-block specialization, exact state/P preservation, PSD, no-op and idempotence.
  Reuse this algebra for later composition. Initialization and C++ source/event
  evidence remain separate; this result does not close them.

### 4. Partial-operation covariance protection

Contract: [R-INS-CONTINUITY](../spec/requirements/runtime/ins-continuity.md).
Implementations: [covariance_guard.hpp](../../include/formal_eskf/runtime/fusion/covariance_guard.hpp),
[ins_continuity.hpp](../../include/formal_eskf/runtime/session/ins_continuity.hpp).

- Prove the direct projected gain equals the specified transformed-basis gain.
  Under `H_active D = 0`, establish unchanged protected principal covariance,
  unchanged nominal state, selected translation variance reduction to `10/11`,
  and PSD with full cross-covariances retained.
- Prove Down-only heading variance reduction preserves the tilt-plane marginal
  and bias/translation marginal. It neither aligns heading nor proves convergence.
- Model the recorded affected subspace, its rotation and recovery restriction;
  show a basis change cannot silently discard regularization history. Bind a
  bounded sweep and recovery to the same subspace definitions.

### 5. Origin rebasing and frame observations

Contracts: [R-ORIGIN-REBASE](../spec/requirements/runtime/origin-rebasing.md),
[R-FRAME-OBSERVATIONS](../spec/requirements/runtime/frame-observations.md),
[R-INS-ATTACHMENT](../spec/requirements/runtime/ins-attachment.md).
Implementations: [origin_rebase.hpp](../../include/formal_eskf/runtime/frames/origin_rebase.hpp),
[frame_observations.hpp](../../include/formal_eskf/runtime/fusion/frame_observations.hpp),
[navigation_frame.hpp](../../include/formal_eskf/runtime/frames/navigation_frame.hpp).

- [OriginRebase.lean](../../formal/lean/FormalESKF/OriginRebase.lean) covers exact
  state/error transport with `J = diag(A,A,I3,I3,I3)`, PSD/symmetry, all cross
  blocks, body quantities, composition/inverse, right injection, unchanged ECEF
  position and the direct predictor's Delta-g relation. Its frame quaternion is
  unit and represents the geographic rotation; source admission does not prove
  those exact premises. Proper-matrix-to-quaternion recovery, including half
  turns, remains open.
- Prove frame change correctly transforms observation residual/H/P.
  Extend coordinate-selection observations to projected
  axes. Establish the geographic Down derivative of negative height with held
  geoid separation; a basis-rotation theorem alone does not establish that derivative.
- Separate rigid attachment from actual navigation resets. Prove fixed-reference
  representation invariance across every coordinated runtime owner. Do not
  interpret the exact direct-predictor Delta-g theorem as trajectory equality
  with the old fixed-gravity model or as an aggregate-predictor theorem.

### 6. Pressure, height datum and height preparation

Contracts: [F-SCALAR](../spec/requirements/math/scalar/operations.md),
[R-BAROMETRIC-ALTITUDE](../spec/requirements/runtime/barometric-altitude.md),
[R-HEIGHT-DATUM](../spec/requirements/runtime/height-datum.md),
[R-HEIGHT-AIDING](../spec/requirements/runtime/height-aiding.md),
[R-BARO-GROUND-EFFECT](../spec/requirements/runtime/barometer-ground-effect.md).
Implementations: [barometric_altitude.hpp](../../include/formal_eskf/runtime/sensors/height/barometric_altitude.hpp),
[height_datum.hpp](../../include/formal_eskf/runtime/frames/height_datum.hpp),
[height_observation.hpp](../../include/formal_eskf/runtime/sensors/height/height_observation.hpp),
[height_aiding.hpp](../../include/formal_eskf/runtime/sensors/height/height_aiding.hpp),
[navigation.hpp](../../include/formal_eskf/runtime/fusion/navigation.hpp) and
[frame_navigation.hpp](../../include/formal_eskf/runtime/fusion/frame_navigation.hpp).

- [BarometricAltitude.lean](../../formal/lean/FormalESKF/BarometricAltitude.lean)
  and `Scalar.positive_pow_spec` cover the exact positive-base power and atmosphere
  model: domain, reference value, monotonicity, inverse/envelope and derivative.
  This does not establish libm accuracy or a true MSL measurement.
- [HeightReference.lean](../../formal/lean/FormalESKF/HeightReference.lean) covers
  `h = H + separation`, datum-filter bounds, local height residuals with the
  existing 1x15 Down row, and same-point offset transport preserving innovation.
  Geographic derivatives, source/time admission and coordinated publication
  remain separate; the affine-filter and observation models are reused.
- Extend `HeightBias` beyond its unconstrained scalar update: explicitly account
  for admitted variance floors/ceilings and process-noise growth. Prove the
  ground-effect deadzone preserves nonpositive residuals and only reduces positive
  ones, with the specified ordering after fault limiting. Source/gate/timeout policy
  and physical ground-effect efficacy remain separate.

### 7. Configurable output-predictor model

Contract: [R-OUTPUT-PREDICTOR](../spec/requirements/runtime/output-predictor.md).
Implementation: [output_predictor.hpp](../../include/formal_eskf/runtime/session/output_predictor.hpp).

- Retain configurable `rateFeedback`, `filteredPeriod` and `piTranslation`
  relations with the original fixed-gain models as specializations. Their bounds
  require the declared positive/nonnegative and weight-sum premises.
- Extend temporal composition to aggregate endpoint snapshots and common-epoch
  feedback. Reuse existing stage/commit and ring induction rather than copy it.
- Prove coordinate-rebase transport of current/history vectors, PI sums and errors;
  distinguish that from common navigation-reset deltas. Algebraic identities and
  preserved timestamps do not prove nonlinear feedback stability.

### 8. Published navigation geometry

Contracts: [R-NAV-OUTPUT](../spec/requirements/runtime/navigation-output.md),
[R-PX4-SENSOR-POSITIONS](../spec/requirements/integration/px4/sensor-positions.md),
[R-PX4-FRAME-OUTPUT](../spec/requirements/integration/px4/output-frames.md).
Implementations: [ins_session_frames.hpp](../../include/formal_eskf/runtime/session/ins_session_frames.hpp),
[spherical_projection.hpp](../../include/formal_eskf/runtime/frames/spherical_projection.hpp).

- `LeverArm.lean` establishes exact IMU/body/antenna signs, the rotating-point
  derivative, bias-rate subtraction, vector-axis conversion and physical-point
  reset deltas. Rigid INS rebasing preserves the body ECEF point under the
  geographic-rotation premise. The local-level altitude identity is not an exact
  finite geodetic height difference; actual epoch selection, source refinement
  and projection remain separate obligations.
- Prove declared delayed covariance proxy transformations use the full relevant
  block and correct axes. Do not relabel these as current-time full body covariance.
- Model the fixed spherical projection's origin limit and admitted domain, distinct
  from rigid NED. Prove coordinate-only rebases leave the represented physical point
  and consumer mapping unchanged. Distortion and binary32 publication bounds belong
  to group 12; no controller or uORB correctness follows from this model.

### 9. Constructive exact Cholesky solve

Contract: [F-SOLVE](../spec/requirements/math/linalg/spd-solve.md).
Models: [Solve.lean](../../formal/lean/FormalESKF/Solve.lean),
[Cholesky.lean](../../formal/lean/FormalESKF/Cholesky.lean).

- Exact leading-column elimination constructs the factor; its Schur complement
  remains SPD. Positive diagonal and residual pivots, full reconstruction and
  constructed substitutions discharge the existing recurrence-contract premises
  and yield the unique solve for all finite dimensions and right-hand sides.
- Keep this an exact algorithm claim. A deployed backend may still fail on rounded
  SPD data; conditioning, residual bounds and actual backend source are separate.

### 10. Current-operation composition and traceability closure

Contracts: [E-STEP](../spec/requirements/core/composed-steps.md),
[R-ZUPT](../spec/requirements/runtime/zero-velocity.md),
[R-INS-SESSION](../spec/requirements/runtime/ins-session.md).
Existing model: [Step.lean](../../formal/lean/FormalESKF/Step.lean).

- Instantiate `finite_steps_preserve` with the completed aggregate, guarded,
  initialization/reset and frame-change operations. Include effective magnetic/bias
  gain constraints. Declare separate per-operation premises instead of assuming
  the whole session preserves the invariant.
- Bind ZUPT to the existing zero-measurement 3D velocity model and Joseph/injection
  results; no new Kalman derivation is required. Its physical rest premise and
  eligibility/clocks require their own evidence.
- Bind structured generated kernels to the current F/H/A/J producers and generic
  step model using T-46's existing composition results. Reuse the completed
  `RuntimeInvariant` composition; do not repeat unchanged kernel/source work.
  Preserve dense fallback and approximation-profile distinctions.
- Review every affected requirement-to-theorem link, assumption and dependency;
  record source-only obligations explicitly. Do not assert a Lean-to-C++ refinement
  or a fully atomic callback from a collection of exact lemmas.

### 11. Bounded ECEF inverse convergence

Contract: [F-GEO-ECEF](../spec/requirements/math/geodesy/geodetic-ecef.md).
Existing model: [Geodesy.lean](../../formal/lean/FormalESKF/Geodesy.lean).

- Model the actual initial estimate and eight iterations. Establish an invariant
  domain, contraction or another justified error bound, then latitude/height and
  reconstructed-Cartesian error after that fixed count.
- Include polar/axis cases and longitude branches without demanding a uniform
  longitude error at the poles. The separate contraction theorem is required;
  a fixed-point identity alone does not imply convergence. Separate exact
  truncation error from group 12's roundoff/libm budget;
  global latitude, ellipsoidal height −12,000–100,000 m and the 1 micrometre
  height/reconstruction budget have owner approval for the conditional claim.
  Host samples cannot discharge the uniform primitive and arithmetic premises.

### 12. Qualified numerical and repeated-operation guarantees

Contract: [C-NUMERICAL-ACCEPTANCE](../spec/requirements/common/numerical-acceptance.md).
Use the [finite-precision certificates](../spec/verification/proofs/math.md#finite-precision-certificates)
with the [generated expression bounds](../../formal/lean/FormalESKF/codegen/ErrorBounds.lean).

For a new claim beyond the bounded host result:

- First select supported scalar/backend/compiler/macro profiles, magnitude and
  conditioning domains, time horizons and error budgets. Do not invent a universal
  accuracy guarantee for arbitrary finite inputs.
- Discharge the rounding premises of the expression-level bounds for admitted
  generated/dense operations; include overflow, underflow and input representation.
  Propagate SO(3) Taylor/trigonometric/normalization errors, solve residuals, geographic
  errors and binary64-to-binary32 conversion through the required operations.
- Establish the accepted repeated-step invariant or explicitly bounded drift.
  Exact PSD, floating symmetry, finite outputs and sampled numerical certificates
  are different claims. Conditional results must retain explicit deployed-libm and
  backend assumptions; a full proof of Eigen or every libm execution is not planned.

## Work that does not automatically need new Lean models

| Boundary | Appropriate work and roadmap owner |
|---|---|
| C++ statuses, NaN/signed-zero preservation, aliases, array writes, extraction and actual callback order | Current production-source ESBMC/contracts and native tests, T-34 through T-45. Use existing abstract temporal induction where it applies; do not translate every branch into a second implementation in Lean. |
| GNSS controls/quality, magnetic lifecycle, bias stability, diagnostics and configuration | State-machine/source evidence under T-39 through T-45. Add Lean only for a specific algebraic or unbounded temporal property that those claims need. |
| IMU/observation/context storage | Reuse `RingBuffer` and `ObservationHistory`; verify actual producer bindings, timing/profile premises and new compositions. An unresolved C++ storage proof is not an absent ring theorem. |
| Target CPU, stack, memory, scheduling, publication and controller behavior | Target/integration/resource evidence, T-49 through T-51; mathematical proof cannot supply measurements. |
| Rest, gravity approximation, magnetic model, noise independence, atmospheric validity and geographic operating envelope | Explicit physical assumptions and qualified data/experiments under the existing functional qualification tasks. A formal conditional equation cannot certify those premises. |
| Deferred features | No proof implementation for unapproved AHRS codegen, new sensors or new dynamics. Retain their existing deferred roadmap entries. |

## Completion and review rule

For each group, record a concrete property, its canonical requirement, executable
formula/owner, Lean model/theorem and assumptions. Reuse generic results first;
add only the missing model, specialization or composition. Review signs, frames,
state order, units, prior/endpoint selection and zero/boundary cases against both
specification and source. Do not change the estimator model merely to fit a proof.

When proof execution resumes, build with the pinned toolchain and warning policy,
inspect theorem dependencies for placeholders/custom axioms, and retain source/tool
identity. Generated artifacts must be reproduced through their generator. Respect
the [verification resource limits](../guides/verification.md#proof-execution-resources).
Update the map only after the intended declaration and scope exist. A completed
Lean group closes its mathematical obligation; related ESBMC, numeric, physical
and platform obligations remain open under their existing T-IDs.
