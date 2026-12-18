# Numerical Architecture

## Scope and requirements

The numerical core composes scalar, fixed-size linalg, SO(3) and ESKF operations.
It owns no clock, sensor qualification or publication. Follow the layer contract.

## Backend boundary

The ESKF algorithm depends on a compile-time backend:

~~~text
EskfCore<Linalg>
    |
    +-- EigenBackend<float>
    +-- EigenBackend<double>
    +-- Px4MatrixBackend<Scalar>
    +-- VerificationLinalg<Scalar>
~~~

ESKF equations use shared operations above the backend. The names above are schematic, not a required `EskfCore` class or an exhaustive backend list; backend selection is independent of the INS/AHRS configuration. The actual ownership and source layout are in the [architecture specification](overview.md#current-implementation-and-ownership).

## Minimal backend surface

The required minimum is:

~~~text
storage and scalar types
zero initialization / coefficient access
add / subtract / negate / scale / divide
matrix-matrix multiply
matrix-vector multiply
dot / squared_norm / norm
transpose
SPD solve
~~~

Identity, row-major construction, blocks and segments are shared operations
implemented through these primitives. Everything else should be shared code
above this surface.

Geographic runtime owners additionally require the backend's `rebind<double>`
type alias. It selects the same backend family for binary64 geometry; it does not
add run-time dispatch or promote local state/P operations. Core-only backends do
not need this geographic-runtime capability.

## Verification boundary

Backend conformance and differential tests do not prove external backend internals.
Source proofs with the fixed-array backend remain conditional on the matched scalar
and linalg contracts. INS/AHRS and numerical modes are explicit configurations.

## Numerical premises and proof readiness

[C-INPUT-DOMAIN](../requirements/common/input-domain.md),
[C-NUMERICAL-PROFILE](../requirements/common/numerical-profile.md) and
[C-NUMERICAL-ACCEPTANCE](../requirements/common/numerical-acceptance.md) own the
required domains and residual policy. The [T-48 host profile](../verification/numerical-host.md)
bounds covariance roundoff over a finite trace and checks the stored matrices
separately. A bounded negative direction cannot satisfy a caller requiring PSD.
The [certificates](../verification/proofs/math.md#finite-precision-certificates)
add no runtime check, tolerance, repair policy or supported deployment.

| Property | What the implementation establishes | Remaining premise / evidence owner |
|---|---|---|
| Finite values and failure frames | Each checked operation validates its consumed inputs and results, with its documented failure/alias boundary. Unchecked arithmetic and read-only views have different contracts. | Actual source profiles establish these checks and frames, including non-finite/overflow paths. A caller may use only the postconditions proved for that operation. |
| Symmetric PSD covariance | Prediction/correction/reset use the specified real-algebra transforms; finite checks and symmetry cleanup do not establish PSD in floating point. Positive diagonals alone are insufficient. | Seed and each subsequent writer must establish the next consumer's domain. A singular prior can yield a negative direction after rounding. Repeated PSD claims require a margin or direct evidence at each step. |
| Unit attitude | Prediction checks its prior squared-norm residual; checked normalization validates its own domain/results. These are different obligations. | SO(3) numerical evidence must establish the required post-normalization residual for the selected domain/format and its preservation through each writer. Finite coefficients alone cannot close the next prior check's premise. |
| SPD solve and conditioning | The shared solve checks finite inputs, exact symmetry, factorization status and finite output; no condition-number or pivot-size cutoff is imposed. | A numerical claim needs admitted matrix scales, conditioning and residual/forward-error bounds for the actual backend. A failed factorization remains an ordinary status path in source proofs. |
| Scalar/libm results | Existing wrappers check and forward results; proof summaries admit the outcomes allowed by their qualified contracts. | Target libm accuracy/range bounds and compiler/FPU semantics need identified dependencies. Arbitrary-return source proofs establish routing/frames, not trigonometric/root accuracy. |
| Rounding and subnormals | Current IEEE source profiles model per-operator round-to-nearest/even and preserved subnormals. | The embedding build establishes flags/environment. FTZ/DAZ, contraction and portability without subnormal dependence require separate evidence; normal-range input limits alone do not bound every intermediate. |
| Geographic conversion and output | Checked conversions preserve failure outputs and enforce their declared cast allowance; frame and history transactions retain their own boundaries. | T-47 owns inverse convergence and geographic numerical bounds. T-09 owns the operating envelope. T-48 checks host samples. A cast allowance does not bound preceding geodesy, fixed-map distortion or current-output covariance error. |
| Sensor/noise validity | Runtime checks declared timing, source and eligibility rules. E-NOISE retains its per-sample and density units. | Adapters/profiles establish physical units, bandwidth, correlation, timing and model validity under T-10/T-14. Software eligibility is not independent evidence of rest, gravity-only force or calibrated noise. |

For every proposed claim, choose its actual dependency boundary before execution:

- **Source/status/transaction:** retain unrestricted values and fallible producer
  outcomes where the body does not need stronger premises. Check the production
  rejection and commit behavior. Missing physical accuracy need not block this
  claim, but missing source-producer frames still do.
- **Exact mathematics:** state the mathematical domain and reuse the corresponding
  Lean theorem. Its real-valued result is not a floating implementation postcondition.
- **Floating numerical property:** require the operation, input domain, units,
  scalar/backend/environment, residual definition and justified bound before
  accepting the result. If any is absent, retain that specific claim as open;
  do not substitute finite tests or a caller success assumption.
- **Repeated-step or deployment property:** additionally establish initialization,
  invariant preservation, actual producer/consumer composition and the selected
  mission/target premises. Local transitions cannot establish their own reachability.

The immediate T-40 selected-IMU handoff needs valid ring metadata, source-owner
correspondence and single-writer/view lifetime, not finite payloads, PSD P or
accurate libm. Its proof must therefore retain arbitrary stored IEEE payloads
instead of assuming the unresolved numerical invariants. A later numerical
consumer checks or separately requires its own domain.

If a required numerical bound cannot be established for the intended profile,
retain the failing domain/counterexample and identify the affected caller. A new
pivot cutoff, covariance repair, tuning change or revised model is a behavior
decision, not proof infrastructure. Resolve it through specification review;
continue independent obligations without weakening the original claim.
