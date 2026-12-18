# INS feedback, resets and capabilities

[Proof index](README.md). The `session-feedback` selector allocates the direct
binary64 session operations below. The [composition plan](../runtime-composition.md)
owns profile restrictions and dependency acceptance. This boundary records
properties and premises; execution reports establish which allocations passed.

The profile instantiates the binary64 fixed-array session backend, direct input,
barometer-enabled layout and ground-effect-disabled storage used by
[INS startup](ins-startup.md#common-seed-transaction). The `session-output-prediction`,
`session-output-feedback` and `session-output-reset` selectors reuse the output
producer harnesses with this exact backend and its scalar-call model. Existing
non-integrated binary32/binary64 output profiles retain their separate identities.
The scalar-call records are per-query proof instrumentation. Per-record reset
and history contracts permit independent scalar outcomes at each loop iteration;
they do not require a two-call recorder to span the complete history. Native
complete-loop controls use a separate recorder large enough for all 64 records.
Those controls support source correspondence, not execution of the exact
instrumented session backend across the whole loop or deployed-libm accuracy.

## Observable contracts

| Owner | Required property |
|---|---|
| Reset reporting | Equal or exactly opposite quaternion tuples give an identity delta. An explicit attitude request still counts. Otherwise only a resolved current-output rotation can trigger an attitude notification or the rotation-dependent lever-arm path. Accumulate same-epoch changes and retain unrelated report groups. Unsigned counters use C++ wraparound. |
| Output reset routing | Select requested attitude, position and velocity changes; prepare the current/history owner before publishing the matching reset report. A child failure cannot be reported as a successful reset. |
| Heading reset | Preserve admission and producer order, including unattached local-gauge rotation and realignment. Stage main state/P, heading, tilt and continuity before publication. Keep lifecycle completion and output failure distinct from main-state preparation. |
| Numerical continuity | Apply translation/heading guards and velocity limiting in their declared order. Preserve earlier committed interventions when a later independent operation fails. Numerical regularization must not become evidence of real sensor recovery. |
| Affected subspaces | Use the active basis columns, strict resolution threshold and full-rank shortcut. Insertion retains both ordered orthogonalization passes; transformation stages every selected column before publishing the new subspace. |
| Recovery | Remove or transform only the observed position/velocity directions. Rebase both provenance subspaces together and advance their frame epoch only on success. |
| Bias permissions | Derive permissions from the actual continuity and inertial-health owners. Do not infer that a disabled numerical intervention is a physical motion measurement. |
| Capability and output reports | Preserve independent initialization, measurement support, age, uncertainty, regularization and fault reasons. Forward the real frame/reference and assessment epochs without manufacturing availability. For an attached frame, query the delayed and current estimates once each at the output epoch. Either datum rejection withdraws MSL availability and aiding without withdrawing relative height or attitude on that basis. |

Inputs, producer outcomes, counters and floating-point coefficients remain
symbolic within each registered contract. Private subspaces require rank at most
three; their initialization and successful insertion/transform contracts establish
this premise for callers. Result equality distinguishes signed zero and preserves
NaN classification, not NaN payload or padding bytes. These properties do not
establish orthonormality error bounds or physical observability.

For large covariance snapshots, a passive witness independently quantifies a row
and column over all 225 coefficients. It does not choose a production branch,
producer result or retained state. Native controls compare the complete matrix and exercise the selected-coefficient
observer. Translation's symbolic oracle stores only that selected expected
coefficient; source storage, producer covariance results and writes retain all
225 coefficients. The observer does not change the algorithm or substitute a
single-cell production backend.
A witness result is accepted only with the complete row/column domain and its
actual canonical arguments.

## Exact covariance-protection mathematics

[CovarianceGuard.lean](../../../../formal/lean/FormalESKF/CovarianceGuard.lean)
connects the direct projected covariance column to the transformed-basis gain.
The orthogonal basis and mask premises are explicit. A retained selected axis
with `R = 10s` has posterior variance `10s/11`. Every protected row group with
zero effective gain retains its entire principal covariance block; cross blocks
are not discarded. A zero residual gives zero correction. PSD follows from the
existing Joseph theorem for PSD prior and noise, with the actual constrained gain.

The Down-only heading gain has the declared scalar effect for unit Down and
zero effect on orthogonal tilt rows and zero-supported translation/bias rows.
The same protected-block theorem applies. These are exact algebraic properties,
not physical aiding, heading alignment, IEEE PSD guarantees or evidence that
runtime provenance has been cleared correctly. [ContinuityGeometry.lean](../../../../formal/lean/FormalESKF/ContinuityGeometry.lean)
models the stored direction columns. An exact orthogonal rebase preserves their
coordinates, nonzero span and orthonormality. Recovery removes the actually
observed row space, preserves unobserved directions, is idempotent and commutes
with a frame change. Its entry formula matches the selected row-outer-product
sum. Every finite committed guard prefix preserves PSD and any protected
principal covariance under the stated noise/effective-gain premises.

The source's two-pass Gram-Schmidt has a nonzero rank resolution. A projected
residual at or below that threshold may be discarded; exact span preservation
is therefore not asserted for arbitrary nearly dependent recovery inputs.
Source checks establish the actual threshold/order/publication behavior;
orthonormality and discarded-component error bounds remain numerical
qualification obligations. The exact geometry does not clear real-aiding clocks
or heading provenance by itself.

## Complete partitions

Subspace insertion covers each of the four admitted ranks, with arbitrary basis
and direction coefficients and arbitrary scalar-norm returns. The norm producer
checks the actual three-coefficient reduction, scalar dispatch and returned value;
scalar accuracy remains a separate boundary. The ordered projection oracle is
pure and evaluated independently of admission, but only admitted source calls
may consume it. This removes conditional expression duplication without assuming
finiteness, success or orthogonality.

Velocity-provenance recovery covers each three-axis selection mask and every
first failing producer position, plus its all-success path. Earlier calls are
successful only within that partition; the union covers all independent failure
results and permitted scratch changes. The counters, order and final owner remain
checked in each partition. This is a bounded operation, not a whole-session
reachability invariant.

Translation is split at the original outer loop. The source-pinned extractor
retains the complete admission, attempt stamp, six-iteration control and axis
body. The axis contract checks all guard and provenance outcomes before publishing
one complete covariance/subspace result. The loop contract admits arbitrary axis
failure or successful publication, preserves earlier commits and stops at the
first failure. No covariance coefficient or valid input is removed. Native
controls exercise both the production function and extracted composition against
an independent sequence oracle. This is reviewed source correspondence and
contract composition, not a machine-checked C++ transformation theorem.

## Producer boundaries

A caller summary is an overapproximation of its named producer. It preserves
argument identity, input/output aliases, status precedence and the write footprint
required by the caller. Failed producers may change scratch where their real
contracts permit it; a successful status is not a premise that a numerical or
geographic result is accurate.

- Covariance admission checks finite coefficients, symmetry and nonnegative
  diagonal entries; it does not prove PSD. Translation and heading guard callers
  check all input admission, threshold, gain constraints and result publication,
  including both covariance aliases. The matching correction-publication body
  checks product/Joseph/finish dispatch, finite-result rejection and output
  retention. Numerical products and Joseph/finish summaries keep their separate
  typed producer and numerical obligations.
- Core correction, heading alignment, bias limiting and velocity limiting retain
  their numerical producer contracts. The session backend is not automatically
  interchangeable with an existing core solver backend.
- Output preparation, feedback, history commit and reset use the
  [output-predictor boundary](output-predictor.md). The direct session has 64
  physical history/workspace positions; matching scalar/backend and parameter
  profiles are required before composing those results.
- Geographic admission, body output and origin attachment retain their frame/datum
  producer obligations. An arbitrary supplied `BodyOutput` checks caller behavior,
  not geographic accuracy or a real sensor's qualification.
- The `session-coordinate` heading and tilt producers check coordinate-only
  events. Tilt may refresh variance without acquiring or clearing alignment.
  Heading reexpresses retained force, clears obsolete angular history and
  requests reseeding without changing its real-consistency qualification.
- Magnetic lifecycle, heading, tilt and continuity owners require their actual
  matching source contracts. A covariance guard must leave heading marked as
  regularized until qualified real-aiding recovery clears that provenance.

## Controls and claim limits

Native source controls cover both GCC/Clang and debug/optimized execution. Named
semantic mutations must fail the intended assertion, rather than merely failing
compilation or a source pin. Canonical ESBMC execution uses qualified reference,
copy and IEEE models under the repository's resource limits.

Complete transaction acceptance requires matching producers and actual caller
premises. Local source results alone do not establish whole-session reachability,
all optional layouts, deployed library correctness, libm error bounds, physical
navigation accuracy, concurrent publication or downstream flight-mode behavior.
