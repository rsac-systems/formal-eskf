# INS geographic frames and datum producers

[Proof index](README.md). The `session-frames`, `session-geography` and
`session-output-rebase` selectors allocate the direct binary64 session's geographic
operations. They retain the [startup profile](ins-startup.md#common-seed-transaction)
and the [composition plan](../runtime-composition.md) dependency rules. This document
specifies the proof boundary; identified execution results establish acceptance.

## Observable contracts

| Owner | Required property |
|---|---|
| Navigation frame | Distinguish known axes from an attached working origin. Prepare new state/P and the fixed-reference transform without publishing them; commit only a prepared candidate and advance its generation once. |
| Geographic lookup | Convert the specified working Cartesian point through ECEF, stop at the first failed producer and preserve output on failure. Direction-only observations use rotation without inventing a position anchor. |
| Height datum | Use the ellipsoid/MSL pair with its source time, maintain the datum anchor and reject invalid or stale updates. Do not substitute terrain height for either height convention. |
| Frame admission | Keep domain, trigger, time/age, datum-distance and rotation decisions distinct, including equality boundaries and frame-conversion failures. |
| Body output | Apply the IMU-to-body lever arm and rotational velocity term before geographic conversion. Keep local, geographic and attitude-only fallback output distinct. |
| Fixed-reference output | Project the geographic body point into the original consumer map; select MSL or ellipsoid height consistently and retain the reference origin. |
| Covariance output | Use every coefficient of the requested covariance block, including cross terms. Attitude uncertainty changes the body tangent basis before projection. |
| Output history rebase | Prepare transformed history and tracking errors before publication, preserve unrelated parameters/biases and consume prepared scratch once. Failed preparation may change scratch but not visible history. |

The frame objects, scalar values, producer outcomes and original outputs are
symbolic within each registered contract. Covariance block starts cover every
admitted three-axis block. Retention oracles capture values before execution;
comparing two objects only after execution would miss correlated writes.
Independent and owner-resident datum/frame inputs are checked separately.
IEEE frame equality preserves signed zero and NaN classification, not NaN payload
or padding bytes.

## Fixed consumer map

The spherical projection profiles execute origin setting and projection
with the binary64 scalar backend's pi and absolute value. Trigonometric
observers check arguments and return independent results. The origin
check covers cache, reference epoch and degree accessors. Projection
allows arbitrary cached values, including both sides of the dot-product
clamp. The angle is in [0, π] and its sine must be positive for a positive
angle. The zero-angle branch uses unit scale. Both oriented components
are checked through final binary32 narrowing.

The GNSS displacement and geographic output profiles supply the caller
side of this contract. They use the previous fix and fixed publication
reference respectively. These checks do not qualify the math library,
prove geographic admissibility or bound projection distortion.

## Producer allocation

Session-type profiles reuse the actual precision conversion, quaternion/frame
rotation, frame-observation, height-datum and local-NED initialization/rotation/
position implementations. Their backend and scalar-call model match the session;
an earlier result for another backend is not silently reused. The caller checks
argument identity, units/frame selection, ordering and each producer's status.
A summary admits every result and scratch change allowed by its producer contract.

The `session-coordinate` origin-candidate producer checks the seven-stage
preparation chain from the original working point through ECEF and the new
tangent frame to transformed state/P and its quaternion. It preserves
transform direction and precision arguments, stops at the first failure
and retains earlier successful scratch changes. Borrowed inputs must be
disjoint from this workspace; preparation never publishes into them.

The session-type height-reference producer checks the complete two-source
transaction, including the actual offset transport and binary64 identity
conversion. Only initialized offsets and the origin may change. Empty sources
still require valid height transport; any failure preserves the complete owner,
including bias variances, LPF data, source identity and real progress clocks.

The ECEF inverse and geographic scalar-library calls retain their separate
source/numerical obligations. Caller routing does not establish inverse convergence,
physical Earth-model accuracy, deployed libm accuracy or a numerical error bound.
[Mathematical proofs](math.md) and [origin rebasing requirements](../../requirements/runtime/origin-rebasing.md)
remain separate evidence and behavior owners.

The output rebase allocation checks the actual extracted preparation prefix,
per-record transformation, preparation suffix and commit body. The actual sample
transform is a separate producer: it checks all affine position/velocity equations,
metadata preservation, finite-coordinate admission, quaternion composition and
failure writes. Its extracted body replaces only the read-only owner threshold
with the matching scalar argument. Native controls compare the complete production
loop as well as the extracted contracts.

The per-record caller checks the exact copied sample, transform operands and
configured threshold, propagates the producer outcome and advances the cursor
only after success. Its summary permits arbitrary position/velocity results on
both outcomes, preserves metadata and retains the old attitude on failure; no
successful outcome or finite reply is assumed. Acceptance requires the actual
sample producer as well as every caller position. This avoids repeating the same
numerical equations across physical storage positions.

Every physical history position and every retained slot is included, including
inactive storage. Complete record frame assertions group the same typed fields;
numerical assertions remain separate. The loop uses the established bounded ring
metadata/cursor invariants. Source extraction checks and native complete-loop
controls support correspondence but do not independently prove a compiler
transformation. History publication and quaternion composition require matching
[output producer](output-predictor.md) and SO(3) evidence. These contracts use the
direct session's configured threshold and disjoint transform inputs. Integrated
input profiles are not included here.

## Session navigation recovery dependencies

The `session-navigation` selector binds navigation recovery and rigid-frame reset
producers to the direct session's binary64 fixed-array backend and generated
correction profile. Frame velocity uses its supplied innovation and complete
Jacobian; it does not subtract the prior velocity again. Frame height retains
its nonnegative deadzone and the existing vertical-acceleration exception.
Diagnostic construction, vertical innovation limiting and the final correction
are separate obligations. The correction summary permits failure and requires
matching [correction and solver producers](math.md).

Selected-axis reset checks cover the actual validation, replacement, variance
floors and decorrelation rules. The enclosing frame reset checks forward rebase,
selected recovery and backward rebase in order. Intermediate scratch may change
on failure; live state, covariance and reported delta remain unchanged until the
backward rebase succeeds. Invalid groups and non-finite inverse translations
retain their explicit failure precedence. Unselected delta axes are zero on
success; this is a rigid-coordinate recovery, not a new sensor measurement.

The actual rebase producer supplies the backward call's failure-preservation
premise. Its frame-quaternion branches, rotation-matrix rows and matrix products
are registered with matching types. Quaternion construction/composition, scalar
roots, complete covariance finite/symmetry checks and remaining product shapes
retain their separately allocated producers. Every dependency must have accepted
source/configuration evidence before claiming this caller graph closed. Exact
geometry and covariance transport have separate Lean proofs; these source
contracts do not establish floating-point orthogonality, positive definiteness,
physical frame accuracy or deployed-library qualification.

## Controls and limits

Native controls exercise GCC/Clang and debug/optimized builds. Mutations must fail
the named semantic assertion: wrong transform direction, omitted cross terms,
incorrect datum selection, changed inputs, early publication, stale preparation,
incorrect history cursor or tracking-integral publication. Source-pin rejection,
compile failure and timeout are not successful semantic negative controls.

The matrix finiteness oracle uses a distinct function name so the verifier cannot
replace it with the unrelated scalar C `finite` intrinsic. Its complete body and
native non-finite cases remain part of the reviewed tool/source boundary.

These producer results do not establish the coordinated session transaction or
actual PX4/replay invocation. Those require their own caller evidence, including
all main/output participants, unchanged consumer reference and source epochs.
Numerical bounds, repeated-step invariants, target execution and physical sensor
validity remain separate acceptance obligations.

## Continuity basis

The direct session uses the delayed position and velocity with the
current output time for frame admission. The basis check allows every
admission reply and compares all nine coefficients. It requires identity
when unattached or when either the domain or frame check fails. This
connects the frame query to the continuity, capability and height callers
that consume a supplied basis. Their subspace checks do not establish
the accuracy of the geographic transformation.

## Output validity

The session control check binds the complete capability reply to the
request time and evaluates actual output readiness, source generations,
lifecycle state and aiding timestamps. A nonfuture output must be younger
than the maximum age. Healthy output triggers both frame checks at its
epoch. Velocity support can survive lost position axes. Dead reckoning
uses the separate inclusive aid-age window at the delayed horizon.

The check covers the validity flags and preserved capability metadata
for arbitrary frame and capability decisions. Public channel masking,
body preparation and delivery remain separate.

## Body publication

The direct binary64 preparation wrapper takes an arbitrary body candidate.
Success publishes the complete typed result. Failure preserves the prior
destination, including all five epoch fields, local and geographic values
and availability. A new failure latches the preparation operation once.
An existing fault is retained even when the candidate succeeds. This
check does not grant permission to publish a faulted session to a consumer.
