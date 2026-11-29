# Height aiding

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

[BarometricAltitude.lean](../../../../formal/lean/FormalESKF/BarometricAltitude.lean)
proves the first-layer pressure model's exact domain, monotonicity, inverses,
envelope and derivative using positive-base real power from `Scalar.lean`.
Cached scale/exponent correspond to T0/L and Rd*L/g. This does not establish
rounded-boundary acceptance, libm error or physical atmosphere accuracy.

The `barometric-altitude` selector executes the actual first-layer converter in
binary32 and binary64: construction, arbitrary reconfiguration, raw pressure and
supplied altitude, including output aliases. The oracle binds the profile's
ordered scale/exponent and inverse pressure-bound equations, interval intersections,
error precedence and every cached/output field. Failed settings replacement retains
the complete prior model. Raw pressure endpoints are inclusive and no second
altitude cutoff is assumed; supplied altitude is admitted against its own stored
inclusive bounds and copied without a power call. All owner/input fields and
individual power returns are unrestricted IEEE values. Configuration profiles
partition nonfinite parameters, finite invalid parameters and finite valid parameters;
all three are required, including arithmetic failures in the final partition.
Opaque callable power
results do not supply atmosphere accuracy, monotonic libm behavior or a uniform
error bound. `F-SCALAR`'s power profiles establish the checked wrapper and
StandardMath forwarding separately; the converter also executes that wrapper.
Native boundary/Decimal comparisons, exact Lean geometry and actual session
source/time/height-reference composition retain their separate scopes.

[HeightReference.lean](../../../../formal/lean/FormalESKF/HeightReference.lean) covers
ellipsoid/MSL conversion, the 10-second datum recurrence, local-level residual
sign and same-point offset transport. It reuses the existing affine-filter and
15-state observation models. Filter bounds concern admitted inputs, not true
geoid accuracy; geographic height derivatives, learned-offset bounds and whole
height-owner behavior are outside these new mathematical results.

The `height-datum` selector checks the actual binary64 `HeightDatum` owner:
constructor/reset, arbitrary pre-state update with finite-input/time/result failure
precedence, exact ordered first-sample or ten-second recurrence, both conversion
directions and input/output aliases. All IEEE inputs and uint64 epochs are
admitted to the harness; success establishes finite held separation and a strictly
increasing positive epoch. Rejection preserves every owned field and output.
Together with constructor/reset, these transition properties establish the held
state invariant. Preservation distinguishes signed zero and NaN classification,
not payloads. Exact round trips, common-shift invariance and convexity belong to
Lean's real-number model, not these rounded source identities. Receiver datum
compatibility, once-per-fix admission and geographic validity are caller obligations.

The `height` suite separates scalar/admission producers from the actual
`HeightAiding` source-processing, reset/recovery and public-update callers.
Owner profiles bind the explicit deployment settings and flat geometry. They
cover both sources, binary32/binary64, the complete 15-state
covariance, arbitrary numerical producer outcomes and shared read-only sample
arguments. They check barometer-before-GNSS order, prior-offset observation
construction, reference-only recovery authority, complete reset accounting,
validation precedence and joint owner/state/covariance rollback on failure.
Frames include copied settings, both raw event records and working reset vectors.
Completed process-owner revalidation remains missing for both sources and scalar
formats. The binary32 attempts timed out; the binary64 profiles are unresolved.
Passing the surrounding transaction, reset or scalar profiles does not discharge
these producer contracts, and no complete height-owner proof is claimed.
Geographic observations/resets retain native coverage only; they are outside these
source profiles. Migration requires completed same-baseline reruns, not inherited
results or merely refreshed source hashes.

Construction and initialization establish the chronological/control domain.
Actual admission, filter, stop, reset, recovery and update contracts preserve
its clocks, bounded warmup/filter, active-reference relationship and finite
nonnegative bias interval. Conditional preservation assertions retain the older
producer domains. Non-finite scratch bias values remain admitted; the public
update must reject them before commit. These properties do not establish a
numerical covariance invariant or physical sensor validity.

Acceptance requires all owner profiles and the matching actual bias,
reporting, library, admission/filter, navigation reset, vertical recovery,
bias-limit and generated correction/step dependencies. Summaries admit arbitrary
failure candidates and check exact prior receiver state and forwarded arguments.
Core state/quaternion/covariance premises remain caller obligations; a successful
owner result does not establish them independently.

The pinned [`height_source.py`](../../../../formal/cpp/esbmc/height_source.py)
adapter exposes a borrowed conditional sample through explicit reference returns
as a retained workaround for the earlier verifier's conditional-lvalue limitation.
Selection profiles check reference identity and complete read-only payloads,
including shared inputs. No reporting producer is replaced: the portable owner
returns raw events and the adapter owns `InnovationRatio`. Source pins,
reverse-comparison checks and native controls guard this reviewed
correspondence. Unknown source revisions fail generation. Neither this adapter
nor the qualified two-session library model proves target STL layout or ABI.

Base/transition preservation supplies owner induction through these contracts;
the source/model correspondence is reviewed, not machine-checked refinement.
Retain successful logs and named negative controls for the same baseline.
The [module caller obligations](px4-replay.md) connects owner results to output notification
and reporting. Deployed numerical accuracy and target timing remain separate.
