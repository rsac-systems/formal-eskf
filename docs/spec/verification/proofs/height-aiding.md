# Height aiding

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

## Exact scalar policy

[HeightBias.lean](../../../../formal/lean/FormalESKF/HeightBias.lean) models
ordered variance clamping, nonnegative process-noise growth and the
sensor-dependent upper cap on admitted offset updates. An update cannot increase
a prior already above its lower floor; a floor is allowed to raise a smaller
prior. The deadzone leaves nonpositive innovations unchanged and reduces positive
innovations by at most its nonnegative width, including zero and equality cases.
It models the residual after acceleration-fault limiting. Source eligibility,
gate/diagnostic ordering, elapsed-time policy, floating-point error and physical
ground-effect benefit are separate obligations.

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

## Flat source-processing boundary

The `height-process` selection allocates the current `HeightAiding::process`
owner and its producer dependencies. It covers barometer and GNSS in binary32
and binary64, with the fixed deployment settings, same-format height arithmetic,
flat geometry and complete INS state/covariance. Both values of the optional
barometer velocity-reset setting remain admitted. Configuration checks bind the
warmup count to the direct prediction period and maximum fusion delay; other
rate/integration profiles require their own qualification.

| Boundary | Required properties |
|---|---|
| Preparation | Actual origin-minus-Down prediction, complete Down Jacobian, prior-offset residual, precision-allowance failure precedence and unchanged outputs on failure. |
| Process owner | Exact admission/preparation/learning/reset/fusion/limiting/recovery order and arguments; source authority; complete state/P, owner and result frames. A later failure retains earlier writes instead of assuming whole-process atomicity. |
| Reset and recovery | Actual numerical-reset forwarding, optional velocity reset, reset/progress epochs, bias shifts and delta accounting, including failures after a successful position reset. |
| Admission/filter/bias | Source and calibration identity, receipt recency, timeout boundaries, finite bounded LPF, bounded warmup, bias variance domain and active-reference relationship. Non-finite scratch values remain admitted. |
| Library and reporting | Typed two-source storage, initialization/copy/self-assignment/iteration, complete raw diagnostics and attempt evidence, scoped minimum/maximum/any-of semantics and the separate reporting conversion. |

The process harness uses explicit producer summaries at actual function
boundaries. Numerical outcomes and failure candidates remain arbitrary; only
independently established producer postconditions may constrain them. Successful
prediction/preparation guarantees finite output, not accuracy or unconditional
success. Settings, precision, source epochs and all borrowed arguments retain
their declared frames. The six bias permissions are observed individually to
avoid an extra verifier-side `std::array` copy; production retains its actual type.
State/P expectations select the actual final producer directly. Covariance
comparisons group all fifteen coefficients of each row into one conjunction;
every row remains checked, with signed zero retained and NaNs compared by class.
This changes query grouping, not the input domain or the required write footprint.

Acceptance requires all source/scalar owner profiles and matching preparation,
admission/filter/bias, reset/recovery, frame-height fusion, bias-limit, reporting
and storage dependencies. Frame-height fusion uses the arbitrary-Jacobian core
path; it must not be described as a specialized vertical-position generated
correction. Required core correction/reset and backend contracts remain explicit
dependencies. An owner result alone does not establish numerical state/covariance
invariants, physical validity, target library accuracy or runtime timing.

`./tests/tools/test_esbmc.sh --height-process` supplies positive controls reachable
under the declared producer summaries, intentional prior-bias/diagnostic/covariance/
authority/startup defects and native harness witnesses.
These qualify sensitivity of the oracle; they do not replace arbitrary-input
proofs. Full results, identities and required dependencies are acceptance evidence,
not an exit-zero label or the inventory printed by `--list`.

## Session geographic preparation and reset

The `session-height` selector binds the direct binary64 session backend to the
actual height dispatch and estimated-point frame preparation. Dispatch keeps flat
height, an initialized MSL datum, an explicit relative ellipsoid anchor and a
missing-reference error distinct, in that order. Geographic preparation consumes
the original estimated position, converts through ECEF, creates a separate
estimated-point tangent frame and converts the working-to-observation transform
with the owner's unchanged precision settings. Each producer may fail; only the
last successful conversion publishes the requested transform.

Geographic height reset checks both source selections and every first-failure
stage, including full success. The disjoint stages cover all status triples;
all prior and numerical reply values remain arbitrary. It forwards the
predicted-minus-measured Down coordinate, vertical variance and original norm
threshold to the separately verified rigid-frame reset. Successful recovery
transports both source offsets, records the actual Cartesian position delta and
advances only the specified reset/progress fields. A failure retains state/P and
records the reset attempt and status; this does not assume whole-owner rollback.
The supplied numerical result may be arbitrary, so these source contracts do not
establish finite bias, covariance positivity or accurate height. The outer update
must validate its candidate before committing it.

Acceptance requires the matching height-observation, datum, geographic conversion,
precision and [navigation reset producers](ins-geography.md). Their summaries
retain arbitrary outcomes and permitted scratch writes. These local results do
not close the current source process, geographic recovery or public height update;
those remain explicit session-composition dependencies. Legacy flat owner proofs
are not automatically inherited by this session backend.

## Session source processing and height covariance

`session-height-process` includes the same-session constructor/initialization,
fixed-period timing configuration and both source query contracts. These establish
the owner base case and bind its consumers before the transition arguments below.

The selector also checks the actual `HeightAiding::process` body with the
binary64 session backend, both sources, and both flat and geographic geometry.
These source-process invariants retain the explicit deployment settings in
`height_proof::parameters()` and cover both velocity-reset permission values.
They do not establish these numeric/control invariants for arbitrary runtime
configuration. Unrestricted public-owner frames and settings forwarding require
their separate producer contracts.

The flat path consumes `P(2,2)`. The geographic path forwards the complete
predicted Jacobian and original covariance to `H P H^T`; its two product results
are independent arbitrary IEEE summaries. Every input coefficient, the transpose,
product order and the projected variance's finite/nonnegative admission are
checked. The suite also registers the matching 1-by-15 covariance product,
1-by-15 scalar reduction, flat prediction/observation preparation, admission,
stop, filter, and flat reset/recovery producer instantiations. These retain their
existing source contracts and chronology premises.

Geographic recovery has separate source profiles for both height sources. They
retain arbitrary partial height-reset writes, then check post-reset height/bias,
optional zero vertical velocity, prepared frame/variance forwarding and complete
state/P/owner/result effects. A later failure retains earlier candidate changes
for the outer update to reject; recovery itself is not an atomic transaction.
Conditional postconditions also check chronological/control-domain and retained
configuration composition when the reset producer supplies those same contracts.
No invariant is assumed for arbitrary child writes. Matching reset evidence and
public-update induction remain required.

Prediction, admission, filtering, bias learning, reset/recovery, fusion and bias
limiting retain their separate producer contracts. The caller checks that the
observation uses the prior bias, bias learning uses the projected height variance,
and the same borrowed geometry reaches prediction, reset and recovery. Numerical
reset, first-source activation, rejected correction and partial producer failures
remain separate outcomes. Complete owner, result, state and covariance frames are
checked under the declared chronology and control-domain premises; successful
whole-update publication remains the public owner's responsibility.

The session native controls include distinct non-axis Jacobians and projected
variances different from `P(2,2)`, invalid projected variances, all processing
phases and named mutations. Legacy flat binary32/binary64 controls exercise the
shared oracle. These are source-binding controls, not numerical-height accuracy,
PSD or physical-observability guarantees.

## Current session height transaction

The `session-height-update` profiles execute the current `HeightAiding::update`
body for GNSS fusion, reference-only and disabled authority. They check time,
receipt and health admission before processing; the receipt generation and
previous source result determine exactly which barometer/GNSS processing calls
occur. Context, settings, geometry and numerical-reset permissions are forwarded
to their declared producers. Reference-only GNSS can establish missing height or
retain an established local height; it cannot perform continuous GNSS correction.

Child processing and reference resets may return arbitrary partial candidate
writes, including failure. The outer transaction retains the original owner,
state and every covariance coefficient on failure. Only attempt evidence survives;
success/reset reporting is cleared. Successful state and covariance publication
must equal the last accepted source/reset candidate, or the original values when
no producer changed them. Publication requires both finite bias records and
advances the filter epoch. The samples and bias permissions are
borrowed read-only. These profiles do not assume calibrated noise, positive
covariance or numerical convergence.

The actual stop/admission bodies remain in this caller. Bias prediction, source
processing, reference height prediction and reference reset retain matching
producer obligations. Conditional postconditions connect the published chronology,
control domain and unchanged configuration to the consumed source/bias contracts
under the fixed deployment settings. No successful-child or valid-result premise
is added to the arbitrary summaries. Initial owner validity and matching producer
evidence are still required for induction across calls. This check does not
establish numerical accuracy or the enclosing session output/history transaction.
Native controls target receipt clocks, missing or premature publication, repeated
numerical-reset permission and GNSS authority. They support oracle sensitivity,
not exhaustive source verification.

## Source binding and remaining composition

The pinned [`height_source.py`](../../../../formal/cpp/esbmc/height_source.py)
`--library-only` mode substitutes only the qualified standard-library model
names in the current source. It verifies exact occurrences and reversal, retains
all function bodies and records source/generator/output hashes. Private-field
exposure and the finite-member alpha rename are harness instrumentation. Unknown
source revisions fail generation. Scoped storage models preserve logical values;
they do not qualify target STL layout or ABI.

The historical `height` public-update/selection extraction retains its separate
pin and remains fail-closed. The current direct-session public update, geographic
preparation and source processing are allocated above; no legacy result is
silently promoted to those contracts. Enclosing session output notification and
adapter publication require their matching
[runtime composition obligations](../runtime-composition.md#p04-height-source-processing).
Base/transition invariants are conditional on their producer contracts; reviewed
source correspondence is not machine-checked Lean-to-C++ refinement. Retain
successful logs and named negative controls for the same baseline.
