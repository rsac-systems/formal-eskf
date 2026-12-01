# INS startup

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

The `startup` selector checks the actual `InsStartup` implementation for
[R-INS-STARTUP](../../requirements/runtime/ins-startup.md). Its first acceptance
domain is binary64 with the fixed-array verification backend. Parameters,
pre-state, inputs and summarized arithmetic results retain their full IEEE
domains. Configuration checks do not assume that settings are already valid.
This component boundary does not establish complete session startup or approve
the caller-qualified initial-attitude/navigation routes.

| Boundary | Properties |
|---|---|
| Configuration and reset | Exact finite/positive domain, ratio and norm bounds, threshold-product overflow/underflow, copied settings, borrowed views, cleared filter and readiness. |
| Collection | Separate acceleration/angular periods and weights; first-sample bypass; input/arithmetic rejection; motion may update the filter without making a seed ready; inclusive readiness bounds. Separate and borrowed-filter inputs are both checked. |
| Gravity-derived seed | Readiness guard, force axes/signs, vertical-pitch roll gauge, half angles, scalar-first quaternion coefficients, normalization before covariance and first-failure propagation. |
| Supplied attitude | Finite positive NED variances, no second normalization, zero position/velocity/bias seeds and complete publication/failure frames, including an attitude borrowed from the output state. Unit-norm qualification belongs to the session caller. |
| Covariance construction | Ordered `R^T D R` transport, configured position/velocity/bias diagonal blocks, all cross-block zeros, all-coefficient finite rejection and state/P publication together; candidate/output alias included. |
| Arithmetic producers | Actual vector scaling/addition, ordered norm reduction, 3-by-3 products, scalar-first rotation coefficients and quaternion normalization/division, with input/output frames. |

Collection and seed harnesses use summaries at numerical function boundaries.
They check arguments, call ordering, complete successful outputs and preserved
outputs on failure. Their results are conditional on the separately checked
producer contracts. Unrestricted scalar root/trigonometric returns deliberately
retain failure paths; they do not prove the target math library's accuracy.
Comparisons preserve signed zero and NaN classification, not NaN payloads.
Covariance construction checks every coefficient. Seed publication uses an
independent arbitrary index over all 225 cells: universal quantification proves
the complete equality without duplicating large branch conditions per cell.
The production matrix and all input coefficients remain unrestricted.

`./tests/tools/test_esbmc.sh --startup` exercises reachable positive witnesses,
GCC/Clang unoptimized/optimized builds, and semantic mutations of production
configuration, collection, transport, seed and publication logic. A mutation
must fail at its intended assertion. A parse error or timeout is not detection.
These controls test oracle sensitivity and do not replace arbitrary-input proofs.

## Remaining composition

P05/P06 in the [runtime composition allocation](../runtime-composition.md)
retain common-epoch history/predictor seeding, all partial participant failures,
configuration/freeze and the actual ordinary/initial-prior callers. In particular,
component success cannot establish that a supplied attitude is normalized,
that all histories are seeded, or that no usable partial estimate escapes.

The [exact mathematical proofs](math.md), physical gravity-dominance assumptions,
floating-point covariance PSD/error bounds, deployment backends and target
execution costs have separate evidence boundaries. Finite rounded covariance
entries alone do not establish PSD or a navigation-quality guarantee.
