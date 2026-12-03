# Bias stability qualification

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

The allocation follows [R-BIAS-STABILITY](../../requirements/runtime/imu/bias-stability.md)
and its [profile](../../profiles/bias-stability.md). The monitor qualifies an
existing estimated bias for reporting; it neither estimates that bias nor gates
its use in prediction. Physical accuracy and downstream calibration adoption are
outside this source boundary.

## Monitor transitions

The `BiasStability` source methods use the fixed-array startup proof backend in
binary32 and binary64. Constructor/reset establish zero qualification and the
explicit source identity. Pause removes only the eligible predecessor. Readout
returns the current record by const reference without mutation.

Update checks stale/duplicate epochs before numerical evaluation. Accepted
evaluation advances the distinct estimate/evaluation epochs, applies takeoff
clearing first, then distinguishes invalid candidates, valid learning pauses,
out-of-band reanchoring and eligible accumulation. Duration saturates without
wrapping; equality at the stable threshold is not stable. Unknown or regressed
epochs cannot earn additional time. Invalid qualification clears its anchor
only after nonzero accumulated duration; source identity and consumed epochs
remain available for source binding and duplicate rejection.

The reachable invariant is established by construction/reset and preserved by
pause and update: estimate time does not exceed evaluation time, the optional
eligible predecessor does not exceed that time, learning implies the predecessor
is the latest evaluation, and stable is equivalent to duration strictly exceeding
the profile threshold. Arbitrary owner bits are not silently treated as reachable.
Rejected updates retain the complete record.

Bias, variance and condition inputs have independent storage, matching the session
caller. These frames do not extend to a caller borrowing the monitor's own anchor
as an update argument. Equality preserves signed zero and compares NaNs by
classification; no padding or NaN-payload identity is claimed.

The caller executes the actual subtraction and checks every norm input coefficient.
Its norm summary admits arbitrary IEEE returns without changing the input. A
separate producer executes the actual norm wrapper and backend, records the exact
ordered squared-norm argument and forwards an arbitrary scalar-root return. Both
profiles are required in each scalar format; the summary alone is not acceptance. This
checks classification and transitions for the returned distance, without assuming
numerical success. Correct Euclidean distance and nonfinite-argument propagation
depend on the matching scalar/backend implementation; arbitrary root returns do
not prove either property. Initializer-list extrema and permission traversal use
separately qualified sequential library models, with native agreement and named
negative controls. Extrema require finite operands at the call boundary; monitor
queries assert that premise for arbitrary inputs instead of assuming it. The
standalone library qualification uses only that admitted operand domain.
The production permission predicate is pure: its Boolean result and input frame
do not depend on library traversal choices. The model traversal/call-count checks
qualify that model, not a universal standard-library callback-order guarantee.
Library-model correspondence is reviewed, not a proof of all standard-library
implementations.

## Session composition

The caller binds the same binary64 backend and the direct-input deployment layout.
`update_bias_stability` requires a fresh completed idle estimate, evaluates the
two independent monitors in order, forwards their exact bias references and
diagonal covariance blocks, and consumes the completion watermark once. The
evaluation clock comes from the latest admitted IMU; the estimate clock comes
from the completed delayed update. Common fault/health/tilt/hold/takeoff evidence
and each sensor's enable, limit and learning permissions retain their actual
source. Unknown land context retains the previous in-air latch.

Each monitor may independently accept or reject. The caller retains accepted
results, preserves rejected results, consumes hold evidence once and leaves the
ESKF state/P and estimate clocks unchanged. Matching monitor producer results
are required; the arbitrary successful-result summaries do not prove monitor
equations themselves.

Source handoff checks the actual `admit_imu`, numerical bias reset and monitor
reset bodies. History preflight/insertion are producer boundaries with exact
receiver/input/arrival checks. Their independent Boolean results overapproximate
the history contract; no assumed success or preflight/push consistency hides a
caller failure path. Source markers, monitor identities and completion consumption
change only at the admitted handoff boundary. Only the affected monitor clears.
The rest chain breaks without changing stationary-update results. An earlier
successful numerical bias reset is retained if a later insertion fails; there is
no transaction-wide rollback claim. Unchanged identities do not repeat the reset.

History storage/copy/admission proofs remain dependencies. The caller does not
inspect ring payload after the history boundary. Numerical state/P and history
metadata remain actual typed storage. A caller-only result does not establish
the history producer contract.

Initialization/seed and fusion completion supply the other lifecycle boundaries:
seed clears both complete monitor records; completion pauses a skipped monitoring
interval without losing retained qualification. Their exact current source,
profile and producer evidence must be reconciled with these monitor queries.
No acceptance is implied merely because a related harness exists.

Integrated IMU, PX4 publication/VehicleIMU consumers, physical bias accuracy,
deployed backend/libm internals and target resource qualification remain separate.
