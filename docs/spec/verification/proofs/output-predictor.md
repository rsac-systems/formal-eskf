# Output predictor

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

## Exact tracking algebra

[OutputPredictor.lean](../../../../formal/lean/FormalESKF/OutputPredictor.lean)
parameterizes the attitude rate gain, both period-filter weights and the
translation integral gain. Its fixed-period/bounds theorems require nonnegative
weights whose **exact-real** sum is one. The C++ rounded sum check alone does not
establish that premise. The original deployed constants remain specializations.
The PI equation uses the updated integral; its linearity permits coordinate
transport with a common linear map. These identities do not establish nonlinear
tracking stability, rounded error bounds or complete history/rebase composition.

## Source contracts

The portable predictor copies explicit numerical/tracking parameters. Direct-mode
source profiles bind the deployed values and 64-slot history, including complete
parameter and rebase-candidate preservation/cancellation frames in ordinary
operations. Rebase prepare/commit remains separately covered by native tests;
these source profiles do not prove that coordinated transaction or qualify other
settings. Full acceptance still requires all listed producer/frame partitions.
A timeout or incomplete dependency remains an evidence gap. Source correspondence
and native regression results do not discharge an owner proof obligation.

The [session configuration boundary](ins-session.md#output-parameter-domain-and-configuration)
adds arbitrary-parameter admission, timing publication and non-history owner/workspace
preservation checks for the exact
non-integrated binary64 session type. It does not generalize the deployed-value
operational profiles below or close their complete history/reset obligations.

`delayed-output` allocates the fixed 64-slot output owner in binary32/binary64,
with 64-bit words and the default deployment profile. Its obligations cover initialization,
configuration, seed, propagation wiring, feedback, reset and complete storage
frames. Numerical inputs and producer outcomes remain arbitrary, including
failure and non-finite values. Prediction requires admitted 3.8--4.2 ms real
intervals; matching main-state success remains a caller premise.

`output-prediction` selects the current **non-integrated** prediction owner,
startup/configuration, both scalar formats, every physical storage/frame position,
IMU mean-rate/timing and the same-type nominal/rotation frame producers. It runs
without the feedback/reset extractor. Integrated prediction, operational reset,
rebase and session/PX4 caller closure remain separate obligations.
The selector does not establish arbitrary parameters, target backend accuracy or
an end-to-end numerical refinement proof.

`output-feedback` selects the current non-integrated feedback, both scalar formats
and all physical history positions. It checks epoch admission, normalization,
ordered IEEE tracking equations, period recurrence, staging before commit and
complete publication/preservation frames. Failed staging may alter private scratch;
visible state and history retain their contract except for fault and canceled
rebase preparation. Acceptance requires the matching `output-prediction` producers
and the loop/temporal composition below, not just the feedback fragments.

`output-reset` selects non-integrated reset admission, seed/history transforms,
publication and all physical storage frames in both scalar formats. It preserves
normalization before finite-vector rejection, the exact identity fast path, and
stage-before-commit behavior. Seed-only reset transforms current without adding a
history record; nonempty reset publishes the transformed newest record. Matching
`output-feedback` commit steps, `output-prediction` producers and the loop/temporal
composition below are required. Integrated reset and coordinated rebase remain
separate obligations.

The prediction owner checks the actual complete method with arbitrary numeric
producer outcomes. Addition/subtraction of the published angular rate use
same-type summaries with exact operand/order checks; `verify_output_rate_operations`
checks their actual IEEE coefficient operations and input frames. Typed storage
summaries retain their independently proved write footprint. No finite-input or
successful-propagation assumption is introduced. Finite positive duration assertions
make exact numeric equality sufficient for the duration representation contract;
other IEEE frames retain signed zero and compare NaNs by classification.
The in-place nominal transaction checks the complete state coefficient by
coefficient under the same arbitrary-input domain. Pure rotation is summarized
by an arbitrary vector, with its actual same-type input-frame producer registered
separately. Quaternion leaf summaries retain
normalization/Exp/composition dependencies. Aggregate flattening and IEEE
bit-vector encoding affect solver representation; no numerical result or
successful-input restriction is added.

Use `./tests/tools/test_esbmc.sh --output-prediction` for matching success/failure
witnesses and semantic mutations of epoch rejection, premature publication,
rate subtraction and an unused workspace slot. Controls require the intended
assertion failure; parse errors and timeouts are not accepted. The symbolic
profiles, all physical positions and producer dependencies remain mandatory.

Use `./tests/tools/test_esbmc.sh --output-feedback` to compare actual methods with
the composed source fragments across wrapped/empty/full histories and failures at
each active position. Named mutations check epoch/sign/period changes, bias
forwarding, early publication, ignored failure, cursor traversal and inactive-slot
writes. These native controls support reviewed correspondence; they do not replace
the symbolic matrix or establish machine-checked C++ refinement.

Use `./tests/tools/test_esbmc.sh --output-reset` for corresponding reset controls.
They cover wrapped, empty and full histories, failures at each active position,
signed-zero identity and negative-identity rotations. An independent transform
oracle checks left multiplication, additive NED deltas and publication, because
original and composed paths share the sample-transform helper. Named mutations
must reach their intended assertions; failures retain visible current/history
while allowing contractually permitted private scratch writes.

| Obligation | Required evidence |
|---|---|
| Storage and startup | Actual typed insertion/reset, complete constructor/seed/configuration frames, timing and state-validation producers. |
| Prediction | Exact epoch/lag/overwrite guards, held-before-real propagation, full parameter/IMU forwarding, in-place nominal failure frame and publication only after success. |
| Feedback | Exact delayed/start-epoch admission, quaternion operand order and normalization, original IEEE tracking equations, staging before commit and complete feedback publication. |
| Reset | Exact prefix validation, each seed/history transform, finite/normalization failure, commit after all candidates and seed-only publication without synthetic history. |
| Induction | Physical traversal matches the logical ring; successful staging supplies every committed record, failure preserves visible history, and source contracts preserve temporal order and session capacity. |

The runner requires every physical position, both reset seed/history cases and
every frame partition. Behavioral summaries permit arbitrary storage after a
mutating producer; companion frame profiles check all cells under the same
inputs. Actual typed producers supply copying equations. These overapproximations
do not assume numerical success or let a caller modify state outside its contract.

Large feedback/reset methods use
[`output_steps.py`](../../../../formal/cpp/esbmc/output_steps.py) to extract pinned
source fragments. Review the complete original method alongside the fragments:
local initialization, call receiver and alias identity, loop bounds and cursor
updates, early return, and publication order must agree. All fragments and their
dependencies are required. Member references and explicit boundary parameters
expose the original operations; they do not substitute new numerical formulas.
An unknown source hash fails extraction rather than silently accepting changed
code. Generated fragments and manifests are verification artifacts, not source
replacements to deploy.

[`OutputPredictor.lean`](../../../../formal/lean/FormalESKF/OutputPredictor.lean) proves
the stage/commit and temporal relations, exact-real feedback identities and
common-reset residual invariance. Its session invariant supplies nonzero ring
length after seeding; ordered full history with at least two records supplies
positive lag. The IEEE interval recurrence separately preserves its finite
positive envelope. Connect these premises to actual configuration, seed, push,
feedback and reset contracts when reviewing the composition.
The count bound and unique physical ranks ensure that staging visits each slot
at most once, so its per-slot candidate model permits independent producer outcomes.

Acceptance also requires the matching normalization/Hamilton/Exp chain,
same-type in-place nominal transaction, IMU mean-rate/timing producers and output
view contracts. Initialization and parameter validation use the [qualified frontend](esbmc-models.md),
including the template-local lambda identity controls. Nominal prediction does
not select generated covariance kernels: the exact-attitude INS frame/transaction
profiles use the same backend, storage and body with either `ESKF_CODEGEN` setting.
The source-step correspondence and source-to-Lean relation remain reviewed
boundaries, not automated refinement proofs. External-input frame checks concern
independent input storage; private workspace is not a supported input alias.
The [module caller obligations](px4-replay.md) check live call order under these
owner contracts. Deployed backend/libm accuracy, closed-loop stability, uniform
floating-point error and target resource bounds remain separate.

## Integrated output

The binary64 `session-transitions` profiles exercise the integrated specialization
with [32-slot history](imu-history.md#accumulated-history). Verify physical
search order before the first segment, using a rejecting segment to expose
the difference between excessive lag and reaching prediction. The scan after
endpoint and overwrite checks is shared by complete and partial groups.
The transaction profile uses that ordered stream and permits either segment
to fail. Delayed access checks the earliest eligible endpoint and minimum lag.

An optional hold uses the two preceding rates. The real increment retains
each sensor duration and subtracts the hold only from elapsed time. A separate
call check binds the retained biases, gravity, limits and angular feedback to
[aggregate nominal prediction](imu-increments.md#integrated-prediction).
Success updates the current sample and corrected angular rate on every raw
input. Only a complete group publishes an additional snapshot with group
timing. Failure must preserve the prior output and rate. These checks assume
the mean-rate and nominal producers and do not establish tracking stability.
