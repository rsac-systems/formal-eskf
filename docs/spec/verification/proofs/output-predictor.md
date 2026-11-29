# Output predictor

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

The portable predictor copies explicit numerical/tracking parameters. Existing
source profiles bind the deployed values and 64-slot history, including complete
parameter and rebase-candidate preservation/cancellation frames in ordinary
operations. Rebase prepare/commit remains separately covered by native tests;
these source profiles do not prove that coordinated transaction or qualify other
settings. Full acceptance still requires all listed producer/frame partitions.
The migrated prediction-owner profiles require a completed solver rerun; a timeout
is incomplete evidence. Source correspondence and native regression results do not
discharge that obligation.

`delayed-output` covers the fixed 64-slot output owner in binary32/binary64,
with 64-bit words and the default deployment profile. It checks initialization,
configuration, seed, propagation wiring, feedback, reset and complete storage
frames. Numerical inputs and producer outcomes remain arbitrary, including
failure and non-finite values. Prediction requires admitted 3.8--4.2 ms real
intervals; matching main-state success remains a caller premise.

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
view contracts. Initialization uses the [qualified frontend](esbmc-models.md).
The source-step correspondence and source-to-Lean relation remain reviewed
boundaries, not automated refinement proofs. External-input frame checks concern
independent input storage; private workspace is not a supported input alias.
The [module caller obligations](px4-replay.md) checks live call order under these owner
contracts. Deployed backend/libm accuracy, closed-loop stability, uniform
floating-point error and target resource bounds remain separate.
