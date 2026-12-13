# TLA+ evaluation and pilot proposal

[T-75](../roadmap.md#t-75) owns this proposal. Recording the evaluation does not
start model implementation or approve a new verification claim. No TLA+ model,
checker execution or resource measurement exists for this proposal yet.

## Recommendation and scope

Evaluate TLA+ with TLC for a small event-ordering and lifecycle model. Keep the
existing [assurance boundaries](../spec/verification/assurance.md): Lean covers
its mathematical/state models, ESBMC checks scoped production-source properties,
and native/sanitizer/SITL tests exercise actual implementations and dependencies.
TLA+ would add explicit exploration of protocol state transitions and event
interleavings under stated assumptions.

| Priority | Candidate | Intended properties |
|---|---|---|
| Pilot | PX4 stop, callbacks, diagnostic readers and restart | No premature destruction; one owner; retained ownership on stop timeout; old waiters cannot affect a replacement lifetime |
| Consider after pilot | Selected-source changes and delayed fusion | No old-source contamination, duplicate consumption or incorrect pending/expiry transitions |
| Consider after pilot | Reset/rebase and publication | Consistent frame/reset epochs and consumer ordering; no duplicate reset application |

Do not translate the ESKF numerical core, quaternion algebra, matrix arithmetic,
IEEE error analysis or codegen equivalence into a second verification stack.
The pilot introduces no estimator behavior, runtime dependency or C++ framework.
SPDX adoption is independent and is not a prerequisite.

## Pilot contract

Derive properties from [PX4-OWN](../spec/requirements/integration/px4/ownership.md)
and [PX4-LIFE](../spec/requirements/integration/px4/lifecycle.md), using the pinned
[module architecture](../spec/architecture/px4-module.md) and actual implementation
boundaries. Existing [scheduled integration cases](../spec/verification/px4-integration-tests.md#i-18--actual-scheduling-concurrency-and-bounded-dependency-use)
are implementation evidence and known regression inputs, not independent discovery.

Represent the estimator writer, timer/input notification, CLI stop/start and
diagnostic reader activities. Preserve queued versus active callbacks, timer-entry
access after callout return, instance identity, reader ownership and relevant lock
ordering. A complete Run or shutdown is not assumed to be one atomic action.
Define actions at justified critical-section or synchronization boundaries.

Check these safety properties even when an operation remains blocked:

- No operation accesses an owner or retained timer entry after its destruction.
- At most one estimator owner/writer exists; a stopping owner excludes replacement.
- Administrative timeout retains the owner and reports failure without destruction.
- A stop waiter remains bound to its requested lifetime, independent of reusable
  allocation addresses.
- Pending notifications and active readers cannot bypass shutdown ownership.

Check eventual cleanup only under explicit assumptions that in-flight work and
readers finish and cleanup receives execution opportunities. A permanently blocked
owner may remain retained and require external intervention under the existing
contract. Do not assume eventual termination as a way to prove it.

Keep OS administrative time separate from paused simulation time. Eventual
progress does not establish a five-second hardware deadline, scheduler latency or
WCET. An explicit clock model supports only its declared timing assumptions.

## Model fidelity and acceptance

1. Record the properties, environmental assumptions, atomic boundaries and finite
   domains before checking the model. Abstract numerical payloads through their
   existing contracts; retain protocol-relevant failure outcomes.
2. Map each action and state field to actual source/synchronization and contract
   owners. Review omitted behavior and whether an abstraction removes a failure.
3. Require complete exploration of each declared TLC model. Small-instance success
   does not prove arbitrary queue capacities, actor counts or counter widths.
   Document identity/counter abstractions and any excluded wraparound behavior.
4. Use negative controls for known defects: deletion on timeout, cancellation
   without joining active timer access, and stale waiters targeting a replacement.
   Require counterexample traces; do not change intended properties to accept them.
5. Review counterexamples for implementation feasibility. Connect realizable event
   sequences to native regressions; label abstraction-only traces explicitly.
   Keep existing scheduled and sanitizer cases rather than duplicating them.
6. Record model/configuration/tool/source identities, assumptions, states explored,
   elapsed time, peak memory and any truncation. Timeout/OOM/incomplete exploration
   remains incomplete evidence. Review benefit and maintenance cost before expansion.

TLC verifies the specified model. A reviewed source mapping and matching tests
support correspondence but do not constitute machine-checked C++ refinement.
C++ memory ordering, actual synchronization, dependencies and target scheduling
retain separate acceptance obligations. Changes to ownership, locking, callback
order or commit/publication boundaries require model-impact review.

## Tool and resource choices

Start with TLA+ and TLC; additional provers/backends need a demonstrated use case.
Use small protocol models and justified finite domains, not full covariance
values or production-length sensor histories. Specify an enforced aggregate
memory/time budget under the [verification guide](../guides/verification.md)
before execution and measure the pilot. Do not assume lower cost than ESBMC.

Review fairness assumptions separately from safety invariants. Do not use
symmetry reduction for TLC liveness checks, or state constraints that silently
remove the behavior under investigation. Model checking, random simulation and
bounded exploration must retain distinct result labels.

Retain the model, configuration, properties and source correspondence as a compact
review unit. Store execution artifacts under the existing evidence-retention
policy. Tool installation and model maintenance remain host verification work.

## References

- [Lamport: high-level view of TLA+](https://lamport.azurewebsites.net/tla/high-level-view.html):
  state-based models, abstraction and PlusCal/TLA+ roles.
- [TLC execution options](https://tla.msr-inria.inria.fr/tlatoolbox/doc/model/tlc-options-page.html):
  reachable-state exploration, simulation and memory/storage considerations.
- [TLC configuration](https://learning.tlapl.us/intro/tlc-config/):
  temporal properties, fairness, symmetry and deadlock settings.
- [Specifying Systems](https://lamport.azurewebsites.net/tla/book-21-07-04.pdf):
  refinement, liveness, real-time specifications and model-checking boundaries.
