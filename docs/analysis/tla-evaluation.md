# PX4 lifecycle model

[T-75](../roadmap.md#t-75) retains the [TLA+ model](../../formal/tla/PX4Lifecycle.tla)
as an optional host check for changes to shutdown ordering. It examines
interleavings around the [module](../../apps/px4/module/FormalEskf.cpp)
and its [POSIX dependency patch](../../apps/px4/patches/px4-v1.16.2.patch).
The [I-18 tests](../spec/verification/px4-integration-tests.md#i-18--actual-scheduling-concurrency-and-bounded-dependency-use)
exercise the actual implementation. No machine-checked refinement connects
these two kinds of evidence.

## Scope and correspondence

Use [PX4-LIFE](../spec/requirements/integration/px4/lifecycle.md),
[PX4-OWN](../spec/requirements/integration/px4/ownership.md) and the
[pinned PX4 tree](https://github.com/PX4/PX4-Autopilot/tree/54f0455ffcd755534539a7cf33a09a20bf71d29d)
with the project patch. One address hosts at most two successful lifetimes.
Two CLI callers can independently request stop. The model has one serialized
worker, one status reader, one input publisher and one timer dispatcher.
There is no generation wrap. The singleton queue and its mutual exclusion
are assumptions. Numeric payloads, failed startup before callback exposure,
C++ memory ordering, library internals and target scheduling remain outside.

| State and actions | Implementation boundary |
|---|---|
| `generation`, `live`, `Start` | ModuleBase start and `task_spawn` publish a successful owner and increment its generation under the module mutex. Collapse initialization into installation with a pending first wake. |
| `stopping`, `waiter`, `Request`, `Poll`, `Abort` | `stop_command` binds a caller to the current lifetime, sets the exit flag and explicitly schedules work under the mutex. Unlock between polls. Positive slot values identify the target, zero allows a new command, −1 records failure. A missing owner and repeated busy polls need no additional state. |
| `reader`, `Read`, `ReleaseReader` | ModuleBase status retains the lifetime lock through [snapshot copy and printing](../../apps/px4/module/FormalEskfOutput.cpp). The writer can run while output formatting stalls. Snapshot contents and the shorter copy lock are abstracted. |
| `subscribed`, `notifying`, `EnterInput`, `Notify`, `Unregister` | DeviceNode serializes publication and removal on its callback list. An unthrottled IMU callback schedules work. Unregister cannot overtake an active publication. |
| `pending`, `worker`, `Dequeue`, `FinishRun` | IntrusiveQueue coalesces repeated insertion. The sole WorkQueue thread pops before `Run`. A normal exit-flag sample and backup arm are grouped. A later stop can overlap the remaining work and enqueue another invocation. |
| `armed`, `dispatch`, `Fire`, `Callout`, `ReturnDispatch` | ScheduledWorkItem schedules a one-shot timer. A deadline may be rearmed during dispatch. The trampoline queues work. HRT can still read the timer entry after the trampoline returns. |
| `Join`, `JoinFailure`, `Clear` | `ScheduleClearAndWait` joins the complete dispatch and cancels the armed timer before removing pending work. No lifetime lock is held while joining. Failure returns from Run with ownership retained. |
| `Destroy` | ModuleBase deletes under the lifetime lock. A second stop can queue work after the explicit clear. Final WorkItem deinitialization removes it. The worker does not dereference the item after Run returns. |

## Claims and adverse checks

[Safety](../../formal/tla/safety.cfg) requires a typed state, no retained access
after deletion, no replacement of a live owner, orderly retirement, immutable
waiter targets and ownership preservation on a failed command. No fairness is
assumed. `Abort` abstracts an administrative error or OS deadline independently
of simulation time. It does not check the five-second bound.

[Progress](../../formal/tla/progress.cfg) checks eventual retirement after a
request. It assumes successful cancellation and weak fairness for the queued
worker, active callbacks, reader release and explicit clear. Unregister, join
and destruction require strong fairness because repeated activity can make
their lock opportunities intermittent. There is no assumption of another sensor
sample, timer firing or CLI retry. A permanently blocked operation is outside
this progress claim.

Each control changes a single assumption or modeled action. Require a trace
for the named failure. A parse error, tool failure or timeout cannot satisfy it.

| Control | Discriminating sequence | Related [scheduled test](../../tests/integration/px4/SchedulingTest.cpp) |
|---|---|---|
| `deleteOnTimeout` | Timeout deletes during an active Run. `NoDangling` fails. | `forced_stop` holds Run across timeout. |
| `skipTail` | Cancellation returns between callout return and final HRT access. `NoDangling` fails. | `timer_stop` holds the callout. The subsequent tail is a model and source check. |
| `skipReader` | Destruction overtakes a reader. `NoDangling` fails. | `lifecycle` holds a slow status formatter. |
| `skipFinalClear` | The second caller queues work between clear and destruction. Omitting final removal violates `NoDangling`. | Source ordering only. Concurrent stops do not force this exact window. |
| `reuseWaiter` | A paused waiter resumes after restart and attaches to the replacement. `WaiterBound` fails. | `restart_overlap` checks that the replacement remains running. |
| `lostWake` | Stop omits its wake. A normal Run returns without a queued successor. `Cleanup` can fail. | The forced-stop fixture also exercises a paused simulation clock. |
| `joinFailure` | Permit synchronization failure in the progress configuration. Without a retry, `Cleanup` can fail while the owner remains allocated. | A contract limitation. The fixture does not inject a failed mutex acquisition. |

## Execution and reuse

On a Linux host with a delegated systemd user manager, cgroup v2, Java 11
and GNU time, qualify the [resource limits](../guides/verification.md) first.
Use the pinned [TLC 1.8.0 release asset](https://github.com/tlaplus/tlaplus/releases/tag/v1.8.0).
The [runner](../../scripts/verify_tla.sh) verifies its SHA-256. No Java dependency
is added to the estimator or default build.

```bash
mkdir -p output
curl -fsSL https://github.com/tlaplus/tlaplus/releases/download/v1.8.0/tla2tools.jar -o output/tla2tools.jar
./scripts/verify_tla.sh output/tla2tools.jar
```

Each case runs separately with a 6 GiB aggregate cap, no swap, a 180 s
wall limit, one worker and no symmetry reduction or state constraints.
Require complete exploration with an empty queue on both positive models.
Negative runs may stop at the first counterexample. Review the actual event
order before interpreting the trace. Retain the printed directory, host and
source identities, limits, traces and logs with the applicable evidence.

The pilot justified retaining this narrow model. It distinguishes final timer
access and late requeue windows that the scheduled fixtures cannot force.
Recheck correspondence when mutex scope, callbacks, cancellation, generation
identity or queue ownership changes. Keep model checking separate from Lean,
ESBMC and hardware timing. Extending the model to estimator arithmetic,
source changes or publication protocols is outside this pilot.

## References

- [Lamport: high-level view of TLA+](https://lamport.azurewebsites.net/tla/high-level-view.html):
  state-based models, abstraction and PlusCal/TLA+ roles.
- [TLC execution options](https://tla.msr-inria.inria.fr/tlatoolbox/doc/model/tlc-options-page.html):
  reachable-state exploration, simulation and memory/storage considerations.
- [TLC configuration](https://learning.tlapl.us/intro/tlc-config/):
  temporal properties, fairness, symmetry and deadlock settings.
- [Specifying Systems](https://lamport.azurewebsites.net/tla/book-21-07-04.pdf):
  refinement, liveness, real-time specifications and model-checking boundaries.
