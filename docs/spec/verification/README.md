# Verification Index

Read the acceptance design for the affected requirement and configuration before
selecting a runner. A case or proof reference is not a successful execution.

## Policy and execution

| Need | Owner |
|---|---|
| Evidence claims, dependencies and acceptance | [Assurance policy](assurance.md) |
| Test-writing standard and template | [Testing standard](testing.md) |
| Core/runtime cases and implementation allocation | [Test index](tests/README.md) |
| Static analysis | [Cppcheck policy](static-analysis.md) |
| AST inventory and review boundaries | [Source inventory](source-inventory.md) |
| Scoped proofs and verifier models | [Proof boundaries](proofs/README.md) |
| Run tools and retain results | [Verification guide](../../guides/verification.md) |
| Requirement-to-source/model/harness references | [Traceability map](../../../formal/agent-review/traceability-map.json) |

## Composition and platform acceptance

These plans link executable partitions and retain unresolved obligations. Consult
their case bindings and identified execution evidence for the applicable scope;
this index does not duplicate completion status.

| Subject | Acceptance design |
|---|---|
| Binary64 host numerics | [Conditional bounds, finite trace and math library checks](numerical-host.md) |
| Runtime proof composition | [Producer/caller allocation](runtime-composition.md) |
| PX4 integration | [Module, producer/consumer and profile allocation](px4-integration-tests.md) |
| Staged and partial INS | [Portable service](staged-ins-tests.md), [PX4 consumers](px4-staged-ins-tests.md) |
| Barometric height | [Converter](tests/runtime/barometric-altitude.md), [height preparation](tests/runtime/height-observation.md), [source/session/PX4 composition](barometric-height-tests.md) |
| Ground effect | [Runtime, adapter and physical acceptance](barometer-ground-effect-tests.md) |
| Sensor inputs | [Input, history, reset and caller contracts](sensor-input-tests.md) |
| Diagnostics | [Owner evidence, snapshots and publication](diagnostic-reporting-tests.md) |
| Benchmark regression | [Synthetic INS acceptance and test plan](navigation-benchmark.md), [physical dataset admission](dataset-admission.md), [S-02 and INS commands](../../../tests/benchmark/README.md) |
| Replay | [Session initialization and recorded-data callers](replay-session-tests.md) |

Native tests, exact Lean proofs, scoped ESBMC checks and physical/target evidence
retain separate claims. Use the [roadmap](../../roadmap.md) for unfinished work
and the [safety inventory](../../analysis/scenarios/README.md) for failure scenarios.
