# FTA-C009: Required real-time service misses its deadline

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C009](../../scenarios/fta.md#fta-c009).

## Context and top event

One pinned board/OS/compiler/profile and workload, with named victim service and deadline.
Includes estimator output response and co-resident control/sensor/supervisor services.

**Top event:** Estimator execution or its owned dependencies cause that service to miss its
required deadline.

## Fault logic

```mermaid
flowchart TD
    RT_BLOCK["RT-BLOCK: Estimator-owned execution blocks the required response (undeveloped)"]
    RT_INTERFERENCE["RT-INTERFERENCE: Estimator interferes with another required service (undeveloped)"]
    RT_STORAGE["RT-STORAGE: Estimator storage or lifetime failure denies the response (undeveloped)"]
    RT_WORK["RT-WORK: Required estimator work exceeds its available CPU budget (undeveloped)"]
    T009["T009: Estimator execution prevents a required timely service (OR)"]
    T009 --> RT_BLOCK
    T009 --> RT_WORK
    T009 --> RT_STORAGE
    T009 --> RT_INTERFERENCE
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `RT-BLOCK` | An estimator callback, synchronous provider, diagnostic exchange or first-use dependency blocks progress beyond the selected service deadline. A backup on the same work queue cannot preempt it. **undeveloped; owner:** PX4/session dependency owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `RT-INTERFERENCE` | Estimator execution, dependency synchronization or diagnostic/publication behavior causes another named required function to miss its own deadline. This requires estimator-caused interference, not arbitrary unrelated platform failure. **undeveloped; owner:** Shared-resource owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `RT-STORAGE` | Estimator stack/workspace/history overflow, unexpected allocation failure or invalid lifetime prevents the required timely service or disrupts its co-resident consumer. Fixed capacity alone does not exclude this failure. **undeveloped; owner:** Deployment/ownership. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `RT-WORK` | For the admitted due events/profile, estimator execution plus its required scheduling/locking/publication contribution exceeds the remaining response budget after declared interference. A merely high average load is not this predicate. **undeveloped; owner:** Deployment and estimator scheduling. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `T009` | Estimator execution prevents a required timely service **OR:** Blocking, excessive admitted work, storage/lifetime failure or interference can each deny the named deadline. Leaves include the actual deadline effect; branch metrics alone are not sufficient. |

## Qualitative evaluation

4 minimal sets over 4 leaf predicates; all 16 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `RT-BLOCK` }
- { `RT-INTERFERENCE` }
- { `RT-STORAGE` }
- { `RT-WORK` }

The same queue supports estimator work and backup status; it is not an independent watchdog.
Single abstract cut sets denote whole blocking/overload/ownership mechanisms, not proven
single component defects. Increasing the timer frequency does not create a preemptive
response.

## Negative and containment review

On the chosen target, block a synchronous provider or diagnostic dependency and run
simultaneous due fusion/reset/rebase with co-resident control. Observe wall-clock response
from an independent observer. Contrast high load that stays within the bound and unrelated
task failure, which must not be attributed to estimator interference.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

No board WCET, hard stack bound or scheduler-interference proof is supplied. Percentiles and
lockstep speed cannot establish the predicates. Low-level allocator/OS/power failures stay
outside decomposition and require deployment analysis.

Functional/interface requirements:

- [PX4-RT](../../../spec/requirements/integration/px4/real-time.md)
- [R-NAV-RATE](../../../spec/requirements/runtime/navigation-rate.md)
- [R-INS-DIAGNOSTICS](../../../spec/requirements/runtime/diagnostics.md)
- [PX4-LIFE](../../../spec/requirements/integration/px4/lifecycle.md)

FHA effects: [FHA-C015-01](../../fha/cases/fha-c015-01.md),
[FHA-C015-02](../../fha/cases/fha-c015-02.md), [FHA-C001-01](../../fha/cases/fha-c001-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C064](../../scenarios/fmea.md#fmea-c064) | `RT-BLOCK`, `RT-INTERFERENCE`, `RT-STORAGE`. |
| [FMEA-C065](../../scenarios/fmea.md#fmea-c065) | `RT-BLOCK`, `RT-INTERFERENCE`, `RT-STORAGE`, `RT-WORK`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A03](../actions.md#fta-a03), [FTA-A04](../actions.md#fta-a04).
