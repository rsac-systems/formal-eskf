# FTA-C011: Erroneous estimator bias is adopted as calibration

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C011](../../scenarios/fta.md#fta-c011).

## Context and top event

Optional external calibration adoption configured for a pinned sensor/consumer, often
disarmed and possibly affecting the next session. Bind accuracy, device/generation, age and
persistence semantics.

**Top event:** That consumer adopts the erroneous bias candidate as a valid calibration
input.

## Fault logic

```mermaid
flowchart TD
    CAL_ADOPT["CAL-ADOPT: External consumer adopts the affected candidate (condition)"]
    CAL_IDENTITY["CAL-IDENTITY: Candidate identity or epoch is mismatched (undeveloped)"]
    CAL_PHYSICAL["CAL-PHYSICAL: Stable-looking bias is physically wrong for calibration (undeveloped)"]
    CAL_RETAINED["CAL-RETAINED: Previously retained candidate is no longer admissible (undeveloped)"]
    CAL_WRONG["CAL-WRONG: The calibration candidate is erroneous (OR)"]
    T011["T011: External calibration adopts an erroneous bias candidate (AND)"]
    CAL_WRONG --> CAL_PHYSICAL
    CAL_WRONG --> CAL_IDENTITY
    CAL_WRONG --> CAL_RETAINED
    T011 --> CAL_WRONG
    T011 --> CAL_ADOPT
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `CAL-ADOPT` | The configured external calibration consumer selects/applies/persists the affected candidate for its intended sensor; this includes an adopted retained candidate. Merely publishing stable does not satisfy adoption. **condition; owner:** External calibration owner. Ordinary enabling/use condition, not an additional independent fault. |
| `CAL-IDENTITY` | The candidate offered for adoption is bound to the wrong device/calibration generation, sign/units or estimate epoch, or is too stale for the intended adoption. **undeveloped; owner:** Adapter/calibration consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `CAL-PHYSICAL` | The offered bias is outside the justified calibration accuracy/model envelope although validity/stability criteria can be satisfied. Temporal stability and variance tests do not independently measure physical correctness. **undeveloped; owner:** Bias estimation/monitor. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `CAL-RETAINED` | An earlier retained candidate becomes invalid for the adoption after fault/source/takeoff/qualification change but is not revoked or revalidated before use. Current publication flags alone do not describe the retained candidate. **undeveloped; owner:** External calibration consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `CAL-WRONG` | The candidate is unsuitable for the specified calibration purpose **OR:** Wrong physical bias, binding or retained-candidate applicability each makes the candidate unsuitable for the named adoption; no extra library writer is assumed. |
| `T011` | External calibration adopts an erroneous bias candidate **AND:** The same erroneous candidate must actually be adopted. Adoption-disabled configurations remove this event, not all estimator bias errors. |

## Qualitative evaluation

3 minimal sets over 4 leaf predicates; all 16 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `CAL-ADOPT`, `CAL-IDENTITY` }
- { `CAL-ADOPT`, `CAL-PHYSICAL` }
- { `CAL-ADOPT`, `CAL-RETAINED` }

Publishing a false stability result is not sufficient without adoption; disabling the writer
can contain this path. Clearing stable after retention is not necessarily revocation. The
Boolean terms concern the same candidate across time, not independent simultaneous failures.

## Negative and containment review

Feed a stable biased candidate with independent IMU truth, allow retention, then change
source or clear qualification before disarmed adoption. Follow the actual external consumer
through saving and next-session input. Repeat with adoption disabled and with correctly
revalidated/revoked candidates.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

The library has no calibration writer. Actual PX4 or other consumer retention, parameter
settings and revocation are undeveloped external predicates here; the source analysis does
not establish their mitigation or an inevitable persistence bug.

Functional/interface requirements:

- [R-BIAS-STABILITY](../../../spec/requirements/runtime/imu/bias-stability.md)
- [R-PX4-STATUS](../../../spec/requirements/integration/px4/status.md)
- [R-SENSOR-INPUT](../../../spec/requirements/runtime/sensor-input.md)
- [R-IMU-SOURCE](../../../spec/requirements/runtime/imu/source-change.md)

FHA effects: [FHA-C020-01](../../fha/cases/fha-c020-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C040](../../scenarios/fmea.md#fmea-c040) | `CAL-IDENTITY`, `CAL-PHYSICAL`, `CAL-RETAINED`. Library publication is only a producer step. Actual adoption and retention are external and remain undeveloped. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A03](../actions.md#fta-a03).
