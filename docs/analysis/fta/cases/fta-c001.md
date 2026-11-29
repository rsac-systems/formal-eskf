# FTA-C001: Incorrect usable attitude

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C001](../../scenarios/fta.md#fta-c001).

## Context and top event

Selected INS or AHRS attitude receiver during startup/takeoff or airborne stabilization.
Bind an independent physical orientation oracle, allowable angular error and persistence
window; not just quaternion norm. AHRS callers own any absent runtime services.

**Top event:** An orientation outside that envelope reaches the receiver as usable at the
assessed epoch.

## Fault logic

```mermaid
flowchart TD
    ATT_AID["ATT-AID: Aiding or seed supplies erroneous orientation (OR)"]
    ATT_GRAV["ATT-GRAV: Gravity premise drives wrong tilt (undeveloped)"]
    ATT_MAG["ATT-MAG: Magnetic update drives wrong orientation (undeveloped)"]
    ATT_OUTPUT["ATT-OUTPUT: Current output or serialization changes orientation incorrectly (undeveloped)"]
    ATT_PROP["ATT-PROP: Propagation produces excessive attitude error (undeveloped)"]
    ATT_TXN["ATT-TXN: Correction or reset corrupts orientation (undeveloped)"]
    ATT_WRONG["ATT-WRONG: The offered attitude is outside its error envelope (OR)"]
    T001["T001: Incorrect usable attitude reaches the receiver (AND)"]
    USE_ATT["USE-ATT: Attitude delivered as usable (condition)"]
    ATT_AID --> ATT_GRAV
    ATT_AID --> ATT_MAG
    ATT_WRONG --> ATT_PROP
    ATT_WRONG --> ATT_AID
    ATT_WRONG --> ATT_TXN
    ATT_WRONG --> ATT_OUTPUT
    T001 --> ATT_WRONG
    T001 --> USE_ATT
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `ATT-AID` | Aiding or seed supplies erroneous orientation **OR:** Either applied gravity/seed or magnetic path can independently produce the defined orientation error; both need not be active. Optional inactive paths are false for that configuration. |
| `ATT-GRAV` | A gravity correction or gravity-based seed drives tilt outside its allowed envelope because acceleration/bias is interpreted as gravity; subsequent refinement has not removed the error by the assessed sample. **undeveloped; owner:** Gravity/startup owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ATT-MAG` | An applied magnetic correction/reset leaves orientation outside the agreed envelope, including the declared tilt-projection variant. A disturbed but rejected field does not satisfy this leaf. **undeveloped; owner:** Magnetic owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ATT-OUTPUT` | Main-state orientation is not faithfully tracked/mapped/serialized into the delivered sample: wrong feedback epoch, history, body/frame mapping or output coefficient conversion breaches the error envelope. **undeveloped; owner:** Predictor and adapter. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ATT-PROP` | At the compared physical epoch, propagation/IMU/bias/rounding/model behavior leaves orientation outside the agreed attitude error envelope. Input perturbation alone is insufficient: this leaf requires the resulting error. **undeveloped; owner:** Core and IMU caller. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ATT-TXN` | An erroneous correction, injection/reset, frame transport or partial state commit leaves the nominal orientation wrong at the assessed epoch. Includes unit/sign/order and source/profile mismatches with a propagated effect. **undeveloped; owner:** Core and session. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ATT-WRONG` | The offered attitude is outside its error envelope **OR:** The offered error can originate in propagation, applied aiding/seed, state transaction, or current-output mapping. These effect categories may overlap; there is no independence or completeness-of-physical-causes claim. |
| `T001` | Incorrect usable attitude reaches the receiver **AND:** Wrong orientation alone can be contained by withdrawal; ordinary delivery alone need not be erroneous. Both predicates must refer to the same sample. No separate failed flight controller is required to reach this receiver-boundary event. |
| `USE-ATT` | The assessed attitude sample reaches the selected receiver carrying usable status. This is producer/transport admission of that sample; its physical error is a separate predicate, not an assumed independent monitor failure. **condition; owner:** Output and receiver. Ordinary enabling/use condition, not an additional independent fault. |

## Qualitative evaluation

5 minimal sets over 6 leaf predicates; all 64 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `ATT-GRAV`, `USE-ATT` }
- { `ATT-MAG`, `USE-ATT` }
- { `ATT-OUTPUT`, `USE-ATT` }
- { `ATT-PROP`, `USE-ATT` }
- { `ATT-TXN`, `USE-ATT` }

The set ATT-GRAV + USE-ATT does not require a broken finite/norm check: those checks do not
guarantee the gravity premise. Withdrawal removes this particular misleading-output event
but can enter FTA-C005. No aircraft harm is inferred from receiver delivery alone.

## Negative and containment review

Use a known accelerating trajectory that yields a plausible gravity norm and compare actual
orientation independently. Inspect delivery/admission for the erroneous sample. Also force
correct withdrawal and a truly static healthy case: the misleading-output event must
disappear on withdrawal, while service loss is tracked separately.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

Physical thresholds, affected variants and occurrence domains are unbound. Leaves stop at
operation-output effects, not every arithmetic defect. The Boolean calculation neither
proves that a fault reaches the stated magnitude nor that a controller can tolerate it.

Functional/interface requirements:

- [E-STATE](../../../spec/requirements/core/state.md)
- [SW-CORE](../../../spec/requirements/software/core-estimation.md)
- [R-INS-CAPABILITIES](../../../spec/requirements/runtime/ins-capabilities.md)
- [PX4-OUT](../../../spec/requirements/integration/px4/publication.md)

FHA effects: [FHA-C002-01](../../fha/cases/fha-c002-01.md),
[FHA-C002-02](../../fha/cases/fha-c002-02.md), [FHA-C024-01](../../fha/cases/fha-c024-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C001](../../scenarios/fmea.md#fmea-c001) | `ATT-TXN`. |
| [FMEA-C002](../../scenarios/fmea.md#fmea-c002) | `ATT-TXN`. |
| [FMEA-C003](../../scenarios/fmea.md#fmea-c003) | `ATT-PROP`, `ATT-TXN`. |
| [FMEA-C004](../../scenarios/fmea.md#fmea-c004) | `ATT-OUTPUT`, `ATT-TXN`. |
| [FMEA-C005](../../scenarios/fmea.md#fmea-c005) | `ATT-OUTPUT`, `ATT-TXN`. |
| [FMEA-C006](../../scenarios/fmea.md#fmea-c006) | `ATT-TXN`. A rejected solve belongs to the service-loss tree; this path requires an excessive error in an offered update. |
| [FMEA-C007](../../scenarios/fmea.md#fmea-c007) | `ATT-TXN`. |
| [FMEA-C008](../../scenarios/fmea.md#fmea-c008) | `ATT-PROP`. |
| [FMEA-C010](../../scenarios/fmea.md#fmea-c010) | `ATT-PROP`. |
| [FMEA-C012](../../scenarios/fmea.md#fmea-c012) | `ATT-TXN`. |
| [FMEA-C025](../../scenarios/fmea.md#fmea-c025) | `ATT-OUTPUT`. |
| [FMEA-C027](../../scenarios/fmea.md#fmea-c027) | `ATT-OUTPUT`. |
| [FMEA-C028](../../scenarios/fmea.md#fmea-c028) | `ATT-TXN`. |
| [FMEA-C029](../../scenarios/fmea.md#fmea-c029) | `ATT-OUTPUT`. |
| [FMEA-C032](../../scenarios/fmea.md#fmea-c032) | `ATT-GRAV`. |
| [FMEA-C037](../../scenarios/fmea.md#fmea-c037) | `ATT-PROP`, `ATT-TXN`. |
| [FMEA-C038](../../scenarios/fmea.md#fmea-c038) | `ATT-OUTPUT`, `ATT-PROP`. |
| [FMEA-C039](../../scenarios/fmea.md#fmea-c039) | `ATT-GRAV`, `ATT-PROP`. |
| [FMEA-C042](../../scenarios/fmea.md#fmea-c042) | `ATT-GRAV`. |
| [FMEA-C043](../../scenarios/fmea.md#fmea-c043) | `ATT-GRAV`. |
| [FMEA-C055](../../scenarios/fmea.md#fmea-c055) | `ATT-MAG`. |
| [FMEA-C059](../../scenarios/fmea.md#fmea-c059) | `ATT-MAG`. |
| [FMEA-C064](../../scenarios/fmea.md#fmea-c064) | `ATT-TXN`. |
| [FMEA-C067](../../scenarios/fmea.md#fmea-c067) | `ATT-PROP`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A04](../actions.md#fta-a04).
