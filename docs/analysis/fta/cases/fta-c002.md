# FTA-C002: Incorrect usable referenced heading

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C002](../../scenarios/fta.md#fta-c002).

## Context and top event

A mode requires the declared magnetic or true-North heading during its specified flight
phase. Bind angular tolerance, reference kind and exposure interval.

**Top event:** The receiver gets referenced heading outside that tolerance while it is
offered as usable.

## Fault logic

```mermaid
flowchart TD
    HEAD_DRIFT["HEAD-DRIFT: Propagated heading exceeds its use envelope (undeveloped)"]
    HEAD_FIELD["HEAD-FIELD: Accepted field creates excessive heading error (undeveloped)"]
    HEAD_REF["HEAD-REF: Reference kind or declination is wrong (undeveloped)"]
    HEAD_RESET["HEAD-RESET: Heading reset or publication has wrong meaning (undeveloped)"]
    HEAD_WRONG["HEAD-WRONG: Offered referenced heading is erroneous (OR)"]
    T002["T002: Incorrect referenced heading is delivered as usable (AND)"]
    USE_HEAD["USE-HEAD: Referenced heading delivered as usable (condition)"]
    HEAD_WRONG --> HEAD_FIELD
    HEAD_WRONG --> HEAD_REF
    HEAD_WRONG --> HEAD_DRIFT
    HEAD_WRONG --> HEAD_RESET
    T002 --> HEAD_WRONG
    T002 --> USE_HEAD
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `HEAD-DRIFT` | Unaided gyro/bias drift or numerical heading intervention leaves heading outside the consumer envelope at the current epoch. Retained reference identity does not measure current accuracy. **undeveloped; owner:** IMU and continuity owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `HEAD-FIELD` | An applied field observation/reset leaves heading beyond the declared error envelope despite plausible strength, inclination or residuals; rejected unused fields are excluded. **undeveloped; owner:** Magnetic fusion. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `HEAD-REF` | The used declination/true-North or magnetic reference/geographic lookup is wrong enough to rotate the offered referenced heading beyond the envelope. Model agreement can share this error. **undeveloped; owner:** Magnetic model and frame caller. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `HEAD-RESET` | The applied reset, frame convention or reported heading/reference disagrees with the intended physical heading at the assessed sample. Includes incorrect source-generation handoff or a partial reset transaction. **undeveloped; owner:** Heading reset and output. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `HEAD-WRONG` | Offered referenced heading is erroneous **OR:** These are immediate error locations, not an OR of every magnetic FMEA label. Each leaf already requires an excessive offered error after its path acts. |
| `T002` | Incorrect referenced heading is delivered as usable **AND:** Reference-dependent delivery and incorrect referenced heading must concern the same epoch/reference. There is no assumed independent heading sensor or check. |
| `USE-HEAD` | The heading-dependent receiver is offered the affected referenced-heading result as usable, with its advertised reference kind. Relative-yaw-only delivery is excluded. **condition; owner:** Heading/publication owner. Ordinary enabling/use condition, not an additional independent fault. |

## Qualitative evaluation

4 minimal sets over 5 leaf predicates; all 32 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `HEAD-DRIFT`, `USE-HEAD` }
- { `HEAD-FIELD`, `USE-HEAD` }
- { `HEAD-REF`, `USE-HEAD` }
- { `HEAD-RESET`, `USE-HEAD` }

Field/reference consistency is not an independent barrier when both use the same model or
estimated attitude. A successful heading reset can eliminate a residual without supplying
independent truth. Loss of heading alone belongs to FTA-C005, not this wrong-heading tree.

## Negative and containment review

Rotate a plausible field/reference and separately bias declination; retain independent
heading truth. Check actual accepted update/reset and delivered reference. Rejected
disturbance or relative-yaw-only admission must not satisfy the top predicate.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

No universal magnetic interference rejection is assumed. GNSS/WMM and same-state diagnostics
are shared dependencies; their detailed propagation remains a physical/reference validation
obligation.

Functional/interface requirements:

- [SW-MAGNETIC](../../../spec/requirements/software/magnetic-aiding.md)
- [R-MAGNETIC-HEADING](../../../spec/requirements/runtime/magnetic/heading.md)
- [R-INS-CAPABILITIES](../../../spec/requirements/runtime/ins-capabilities.md)
- [R-NAV-OUTPUT](../../../spec/requirements/runtime/navigation-output.md)

FHA effects: [FHA-C004-01](../../fha/cases/fha-c004-01.md),
[FHA-C024-01](../../fha/cases/fha-c024-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C055](../../scenarios/fmea.md#fmea-c055) | `HEAD-FIELD`. |
| [FMEA-C056](../../scenarios/fmea.md#fmea-c056) | `HEAD-FIELD`, `HEAD-REF`. |
| [FMEA-C057](../../scenarios/fmea.md#fmea-c057) | `HEAD-REF`, `HEAD-RESET`. |
| [FMEA-C058](../../scenarios/fmea.md#fmea-c058) | `HEAD-DRIFT`, `HEAD-RESET`. |
| [FMEA-C059](../../scenarios/fmea.md#fmea-c059) | `HEAD-RESET`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A04](../actions.md#fta-a04).
