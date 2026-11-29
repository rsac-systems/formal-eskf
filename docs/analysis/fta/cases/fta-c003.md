# FTA-C003: Incorrect local/global position or velocity is used

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C003](../../scenarios/fta.md#fta-c003).

## Context and top event

Position/velocity-dependent navigation with named spatial/speed bounds and
destination/obstacle context. Global reference and terrain semantics remain distinct.

**Top event:** An affected navigation component outside the agreed physical envelope is used
in the consumer decision.

## Fault logic

```mermaid
flowchart TD
    NAV_GNSS["NAV-GNSS: Accepted GNSS drives wrong navigation (undeveloped)"]
    NAV_MAP["NAV-MAP: Frame or physical-point mapping is wrong (undeveloped)"]
    NAV_PROP["NAV-PROP: Propagation or covariance correction causes wrong translation (undeveloped)"]
    NAV_RESET["NAV-RESET: Navigation reset or retained output is inconsistent (undeveloped)"]
    NAV_REST["NAV-REST: False rest update suppresses real motion (undeveloped)"]
    NAV_WRONG["NAV-WRONG: Offered navigation component is erroneous (OR)"]
    T003["T003: Consumer uses incorrect navigation (AND)"]
    USE_NAV["USE-NAV: Affected navigation component is used (condition)"]
    NAV_WRONG --> NAV_PROP
    NAV_WRONG --> NAV_GNSS
    NAV_WRONG --> NAV_REST
    NAV_WRONG --> NAV_MAP
    NAV_WRONG --> NAV_RESET
    T003 --> NAV_WRONG
    T003 --> USE_NAV
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `NAV-GNSS` | Biased/wrong-frame or wrong-point GNSS passes applicable qualification/use and its correction/reset leaves position or velocity outside the envelope. A receiver-quality flag alone is not this propagated effect. **undeveloped; owner:** GNSS intake and fusion. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `NAV-MAP` | A local/global, antenna/IMU/body or reference mapping used in the consumer path changes physical position/velocity beyond the envelope. Includes compatible-looking units and source-generation errors. **undeveloped; owner:** Frame helpers and adapters. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `NAV-PROP` | The main/output translation lies outside the specified position or speed envelope after propagation, numerical covariance/solve/gain behavior or applied real correction. A finite residual alone does not establish accuracy. **undeveloped; owner:** Core and predictor. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `NAV-RESET` | A real reset/recovery, origin attachment or output-history transaction leaves the offered position/velocity or target relation inconsistent beyond the envelope. Pure representation changes are not exempt from mapping correctness. **undeveloped; owner:** Session/reset and output. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `NAV-REST` | With ZUPT enabled, an applied false/stale at-rest premise changes speed or coupled states enough to breach the navigation envelope before the consumer decision. Merely enabling ZUPT does not satisfy this event. **undeveloped; owner:** Rest producer and ZUPT. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `NAV-WRONG` | Offered navigation component is erroneous **OR:** The wrong component may arise before conversion, from applied sensor/rest input, during conversion or at a reset/history boundary. A single path is sufficient only with the effect magnitude in its predicate. |
| `T003` | Consumer uses incorrect navigation **AND:** The value must be erroneous and used; a stopped/refused mode does not satisfy this top event. The same frame/component/epoch is required for both predicates. |
| `USE-NAV` | The selected navigation consumer actually uses the affected position or velocity component for a decision in its declared frame and epoch. Presence of an unused topic is insufficient. **condition; owner:** Navigation consumer. Ordinary enabling/use condition, not an additional independent fault. |

## Qualitative evaluation

5 minimal sets over 6 leaf predicates; all 64 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `NAV-GNSS`, `USE-NAV` }
- { `NAV-MAP`, `USE-NAV` }
- { `NAV-PROP`, `USE-NAV` }
- { `NAV-RESET`, `USE-NAV` }
- { `NAV-REST`, `USE-NAV` }

A false at-rest producer plus an applied ZUPT effect needs no extra innovation-gate failure:
the current ZUPT path adds no such gate. Shared frame/receiver errors can make measurements,
reference and output agree. Offset/reference reset correctness must include the physical
point used by the controller.

## Negative and containment review

Use slow coherent GNSS displacement, a lever-arm trajectory, and a false-rest constant-speed
trajectory separately. Evaluate actual consumer use against independent physical truth and
targets. Include a correct frame rebase and a refused invalid component to challenge false
positive top events.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

A source fault without sufficient state error is below this leaf abstraction. The tree is
not an estimator error-bound proof and does not convert unimplemented external-pose/heading
sources into existing controls.

Functional/interface requirements:

- [E-STATE](../../../spec/requirements/core/state.md)
- [R-GNSS-CONTROL](../../../spec/requirements/runtime/gnss/control.md)
- [R-ZUPT](../../../spec/requirements/runtime/zero-velocity.md)
- [R-NAV-OUTPUT](../../../spec/requirements/runtime/navigation-output.md)
- [R-INS-ATTACHMENT](../../../spec/requirements/runtime/ins-attachment.md)

FHA effects: [FHA-C006-01](../../fha/cases/fha-c006-01.md),
[FHA-C007-01](../../fha/cases/fha-c007-01.md),
[FHA-C007-02](../../fha/cases/fha-c007-02.md),
[FHA-C021-01](../../fha/cases/fha-c021-01.md), [FHA-C024-01](../../fha/cases/fha-c024-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C001](../../scenarios/fmea.md#fmea-c001) | `NAV-MAP`. |
| [FMEA-C006](../../scenarios/fmea.md#fmea-c006) | `NAV-PROP`. |
| [FMEA-C007](../../scenarios/fmea.md#fmea-c007) | `NAV-RESET`. |
| [FMEA-C008](../../scenarios/fmea.md#fmea-c008) | `NAV-PROP`. |
| [FMEA-C011](../../scenarios/fmea.md#fmea-c011) | `NAV-PROP`. |
| [FMEA-C013](../../scenarios/fmea.md#fmea-c013) | `NAV-GNSS`, `NAV-MAP`. |
| [FMEA-C014](../../scenarios/fmea.md#fmea-c014) | `NAV-GNSS`. |
| [FMEA-C016](../../scenarios/fmea.md#fmea-c016) | `NAV-MAP`. |
| [FMEA-C017](../../scenarios/fmea.md#fmea-c017) | `NAV-MAP`. |
| [FMEA-C019](../../scenarios/fmea.md#fmea-c019) | `NAV-PROP`. |
| [FMEA-C020](../../scenarios/fmea.md#fmea-c020) | `NAV-MAP`, `NAV-RESET`. |
| [FMEA-C021](../../scenarios/fmea.md#fmea-c021) | `NAV-MAP`. |
| [FMEA-C022](../../scenarios/fmea.md#fmea-c022) | `NAV-MAP`. |
| [FMEA-C028](../../scenarios/fmea.md#fmea-c028) | `NAV-RESET`. |
| [FMEA-C033](../../scenarios/fmea.md#fmea-c033) | `NAV-MAP`. |
| [FMEA-C044](../../scenarios/fmea.md#fmea-c044) | `NAV-REST`. |
| [FMEA-C045](../../scenarios/fmea.md#fmea-c045) | `NAV-GNSS`. |
| [FMEA-C047](../../scenarios/fmea.md#fmea-c047) | `NAV-GNSS`. |
| [FMEA-C048](../../scenarios/fmea.md#fmea-c048) | `NAV-RESET`. |
| [FMEA-C051](../../scenarios/fmea.md#fmea-c051) | `NAV-MAP`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A03](../actions.md#fta-a03), [FTA-A04](../actions.md#fta-a04).
