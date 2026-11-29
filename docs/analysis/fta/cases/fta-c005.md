# FTA-C005: Required service unavailable beyond its allowance

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C005](../../scenarios/fta.md#fta-c005).

## Context and top event

Choose one service, phase and maximum tolerated outage measured from last acceptable
delivery (or a startup request). Source-loss leaves include owner expiry and unsuccessful
timely recovery; they do not equate one missing sample with service loss.

**Top event:** No acceptable instance of that required service is available to its receiver
by the agreed response endpoint.

## Fault logic

```mermaid
flowchart TD
    HEIGHT_BARO_LOST["HEIGHT-BARO-LOST: Barometer route cannot support height at the deadline (undeveloped)"]
    HEIGHT_COMMON_LOST["HEIGHT-COMMON-LOST: Shared height coordination removes both routes (undeveloped)"]
    HEIGHT_DUAL["HEIGHT-DUAL: Two eligible routes can each support required relative height (condition)"]
    HEIGHT_GNSS_LOST["HEIGHT-GNSS-LOST: GNSS route cannot support height at the deadline (undeveloped)"]
    HEIGHT_NO_BARO["HEIGHT-NO-BARO: Barometric height is not available by the endpoint (OR)"]
    HEIGHT_NO_GNSS["HEIGHT-NO-GNSS: GNSS height is not available by the endpoint (OR)"]
    LOSS_DELIVERY["LOSS-DELIVERY: No timely usable estimate reaches the receiver (undeveloped)"]
    LOSS_DUAL["LOSS-DUAL: Neither eligible alternative supports required height (AND)"]
    LOSS_FALSE["LOSS-FALSE: Healthy required service is needlessly withheld (undeveloped)"]
    LOSS_FAULT["LOSS-FAULT: Session fault withdraws required service through deadline (undeveloped)"]
    LOSS_INIT["LOSS-INIT: Supported service never becomes ready by its deadline (undeveloped)"]
    LOSS_SOURCE["LOSS-SOURCE: The only applicable source/support path expires (undeveloped)"]
    T005["T005: Required service remains unavailable beyond its allowance (OR)"]
    HEIGHT_NO_BARO --> HEIGHT_BARO_LOST
    HEIGHT_NO_BARO --> HEIGHT_COMMON_LOST
    HEIGHT_NO_GNSS --> HEIGHT_GNSS_LOST
    HEIGHT_NO_GNSS --> HEIGHT_COMMON_LOST
    LOSS_DUAL --> HEIGHT_DUAL
    LOSS_DUAL --> HEIGHT_NO_GNSS
    LOSS_DUAL --> HEIGHT_NO_BARO
    T005 --> LOSS_FAULT
    T005 --> LOSS_INIT
    T005 --> LOSS_SOURCE
    T005 --> LOSS_DELIVERY
    T005 --> LOSS_FALSE
    T005 --> LOSS_DUAL
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `HEIGHT-BARO-LOST` | The barometer route cannot supply accepted support by the same endpoint because its own admission, data, fusion or recovery fails. A retained offset alone is not current support. **undeveloped; owner:** Barometer owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `HEIGHT-COMMON-LOST` | A single shared height-reference/coordinator failure leaves both configured height routes unable to supply their required usable product by the same endpoint. The two instances below name this identical occurrence. **undeveloped; owner:** Height coordination. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `HEIGHT-DUAL` | The assessed profile selects relative/geometric height and configures GNSS-height and barometer as alternative support routes, each sufficient when healthy under its admission/expiry/recovery rules. This is an intended route capability, not a claim that both are currently healthy, independently referenced, or sufficient for vertical speed. **condition; owner:** Deployment profile. Ordinary enabling/use condition, not an additional independent fault. |
| `HEIGHT-GNSS-LOST` | The GNSS-height route cannot supply accepted support by the declared endpoint because its own admission, data, fusion or recovery fails. It cannot be replaced by horizontal GNSS support. **undeveloped; owner:** GNSS-height owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `HEIGHT-NO-BARO` | Barometric height is not available by the endpoint **OR:** The shared occurrence is reused, not copied into an independent barometer failure. |
| `HEIGHT-NO-GNSS` | GNSS height is not available by the endpoint **OR:** Either its own route fails or the shared coordinator prevents its usable product. |
| `LOSS-DELIVERY` | Processing, publication, transport or consumer admission prevents timely delivery of the required service through the allowance, including intermittent arrivals that never supply an admissible update. **undeveloped; owner:** Execution/output/receiver. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `LOSS-DUAL` | Neither eligible alternative supports required height **AND:** In this explicitly two-route height context, either qualified route would suffice; both must be unavailable at the same exhausted response endpoint. This does not model transition duration or independent source probabilities. |
| `LOSS-FALSE` | A false fault, incorrect blanket prerequisite or policy/mode mapping withholds an otherwise supported required service through the allowance. This is distinct from correct protective withdrawal. **undeveloped; owner:** Capability/adapter/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `LOSS-FAULT` | A genuine IMU/history/numerical or ownership fault causes required service withdrawal that persists beyond the selected consumer allowance. Correct fault detection is included, not counted as an additional failure. **undeveloped; owner:** Session/platform. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `LOSS-INIT` | With admitted inputs and the selected supported profile, startup/recovery cannot provide the required service within its allowance. Legitimate refusal outside the admitted envelope is excluded here. **undeveloped; owner:** Initialization/caller. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `LOSS-SOURCE` | For the selected attitude/heading/translation/global component, its sole admissible support/reference route is absent, disabled, repeatedly rejected or expires beyond the allowance. Other unusable components are not credited as replacement support. **undeveloped; owner:** Source/capability owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `T005` | Required service remains unavailable beyond its allowance **OR:** Required service can be lost at preparation, support, execution/delivery or admission. LOSS-SOURCE is the sole-route context; LOSS-DUAL expands the admitted height-alternative context rather than assuming all missing sensors must fail together. |

## Qualitative evaluation

7 minimal sets over 9 leaf predicates; all 512 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `LOSS-DELIVERY` }
- { `LOSS-FALSE` }
- { `LOSS-FAULT` }
- { `LOSS-INIT` }
- { `LOSS-SOURCE` }
- { `HEIGHT-COMMON-LOST`, `HEIGHT-DUAL` }
- { `HEIGHT-BARO-LOST`, `HEIGHT-DUAL`, `HEIGHT-GNSS-LOST` }

The dual-height branch reduces to either both individual unavailable routes or the shared
coordinator occurrence, each with HEIGHT-DUAL. A singleton LOSS-FAULT is a composite
withdrawal-through-deadline event, not proof of an elementary single-point defect. A
correctly inhibited heading/global function is not a total attitude loss.

## Negative and containment review

Use a prescribed event timeline: one qualified height route remains, then both expire, then
a common reference/coordinator failure. Confirm the selected height service and endpoint,
not all navigation flags. Separately exercise protected shutdown and false blanket shutdown
while a consumer observes age independently of the stalled producer.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

All source modes must be instantiated separately; both-height alternatives apply only to the
named relative/geometric height contract. A static gate does not prove
recovery-before-deadline or cover every switching trajectory. The consumer response after
loss remains the FHA obligation.

Functional/interface requirements:

- [R-INS-CAPABILITIES](../../../spec/requirements/runtime/ins-capabilities.md)
- [R-INS-CONTINUITY](../../../spec/requirements/runtime/ins-continuity.md)
- [R-HEIGHT-AIDING](../../../spec/requirements/runtime/height-aiding.md)
- [PX4-LIFE](../../../spec/requirements/integration/px4/lifecycle.md)
- [PX4-RT](../../../spec/requirements/integration/px4/real-time.md)
- [PX4-OUT](../../../spec/requirements/integration/px4/publication.md)

FHA effects: [FHA-C001-01](../../fha/cases/fha-c001-01.md),
[FHA-C003-01](../../fha/cases/fha-c003-01.md),
[FHA-C005-01](../../fha/cases/fha-c005-01.md),
[FHA-C005-02](../../fha/cases/fha-c005-02.md),
[FHA-C014-01](../../fha/cases/fha-c014-01.md),
[FHA-C017-01](../../fha/cases/fha-c017-01.md),
[FHA-C017-02](../../fha/cases/fha-c017-02.md),
[FHA-C019-01](../../fha/cases/fha-c019-01.md),
[FHA-C022-01](../../fha/cases/fha-c022-01.md), [FHA-C023-01](../../fha/cases/fha-c023-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C006](../../scenarios/fmea.md#fmea-c006) | `LOSS-FAULT`. Correct numerical rejection can still enter the loss path if withdrawal outlasts the required service allowance. |
| [FMEA-C014](../../scenarios/fmea.md#fmea-c014) | `LOSS-SOURCE`. |
| [FMEA-C024](../../scenarios/fmea.md#fmea-c024) | `LOSS-DELIVERY`, `LOSS-FAULT`. |
| [FMEA-C031](../../scenarios/fmea.md#fmea-c031) | `LOSS-FALSE`, `LOSS-INIT`. |
| [FMEA-C034](../../scenarios/fmea.md#fmea-c034) | `LOSS-FALSE`. |
| [FMEA-C036](../../scenarios/fmea.md#fmea-c036) | `LOSS-FALSE`, `LOSS-FAULT`. |
| [FMEA-C043](../../scenarios/fmea.md#fmea-c043) | `LOSS-SOURCE`. |
| [FMEA-C045](../../scenarios/fmea.md#fmea-c045) | `LOSS-SOURCE`. |
| [FMEA-C046](../../scenarios/fmea.md#fmea-c046) | `LOSS-SOURCE`. |
| [FMEA-C053](../../scenarios/fmea.md#fmea-c053) | `HEIGHT-BARO-LOST`, `HEIGHT-COMMON-LOST`, `HEIGHT-GNSS-LOST`, `LOSS-SOURCE`. |
| [FMEA-C054](../../scenarios/fmea.md#fmea-c054) | `LOSS-SOURCE`. |
| [FMEA-C058](../../scenarios/fmea.md#fmea-c058) | `LOSS-SOURCE`. |
| [FMEA-C060](../../scenarios/fmea.md#fmea-c060) | `LOSS-FALSE`. |
| [FMEA-C063](../../scenarios/fmea.md#fmea-c063) | `LOSS-DELIVERY`, `LOSS-FAULT`. |
| [FMEA-C065](../../scenarios/fmea.md#fmea-c065) | `LOSS-DELIVERY`. |
| [FMEA-C066](../../scenarios/fmea.md#fmea-c066) | `LOSS-INIT`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A03](../actions.md#fta-a03), [FTA-A04](../actions.md#fta-a04).
