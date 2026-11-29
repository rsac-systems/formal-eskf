# FTA-C008: Overstated confidence or availability is relied on

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C008](../../scenarios/fta.md#fta-c008).

## Context and top event

A named internal admission policy, external mode/accuracy decision or operator action at a
known evidence epoch; define the physical/provenance claim the field is supposed to support.
An unused display alone does not satisfy the top event.

**Top event:** The decision relies on a stronger confidence/support assertion than the
available evidence justifies.

## Fault logic

```mermaid
flowchart TD
    CONF_CORRELATED["CONF-CORRELATED: Correlated inputs are interpreted as independent support (undeveloped)"]
    CONF_NUM["CONF-NUM: P or diagnostic evidence overstates support (undeveloped)"]
    CONF_PROXY["CONF-PROXY: Delayed or wrong-point proxy is used as a stronger bound (undeveloped)"]
    CONF_STATUS["CONF-STATUS: Wrong status evidence grants unjustified confidence (undeveloped)"]
    CONF_WRONG["CONF-WRONG: Evidence overstates the claimed knowledge (OR)"]
    REG_AS_AID["REG-AS-AID: Numerical intervention is counted as physical support (undeveloped)"]
    T008["T008: A decision relies on overstated confidence or availability (AND)"]
    USE_CONFIDENCE["USE-CONFIDENCE: A decision relies on the affected confidence or availability (condition)"]
    CONF_WRONG --> CONF_NUM
    CONF_WRONG --> CONF_CORRELATED
    CONF_WRONG --> CONF_PROXY
    CONF_WRONG --> REG_AS_AID
    CONF_WRONG --> CONF_STATUS
    T008 --> CONF_WRONG
    T008 --> USE_CONFIDENCE
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `CONF-CORRELATED` | Shared IMU, GNSS/barometer offset, frame or magnetic reference information is reused so the resulting reported confidence/support overstates physical knowledge for the decision. **undeveloped; owner:** Estimator/model architecture. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `CONF-NUM` | Numerical/noise/model/solve/update behavior makes P or diagnostic evidence inconsistent with its declared model/provenance, or overstates the physical claim used by the receiver. Finite PSD matrices need not describe the actual physical error. **undeveloped; owner:** Core and diagnostics. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `CONF-PROXY` | A delayed IMU-point uncertainty proxy is interpreted as a full current body/global-point uncertainty or calibrated accuracy bound that it does not supply. **undeveloped; owner:** Output/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `CONF-STATUS` | Stale, unevaluated, wrong-source or partial-success diagnostics are interpreted as a current healthy/support result beyond their actual meaning. **undeveloped; owner:** Diagnostic producer/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `CONF-WRONG` | Evidence overstates the claimed knowledge **OR:** These describe erroneous numerical evidence, information assumptions, proxy meaning, numerical provenance or status. A plain small covariance is not itself a fault without the stronger claim/use. |
| `REG-AS-AID` | Numerical regularization, seed/gauge or reduced P without qualified real support is accepted as restored observable/usable state. This is the same provenance error in confidence and readiness trees. **undeveloped; owner:** Continuity/capability/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `T008` | A decision relies on overstated confidence or availability **AND:** The overstated claim and the decision using it must refer to the same evidence. No independent state-truth monitor is assumed. |
| `USE-CONFIDENCE` | An estimator policy or external consumer actually uses the affected uncertainty/support evidence to admit a source, mode, reset or continued operation. Merely displaying it without a decision is excluded. **condition; owner:** Policy/consumer. Ordinary enabling/use condition, not an additional independent fault. |

## Qualitative evaluation

5 minimal sets over 6 leaf predicates; all 64 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `CONF-CORRELATED`, `USE-CONFIDENCE` }
- { `CONF-NUM`, `USE-CONFIDENCE` }
- { `CONF-PROXY`, `USE-CONFIDENCE` }
- { `CONF-STATUS`, `USE-CONFIDENCE` }
- { `REG-AS-AID`, `USE-CONFIDENCE` }

Exact-real covariance properties do not justify physical consistency, and correlated checks
are not independent protections. REG-AS-AID is shared with FTA-C012; do not count two
separate causes when comparing the top events.

## Negative and containment review

With independent truth, introduce correlated aiding or an unsupported regularized state with
small P; observe the actual policy decision. Contrast a correctly interpreted delayed proxy
and an unused diagnostic. Record zero-residual updates and P separately rather than treating
no mean change as no information change.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

Confidence calibration, conditioning/noise bounds and consumer interpretations remain
qualification inputs. This tree is not a statistical consistency proof or probability of
misleading information.

Functional/interface requirements:

- [R-INS-CONTINUITY](../../../spec/requirements/runtime/ins-continuity.md)
- [R-INS-CAPABILITIES](../../../spec/requirements/runtime/ins-capabilities.md)
- [R-NAV-OUTPUT](../../../spec/requirements/runtime/navigation-output.md)
- [R-INS-DIAGNOSTICS](../../../spec/requirements/runtime/diagnostics.md)
- [R-PX4-STATUS](../../../spec/requirements/integration/px4/status.md)

FHA effects: [FHA-C012-01](../../fha/cases/fha-c012-01.md),
[FHA-C012-02](../../fha/cases/fha-c012-02.md),
[FHA-C013-01](../../fha/cases/fha-c013-01.md),
[FHA-C016-01](../../fha/cases/fha-c016-01.md),
[FHA-C022-01](../../fha/cases/fha-c022-01.md),
[FHA-C024-01](../../fha/cases/fha-c024-01.md), [FHA-C016-02](../../fha/cases/fha-c016-02.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C002](../../scenarios/fmea.md#fmea-c002) | `CONF-NUM`. |
| [FMEA-C003](../../scenarios/fmea.md#fmea-c003) | `CONF-NUM`. |
| [FMEA-C006](../../scenarios/fmea.md#fmea-c006) | `CONF-NUM`. |
| [FMEA-C009](../../scenarios/fmea.md#fmea-c009) | `CONF-NUM`. |
| [FMEA-C010](../../scenarios/fmea.md#fmea-c010) | `CONF-NUM`. |
| [FMEA-C011](../../scenarios/fmea.md#fmea-c011) | `CONF-CORRELATED`, `CONF-NUM`. |
| [FMEA-C012](../../scenarios/fmea.md#fmea-c012) | `CONF-NUM`. |
| [FMEA-C013](../../scenarios/fmea.md#fmea-c013) | `CONF-CORRELATED`. |
| [FMEA-C014](../../scenarios/fmea.md#fmea-c014) | `CONF-STATUS`. |
| [FMEA-C015](../../scenarios/fmea.md#fmea-c015) | `CONF-NUM`. Only the applied model/numerical effect is here; unsupported equivalence claims belong to FTA-C010. |
| [FMEA-C017](../../scenarios/fmea.md#fmea-c017) | `CONF-PROXY`. |
| [FMEA-C028](../../scenarios/fmea.md#fmea-c028) | `CONF-STATUS`. |
| [FMEA-C034](../../scenarios/fmea.md#fmea-c034) | `CONF-STATUS`. |
| [FMEA-C035](../../scenarios/fmea.md#fmea-c035) | `CONF-NUM`, `REG-AS-AID`. |
| [FMEA-C037](../../scenarios/fmea.md#fmea-c037) | `CONF-NUM`, `CONF-STATUS`. |
| [FMEA-C039](../../scenarios/fmea.md#fmea-c039) | `CONF-NUM`. |
| [FMEA-C040](../../scenarios/fmea.md#fmea-c040) | `CONF-STATUS`. |
| [FMEA-C042](../../scenarios/fmea.md#fmea-c042) | `CONF-CORRELATED`. |
| [FMEA-C044](../../scenarios/fmea.md#fmea-c044) | `CONF-NUM`, `CONF-STATUS`. ZUPT can be a genuine conditional rest observation. False rest or promotion to navigation aiding is the issue; it is not automatically numerical regularization. |
| [FMEA-C046](../../scenarios/fmea.md#fmea-c046) | `CONF-STATUS`. |
| [FMEA-C047](../../scenarios/fmea.md#fmea-c047) | `CONF-STATUS`. |
| [FMEA-C048](../../scenarios/fmea.md#fmea-c048) | `CONF-NUM`. |
| [FMEA-C052](../../scenarios/fmea.md#fmea-c052) | `CONF-CORRELATED`. |
| [FMEA-C054](../../scenarios/fmea.md#fmea-c054) | `CONF-NUM`, `CONF-STATUS`. A permitted deadzone can reduce P under a physically wrong pressure model; shared-source independence is not needed for this path. |
| [FMEA-C056](../../scenarios/fmea.md#fmea-c056) | `CONF-CORRELATED`. |
| [FMEA-C060](../../scenarios/fmea.md#fmea-c060) | `CONF-STATUS`. |
| [FMEA-C061](../../scenarios/fmea.md#fmea-c061) | `CONF-PROXY`. |
| [FMEA-C066](../../scenarios/fmea.md#fmea-c066) | `CONF-NUM`. |
| [FMEA-C067](../../scenarios/fmea.md#fmea-c067) | `CONF-NUM`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A04](../actions.md#fta-a04).
