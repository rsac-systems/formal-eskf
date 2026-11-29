# FTA-C012: Initialization or recovery readiness is overaccepted

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C012](../../scenarios/fta.md#fta-c012).

## Context and top event

One named requested mode/operation with explicit state/reference prerequisites during
startup, degraded operation, attachment or recovery.

**Top event:** The consumer admits that operation while a required observable/reference
state is absent.

## Fault logic

```mermaid
flowchart TD
    READY_FALSE["READY-FALSE: Readiness assertion exceeds observable/reference support (OR)"]
    READY_MAPPING["READY-MAPPING: Adapter or consumer readiness mapping overpromotes state (undeveloped)"]
    READY_REFERENCE["READY-REFERENCE: Reference identity is mistaken for supported navigation (undeveloped)"]
    READY_SEED["READY-SEED: Seed or tilt milestone is overinterpreted (undeveloped)"]
    READY_SOURCE["READY-SOURCE: Receipt or partial recovery is treated as full support (undeveloped)"]
    REG_AS_AID["REG-AS-AID: Numerical intervention is counted as physical support (undeveloped)"]
    T012["T012: Consumer accepts readiness without its required state (AND)"]
    USE_READY["USE-READY: Consumer admits the requested state-dependent operation (condition)"]
    READY_FALSE --> READY_SEED
    READY_FALSE --> READY_REFERENCE
    READY_FALSE --> READY_SOURCE
    READY_FALSE --> REG_AS_AID
    READY_FALSE --> READY_MAPPING
    T012 --> READY_FALSE
    T012 --> USE_READY
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `READY-FALSE` | Readiness assertion exceeds observable/reference support **OR:** These identify seed, geometric reference, source recovery, numerical provenance and interface interpretation errors. Full covariance coupling does not itself establish observability of every state. |
| `READY-MAPPING` | Correct separate capability/status facts are combined, omitted or interpreted into a readiness assertion that promises an unavailable required state. Compatibility fields are represented as stronger support than the portable facts; actual operation admission is separate. **undeveloped; owner:** Adapter and consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `READY-REFERENCE` | An origin/reference candidate, relative yaw or absent MSL datum is treated as a usable true-North/global/height state before the corresponding support exists. **undeveloped; owner:** Attachment/capability/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `READY-SEED` | A seeded state, prior, completed tilt latch or small covariance is treated as establishing an unobserved state or physical accuracy prerequisite that it does not establish. **undeveloped; owner:** Startup/capability/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `READY-SOURCE` | A received/qualified but unfused source, rejected update, stale generation or recovery of only one observed subspace is treated as support for an unmet requested state. Includes height-only recovery incorrectly used as independent vertical-speed qualification. **undeveloped; owner:** Source/continuity/capability. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `REG-AS-AID` | Numerical regularization, seed/gauge or reduced P without qualified real support is accepted as restored observable/usable state. This is the same provenance error in confidence and readiness trees. **undeveloped; owner:** Continuity/capability/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `T012` | Consumer accepts readiness without its required state **AND:** An unjustified assertion and admission based on it are both needed. Legitimate tilt-only operation without navigation is not a failure unless the requested operation needs the missing state. |
| `USE-READY` | The consumer actually admits a requested initialization/recovery-dependent mode/operation using the affected readiness information. A stored readiness bit alone is not this decision. **condition; owner:** Mode/policy consumer. Ordinary enabling/use condition, not an additional independent fault. |

## Qualitative evaluation

5 minimal sets over 6 leaf predicates; all 64 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `READY-MAPPING`, `USE-READY` }
- { `READY-REFERENCE`, `USE-READY` }
- { `READY-SEED`, `USE-READY` }
- { `READY-SOURCE`, `USE-READY` }
- { `REG-AS-AID`, `USE-READY` }

One full INS can legitimately provide partial service. The failure is overclaiming what a
requested mode needs, not missing observability of unused states. REG-AS-AID is the
identical numerical-provenance event used by FTA-C008. Preserving useful partial service is
checked separately from preventing overadmission.

## Negative and containment review

Exercise seed-only, tilt-only, relative-heading, reference-candidate, regularized and
height-only recovery conditions with a consumer prerequisite matrix. Check both forbidden
and permitted modes. Establish real velocity support separately from height recovery; do not
manufacture a velocity observation to make a flag pass.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

The current PX4 z/vz compatibility OR is an interface fact, not by itself a confirmed
defect. Actual modes and their prerequisite interpretation need consumer qualification;
universal arming thresholds are not invented.

Functional/interface requirements:

- [R-INS-STARTUP](../../../spec/requirements/runtime/ins-startup.md)
- [R-TILT-ALIGNMENT](../../../spec/requirements/runtime/tilt-alignment.md)
- [R-INS-CAPABILITIES](../../../spec/requirements/runtime/ins-capabilities.md)
- [R-INS-ATTACHMENT](../../../spec/requirements/runtime/ins-attachment.md)
- [R-INS-CONTINUITY](../../../spec/requirements/runtime/ins-continuity.md)
- [R-PX4-STATUS](../../../spec/requirements/integration/px4/status.md)

FHA effects: [FHA-C013-01](../../fha/cases/fha-c013-01.md),
[FHA-C022-01](../../fha/cases/fha-c022-01.md), [FHA-C023-01](../../fha/cases/fha-c023-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C026](../../scenarios/fmea.md#fmea-c026) | `READY-SOURCE`. |
| [FMEA-C031](../../scenarios/fmea.md#fmea-c031) | `READY-SEED`. |
| [FMEA-C032](../../scenarios/fmea.md#fmea-c032) | `READY-SEED`. |
| [FMEA-C033](../../scenarios/fmea.md#fmea-c033) | `READY-REFERENCE`, `READY-SEED`. |
| [FMEA-C034](../../scenarios/fmea.md#fmea-c034) | `READY-MAPPING`. |
| [FMEA-C035](../../scenarios/fmea.md#fmea-c035) | `READY-SOURCE`, `REG-AS-AID`. |
| [FMEA-C060](../../scenarios/fmea.md#fmea-c060) | `READY-MAPPING`. |
| [FMEA-C066](../../scenarios/fmea.md#fmea-c066) | `READY-MAPPING`, `READY-SEED`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A03](../actions.md#fta-a03), [FTA-A04](../actions.md#fta-a04).
