# FTA-C010: Assurance acceptance uses misleading evidence

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C010](../../scenarios/fta.md#fta-c010).

## Context and top event

A named project release, supported configuration or verification-scope acceptance decision.
This is a process boundary, not an in-flight sensor function.

**Top event:** That decision relies on evidence that does not support the accepted identity,
property, domain or physical claim.

## Fault logic

```mermaid
flowchart TD
    ASSURE_ACCEPT["ASSURE-ACCEPT: Acceptance decision relies on the evidence (condition)"]
    ASSURE_BAD["ASSURE-BAD: Evidence is insufficient or misleading for the claim (OR)"]
    ASSURE_IDENTITY["ASSURE-IDENTITY: Evidence does not match the accepted subject (undeveloped)"]
    ASSURE_ORACLE["ASSURE-ORACLE: Shared model or answer bias makes the evidence misleading (undeveloped)"]
    ASSURE_PROPERTY["ASSURE-PROPERTY: Evidence omits a required property or domain (undeveloped)"]
    ASSURE_REPLAY["ASSURE-REPLAY: Replay assumptions are promoted to deployment evidence (undeveloped)"]
    ASSURE_TOOL["ASSURE-TOOL: Report or verification execution is misrepresented (undeveloped)"]
    T010["T010: Acceptance uses inapplicable or misleading evidence (AND)"]
    ASSURE_BAD --> ASSURE_IDENTITY
    ASSURE_BAD --> ASSURE_PROPERTY
    ASSURE_BAD --> ASSURE_ORACLE
    ASSURE_BAD --> ASSURE_REPLAY
    ASSURE_BAD --> ASSURE_TOOL
    T010 --> ASSURE_BAD
    T010 --> ASSURE_ACCEPT
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `ASSURE-ACCEPT` | A release/profile/scope acceptance decision actually relies on the affected evidence or analysis assertion. Running a local experiment without making that decision is not this condition. **condition; owner:** Release/assurance owner. Ordinary enabling/use condition, not an additional independent fault. |
| `ASSURE-BAD` | Evidence is insufficient or misleading for the claim **OR:** Identity, claimed property, oracle, replay premise and execution/report semantics are different routes to inapplicable evidence; they can share a cause and overlap. |
| `ASSURE-IDENTITY` | The evidence source/build/configuration/target/dependency/assumption identity differs from the intended acceptance subject without a justified refinement/reuse argument, but the evidence package represents it as applicable. **undeveloped; owner:** Evidence/release owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ASSURE-ORACLE` | The offered evidence shares a wrong specification/model/oracle or prior-answer-led omission, suppresses adverse facts or confuses correlated reference data with independent truth, so it cannot support the proposed claim. **undeveloped; owner:** Analysis/test/model owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ASSURE-PROPERTY` | The proposed assurance claim exceeds the bounded property/domain actually examined; absent producers, unwinding, unexecuted tests or proof gaps are omitted or represented as completed in that claim. **undeveloped; owner:** Verification/requirements owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ASSURE-REPLAY` | Synthetic quality/context/prior data, segmentation, omitted delays, gaps or truth reuse in host replay are not preserved in its proposed claim, which asserts production behavior or accuracy the replay did not evaluate. **undeveloped; owner:** Replay and assurance owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `ASSURE-TOOL` | A parser, runner, summary, solver/tool boundary or analysis evaluator reports an incomplete/failed/unexecuted/stale result as a valid result for the acceptance decision. **undeveloped; owner:** Tool/evidence owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `T010` | Acceptance uses inapplicable or misleading evidence **AND:** An imperfect artifact alone does not equal an acceptance escape. The affected decision must rely on it. There is no claim that a flight failure follows without an additional product/mission chain. |

## Qualitative evaluation

5 minimal sets over 6 leaf predicates; all 64 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `ASSURE-ACCEPT`, `ASSURE-IDENTITY` }
- { `ASSURE-ACCEPT`, `ASSURE-ORACLE` }
- { `ASSURE-ACCEPT`, `ASSURE-PROPERTY` }
- { `ASSURE-ACCEPT`, `ASSURE-REPLAY` }
- { `ASSURE-ACCEPT`, `ASSURE-TOOL` }

Multiple tools can confirm one wrong model. A correct script-generated cut set likewise
verifies Boolean algebra, not the physical tree. Unassessed FHA effects, undeveloped FTA
leaves and pending evidence must remain visible instead of becoming a green coverage
percentage.

## Negative and containment review

Present deliberately stale profile evidence, an unexecuted test, a shared wrong oracle and a
replay using substituted quality/prior data. Inspect the actual acceptance record for an
explicit bounded claim or refusal. A local reported failure that is properly rejected is not
this top event.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

No release authority, certification approval or automatic risk closure is created here.
Software tools and review procedures require their own bounded validation. Host-only
requirements stay in this assurance tree rather than being invented as aircraft functions.

Functional/interface requirements:

- [PX4-VERIFY](../../../spec/requirements/integration/px4/acceptance.md)
- [SW-REPLAY](../../../spec/requirements/software/replay-aiding.md)
- [C-NUMERICAL-ACCEPTANCE](../../../spec/requirements/common/numerical-acceptance.md)

FHA effects: Not an in-flight FHA function; this is the assurance acceptance boundary.

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C015](../../scenarios/fmea.md#fmea-c015) | `ASSURE-IDENTITY`, `ASSURE-ORACLE`, `ASSURE-PROPERTY`. |
| [FMEA-C066](../../scenarios/fmea.md#fmea-c066) | `ASSURE-IDENTITY`. |
| [FMEA-C068](../../scenarios/fmea.md#fmea-c068) | `ASSURE-REPLAY`. |
| [FMEA-C069](../../scenarios/fmea.md#fmea-c069) | `ASSURE-REPLAY`. |
| [FMEA-C070](../../scenarios/fmea.md#fmea-c070) | `ASSURE-REPLAY`. |
| [FMEA-C071](../../scenarios/fmea.md#fmea-c071) | `ASSURE-REPLAY`. |
| [FMEA-C072](../../scenarios/fmea.md#fmea-c072) | `ASSURE-IDENTITY`, `ASSURE-ORACLE`, `ASSURE-PROPERTY`, `ASSURE-TOOL`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A04](../actions.md#fta-a04).
