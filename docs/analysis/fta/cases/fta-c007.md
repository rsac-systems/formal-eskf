# FTA-C007: Uncompensated or duplicated output discontinuity

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C007](../../scenarios/fta.md#fta-c007).

## Context and top event

Consumer with retained control reference during reset, attachment, rebase or restart. Bind
allowed transient, delivery pattern, modulo counter semantics and physical point.

**Top event:** A producer/consumer reference relation changes incorrectly beyond the allowed
reset/frame transient at the relevant event.

## Fault logic

```mermaid
flowchart TD
    RESET_ACTUAL["RESET-ACTUAL: A real reset changes the published reference relation (condition)"]
    RESET_BAD_REPORT["RESET-BAD-REPORT: The required compensation protocol fails (OR)"]
    RESET_DELTA["RESET-DELTA: Reset record has the wrong change or identity (undeveloped)"]
    RESET_PARTIAL["RESET-PARTIAL: Partial reset history is exposed coherently only in name (undeveloped)"]
    RESET_RECEIVER["RESET-RECEIVER: Consumer misses or repeats a required compensation (undeveloped)"]
    RESET_SPURIOUS["RESET-SPURIOUS: A non-reset changes the physical command relation (undeveloped)"]
    RESET_UNCOMP["RESET-UNCOMP: A real reset is not correctly compensated (AND)"]
    T007["T007: Reset or frame event changes the consumer relation incorrectly (OR)"]
    RESET_BAD_REPORT --> RESET_DELTA
    RESET_BAD_REPORT --> RESET_RECEIVER
    RESET_UNCOMP --> RESET_ACTUAL
    RESET_UNCOMP --> RESET_BAD_REPORT
    T007 --> RESET_UNCOMP
    T007 --> RESET_SPURIOUS
    T007 --> RESET_PARTIAL
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `RESET-ACTUAL` | A committed real state reset requires the receiver to compensate its retained reference under the declared delta/counter protocol. Ordinary tracking and pure rebase are excluded. **condition; owner:** Reset producer. Ordinary enabling/use condition, not an additional independent fault. |
| `RESET-BAD-REPORT` | The required compensation protocol fails **OR:** Either producer record semantics or actual reception/application can fail the matching compensation. |
| `RESET-DELTA` | The emitted delta, physical point/frame, count, accumulation order or generation does not describe the actual reset sufficiently for the receiving protocol. **undeveloped; owner:** Reset/publication owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `RESET-PARTIAL` | A failed or wrongly ordered multi-owner reset leaves current/history/reference/delta from incompatible transactions and exposes that inconsistent relation to the consumer. An already published valid earlier phase is not itself this failure. **undeveloped; owner:** Session/output transaction. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `RESET-RECEIVER` | Transport/sample loss, wrap ambiguity, restart confusion or consumer handling causes a required reset to be applied zero or multiple times to its reference. **undeveloped; owner:** Transport and controller. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `RESET-SPURIOUS` | A pure coordinate event or ordinary tracking update is mislabeled/applied as a reset or changes physical outputs/setpoints incorrectly beyond the permitted discontinuity envelope. **undeveloped; owner:** Frame/output/consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `RESET-UNCOMP` | A real reset is not correctly compensated **AND:** A bad reset record alone is not a physical tracking discontinuity in the absence of its relevant reset; spurious actions are modeled separately. |
| `T007` | Reset or frame event changes the consumer relation incorrectly **OR:** Real-reset compensation, non-reset corruption and exposed transaction inconsistency are distinct immediate paths to the specified discontinuity. |

## Qualitative evaluation

4 minimal sets over 5 leaf predicates; all 32 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `RESET-PARTIAL` }
- { `RESET-SPURIOUS` }
- { `RESET-ACTUAL`, `RESET-DELTA` }
- { `RESET-ACTUAL`, `RESET-RECEIVER` }

RESET-ACTUAL is an ordinary required event, not a failure. Two labels in a minimal set
therefore do not imply fault tolerance. A finite counter cannot identify arbitrarily many
missed events; separate-topic publication is not a callback-wide transaction.

## Negative and containment review

Exercise a true reset with correct record and once-only consumption, then incorrect delta
and skipped/duplicated consumption. Exercise pure rebase without reset and a failed late
history preparation. Compare the physical target relation, not only counters or internal
state equality.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

The order-sensitive leaves require an event/state-machine argument. The graph does not
demonstrate controller compensation, counter-loss bounds, or same-cycle reset order under
every schedule.

Functional/interface requirements:

- [R-NAV-OUTPUT](../../../spec/requirements/runtime/navigation-output.md)
- [R-INS-ATTACHMENT](../../../spec/requirements/runtime/ins-attachment.md)
- [R-ORIGIN-REBASE](../../../spec/requirements/runtime/origin-rebasing.md)
- [PX4-OUT](../../../spec/requirements/integration/px4/publication.md)
- [R-PX4-SENSOR-POSITIONS](../../../spec/requirements/integration/px4/sensor-positions.md)

FHA effects: [FHA-C011-01](../../fha/cases/fha-c011-01.md),
[FHA-C011-02](../../fha/cases/fha-c011-02.md), [FHA-C018-01](../../fha/cases/fha-c018-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C004](../../scenarios/fmea.md#fmea-c004) | `RESET-SPURIOUS`. |
| [FMEA-C007](../../scenarios/fmea.md#fmea-c007) | `RESET-PARTIAL`. |
| [FMEA-C018](../../scenarios/fmea.md#fmea-c018) | `RESET-PARTIAL`. |
| [FMEA-C020](../../scenarios/fmea.md#fmea-c020) | `RESET-DELTA`, `RESET-PARTIAL`. Coordinate-only rebase and a physical measurement reset require different consumer records; neither is automatically a controller discontinuity. |
| [FMEA-C021](../../scenarios/fmea.md#fmea-c021) | `RESET-DELTA`. |
| [FMEA-C022](../../scenarios/fmea.md#fmea-c022) | `RESET-SPURIOUS`. |
| [FMEA-C030](../../scenarios/fmea.md#fmea-c030) | `RESET-PARTIAL`, `RESET-SPURIOUS`. |
| [FMEA-C036](../../scenarios/fmea.md#fmea-c036) | `RESET-PARTIAL`. |
| [FMEA-C038](../../scenarios/fmea.md#fmea-c038) | `RESET-PARTIAL`. |
| [FMEA-C048](../../scenarios/fmea.md#fmea-c048) | `RESET-DELTA`. |
| [FMEA-C053](../../scenarios/fmea.md#fmea-c053) | `RESET-PARTIAL`. |
| [FMEA-C057](../../scenarios/fmea.md#fmea-c057) | `RESET-DELTA`, `RESET-SPURIOUS`. |
| [FMEA-C059](../../scenarios/fmea.md#fmea-c059) | `RESET-DELTA`. |
| [FMEA-C062](../../scenarios/fmea.md#fmea-c062) | `RESET-DELTA`, `RESET-RECEIVER`, `RESET-SPURIOUS`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A03](../actions.md#fta-a03).
