# FTA-C006: Incompatible sample or output epoch is used

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C006](../../scenarios/fta.md#fta-c006).

## Context and top event

A selected observation/fusion step or output-consuming decision, with named physical sample
epoch, known-at context, synchronization/age/skew tolerances and clock authorities.

**Top event:** The operation uses temporal information outside those tolerances for its
actual observation or decision.

## Fault logic

```mermaid
flowchart TD
    T006["T006: Fusion or consumer uses incompatible temporal information (OR)"]
    TIME_ACCEPT["TIME-ACCEPT: The selected observation is applied (OR)"]
    TIME_ALLOW["TIME-ALLOW: Selected observation is applied at fusion (condition)"]
    TIME_COMMON["TIME-COMMON: Shared clock error corrupts epoch and its apparent validation (undeveloped)"]
    TIME_CURSOR["TIME-CURSOR: Wrong interval or context is committed at fusion (undeveloped)"]
    TIME_FUSION["TIME-FUSION: Wrongly timed observation is applied (AND)"]
    TIME_OUTPUT["TIME-OUTPUT: Retained output is used with false freshness (undeveloped)"]
    TIME_PAIR["TIME-PAIR: Consumer combines incompatible phases or epochs (undeveloped)"]
    TIME_STAMP["TIME-STAMP: Observation epoch mapping is physically wrong (undeveloped)"]
    TIME_WRONG["TIME-WRONG: The observation time relation is wrong (OR)"]
    T006 --> TIME_FUSION
    T006 --> TIME_CURSOR
    T006 --> TIME_OUTPUT
    T006 --> TIME_PAIR
    TIME_ACCEPT --> TIME_ALLOW
    TIME_ACCEPT --> TIME_COMMON
    TIME_FUSION --> TIME_WRONG
    TIME_FUSION --> TIME_ACCEPT
    TIME_WRONG --> TIME_STAMP
    TIME_WRONG --> TIME_COMMON
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `T006` | Fusion or consumer uses incompatible temporal information **OR:** The timing error can be introduced at input mapping/admission, interval/context commitment, output freshness or consumer pairing. The branches overlap rather than represent independent channels. |
| `TIME-ACCEPT` | The selected observation reaches the fusion operation **OR:** The shared mechanism already includes the wrong comparison acceptance; it is not multiplied by an independent failed age check. |
| `TIME-ALLOW` | The selected observation survives selection/admission and is applied at the assessed fusion epoch. This ordinary use condition can be true for correctly or incorrectly timed data; physical alignment is a separate predicate. **condition; owner:** History/session. Ordinary enabling/use condition, not an additional independent fault. |
| `TIME-COMMON` | One shared clock/reference error both shifts the physical sample/fusion relation beyond tolerance and makes the admission comparison accept that same wrong relation. This node is identical in both branches. **undeveloped; owner:** Clock architecture. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `TIME-CURSOR` | An interval cursor, aggregate boundary, source generation, historical context or repeated/skipped completion is consumed at the wrong fusion epoch; the mismatch exceeds tolerance and affects the operation. **undeveloped; owner:** History/session phase owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `TIME-FUSION` | Wrongly timed observation is applied **AND:** Both terms refer to the same observation and fusion decision. A timestamp defect rejected before fusion does not satisfy this branch. |
| `TIME-OUTPUT` | A receiver uses retained/current-predictor output beyond its allowed physical age because epoch publication, clock comparison or its freshness interpretation is wrong. Includes use while the producer/backup is stalled. **undeveloped; owner:** Output and receiver. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `TIME-PAIR` | A consumer combines separately published attitude/navigation/uncertainty or reset products whose relevant epochs/phases differ beyond its pairing allowance, producing an invalid joint state/decision. **undeveloped; owner:** Receiving synchronization owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `TIME-STAMP` | The admitted clock mapping, configured delay, period offset, wrap or source time is wrong beyond the agreed synchronization tolerance for this observation, though raw numbers may be ordered. **undeveloped; owner:** Clock/adapter/history. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `TIME-WRONG` | The observation time relation is wrong **OR:** A local mapping error or the explicitly shared clock mechanism can produce the physical epoch mismatch. |

## Qualitative evaluation

5 minimal sets over 6 leaf predicates; all 64 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `TIME-COMMON` }
- { `TIME-CURSOR` }
- { `TIME-OUTPUT` }
- { `TIME-PAIR` }
- { `TIME-ALLOW`, `TIME-STAMP` }

TIME-COMMON appears once in a minimal set even though it drives two intermediate events. It
is not evidence of two independent errors. Arrival, selection, fusion and publication clocks
are different facts; monotonic numeric values can all be physically shifted.

## Negative and containment review

Supply a known physical event timeline with a shared clock shift and, separately, a local
wrong timestamp that is rejected before use. Check actual applied sample/context and
consumer pairing. Stalling the queue while the observer clock advances must not be simulated
by pausing both clocks.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

The shared-clock leaf is explicitly undeveloped until its producer/comparator domains are
pinned. Static Boolean equivalence does not verify temporal satisfiability, causal ordering
or synchronization accuracy.

Functional/interface requirements:

- [R-SENSOR-INPUT](../../../spec/requirements/runtime/sensor-input.md)
- [R-INS-SESSION](../../../spec/requirements/runtime/ins-session.md)
- [R-NAV-OUTPUT](../../../spec/requirements/runtime/navigation-output.md)
- [R-INS-DIAGNOSTICS](../../../spec/requirements/runtime/diagnostics.md)
- [PX4-OUT](../../../spec/requirements/integration/px4/publication.md)

FHA effects: [FHA-C010-01](../../fha/cases/fha-c010-01.md),
[FHA-C010-02](../../fha/cases/fha-c010-02.md), [FHA-C024-01](../../fha/cases/fha-c024-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C023](../../scenarios/fmea.md#fmea-c023) | `TIME-ALLOW`, `TIME-COMMON`, `TIME-STAMP`. |
| [FMEA-C024](../../scenarios/fmea.md#fmea-c024) | `TIME-CURSOR`. |
| [FMEA-C025](../../scenarios/fmea.md#fmea-c025) | `TIME-CURSOR`. |
| [FMEA-C026](../../scenarios/fmea.md#fmea-c026) | `TIME-CURSOR`. |
| [FMEA-C027](../../scenarios/fmea.md#fmea-c027) | `TIME-CURSOR`. |
| [FMEA-C028](../../scenarios/fmea.md#fmea-c028) | `TIME-CURSOR`. |
| [FMEA-C029](../../scenarios/fmea.md#fmea-c029) | `TIME-CURSOR`. |
| [FMEA-C063](../../scenarios/fmea.md#fmea-c063) | `TIME-OUTPUT`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A03](../actions.md#fta-a03), [FTA-A04](../actions.md#fta-a04).
