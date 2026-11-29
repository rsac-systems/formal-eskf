# FTA-C004: Incorrect vertical feedback is used

<!-- Generated from ../model.json by check_fta.py; edit the canonical model. -->

**Status:** Draft. [Scope, inputs and claim limits](../README.md).

**Inventory:** [FTA-C004](../../scenarios/fta.md#fta-c004).

## Context and top event

Climb/descent/landing with a named height or speed requirement, datum and phase; pressure
and optional ground-effect settings are explicit.

**Top event:** The vertical consumer uses a numerically or semantically incorrect
height/Down-speed quantity outside its acceptance envelope.

## Fault logic

```mermaid
flowchart TD
    T004["T004: Incorrect height or Down velocity drives a vertical decision (AND)"]
    USE_VERT["USE-VERT: Vertical quantity is used in a decision (condition)"]
    VERT_DYN["VERT-DYN: Vertical dynamics or numerical update is wrong (undeveloped)"]
    VERT_GNSS["VERT-GNSS: GNSS height or speed has a propagated error (undeveloped)"]
    VERT_MAP["VERT-MAP: Vertical reference or point is misconverted (undeveloped)"]
    VERT_PRESS["VERT-PRESS: Pressure or learned offset misleads height (undeveloped)"]
    VERT_TERRAIN["VERT-TERRAIN: Altitude is incorrectly interpreted as clearance (undeveloped)"]
    VERT_WRONG["VERT-WRONG: Value or interpretation is wrong for vertical control (OR)"]
    T004 --> VERT_WRONG
    T004 --> USE_VERT
    VERT_WRONG --> VERT_GNSS
    VERT_WRONG --> VERT_PRESS
    VERT_WRONG --> VERT_DYN
    VERT_WRONG --> VERT_MAP
    VERT_WRONG --> VERT_TERRAIN
```

### Predicates and gate reasoning

| Event | Definition / rationale |
|---|---|
| `T004` | Incorrect height or Down velocity drives a vertical decision **AND:** A wrong vertical quantity/interpretation must be used. The scope excludes an unused invalid field; no automatic landing/contact detector is credited. |
| `USE-VERT` | A vertical-control or landing consumer uses the affected height/Down speed/altitude interpretation at the assessed epoch. **condition; owner:** Vertical/landing consumer. Ordinary enabling/use condition, not an additional independent fault. |
| `VERT-DYN` | IMU bias, gravity/coordinate model, covariance update or vertical recovery leaves excessive physical Down-speed/height error at the consumer epoch. **undeveloped; owner:** Core/IMU/height recovery. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `VERT-GNSS` | An applied GNSS height/velocity error leaves the vertical estimate outside its required envelope; shared receiver/datum and recovery effects are included. **undeveloped; owner:** GNSS/height owner. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `VERT-MAP` | The delivered sign, local/ellipsoid/MSL datum, frame or physical point is inconsistent with the promised vertical quantity enough to breach its envelope. **undeveloped; owner:** Datum/output adapter. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `VERT-PRESS` | An applied pressure/model/learned offset error exceeds the height envelope. Includes common GNSS-trained offset error and optional wrong ground-effect treatment; zero applied residual can still change P. **undeveloped; owner:** Height owner and pressure caller. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `VERT-TERRAIN` | The receiving landing/control decision treats correct local zero, pressure altitude or MSL altitude as destination terrain clearance/contact without a valid relation; the resulting control interpretation is wrong. **undeveloped; owner:** Terrain/landing consumer. Undeveloped interface effect; initiation, magnitude and temporal reachability remain open. |
| `VERT-WRONG` | Value or interpretation is wrong for vertical control **OR:** The top covers incorrect use semantics as well as incorrect numbers. Correct altitude can therefore enter through VERT-TERRAIN without an estimator arithmetic failure. |

## Qualitative evaluation

5 minimal sets over 6 leaf predicates; all 64 Boolean assignments checked.

Sets retain ordinary enabling conditions and undeveloped events. They are
not counts of independent component failures or validated physical trajectories.

- { `USE-VERT`, `VERT-DYN` }
- { `USE-VERT`, `VERT-GNSS` }
- { `USE-VERT`, `VERT-MAP` }
- { `USE-VERT`, `VERT-PRESS` }
- { `USE-VERT`, `VERT-TERRAIN` }

Barometer and GNSS cannot be presumed independent after offset training. Local z/vz
compatibility does not prove independent velocity convergence. A terrain-interpretation
branch exists even with correct estimator arithmetic; changing the origin to make landing
zero is not its mitigation.

## Negative and containment review

Use independent altitude/vertical-speed/terrain truth with pressure ramp, shared GNSS-offset
bias and wrong-sign/terrain interpretation. Observe actual vertical commands and raw/applied
residuals, P and flags. Correct altitude with an explicit valid terrain model is the
containment contrast for VERT-TERRAIN.

These are planned physical/consumer checks, not credited executions.

## Limits and traceability

Physical pressure disturbances, terrain and control stopping distance are external inputs.
Detection probabilities and joint error distributions are unknown; this graph cannot assign
them.

Functional/interface requirements:

- [R-HEIGHT-AIDING](../../../spec/requirements/runtime/height-aiding.md)
- [R-HEIGHT-DATUM](../../../spec/requirements/runtime/height-datum.md)
- [R-BARO-GROUND-EFFECT](../../../spec/requirements/runtime/barometer-ground-effect.md)
- [R-INS-CAPABILITIES](../../../spec/requirements/runtime/ins-capabilities.md)
- [R-NAV-OUTPUT](../../../spec/requirements/runtime/navigation-output.md)

FHA effects: [FHA-C008-01](../../fha/cases/fha-c008-01.md),
[FHA-C008-02](../../fha/cases/fha-c008-02.md),
[FHA-C009-01](../../fha/cases/fha-c009-01.md), [FHA-C024-01](../../fha/cases/fha-c024-01.md)

FMEA reconciliation: each family can initiate the mapped effect only when its
predicate and enabling gates hold; the family alone is not a sufficient cut set.

| Family | Graph location / boundary disposition |
|---|---|
| [FMEA-C019](../../scenarios/fmea.md#fmea-c019) | `VERT-DYN`. |
| [FMEA-C041](../../scenarios/fmea.md#fmea-c041) | `VERT-DYN`. |
| [FMEA-C049](../../scenarios/fmea.md#fmea-c049) | `VERT-DYN`, `VERT-GNSS`. |
| [FMEA-C050](../../scenarios/fmea.md#fmea-c050) | `VERT-MAP`, `VERT-PRESS`. |
| [FMEA-C051](../../scenarios/fmea.md#fmea-c051) | `VERT-MAP`. |
| [FMEA-C052](../../scenarios/fmea.md#fmea-c052) | `VERT-PRESS`. |
| [FMEA-C053](../../scenarios/fmea.md#fmea-c053) | `VERT-DYN`. |
| [FMEA-C054](../../scenarios/fmea.md#fmea-c054) | `VERT-PRESS`. |

Open actions: [FTA-A01](../actions.md#fta-a01), [FTA-A02](../actions.md#fta-a02),
[FTA-A04](../actions.md#fta-a04).
