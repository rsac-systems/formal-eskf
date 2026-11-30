# FTA follow-up

<!-- Generated from model.json; edit the canonical model. -->

All actions are **Open**. Owners are roles; no risk acceptance is assigned.
Reuse linked FHA/FMEA work before creating new tests or requirements.

## FTA-A01

**Owner:** Application/vehicle integrator and requirement owner

Bind each tree to the actual service, receiver, profile, phase, error/age/outage predicate
and response window. Keep height, vertical speed, global components and terrain distinct;
identify unused modes and optional paths explicitly. Preserve the generic parametric
analysis instead of inventing universal bounds.

**Closure:** Reviewed concrete top-event predicates and configuration/consumer contracts,
with justified limits and matching FHA consequence/response review. Until then these graphs
support design review, not target acceptance.

**Existing work:** [FHA-A01](../fha/actions.md#fha-a01),
[FHA-A02](../fha/actions.md#fha-a02), [FMEA-A13](../fmea/actions.md#fmea-a13).

**Cases:** [FTA-C001](cases/fta-c001.md), [FTA-C002](cases/fta-c002.md),
[FTA-C003](cases/fta-c003.md), [FTA-C004](cases/fta-c004.md), [FTA-C005](cases/fta-c005.md),
[FTA-C006](cases/fta-c006.md), [FTA-C007](cases/fta-c007.md), [FTA-C008](cases/fta-c008.md),
[FTA-C009](cases/fta-c009.md), [FTA-C010](cases/fta-c010.md), [FTA-C011](cases/fta-c011.md),
[FTA-C012](cases/fta-c012.md).

## FTA-A02

**Owner:** Estimation/runtime owner with output and consumer owners

For each material minimal set, establish a physically admissible propagation witness or a
justified exclusion under the bound profile. Exercise contained faults as well as escaped
faults. Reconcile proposed checks with existing assertions before adding tests. Use the
reviewed clipping resolution in FMEA-A01 without treating its software evidence as a
physical propagation witness. Preserve other unresolved contract conflicts; do not weaken
predicates to obtain a pass.

**Closure:** Reviewed node/gate reasoning backed by applicable source, input-domain and
physical/consumer evidence. Every exclusion identifies its premises and outside-domain
cases; every undeveloped effect retains its owner and remaining obligation. Boolean
evaluation alone cannot close this action.

**Existing work:** [FMEA-A01](../fmea/actions.md#fmea-a01),
[FMEA-A02](../fmea/actions.md#fmea-a02), [FMEA-A04](../fmea/actions.md#fmea-a04),
[FMEA-A11](../fmea/actions.md#fmea-a11).

**Cases:** [FTA-C001](cases/fta-c001.md), [FTA-C002](cases/fta-c002.md),
[FTA-C003](cases/fta-c003.md), [FTA-C004](cases/fta-c004.md), [FTA-C005](cases/fta-c005.md),
[FTA-C006](cases/fta-c006.md), [FTA-C007](cases/fta-c007.md), [FTA-C008](cases/fta-c008.md),
[FTA-C009](cases/fta-c009.md), [FTA-C010](cases/fta-c010.md), [FTA-C011](cases/fta-c011.md),
[FTA-C012](cases/fta-c012.md).

## FTA-A03

**Owner:** History/transaction, target scheduling and external consumer owners

Refine order-sensitive predicates using the actual event timeline/state machine: delayed
selection and feedback, reset/counter delivery, lost-source recovery, queue stalls and
retained calibration adoption. Bind all conjunctions to the same observation/candidate or
overlapping response interval. Separate physically impossible combinations from merely
unlikely ones without inventing probabilities.

**Closure:** Timed or event-sequence evidence for the relevant minimal sets and containment
cases, including independent clock observations and actual consumer behavior. Qualified
board/load/stack and transport envelopes are required where used.

**Existing work:** [FMEA-A05](../fmea/actions.md#fmea-a05),
[FMEA-A06](../fmea/actions.md#fmea-a06), [FMEA-A08](../fmea/actions.md#fmea-a08),
[FMEA-A12](../fmea/actions.md#fmea-a12), [FHA-A04](../fha/actions.md#fha-a04),
[FHA-A05](../fha/actions.md#fha-a05).

**Cases:** [FTA-C003](cases/fta-c003.md), [FTA-C005](cases/fta-c005.md),
[FTA-C006](cases/fta-c006.md), [FTA-C007](cases/fta-c007.md), [FTA-C009](cases/fta-c009.md),
[FTA-C011](cases/fta-c011.md), [FTA-C012](cases/fta-c012.md).

## FTA-A04

**Owner:** System architecture, qualification and analysis-process owners

Resolve shared clock, height coordinator, IMU/state, receiver/reference, execution and
verification-oracle dependencies before crediting redundancy or a monitor. Refine
undeveloped shared-event predicates with concrete producer paths. Preserve repeated event
identities and the distinct assurance acceptance boundary. An independent review, if claimed
later, needs controlled inputs and a fresh analyst context.

**Closure:** Reviewed dependency identities and actual monitor/fallback independence, or
explicit retained limitations, plus applicable analysis/evidence input bindings. Do not
quantify joint probabilities or claim risk acceptance from cut-set size.

**Existing work:** [FMEA-A09](../fmea/actions.md#fmea-a09),
[FMEA-A10](../fmea/actions.md#fmea-a10), [FMEA-A14](../fmea/actions.md#fmea-a14),
[FHA-A08](../fha/actions.md#fha-a08).

**Cases:** [FTA-C001](cases/fta-c001.md), [FTA-C002](cases/fta-c002.md),
[FTA-C003](cases/fta-c003.md), [FTA-C004](cases/fta-c004.md), [FTA-C005](cases/fta-c005.md),
[FTA-C006](cases/fta-c006.md), [FTA-C008](cases/fta-c008.md), [FTA-C009](cases/fta-c009.md),
[FTA-C010](cases/fta-c010.md), [FTA-C012](cases/fta-c012.md).
