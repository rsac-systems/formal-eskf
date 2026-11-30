# Functional hazard assessment

**Status:** Draft — detailed qualitative analysis for review.
**Owner:** Project maintainer; analysis and self-review by the same Codex session.
**Risk acceptance:** None. All case severities remain **Unassessed** pending a
defined mission, receiving function, response and consequence assessment.

This assessment asks what happens when an estimator service is lost, misleading,
late or incorrectly declared usable. It follows that service into a consumer
decision and conditional vehicle consequence. It complements the implementation
causes in [FMEA](../fmea/README.md); it does not replace them with a second defect
list or establish that every hypothetical failure exists in the code.

## Read and use

- [Cases](#cases): 34 individually reviewable records in 24 families. The original
  21 family IDs are retained; three additional functional distinctions are named.
- [Coverage and reconciliation](coverage.md): functions, phases, combined effects,
  family splits, scoped exclusions and handoff to later FTA.
- [Open decisions](actions.md): eight shared actions with owners, closure criteria
  and links to the existing FMEA work.
- [Input bindings](inputs.json): selected contract sections, informed exposure,
  effect snapshot and source/secondary-analysis identities.

Each case states the service/consumer, context, failure, effect chain, response
limits, severity rationale, proposed safety outcome and negative acceptance
scenario. Safety outcomes and tests here are proposals, not approved requirements
or newly executed tests. Residual exposure remains open wherever the response or
its physical envelope is unqualified. Common ownership and evidence rules apply
to every case without being copied into each file.

## Boundary and applicability

The assessed functions are the Cartesian INS core, portable runtime and PX4
binding's estimate, availability, reset and diagnostic services. Standalone core
or AHRS callers own admission, timing, supervision and publication that a session
otherwise supplies; attitude cases do not credit absent INS/runtime guards to
those callers. Host replay is an assurance activity, not an in-flight service.

The focal deployment is staged INS with delayed fusion and current output.
Binary32/64, dense/generated, backend, exact/approximate and direct/aggregate
choices can contribute to the same functional effects; their individual
numerical or resource qualification is not inferred here. Optional barometer,
ground-effect handling, ZUPT, magnetic features and external calibration adoption
apply only when enabled and used. Disabled features remove their direct active
path, not shared sensor or consumer dependencies.

Drivers/clocks, physical sensors, rest/land detection, installation, model
providers, scheduler, controllers, mode manager, terrain/contact sensing and
operator procedures are external owners. Their behavior is an assumption to
qualify when credited. There is no assumed redundant estimator, independent
monitor, pilot recovery or safe airborne restart. Lack of GNSS does not imply
loss of usable tilt, and lack of MSL datum does not imply loss of relative height.

## Method and evidence boundary

The [analysis skill](../../../.agents/skills/analyze-fha/SKILL.md),
[shared fields](../safety-templates.md) and
[input policy](../safety-input-policy.md) govern the work.
[FAA AC 25.1309-1B](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_25.1309-1B.pdf),
sections 6.2–6.3 and 7.9, informs the functional, operational and combined-effect
assessment and the need to justify consumer/crew-response assumptions. This
tailoring does not adopt a Part 25 certification basis, probability objective or
DAL/SIL allocation for a generic software library.

The source baseline is commit `7fb7ad851922c7ce89cfe6b8ddc0b13b56894926`.
The [manifest](inputs.json) binds 39 selected functional documents/sections and
the existing requirement ledger. This is not a new reading of all 144 requirement
bodies. Pending R-INS-SESSION/SW-NAV extensions are not adopted. Requirement Draft
status, target behavior and deployment qualification remain separate facts.

This is **informed assessment**, with prior development/FMEA/evidence exposure
and no enforced input isolation or independent-review claim. The 34 effect
hypotheses were frozen locally before new selected detailed FMEA reconciliation;
that preserves ordering, not retroactive blindness. Subsequent source checks
confirmed the same-queue backup, z/vz compatibility mapping, uncertainty proxies,
terrain absence and bias-publication boundary. They do not establish actual
controller, watchdog or calibration-consumer effectiveness.

No test, Lean, ESBMC, target timing or consumer execution is credited. Secondary
FMEA observations and source inspection explain required/implemented behavior,
not verified mitigation. Negative acceptance proposals require independent
physical/event oracles and approved bounds, then reconciliation with existing
tests. A passing structural document check cannot establish hazard completeness.

## Decisions to review first

- Correct protective shutdown can still remove necessary stabilization feedback;
  the consumer response and deadline need qualification.
- Height and vertical velocity remain distinct portable capabilities. PX4's local
  z/vz compatibility flags do not certify independent velocity convergence.
- Local position, MSL altitude and terrain clearance mean different things. An
  origin change cannot provide a landing/contact decision.
- Covariance and bias stability are conditional indicators, not independent
  physical accuracy evidence. Delayed IMU-point uncertainty remains a proxy.
- Shared clocks, IMU, state, references and learned offsets can make several
  wrong products agree. A predictor or duplicate topic is not redundant sensing.
- [FMEA-A01](../fmea/actions.md#fmea-a01) records the reviewed unknown-clipping
  resolution and its scoped software evidence. This does not qualify physical
  sensor behavior or close FHA-A03.

These are functional consequences and qualification boundaries, not newly
demonstrated implementation bugs. The library-level analysis is ready for review;
vehicle classification, effective mitigation and risk acceptance remain open.

## Cases

| Case | Functional failure / context |
|---|---|
| [FHA-C001-01](cases/fha-c001-01.md) | Attitude service stops during flight |
| [FHA-C002-01](cases/fha-c002-01.md) | Incorrect tilt is accepted at startup |
| [FHA-C002-02](cases/fha-c002-02.md) | Incorrect tilt remains usable in flight |
| [FHA-C003-01](cases/fha-c003-01.md) | Referenced heading is lost while tilt remains usable |
| [FHA-C004-01](cases/fha-c004-01.md) | Plausible incorrect heading drives navigation |
| [FHA-C005-01](cases/fha-c005-01.md) | Horizontal position support expires |
| [FHA-C005-02](cases/fha-c005-02.md) | Horizontal velocity support is unavailable |
| [FHA-C006-01](cases/fha-c006-01.md) | Plausible incorrect local position is used |
| [FHA-C007-01](cases/fha-c007-01.md) | Velocity has the wrong axes or physical point |
| [FHA-C007-02](cases/fha-c007-02.md) | A false rest premise suppresses real velocity |
| [FHA-C008-01](cases/fha-c008-01.md) | Incorrect height or altitude is supplied as usable |
| [FHA-C008-02](cases/fha-c008-02.md) | Correct altitude is mistaken for ground clearance |
| [FHA-C009-01](cases/fha-c009-01.md) | Incorrect vertical speed is used for descent control |
| [FHA-C010-01](cases/fha-c010-01.md) | An old estimate is presented as current |
| [FHA-C010-02](cases/fha-c010-02.md) | Values from different epochs form a fictitious state |
| [FHA-C011-01](cases/fha-c011-01.md) | A real reset is missed or applied twice by the consumer |
| [FHA-C011-02](cases/fha-c011-02.md) | A coordinate-only change causes a physical command jump |
| [FHA-C012-01](cases/fha-c012-01.md) | Numerical confidence overstates physical knowledge |
| [FHA-C012-02](cases/fha-c012-02.md) | An uncertainty proxy is interpreted as full current covariance |
| [FHA-C013-01](cases/fha-c013-01.md) | Unavailable state is advertised as ready |
| [FHA-C014-01](cases/fha-c014-01.md) | Healthy partial service is unnecessarily withdrawn |
| [FHA-C015-01](cases/fha-c015-01.md) | Estimator response misses its control deadline |
| [FHA-C015-02](cases/fha-c015-02.md) | Estimator activity blocks another required service |
| [FHA-C016-01](cases/fha-c016-01.md) | Health evidence causes the wrong automatic decision |
| [FHA-C016-02](cases/fha-c016-02.md) | Operator diagnostics misrepresent an ongoing problem |
| [FHA-C017-01](cases/fha-c017-01.md) | Supported ground startup cannot complete |
| [FHA-C017-02](cases/fha-c017-02.md) | Airborne restart cannot restore required estimation |
| [FHA-C018-01](cases/fha-c018-01.md) | Failed processing exposes a mixed usable result |
| [FHA-C019-01](cases/fha-c019-01.md) | Height service is unavailable during vertical control |
| [FHA-C020-01](cases/fha-c020-01.md) | A misleading bias report contaminates persistent calibration |
| [FHA-C021-01](cases/fha-c021-01.md) | Local navigation maps to the wrong global location |
| [FHA-C022-01](cases/fha-c022-01.md) | Vertical velocity support is unavailable independently of height |
| [FHA-C023-01](cases/fha-c023-01.md) | Global navigation is unavailable while local service remains |
| [FHA-C024-01](cases/fha-c024-01.md) | Coherently wrong outputs defeat a dependent cross-check |
