# Software FMEA

**Status:** Draft — detailed qualitative case analysis for review.
**Owner:** Project maintainer; analysis and self-review by the same Codex session.
**Risk acceptance:** None. Severity remains **Unassessed** until the applicable
mission, consumer and consequences are agreed. No occurrence or detection
probability is assigned.

This assessment follows failures from their causes through the implemented
controls to the next owner and output consumer. It also challenges inadequate
requirements and physical assumptions. It is not a vehicle safety approval.

## Find a case

| Index | Original families | Detailed case files |
|---|---|---:|
| [Math, core and frames](core.md) | FMEA-C001–C022 | 40 |
| [Runtime](runtime.md) | FMEA-C023–C059 | 44 |
| [Outputs, deployment and assurance](integration.md) | FMEA-C060–C072 | 16 |
| **Total** | **72** | **100** |

Each independently reviewable case has one file in `cases/`, with cause/context,
propagation, actual controls, misses/false trips, recovery, inspected evidence
and a falsifiable negative verification proposal. Child IDs append a suffix to
the original family, for example `FMEA-C024-01`; existing IDs are not renumbered.
The indexes contain navigation only, not competing copies of the analysis.

Every case preserves its family's requirement and FHA/FTA links at the recorded
FMEA baseline. Later functional links are maintained in the
[family inventory](../scenarios/fmea.md) and [detailed FHA](../fha/README.md), not
retroactively treated as FMEA verification. These express lineage, not a claim
that every linked requirement clause or final vehicle effect was verified.
The [14 cross-case actions](actions.md) retain their IDs and owners;
their backlinks identify all applicable detailed cases. Current scoped resolutions
and remaining obligations are recorded there; they do not imply risk acceptance.

## Boundary and operating assumptions

The containing system is the Cartesian INS core, portable navigation runtime and
its PX4/replay bindings. The focal configuration is binary64 INS, direct IMU,
generated products, exact attitude/reset and magnetic tilt protection. Inspected
Eigen and project PX4 backend paths are distinct implementations. Aggregate IMU,
binary32, AHRS, dense products and optional features are considered where named;
this is not qualification of every combination or backend internal.

```mermaid
flowchart LR
    D[Drivers / clocks / calibration / context] --> A[Adapter admission]
    A --> H[Histories and source generations]
    H --> P[Delayed prediction and sensor policies]
    P --> C[Core correction / injection / reset]
    C --> P
    P --> O[Current output and frame transport]
    O --> U[Estimate / validity / reset consumers]
    P --> S[Diagnostics and capabilities]
    S --> U
    M[External magnetic model] --> P
```

Cases consider startup, normal operation, missing aiding, gaps, source/calibration
changes, recovery, reset/rebase and termination as applicable. Effects end at the
library/platform consumer boundary. Driver authenticity, sensor physics,
scheduler behavior, land/rest detection and controller response are external
premises, explicitly challenged rather than credited as verified protection.
Aircraft consequences and allowable outage times require a defined mission and
consumer; an estimator error alone does not determine them.

This is component/interface analysis with targeted source and assertion
inspection. It is not an exhaustive function/branch audit, a new reading of all
144 requirement bodies, or proof that the inventory contains every failure.
The existing [scenario baseline](../scenarios/baseline.md) owns requirement
accounting; the cases refine all 72 existing FMEA families without replacing it.

## Baseline and evidence rules

The source baseline is commit `237c76c1072f9f1e7a238dd8341496523fcdf7a8` plus the
reviewed input bindings in [inputs.json](inputs.json). A hash binds identity,
not full-file reading. Each case names the inspected path/region. The earlier exposure to
pending R-INS-SESSION/SW-NAV and proof-map edits remains disclosed. Publication
review binds their committed versions after checking that the pending changes do
not alter this assessment's behavior/dispositions; it does not adopt those drafts
or credit their proof claims.

The [skill](../../../.agents/skills/analyze-fmea/SKILL.md),
[input policy](../safety-input-policy.md) and [fields](../safety-templates.md)
govern this work. This session already knew development discussions, earlier
findings and evidence. It is **informed analysis**, with no enforced isolation or
independent-review claim. Retrievable group hypotheses were frozen before new
assertion inspection; their identities are in the manifest. That preserves
ordering, not retroactive blindness. Local working snapshots are not release
verification evidence.

At the original assessment baseline, assertions were inspected where identified;
**no native test, Lean or ESBMC execution was credited**. Later scoped software
resolutions and their verification are recorded in [actions](actions.md). No historical PASS was matched
to this working tree. Some cases have source inspection only; their evidence
limits are explicit. Test presence is not effective mitigation, and missing
execution is not proof the implementation is defective. Structural checks of
links, IDs and hashes do not validate causal reasoning.

The session fixtures use synthetic sensor/context data and a specified profile.
A shared fixture, model or oracle remains a common dependency. Proposed negative
verification must first reuse adequate existing assertions; it is not a request
to duplicate tests or change a contract to fit the implementation.

## Decisions and limitations to review first

- [Unknown clipping](cases/fmea-c043-01.md): SW-GRAVITY and R-SENSOR-INPUT disagree
  about successful gravity correction. Code/tests follow the latter; an approved
  contract decision is needed.
- [Finite solve accuracy](cases/fmea-c006-01.md) and
  [invalid statistical priors](cases/fmea-c011-02.md): necessary numerical checks
  do not establish conditioning, physical consistency or universal PSD/error bounds.
- [Gravity ambiguity](cases/fmea-c032-01.md) and
  [magnetic self-consistency](cases/fmea-c056-01.md): inspected tests retain adverse
  physical examples even when numerical checks and qualification succeed.
- [Model reply pairing](cases/fmea-c028-01.md): synchronous callers supply the
  current reply; the reply type itself does not authenticate request identity.
- [Ground-effect deadzone](cases/fmea-c054-01.md): zero applied residual can still
  reduce covariance. Existing scalar assertions cover the arithmetic; physical
  disturbance and false-activation acceptance remain separate.
- [No-IMU expiry](cases/fmea-c063-01.md): the module backup runs on the same work
  queue. It is not an independent watchdog or proof of consumer fallback.
- [Output uncertainty](cases/fmea-c061-01.md): delayed IMU-point covariance proxies
  must not be interpreted as a full current body-output covariance.

These are documented contradictions, caller premises or design/qualification
limits, not a count of demonstrated implementation bugs. Analysis records are
ready for review; mitigation effectiveness, deployment qualification, independent
review and risk acceptance remain separate work.
