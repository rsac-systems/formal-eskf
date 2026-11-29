# FHA coverage and reconciliation

This is the functional disposition for the [Draft assessment](README.md), not a
percentage of safety demonstrated. Each original family has detailed children;
new families preserve the existing numbering and requirement identities.

## Functional review

| Service / consumer decision | Detailed scope | Distinction retained |
|---|---|---|
| Attitude stabilization and startup | C001, C002, C017 | Ground non-start, airborne loss and misleading tilt have different consequences and responses. |
| Referenced heading | C003, C004 | Loss of heading is distinct from wrong heading and from loss of relative-yaw attitude. |
| Horizontal position and velocity | C005–C007 | Loss of position, loss of speed, wrong location, wrong point/axes and false rest are distinct. |
| Height and vertical control | C008, C009, C019, C022 | Wrong versus absent height/speed; valid height is neither ground clearance nor independent velocity recovery. |
| Time and continuity | C010, C011, C018 | Stale output, incompatible epochs, reset delivery, coordinate-only changes and partial commit exposure. |
| Confidence and readiness | C012–C014 | Conditional P/proxies, premature readiness and unnecessary loss of genuinely supported service. |
| Execution and coexistence | C015 | Own deadline failure and interference with another required function. |
| Diagnostics and persistent calibration | C016, C020 | Automatic decisions, human decisions and optional retained calibration have different owners. |
| Global navigation | C021, C023 | Wrong global mapping and unavailable global components with useful local service. |
| Combined functional effects | C024 | Multiple coherent wrong products and dependent monitors/fallbacks. |

All C-numbers above refer to the [case index](README.md#cases). Failure categories
are prompts, not a mandatory Cartesian product. For example, diagnostic delay
enters a decision path only when somebody consumes it; the assessment does not
invent an airborne controller for an unused display or a host replay.

## Operating phases and interactions

| Context | Cases to inspect | Remaining-service or response question |
|---|---|---|
| Stationary startup / takeoff | C002-01, C013-01, C017-01 | Are physical tilt and actual readiness justified, and is an otherwise supported startup unnecessarily refused? |
| Normal maneuver / route flight | C002-02, C004-01, C006-01, C007-01, C015 | Can plausible wrong data or shared load cause a wrong command or miss a deadline? |
| Aiding loss / indoor operation | C003-01, C005, C014-01, C019-01, C022-01, C023-01 | Which services remain useful, which expire and which consumer modes are still justified? |
| Source change / recovery / reset | C008-01, C009-01, C011-01, C013-01, C018-01, C020-01 | Does real recovery restore only supported states and does the consumer apply the correct reset once? |
| Long travel / reference migration | C011-02, C021-01, C023-01 | Are physical targets preserved within the fixed-map, gravity and datum envelope? |
| Descent / landing / ground effect | C007-02, C008, C009-01, C019-01, C022-01 | Does the receiving function have valid vertical feedback and independent terrain/contact information? |
| Fault / termination / attempted restart | C001-01, C010-01, C015, C017-02, C018-01 | What observes the loss if the producer stops, and what controls the vehicle during it? |
| Operator or calibration adoption | C016-02, C020-01 | Can stale diagnostics or a retained bias affect a later action/session despite a corrected current flag? |

Interactions reviewed include common IMU data in propagation/gravity checks,
one GNSS receiver's position/velocity/height, GNSS-trained barometer offsets,
geographic/magnetic references, delayed/current estimates sharing state/bias,
shared clocks and work queues, publication phase/reset pairing and common
configuration. Combined effects are retained even if each output looks plausible.
External power/sensor redundancy is not modeled or credited; the vehicle owner
must supply its actual dependency model. Shared verification models/oracles remain
an assurance dependency under FTA-C010, not a new in-flight function.

## Family and exclusion reconciliation

The original 21 families remain open. C002, C005, C007, C008, C010, C011, C012,
C015, C016 and C017 each split into two cases because their effect, phase,
consumer or response differs. The other original families have one case each:
31 children in total. Three additions bring the assessment to 34 cases:

| New family | Why a separate functional case is needed |
|---|---|
| [FHA-C022](../scenarios/fha.md#fha-c022) | Unavailable vertical velocity is not just incorrect speed (C009) or unavailable height (C019); height-only recovery and wire compatibility require explicit consumer analysis. |
| [FHA-C023](../scenarios/fha.md#fha-c023) | Loss of global service is distinct from wrong mapping (C021) and unnecessary loss of partial local service (C014). |
| [FHA-C024](../scenarios/fha.md#fha-c024) | Coherent multi-output failure defeats dependent cross-checks; separate single-service cases alone hide that response assumption. |

Contributor links were reconciled with the selected detailed FMEA records,
retaining prior links and adding relevant existing families. The
[scenario ledger](../scenarios/baseline.md) preserves all 144 requirement hashes
and IDs: 128 have functional lineage and 16 retain scoped FHA exclusions. Direct
case links identify service/response contracts used in the argument; these are
different edges from the family ledger's causal lineage through FMEA contributors.
The ledger also retains contributing math and implementation contracts.
Neither level asserts that every clause or physical scenario has been tested.

The 16 exclusions were reconsidered and retained:

- The 13 `R-REPLAY-*` requirements describe host replay/evidence behavior.
- `R-INS-INITIAL-NAVIGATION` is a KITTI-only host prior, not production startup.
- `SW-REPLAY` is host assurance composition.
- `PX4-VERIFY` is an acceptance obligation rather than an output service.

They remain represented in FMEA and assurance FTA-C010. A leaked replay
convenience or misleading test could enable a flight defect, but that indirect
assurance path does not turn a host function into an aircraft service.

## FTA and acceptance handoff

Each case identifies relevant existing FTA candidates, or an unresolved consumer
decision where no in-flight top event is justified. These are effect branches,
not AND/OR gates. Before constructing trees, agree service, phase, actual error
or outage predicate, duration, response and shared dependency identity. Case
C024 spans several top events; do not treat those effects as independent copies
of one shared cause. There are no cut sets or probability estimates in this FHA.

The [eight open actions](actions.md) own these decisions and reuse FMEA work.
Every proposed negative scenario identifies a perturbation, observed consumer
effect and oracle; its applicable bounds and execution remain open. This is
analysis completion at the library boundary, not closure of vehicle hazards.
