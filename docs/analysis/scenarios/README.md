# Safety scenario inventory

**Status:** Draft — preliminary enumeration; no candidate is approved or closed.

Start here, then read the relevant view. These lists scope later analysis;
they do not replace requirements, the existing verification traceability map,
or detailed safety records. The project skill is
[inventory-safety](../../../.agents/skills/inventory-safety/SKILL.md).

| View | Question | Candidates |
|---|---|---|
| [FHA — Functional Hazard Assessment](fha.md) | What functional failure could affect a consumer in a particular context? | 24 |
| [FMEA — Failure Modes and Effects Analysis](fmea.md) | Which owner/interface could fail, how, and with what effect? | 72 |
| [FTA — Fault Tree Analysis](fta.md) | Which bounded top events and possible contributors merit later trees? | 12 |

Counts describe different analysis units. They are not independent hazards,
test/proof counts, likelihoods or a percentage of completed safety analysis.
FMEA families can be split during detailed analysis while preserving ID lineage.

The [Draft FMEA assessment](../fmea/README.md) follows these families into selected
implementation paths and open verification actions. It does not close this
inventory or establish complete source-level coverage.
The [Draft FHA assessment](../fha/README.md) refines the original 21 FHA families
and adds three functional distinctions, with 34 detailed cases and eight shared
open decisions. Its functional effects do not establish vehicle-level severity
or effective mitigation.
The [Draft FTA assessment](../fta/README.md) develops the 12 top-event families
into interface-level trees and computed minimal sets. Undeveloped physical and
temporal predicates remain open; Boolean evaluation does not close those gaps.

No isolated-discovery exposure record accompanies this baseline. Treat it as an
existing informed input under the [input policy](../safety-input-policy.md), not
as evidence of independently rediscovered scenarios.
The [informed review record](baseline.md#informed-review-under-the-input-policy)
records the subsequent examination of every candidate and FHA exclusion, the
changed-input review and the retained limitations. All candidate IDs remain open.

## Scope and precautions

- The original enumeration read all **144 canonical requirement bodies**, their
  parent/Uses allocations and the three architecture inputs recorded in the
  baseline. Scope includes shared math/core, runtime, PX4 and host replay. Every
  requirement remains **Draft**. The informed review records its reread subset;
  it does not claim a new reading of all bodies or independent discovery.
- Start from requirements, then examine boundary assumptions and interactions.
  Consider startup, operation, degraded operation, source change, recovery,
  reset/rebase and shutdown where applicable. A hypothetical failure is not a
  demonstrated code defect; implementation/evidence inspection is later work.
- Keep loss, wrong-but-plausible output, stale output, misleading confidence and
  failed recovery distinct. Required guards are analysis inputs, not credited
  mitigations. A positive test or proof under premises does not establish those
  physical premises or a consumer response.
- Retain conditional variants: INS/AHRS, scalar/backend, dense/generated,
  exact/approximate, direct/aggregate, rate and sensor-feature choices. References
  describe applicability, not support or qualification for every combination.
- The flight-related boundary ends at estimate/status/reset consumers. Vehicle
  consequences are conditional. Replay-only failures are assurance contributors;
  do not invent an in-flight function for a host-only requirement.
- This inventory assigns no severity, probability, DAL/SIL, FMECA/RPN, mitigation
  effectiveness, cut sets, risk acceptance or certification conclusion. It claims
  no complete fault tree, code audit, formal proof or exhaustive physical hazard search.

## Accounting and reconciliation

| Requirement group | Read and accounted for |
|---|---:|
| Common constraints | 6 |
| Mathematical operations | 18 |
| ESKF core | 23 |
| Runtime | 53 |
| PX4 binding | 23 |
| Replay binding | 13 |
| Software composition | 8 |
| **Total** | **144** |

FMEA and FTA account for all 144 requirements. FHA links 128 to
functional failure conditions; 16 host/acceptance-only requirements
have explicit scoped exclusions in the ledger and remain in assurance analysis.
There are no unmapped requirement IDs in this baseline. This is **requirement-level
accounting**, not proof of clause/scenario completeness or risk closure.

Deduplication uses function/item, boundary, context and effect. Shared math/failure
constraints contribute to named effects rather than becoming separate aircraft
hazards. Parent composition remains visible in FMEA-C028 and the relevant sensor
families. Different method views intentionally link the same causal chain.
FMEA records the direct requirement links once. FHA/FTA inherit the contributing
requirements through their linked FMEA families; the baseline ledger records those
dispositions. This avoids duplicating long requirement lists in every view and
does not assert independent or sufficient causation. Follow a FMEA link to reach
its requirements and both other analysis views.

The interaction pass includes clock/history/source identity, shared P/model/oracle,
GNSS-datum-WMM dependencies, gravity/prediction reuse, regularization/recovery,
multi-owner resets, configuration/rate and resource contention. No candidate IDs
have been retired. Old illustrative H-/SC-/U- proposals and
provisional severity labels in other analysis drafts are not adopted here.

## Open inputs and follow-up

| ID | Missing input / review boundary | Required follow-up |
|---|---|---|
| G-01 | Vehicle, mission and consumer contract | No single vehicle/mission, flight phase envelope, permissible errors, response times or demonstrated fallback is adopted here. Identify consumer modes, landing/terrain responsibilities and required services before severity or risk decisions. |
| G-02 | Physical and numerical qualification | Thresholds/noise, synchronization, gravity/rest assumptions, magnetic interference, geographic envelope, mixed-precision error and tracking stability need accepted profile bounds. A contract or finite computation does not supply those bounds. |
| G-03 | Target timing and resource evidence | Board/clock/compiler/OS, queue load, input bursts, complete stack/backing storage and dependency allocation/locking must be bound to declared deadlines. Fixed capacities and host runs do not establish real-time acceptance. |
| G-04 | External premises and common dependencies | Drivers, calibration writers, land/rest detector, GNSS integrity, clock synchronization, WMM provider, controllers and platform resources are boundary dependencies. Treat shared sensor/reference/model/clock/configuration failures explicitly; no independence or detection credit is assigned. |
| G-05 | Scenario-to-implementation/evidence review | These are hypothesized contract-level failures, not detected code defects. Detailed analysis must locate implementations/consumers, inspect current guards and evidence scope, and determine residual propagation. No proof status is inferred from requirement prose. |
| G-06 | Profiles and change impact | INS/AHRS, exact/approximate, dense/generated, scalar/backend, direct/aggregate, feature and rate variants are considered conditionally, not exhaustively multiplied or qualified. Enumerate supported combinations before detailed deployment analysis; re-review dependencies even when requirement hashes are unchanged. |
| G-07 | Assurance and data threats | Replay preprocessing, correlated reference, shared test oracle, stale generated artifacts and evidence/configuration mismatch can invalidate qualification. Plausible spoofed sensor input is included; broader security, malicious update and hardware common-cause scope need a separate boundary decision. |
| G-08 | Requirement interpretation and status drift | SW-GRAVITY says unavailable clipping shall not become successful gravity correction, while R-SENSOR-INPUT explicitly allows startup/refinement with unavailable clipping and preserved unknown provenance. Clarify the parent/child meaning before implementation conclusions. Several parent decomposition rows describe targets as pending while child text reports implementation; approval, implementation and qualification must be reconciled separately. This inventory changes none of them. |
| G-09 | Inventory completeness limit | All canonical requirement files have been read and mapped, but clause-level exhaustiveness, every physical scenario and source-level failure modes are not established. Validate the candidate set with domain/consumer review and future anomalies. Future detailed analysis may split or add stable IDs. |

First review the scenario scope and G-08 interpretation. Then choose a concrete
deployment and consumers, resolve its premises/limits, and prioritize detailed
FHA/FMEA/FTA. Earlier detailed-template and record-storage proposals remain
separate Draft work; this inventory adopts neither a database nor their
detailed-analysis fields.
Do not assign artificial numbers merely to fill an analysis template.

## Updating a baseline

Run the project skill's checker **before** refreshing fingerprints:

```bash
python3 .agents/skills/inventory-safety/scripts/check_inventory.py --repo .
```

It detects missing/new/changed requirement inputs, changed supplemental inputs,
duplicate/unknown scenario IDs and inconsistent requirement-to-scenario accounting.
It does not validate causal reasoning or prove an analysis remains applicable.
Review changes with affected parents, dependencies, callers, enabled profiles and
external assumptions; unchanged requirements can still be affected by a new
sensor, code/configuration change, environment or field anomaly. This inventory
does not fingerprint every implementation/dependency or authorize release reuse.
Retain IDs, add new ones without renumbering, and record explicit supersession
when splitting/retiring a candidate. Update fingerprints only after reviewing
the affected content. Later risk decisions and evidence belong in detailed records.

The [input baseline and coverage ledger](baseline.md) retains the reviewed
revision, supplemental inputs, requirement fingerprints and method accounting.
Read it for baseline/change-impact checks, not for initial navigation.

## Method basis

- [FAA AC 25.1309-1B, sections 6.1–6.3](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_25.1309-1B.pdf): function/failure-condition and operational-context discipline; not an adopted Part 25 certification basis.
- [NASA GSFC-HDBK-8004, section 4.3](https://standards.nasa.gov/sites/default/files/standards/GSFC/Baseline/0/GSFC-HDBK-8004_Approved_0.pdf) and [ECSS-Q-ST-30-02C, section 6 and Annex B](https://ecss.nl/wp-content/uploads/standards/ecss-q/ECSS-Q-ST-30-02C6March2009.pdf): item, failure mode, context and effect identification; detailed criticality analysis is deferred.
- [NASA Fault Tree Handbook, sections 3–5](https://s3vi.ndc.nasa.gov/ssri-kb/static/resources/Fault%20Tree%20Handbook_NASA.pdf): separate objectives/scope, construction and evaluation; only preliminary scope/contributors are recorded here.
