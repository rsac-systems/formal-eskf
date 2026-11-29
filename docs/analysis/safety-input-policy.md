# Safety Analysis Input and Independence Policy

**Status:** Draft — proposed project procedure; existing analyses are not
retroactively independent. This document does not claim an isolation runner exists.

The purpose is to prevent FHA, FMEA and FTA from merely reproducing existing
answers or treating implementation and verification claims as proof of safety.
Control when conclusions are disclosed while retaining the facts needed for each
method. This supplements the [analysis templates](safety-templates.md) and
[inventory skill](../../.agents/skills/inventory-safety/SKILL.md); it does not add
new estimator requirements or turn a scenario inventory into a completed analysis.

Requirements are a starting point, not the boundary of possible errors. Challenge
their completeness, physical assumptions and interface composition as well as
implementation conformance. An implementation, test and proof can agree because
they share an inadequate requirement. Record that as a design concern; do not
redefine the intended service to fit what the code currently does.

## Method basis and project choices

- [FAA AC 25.1309-1B](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_25.1309-1B.pdf),
  sections 6.2 and 7.9: FHA starts from functional failure effects and operational
  context; analysis assumptions and supporting data need justification.
- [NASA Software Engineering Handbook, Software FMEA](https://swehb.nasa.gov/pages/viewpage.action?pageId=103776712),
  sections 1 and 4–7: software FMEA needs design information, propagation analysis,
  and examination of detection and compensation.
- [NASA Fault Tree Handbook v1.1](https://s3vi.ndc.nasa.gov/ssri-kb/static/resources/Fault%20Tree%20Handbook_NASA.pdf),
  sections 3.1–3.3: define the objective, top event, boundaries and modeling rules
  before developing causal relationships.

The staged disclosure and agent-context controls below are project choices.
These sources do not prescribe this blinding procedure or establish that it
eliminates bias, guarantees completeness or satisfies a certification standard.

## Analysis passes

| Pass | Work and permitted conclusions |
|---|---|
| Prepare | Declare method, scope, configuration, intended use, consumer, phase and initial conditions. Build an input packet with source identity, explicit assumptions, unknowns and exclusions. No desired findings or outcome quotas. |
| Discover | Identify failure conditions, modes/effects or candidate causal paths using the admitted inputs below. Record consequences without unverified protection credit. Freeze the result before comparison. |
| Reconcile | Reveal previous inventories, FMEA contributors, implementation detail where relevant, known issues, tests/proofs and results. Compare omissions and contradictions in both directions; retain additions and disposition reasons. |
| Assess controls | For detailed analysis only, evaluate actual detection, compensation and dependencies against the specified failure/context. Retain unresolved evidence and residual effects. Follow the templates for classification and acceptance. |

An **independent discovery** uses a fresh context and controlled input access.
An **informed update** may begin from the existing baseline and change set, but
shall be labeled accordingly. Neither mode establishes complete hazard coverage.
Cross-method handoffs are legitimate inputs, not claims that the methods were
independently rediscovered. A new independent pass is needed only for a claimed
independent assessment; ordinary maintenance may remain an informed update.

## Inputs for discovery

| Information | Treatment |
|---|---|
| Intended functions, operating phases, consumers, units/frames, timing, performance limits and external dependencies | Required. Missing facts stay unknown or conditional; do not invent vehicle consequences or response budgets. |
| Requirements and acceptance properties | Retain applicable obligations, preconditions, failure behavior and dependency semantics. A requirement describes intended behavior, not a fact guaranteed to hold. Keep guard requirements visible and consider their violation. |
| Architecture and design facts | Select by method as described below. Preserve shared resources, state ownership, clocks, modes and protection mechanisms needed to reason about propagation. |
| Existing same-method scenario lists, causal trees, cut sets, coverage ledgers and previous reviewers' findings | Withhold from an independent discovery; reveal during reconciliation. Do not use the old list as the universe of possible failures. |
| Test fixtures, expected test outputs, test/proof assertions, proof bodies, harness assumptions, execution logs and agent-review results | Withhold from an independent discovery. Later inspect their actual properties, domains and failures, not just PASS summaries. Normative acceptance bounds remain available. |
| Existing risk scores, closure decisions and claims such as verified, safe or equivalent to PX4 | Withhold as conclusions during an independent discovery. They do not justify omitting a candidate. Reference-system facts may be admitted with their source and applicability. |
| Required safety objectives or assigned constraints | Retain as obligations, distinct from a claim that the design meets them. Never change severity or assumptions merely to meet an objective. |
| Known incidents, defects and counterexamples | Preserve in the overall assessment. Supply operational facts needed to define the scenario up front; reveal the full issue/evidence record at reconciliation at the latest. Disclose facts needed for immediate safety or an accurate operating context without delay, and record the exposure. Never suppress adverse evidence to protect an independence claim. |

**FHA:** start with externally useful functions, interfaces and operational
consequences. Detailed source implementation and internal proof structure are
normally unnecessary. Retain consumer behavior and relevant system interactions;
without a vehicle/mission definition, keep vehicle-level effects conditional.

**FMEA:** admit the architecture, unit design and interfaces appropriate to the
claimed analysis depth. A source-level FMEA must inspect source; hiding it would
make that claim false. Executable guards/assertions are design behavior, not test
verdicts to be hidden; do not redact operational branches. Controls are part of
the design and potential failure subjects. Record their required/implemented
behavior separately from evidence that they work under the scenario. A
contract-only inventory cannot establish source-level completeness or actual
code defects.

**FTA:** admit the selected FHA top-event definition, context, boundary and actual
architecture. Initially withhold the previous tree/gate arrangement and proposed
FMEA cause list when claiming independent causal construction. Reveal those at
reconciliation; the final tree must account for relevant causes and dependencies.
A supplied top event is an explicit dependency, not an independently rediscovered
FHA. Preliminary inventories still do not claim gates or cut-set evaluation.

Do not infer that all three methods should receive an identical packet. In
particular, hiding all guards or all architecture would change the system under
analysis rather than improve independence.

## Packet and context controls

- The preparer identifies canonical source revisions/hashes and the exact clauses
  supplied. Separate normative facts from evidence/closure commentary in mixed
  documents. Record omitted material and reasons; retain qualifications, units,
  boundary conditions and exceptions. Do not silently simplify a contract.
- Review the packet for both omitted necessary inputs and leaked conclusions.
  The preparer may know prior results; that does not make its summary independent.
  Unknown inputs and packet-selection bias remain explicit review concerns.
- A fresh analyst context must not inherit the development conversation, an old
  analysis, result-bearing summaries or expected findings. A request to ignore
  previously read material does not remove that exposure. General model training
  knowledge is not controlled by this procedure.
- For a claimed access-isolated pass, expose only the read-only packet and an
  output location. Exclude the full checkout and Git history, old reports, shared
  memories and unrestricted retrieval paths. A worktree or path allowlist in a
  prompt alone is not access enforcement. Follow-up input requests go through the
  preparer and are recorded before use.
- Record whether restriction was actually enforced or merely procedural. If the
  environment cannot restrict access, or the analyst has already seen excluded
  material, label the pass informed/exposed. It can still produce useful findings;
  it cannot serve as the isolated-discovery evidence.
- Freeze a retrievable candidate snapshot before opening withheld material.
  Preserve it through subsequent reconciliation. Its hash establishes artifact
  identity, not absence of prior exposure or correctness of the analysis.

The current repository contains mixed-purpose indexes and specifications. Do not
blindly give the analyst all of `docs/`, `formal/`, `tests/`, prior reports or this
conversation. The preparer reviews full canonical inputs; the discovery analyst
reads only the admitted packet. Final reconciliation checks the full relevant
requirements and evidence, including facts omitted from the first packet.

## Control credit and prohibited shortcuts

- A passing test/proof does not remove a failure condition. Determine whether its
  premises, source/configuration, property and timing cover the specific path.
  If a path is excluded under justified premises, retain the scenario, exclusion
  reason and outside-premise cases. Reassess the exclusion when inputs change.
- Analyze absent, late, incorrect and falsely reassuring detection/recovery where
  applicable. Preserve loss of service caused by a protective shutdown as well as
  wrong-but-valid output. Do not presume the guard, validity flag or consumer is
  infallible because the requirement says it shall work.
- Severity follows scenario consequences. A low occurrence estimate or a PASS
  result does not lower severity. A different consequence due to an established
  response requires an explicit revised scenario and supporting rationale.
- Shared requirements, generated equations, test oracles and proof models may share
  an error. Do not count agreeing artifacts or multiple agents as independent
  evidence without examining their common inputs and assumptions.
- Do not invent failure probabilities, independence, numeric bounds or mitigation
  effectiveness to close a record. Existing template limits remain applicable.
- Candidate retention, merge and exclusion need reasons tied to scope and causal
  meaning. Do not optimize for matching the old count, achieving zero findings,
  passing an agent review or demonstrating that an existing implementation is safe.

Example: proving finite numerical output does not exclude a finite but wrong
heading or a stale estimate labeled current. First identify the consumer effect;
then examine frame/time provenance, detectors and their failure paths. Credit a
check only for the property and context it actually establishes.

## Review record and completion

Keep one compact record per analysis pass, referenced by its candidate set rather
than repeated in every row. Use existing artifact/baseline storage conventions.

| Field | Required information |
|---|---|
| `pass_scope` | Method, analysis depth, purpose, profiles and independent-discovery or informed-update mode. |
| `input_manifest` | Exact admitted artifacts/clauses and hashes, source baseline, transformations, withheld categories, missing inputs and follow-up disclosures. |
| `exposure` | Analyst/session identity, prior exposure, actual access controls, deviations and their effect on the independence claim. |
| `discovery_snapshot` | Retrievable pre-reconciliation output and identity; retain initial exclusions and unknowns. |
| `reconciliation` | Compared baselines/evidence, added/merged/revised candidates, exclusion rationale, unresolved disagreements and stable-ID lineage. |

Before accepting the analysis process, check packet sufficiency, actual exposure,
freeze-before-disclosure ordering and disposition of every material difference.
Carry missing requirements, conflicting facts and unsupported controls forward;
do not alter the requirements or analysis scope to hide them. Input hashes,
coverage accounting and structural checks do not validate causal reasoning.

Existing inventories without these records remain useful informed inputs. Do not
backfill an unobserved isolated pass or regenerate hashes to imply one occurred.
This policy requires future execution support and review before any claim of
access-enforced independence; it does not authorize risk acceptance.
