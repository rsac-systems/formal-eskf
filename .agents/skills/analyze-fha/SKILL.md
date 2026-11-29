---
name: analyze-fha
description: Analyze functional failure consequences for formal-eskf, including consumer context, severity rationale, response assumptions and safety-objective gaps. Use for detailed FHA and change-impact review after initial scenario enumeration; not for implementation FMEA or fault-tree construction.
---

# Functional hazard assessment

Produce a reviewable system-boundary assessment, not a renamed FMEA inventory.
Use the [shared fields](../../../docs/analysis/safety-templates.md#fha-one-functional-failure-condition-and-scenario)
and [input policy](../../../docs/analysis/safety-input-policy.md).
Requirements describe intended service, not guaranteed behavior or a closed list
of possible failures. Do not change them to close an analysis finding.

## Establish the functional boundary

Declare the source/profile revision, useful outputs, consumers, operating phases
and environmental envelope. Distinguish the portable library, PX4 binding and
vehicle/controller responsibilities. A generic INS library has no universal
vehicle-level severity or allowable outage duration.

Read the applicable functional contracts and their parent/interface dependencies
in bounded groups. Record actual sections read and input hashes; inherited
requirement links are not a claim to reread every body. Keep unapproved targets,
implemented behavior and qualified deployment separate. Identify missing mission,
response, error and timing inputs with an owner and closure question.

Choose informed assessment or access-isolated discovery before reading findings.
An exposed development session cannot become independent by instruction. Keep
prior inventories, FMEA results and test/proof verdicts out of an independent
discovery packet; an informed pass shall disclose their prior exposure. Preserve
known adverse facts. Freeze the effect hypotheses before further control/evidence
reconciliation; record what was actually frozen, without backdating independence.

## Analyze effects before causes

1. Identify the service and the consumer decision it enables. Examine loss,
   misleading output, delay/intermittence, discontinuity and premature or withheld
   availability. Do not create a Cartesian product of all phases and faults.
2. State a concrete phase/context and failure condition. Follow the effect from
   the library output to the receiving function and conditional vehicle/person
   consequence. Separate preflight denial from airborne withdrawal, attitude from
   referenced heading, height from vertical velocity, and MSL from terrain clearance.
3. Compare relevant remaining services and amplifying conditions. Consider coupled
   loss or coherent wrong outputs from shared IMU, clocks, state, power, frame,
   configuration or execution resources. Agreeing outputs are not automatically
   independent redundancy. Retain a new interaction even without a requirement ID.
4. Analyze no response, delayed response and incorrect response. Identify who must
   detect, decide and act, and which timing/error bounds need deployment agreement.
   A fault flag or protective shutdown alone does not contain the vehicle effect.
5. Assign a consequence class only with a stated applicable basis and sufficiently
   defined context. Otherwise use Unassessed with the precise missing inputs and
   conditional consequences. Do not invent probabilities, RPNs, DAL/SIL or a
   worst-case certification category merely to fill a field. AI self-review does
   not approve a classification or accept residual risk.
6. State the required safety outcome and link existing obligations. Where these
   do not suffice, record a proposed objective/action, never an approved new
   requirement. A proposed negative test identifies the perturbation, consumer
   observation, oracle and acceptance decision, not an arbitrary pass threshold.

## Reconcile and assess response credit

Compare the frozen effects with all scoped original FHA families and exclusions,
then FMEA contributors, FTA top events and relevant control/evidence records.
Preserve IDs, append child IDs when consequences or response assumptions differ,
and record additions/merges/exclusions with reasons. Do not use the original count
or the number of passing tests as the target result.

Keep required response, observed implementation, proposed improvement and matched
execution evidence distinct. Inspect the actual producer/consumer boundary before
claiming containment. FMEA and proofs may explain a cause/control but cannot prove
vehicle-level consequences or justify lower severity by themselves. Reuse existing
FMEA actions when they own the same issue; FHA owns missing operational outcomes
and consumer acceptance rather than a second implementation backlog.

## Record and review

Use one file per independently reviewable case under `docs/analysis/fha/cases/`,
with a concise index, shared scope/input record and linked open actions. Record
function/consumer, phase, failure, effect chain, response and its limits, severity
rationale, safety objective, negative acceptance proposal and source lineage.
Keep common assumptions in the entry document; do not repeat development logs.

Check every functional category and scoped inventory family has a disposition;
review cross-function effects and exclusions explicitly. Preserve the original
inventory and requirement IDs and reciprocal accounting when adding families.
Validate links, case/action references, fingerprints and the inventory using
existing project checks. Structural success does not establish hazard completeness.
Self-review causal reasoning, response dependencies and missing inputs separately.
Hand off findings and decisions with no release/safety-approval claim. Stage,
commit or push only within the user's authorization.
