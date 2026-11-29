---
name: analyze-fta
description: Build and maintain qualitative fault trees for formal-eskf, with explicit top-event predicates, gate reasoning, shared dependencies, minimal cut sets and FHA/FMEA traceability. Use for detailed FTA or its change-impact review, not initial scenario enumeration or quantitative risk acceptance.
---

# Fault tree analysis

Use the [input policy](../../../docs/analysis/safety-input-policy.md) and
[FTA fields](../../../docs/analysis/safety-templates.md#fta-one-top-event-and-its-causal-model).
Select informed analysis or enforced isolated discovery before reading prior
findings. A development session exposed to FHA/FMEA/results is informed. A
snapshot preserves ordering, not independence or causal correctness.

## Define the question before constructing the tree

For each top event, name the service, receiving boundary, phase/profile, error or
unavailability predicate, time window and consumer use. Separate physical failure,
misleading usability, actual use and vehicle harm. If an acceptance limit or
consumer is unspecified, parameterize it and record an open binding decision;
do not invent a limit or claim a qualified deployment. Host assurance acceptance
is a separate top event, not itself an airborne hazard.

Read actual owner, propagation and interface semantics. Decide what constitutes
success at that boundary before describing its loss. Keep unknown premises,
unsupported variants and partial service visible. FMEA contributor lists are
cross-check inputs, not ready-made OR gates. Freeze top-down hypotheses before
new reconciliation/control inspection; disclose any earlier exposure.

## Construct and challenge the logic

- Work backward through immediate causes. Give every intermediate event a
  predicate and every AND/OR a necessary/sufficient-relationship rationale at
  the declared abstraction. A lower-level fault alone need not reach the output.
  Keep an ordinary delivery/use condition distinct from physical incorrectness;
  putting both into that condition makes the separate fault branch redundant.
- Define leaves as faults, ordinary enabling conditions or undeveloped events.
  State why development stops and who owns the missing analysis. An undeveloped
  system effect is not one elementary software/hardware fault.
- Preserve the same event ID for the same physical occurrence wherever repeated.
  Similar names do not prove identity; different effects of one cause may require
  explicit propagation conditions. Record shared state, clock, sensor, reference,
  configuration and execution dependencies; never assume statistical independence.
- Do not invent a second failed protection when the existing detector does not
  promise detection. Conversely, absence of a value and use of a wrong value
  need different logic. Correct protective shutdown remains a service-loss path.
- Bind AND inputs to the same sample/candidate/context or overlapping interval.
  Boolean conjunction does not establish ordering, co-occurrence feasibility,
  deadline compliance or dynamic recovery. Keep sequence predicates explicit in
  undeveloped leaves and allocate timed/state-machine evidence separately.
- Include plausible common-input/model errors and false protective trips. Do not
  add a catch-all unknown leaf merely to claim completeness, or discard a path
  because an existing test/proof reports PASS.

## Evaluate and reconcile

Keep one canonical machine-readable graph and generate diagrams/cut-set displays
from it. Use `scripts/check_fta.py` for the project record format. Default mode
checks; `--write` updates derived views. The tool validates identity/references,
acyclic gates and exhaustive Boolean equivalence to minimal sets within its
explicit size limit. A limit or unsupported gate is a failure, never truncation
reported as complete. Run its tests after changing the evaluator.

For each minimal set, review its physical meaning, retained enabling conditions
and unresolved propagation. A singleton undeveloped event is not proof of a
single-point defect; a two-event set is not proof of two independent failures.
State that results are exact for the recorded Boolean graph, not exhaustive
physical causes. Do not assign probabilities, importance rankings or accepted
residual risk from set size.

Reconcile every original FTA family and associated FMEA family with a node or a
reasoned boundary disposition; include the FHA additions and exclusions. Inspect
selected controls at the actual boundary and retain contradictions. Reuse existing
FHA/FMEA actions for the same obligation. Negative proposals must test propagation
and successful containment as well as graph algebra, with independent physical or
event oracles. Source inspection and proposed tests earn no execution credit.

## Maintain and hand off

Use `docs/analysis/fta/` with an entry, canonical model, generated per-tree cases,
input bindings and generated evaluation. Keep shared assumptions/actions once.
Preserve family IDs; record semantic narrowing and links without rewriting
requirements to fit the tree. Bind inputs and evaluator identity. On change,
review producers, consumers and environment as well as requirement hashes.

Self-review causal sufficiency, possible omitted branches, dependencies and
remaining temporal/consumer assumptions separately from structural checks. Run
document/inventory checks against the intended change set. Keep Draft and open
actions until separately approved. Stage, commit and push only when authorized.
