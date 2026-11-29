---
name: analyze-fmea
description: Analyze software failure modes, propagation and actual controls against requirements and implementation. Use for detailed FMEA and change-impact review after scenario scoping; keep evidence assessment separate from discovery.
---

# Analyze software FMEA

Find design and implementation weaknesses, including behavior that satisfies an
inadequate requirement. Do not use analysis to justify the existing implementation.
An inventory is an input, not the complete universe of failures or a completed FMEA.

Read the [input policy](../../../docs/analysis/safety-input-policy.md) before
selecting inputs, then the [FMEA fields](../../../docs/analysis/safety-templates.md).
Use the existing [inventory](../../../docs/analysis/scenarios/README.md) only as
permitted by the declared pass. Do not repeat shared policy or template content.

## Establish an honest baseline

- Declare independent discovery or informed analysis. An analyst exposed to old
  findings, implementation discussions or expected results cannot claim blindness.
  Procedural restraint is not enforced access isolation.
- State analysis depth, source/configuration revision, dirty inputs, consumer
  boundary, operational phases and unresolved assumptions. Fingerprint actual
  inputs; do not silently refresh a changed baseline to make a check pass.
- Identify units and interfaces from requirements and architecture. For source
  analysis, inspect the relevant implementation, caller, state owner and consumer.
  Titles, search hits and traceability entries alone are insufficient.
- Work in cohesive groups. Keep stable candidate IDs and links to requirements and
  FHA effects. Split modes when cause, detection, response or consequences differ;
  add uncovered modes without renumbering or optimizing the number of findings.

## Reason before checking expected answers

1. Define the required function and a concrete failure/context. Distinguish a
   hypothesized fault, an observed code behavior and a demonstrated defect.
2. Trace local effect to the next owner and external output, including status,
   timestamp and confidence. Record the effect before giving protection credit.
   Include omissions, plausible finite errors and wrong ordering where relevant.
3. Inspect the actual control and its caller. Identify the criterion, invocation
   point, detection delay, response and dependency. No detector found means none
   identified, not proof that none exists anywhere.
4. Challenge that control: a miss, false trip, stale/late response, partial recovery
   and common input/model/clock dependency where applicable. Correct shutdown can
   still cause loss of required service. An error status without a consumer
   response does not establish containment.
5. State what observation would refute the claimed control and the required
   acceptance property. Save a retrievable hypothesis/control-assessment snapshot
   before opening new test fixtures, proof assertions or result summaries. In an
   already exposed session this is ordering discipline, not retroactive blinding.
6. Reconcile with existing evidence and adverse results. Examine actual premises,
   oracle, configuration and property, not PASS labels. Record a source inspection,
   an existing unexecuted test and a matching executed result as different evidence.
   A shared model/oracle is a common dependency, not independent corroboration.

Do not change requirements, inputs, tolerances, harness assumptions or expected
results to make a scenario disappear. A proposed design change remains an action
until separately authorized, implemented and checked for new effects. Do not
erase counterexamples, narrow the scope after a failure without disclosure, or
convert unexamined evidence into an absence-of-defect claim.

## Record a useful result

Use one Markdown file per independently reviewable failure case and a grouped
index. Preserve inventory family IDs; append child IDs when distinct modes need
separate causes, controls or consequences. Do not substitute moving a summary
row into a file for completing its causal and evidence analysis.
Keep shared scope and controls in one place. Each mode needs its cause and
phase, local/next-level/end effect, concrete source references, detection and
response limits, residual effect, and a linked action or justified disposition.
Follow the shared template for mitigation and negative-case fields; proposed
verification is not evidence of successful execution.

Separate analysis progress, implementation state, verification state and risk
acceptance. Keep severity **Unassessed** when mission/consumer consequences are not
agreed; do not invent occurrence probabilities or RPNs for software defects.
Record a missing requirement or contradictory contract as an open decision, not
an invented ID or a convenient interpretation.

## Self-review and handoff

- Check each scoped candidate's disposition and any new cross-interface modes.
  Explain exclusions and unexamined paths. A family count is not branch coverage.
- Follow every claimed control through the failure and recovery path. Verify
  source references and distinguish guaranteed behavior from caller premises.
- For each case, record the actual producer/caller/owner/output chain, detector
  criterion and decision time, missed/false detection, recovery conditions,
  matching evidence and a falsifiable negative case. Explicitly bound external
  consumers or unexamined variants; do not call them verified by association.
- Check links, IDs and input fingerprints. Run the inventory checker when its
  inputs change and `scripts/verify_docs.py` for documentation structure. Neither
  validates causal reasoning or grants mitigation credit.
- Report concrete findings, proposed actions, evidence gaps and decisions for
  review. Do not claim independent review, completed qualification or accepted
  residual risk from self-review. Stage or commit only when authorized.
- On updates, review changes in code, requirements, configuration, dependencies,
  consumers and incidents; unchanged requirement hashes alone do not justify reuse.
