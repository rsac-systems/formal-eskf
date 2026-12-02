---
name: verify-esbmc
description: Develop, execute and review scoped formal-eskf ESBMC proofs, including producer/caller composition, resource failures and evidence acceptance. Use for C++ proof work and verifier investigations; an inventory or review request alone does not authorize proof execution.
---

# Verify with ESBMC

Establish a scoped source claim with matching executable evidence. Follow
[implement-feature](../implement-feature/SKILL.md) for code inspection, necessary
refactoring and self-review; this skill adds proof-specific decisions. It does not
expand the task, authorize production changes, commits or excluded proof runs.
The [assurance policy](../../../docs/spec/verification/assurance.md) owns claims;
the [verification guide](../../../docs/guides/verification.md) owns commands,
resource limits and evidence retention. Load the affected
[proof boundaries](../../../docs/spec/verification/proofs/README.md), not every proof.

## Fix the obligations before splitting queries

Recover the agreed requirement clauses, entry points, profile and exclusions.
Keep a task-local list of properties, production owners, producer dependencies,
required profiles and acceptance status. Include consumed inputs, permitted aliases,
status precedence, allowed writes, retained state and relevant call sequences.
For stateful operations, account for partial child commits before later failure;
do not assume transaction-wide rollback or a valid initial owner without a contract.

Give each work package a concrete completion criterion. Preserve those obligations
when splitting a large query; a new harness or passing partition does not close its
parent property. New discoveries become explicit gaps, not silent scope expansion.
Report completed and remaining packages separately from query/test counts. Do not
estimate a coverage percentage without a defined denominator and partial-item rule.

## Build and inspect the proof boundary

Execute the actual production body or the repository's reviewed source binding.
Inspect substitutions and prove the premises callers rely on. A producer summary
must allow every behavior permitted by its contract, including failures and partial
writes; it must not assume the desired caller outcome. Bind argument types, shapes,
scalar formats, macros and frame conditions on both sides. Keep local caller results
conditional until all matching producer evidence is accepted. Cyclic dependencies
need independently established invariants or induction, not mutual assumptions.

Prefer compositional contracts or justified partitions to expanding complete call
chains. Preserve the quantified domain and every required coefficient, branch and
physical storage slot, including inactive slots. Review a storage-operation model
for payload, alias, byte and layout dependence; unsupported access must fail rather
than silently disappear. Native agreement supports a model but does not prove its
refinement or replace a producer obligation.

Check oracle independence and non-vacuous premises. For preservation, use the
contract's typed equality: ordinary IEEE equality mishandles NaNs and cannot
distinguish signed zero. Avoid padding comparisons and unsupported NaN-payload
claims. Exercise changed harnesses with native controls and targeted semantic
mutations or verifier negative controls. An intended failure must reach its named
assertion; compile errors, timeouts and earlier unrelated rejection do not count.
Use independent fixtures so one mutation cannot contaminate the next expected state.

## Select the registered execution

Inspect `scripts/verify_esbmc.sh --help` and the chosen suite's `--list` output.
The runner owns source selection, solver, unwind, timeout, memory and macro flags.
Use its suite/shard interface for acceptance runs; inspect the same selection with
`--list` first. Shard positions can change when profiles are added: bind selections
to the current inventory, never a remembered ordinal. Do not hand-copy solver flags
into an alternate acceptance command. Direct invocations are diagnostic until a
reviewed runner profile reproduces the intended claim.

After changing registrations, run `tests/tools/test_esbmc.sh` offline before heavy
execution. Check counts, source/entry bindings, exact arguments, resource routing
and shard membership together; edit only the affected expectations. Offline success
checks routing, not proofs. Use the relevant native/model modes and traceability
tests required by the implementation skill; avoid an unrelated full suite.

Freeze an isolated candidate for execution. Identify source and dependency hashes,
runner/configuration, verifier binary and patch identity, and solver versions.
Consult [model qualification](../../../docs/spec/verification/proofs/esbmc-models.md)
for the affected tool semantics; keep required preflights enabled. A passing
preflight does not replace full qualification or source proof dependencies.

## Execute within the resource budget

Apply the verification guide's OS-enforced aggregate memory and wall-time limits,
swap policy and host headroom checks. Runner timeout/memory flags alone do not
establish those limits. Run heavy proofs sequentially, without concurrent builds.
Record limits, elapsed time and measured aggregate/process use with each result;
do not present a batch-wide peak as an individual profile's measurement.

Do not edit candidate files during execution. Retain commands, logs, planned
profiles and actual results under the evidence policy. A killed batch leaves later
jobs unrun, even if earlier jobs passed. Check process termination and host headroom
before continuing after a timeout or OOM.

## Classify failures before retrying

- **Counterexample:** trace it through the actual source and contract. Fix a harness
  error or expose a production defect within authorization; never weaken the
  requirement, assume success or narrow valid inputs to obtain a pass.
- **Tool/model defect:** reduce the relevant semantics and compare native execution
  with positive and named negative controls. Qualify a tool/model correction and
  rerun affected source profiles with its new identity. Do not rewrite sound
  production code to accommodate the checker.
- **Timeout, OOM or incomplete unwinding:** retain the gap. First verify the canonical
  profile and locate the encoding/solver cost; then review decomposition or complete
  partitions. Preserve safety checks and unwinding assertions. Do not repeatedly
  raise limits or switch solvers without a stated hypothesis and resource budget.

Record why a retry can resolve the failure. If no sound route fits the authorized
scope/budget, retain the unresolved obligation and continue independent work only;
do not relabel it as passed or leave expensive retries running after handoff.

## Accept evidence and hand off

Reconcile each selected profile with its `RESULT` record, successful property
summary and required dependencies. Reject missing, duplicate, stale, failed or
incomplete results; exit zero alone is insufficient. Preserve failed attempts.
For reused evidence, state which inputs remain identical and why changed files do
not affect the property; otherwise rerun the affected scope.

Self-review the full diff and source/model correspondence, including oracle
sensitivity and whether structural changes are warranted. Update only affected
proof boundaries, traceability and roadmap entries. Keep logs and trial notes out
of commits. Report the accepted properties/profile, actual checks, limitations and
remaining work; distinguish native tests, source proofs, mathematical proofs and
whole-system acceptance. Commit only within existing authorization, after all
required checks for that package pass.
