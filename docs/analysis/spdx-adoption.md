# SPDX adoption plan

Future adoption is requested; implementation has not started. The mapping and
acceptance design below remain proposed. [T-74](../roadmap.md#t-74) owns the work.
This plan does not approve requirements, renew evidence or change estimator code.

## Purpose and approach

Use SPDX to exchange versioned requirements, implementation relationships,
verification definitions, results and supporting artifacts. Retain the existing
[record owners](../spec/verification/assurance.md#record-ownership): Markdown and
existing structured records remain authoritative. Generate SPDX in one direction;
do not introduce a second manually maintained source or a graph database initially.

This proposal targets [SPDX 3.1-RC1](https://github.com/spdx/spdx-spec/releases).
Pin the specification, context, schema,
ontology and tool versions for the pilot; reassess compatibility before adoption.
Core, Software, Build and FunctionalSafety are the initial areas of interest.
The [FunctionalSafety profile](https://spdx.github.io/spdx-spec/v3.1-RC1/model/FunctionalSafety/FunctionalSafety/)
provides verification/evidence interchange, not an analysis method or certification.

## Included information

| Existing owner | Exported information | Content retained outside the exchange document |
|---|---|---|
| Canonical requirements | Stable ID, versioned statement, applicability, rationale and reviewed relationships | Canonical Markdown, including equations and acceptance conditions; no AI summary replaces obligations |
| Architecture and unit design | Artifact identity and requirement/module allocations | Design documents and diagrams |
| Production source | Revision, file hashes and implementation bindings; specific symbols/regions where justified | Source files; discovery alone does not justify a binding |
| Configuration and dependencies | Effective scalar/backend/algorithm/rate/features, relevant values, dependency versions, licenses and patches | Complete configuration and dependency snapshots; distinguish build, runtime and verification dependencies |
| Build and code generation | Input/tool/configuration identities and output hashes | Build logs, model/generator source, emitted code and binaries |
| Test/proof designs | IDs, properties, methods, domains, premises, acceptance and configuration scope | Test source, Lean theorems, ESBMC harnesses and detailed designs |
| Execution and review results | Evaluated subject, verification definition, result, rationale, baseline and evidence links | Retrievable reports/logs; separate machine execution, agent judgment and owner acceptance |
| FHA/FMEA/FTA | Case IDs, input baseline, requirement lineage, assessment status and unresolved action links | Complete cases, classifications, mitigation rationale, residual effects and FTA Boolean model |
| Benchmark/SITL/target evidence | Scenario/data/truth identity, configuration, metrics, limits and outcomes | Datasets, ULogs, plots and detailed measurements |

Do not export the entire checkout or disposable output tree. Development diaries,
chat history, unadopted survey drafts, caches and unrelated intermediate artifacts
are outside the acceptance bundle. Retain failed acceptance evidence and relevant
counterexamples. A procedure, checklist, skill or coding rule is an input artifact
when the recorded assessment actually used that version. Do not capture secrets or
unrelated environment variables. Full AST/call-graph export is not a prerequisite.

## Mapping boundaries

- Enumerate canonical requirements independently of mapped review scopes. The
  latter may reference several requirements and are not a coverage denominator.
  Preserve named clauses without forcing additional requirement files or IDs.
- Map requirement derivation from parent to child with `tracedToDetail`.
  `Uses` is a contract dependency, not derivation; select its scoped dependency
  mapping explicitly. Do not infer semantics from arbitrary Markdown links.
- Use `implementedBy` for production implementation bindings. Model/proof/test
  source is not production implementation merely because the map references it.
- Use `RequirementVerification` for a defined verification obligation and
  `EvaluationResult` for an assessment based on that definition. Link evidence
  through `EvidenceRelationship`. Preserve each method's distinct claim boundary.
- Keep requirement approval separate from verification results. Preserve Draft
  and Approved with their identified approval records; neither becomes a PASS.
- Preserve GAP, NUMERICAL, MISMATCH, findings and assumptions in the original
  review artifact. Map to `pass`, `fail` or `inconclusive` only against explicit
  criteria. Tool failure/timeout is not automatically a counterexample. An
  unexecuted verification definition has no fabricated execution result.
- FTA AND/OR structure, undeveloped events, safety classification and residual
  risk cannot be replaced by generic graph edges or a document-level PASS.
  Retain complete source artifacts; add structured extensions only for a reviewed
  machine-consumer need. Do not invent requirement IDs for every analysis case.
- Start with standard relationships and artifact references. Any custom extension
  needs a declared namespace/schema and preserved meaning for consumers that do
  not implement it. Do not add arbitrary fields to the standard JSON objects.

The normative starting points are the [Requirement class](https://spdx.github.io/spdx-spec/v3.1-RC1/model/Core/Classes/Requirement/),
[relationship vocabulary](https://spdx.github.io/spdx-spec/v3.1-RC1/model/Core/Vocabularies/RelationshipType/),
[verification definition](https://spdx.github.io/spdx-spec/v3.1-RC1/model/FunctionalSafety/Classes/RequirementVerification/),
[evaluation](https://spdx.github.io/spdx-spec/v3.1-RC1/model/FunctionalSafety/Classes/EvaluationResult/)
and [evidence relationship](https://spdx.github.io/spdx-spec/v3.1-RC1/model/FunctionalSafety/Classes/EvidenceRelationship/).

## Identity, validity and access

Keep logical project IDs stable while distinguishing their versioned SPDX
entities. Define the identifier namespace and snapshot scheme before exporting.
Bind results to actual source/dependency/configuration/tool identities, commands,
assumptions and retrievable artifacts. A dirty-tree run needs a snapshot identity;
HEAD alone is insufficient. Missing historical metadata remains unknown.

The current [agent report schema](../../formal/agent-review/report-schema.json)
does not alone provide the complete execution identity. Join applicable execution
records rather than synthesizing provenance or treating that report as the whole
evidence package. Preserve historical verdicts; applicability to a new revision
requires impact review. A file hash is identity, not approval or semantic validity.

Keep source truth and scoring truth distinct. Apply the existing
[safety input policy](safety-input-policy.md) when supplying graph views to agents:
an independent discovery must not receive withheld findings/results through the
exchange graph. Ordinary informed review may use those records. SPDX does not
enforce input isolation or make an agent's mapping judgment authoritative.

## Work packages and acceptance

| Order | Work package | Completion boundary |
|---|---|---|
| 1 | Specify the project mapping | Review identities, relationship direction, scope, approval/result separation, provenance and necessary extensions; reuse T-28/T-29 rules |
| 2 | Pilot one E-PRED verification chain | Select an explicit profile; export its requirement, implementation, verification definition and identified existing result/evidence; report missing metadata |
| 3 | Export canonical requirements and bindings | Reconcile every canonical ID, Parent/Uses relationship and mapped review/test scope; retain missing and unclassified bindings |
| 4 | Connect results and safety records | Preserve separate claims, failed/inconclusive outcomes, premises, original analysis baselines and complete referenced artifacts |
| 5 | Add CI and release exchange | Validate schema/graph/project rules, deterministic export and artifact retrieval; provide release bundles without rerunning unchanged proofs just to export |

Each package is a separate review/commit unit after authorization. Existing
runners and authoring formats remain usable during the pilot. Retire a reader or
duplicate mapping only after every consumer has a tested replacement. Runtime
and ESKF equations require no change for this work.

Test missing/duplicate IDs, reversed derivation, stale source or configuration,
modified/missing evidence, wrong-profile results, absent verification and timeout
handling. Compare original and exported obligations/results; schema validity alone
does not establish semantic preservation, completeness or correctness.

Evaluate [spdx-python-model](https://github.com/spdx/spdx-python-model) and
[spdx3-validate](https://github.com/JPEWdev/spdx3-validate) against the pinned 3.1
resources before selecting them. Their exact compatibility has not been tested
here. Follow the [serialization validation rules](https://spdx.github.io/spdx-spec/v3.1-RC1/serializations/)
and retain project-level checks. Do not claim profile conformance until its
applicable obligations have actually been checked.
