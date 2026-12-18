# SPDX adoption plan

The original E-PRED pilot and the archive exchange use the same pinned model. [T-74](../roadmap.md#t-74) owns the work.
This plan does not approve requirements, renew evidence or change estimator code.

## Purpose and approach

Use SPDX to exchange versioned requirements, implementation relationships,
verification definitions, results and supporting artifacts. Retain the existing
[record owners](../spec/verification/assurance.md#record-ownership): Markdown and
existing structured records remain authoritative. Generate SPDX in one direction;
do not introduce a second manually maintained source or a graph database initially.

The pilot targets [SPDX 3.1-RC1](https://github.com/spdx/spdx-spec/tree/d24b4f24c30a35f2c7fac987647b6c4e3fb92f38).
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

## E-PRED pilot mapping

Export one observed result for the [time and threshold clause](../spec/requirements/core/prediction.md#e-pred-time-time-and-threshold-validation)
of E-PRED. Use the [native case](../spec/verification/tests/core/propagation.md)
`TC-E-PRED-time-domain` on Eigen with generated products, exact
attitude and reset, and magnetic tilt protection enabled. These build settings
identify the run. Select one observed profile per graph with `--profile`:
`INS.binary64` (default), `INS.binary32`, `AHRS.binary64` or `AHRS.binary32`.
Each result covers only the nominal time-domain behavior for that profile.

| Source | Direction and meaning |
|---|---|
| SW-CORE and E-PRED | Each Requirement carries its original Markdown and status. Parent `tracedToDetail` child. Keep Uses in the original text without inventing more derivation edges. |
| E-PRED | `implementedBy` the production header containing the mapped validation and public prediction functions. `verifiedBy` the scoped RequirementVerification. |
| Test plan | The design row supplies test inputs and expected observations. Connect the definition to the plan and executable test source. |
| Native run | EvaluationResult `evaluationBasedOn` that definition. Its EvidenceRelationship points to the sealed log, CTest inventory, tool identities, report and provenance records via `hasEvidence`. Only this case instance can pass. |

Use the [retained run](../guides/verification.md) and its separately supplied
SHA-256. Require an exact input and artifact check, an unambiguous plan binding,
the recorded profile, and a matching execution before export. Refuse a failed,
timed-out, missing or inconsistent run. This success-only pilot leaves such
records intact outside the graph. It cannot exchange failures yet.

Use project IDs as names. Scope graph IRIs by manifest, exporter content, selected profile and
explicit UTC document creation time. Keep the recorded revision and source
inventory distinct. The export timestamp is not the run time. Resolve file
names relative to the retained source snapshot or run directory and check
SHA-256 before reuse. Exchange only references to private records.
The recipient needs independent access to the retained files and digest.

### Run the pilot

Use a clean Linux checkout with the native test dependencies, Ninja and
an isolated Python 3.10 environment. The optional exporter uses RDFLib 7.6.0
and pySHACL 0.40.2. Fetch the candidate model once. The exporter checks its
pinned digest before parsing it.

```bash
python3 -m pip install rdflib==7.6.0 pyshacl==0.40.2
mkdir -p output/spdx
curl -fsSL https://spdx.github.io/spdx-spec/v3.1-RC1/rdf/spdx-model.ttl -o output/spdx/model.ttl
python3 scripts/verify_tests.py --build-dir build/epred --retain epred --case TC-E-PRED-time-domain
```

Use a new build directory and run name for each execution. For the exchange
step, set `DIGEST` to the manifest SHA-256 retained from the runner, independently
of the files being checked. Keep the creation timestamp for later reproduction.

```bash
CREATED=$(date -u +%FT%TZ)
python3 scripts/export_spdx.py epred "${DIGEST:?}" output/spdx/model.ttl "$CREATED" > output/spdx/epred.nt
python3 scripts/export_spdx.py epred "$DIGEST" output/spdx/model.ttl "$CREATED" --check output/spdx/epred.nt
python3 tests/tools/check_spdx.py epred "$DIGEST" output/spdx/model.ttl "$CREATED"
```

Require successful exits. The [exporter](../../scripts/export_spdx.py) reruns
the retained-input checks, without executing the test again. It checks the graph
against the pinned shapes with the ontology's subclass and referenced vocabulary
facts. It does not merge the ontology's unrelated example individuals into the
exchange. Those include five creation records whose version string `3.1` fails
the model's own version pattern. The pilot records `3.1.0-RC1`.

The [pilot assertions](../../tests/tools/check_spdx.py) compare the
four deserialized profiles with their individual logs and check the default
graph against the source and original requirement. Keep the same Python
executable for retention, export and recheck. Graph shape
alone permits reversed refinement. Use `--check` to compare the exact exchange
against regeneration on the original build host. Changes to retained inputs,
checkout paths or the exporter may invalidate this check. Never transfer a
historical verdict to another build solely because a file name matches.

## Archive mapping

The [archive exporter](../../scripts/exchange_spdx.py) reads a
[verified bundle](../guides/verification.md#exchange-a-retained-run).
Use the same model and Python dependencies as the pilot. The identifier
namespace binds the independently supplied index digest, exporter and reader
versions, and document timestamp. The input is the archived source snapshot.

- Preserve each requirement statement and review disposition. Map Parent from
  parent to child and Uses from caller to dependency with design-scoped
  `dependsOn`. Keep conditions in the original statement.
- Resolve each mapped symbol in its recorded file. Use `implementedBy` for
  implementation bindings in library, application and replay code. Preserve
  supporting test references as documentation. Reference the full map and
  specification artifacts for symbols, premises and scope boundaries.
- Create separate Lean and ESBMC verification definitions where mapped.
  Allocate each case to the longest canonical ID prefix confirmed by its
  [test family](../spec/verification/tests/README.md#requirement-and-case-allocation).
  Keep the original clause, binding limits, inputs and expected observations.
  An allocation, symbol match or definition alone supplies no result.

### Results and assessments

Each observed native target, case and profile has a separate evaluation.
An explicit failure maps to `fail`. An interrupted or indeterminate execution
maps to `inconclusive`. A missing execution gets no result. Keep the whole-run
status on the index artifact, including any supplemental test failure.
A review bundle references the separate tool logs, inventory and audit when
available. It does not assign a proof result to every referenced symbol.

Link FHA, FMEA and FTA case files to the requirements explicitly cited in them,
with assessment status, family, open action references and the original
assessment baseline. Preserve the scenario ledger separately. Check the FTA
case set and evaluation against the recorded model and evaluator hashes.
These checks do not refresh historical inputs, evaluate control effectiveness
or accept residual risks. Keep the Boolean model and assessments authoritative.
Do not supply this informed graph to a blinded discovery pass.

### Verify a delivery

Use the [official release list](https://github.com/spdx/spdx-spec/releases)
when deciding compatibility. This reader requires 3.1-RC1 for FunctionalSafety.
It does not downgrade to 3.0.1 or claim compatibility with a future final 3.1.
Reject a different model digest. Preserve the exporting revision and pinned
Python environment for comparison.

Use the model and dependencies from [Run the pilot](#run-the-pilot). For a new,
clean Linux checkout the opt-in [workflow](../../.github/workflows/exchange.yml)
runs the following command after installing its dependencies.

```bash
SPDX_MODEL=output/spdx/model.ttl ./scripts/verify_ci.sh exchange
```

This builds a fresh E-PRED run. The CI reader checks every observed profile,
reconciles the archive graph with the original inputs and exercises rejection
controls on private copies. The workflow retains only the graph for 14 days.
It does not publish the archive, binaries, audit prompts or raw logs. Use a
separate trusted store for a release. The workflow is independent of ordinary
push and pull request checks.

For an existing bundle, take the index SHA-256 and document time from the
trusted delivery record. On first export set the time in UTC and record it
with the exporter revision and resulting graph digest. Use a fresh output path.

```bash
python3 scripts/exchange_spdx.py "$BUNDLE" "$INDEX_SHA256" "$MODEL" "$CREATED" > exchange.nt
python3 scripts/exchange_spdx.py "$BUNDLE" "$INDEX_SHA256" "$MODEL" "$CREATED" --check exchange.nt
```

The recipient uses the second command with the delivered bytes. It validates
the archive, regenerates the graph under the pinned shapes and compares the
canonical bytes. This needs the original bundle and a trusted reader, not a
build directory or new solver runs. Export can succeed for a negative record.
Check exits 0 for a matched passing run, 2 for a matched failed or incomplete
run and 1 for an invalid exchange. Even two reproducible runs have distinct
identities. Never substitute one run's graph for another. The
[release decision](../roadmap.md#t-51) still requires independent review of
applicability, missing obligations and authority.

## Work packages and acceptance

| Order | Work package | Completion boundary |
|---|---|---|
| 1 | Specify the project mapping | Review identities, relationship direction, scope, approval/result separation, provenance and necessary extensions; reuse the T-29 rejection controls under T-28 |
| 2 | Pilot one E-PRED verification chain | Select an explicit profile; export its requirement, implementation, verification definition and identified existing result/evidence; report missing metadata |
| 3 | Export canonical requirements and bindings | Reconcile every canonical ID, Parent/Uses relationship and mapped review/test scope; retain missing and unclassified bindings |
| 4 | Connect results and safety records | Preserve separate claims, failed/inconclusive outcomes, premises, original analysis baselines and complete referenced artifacts |
| 5 | Add CI and release exchange | Validate schema/graph/project rules, deterministic export and artifact retrieval; provide release bundles without rerunning unchanged proofs just to export |

Keep both the original profile reader and the archive reader until each
consumer has a tested replacement. The exchange does not change runtime
behavior or ESKF equations.

Test missing/duplicate IDs, reversed derivation, stale source or configuration,
modified/missing evidence, wrong-profile results, absent verification and timeout
handling. Compare original and exported obligations/results; schema validity alone
does not establish semantic preservation, completeness or correctness.

## Serialization choice

Use deterministic N-Triples under the [RDF serialization rules](https://spdx.github.io/spdx-spec/v3.1-RC1/serializations/).
The [RC1 schema](https://spdx.github.io/spdx-spec/v3.1-RC1/rdf/schema.json)
accepts a compact evaluation value that the [context](https://spdx.github.io/spdx-spec/v3.1-RC1/rdf/spdx-context.jsonld)
expands into a typed literal. The [model](https://spdx.github.io/spdx-spec/v3.1-RC1/rdf/spdx-model.ttl)
requires an IRI. Use the model IRIs directly. Recheck this boundary on upgrade.
The [Python model 0.0.6](https://github.com/spdx/spdx-python-model/tree/v0.0.6)
ships 3.0.1 bindings and [spdx3-validate 0.0.7](https://github.com/JPEWdev/spdx3-validate/blob/v0.0.7/src/spdx3_validate/spdx_versions.py)
lists only 3.0.x profiles. Neither establishes RC1 compatibility.
Check graph structure, the project mapping and retrievability separately.
No general profile conformance is claimed.
