# Fault tree analysis

**Status:** Draft — qualitative interface-level trees for review.
**Owner:** Project maintainer; analysis and self-review by the same Codex session.
**Risk acceptance:** None. Vehicle severity, likelihood and mitigation effectiveness
are not established by this analysis.

This assessment develops the 12 existing top-event families into explicit
predicates, AND/OR gates, shared events and minimal cut sets. It asks which
conditions must combine for an unwanted result to reach a specified boundary.
It complements the functional consequences in [FHA](../fha/README.md) and the
item-level propagation in [FMEA](../fmea/README.md).

## Read and use

- [Trees](#trees): one reviewable file per top event, with its diagram, predicates,
  gate reasoning, computed sets, containment proposals and traceability.
- [Open actions](actions.md): four shared obligations reusing FHA/FMEA work.
- [Canonical model](model.json): edit event definitions and relationships here;
  the diagrams, case text, index and cut-set results are derived from this model.
- [Input bindings](inputs.json): source revision, selected regions and exposure.
- [Evaluation](evaluation.json): exact Boolean results bound to model and evaluator
  hashes. This is an analysis artifact, not an execution log or product proof.

Each tree develops immediate interface effects. It stops at explicitly
**undeveloped events**, rather than pretending every physical cause or source-level
defect has been isolated. The result is ready for design review at that depth;
deeper fault propagation and target acceptance remain open.

## Context and scope

The boundary covers Cartesian INS/core, portable runtime, PX4 output consumers,
and the separate host assurance decision. The focal flight profile is staged INS
with delayed fusion and current output. AHRS or standalone core callers own
admission, supervision and publication that an INS session otherwise supplies.
Optional barometer, ground effect, ZUPT and calibration adoption apply only when
configured and used. Scalar/backend, dense/generated, approximation and rate
choices require their own qualification; a common tree is not blanket support.

Instantiate each top event with the following facts before target acceptance:

| Binding | Meaning |
|---|---|
| Service and receiver | The component actually needed and the function using it; distinguish height, vertical speed, global reference and terrain clearance. |
| Profile and phase | Enabled features, platform, source configuration and startup/flight/recovery/landing context. |
| Epoch and window | The observation or decision being assessed and the interval in which its effect matters. |
| Error or loss limit | Independent physical error, age, skew, outage or deadline limit justified for that receiver. |
| Consumer action | Delivery as usable, actual use, admission or adoption as specified by the particular top event. |

These are parameters, not hidden numerical assumptions. A library-wide error
tolerance or safe outage duration is not invented. All inputs to an AND refer to
the same sample, candidate, frame or specified response interval. Threshold and
consumer bindings belong to [FTA-A01](actions.md#fta-a01).

Sensor/clock producers, rest/land detection, model providers, scheduler,
controller/mode manager, terrain/contact sensing, operator and calibration writer
are external owners. No independent monitor, redundant estimator, successful
pilot intervention or safe airborne restart is assumed. Actual vehicle harm
requires the FHA consequence and response argument beyond these top events.

## Model and evaluation rules

- **AND** requires all named predicates; **OR** requires at least one. Gate
  rationales state the relationship at the declared interface depth. Branches can
  overlap; no gate implies statistical independence.
- A **condition** is ordinary use or configuration, not an extra failure.
  An **undeveloped event** includes the stated propagation effect and its error
  or time extent. It is not an elementary component failure with a known rate.
- The same occurrence keeps the same ID at every use. The shared height
  coordinator and shared clock appear in multiple branches without being counted
  as independent faults. `REG-AS-AID` is shared across two top events.
- No extra failed detector is invented where the actual detector does not
  guarantee detection. A plausible wrong observation can pass a correct gate.
  Correct protective withdrawal can still cause excessive service loss.
- A **minimal cut set** is a smallest sufficient set of true leaf predicates for
  the recorded graph. Sets retain ordinary conditions. A singleton undeveloped
  event does not establish an elementary single-point failure; two predicates do
  not establish redundancy. Counts across trees are not distinct physical causes.
- The monotone Boolean model does not prove event order, dynamic recovery,
  simultaneous feasibility, physical magnitude or consumer response. Impossible
  assignments may be included in the algebra; they earn no physical reachability
  credit. Dependencies and temporal predicates require the follow-up actions.

The evaluator expands AND/OR gates with repeated-ID union and subset absorption.
A separate direct gate evaluation checks every Boolean assignment per tree
against the resulting sets and checks each set for sufficiency and minimality.
It rejects cycles, unknown events, unsupported gates and stale generated views.
Its limits are 18 leaves per tree and 100,000 intermediate terms; exceeding them
fails without truncating a result. The two algorithms share the input graph and
Python runtime; this is an algebra cross-check, not an independent safety review
or qualified analysis tool.

From the project root:

```bash
python3 .agents/skills/analyze-fta/scripts/test_check_fta.py
python3 .agents/skills/analyze-fta/scripts/check_fta.py
```

After reviewing a model change, use `check_fta.py --write` to regenerate its views,
then rerun the checks. A successful check does not approve changed predicates or
refresh the input baseline. Source, contract or consumer changes require a
semantic impact review, even when all references still exist.

## Method and traceability

The [analysis skill](../../../.agents/skills/analyze-fta/SKILL.md),
[shared fields](../safety-templates.md) and [input policy](../safety-input-policy.md)
govern the work. The
[NASA Fault Tree Handbook v1.1](https://s3vi.ndc.nasa.gov/ssri-kb/static/resources/Fault%20Tree%20Handbook_NASA.pdf),
sections 4.5–4.8, 5.8 and 6.1, informs immediate-cause construction, FMEA
cross-checking, validation and qualitative cut-set evaluation. FMEA entries are
reconciliation inputs, not a ready-made OR tree. This project tailoring does not
adopt a certification basis or quantitative safety objective.

The source baseline is `32af35919a8ae784f4e08948bcdd6b1821cb754c`.
This is **informed analysis** with prior development, FHA/FMEA and verification
exposure. A local hypothesis snapshot preceded new selected FMEA/control
reconciliation; it preserves ordering, not independence. The manifest inherits
the FHA functional input bindings and records new selected reads. This is not a
new full reading of all 144 requirement bodies. Pending R-INS-SESSION/SW-NAV
extensions are excluded from the bound contracts.

Every original FTA family and each of its listed FMEA contributors has an explicit
node/disposition in its case. Together they retain all 72 FMEA families and
the existing [144-requirement lineage](../scenarios/baseline.md). Direct requirement
links select contracts used in the causal argument; they do not replace the
inherited ledger. All 34 detailed FHA cases are linked, including separate
vertical-speed loss, global-service loss, combined effects and operator decisions.
An unused diagnostic display is not an operational top event. The 16 scoped FHA
exclusions remain in assurance FTA-C010, not fictitious airborne services.

Selected source checks confirm the shared height owner, ungated ZUPT correction,
same-queue backup, z/vz compatibility mapping and external calibration boundary.
They do not prove the materiality of a fault or effectiveness of containment.
No production test, consumer execution, Lean, ESBMC or target timing result is
credited here. Negative proposals in each case require physical/event oracles
and bound profiles before execution. The later scoped clipping resolution in
[FMEA-A01](../fmea/actions.md#fmea-a01) does not establish propagation witnesses
or renew this analysis baseline; FTA-A02 remains open.

## Findings and remaining exposure

- A shared coordinator can remove both height routes; learned GNSS/barometer
  offsets also prevent an assumption of independent physical truth.
- A common clock error can corrupt both sample alignment and the comparison
  intended to admit it. Numeric monotonicity alone does not contain that path.
- Wrong output and service withdrawal are different top events. Correct rejection
  can contain misleading data while leaving an unresolved outage consequence.
- Reset compensation, freshness and retained calibration depend on actual
  receiver behavior across time, not producer flags alone.
- Covariance, bias stability and regularization can be misinterpreted as physical
  support. Multiple tools can also share a wrong model or evidence oracle.

These are causal vulnerabilities and review obligations, not newly reproduced
code defects. Profile bounds, physical propagation, temporal/consumer behavior
and dependency qualification remain open in FTA-A01 through FTA-A04. Mitigations
are not credited merely because requirements, source code or an analysis check
exist. Residual risk remains unaccepted.

## Trees

<!-- BEGIN TREE INDEX -->

| Tree | Top event | Minimal sets |
|---|---|---:|
| [FTA-C001](cases/fta-c001.md) | Incorrect usable attitude | 5 |
| [FTA-C002](cases/fta-c002.md) | Incorrect usable referenced heading | 4 |
| [FTA-C003](cases/fta-c003.md) | Incorrect local/global position or velocity is used | 5 |
| [FTA-C004](cases/fta-c004.md) | Incorrect vertical feedback is used | 5 |
| [FTA-C005](cases/fta-c005.md) | Required service unavailable beyond its allowance | 7 |
| [FTA-C006](cases/fta-c006.md) | Incompatible sample or output epoch is used | 5 |
| [FTA-C007](cases/fta-c007.md) | Uncompensated or duplicated output discontinuity | 4 |
| [FTA-C008](cases/fta-c008.md) | Overstated confidence or availability is relied on | 5 |
| [FTA-C009](cases/fta-c009.md) | Required real-time service misses its deadline | 4 |
| [FTA-C010](cases/fta-c010.md) | Assurance acceptance uses misleading evidence | 5 |
| [FTA-C011](cases/fta-c011.md) | Erroneous estimator bias is adopted as calibration | 3 |
| [FTA-C012](cases/fta-c012.md) | Initialization or recovery readiness is overaccepted | 5 |

<!-- END TREE INDEX -->
