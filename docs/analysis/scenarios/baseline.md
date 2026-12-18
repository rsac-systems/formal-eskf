# Input Baseline and Coverage Ledger

Enumeration date: **2026-11-29** (Asia/Taipei).

Source HEAD: `237c76c1072f9f1e7a238dd8341496523fcdf7a8`.

Source HEAD identifies the original enumeration. The fingerprint tables below
bind the current inventory. Earlier passes retain their original input versions,
including the recorded exposure to pending R-INS-SESSION/SW-NAV extensions.

## Change impact review

### Requirement approval

On 2026-12-18 the project owner approved the 41 requirements marked Draft at
`5483333ad364234c5e031adf3326ab52707d4838` under T-24. These include the revised
SW-GRAVITY, R-ACCELEROMETER-FUSION and R-GNSS-CONTROL contracts, all 24 PX4
requirements and all 14 replay requirements, including SW-PX4 and SW-REPLAY.
The other 103 retain their [portable approval](#portable-requirement-approval).

This informed review compared all 144 requirements with that revision, which
retains the previous fingerprints. Only the 41 status fields changed. The FHA,
FMEA and FTA allocations, exclusions and evidence limits still apply. Test
acceptance, numerical qualification and risk acceptance remain separate.

### Informed control changes after the portable approval

R-GNSS-CONTROL requires independent pair screening. Retain the
attachment, GNSS and vertical exposure cases including FMEA-C051-01 and
FHA-C023. Recheck both missed inconsistencies and loss of valid height after
a false refusal. The historical admission, height and attachment caller results
do not cover the revised path.

PX4-OUT distinguishes withdrawal of current MSL from loss of the fixed
reference. Retain FMEA-C051-01 and FHA-C023-01 for the home and mode consumers.
Prior wire evidence does not establish the new NaN behavior.

R-PX4-STATUS preserves the local vertical OR. Keep FMEA-A07 and FHA-A02
open for mode-specific demands even when the controller accepts both inputs.

SW-GRAVITY and R-ACCELEROMETER-FUSION require the joint session gate.
Recheck R-PX4-GRAVITY and R-REPLAY-GRAVITY-SAMPLING at their callers.
Keep ATT-GRAV and FHA-A03 for missed maneuvers and false rejection delaying
tilt recovery. Earlier ungated caller evidence cannot cover this path.

PX4-RT distinguishes a blocked writer from producer and subscriber delays.
Retain FMEA-A12 and MC-15. Earlier callback timing cannot establish receipt
age, subscriber response or independent protection on a target.

### Portable requirement approval

On 2026-12-18 the project owner approved the behavior of 106 requirements at
`3e85b6ab9752a00f0f94bdbcc6ea551aed1050ba` under T-24. The scope covers Common,
Math, Core, Runtime and the six portable software compositions. PX4 and replay
were outside that approval. The decision preserves the agreed F-GEO-ECEF V1
budget and grants no additional numerical limits, test acceptance, deployment
qualification or safety credit.

This informed update compared the approved files with that revision, which
retains the prior fingerprints. Only status and references to pending approval
changed. The scenarios, contributors and exclusions still apply. Prior findings
and test results were visible during review. No independent discovery or new
assessment of control effectiveness is claimed.

Since `2057aaf`, two runtime changes affect reuse. Check MSL availability at
both delayed and current positions, including loss of datum coverage with
relative height retained (FMEA-C051, FHA-C008, FTA-C004). Check that an
unchanged attitude, including a quaternion sign change, produces no spurious
rotation during a velocity reset (FMEA-C062, FHA-C011, FTA-C007). Host patch
installation checks do not establish target behavior. The detailed assessment
manifests retain their original scope.

### Earlier contract changes

The preceding contract review used source
`836260e9d4c16a3a2d68a7efb6ae6fe66fc3572d`, which preserves the original
fingerprints and contributor links.

This is an informed change review with prior exposure to implementation, tests
and findings. It compares the 25 changed requirement inputs and two architecture
inputs with their recorded versions at `237c76c`. The other 119 requirement
bodies retain prior review. The 16 flight-scope exclusions remain host or
acceptance concerns. No new mission, physical envelope, mitigation credit or
independent discovery is claimed.

| Changed inputs | Effect and retained obligation |
|---|---|
| PX4-OWN, PX4-LIFE, PX4-TIME, px4-module.md | A blocked reader or timer can outlive a stop request. Joining a timer while holding a lock it needs can block service. Distinguish safe retention and denied restart from destruction during access. Include old waiters, paused simulation and an earlier timer insertion in FMEA-C063/C064. Carry restart loss to FHA-C017 and FTA-C005 and deadline loss to FHA-C015 and FTA-C009. Check target and external expiry under FMEA-A12 and FTA-A03. |
| PX4-OUT, R-PX4-MAGNETIC-MODEL, R-PX4-ORIGIN-REBASE | The pinned controller transforms retained yaw before generating a new target. A new target from reset attitude can already include the jump. Retain delayed, repeated and missing application under FMEA-C062, FHA-C011 and FTA-C007. Recheck other consumers, external targets and reset epochs under FMEA-A11. The extra magnetic and origin bindings do not qualify those paths. |
| R-PX4-IMU-BIAS, R-BIAS-STABILITY, R-SENSOR-INPUT | An admissible identity change continues with affected bias handling. A timing fault still stops service. Invalidating stability must not permit reusing an estimate epoch or clearing a valid estimate. Recheck queued data, output handoff and external calibration under FMEA-C037/C038/C040, FHA-C020, FTA-C011 and FMEA-A08. |
| SW-GRAVITY, R-ACCELEROMETER-MAGNITUDE, R-PX4-GRAVITY | FMEA-A01 resolves the contract conflict. FMEA-C043 now includes loss of known clipping across mixed reports. Suppressing eligible observations can delay tilt, while false clearance can admit corrupted gravity. Retain FHA-C002/C014 and FTA-C001/C005. Physical sensor qualification remains under FHA-A03. |
| PX4-CONFIG, R-IMU-ACCUMULATION | Distinguish live requests from restart-only selection. A different rate can reuse the wrong per-sample variance despite adequate storage. The host object budget excludes stack and shared work. Keep FMEA-C065–C067, FHA-C012/C015 and FTA-C008/C009/C010 open under FMEA-A12/A13. |
| F-GEO-ECEF, F-GEO-NED, R-ORIGIN-REBASE, R-BAROMETRIC-ALTITUDE, R-HEIGHT-AIDING | Conditional precision and additional source bindings do not establish reference correctness. Keep latitude/height limits, backend error, physical pressure drift and coherent state/history transformation as premises under FMEA-A02/A03/A10 and FHA-A05. Retain FTA-C003/C004/C007. |
| R-INS-SESSION, R-INS-CAPABILITIES, R-INS-STARTUP, SW-NAV | Evidence descriptions do not promote partial service. Numerical heading regularization can hide loss of true heading if consumers use covariance alone. Check withdrawal and reacquisition under FMEA-C034, FHA-C003/C014, FTA-C002/C012 and FMEA-A07. |
| overview.md, R-RING-BUFFER, R-PX4-GNSS-QUALITY | Reference and test ownership changes preserve admission, age and source rules. Retain wrong-epoch and stale queue paths under FMEA-C023/C026 and FTA-C006. |

### Prior assessment inputs

The [FHA](../fha/inputs.json), [FMEA](../fmea/inputs.json) and
[FTA](../fta/inputs.json) manifests remain historical. Review their own input
versions before reusing any detailed assessment. These dispositions apply to
the inventory, without updating the older Boolean model or its cut sets.

- Twelve unit fixtures moved unchanged to `tests/unit` and the PX4 deployment
  profile moved unchanged to `apps/px4/module`. Preserve content identity only.
  The moved IMU stability test, deployment configuration and FormalEskf header,
  writer and output source differ. Revisit the bias, rate, lifetime and reset
  cases above. Do not use a path substitution as evidence of equivalence.
- For in-place session, bias, gravity and diagnostic changes, recheck consumed
  epochs, known versus unknown clipping and heading withdrawal. The correction
  comment clarifies aliasing without changing arithmetic. Check caller storage
  separately. Recheck CMake, Kconfig, the SIH profile, test setup and effective
  feature metadata before accepting a build.
- Replay output ownership changes affect the identity and availability of
  results. Reconcile the actual inputs, successful run and preserved failures
  under FMEA-C068–C072 and FTA-C010 before release use. Changed analysis links,
  methods, maps, cases and inventory records are not fresh execution results.
  Review changed contributors and shared causes under FMEA-A14 and FTA-A04
  before any detailed reassessment or residual-risk decision.

### Implementation and evidence applicability

This informed review compares portable code and verification inputs from
`836260e` to `be82868`. The bound requirement and architecture files have
unchanged bodies. Retain the scenario IDs and exclusions for this scope. Reuse of a
detailed finding still depends on its own input manifest, operating context
and the affected consumer. The existing action records own the decisions.

| Affected path and premise | Reuse decision and remaining check |
|---|---|
| R-ORIGIN-REBASE, navigation correction and magnetic heading reset | Each finite-only symmetry check follows validation of the same covariance with zero tolerance. Retain invalid-input and failure-preservation scenarios. Revisit if validation moves or storage aliases change. The adjacent positive, zero and negative pivot controls in `TC-F-SOLVE-CONDITIONING` do not bound roundoff or guarantee PSD. [FMEA-A02](../fmea/actions.md#fmea-a02) and [FMEA-A06](../fmea/actions.md#fmea-a06) remain open. |
| R-BARO-GROUND-EFFECT and R-HEIGHT-AIDING | Admission enforces strictly increasing selection times. Scanning stops at the first future event. Only due entries can expire or be superseded. Keep the strict age boundary, overflow, future-event retention and source-reset cases. Revisit the ordering premise for any new producer. [FMEA-A05](../fmea/actions.md#fmea-a05) and [FMEA-A10](../fmea/actions.md#fmea-a10) retain timing and physical-response obligations. |
| Position, velocity, heading and consumer resets | Local normal displacement in `TC-F-GEO-NED-GEOMETRY` checks the Down sign. The [PX4 witnesses](../../../tests/integration/px4/design-cases.tsv) distinguish deployment, output, reset and scheduler checks. A selector cannot establish that a receiver consumed an update exactly once in every phase. Keep the frame, restart and freshness paths under [FHA-A05](../fha/actions.md#fha-a05), [FMEA-A11](../fmea/actions.md#fmea-a11) and [FTA-A03](../fta/actions.md#fta-a03). |
| Service loss and recovery | A GNSS reset can share a sample with a correction. Neither event alone demonstrates stable service. Trace first valid output, repeated loss and accuracy through the end separately. Preserve the demand and exposure questions in [FHA-A01](../fha/actions.md#fha-a01) and [FTA-A01](../fta/actions.md#fta-a01). Synthetic regression limits cannot determine vehicle severity. |
| Shared review inputs | The function map, test registry and retained selections can all inherit an incorrect requirement allocation. Verify the original request, observed profile and independent oracle. Reconcile changes to the evaluator before reusing a baseline. Keep missing proof layers and common input errors under [FMEA-A14](../fmea/actions.md#fmea-a14) and [FTA-A04](../fta/actions.md#fta-a04). |

These dispositions retain the scoped clipping resolution in
[FMEA-A01](../fmea/actions.md#fmea-a01). They grant no additional mitigation
credit and do not refresh historical assessment fingerprints.

### Reuse of verification evidence

The informed comparison from `be82868` to `2057aaf` includes known test
outcomes. Requirements, architecture, production code and configuration
trees are unchanged. Retain the scenario identities and detailed assessments
at their original scope. Apply these restrictions to new evidence.

- **Gravity and recovery.** A turn can pass the force magnitude check while
  lateral acceleration changes the inferred tilt. Even a correct delayed
  position reset can leave a current output error. For [FHA-A03](../fha/actions.md#fha-a03)
  use the [turn comparison](../../../tests/benchmark/turns.py) with separate
  reset and publication epochs. Preserve intervals where only one estimator
  offers service. Older common-epoch scores cannot cover those intervals.
- **Partial service.** Check compass return while GNSS is still absent
  [at the consumer](../../../tests/integration/px4/ModuleTest.cpp). Simultaneous
  recovery cannot isolate false horizontal validity under
  [FHA-A02](../fha/actions.md#fha-a02). A stationary update is no independent fix.
- **Calibration.** [S-02](../../../tests/system/px4/README.md) needs the bias
  stream matched by source and epoch. Status alone cannot establish delivery.
  Trace candidate retention and persistence separately under
  [FHA-A07](../fha/actions.md#fha-a07) and [FMEA-A08](../fmea/actions.md#fmea-a08).
- **Shared evidence.** A stronger evaluator, host scheduling probe or
  isolated arithmetic proof does not qualify prior recordings, hardware
  deadlines or independence of inputs. Keep [FTA-A04](../fta/actions.md#fta-a04)
  open when test, model and implementation inherit a shared assumption.

## Detailed FHA reconciliation

The [functional assessment](../fha/README.md) preserves the preceding informed
review as its historical baseline. Its 34 cases refine the original 21 FHA
families and add FHA-C022–C024 for vertical-speed loss, global-service loss
and coherent combined effects. Current contributor links and the FHA ledger
below include that reconciliation; requirement fingerprints and all 16 scoped
exclusions are unchanged. The assessment manifest records its own reading
scope and exposure. No additional requirement-body review, mitigation credit
or risk closure is implied by these link updates.

## Informed review under the input policy

| Field | Recorded scope |
|---|---|
| `pass_scope` | Informed update: re-examine all 21 FHA, 72 FMEA and 12 FTA candidate rows and all 16 FHA exclusions under the input policy. Contract/owner-level hypotheses only; no source-level FMEA, control-effectiveness assessment or new independent discovery. |
| `input_manifest` | The ledger retains all 144 requirement fingerprints. All were compared against the prior baseline; nine changed files, all 16 exclusion inputs and 12 affected shared/composition contracts were reread in full (37 requirements). The other 107 unchanged bodies retain their earlier inventory review, not a claimed fresh reading. The three architecture inputs and policy below were read in full. No new vehicle, sensor or target profile is assumed. |
| `exposure` | The same primary agent and development conversation had prior access to these inventories, implementation discussions and verification summaries. Full repository access was available; no isolation or organizational independence is claimed. Prior conclusions are comparison inputs, not mitigation evidence. |
| `discovery_snapshot` | No blinded discovery was performed. The pre-review candidate files, exclusions and input hashes are retrievable in Git at the Source HEAD above under this directory. That snapshot is the informed comparison baseline, not a reconstructed independent first pass. |
| `reconciliation` | Retain every candidate ID and scoped exclusion. Expand seven existing FMEA families, clarify one FHA condition and two FTA scopes, and propagate their reviewed contributor links through the ledger. No candidate is merged, retired or closed; no risk or mitigation credit is assigned. |

The original inventory read the 144 requirement bodies at its recorded baseline
(`52705c3070fa214ffcacc63bd7673da73ef3c1e5` plus recorded dirty inputs).
This pass reviews the existing candidates and changes; it does not repeat that
whole-requirement discovery or claim complete clause/physical coverage. The
source/configuration diff since that baseline contains no changes to production
`include/`, integrations, examples, Kconfig or build settings; new mathematical
proofs and documentation do not establish sensor premises or consumer behavior.
Pending verifier edits and untracked research drafts are not new safety evidence.

### Input-change disposition

The nine changed requirements add proof-scope descriptions and repaired document
links, without changing the analyzed behavioral obligations. Their complete
current bodies were reviewed before refreshing the hashes below:

- `E-BIAS-RESET`, `R-PX4-SENSOR-POSITIONS`, `F-SOLVE`, `F-SCALAR`;
- `R-BAROMETRIC-ALTITUDE`, `R-HEIGHT-AIDING`, `R-HEIGHT-DATUM`;
- `R-NAV-OUTPUT`, `R-ORIGIN-REBASE`.

Exact-real bias, Cholesky, scalar, height, lever-arm and rebase results receive
no credit for IEEE execution, physical accuracy, source timing, failure handling
or consumer response. Their related failure candidates remain open.

The informed analysis also reread pending versions of `R-INS-SESSION` and `SW-NAV`.
Before publication, their differences from Source HEAD were reviewed: they add
conditional Draft extension/acceptance links, reorder existing allocations and
revise proof-binding commentary. They do not change the focal binary64/direct
session behavior or any failure disposition. The ledger therefore binds the
committed versions, keeping the observed draft fingerprints for exposure only.
This does not approve or commit the pending extensions.

| Observed draft | SHA-256 | Published binding |
|---|---|---|
| R-INS-SESSION | ac27cc67eab254479109262c69083de070dc6ff8d6f184281664648de032e464 | Source HEAD; canonical requirement row below. |
| SW-NAV | b02ae897fd4ba88b6540884dd358f7babe2c15038e32c506d93676d1c94aa4cb | Source HEAD; canonical requirement row below. |

Besides the changed files and the 16 ledger exclusions, the reread dependencies
were `C-INPUT-DOMAIN`, `C-FAILURE`, `C-NUMERICAL-ACCEPTANCE`, `SW-GRAVITY`,
`R-BARO-GROUND-EFFECT`, `R-PX4-BARO-GROUND-EFFECT`, `R-INS-CONTINUITY`, `PX4-LIFE`,
`R-SENSOR-INPUT`, `R-INS-DIAGNOSTICS`, `R-INS-SESSION` and `SW-NAV`.
The clipping parent/child ambiguity and implementation-status drift in G-08
remain unresolved; this review does not choose new requirements to close them.

### Candidate reconciliation

| Candidate / view | Disposition and reason |
|---|---|
| FMEA-C003 | Include finite underflow permitted by the scalar contract; exact-real positivity or a finite check does not establish caller accuracy. |
| FMEA-C006 | Include rounded failure on exact-SPD input and wrong finite gains affecting coupled attitude/navigation. Retain conditioning and residual premises. |
| FMEA-C036; FHA-C001; FTA-C005 | Include required service loss after correct protective withdrawal, separately from false trips and failed containment. A fault latch is not a vehicle fallback. |
| FMEA-C050 | Include physical model mismatch and allowed reference-pressure changes without assuming that bias/recovery cancels their effect. |
| FMEA-C054 | Replace the overbroad unknown-context failure wording with default-provenance, event-renewal and raw/applied-residual failures. The scoped PX4 default is permitted behavior, not automatically a defect. Retain adverse height/confidence effects even if the hold/deadzone operates as specified. |
| FMEA-C060 | Include false fault reporting and the resulting potential withdrawal of healthy aiding/service, alongside false healthy reports. Consumer behavior remains an open input. |
| FMEA-C072; FTA-C010 | Include shared specification/oracle errors, prior-answer-led reviews and omitted adverse evidence even when source/profile match. |
| Other candidate substance | Retain after review of failure, effect, scope and dependencies; no safe/proven/closed disposition is inferred. Contributor-only edits follow the causal associations above. |
| All 16 FHA exclusions | Retain as host replay or acceptance-process scope, not as safe functions. All remain represented in FMEA and FTA-C010. Runtime or geographic use of shared code stays covered by its separate owning contracts. |

All 105 candidates of that pass remained open. The detailed FHA reconciliation expanded the inventory to 108. The cross-check retains common-clock,
shared-sensor/model/P, source/frame history, regularization/recovery, publication,
resource and configuration paths. Coverage accounting is not causal completeness.
G-01 through G-09 remain open; source/consumer and physical/target review is still
required before detailed analysis or any mitigation/acceptance conclusion.

## Supplemental inputs

Architecture and procedure fingerprints for the current inventory:

| Input | SHA-256 |
|---|---|
| [overview.md](../../spec/architecture/overview.md) | db589e07cd4fc42a016cb1461313778225c87b422673f15a230d987eb0070ff2 |
| [navigation-runtime.md](../../spec/architecture/navigation-runtime.md) | 9971e3e963e8cf572b4fdb19ec463d72426ef00e0033701ce91787002a2f77a7 |
| [px4-module.md](../../spec/architecture/px4-module.md) | 12a93f833657687d8b4b6106c1e8d0a67d6288428b2ab23762603705f36b0b36 |
| [safety-input-policy.md](../safety-input-policy.md) | 8de2c5d0a652f3e986dce0947e655a741334c8ef5562d7dae4ed37cd7be4ec01 |

## Requirement disposition

| Requirement | SHA-256 | FHA | FMEA | FTA |
|---|---|---|---|---|
| [C-CPP-SUBSET](../../spec/requirements/common/cpp-subset.md) | 7f6f5d46181473ead0b7611b19869272415c3ea876c2c0ad8edf579ee1963e6c | [FHA-C001](fha.md#fha-c001), [FHA-C002](fha.md#fha-c002), [FHA-C010](fha.md#fha-c010), [FHA-C012](fha.md#fha-c012), [FHA-C015](fha.md#fha-c015) | [FMEA-C002](fmea.md#fmea-c002), [FMEA-C024](fmea.md#fmea-c024), [FMEA-C065](fmea.md#fmea-c065) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C008](fta.md#fta-c008), [FTA-C009](fta.md#fta-c009) |
| [C-FAILURE](../../spec/requirements/common/failure.md) | ce2e111bec690a4e5918824386d0565815ccdd8bd7a8ff6fb045842730706a7a | [FHA-C018](fha.md#fha-c018) | [FMEA-C007](fmea.md#fmea-c007) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007) |
| [C-INPUT-DOMAIN](../../spec/requirements/common/input-domain.md) | a8da74da74b8e9b687cac01b86ce9632e56c919dbbb8ca226600d4b6e8664126 | [FHA-C001](fha.md#fha-c001), [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006), [FHA-C012](fha.md#fha-c012), [FHA-C024](fha.md#fha-c024) | [FMEA-C001](fmea.md#fmea-c001), [FMEA-C006](fmea.md#fmea-c006) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [C-LAYER-BOUNDARY](../../spec/requirements/common/layer-boundaries.md) | 3210a3d6110c7e0f18f367cf14335c29bb678f0fd71c46eb8bcf5f6d9ea793fa | [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006), [FHA-C015](fha.md#fha-c015), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C001](fmea.md#fmea-c001), [FMEA-C064](fmea.md#fmea-c064) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C009](fta.md#fta-c009) |
| [C-NUMERICAL-ACCEPTANCE](../../spec/requirements/common/numerical-acceptance.md) | 829cd2f039d56ddd93fdc178cff240ee57b28a499f566efb2ef33150a2c0c413 | [FHA-C012](fha.md#fha-c012) | [FMEA-C015](fmea.md#fmea-c015), [FMEA-C072](fmea.md#fmea-c072) | [FTA-C008](fta.md#fta-c008), [FTA-C010](fta.md#fta-c010) |
| [C-NUMERICAL-PROFILE](../../spec/requirements/common/numerical-profile.md) | be3b6c295a32061f4c49dae3a117ece85e4bebdf6ad1ce1dacf93c44a9f35270 | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C003](fmea.md#fmea-c003) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [E-PRED-AGGREGATE](../../spec/requirements/core/aggregate-prediction.md) | 8fce55c447058b206098c494880baa41b6ec05bc6735af2aac333f29213f4b5a | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C010](fmea.md#fmea-c010) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [E-PRED-ATTITUDE](../../spec/requirements/core/attitude-prediction.md) | 887e5610b7589095601f8e285598a951a65730907d69a3e42a6dd3950ecf4528 | [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006) | [FMEA-C008](fmea.md#fmea-c008) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003) |
| [E-BIAS-RESET](../../spec/requirements/core/bias-reset.md) | f8c38d5a702665e5181d1b2bbd7daa5fbf4fc3018052aec0ed0eb2407ff431ed | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C037](fmea.md#fmea-c037) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [E-BIAS-UPDATE](../../spec/requirements/core/bias-update.md) | d38d729d9ad8c3fb938ec40a59c7bf65a89c6a1cf5f8fd7cf806774ed0fd6716 | [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006), [FHA-C012](fha.md#fha-c012) | [FMEA-C011](fmea.md#fmea-c011), [FMEA-C039](fmea.md#fmea-c039) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C008](fta.md#fta-c008) |
| [E-STEP](../../spec/requirements/core/composed-steps.md) | 80d897a10fa4113ed0fb12fce9fad0d889551d95cb7fab50abed3c4f3761b51f | [FHA-C018](fha.md#fha-c018) | [FMEA-C007](fmea.md#fmea-c007) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007) |
| [E-STEP-CORRECT](../../spec/requirements/core/correction-step.md) | 9ffaf645b0b2a68e6b4c4a4ab4a1206ab2331d223104ed7de0b4c9806d968e89 | [FHA-C018](fha.md#fha-c018) | [FMEA-C007](fmea.md#fmea-c007) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007) |
| [E-CORRECT](../../spec/requirements/core/correction.md) | c13ee8afaa2d563aedc27327aaa8d652d5abadfd81fd20996769ec52fbadff15 | [FHA-C006](fha.md#fha-c006), [FHA-C012](fha.md#fha-c012) | [FMEA-C011](fmea.md#fmea-c011), [FMEA-C015](fmea.md#fmea-c015) | [FTA-C003](fta.md#fta-c003), [FTA-C008](fta.md#fta-c008), [FTA-C010](fta.md#fta-c010) |
| [E-PCOV](../../spec/requirements/core/covariance-prediction.md) | 5788f52d2d3ac5bab3e651fc1d89c9e347dd9506116bca0159158600d10eccb3 | [FHA-C012](fha.md#fha-c012) | [FMEA-C009](fmea.md#fmea-c009), [FMEA-C015](fmea.md#fmea-c015) | [FTA-C008](fta.md#fta-c008), [FTA-C010](fta.md#fta-c010) |
| [E-RESET](../../spec/requirements/core/covariance-reset.md) | 30a43955f7e8a56b071e85fb47bd6a793ff6901f8e880607767b13d8b8dcedaa | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C012](fmea.md#fmea-c012) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [E-OBS-ACCEL](../../spec/requirements/core/gravity-observation.md) | d8f17afb0ab893613703e750843952d14c8a3a1185cf785e4462275c7cf6a07c | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C042](fmea.md#fmea-c042) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [E-STEP-INJECT-RESET](../../spec/requirements/core/injection-reset-step.md) | a421574bcedb24321df7a81b45d94fc09e2b290929c65188146d4c15fa02e209 | [FHA-C018](fha.md#fha-c018) | [FMEA-C007](fmea.md#fmea-c007) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007) |
| [E-INJECT](../../spec/requirements/core/injection.md) | 823043a584bd057ba139f1c50260a711ba502c423ce6b526f55efb6fc9e69dba | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C012](fmea.md#fmea-c012) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [E-INNOV](../../spec/requirements/core/innovation.md) | 9583bac1ecc6d0ede3cfdcd9bac57a868f2bc87d69a4b46989ff8c22c2fb8c67 | [FHA-C005](fha.md#fha-c005), [FHA-C006](fha.md#fha-c006), [FHA-C016](fha.md#fha-c016) | [FMEA-C014](fmea.md#fmea-c014) | [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [E-OBS-MAGNETIC](../../spec/requirements/core/magnetic-observation.md) | 296afbc2877fd133f291a413b49cfd31911a14333a9b97c180701f665d4133fc | [FHA-C002](fha.md#fha-c002), [FHA-C004](fha.md#fha-c004) | [FMEA-C055](fmea.md#fmea-c055) | [FTA-C001](fta.md#fta-c001), [FTA-C002](fta.md#fta-c002) |
| [E-MAG-TILT](../../spec/requirements/core/magnetic-tilt.md) | 90e5363d02dc47ba218d180d8046a9b08ab60bc58984f7cbaceca3c9c2d6178a | [FHA-C002](fha.md#fha-c002), [FHA-C004](fha.md#fha-c004) | [FMEA-C055](fmea.md#fmea-c055) | [FTA-C001](fta.md#fta-c001), [FTA-C002](fta.md#fta-c002) |
| [E-OBS](../../spec/requirements/core/observations.md) | cc5cd5d1eff99b440c4b0e7bb7cb2bf71ecf21b3a5d0fd71f78b57e72d0b27e7 | [FHA-C006](fha.md#fha-c006), [FHA-C007](fha.md#fha-c007), [FHA-C012](fha.md#fha-c012) | [FMEA-C013](fmea.md#fmea-c013) | [FTA-C003](fta.md#fta-c003), [FTA-C008](fta.md#fta-c008) |
| [E-OBS-POSITION](../../spec/requirements/core/position-observation.md) | 864dedfcf3e3d1929964ba1222588e28341da5753eea3f098cfa138340824afb | [FHA-C006](fha.md#fha-c006), [FHA-C007](fha.md#fha-c007), [FHA-C012](fha.md#fha-c012) | [FMEA-C013](fmea.md#fmea-c013) | [FTA-C003](fta.md#fta-c003), [FTA-C008](fta.md#fta-c008) |
| [E-STEP-PRED](../../spec/requirements/core/prediction-step.md) | 5ad39f626c41ec31f36d24df7abce945230bef8577e2f86a7ba3f7fc899fda36 | [FHA-C018](fha.md#fha-c018) | [FMEA-C007](fmea.md#fmea-c007) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007) |
| [E-PRED](../../spec/requirements/core/prediction.md) | 6e41125c0a36f5e1b6e20aa80e47c2f04b24cba06d4e37b16970af4ff75a8478 | [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006) | [FMEA-C008](fmea.md#fmea-c008) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003) |
| [E-NOISE](../../spec/requirements/core/process-noise.md) | 436a8997fdcbe19e297228a66ff64ca201857d3660dcff4eac61777705fa5671 | [FHA-C012](fha.md#fha-c012) | [FMEA-C009](fmea.md#fmea-c009) | [FTA-C008](fta.md#fta-c008) |
| [E-STATE](../../spec/requirements/core/state.md) | 22b163036113b0d3e5e626bcea9983a96e4af6869765592fee3ccc49658c254f | [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006), [FHA-C024](fha.md#fha-c024) | [FMEA-C001](fmea.md#fmea-c001) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003) |
| [E-PRED-INS](../../spec/requirements/core/translation-prediction.md) | 244d117071e4dd0253d1faa53b516846e277b394b37b84da9a0386f46a7c85a5 | [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006), [FHA-C008](fha.md#fha-c008) | [FMEA-C008](fmea.md#fmea-c008), [FMEA-C019](fmea.md#fmea-c019) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C004](fta.md#fta-c004) |
| [E-OBS-VELOCITY](../../spec/requirements/core/velocity-observation.md) | fb3a146e2af23eb0968f8e9e482414e2ffd85127d743256e7cca8e46e5b699ae | [FHA-C006](fha.md#fha-c006), [FHA-C007](fha.md#fha-c007), [FHA-C012](fha.md#fha-c012) | [FMEA-C013](fmea.md#fmea-c013) | [FTA-C003](fta.md#fta-c003), [FTA-C008](fta.md#fta-c008) |
| [PX4-VERIFY](../../spec/requirements/integration/px4/acceptance.md) | cfde7b2a3a30ca9e7b16b93c42318fcc0a6c0e6ac8d015a17216053e68c53141 | N/A: acceptance obligation; indirect release escape is FTA-C010, not an output function. | [FMEA-C072](fmea.md#fmea-c072) | [FTA-C010](fta.md#fta-c010) |
| [R-PX4-BARO-GROUND-EFFECT](../../spec/requirements/integration/px4/barometer-ground-effect.md) | e7e7c7a4509d6d83aa88bea8811fb0c601455781193ed40a59bec6233517bb1c | [FHA-C008](fha.md#fha-c008), [FHA-C012](fha.md#fha-c012), [FHA-C019](fha.md#fha-c019) | [FMEA-C054](fmea.md#fmea-c054) | [FTA-C004](fta.md#fta-c004), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [PX4-CONFIG](../../spec/requirements/integration/px4/configuration.md) | 0473fbfe63bd4b67047ad9967472a4ad14f45b68797b9c73c1c62388a03461af | [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C017](fha.md#fha-c017) | [FMEA-C066](fmea.md#fmea-c066) | [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008), [FTA-C010](fta.md#fta-c010), [FTA-C012](fta.md#fta-c012) |
| [R-PX4-DELAYED-FUSION](../../spec/requirements/integration/px4/delayed-fusion.md) | 275f38a0126da46ef7fef0dcf6fb4beef942a25db249cf5525ebed70e32794be | [FHA-C002](fha.md#fha-c002), [FHA-C010](fha.md#fha-c010), [FHA-C016](fha.md#fha-c016), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C025](fmea.md#fmea-c025), [FMEA-C027](fmea.md#fmea-c027), [FMEA-C028](fmea.md#fmea-c028) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C006](fta.md#fta-c006), [FTA-C008](fta.md#fta-c008) |
| [PX4-EXEC](../../spec/requirements/integration/px4/execution.md) | dccea60e2943049cfd752cc172db3c523a1a8c9048b88790911588817a0fcd5e | [FHA-C001](fha.md#fha-c001), [FHA-C015](fha.md#fha-c015), [FHA-C016](fha.md#fha-c016), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C028](fmea.md#fmea-c028), [FMEA-C065](fmea.md#fmea-c065) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C008](fta.md#fta-c008), [FTA-C009](fta.md#fta-c009) |
| [R-PX4-GNSS-QUALITY](../../spec/requirements/integration/px4/gnss-quality.md) | 279f86f4aea78e21f00b11f3d7206383b4ac605889236c556fc12571606fe27b | [FHA-C005](fha.md#fha-c005), [FHA-C006](fha.md#fha-c006) | [FMEA-C045](fmea.md#fmea-c045) | [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005) |
| [R-PX4-GRAVITY](../../spec/requirements/integration/px4/gravity-aiding.md) | e8c6c9fa612ee600e19e6a9ae581f359b12f56b8220b6b555654c7da5c42cab6 | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012), [FHA-C014](fha.md#fha-c014) | [FMEA-C042](fmea.md#fmea-c042), [FMEA-C043](fmea.md#fmea-c043) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [R-HEIGHT-FUSION](../../spec/requirements/integration/px4/height-fusion.md) | a99d061a65e560e4451e63b9b320bd842e36976da0ad8d3db6d0e2c09268c9b0 | [FHA-C008](fha.md#fha-c008), [FHA-C009](fha.md#fha-c009), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C018](fha.md#fha-c018), [FHA-C019](fha.md#fha-c019), [FHA-C022](fha.md#fha-c022), [FHA-C024](fha.md#fha-c024) | [FMEA-C052](fmea.md#fmea-c052), [FMEA-C053](fmea.md#fmea-c053) | [FTA-C004](fta.md#fta-c004), [FTA-C005](fta.md#fta-c005), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-PX4-IMU-BIAS](../../spec/requirements/integration/px4/imu-bias.md) | b5c8699126b170c5ea1adf1dc9804893d75eb03c672099bb3b9a7c19b442fa09 | [FHA-C002](fha.md#fha-c002), [FHA-C008](fha.md#fha-c008), [FHA-C009](fha.md#fha-c009), [FHA-C012](fha.md#fha-c012), [FHA-C020](fha.md#fha-c020) | [FMEA-C037](fmea.md#fmea-c037), [FMEA-C039](fmea.md#fmea-c039), [FMEA-C040](fmea.md#fmea-c040), [FMEA-C041](fmea.md#fmea-c041) | [FTA-C001](fta.md#fta-c001), [FTA-C004](fta.md#fta-c004), [FTA-C008](fta.md#fta-c008), [FTA-C011](fta.md#fta-c011) |
| [R-PX4-IMU-HISTORY](../../spec/requirements/integration/px4/imu-history.md) | 982fbb4a53a3bb0b3dfd337d8ef325ea313bbf61c082c7bcf6644ca6a18a5ee3 | [FHA-C002](fha.md#fha-c002), [FHA-C010](fha.md#fha-c010) | [FMEA-C025](fmea.md#fmea-c025) | [FTA-C001](fta.md#fta-c001), [FTA-C006](fta.md#fta-c006) |
| [PX4-LIFE](../../spec/requirements/integration/px4/lifecycle.md) | fad5afa2a0fa0bb2abf463747187005150bf09e657a56e72dd97ca06afeafb8b | [FHA-C001](fha.md#fha-c001), [FHA-C010](fha.md#fha-c010), [FHA-C011](fha.md#fha-c011), [FHA-C014](fha.md#fha-c014), [FHA-C015](fha.md#fha-c015), [FHA-C016](fha.md#fha-c016), [FHA-C017](fha.md#fha-c017), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C031](fmea.md#fmea-c031), [FMEA-C036](fmea.md#fmea-c036), [FMEA-C063](fmea.md#fmea-c063), [FMEA-C064](fmea.md#fmea-c064) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C007](fta.md#fta-c007), [FTA-C009](fta.md#fta-c009), [FTA-C012](fta.md#fta-c012) |
| [R-PX4-MAGNETIC-AIDING](../../spec/requirements/integration/px4/magnetic-aiding.md) | 933d6dc78517ccd14ac481fd740032cc8c6c7f9b96a87365555ef8c26687439a | [FHA-C002](fha.md#fha-c002), [FHA-C003](fha.md#fha-c003), [FHA-C004](fha.md#fha-c004), [FHA-C011](fha.md#fha-c011) | [FMEA-C058](fmea.md#fmea-c058), [FMEA-C059](fmea.md#fmea-c059) | [FTA-C001](fta.md#fta-c001), [FTA-C002](fta.md#fta-c002), [FTA-C005](fta.md#fta-c005), [FTA-C007](fta.md#fta-c007) |
| [R-PX4-MAGNETIC-MODEL](../../spec/requirements/integration/px4/magnetic-model.md) | 69a6e02f35e2e9fc2725ca47ee63efdeccfc1083e1842d00de1e42938aeaec4b | [FHA-C004](fha.md#fha-c004), [FHA-C011](fha.md#fha-c011) | [FMEA-C057](fmea.md#fmea-c057) | [FTA-C002](fta.md#fta-c002), [FTA-C007](fta.md#fta-c007) |
| [R-PX4-OBSERVATION-HISTORY](../../spec/requirements/integration/px4/observation-history.md) | cdfb7e15a263b28aa679e201431ac3fc50f0bb141b42ea58cc22edff7960b36f | [FHA-C007](fha.md#fha-c007), [FHA-C010](fha.md#fha-c010), [FHA-C013](fha.md#fha-c013) | [FMEA-C026](fmea.md#fmea-c026) | [FTA-C006](fta.md#fta-c006), [FTA-C012](fta.md#fta-c012) |
| [R-PX4-ORIGIN-REBASE](../../spec/requirements/integration/px4/origin-rebasing.md) | ff201e4ca3e2a9a97bed36991bd92cb98dd1ebc4999503e6662e8d5b45d36c45 | [FHA-C006](fha.md#fha-c006), [FHA-C008](fha.md#fha-c008), [FHA-C011](fha.md#fha-c011) | [FMEA-C018](fmea.md#fmea-c018), [FMEA-C019](fmea.md#fmea-c019) | [FTA-C003](fta.md#fta-c003), [FTA-C004](fta.md#fta-c004), [FTA-C007](fta.md#fta-c007) |
| [R-PX4-FRAME-OUTPUT](../../spec/requirements/integration/px4/output-frames.md) | a4697c60716313feb74dc44ce8afb90dc98abf64815253edad54ee7f1ca9cfb8 | [FHA-C007](fha.md#fha-c007), [FHA-C008](fha.md#fha-c008), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C021](fha.md#fha-c021), [FHA-C022](fha.md#fha-c022), [FHA-C023](fha.md#fha-c023), [FHA-C024](fha.md#fha-c024) | [FMEA-C022](fmea.md#fmea-c022), [FMEA-C061](fmea.md#fmea-c061) | [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-PX4-OUTPUT-PREDICTOR](../../spec/requirements/integration/px4/output-predictor.md) | a47a64dfd9effcd02b0d749c6d43f5b34922a071bc28e7e3bf20a1bceab675b0 | [FHA-C002](fha.md#fha-c002), [FHA-C010](fha.md#fha-c010), [FHA-C011](fha.md#fha-c011), [FHA-C018](fha.md#fha-c018) | [FMEA-C029](fmea.md#fmea-c029), [FMEA-C030](fmea.md#fmea-c030), [FMEA-C038](fmea.md#fmea-c038) | [FTA-C001](fta.md#fta-c001), [FTA-C006](fta.md#fta-c006), [FTA-C007](fta.md#fta-c007) |
| [PX4-OWN](../../spec/requirements/integration/px4/ownership.md) | 14394ce50b2db11874192144cb8fd975565b8da10a75e051b3fc0f00be804222 | [FHA-C015](fha.md#fha-c015), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C064](fmea.md#fmea-c064) | [FTA-C001](fta.md#fta-c001), [FTA-C009](fta.md#fta-c009) |
| [PX4-OUT](../../spec/requirements/integration/px4/publication.md) | 24fa6c7481713a4154ee79085e5b1ad47536f76b77ca8dc50f86af6578524735 | [FHA-C001](fha.md#fha-c001), [FHA-C007](fha.md#fha-c007), [FHA-C008](fha.md#fha-c008), [FHA-C010](fha.md#fha-c010), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C016](fha.md#fha-c016), [FHA-C017](fha.md#fha-c017), [FHA-C022](fha.md#fha-c022), [FHA-C023](fha.md#fha-c023), [FHA-C024](fha.md#fha-c024) | [FMEA-C061](fmea.md#fmea-c061), [FMEA-C062](fmea.md#fmea-c062), [FMEA-C063](fmea.md#fmea-c063) | [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [PX4-RT](../../spec/requirements/integration/px4/real-time.md) | 0be6a628d1d4a3d48012bb183937cc03a8e619ccb9a8e60365c51118412c42a7 | [FHA-C001](fha.md#fha-c001), [FHA-C015](fha.md#fha-c015) | [FMEA-C065](fmea.md#fmea-c065) | [FTA-C005](fta.md#fta-c005), [FTA-C009](fta.md#fta-c009) |
| [R-PX4-SENSOR-POSITIONS](../../spec/requirements/integration/px4/sensor-positions.md) | 7038ed99c0f92b6003715720d9a39bafeda4cbe59f07e072a29c969e9ca7c451 | [FHA-C007](fha.md#fha-c007), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012) | [FMEA-C021](fmea.md#fmea-c021) | [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007) |
| [R-PX4-STATUS](../../spec/requirements/integration/px4/status.md) | 5a9ad60ce23bcb2c41d226c44c765470a56ff35c71f15bbec50cc9fdef96de2f | [FHA-C007](fha.md#fha-c007), [FHA-C008](fha.md#fha-c008), [FHA-C010](fha.md#fha-c010), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C014](fha.md#fha-c014), [FHA-C016](fha.md#fha-c016), [FHA-C022](fha.md#fha-c022), [FHA-C023](fha.md#fha-c023), [FHA-C024](fha.md#fha-c024) | [FMEA-C034](fmea.md#fmea-c034), [FMEA-C060](fmea.md#fmea-c060), [FMEA-C061](fmea.md#fmea-c061), [FMEA-C062](fmea.md#fmea-c062) | [FTA-C005](fta.md#fta-c005), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [PX4-TIME](../../spec/requirements/integration/px4/timestamps.md) | 79fc1d4f9d8be13b490e97b1335a5541edf687f9a4c148d2989e62422cea8f0d | [FHA-C001](fha.md#fha-c001), [FHA-C010](fha.md#fha-c010), [FHA-C016](fha.md#fha-c016), [FHA-C017](fha.md#fha-c017), [FHA-C024](fha.md#fha-c024) | [FMEA-C023](fmea.md#fmea-c023), [FMEA-C063](fmea.md#fmea-c063) | [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006) |
| [R-REPLAY-GEODESY](../../spec/requirements/integration/replay/geodesy.md) | 1232ace8c4067a43d5b25342830cbf9689703fb1d870a4a7d4ecc5aea89cdde5 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C071](fmea.md#fmea-c071) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-GNSS-GATING](../../spec/requirements/integration/replay/gnss-gating.md) | ae049b62508a0c9e6aaade95a8ffa97014b01c03d29bcb6f00819de3d63fd5c4 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C069](fmea.md#fmea-c069) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-GNSS-LIFECYCLE](../../spec/requirements/integration/replay/gnss-lifecycle.md) | acff59476baba3d608fbcfb9adcea2f41f84aa9dc05fb29b9b826bee7ed7fcd6 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C069](fmea.md#fmea-c069) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-GNSS-QUALITY](../../spec/requirements/integration/replay/gnss-quality.md) | 40ae4e621013cc2595482f82c39bf38aa16d79002042282171d6c4f6a640c9e5 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C069](fmea.md#fmea-c069) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-GRAVITY-CONDITIONS](../../spec/requirements/integration/replay/gravity-conditions.md) | c9500ebe38b8996cad5bd7e48c0cde766c26451dbcd34e9d42f13c089f2f243a | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C068](fmea.md#fmea-c068) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-GRAVITY-SAMPLING](../../spec/requirements/integration/replay/gravity-sampling.md) | 4ce42d3acd2c2126f39367aab311ff23f705e8c972df814739487a1f9a80b8da | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C070](fmea.md#fmea-c070) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-BIAS](../../spec/requirements/integration/replay/imu-bias.md) | d0a07299e57fab1f1dbd8d4452c03f09af0470cd103f8ddd0200236d4da03aa5 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C068](fmea.md#fmea-c068) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-KITTI](../../spec/requirements/integration/replay/kitti-session.md) | bad0ffd1f997f5699f26ce4a5e9ae214961506cd3e395f1cfc4455911361d190 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C071](fmea.md#fmea-c071) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-MAGNETIC-FIELD](../../spec/requirements/integration/replay/magnetic-field.md) | 59bbf53c216a1b421d220cb4835413b82d6489558f294ad4322e94ce04ead053 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C070](fmea.md#fmea-c070) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-MAGNETIC-LIFECYCLE](../../spec/requirements/integration/replay/magnetic-lifecycle.md) | 7189d6659277e1dcc767eca0106fd6438ab26d9ce8d2878a38cca119a411c02b | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C070](fmea.md#fmea-c070) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-MAGNETIC-MODEL](../../spec/requirements/integration/replay/magnetic-model.md) | 61edb6a2bcfca14fe50ffe2d61b49228a6fb29658b3c1cdab1a2e1d79df22909 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C070](fmea.md#fmea-c070) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-MAGNETIC-OBSERVATION](../../spec/requirements/integration/replay/magnetic-observation.md) | 3fa4a869f13962c0946e4f984cec0fbafff7230bf3de8db657dae607a2f4860f | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C070](fmea.md#fmea-c070) | [FTA-C010](fta.md#fta-c010) |
| [R-REPLAY-SESSION](../../spec/requirements/integration/replay/session.md) | 5596bc12000e218985b0f8e85d61baa67b20152a7d6e21ef7f290f514ac7f97b | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C068](fmea.md#fmea-c068) | [FTA-C010](fta.md#fta-c010) |
| [F-GEO-ECEF](../../spec/requirements/math/geodesy/geodetic-ecef.md) | e53f234082420a5d2e890cb4acbaa3d2686410fbb83e8eb011bcb49a450beb94 | [FHA-C021](fha.md#fha-c021), [FHA-C023](fha.md#fha-c023) | [FMEA-C016](fmea.md#fmea-c016) | [FTA-C003](fta.md#fta-c003) |
| [F-GEO-NED](../../spec/requirements/math/geodesy/local-ned.md) | e488b67c60153eb8fa14d278288700e5adebc09b352e3dab41a00acf4acb3297 | [FHA-C006](fha.md#fha-c006), [FHA-C007](fha.md#fha-c007), [FHA-C012](fha.md#fha-c012) | [FMEA-C017](fmea.md#fmea-c017) | [FTA-C003](fta.md#fta-c003), [FTA-C008](fta.md#fta-c008) |
| [F-LINALG](../../spec/requirements/math/linalg/operations.md) | e9c2a67031127f24761c1e45f6fb8bf0122a78ab8f505ff7dc890156f916586f | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C002](fmea.md#fmea-c002) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [F-SOLVE](../../spec/requirements/math/linalg/spd-solve.md) | 4667ac0ea24506f36d78eb0b3911eb5515ea986c161ac0b695083e4fe34aafd7 | [FHA-C001](fha.md#fha-c001), [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006), [FHA-C012](fha.md#fha-c012) | [FMEA-C006](fmea.md#fmea-c006) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [Q-ROT-COMPOSE](../../spec/requirements/math/quaternion/composition.md) | 3134dce591efdf5923670a7010d8cba5f88578765f6682c039e75db1af0fa180 | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011) | [FMEA-C004](fmea.md#fmea-c004) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007) |
| [Q-IDENTITY](../../spec/requirements/math/quaternion/identity.md) | bbc2674ca26834ef19f3c5e2c462c3c66484d214d04a4bc318255388f3f8fa3f | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011) | [FMEA-C004](fmea.md#fmea-c004) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007) |
| [Q-INVERSE](../../spec/requirements/math/quaternion/inverse.md) | 747866fe66ef22a65a51ca9c364a2bf6c6edc01eee35545ee858cc396643e520 | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011) | [FMEA-C004](fmea.md#fmea-c004) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007) |
| [Q-MUL](../../spec/requirements/math/quaternion/multiplication.md) | 13a644e476ab184204c3f6ea9b0c73f794edaa0a446a526039651295ead4561d | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011) | [FMEA-C004](fmea.md#fmea-c004) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007) |
| [Q-NORMALIZE](../../spec/requirements/math/quaternion/normalization.md) | bd3a9c38176b60c083af6bb063df9e02bcc45785a27469a13f914277a02a3038 | [FHA-C002](fha.md#fha-c002) | [FMEA-C005](fmea.md#fmea-c005) | [FTA-C001](fta.md#fta-c001) |
| [Q-ROTATE](../../spec/requirements/math/quaternion/rotation-action.md) | 182daf30865af05a94dd2e3543f263e0c3bf416bb9bad624bc01f68e1288fdbc | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011) | [FMEA-C004](fmea.md#fmea-c004) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007) |
| [Q-ROT-MATRIX](../../spec/requirements/math/quaternion/rotation-matrix.md) | ebf43c04ca600624f6b58647ccab5ee1f449a1112dd69abc069944804e3964ce | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011) | [FMEA-C004](fmea.md#fmea-c004) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007) |
| [Q-SIGN](../../spec/requirements/math/quaternion/sign-equivalence.md) | cfe9644ba06673027b6ae12b7ccfa6865c4f4e33dddcc8c61949e34be982646f | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011) | [FMEA-C004](fmea.md#fmea-c004) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007) |
| [F-SCALAR](../../spec/requirements/math/scalar/operations.md) | fcae685a014e4f594ed4c2d07768fc369b475be4fdb88275767afc0a8bb0b33d | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C003](fmea.md#fmea-c003) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [SO3-EXP](../../spec/requirements/math/so3/exp.md) | 82243a08fe300f90897c3e3a06a63fd89c27e71628414caddc50323a98858a4f | [FHA-C002](fha.md#fha-c002) | [FMEA-C005](fmea.md#fmea-c005) | [FTA-C001](fta.md#fta-c001) |
| [SO3-HAT](../../spec/requirements/math/so3/hat.md) | 0173f3ddbb7c3101081bc3f8e1259ae05bf58c583fca355b18e9129fceac289f | [FHA-C002](fha.md#fha-c002) | [FMEA-C005](fmea.md#fmea-c005) | [FTA-C001](fta.md#fta-c001) |
| [SO3-LOG](../../spec/requirements/math/so3/log.md) | 6d2bcb6930501315f0038e2d69e0fc273be3ae539b0777b2cd4465604cbcb640 | [FHA-C002](fha.md#fha-c002) | [FMEA-C005](fmea.md#fmea-c005) | [FTA-C001](fta.md#fta-c001) |
| [F-JR](../../spec/requirements/math/so3/right-jacobian.md) | 76584dbcccabe50fee6c3e8128f2c55bb545c51d7f39b8a9b3e9f7727d55efde | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C012](fmea.md#fmea-c012) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [SO3-SMALL-ANGLE](../../spec/requirements/math/so3/small-angle.md) | 95f5c30a56747c2733fbd7c1ccd6f5eaa57ef21ad0f82de097b0d3ee7b8d5f59 | [FHA-C002](fha.md#fha-c002) | [FMEA-C005](fmea.md#fmea-c005) | [FTA-C001](fta.md#fta-c001) |
| [R-BARO-GROUND-EFFECT](../../spec/requirements/runtime/barometer-ground-effect.md) | 999049c7e8bdaa104dc6f58d5984b76e5798e0e37cd4a77c7bfb71d11072ff22 | [FHA-C008](fha.md#fha-c008), [FHA-C012](fha.md#fha-c012), [FHA-C019](fha.md#fha-c019) | [FMEA-C054](fmea.md#fmea-c054) | [FTA-C004](fta.md#fta-c004), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [R-BAROMETRIC-ALTITUDE](../../spec/requirements/runtime/barometric-altitude.md) | b64ba227c660959bb2e01a955714a7fdd21302ece5f4c6e184479a4155ecd3a7 | [FHA-C008](fha.md#fha-c008) | [FMEA-C050](fmea.md#fmea-c050) | [FTA-C004](fta.md#fta-c004) |
| [R-INS-DIAGNOSTICS](../../spec/requirements/runtime/diagnostics.md) | 8139b28ca1f67a5636dd1044eb644a5b10fd67fe5c8482b519a1a59aa254f823 | [FHA-C013](fha.md#fha-c013), [FHA-C016](fha.md#fha-c016), [FHA-C024](fha.md#fha-c024) | [FMEA-C060](fmea.md#fmea-c060) | [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [R-FRAME-OBSERVATIONS](../../spec/requirements/runtime/frame-observations.md) | 323fd4273100a87dfde6acd28e0fdff6a50ae37ae804b32c7b7970550bb3c2ec | [FHA-C006](fha.md#fha-c006), [FHA-C007](fha.md#fha-c007), [FHA-C008](fha.md#fha-c008), [FHA-C012](fha.md#fha-c012) | [FMEA-C017](fmea.md#fmea-c017), [FMEA-C050](fmea.md#fmea-c050) | [FTA-C003](fta.md#fta-c003), [FTA-C004](fta.md#fta-c004), [FTA-C008](fta.md#fta-c008) |
| [R-GNSS-CONTROL](../../spec/requirements/runtime/gnss/control.md) | f6abece48ad844bf4721c6dea6527d519efc27a3fc415f1f11d3e7cbc1c68db0 | [FHA-C005](fha.md#fha-c005), [FHA-C006](fha.md#fha-c006), [FHA-C008](fha.md#fha-c008), [FHA-C011](fha.md#fha-c011), [FHA-C016](fha.md#fha-c016), [FHA-C021](fha.md#fha-c021), [FHA-C023](fha.md#fha-c023) | [FMEA-C020](fmea.md#fmea-c020), [FMEA-C045](fmea.md#fmea-c045), [FMEA-C046](fmea.md#fmea-c046), [FMEA-C047](fmea.md#fmea-c047), [FMEA-C051](fmea.md#fmea-c051) | [FTA-C003](fta.md#fta-c003), [FTA-C004](fta.md#fta-c004), [FTA-C005](fta.md#fta-c005), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-GNSS-FUSION](../../spec/requirements/runtime/gnss/lifecycle.md) | c61415bf33ba7a8cf7da62b3b58abd7487b4c3e8195ea0889bebe1b30ffca066 | [FHA-C005](fha.md#fha-c005), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C016](fha.md#fha-c016) | [FMEA-C046](fmea.md#fmea-c046), [FMEA-C048](fmea.md#fmea-c048) | [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-GNSS-QUALITY](../../spec/requirements/runtime/gnss/quality.md) | 12dc74632816a8e4e2d9818de0f98b4bda718a2f800441e3cb2b4b09e2d7350d | [FHA-C005](fha.md#fha-c005), [FHA-C006](fha.md#fha-c006) | [FMEA-C045](fmea.md#fmea-c045) | [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005) |
| [R-GNSS-RESET](../../spec/requirements/runtime/gnss/reset.md) | 2e4724fea00407b3e63629b33c46cd0149b963455d446f04184418e3aa4c89b8 | [FHA-C005](fha.md#fha-c005), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012) | [FMEA-C048](fmea.md#fmea-c048) | [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-GNSS-VERTICAL-RECOVERY](../../spec/requirements/runtime/gnss/vertical-recovery.md) | 3d77f19cb36f6ca800310a38b032e65fb02f7f857aaa767b391b4c8aee1786f2 | [FHA-C008](fha.md#fha-c008), [FHA-C009](fha.md#fha-c009), [FHA-C019](fha.md#fha-c019) | [FMEA-C049](fmea.md#fmea-c049) | [FTA-C004](fta.md#fta-c004) |
| [R-ACCELEROMETER-CONDITIONS](../../spec/requirements/runtime/gravity/conditions.md) | 598c656ea5216e8092970512a8e9aa70d0212644c07d9b80df7f5c5c2cdee676 | [FHA-C002](fha.md#fha-c002), [FHA-C014](fha.md#fha-c014) | [FMEA-C043](fmea.md#fmea-c043) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005) |
| [R-ACCELEROMETER-FUSION](../../spec/requirements/runtime/gravity/fusion.md) | 8ba7bff358cb6c12e912d5eb018f4f29ded78322ce7dd3c5a642dd4ef3768d0c | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C042](fmea.md#fmea-c042) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [R-ACCELEROMETER-MAGNITUDE](../../spec/requirements/runtime/gravity/magnitude.md) | 02496d80cf7da40d0d3296901708ea924d627be2f4525bfecec4661f2c2c734e | [FHA-C002](fha.md#fha-c002), [FHA-C014](fha.md#fha-c014) | [FMEA-C043](fmea.md#fmea-c043) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005) |
| [R-ACCELEROMETER-SAMPLING](../../spec/requirements/runtime/gravity/sampling.md) | bbca0176f78bee6d7a2ac858080e674b2645a80e01d813c8fc61d7cefcef3af2 | [FHA-C002](fha.md#fha-c002), [FHA-C014](fha.md#fha-c014) | [FMEA-C043](fmea.md#fmea-c043) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005) |
| [R-HEIGHT-AIDING](../../spec/requirements/runtime/height-aiding.md) | 4d18a4f6f67b87dffa27c21046ea5cb5edb0895a0bafbeeafbd752c3d9abe4d9 | [FHA-C008](fha.md#fha-c008), [FHA-C009](fha.md#fha-c009), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C018](fha.md#fha-c018), [FHA-C019](fha.md#fha-c019), [FHA-C021](fha.md#fha-c021), [FHA-C022](fha.md#fha-c022), [FHA-C023](fha.md#fha-c023), [FHA-C024](fha.md#fha-c024) | [FMEA-C051](fmea.md#fmea-c051), [FMEA-C052](fmea.md#fmea-c052), [FMEA-C053](fmea.md#fmea-c053) | [FTA-C003](fta.md#fta-c003), [FTA-C004](fta.md#fta-c004), [FTA-C005](fta.md#fta-c005), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-HEIGHT-DATUM](../../spec/requirements/runtime/height-datum.md) | 862adc8410940b43724e5b830d5a49fe03a8701d37e859f9580fa1c605a12fe9 | [FHA-C005](fha.md#fha-c005), [FHA-C006](fha.md#fha-c006), [FHA-C008](fha.md#fha-c008), [FHA-C016](fha.md#fha-c016), [FHA-C021](fha.md#fha-c021), [FHA-C023](fha.md#fha-c023) | [FMEA-C047](fmea.md#fmea-c047), [FMEA-C051](fmea.md#fmea-c051) | [FTA-C003](fta.md#fta-c003), [FTA-C004](fta.md#fta-c004), [FTA-C008](fta.md#fta-c008) |
| [R-IMU-HISTORY](../../spec/requirements/runtime/history/imu-history.md) | 2421c56f836d5f928932cd706677a7e7f11c97ae4cd7b82b95b7affa2f4e7418 | [FHA-C002](fha.md#fha-c002), [FHA-C010](fha.md#fha-c010) | [FMEA-C025](fmea.md#fmea-c025) | [FTA-C001](fta.md#fta-c001), [FTA-C006](fta.md#fta-c006) |
| [R-OBSERVATION-HISTORY](../../spec/requirements/runtime/history/observation-history.md) | 8fdb6bb6475d876aafabc48356a700c9a68f481a0d1c9226c978c01caf2f8579 | [FHA-C007](fha.md#fha-c007), [FHA-C010](fha.md#fha-c010), [FHA-C013](fha.md#fha-c013), [FHA-C024](fha.md#fha-c024) | [FMEA-C023](fmea.md#fmea-c023), [FMEA-C026](fmea.md#fmea-c026) | [FTA-C006](fta.md#fta-c006), [FTA-C012](fta.md#fta-c012) |
| [R-IMU-ACCUMULATION](../../spec/requirements/runtime/imu/accumulation.md) | a7dbd9f1641df2c237b5ff6d45ecb4220e6ee878e6d7c37286f69e7b2958f718 | [FHA-C002](fha.md#fha-c002), [FHA-C010](fha.md#fha-c010), [FHA-C012](fha.md#fha-c012) | [FMEA-C010](fmea.md#fmea-c010), [FMEA-C027](fmea.md#fmea-c027), [FMEA-C067](fmea.md#fmea-c067) | [FTA-C001](fta.md#fta-c001), [FTA-C006](fta.md#fta-c006), [FTA-C008](fta.md#fta-c008) |
| [R-IMU-BIAS-INHIBITION](../../spec/requirements/runtime/imu/bias-inhibition.md) | 673b222e3b8146bc060cdec9caaedc884e2bb36cca9488444cd64630bc2c05a7 | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C039](fmea.md#fmea-c039) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [R-BIAS-LIMITS](../../spec/requirements/runtime/imu/bias-limits.md) | 78601d75b4dc2cc4c6c6d0f195b7fb5e7e61e4554217c006321691b702866858 | [FHA-C012](fha.md#fha-c012), [FHA-C020](fha.md#fha-c020) | [FMEA-C040](fmea.md#fmea-c040) | [FTA-C008](fta.md#fta-c008), [FTA-C011](fta.md#fta-c011) |
| [R-BIAS-PROCESS-NOISE](../../spec/requirements/runtime/imu/bias-process-noise.md) | e007b9b15ccb8b8d8a51522f0237d617d868378132bf4bdaef3c9dadfc7055e8 | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C039](fmea.md#fmea-c039) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [R-BIAS-STABILITY](../../spec/requirements/runtime/imu/bias-stability.md) | 4653cce30c8acc2b2c261207de168e68941add1941e9ca9ef0145462a3887a0f | [FHA-C012](fha.md#fha-c012), [FHA-C020](fha.md#fha-c020) | [FMEA-C040](fmea.md#fmea-c040) | [FTA-C008](fta.md#fta-c008), [FTA-C011](fta.md#fta-c011) |
| [R-IMU-PREDICTION](../../spec/requirements/runtime/imu/prediction.md) | 214bf74a8e6b19dbd18a6f6804e3390f5193485c21922d91c960a691686c358a | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C039](fmea.md#fmea-c039) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [R-IMU-PROCESS-NOISE](../../spec/requirements/runtime/imu/process-noise.md) | 4e542b4ce69141585d9dd158c3ca68802afbd2712f73ad94ab620551ed57a301 | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C039](fmea.md#fmea-c039) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [R-IMU-SOURCE](../../spec/requirements/runtime/imu/source-change.md) | 15bf51b0f65297823a4992f6a5adc64d6e3996b84d592eb65422e5160749f55a | [FHA-C002](fha.md#fha-c002), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012) | [FMEA-C037](fmea.md#fmea-c037), [FMEA-C038](fmea.md#fmea-c038) | [FTA-C001](fta.md#fta-c001), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-VERTICAL-ACCELERATION](../../spec/requirements/runtime/imu/vertical-health.md) | 1be02f75aef37cf3304811f6fd096226a65c8a8381b780b947d547bd6455b942 | [FHA-C008](fha.md#fha-c008), [FHA-C009](fha.md#fha-c009), [FHA-C019](fha.md#fha-c019) | [FMEA-C041](fmea.md#fmea-c041), [FMEA-C049](fmea.md#fmea-c049) | [FTA-C004](fta.md#fta-c004) |
| [R-INS-ATTACHMENT](../../spec/requirements/runtime/ins-attachment.md) | 01ea2ff3638e5033831b160fc03b59fd84eb17df33097a4aa4e06e5eb66340d2 | [FHA-C011](fha.md#fha-c011), [FHA-C021](fha.md#fha-c021), [FHA-C023](fha.md#fha-c023) | [FMEA-C020](fmea.md#fmea-c020) | [FTA-C003](fta.md#fta-c003), [FTA-C007](fta.md#fta-c007) |
| [R-INS-CAPABILITIES](../../spec/requirements/runtime/ins-capabilities.md) | 6143a6061b99e4c1733b9535a0f3c7d64d36d98f3a8ffc86cdcfef4f09670f98 | [FHA-C002](fha.md#fha-c002), [FHA-C005](fha.md#fha-c005), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C014](fha.md#fha-c014), [FHA-C022](fha.md#fha-c022), [FHA-C023](fha.md#fha-c023) | [FMEA-C032](fmea.md#fmea-c032), [FMEA-C034](fmea.md#fmea-c034), [FMEA-C035](fmea.md#fmea-c035) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [R-INS-CONTINUITY](../../spec/requirements/runtime/ins-continuity.md) | b697dd3974b989464e133e85bf7854a819d8d78534937fcd00cdae8e08791067 | [FHA-C001](fha.md#fha-c001), [FHA-C005](fha.md#fha-c005), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C017](fha.md#fha-c017), [FHA-C018](fha.md#fha-c018), [FHA-C022](fha.md#fha-c022) | [FMEA-C035](fmea.md#fmea-c035), [FMEA-C036](fmea.md#fmea-c036) | [FTA-C005](fta.md#fta-c005), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [R-INS-INITIAL-ATTITUDE](../../spec/requirements/runtime/ins-initial-attitude.md) | f7fb5367528e7354b165bf3ccbcb9a5139b9ce1de1525f617ae37017df5575aa | [FHA-C013](fha.md#fha-c013), [FHA-C021](fha.md#fha-c021) | [FMEA-C033](fmea.md#fmea-c033) | [FTA-C003](fta.md#fta-c003), [FTA-C012](fta.md#fta-c012) |
| [R-INS-INITIAL-NAVIGATION](../../spec/requirements/runtime/ins-initial-navigation.md) | 887f0c89140c5e82321c9adefa977b6eb55969c3e6ab3c70b990b69fd1be7ab2 | N/A: KITTI-only host prior; deployment leakage is an assurance question in FTA-C010. | [FMEA-C071](fmea.md#fmea-c071) | [FTA-C010](fta.md#fta-c010) |
| [R-INS-INITIALIZATION](../../spec/requirements/runtime/ins-initialization.md) | e4ccfc5f94f1daa077cbf0d901efd2bf932c13271792359bc07abe81f293e566 | [FHA-C014](fha.md#fha-c014), [FHA-C017](fha.md#fha-c017) | [FMEA-C031](fmea.md#fmea-c031) | [FTA-C005](fta.md#fta-c005), [FTA-C012](fta.md#fta-c012) |
| [R-INS-SESSION](../../spec/requirements/runtime/ins-session.md) | a246efea55b84c569064f75224cc2c1916715ab5d909533795496bfaadcd7370 | [FHA-C001](fha.md#fha-c001), [FHA-C011](fha.md#fha-c011), [FHA-C016](fha.md#fha-c016), [FHA-C017](fha.md#fha-c017), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C018](fmea.md#fmea-c018), [FMEA-C028](fmea.md#fmea-c028), [FMEA-C036](fmea.md#fmea-c036) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008) |
| [R-INS-STARTUP](../../spec/requirements/runtime/ins-startup.md) | c83afebb1bbc4df944d2b517ea73cc1bc5701dac469250c72c33c9b3939c7999 | [FHA-C002](fha.md#fha-c002), [FHA-C013](fha.md#fha-c013), [FHA-C014](fha.md#fha-c014), [FHA-C017](fha.md#fha-c017) | [FMEA-C031](fmea.md#fmea-c031), [FMEA-C032](fmea.md#fmea-c032) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005), [FTA-C012](fta.md#fta-c012) |
| [R-MAGNETIC-FIELD](../../spec/requirements/runtime/magnetic/field.md) | 595222be6f7083d469424d5d48c0e70a24c13ade23cc92ff75d8e23ad0b71612 | [FHA-C004](fha.md#fha-c004), [FHA-C016](fha.md#fha-c016), [FHA-C024](fha.md#fha-c024) | [FMEA-C056](fmea.md#fmea-c056) | [FTA-C002](fta.md#fta-c002), [FTA-C008](fta.md#fta-c008) |
| [R-MAGNETOMETER-FUSION](../../spec/requirements/runtime/magnetic/fusion.md) | c915dd7c26e99c84d4e5d05c62b82f5008918c7a74073aaacad3a6a14356e580 | [FHA-C002](fha.md#fha-c002), [FHA-C004](fha.md#fha-c004) | [FMEA-C055](fmea.md#fmea-c055) | [FTA-C001](fta.md#fta-c001), [FTA-C002](fta.md#fta-c002) |
| [R-MAGNETOMETER-RESET](../../spec/requirements/runtime/magnetic/heading-reset.md) | 397a7a7a05a4f6efa4979b041c095fc4653ff50cb3e75cc68cc1ab53e7f34040 | [FHA-C002](fha.md#fha-c002), [FHA-C003](fha.md#fha-c003), [FHA-C004](fha.md#fha-c004), [FHA-C011](fha.md#fha-c011) | [FMEA-C059](fmea.md#fmea-c059) | [FTA-C001](fta.md#fta-c001), [FTA-C002](fta.md#fta-c002), [FTA-C007](fta.md#fta-c007) |
| [R-MAGNETIC-HEADING](../../spec/requirements/runtime/magnetic/heading.md) | 68c0896ae84488e16ea66ba494e17447a195e92ec8fd954ca4f4e5391ab0791a | [FHA-C004](fha.md#fha-c004), [FHA-C016](fha.md#fha-c016), [FHA-C024](fha.md#fha-c024) | [FMEA-C056](fmea.md#fmea-c056) | [FTA-C002](fta.md#fta-c002), [FTA-C008](fta.md#fta-c008) |
| [R-MAGNETOMETER-LIFECYCLE](../../spec/requirements/runtime/magnetic/lifecycle.md) | 49f5ed6dc53b23b9096995bed5bad2a73df853474e7aec773988d98380597ca1 | [FHA-C003](fha.md#fha-c003), [FHA-C004](fha.md#fha-c004) | [FMEA-C058](fmea.md#fmea-c058) | [FTA-C002](fta.md#fta-c002), [FTA-C005](fta.md#fta-c005) |
| [R-MAGNETIC-MODEL](../../spec/requirements/runtime/magnetic/model.md) | be73e780cd28cae090df3b25921f1b9e0c0b908af0afbc962e710fe11f452e29 | [FHA-C004](fha.md#fha-c004), [FHA-C011](fha.md#fha-c011) | [FMEA-C057](fmea.md#fmea-c057) | [FTA-C002](fta.md#fta-c002), [FTA-C007](fta.md#fta-c007) |
| [R-MAGNETIC-REFERENCE](../../spec/requirements/runtime/magnetic/reference.md) | a93a5e34d78e2707017cb30c0a202685efb1bde4ab254683d5259df280ec93d4 | [FHA-C004](fha.md#fha-c004), [FHA-C011](fha.md#fha-c011) | [FMEA-C057](fmea.md#fmea-c057) | [FTA-C002](fta.md#fta-c002), [FTA-C007](fta.md#fta-c007) |
| [R-MAGNETOMETER-FILTER](../../spec/requirements/runtime/magnetic/reset-filter.md) | d5ad629eba0eb87117da0ad162ac63c01dbbb2cd91a51cd3b33846b5f7c3a083 | [FHA-C003](fha.md#fha-c003), [FHA-C004](fha.md#fha-c004) | [FMEA-C058](fmea.md#fmea-c058) | [FTA-C002](fta.md#fta-c002), [FTA-C005](fta.md#fta-c005) |
| [R-MEASUREMENT-FUSION](../../spec/requirements/runtime/measurement-fusion.md) | bde83ac7ddc855ed5fc3c79914ed42d9f6e5609e1d8fd4131dbbb94f6ad1d269 | [FHA-C005](fha.md#fha-c005), [FHA-C006](fha.md#fha-c006), [FHA-C016](fha.md#fha-c016) | [FMEA-C014](fmea.md#fmea-c014) | [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [R-NAV-CONFIG](../../spec/requirements/runtime/navigation-configuration.md) | 4d54554abddb1bcc717dfd334eb1f1635721b4dcbba7f89190e304068717bb59 | [FHA-C002](fha.md#fha-c002), [FHA-C005](fha.md#fha-c005), [FHA-C006](fha.md#fha-c006), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C016](fha.md#fha-c016), [FHA-C017](fha.md#fha-c017) | [FMEA-C047](fmea.md#fmea-c047), [FMEA-C066](fmea.md#fmea-c066), [FMEA-C067](fmea.md#fmea-c067) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008), [FTA-C010](fta.md#fta-c010), [FTA-C012](fta.md#fta-c012) |
| [R-NAV-OUTPUT](../../spec/requirements/runtime/navigation-output.md) | 64396fff25bdad0f9e3c98c13503889c13d3aac33279a1aa247fcd600442c6fb | [FHA-C001](fha.md#fha-c001), [FHA-C002](fha.md#fha-c002), [FHA-C007](fha.md#fha-c007), [FHA-C008](fha.md#fha-c008), [FHA-C010](fha.md#fha-c010), [FHA-C011](fha.md#fha-c011), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C014](fha.md#fha-c014), [FHA-C016](fha.md#fha-c016), [FHA-C017](fha.md#fha-c017), [FHA-C021](fha.md#fha-c021), [FHA-C022](fha.md#fha-c022), [FHA-C023](fha.md#fha-c023), [FHA-C024](fha.md#fha-c024) | [FMEA-C021](fmea.md#fmea-c021), [FMEA-C022](fmea.md#fmea-c022), [FMEA-C029](fmea.md#fmea-c029), [FMEA-C034](fmea.md#fmea-c034), [FMEA-C061](fmea.md#fmea-c061), [FMEA-C062](fmea.md#fmea-c062), [FMEA-C063](fmea.md#fmea-c063) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C007](fta.md#fta-c007), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [R-NAV-PRECISION](../../spec/requirements/runtime/navigation-precision.md) | 11bd89b5de8d8c679e59b8f9b0877bf6ebdfbdfae5c925c0d8ad774ccc30c420 | [FHA-C006](fha.md#fha-c006), [FHA-C007](fha.md#fha-c007), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C017](fha.md#fha-c017) | [FMEA-C015](fmea.md#fmea-c015), [FMEA-C017](fmea.md#fmea-c017), [FMEA-C066](fmea.md#fmea-c066) | [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008), [FTA-C010](fta.md#fta-c010), [FTA-C012](fta.md#fta-c012) |
| [R-NAV-RATE](../../spec/requirements/runtime/navigation-rate.md) | f87669bb434f63f7c3442ac18532e8d5cd52440bdc597eba4ae09c56777ee3b5 | [FHA-C001](fha.md#fha-c001), [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012), [FHA-C015](fha.md#fha-c015) | [FMEA-C065](fmea.md#fmea-c065), [FMEA-C067](fmea.md#fmea-c067) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008), [FTA-C009](fta.md#fta-c009) |
| [R-ORIGIN-REBASE](../../spec/requirements/runtime/origin-rebasing.md) | 215ad2f761431046fc15fb2236cc61902da8978859ceafbbbd1b0ddab6ab289c | [FHA-C006](fha.md#fha-c006), [FHA-C008](fha.md#fha-c008), [FHA-C011](fha.md#fha-c011), [FHA-C018](fha.md#fha-c018) | [FMEA-C018](fmea.md#fmea-c018), [FMEA-C019](fmea.md#fmea-c019), [FMEA-C030](fmea.md#fmea-c030) | [FTA-C003](fta.md#fta-c003), [FTA-C004](fta.md#fta-c004), [FTA-C007](fta.md#fta-c007) |
| [R-OUTPUT-PREDICTOR](../../spec/requirements/runtime/output-predictor.md) | 03ad3c31787602dd73aecbde746ec73fee9096162f147d73dcaf27ed60561de7 | [FHA-C002](fha.md#fha-c002), [FHA-C010](fha.md#fha-c010), [FHA-C011](fha.md#fha-c011), [FHA-C018](fha.md#fha-c018) | [FMEA-C027](fmea.md#fmea-c027), [FMEA-C029](fmea.md#fmea-c029), [FMEA-C030](fmea.md#fmea-c030), [FMEA-C038](fmea.md#fmea-c038) | [FTA-C001](fta.md#fta-c001), [FTA-C006](fta.md#fta-c006), [FTA-C007](fta.md#fta-c007) |
| [R-RING-BUFFER](../../spec/requirements/runtime/ring-buffer.md) | a8eae2922442eee83694223d381cba0f94f1ac561d0c5d75358f7166b94e3a3e | [FHA-C001](fha.md#fha-c001), [FHA-C010](fha.md#fha-c010) | [FMEA-C024](fmea.md#fmea-c024) | [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006) |
| [R-SENSOR-INPUT](../../spec/requirements/runtime/sensor-input.md) | 7d20ac2ee6282513361b0971dd513cb2cbe5dc1f79f17c0b9e28c250dc8b8229 | [FHA-C002](fha.md#fha-c002), [FHA-C007](fha.md#fha-c007), [FHA-C010](fha.md#fha-c010), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C014](fha.md#fha-c014), [FHA-C024](fha.md#fha-c024) | [FMEA-C023](fmea.md#fmea-c023), [FMEA-C026](fmea.md#fmea-c026), [FMEA-C037](fmea.md#fmea-c037), [FMEA-C043](fmea.md#fmea-c043), [FMEA-C044](fmea.md#fmea-c044) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [R-TILT-ALIGNMENT](../../spec/requirements/runtime/tilt-alignment.md) | 7c7db23b1ec7a47838787dfc307d0ce5a06ab2a508a8756a57bc9122aabae4c0 | [FHA-C002](fha.md#fha-c002), [FHA-C013](fha.md#fha-c013) | [FMEA-C032](fmea.md#fmea-c032) | [FTA-C001](fta.md#fta-c001), [FTA-C012](fta.md#fta-c012) |
| [R-ZUPT](../../spec/requirements/runtime/zero-velocity.md) | 421c21e86767c54f4e8f0de29b07f8cc76a9ec4feb0dc4f2aaf704fe0b9d284f | [FHA-C005](fha.md#fha-c005), [FHA-C007](fha.md#fha-c007), [FHA-C012](fha.md#fha-c012), [FHA-C013](fha.md#fha-c013), [FHA-C022](fha.md#fha-c022) | [FMEA-C035](fmea.md#fmea-c035), [FMEA-C044](fmea.md#fmea-c044) | [FTA-C003](fta.md#fta-c003), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [SW-CORE](../../spec/requirements/software/core-estimation.md) | b2110bbfda397c77c88a62da133b795d06c3c1c3b771dd8f03cd4f27b21727fd | [FHA-C002](fha.md#fha-c002), [FHA-C006](fha.md#fha-c006), [FHA-C024](fha.md#fha-c024) | [FMEA-C001](fmea.md#fmea-c001) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003) |
| [SW-GNSS](../../spec/requirements/software/gnss-aiding.md) | 124b550264f5a2cfe0334125933011a6ba5110712ac3dcb83010c09c1a396461 | [FHA-C005](fha.md#fha-c005), [FHA-C016](fha.md#fha-c016) | [FMEA-C046](fmea.md#fmea-c046) | [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [SW-GRAVITY](../../spec/requirements/software/gravity-aiding.md) | 29d3cefaa606f30465f4dec33169c13613da1469631b12806a1a14955872df49 | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012), [FHA-C014](fha.md#fha-c014) | [FMEA-C042](fmea.md#fmea-c042), [FMEA-C043](fmea.md#fmea-c043) | [FTA-C001](fta.md#fta-c001), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [SW-IMU](../../spec/requirements/software/imu-protection.md) | d9904ce2a96f9438b75d5650737a8099fa234aabe283fc885ce5f02d686689f2 | [FHA-C002](fha.md#fha-c002), [FHA-C012](fha.md#fha-c012) | [FMEA-C039](fmea.md#fmea-c039) | [FTA-C001](fta.md#fta-c001), [FTA-C008](fta.md#fta-c008) |
| [SW-MAGNETIC](../../spec/requirements/software/magnetic-aiding.md) | 1186965ee963afbf013130612d95f0cda60b1f5639a32d1a0d3a6b02105c6187 | [FHA-C003](fha.md#fha-c003), [FHA-C004](fha.md#fha-c004), [FHA-C016](fha.md#fha-c016), [FHA-C024](fha.md#fha-c024) | [FMEA-C056](fmea.md#fmea-c056), [FMEA-C058](fmea.md#fmea-c058) | [FTA-C002](fta.md#fta-c002), [FTA-C005](fta.md#fta-c005), [FTA-C008](fta.md#fta-c008) |
| [SW-NAV](../../spec/requirements/software/navigation-runtime.md) | 2f951cca8df40a67de24141305c8e321b3d3200f0f772d6104ebe97b02f40644 | [FHA-C014](fha.md#fha-c014), [FHA-C016](fha.md#fha-c016), [FHA-C017](fha.md#fha-c017), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C028](fmea.md#fmea-c028), [FMEA-C031](fmea.md#fmea-c031) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C005](fta.md#fta-c005), [FTA-C006](fta.md#fta-c006), [FTA-C008](fta.md#fta-c008), [FTA-C012](fta.md#fta-c012) |
| [SW-PX4](../../spec/requirements/software/px4-estimation.md) | 34a0437d7b201fe28eb199b4be2046a8dcee6df165c1444f607b62a810462c07 | [FHA-C015](fha.md#fha-c015), [FHA-C016](fha.md#fha-c016), [FHA-C018](fha.md#fha-c018), [FHA-C024](fha.md#fha-c024) | [FMEA-C028](fmea.md#fmea-c028), [FMEA-C064](fmea.md#fmea-c064), [FMEA-C072](fmea.md#fmea-c072) | [FTA-C001](fta.md#fta-c001), [FTA-C003](fta.md#fta-c003), [FTA-C006](fta.md#fta-c006), [FTA-C008](fta.md#fta-c008), [FTA-C009](fta.md#fta-c009), [FTA-C010](fta.md#fta-c010) |
| [SW-REPLAY](../../spec/requirements/software/replay-aiding.md) | 5f7eb2bb3a3d7611e1024fd76e91eb801725728b4a924ed7225a417583a9b1e6 | N/A: host replay/evidence contract; no direct in-flight function; retained in FTA-C010. | [FMEA-C068](fmea.md#fmea-c068), [FMEA-C072](fmea.md#fmea-c072) | [FTA-C010](fta.md#fta-c010) |
