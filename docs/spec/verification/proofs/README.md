# Proof Boundaries

Select the affected owner and its producer/caller dependencies. The
[assurance policy](../assurance.md) owns acceptance, the
[traceability map](../../../../formal/agent-review/traceability-map.json) owns
source/model/harness references, and identified execution reports own results.

| Subject | Scope |
|---|---|
| [Mathematics](math.md) | Scalar, Cholesky, bias reset, rebasing, lever arms and geodesy |
| [Generated kernels](codegen.md) | Covariance, reset, correction and transactions |
| [INS startup](ins-startup.md) | Collection, readiness, numerical producers and conditional common-epoch seed transaction |
| [INS session control](ins-session.md) | Configuration/freeze, latched faults, refused phases and timing preflight composition |
| [INS diagnostics](ins-diagnostics.md) | Epochs, event accounting, snapshots and innovation consumption |
| [Height aiding](height-aiding.md) | Pressure/datum helpers and owner composition |
| [IMU history](imu-history.md) | Admission, storage and prediction inputs |
| [Integrated IMU](imu-increments.md) | Input boundaries, accumulation and joint INS prediction |
| [Bias stability](bias-stability.md) | Monitor transitions, source handoff and once-only session evaluation |
| [Output predictor](output-predictor.md) | Seed, prediction, feedback and resets |
| [Observation history](observation-history.md) | Delayed data/context admission, selection and retirement |
| [INS observation selection](ins-selection.md) | Actual typed selection, complete storage frames and session routing |
| [INS direct prediction](ins-prediction.md) | Delayed input/context, optional hold, aiding order and first-failure/partial-commit protocol |
| [INS feedback and continuity](ins-feedback.md) | Resets, numerical intervention provenance, capability decisions and exact-session output producers |
| [INS geography](ins-geography.md) | Frame/datum construction, observation/output transformations and output-history rebase producers |
| [INS origin transactions](ins-origin-transaction.md) | Automatic selection, first attachment, coordinated participants and retained owners |
| [PX4/replay callers](px4-replay.md) | Current PX4/replay source contracts and historical owner allocation |
| [ESBMC model qualification](esbmc-models.md) | Reference, IEEE frame and initialization models |

Use the [execution guide](../../../guides/verification.md) for commands and
resource prerequisites. A component result does not establish caller composition,
physical premises or target qualification.

## Open boundaries

Diagnostic source transformations and the pinned session reporting profile are
allocated in the [diagnostic boundary](ins-diagnostics.md). Actual operational
producers, capability policy, invocation order and PX4/logger delivery retain
separate dependencies; copied result records do not establish their truth.

- PX4/replay caller evidence remains tied to its checked source revision. The
  extractor provides current source groups for review, but the old caller harness
  bindings are pending migration and rejected before solver execution. A-01.12
  retains these entries as historical/unreconciled; updated portable-session
  caller proofs remain [V-01 work](../runtime-composition.md).
  Opaque callee contracts, source-fragment frames and platform bindings
  remain reviewed boundaries, not a complete deployed-module proof.
- Deployed matrix/libm accuracy, numerical error budgets and repeated-step
  invariants are not implied by finite outputs or exact-real theorems.
- Work-queue/consumer behavior, dependency allocation/locking, forced shutdown,
  full stack/response-time bounds and physical sensor/model validity require
  target/system evidence. SITL and recorded-log replay do not qualify hardware.
- AST-to-requirement baselining and one-result-per-symbol completeness remain V-03;
  the existing extractor does not enforce them.

The current module's functional boundaries are in [the integration guide](../../../../apps/px4/README.md),
[PX4 timing](../../profiles/px4-sih-250hz.md) and the
[functional roadmap](../../../roadmap.md#functional-work). The SIH contact-model failure
tracked in F-07.1 is not
converted into a passing landing result by excluding the failed scenario.

The [INS codegen package](../../../../codegen/README.md) is selected by default through
`ESKF_CODEGEN`. It has separate exact-algebra, conditional numerical and
memory-safety checks. Production selection is tested by CTest; differential
fixtures alone do not cover it. Existing ESBMC core producer/caller profiles are
explicitly dense (`ESKF_CODEGEN=0`) except the explicit [generated suites](codegen.md).
Run native suites in both modes.
