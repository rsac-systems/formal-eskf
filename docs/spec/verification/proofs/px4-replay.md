# PX4 and replay temporal callers

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

## Current caller boundary

The [global publication harness](../../../../formal/cpp/esbmc/callers/publication.cpp)
checks the distinct MSL validity bit and payload. A missing body datum or
unreferenced MSL capability requires NaN. Other invalidity alone need not clear
a finite value. Check the producer of both position bounds independently.
Prior results for unconditional altitude copying do not cover this branch.
Delivery age and consumer action require the [scheduled and consumer cases](../px4-integration-tests.md).


`./scripts/verify_esbmc.sh module-callers` executes current PX4 adapter bodies and
explicit replay source projections. The initial profile is binary64, direct IMU,
generated INS arithmetic, exact attitude prediction/reset, projected magnetic gain,
barometer enabled and ground effect disabled. The actual deployment constants and
external PX4 revision/declarations are bound by
[`module_source.py`](../../../../formal/cpp/esbmc/module_source.py) and
[`px4-source.json`](../../../../formal/cpp/esbmc/callers/px4-source.json).
No external PX4 implementation is vendored.

| Boundary | Checked caller property |
|---|---|
| Startup and live GNSS controls | Typed parameter lookup/field mapping, resource/configuration failure order, publication preparation before callback registration, and consumed live-update receipts. |
| Complete `Run`, `process_imu`, `advance_fusion` | Fast propagation/attitude precede delayed work; startup and active receipt differ; readiness, provider, completion, publication, status and bias evaluation retain their order, clocks and failure branches. Earlier child writes need not roll back after a later fault. |
| Input capture and decoding | Each enabled subscription is polled once; misses retain previous payloads; unsigned generation accounting and every consumed device/calibration, unit, axis, timestamp and clipping field retain their source meaning. |
| Magnetic provider | Domain checks, lookup coordinates, degree/radian and gauss/microtesla forwarding, origin-frame request, failure absence and all returned model fields. WMM accuracy is a separate producer. |
| Publications | Complete attitude, local/global position, odometry, estimator status, flags and bias methods; independent validity masks, current/delayed/publication epochs, reset fields, source identities and delivery accounting. Numerical helper arguments/results are checked separately from helper accuracy. |
| Replay configuration and initialization | Named decoded settings, missing/unknown keys, complete KITTI timing overrides, ordered startup configuration and one same-epoch KITTI-only external seed. Standard initialization cannot consume that prior. |
| Replay event/tick flow | Arbitrary land/GNSS/magnetic cursor steps and complete outer tick with explicit drain contracts; real IMU precedes observations/fusion, and diagnostics precede fault handling/output. The KITTI seed is not processed twice. |
| Replay readers and current output | Every consumed decoded field, invalid metadata, per-sensor integration periods, monotone append boundaries, fixed plot-frame forwarding, unavailable-axis NaNs, scalar-first attitude and bias field order. |

The runner selects profiles and checks complete property summaries. Source identity,
model qualification, matching producers, native controls and negative controls are
required acceptance inputs. `--list` inventories queries; it does not execute them.

```bash
PX4_DIR=/path/to/pinned/PX4-Autopilot ./scripts/verify_esbmc.sh module-callers --list
PX4_DIR=/path/to/pinned/PX4-Autopilot ./scripts/verify_esbmc.sh module-callers
python3 tests/tools/test_module_callers.py --px4 /path/to/pinned/PX4-Autopilot \
    --output output/esbmc/caller-controls
python3 tests/tools/test_module_callers.py --px4 /path/to/pinned/PX4-Autopilot \
    --output output/esbmc/caller-mutations --mutations
```

Apply the [execution resource limits](../../../guides/verification.md#proof-execution-resources)
to solver runs. Give each native control an empty directory under
`output/esbmc/`. Native controls do not invoke ESBMC.

## Source and model correspondence

The extractor retains complete original definitions and records source spans,
hashes, helpers, generated artifacts and external wire declarations. Changed or
missing sources, unknown allocations, colliding artifacts and linked output files
fail closed. Its limited brace reader is not an AST parser. The external header
normalization removes only the generator comment's absolute input directory.

For shutdown, the protocol checks one callback unregistration before timer
cancellation. The host join can succeed or fail. Success permits exactly one
cleanup. Failure reports the error and retains the owner. Both paths bypass the
normal estimator and publication work. The result is conditional on the host
join contract in [PX4-LIFE](../../requirements/integration/px4/lifecycle.md).
The timer implementation, stop command, generation tracking and reader lifetime
need separate scheduling and integration evidence.

PX4 definitions execute verbatim against explicit session, clock, uORB, parameter
and numerical-producer contracts. Payload tokens are used only where control flow
does not inspect numerical contents; separate decoder/publication profiles use real
wire declarations and typed fields. The fixed-array proof backend does not prove
PX4 Matrix internals. Native controls instantiate the actual PX4 Matrix decoder.
Optional-value qualification covers engagement, copy/self/temporary assignment,
clearing and IEEE field preservation; an empty access must fail its named assertion.
This is not a target-STL lifetime, padding or ABI theorem.

Replay projections are explicit in `replay-projection.json`:

- Three inner drains become arbitrary-cursor step proofs and conservative outer-loop cursor
  summaries. Each consumed record advances exactly once; exit retains the cursor,
  and magnetic withdrawal retires available records without submission. Finite
  ordered streams plus strict progress justify repeated drain steps. Session
  producer effects remain conditional; the summaries do not prove whole-owner
  state preservation or a machine-checked induction theorem.
- Readers execute their complete body for one arbitrary immutable prefix and
  decoded row. Prefix storage/append, CSV decoding and allocation are host
  contracts. Metadata/floor integrality has a separate source check. Five IMU
  partitions retain common status/storage checks and cover metadata plus all axes.
- Const array/pair bindings are lowered to the corresponding const element/member
  references because the verifier does not preserve those aliases reliably.
  Native controls execute both the original and lowered bindings. This is a
  reviewed correspondence boundary, not automatic refinement.
- Exception transfer is retained; runtime-error diagnostic construction becomes a
  value exception. Host filesystem/stream/string/allocator behavior, settings
  parsing and CLI dispatch are outside the symbolic claim. Named setting mappings
  do not prove every default profile initializer.

Native acceptance also uses the real PX4 `Run()`/uORB fixture and the actual
`replay_ins` executable through the registered replay session/geodesy tests.
Semantic mutations must reach their intended assertions; parse failures, stale
pins and timeouts do not count as mutation detection. The offline ESBMC tests check
registration, extraction and rejection controls without requiring PX4 or a solver.

## Historical obligation allocation

The old `module-flow` names are retained migration identities, not accepted current
executions. `module-flow` and `all` remain blocked before tool selection. Do not
refresh legacy `Flow` hashes to reuse their results. The following allocation
accounts for every historical entry; current session producer claims are defined
in [session](ins-session.md), [output](output-predictor.md),
[geography](ins-geography.md) and [origin](ins-origin-transaction.md) boundaries.

| Historical entry (without `verify_`) | Current owner and caller allocation |
|---|---|
| `module_startup` | T-38/T-39 session settings; current startup/refresh and publication preparation. |
| `module_callback` | Current complete PX4 protocol. |
| `module_initialization` | T-38 bootstrap/seed/admission; T-39 phase protocol. |
| `module_process` | T-38 admission, T-39 protocol, T-40 prediction; current immediate caller. |
| `module_prediction` | T-40 selected IMU and nominal/covariance prediction. |
| `module_feedback` | T-41 feedback/output, T-43 coordinated frames; current complete delayed caller. |
| `module_selection` | T-40 observation/context selection. |
| `module_startup_context` | T-38 startup and T-40 delayed context. |
| `module_gnss` | T-40 source/aid transactions; current receipt and GNSS decoding. |
| `module_validity` | T-41 capability/output/diagnostic producers; current masks/flags. |
| `module_publication` | T-41 prepared output/reporting; current publication methods. |
| `module_message_epochs` | Current seven topic methods and invocation clock routing. |
| `module_reset` | T-41 reset accounting, continuity and output notification. |
| `module_velocity_reset` | T-41 velocity reset/output transaction. |
| `module_vertical_reset` | T-41 vertical velocity reset/output transaction. |
| `module_position_reset` | T-41 position reset/output transaction. |
| `module_magnetic_reset` | T-40 magnetic processing; T-41 attitude reset/reporting. |
| `module_height` | T-40 height transaction; T-42 datum/reference transport. |
| `replay_prediction` | Current tick/configuration; matching session prediction remains a producer. |
| `replay_imu` | Current reader/initialization/tick; matching admission/seed remains a producer. |
| `replay_navigation` | Current GNSS/land reader and drain, tick and plot output; matching selection/aid/frame producers. |
| `replay_magnetic` | Current magnetic reader/drain and provider routing; matching magnetic producer. |

## Revalidation after deployment changes

Compare the ordered query identities, external wire declarations and extracted
bodies before reusing T-44 evidence. Re-run affected queries and their original
and mutated native controls. For the direct profile above, the changed callback
requires both join outcomes. The remaining extracted bodies and pinned wire
declarations match the prior publication bindings. Moving the adapter and raising
the host object-size ceiling change neither the selected histories nor the
decoded settings. The host ceiling gives no target memory guarantee.

T-45 reuse also requires matching producer settings, layouts and write footprints.
The rebase, navigation and magnetic paths retain the same finite-input and
zero-tolerance symmetry checks after removing duplicate scans. The optional
ground-effect loop is outside this profile. Keep the earlier producer results
at their recorded revisions, with separate evidence for changed bodies. Check
actual cancellation, reader lifetime and controller consumption against the
[PX4 integration cases](../px4-integration-tests.md) independently of the
symbolic callback.

Replay uses its own larger histories and KITTI overrides; default PX4 producer
results do not automatically prove those instantiations. T-25 owns additional
profiles. T-26 owns the T-20 diagnostic delivery, logger and consumer checks.
T-49 and T-50 own snapshot synchronization and deployment evidence. Callback
scheduling alone cannot close these checks.

No OS/scheduler/uORB implementation, concurrency, target backend/libm correctness,
uniform floating-point error, inverse convergence, tracking accuracy, stack/WCET
or flight-safety claim is added. Source-to-contract and Lean-to-C++ correspondence
remain reviewed rather than machine-checked refinement boundaries.
