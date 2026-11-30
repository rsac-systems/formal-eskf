# PX4 and replay temporal callers

[Proof index](README.md). These are scoped claims and dependencies, not a live pass report.

`./scripts/verify_esbmc.sh module-flow` is the historical caller suite for the
pinned default PX4 binary64 profile and the separate host replay timeline. It
requires the qualified [reference, IEEE-frame and initialization frontend](esbmc-models.md).
The extractor now identifies current session/PX4/replay source groups, but the
legacy caller models have not been migrated. `module-flow` and `all` therefore
reject pending bindings before tool selection; component suites and `--list`
remain available. Offline extraction tests check current source correspondence,
not caller proof acceptance. The following table describes retained obligations,
not current passing evidence. Successful component proofs alone do not establish
these caller properties; all selected profiles, source bindings,
producer dependencies and native checks are required.

| Caller boundary | Property checked |
|---|---|
| Startup | Parameter lookup/field mapping, one timing configuration for all owners, resource and publication preparation before callback registration, and failure short-circuiting. |
| `Run` and immediate IMU | Current propagation precedes delayed work; arrivals and diagnostics retain their own clock; startup admission and active history/context/output order are distinct. |
| Alignment and delayed prediction | Startup collection and seed owners share one epoch; held inputs precede real inputs; main prediction and aiding preserve their declared phase/failure order. External initial navigation remains restricted to its admitted caller. |
| Observation/context and GNSS | Selection occurs once per source, misses cannot revive magnetic/barometer input, context uses the selected epoch, and source generations and consumed watermarks prevent stale qualification. |
| Feedback and output | Correct the exact delayed epoch before acknowledging history; retain borrowed samples; publish current-time navigation only after successful feedback. Strict freshness and generation gates remain effective. |
| Resets and height | Forward original reset deltas, authority, source epochs and permissions; notify output before reporting; preserve reset epochs and unsigned accounting. A later failure does not undo an earlier committed core reset. |
| Topic epochs | Attitude/navigation use current output time; estimator status/flags/bias use delayed main time; publication time remains separate. |
| Replay | CLI/profile/decoded inputs feed InsSession; IMU processing precedes observation receipt and delayed fusion. Input cursors advance once; diagnostics/fault handling and current output follow the actual session loop. Prediction/noise policy obligations now belong to the session and its producers. |

[`module_source.py`](../../../../formal/cpp/esbmc/module_source.py) checks source hashes
before extracting complete session/PX4/replay definitions verbatim. Host loops,
exceptions and output code remain intact; no diagnostic or loop projection is
made. Its manifest records source lines/hashes, transformations and the destination of every historical caller obligation. Whole publication/reset
methods replace the old module-prefix projections; they are review artifacts,
not renamed `Flow` implementations. The legacy harnesses remain pending.

To inspect the current bindings without running a solver:

```bash
python3 formal/cpp/esbmc/module_source.py output/runtime-callers
./scripts/verify_esbmc.sh module-flow --list
```

The runner invokes extraction with `--for-proof`, which rejects pending bindings.
Changed/missing sources and invalid allocations fail before replacing artifacts.
Use a new output directory for migration from legacy artifacts; the extractor does
not delete or mix them. Source directories and linked output files are rejected.
Comments and quoted literals are excluded from brace counting; unsupported raw
strings require extractor review. This limited reader is not an AST parser.
A source hash establishes identity, not correctness or transitive callee closure.

The historical bindings retain actual timestamps, source/generation identifiers, Boolean
decisions and counter widths. Numerical objects not used by temporal decisions
can be represented by ghost identities. Their producers allow arbitrary status
outcomes; parameter/delta forwarding profiles retain actual binary64 fields where
needed. Those historical projections concern source control/data flow, not PX4 class layout,
all payload serialization or machine-code equivalence. Library summaries for
`max`, `clamp`, `optional` and diagnostic effects are explicit assumptions.

Acceptance composes IMU admission/history, observation/context, output tracking,
GNSS quality/lifecycle, height owner, reset, bias/noise and core transaction
contracts. Review callee footprints: no hidden write may invalidate a borrowed
history record, frozen configuration, clock or observation cursor. Primitive
numeric/backend/libm accuracy is not inferred from an opaque successful return.
Source-to-contract and source-to-Lean correspondence remain reviewed rather than
machine-checked refinement boundaries.

Replay has no delayed-owner/output-predictor pipeline. Its event-step proofs use
the original guard and one arbitrary loop iteration, with stream advancement as
a contract. Seed watermarks establish the base case. Each successful step keeps
the source watermark at/before the unchanged IMU epoch; a magnetic pending event
is either absent or equals the newest consumed watermark. Repeating this step
over a finite stream preserves the invariant; exhaustion/future input exits,
and disorder or callee failure throws. The two GNSS advances are disjoint
rejection/fallthrough paths. The enclosing source review must retain their
no-cursor-write frame and the absence of fusion inside magnetic draining.
This does not prove CSV parsing, host I/O, exception RTTI or diagnostic allocation.

Native acceptance uses the existing production `Run()` fixture with real PX4
messages/uORB and the actual replay executable, retaining installed-source,
compiler/binary and input identities. Named source mutations must fail the
intended assertions; stale adapters, timeouts and parse errors do not count as
successful negative controls. Keep these results separate from symbolic claims.

External monotonic clock, single-owner execution, scheduler/uORB behavior and
native ABI remain assumptions. Gate-time freshness does not prove freshness
after publication latency. The complete callback is not atomic: earlier fast
attitude, held prediction or main reset can precede a later fault. Neither these
proofs nor the native fixtures establish flight safety, tracking-error bounds,
target allocation/locking, stack usage or WCET.
