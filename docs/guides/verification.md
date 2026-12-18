# Running Verification

Choose checks from the affected [acceptance designs](../spec/verification/README.md)
and [proof boundaries](../spec/verification/proofs/README.md). Follow the
[assurance policy](../spec/verification/assurance.md) when judging results.
The [traceability map](../../formal/agent-review/traceability-map.json) registers
source, Lean and ESBMC references; it is not an execution report. The AST
inventory discovers declarations, not proofs or completed function reviews.

Some source proofs compose producers and caller summaries. All matching
dependencies and profiles must be accepted together. Read the relevant scoped
boundaries before launching a checker, especially the
[ESBMC model prerequisites](../spec/verification/proofs/esbmc-models.md).

## Running checks

The script checks in `./scripts/verify_ci.sh scripts` include the
[benchmark tool tests](../../tests/benchmark/README.md). Use
`./scripts/install_ci_deps.sh checks` on Ubuntu 24.04 for their dependencies.

From the repository root, choose checks affected by the change:

```bash
./scripts/verify_lean.sh --cache --wfail
./scripts/verify_esbmc.sh --list
./scripts/verify_cppcheck.sh
./scripts/verify_asan.sh
./scripts/format_cpp.sh --check
./tests/tools/test_esbmc.sh
./tests/tools/test_agent_review.sh
```

`--list` shows the default `current` scope. Use `all --list` to see the
[full ledger](../spec/verification/runtime-composition.md#inventory-and-reuse-decisions).
`current --preflight` checks source bindings, the pinned PX4 checkout
(`PX4_DIR`), generated headers and verifier models before proof execution.
It runs tool controls and produces no profile results. Use the resource
limits below. Agent review checks the same prerequisites before Lean and
requires a successful, complete current inventory before the audit.

The two shell
tests use offline fixtures by default. For real source checking and agent review,
consult each runner's `--help` and the review criteria; do not launch the entire
ESBMC suite for an editorial change. No formatting command above fixes source.

## Documentation changes

```bash
python3 scripts/verify_docs.py
python3 scripts/verify_docs.py --staged
python3 tests/tools/test_docs.py
```

The checker validates tracked inline Markdown links, heading/HTML anchors,
requirement IDs/status, reciprocal acyclic Parent allocations, Uses targets,
layer-catalog coverage and specification symbols in the traceability map.
It checks working contents by default; `--staged` reads the Git index so an
unstaged file cannot make a proposed commit appear consistent. Local untracked
research notes are outside this baseline. External URLs are not fetched.

This is structural validation, not a review of requirement meaning, source/proof
correspondence or test/proof execution. Use the
[safety inventory procedure](../analysis/scenarios/README.md#updating-a-baseline)
for changed analysis inputs; preserve stale findings until their impact is reviewed.

## Record ownership and reuse

Keep development logs, trial configurations and per-run investigation notes in
ignored local output. They are useful for local tracking, not standing project
specifications. A durable design decision retains only its reason, affected
contract and unresolved limitation; do not copy the experiment diary into Git.

An accepted result needs source/dependency/tool identity, configuration, exact
command, domain/assumptions, outcome and retrievable artifacts. A release must
retain that evidence outside disposable local output, for example in its CI or
release artifact bundle. Documentation links alone do not supply missing logs.
A dirty-tree run needs a snapshot identity, not a claim about unchanged HEAD.

Reassess changed sources, assumptions, models and configurations before reusing
results. Keep failed acceptance cases and counterexamples visible in the relevant
issue/analysis. Missing execution, timeout, OOM or incomplete unwinding stays a
gap. Printed ESBMC programs lose information and are not an equivalence oracle;
do not revive the withdrawn text-based deduplication optimization.

## Proof execution resources

Run heavy profiles sequentially, without simultaneous builds or full suites.
Before running, check an OS-enforced aggregate memory/wall-time limit and host
headroom. Internal verifier limits and per-process RSS sampling are not a
host-wide cap; measure process and aggregate use separately.

The initial execution profile for a 16 GB host is a 6 GiB aggregate cap, per-job
swap disabled, and at least 4 GiB available beyond the cap. This is an execution prerequisite
to establish and check, not enforcement supplied by the verifier script or a
measured worst-case proof cost. Review producer/caller decomposition when a
query exceeds the budget; never narrow the domain or disable unwinding assertions
to obtain a pass. Record the enforced limits and measured costs with the run.

On a Linux host with a delegated systemd user manager, run the unchanged canonical
runner inside a transient service. Set `MemoryMax=6G`, `MemorySwapMax=0`,
`RuntimeMaxSec` to the reviewed job wall-time, `TimeoutStopSec=5` and
`KillMode=control-group`. Bind its working directory to the isolated candidate and
pass the selected `FORMAL_ESKF_ESBMC` explicitly. Keep solver runs sequential;
do not change global swap settings or launch a concurrent build.

Before an acceptance run:

1. Check at least 10 GiB `MemAvailable` for the 6 GiB cap plus 4 GiB reserve.
   Verify the actual child cgroup's `memory.max` and `memory.swap.max`, child
   membership and the service wall-time/kill settings. Declared flags alone do
   not establish enforcement.
2. Qualify the enforcement route with isolated small-budget negative controls:
   an allocation exceeding its own small cgroup cap must report `oom-kill`, and
   an overlong child must report `timeout`. Retain the expected outcomes and
   confirm no child remains. Do not exhaust host memory to test the cap.
3. Retain source/tool identities, canonical inventory and exact selected command.
   Include required model preflights in the wall-time budget; their duration is
   additional to the runner's per-query timeout. Missing cgroup support blocks
   heavy execution through this route, not independent specification/native work.
4. Record `/usr/bin/time -v` process measurements and cgroup aggregate peak,
   events and swap usage separately. A multi-query service's `memory.peak` is a
   batch peak; use a separate service when a per-query aggregate peak is needed.
   A killed service can leave later profiles unrun, even if earlier results pass.

Keep these records under local/release evidence, not in Git. This is an execution
procedure, not a new solver profile, target WCET bound or guarantee that every
proof fits the selected budget.

## Running the agent review

The runner requires Python 3 with `jsonschema` supporting Draft 2020-12, plus the
verifier, analysis, sanitizer-build and agent prerequisites checked by the scripts.
The offline regression checks report validation and runner behavior without
executing real verifiers or an agent. Reports missing required tool results must
be regenerated, not relabeled as having passed unrun checks.

```bash
./tests/tools/test_agent_review.sh
./scripts/run_agent_review.sh report.json
```

## Retain a local run

Use a fresh name for each run. A positional agent report also requires a new
file. To preserve logs on failure, select retention before starting the work.

```bash
./scripts/verify_tests.py --retain native-01 --build-dir build/native-01 --ctest
python3 scripts/run_evidence.py check native-01 "$RECORDED_SHA256"
```

Record the printed manifest digest separately in the review or release record.
Keep the matching `output/evidence/<name>` directory. A digest reconstructed
from an untrusted directory cannot authenticate it. The check compares the
recorded sources, files and artifacts on the original host. It also compares the
OS family, architecture, byte order, Python version and detected libc. Matching
these fields does not identify a particular machine or qualify another host.
At start, sealing and recheck, compare each selected tool by role, invocation
path, resolved path and SHA-256. This covers Python and the native build,
test and dependency commands or the review entry points. The native build
also binds the compiler chosen by CMake. Compare fingerprints of the Linux
loader overrides and C/C++ include and library search overrides. These checks
cannot identify every transitive tool, plugin, solver or dynamic load.
A failed run or missing manifest cannot serve as a successful run. The manifest includes
elapsed time in nanoseconds through runner completion. Retain older formats
as historical records when required inputs or selections are missing.

The native option requires a fresh Linux/Ninja build and captures CTest commands,
profile and build files, test binaries, compiler dependency paths and hashes,
resolved ELF dependencies and logs. A successful record requires exactly the
planned case identities in order. Sealing and rechecking rebuild that selection
from the original case filters, test design, archived registry listings and
configured profiles without rerunning the executables. They compare each command
with the CTest inventory and each distinct log with its case, profile and build
markers. The report revision must match the captured source revision.
Require the configured compiler and build tools in the input manifest and
verify the retained cache, compilation database, Ninja build file, CTest
registrations and binary copies against the original digests. Script targets use the recorded host interpreter.
For `--ctest`, the JUnit results must contain every remaining target exactly
once with a passing status. Ordinary `--no-build` runs keep their
unchecked freshness status. The optional `--retain <name>` form of the agent
runner keeps the verifier logs, selected entry point identities, audit command,
inputs and outputs. Sealing and rechecking regenerate the current ESBMC plan
with `--list` and require both inventories and successful result lines to match.
No solver runs during this comparison. The scope and IDs must match the map.
Each reviewed ID needs references in all four layers. The findings must match
the audit, and every tool and reviewed requirement must pass.
These checks establish consistency only. A recorded CLI selection cannot
identify an unpinned remote model or its implementation. Install the selected
tools first. Review access to these artifacts before sharing them.

The archive contains Git-tracked working files. Use a clean, isolated checkout.
Record additional inputs such as untracked fixtures, external data, solver and
toolchain packages and dynamically loaded plugins separately. Pre/post checks
do not detect transient changes restored between observations. The local check
does not approve a release, establish correctness or substitute for per-tool
scope and provenance review.

## Exchange a retained run

Use a clean checkout and trusted tools. Select the release profile and case IDs
before execution. Keep the manifest digest from the runner in a separate,
authenticated record. Package the named run before deleting its build directory.

```bash
python3 scripts/release_evidence.py pack native-01 "$RECORDED_SHA256" output/bundle-01
python3 scripts/release_evidence.py check output/bundle-01 "$INDEX_SHA256"
```

Save the digest printed by `pack` as `INDEX_SHA256` outside the bundle. Transfer
the entire directory. The index binds the run manifest, which covers the source
archive, tooling and all raw files. The reader reconstructs the index and native
selection without using the original checkout, running archived programs or
installing files from the archive. Check the digest against a trusted channel.
Replacing the evidence and the trusted digest together defeats this check.

For a reproduction, restore the corresponding clean Git revision on a separate
host or in a fresh checkout. Match its tracked files to the archived source,
provision the recorded compiler and dependencies, then rerun the recorded
selection under a new name with a fresh build directory. Package this run too.

```bash
python3 scripts/release_evidence.py compare output/bundle-01 "$INDEX_SHA256" \
    output/bundle-02 "$REPLAY_INDEX_SHA256"
```

Compare requires distinct native manifests, matching source revision and bytes,
host and tool identities, external input hashes, normalized compiler commands,
options, selections and outcomes. Retain both binaries, commands, raw results
and durations. Build locations, elapsed times and binary bytes can differ.
A match alone cannot establish who ran the experiments or their independence.

Packing preserves a recorded failure. For check and compare, exit 0 means a
consistent passing record, 2 a consistent failed or incomplete run, and 1 an
invalid record or mismatch. An explicit case failure needs the matching run
and failure markers, profile and build. Timeouts, interrupted builds and missing
execution records cannot yield a pass. A missing artifact named in the manifest
invalidates the bundle. Do not convert an incomplete result into a failed assertion.

For reviews set `FORMAL_ESKF_REVIEW_MODEL` explicitly and install the pinned
Lean toolchain before capture. Keep the source wrappers, ESBMC executable
and solver selection, stage commands, durations, exit codes, prompt, reasoning
setting and audit together. Rechecking passing reviews needs a trusted checkout
with the same proof plan. Individual tool exits, semantic findings and the
overall verdict remain separate. A review bundle is not a native reproduction.
Keep these bundles access-controlled. Paths, source, logs and prompts may be private.
The optional [SPDX exchange](../analysis/spdx-adoption.md#verify-a-delivery)
projects a verified archive into a graph for informed review.
