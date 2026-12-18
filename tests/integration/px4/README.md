# PX4 Integration Tests

These tests exercise the packaged module, PX4 interfaces and installation tools.
They do not start a simulated flight. Follow the [PX4 application setup](../../../apps/px4/README.md#setup-and-build)
first. Commands run from the repository root, with `PX4_ROOT` naming the pinned
checkout.

Only geographic-frame analysis needs the Python dependencies below. Package and
shell-entrypoint tests use the Python standard library.

```bash
python3 -m pip install -r tests/integration/px4/requirements.txt
```

## Production module tests

Native unit and component/session tests in `tests/unit/` and `tests/runtime/` are built by the repository's
root CMake/CTest configuration without starting PX4. They are separate from the
uORB fixture below and are not installed into the PX4 package.

After installing the default package, run the same checks as the
[manual PX4 workflow](../../../.github/workflows/px4.yml):

```bash
CMAKE_GENERATOR=Ninja python3 tests/integration/px4/test_entrypoints.py --default-suite "$PX4_ROOT"
```

This checks the installed package against the current sources, builds the flight
binary and both host fixtures, and reconciles the executed cases with their
registries. Keep the manifest, binary digests, case lists and CTest XML together
under `output/tests/px4-*/`. Use the separate profile commands below for a
nondefault package.

The [design bindings](design-cases.tsv) name a minimum witness for each
[numbered unit](../../../docs/spec/verification/px4-integration-tests.md).
A suite must run its own witnesses. Use the default suite together with
`aggregate`, `barometer-off` and `ground-effect` to exercise this set.
The package and scheduler rows run in the default suite. Several units
may share a selector. A witness checks one part of a unit. It cannot
establish complete stimulus coverage or replace the other profile checks.

The module fixture executes production `Run()` with real PX4 messages and uORB, using
controlled time and timer dispatch. It checks startup settings, IMU admission,
gap boundaries, sensor sequencing and changes, failure latching, resets,
publication and diagnostic snapshots. The work-queue manager is not started;
unavailable-queue and injected-failure messages are expected. Per-case results and the exit code determine success. Scheduler/concurrent-access correctness,
dependency internals and target timing require separate evidence.

The lifecycle family also calls the real start/status/stop CLI, tests each startup
resource and topic-storage failure, and checks cleanup with populated histories and
a diagnostic reader. Its timer dispatch remains controlled; actual scheduled and
forced-timeout shutdown acceptance is separately allocated to I-18.

`formal_eskf_module_test --origin-benchmark` measures the production origin
transaction and publication conversion. Each of 512 iterations must advance the
frame generation once and preserve all 64 retained output entries. Host
wall-clock samples do not establish a flight-target execution deadline. See the
[origin profile](../../../docs/spec/profiles/px4-origin-rebasing.md) for scope and
reproduction dependencies.

List the executable partitions or select exactly one:

```bash
MODULE_TEST="$PX4_ROOT/build/px4_sitl_formal_eskf/formal_eskf_module_test"
"$MODULE_TEST" --list
"$MODULE_TEST" --case PX4.input_decoding --profile direct-250
python3 tests/integration/px4/test_entrypoints.py --module-binary "$MODULE_TEST"
```

`--list` runs no PX4 operations. Its columns are the stable executable selector,
compiled input-mode/rate label and `default`, `explicit`, `not-applicable` or
`pending` allocation. Inapplicable selections return an error before execution.
The label does not identify all configuration options: execution also reports the
packaged configuration ID; retain its manifest and binary hash with results.
Selectors identify executable partitions, not new requirement/TC IDs. Canonical
case families retain their IDs and bind the relevant selectors as they are reviewed
under the [integration acceptance](../../../docs/spec/verification/px4-integration-tests.md).

Each selected partition starts a separate child process with fresh parameter/uORB
state. Required assertions are active in optimized builds. A crash, 60-second
wall-time timeout, empty case, or exit without an assertion report fails. Unknown
options/cases/profiles return 2 before execution; test failures return 1. Terminal
results use green `[Pass]` and red `[Fail]`; redirected output contains no ANSI codes.
`--check-runner` checks positive/negative runner controls, including duplicate and
empty registries; those controls are tooling evidence, not estimator cases.

### Alternate module profiles

Choose `NAME` from the [test configuration files](configs/) by removing
`test-` and `.config`. Use a dedicated pinned checkout. The installer changes
that checkout. The test command verifies the installed configuration before
rebuilding both fixtures and running the selected module cases.

```bash
NAME=wmm-throttle
python3 apps/px4/scripts/install.py --px4 "$PX4_ROOT" \
  --config "tests/integration/px4/configs/test-$NAME.config" &&
CMAKE_GENERATOR=Ninja python3 tests/integration/px4/test_entrypoints.py --module-profile "$PX4_ROOT" "$NAME"
```

Repeat for each affected file. Reinstall without `--config` and run
`--default-suite` to return to the default build. The alternate checks retain
the registry, binary digests, manifest and module logs. Before building, the
runner compares the installed settings with the exact changes expected for the
named profile relative to the checked-in defaults. This catches a mislabeled or
unintentionally expanded fixture even when its package matches. Alternate runs also
retain the scheduler registry and the resource and callback logs, checking each
case against the selected rate, mode and package ID. The full scheduling suite
remains a default-build check.

`dense`, `quat-approx`, `reset-approx` and `both-approx` exercise algorithm
changes through the direct-250 module. The registry also allocates common
cases to direct 400/500 Hz and aggregate 250 Hz.
The [I-07 allocation and heading-reset consumer contract](../../../docs/spec/verification/px4-integration-tests.md#i-07--direct-rate-and-accumulated-imu-profiles)
remain visible acceptance limits. `test-barometer-off.config` selects the I-09
direct-250 source-exclusion suite, including IMU-only startup and genuine GNSS
height operation. Other OFF/rate combinations still report a suite coverage gap;
individual applicable selections remain explicit partial evidence.
`test-wmm-off.config`, `test-magnetic-full.config` and `test-wmm-throttle.config`
select the I-10 direct-250 fallback, physical-check/full-correction and separate
lookup/adoption-clock partitions. Test-only WMM wrappers observe real table calls;
explicit fault/adoption cases may replace a result. They do not modify the flight
binary or establish accuracy of the external magnetic model.

The three `*-bias-off` profiles run only `configured_profile`, `imu_noise.none`
and `bias_confidence` for I-06 and I-16. Other calibration cases require learning
to be enabled. All other profiles execute their full default module selection.

`test-gravity-off.config`, `test-zupt-off.config` and
`test-gravity-zupt-off.config` select the I-11 direct-250 build exclusions.
The gravity/stationary suite includes the pinned land detector's rest publication,
real delayed sampling and actual aiding loss/recovery. Both features disabled
must retain an honest unaligned startup result. Explicit phase-boundary failure
injections retain their narrower scope; native producer inputs do not prove
that a physical vehicle is stationary.

`test-ground-effect.config` and `test-ground-zero.config` select I-12 protection
with a 4 m or zero deadzone and the ordinary SITL object allowance.
`PX4.module_memory` reports object, history-owner and stack-reservation accounting;
the complete-object assertion remains active. `test-ground-no-baro.config` checks
dependency exclusion. The
[I-12 allocation](../../../docs/spec/verification/px4-integration-tests.md#i-12--ground-effect-producer-to-height-path)
links the development budget rationale and separates target/physical qualification.

The [I-16 diagnostic cases](../../../docs/spec/verification/px4-integration-tests.md#i-16--diagnostics-and-external-bias-calibration-consumer)
include actual bias publication/calibration feedback and the pinned logger's
buffer-overflow accounting. The latter uses a temporary local file, removes it
on normal completion, and distinguishes logger loss from module input/output
failures. It is a native delivery test, not a complete ULog or disk qualification.

Existing `--configuration`,
`--rate-profile` and `--origin-benchmark` aliases select their named cases explicitly.

For GCC 11 ASan builds, append `-fno-merge-all-constants` after PX4's inherited
`-fmerge-all-constants`. With the inherited flag, sanitizer instrumentation can
poison a promoted initializer-list constant after its first use and report a
false stack-use-after-scope on the next call. Keep use-after-scope detection enabled.
Native release builds retain their normal flags. Record which translation units
are instrumented; instrumented tests do not qualify uninstrumented PX4 dependencies.

The executable also accepts a trace filename for selected historical state,
covariance and topic comparisons. Isolated cases now start from the same clock
baseline; traces are not byte-compatible with the former shared-process sequence.
The test target is opt-in and is not linked into the flight binary.

`formal_eskf_module_test --configuration` runs the profile smoke scenario on
stationary sensor data followed by ground effect and a GNSS outage. That fixture
requires initialization within 12 s and a horizontal timeout of at most 10 s;
it is not acceptance evidence for arbitrary menu values or flight conditions.

The host module test links the pinned PX4 land detector and invokes its real
private `Run` entry using fixture-only access control relaxation. Production
module compilation retains normal C++ access checks. This exercises producer
conditions and uORB admission into the delayed barometer path; synthetic pressure
dips establish software behavior, not physical ground-effect efficacy.

The I-13 publication allocation checks all seven topic delivery failures after
startup, subscriber absence and restart replacement. Independent correlated-block
oracles check delayed covariance proxies; capability cases check unavailable
components and MSL fields. Repeated publication cannot create estimator progress
or replay resets. See the [publication allocation](../../../docs/spec/verification/px4-integration-tests.md#i-13--seven-topic-publication-contract)
for boundary-injection and numerical-comparison scope.

The [I-15 consumer allocation](../../../docs/spec/verification/px4-integration-tests.md#i-15--actual-commander-and-controller-consumption)
uses pinned Commander checks and multicopter controllers for accuracy, freshness,
recovery resets and setpoint timing. It includes the aggregate manual-heading reset regression; native consumer calls
do not replace the separate system modes.

## Real scheduling and dependency checks

`formal_eskf_scheduling_test` executes the same two production translation units
with the actual PX4 work queue, IMU callbacks, HRT and ModuleBase lifecycle.
Its simulator clock follows host wall time through PX4's simulator clock API (and is explicitly paused in the stop-timeout case);
it does not replace `Run`, the queue, HRT dispatch or sensor consumers. Each
selection is a separate process with a 120-second wall-time limit. Unknown or
inapplicable selections fail before starting platform services. Owned fixture
threads and the cooperative module are stopped; global PX4 daemons live until
process exit. This is not verification of global-daemon cleanup or leak freedom.

```bash
SCHEDULER_TEST="$PX4_ROOT/build/px4_sitl_formal_eskf/formal_eskf_scheduling_test"
"$SCHEDULER_TEST" --list
"$SCHEDULER_TEST" --case PX4.scheduler.lifecycle
"$SCHEDULER_TEST" --case PX4.scheduler.load
python3 tests/integration/px4/test_entrypoints.py \
  --module-binary "$MODULE_TEST" --scheduler-binary "$SCHEDULER_TEST"
```

The stop-timeout case retains the owner after five OS-clock seconds even while
simulation time is paused. `timer_stop` holds a real module timer callout before
calling its original function; it checks synchronized cancellation before owner
release. `restart_overlap` delays a stop waiter across replacement startup.
These barriers exercise actual shutdown rather than a copied lifecycle model.
The POSIX host patch adds an opt-in blocking cancellation API; ordinary timer
cancellation keeps its existing behavior. Dependency instrumentation scope must
still be stated separately from the instrumented module and fixture.

The load fixture requires direct 250 Hz with WMM, barometer, gravity and stationary
support. It feeds real aiding and initial resets, reserves the maximum admitted
history, and adds a concurrent snapshot reader, actual logger file backend and
one CPU worker. An explicit displacement fixture invokes the real rebase
transaction on the sole writer; it is not a simulated long-range flight or a test
of automatic rebase eligibility. Logger delivery uses topic payloads, not a full
ULog. The fixture opens the file and starts the writer before the first
IMU tick. Concurrent delivery starts after aiding qualification. Temporary
logger files are removed on normal completion.

The publisher keeps its original cadence after a late wakeup. A stalled
publisher can therefore send a burst. The load case records the largest
wakeup delay against the planned IMU tick and its one-based sample number.
This measures the sender before publication. It excludes the time spent in
the callback and the queue.

The independent reader measures the largest host interval between successful
attitude reads. Compare it with the IMU publish-start gaps and the number of
publish intervals below half the nominal period. A short spacing can indicate
catch-up. It does not identify which component caused an observed loss.

Capture IMU sample age just before publishing each input. Separately,
for each delivered attitude, compare the IMU sample endpoint, message stamp
and subscriber read in PX4 time. Count invalid orderings separately. Record
the maximum age at the stamp, stamp-to-read delay, full age at receipt and
number of reads at or beyond the output age limit. Maxima can refer to
different samples. A stalled reader or publisher need not deliver a late
sample. Check silent intervals as well.

`PX4.scheduler.stalled_delivery` pauses the producer and holds the backup
writer through one output-age limit plus one backup interval. An independent
subscriber checks the retained topic. The original publisher catches up
before release, forcing a gap in consumed IMU generations. Verify the
terminal discontinuity and absence of fabricated progress. This combined
fault does not attribute an uninstrumented miss to either participant.

The load case reports whole `Run`, output, fusion and queue wait separately.
To measure response, the fixture timestamps each synchronous work-queue request
inside IMU publication. The active writer pairs the copied uORB generation with
that request, the end of the output phase and the same `Run` exit. The fixture
uses one publisher in a fresh process. A backup wake contributes no IMU timestamp.
The callback burst test requires superseded inputs to remain unpaired.

The report counts durations strictly above half the nominal period for `Run`
and above the minimum admitted period for the two IMU responses. At 250 Hz
these engineering references are 2 ms and 3.8 ms. The latter observations start
at the queue request, excluding earlier callback work. The output endpoint
includes processing even when no valid attitude is published. Report missing
pairs and host overruns separately from functional assertions. Do not add
phase percentiles or infer target acceptance from a host pass.

Dependency wrappers always call the real functions;
they count module-thread allocation, selected I/O entry points, sleeps and lock
waits. Shared-library internal calls and unobserved paths are outside that
interception boundary. These tests report host distributions, losses and storage;
the requested/actual POSIX stack reservations and compiler `.su` reports are separate from
observed execution times and do not establish target WCET or peak stack.

Use a separate build with **both C and C++ dependency instrumentation**:

```bash
SANITIZER=address,undefined  # use thread in a separate build for race/lock-order checks
# PX4 uses commas as metadata separators, including in build paths.
BUILD_DIR="$PX4_ROOT/build/formal_eskf-sanitize-${SANITIZER//,/-}"
cmake -S "$PX4_ROOT" -B "$BUILD_DIR" -G Ninja \
  -DCONFIG=px4_sitl_formal_eskf -DFORMAL_ESKF_MODULE_TESTS=ON \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DFORMAL_ESKF_SCHEDULER_SANITIZER="$SANITIZER" \
  -DCMAKE_C_FLAGS="-fsanitize=$SANITIZER -fno-omit-frame-pointer" \
  -DCMAKE_CXX_FLAGS="-fsanitize=$SANITIZER -fno-omit-frame-pointer -fno-rtti" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=$SANITIZER"
cmake --build "$BUILD_DIR" --target formal_eskf_scheduling_test --parallel 2
ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 \
  ctest --test-dir "$BUILD_DIR/src/modules/formal_eskf" \
    -R 'formal_eskf.scheduler' --output-on-failure --no-tests=error
```

The fixture stops on the first TSan/UBSan report; `_Exit` cannot bypass a normal
sanitizer exit handler. ASan leak checking is excluded because process-global
PX4 services outlive each isolated module case; owner cleanup has separate
lifecycle/resource checks. Do not suppress race/deadlock reports. Verify the
actual compile commands for the linked PX4 dependencies. System libraries and
unexecuted paths remain outside this source-instrumentation claim.

The scheduler sanitizer cache option alone instruments only its target. The
C/C++ flags above are needed for the complete linked PX4 source boundary;
partial instrumentation cannot establish dependency synchronization. All linked
C++ sources use `-fno-rtti`, matching the module. Mixing RTTI-enabled dependencies
with a no-RTTI derived module gives UBSan vptr checks no dynamic type metadata;
that check is unavailable in this profile. Other enabled UBSan checks remain active. GCC probes
belong to this Linux/GCC host fixture, not the flight binary.

`timer_ordering` checks paused simulation, earlier insertion, cancellation and
rescheduling. `timer_self_cancel` checks the synchronous API's self-join refusal.
`lockstep_waits` covers immediate timeout, notification/thread exit without another
clock tick, concurrent timeout/storage reuse, and deferred thread cancellation.
The [I-18 contract](../../../docs/spec/verification/px4-integration-tests.md#i-18--actual-scheduling-concurrency-and-bounded-dependency-use)
records these dependency boundaries and the separate target qualification.

## Geographic frame checks

The module uses a fixed PX4 spherical projection and MSL height differences;
replay uses fixed-origin WGS84 ECEF/NED with ellipsoidal heights. Geographic
coordinates, altitude datums and velocity frames must be compared accordingly.
The [I-14 allocation](../../../docs/spec/verification/px4-integration-tests.md#i-14--reference-points-geometry-and-internal-origin-migration)
checks occupied history/queue preservation, candidate failure stages and actual
position-controller setpoint continuity through internal migration.
Local heading/tilt variance uses delayed navigation-frame rotation covariance;
odometry orientation variance remains body-frame. Computed longitudes wrap to
`[-180,180)` without changing the local origin.

After building the pinned PX4 target and installing the host requirements:

```bash
python3 tests/integration/px4/analyze_frame.py "$PX4_ROOT"
```

This writes the geographic grid, independent-oracle comparisons and source hashes
under `output/px4-frame-envelope/`. Review measured differences and limitations
under [F-05.2](../../../docs/roadmap.md#f-05--sensor-location-and-frames).
The module applies the origin profile's geographic admission and migration limits;
those guards do not establish a flight-qualified operating radius.

## Developer checks

```bash
./scripts/format_cpp.sh --check
python3 tests/integration/px4/test_package.py --px4 "$PX4_ROOT"
python3 tests/integration/px4/test_entrypoints.py
./tests/integration/px4/test_core.sh "$PX4_ROOT"
```

Package checks exercise a clean pinned PX4 fixture, standalone export/install, repeat installation, update handling, conflict preservation, revision rejection and exclusion of editor scratch files. Core checks use the existing native suite with the PX4 matrix backend. Use the separate [SITL system tests](../../system/px4/README.md) after rebuilding to validate the complete control loop.

Passing `--build-dir "$PX4_ROOT/build/px4_sitl_formal_eskf"` to the package check
also builds the installed flight binary and both fixtures. It inspects every actual module/test C++ compile command for
packaged algorithm modes and numerical/compiler constraints, verifies installed
manifest hashes, and checks that the flight link excludes test objects. It does
not install or change PX4 source files. Omission reports build-dependent checks as
skipped, not passed. The supported compiler remains the application's Linux GCC
profile; this is not an alternate-toolchain or target-resource qualification.

Use the [production module tests](#production-module-tests) for actual adapter
initialization and update paths; the core suite alone does not cover uORB.

## Experimental direct-rate verification

The menu retains 250 Hz by default. 400/500 Hz direct profiles require explicit
sample variances and an independently selected module object budget; they are not
flight-qualified. Configure the producer and matching `FESKF_DT_US` at startup.
The [profile](../../../docs/spec/profiles/sensor-input.md#direct-rate-coefficient-and-noise-binding)
owns capacities, coefficients, units and qualification gaps.

To exercise a synthetic faster-rate package with the existing native module fixture:

```bash
python3 apps/px4/scripts/install.py --px4 "$PX4_ROOT" \
    --config tests/integration/px4/configs/test-400hz.config
cmake --build "$PX4_ROOT/build/px4_sitl_formal_eskf" \
    --target formal_eskf_module_test --parallel 1
"$PX4_ROOT/build/px4_sitl_formal_eskf/formal_eskf_module_test" --rate-profile
```

Use `test-500hz.config` for the second profile. The fixture selects its matching
startup period and feeds controlled uORB inputs through the actual module. It
prints complete session/module object sizes; its synchronous clock does not
measure board deadlines or queue interference. Reinstall the default package
before running the existing default full suite. The test configs' noise and
128 KiB object limit must not be presented as calibrated deployment settings.
