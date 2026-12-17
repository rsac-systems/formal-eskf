# Core and Runtime Test Design

**Status:** Draft

This defines the tests the numerical core and portable runtime need, derived
from requirements and production responsibilities. Existing tests were treated
as absent during design. A retained test satisfies a case only after its inputs,
oracle, assertions and profiles have been reviewed against it. This is a design
baseline for review, not a coverage report or approval of current code.

Use the [test standard](../testing.md), then [shared profiles and oracles](profiles.md)
and the relevant family below. A case table records specific partitions/actions,
expected outputs/history, an independent oracle and the defect it should expose.
Executable bindings are updated after implementation review. They describe the
tested scope and remaining acceptance gaps; they do not approve Draft requirements.

## Source organization

Test level comes before the subject under test. `tests/unit/` contains suites
that exercise a mathematical operation or one runtime component's public contract:

- `math/`: scalar, linalg, SO(3) and geodesy operations.
- `core/`: nominal prediction and bias reset.
- `runtime/`: bounded storage, IMU accumulation and history, sensor checks,
  alignment and height/magnetic operations.

These tests use real math backends; dependencies alone do not make a test an
integration test. Tests that exercise cooperation between owners or a composed
estimator flow belong at a broader level. Mixed suites, such as covariance plus
public prediction transactions or GNSS reset followed by fusion, remain in their
existing `tests/core/` and `tests/runtime/` locations pending separate organization.
Those directories are not blanket classifications of test level.

Shared fixtures stay in `tests/support/`. PX4 tool unit tests live under
`tests/unit/tools/px4/`; actual module and packaging checks are documented in the
[PX4 integration tests](../../../../tests/integration/px4/README.md), and simulated
flights in the [SITL system tests](../../../../tests/system/px4/README.md).
Replay, other tool and verifier-fixture tests retain their existing locations.
This source layout does not change case IDs, requirement allocation or the scope
of evidence. The family documents below remain organized by responsibility so a
requirement's cases can be found together.

## Run the tests

```bash
./scripts/verify_tests.py
```

To run only the unit suites after building the selected profile:

```bash
ctest --test-dir build/tests -L '^unit$' --output-on-failure --no-tests=error
```

The runner configures/builds the selected CMake directory, reconciles this design
with CTest source labels and each executable's case registry, and reports
green `[Pass]` or red `[Fail]` with the planned case name, backend where applicable
and profile. Stable IDs remain in `--list`, `--case` selection and the JSON report;
ANSI colors are confined to console status labels and execution totals. The
registration-gap total is green at zero and red otherwise; it counts reconciliation
issues, not requirement-coverage gaps. Results and logs stay under `output/tests/`.
A failure returns exit code 1; missing/unresolved bindings,
registrations or build errors return 2. The C++ case runner rejects empty or
assertion-free cases; every selected command must return its exact result markers.

In a case's executable-binding cell, `Native:` or `Partial:` lists all sources
required by this runner before the first semicolon. Text after that semicolon
describes supplemental acceptance, such as separately run PX4 integration tests.
`Analysis:` and `Delegated:` retain their obligations and references without
becoming native registrations or executable passes. A `Partial:` native result
does not close the supplemental acceptance.

Use `--build-dir PATH` for another configured backend/macro profile, `--list` to
inspect registrations, or `--case CASE_ID` to select cases. `--no-build` uses existing
binaries and explicitly leaves source-to-binary freshness unchecked. Registry
reconciliation still checks the whole design when execution is filtered. Missing
bound sources fail reconciliation; an explicitly disabled optional CMSIS adapter
is reported as `Not selected`. The [registration matrix](registrations.md)
checks target, source, case and profile for the configured build. Compare
different builds against the [profile plan](profiles.md) before claiming coverage.
Explicit execution of an analysis or delegated case fails with the review owner.
Use `--list --case CASE_ID` to inspect the binding.

CI builds each selected compiler/macro configuration, then runs
`./scripts/verify_tests.py --build-dir build/ci --no-build --ctest`. The `--ctest`
option also runs the remaining configured CTest targets. The default CI build
adds the two replay fixtures, case selector and test-plan checks. The Clang
Release job exercises the disabled session ZUPT path. GCC keeps the enabled
path across the paired approximation and generated arithmetic builds.
Every backend registry and execution must match the [selected build](profiles.md#scope-and-configurations).

PX4 module, package, scheduler and SITL tests require separate runs. Missing
fixture binaries can cause explicit skips. Kconfig round trips, code generation
and safety checks also have separate entry points. Cppcheck and ASan/UBSan
use their own configurations without examples.
The case selector and plan checks must be registered. With examples enabled,
both replay targets are also required. Compare the selected names against
`ctest.xml`; each must run and pass exactly once. A missing report, extra
result, disabled target or skip fails the command even if CTest returns zero.
See `report.json` and `ctest.log` for the separate result. This option cannot be combined with
`--case` or `--list`. CI retains the test reports and logs for 14 days; release
acceptance must retain its selected evidence separately. ASan/UBSan continues to
run its own instrumented CTest suite.

Execution results and acceptance are separate: `Partial` bindings retain numerical,
contract or source-evidence gaps even when their executable checks pass. `Analysis`
and `Delegated` obligations are not executable passes. Planned-case totals cover
the configured native core/runtime profile. Additional CTest targets retain their
own scope and do not count toward those totals. Formal proofs and deployment
qualification keep their own runners.

The [staged continuity family](runtime/ins-continuity.md) includes explicitly
named short and endurance profiles: Debug/sanitizer builds exercise the forced
branches over 60 simulated seconds; Release runs 3600 seconds. A short-profile
pass is not a one-hour endurance claim. Both use the same production path and
predeclared sensor-error schedule, with assertions retained in Release.

## Scope inventory

| Layer | Responsibility |
|---|---|
| Common | Failure/domain/numerical/language/layer contracts; Status. |
| Math | Scalar, fixed-size linalg/adapters, quaternion, SO(3) and geodesy. |
| ESKF core | State, prediction, correction, observations and transactions, including generated kernels. |
| Portable runtime | Admission, histories, current output tracking, health, lifecycle, alignment, fusion and frame ownership. |
| Software capabilities | Composition of the numerical and sensor contracts; session-level acceptance follows SW-NAV. |

The requirement allocation below includes parents and children. Their evidence
must not be added together to manufacture a completion percentage. Header and
requirement counts alone do not establish test coverage.

The header boundary is `include/formal_eskf/{eskf,runtime,linalg,scalar,so3,geodesy}` plus
`status.hpp`. Each family's source/operation table maps public API groups and
internal dependencies to cases or an explicit disposition. One header is not one
test, and this manual allocation is not an AST function-by-function coverage claim.

The [staged INS design](../staged-ins-tests.md) allocates startup, capability
changes, attachment and continuity to the portable cases below. Count only
registered cases and their executed partitions. Strict initialization does not
exercise staged startup. The [PX4 consumer checks](../px4-staged-ins-tests.md)
have their own integration and system results.

Platform message conversion, publication, scheduling, replay, tool runners,
the generator pipeline, external library internals and target qualification
are outside the portable execution totals.

## Requirement and case allocation

Each listed ID is owned by the linked family for this design. Common contracts
apply to all families. Parent composition cases are additional obligations; a
child list does not establish the parent's behavior. Detailed case rows identify
named clauses, partitions, profiles and unresolved criteria without duplicating
the canonical equations.

| Family | Primary requirement allocation |
|---|---|
| [Shared contracts](common.md) | C-FAILURE, C-INPUT-DOMAIN, C-NUMERICAL-PROFILE, C-NUMERICAL-ACCEPTANCE, C-LAYER-BOUNDARY, C-CPP-SUBSET. |
| [Scalar and linalg](math/scalar-linalg.md) | F-SCALAR, F-LINALG, F-SOLVE. |
| [Quaternion and SO(3)](math/quaternion-so3.md) | Q-IDENTITY, Q-MUL, Q-INVERSE, Q-NORMALIZE, Q-ROT-COMPOSE, Q-SIGN, Q-ROT-MATRIX, Q-ROTATE, SO3-HAT, SO3-EXP, SO3-LOG, SO3-SMALL-ANGLE, F-JR. |
| [Geodesy](math/geodesy.md) | F-GEO-ECEF, F-GEO-NED. |
| [State and propagation](core/propagation.md) | E-STATE, E-PRED, E-PRED-ATTITUDE, E-PRED-INS, E-NOISE, E-PCOV, E-STEP-PRED. |
| [Correction, injection and reset](core/update.md) | E-CORRECT, E-BIAS-UPDATE, E-INJECT, E-RESET, E-STEP-INJECT-RESET, E-STEP-CORRECT, E-STEP; SW-CORE. |
| [Bias reset](core/bias-reset.md) | E-BIAS-RESET. |
| [Observations and innovation](core/observations.md) | E-OBS, E-OBS-POSITION, E-OBS-VELOCITY, E-OBS-ACCEL, E-OBS-MAGNETIC, E-MAG-TILT, E-INNOV. |
| [GNSS and navigation](runtime/gnss-navigation.md) | R-MEASUREMENT-FUSION, R-GNSS-QUALITY, R-GNSS-FUSION, R-GNSS-RESET, R-GNSS-VERTICAL-RECOVERY; SW-GNSS. |
| [Bias stability](runtime/bias-stability.md) | R-BIAS-STABILITY; scalar/time boundaries, session resets and actual PX4 calibration-consumer binding. |
| [GNSS controls](runtime/gnss-controls.md) | R-GNSS-CONTROL; independent live selectors, startup and reference transactions, selected-stream continuity. |
| [Origin rebasing](runtime/origin-rebasing.md) | R-ORIGIN-REBASE. |
| [Sensor input](runtime/sensor-input.md) | R-SENSOR-INPUT, timestamp, admission and selection rules. |
| [IMU sources](runtime/imu-source.md) | R-IMU-SOURCE. |
| [IMU accumulation](runtime/imu-accumulation.md) | R-IMU-ACCUMULATION, E-PRED-AGGREGATE. |
| [Input configuration](runtime/ins-configuration.md) | R-SENSOR-INPUT, R-INS-SESSION, startup limits and capacities. |
| [Navigation configuration](runtime/navigation-configuration.md) | R-NAV-CONFIG. |
| [Precision](runtime/navigation-precision.md) | R-NAV-PRECISION. |
| [Update rates](runtime/navigation-rate.md) | R-NAV-RATE. |
| [Portable INS session](runtime/ins-session.md) | R-INS-SESSION, SW-NAV. |
| [Staged startup](runtime/ins-startup.md) | R-INS-STARTUP, component checks. |
| [Staged session](runtime/ins-staged.md) | R-INS-STARTUP, R-INS-CAPABILITIES, R-INS-ATTACHMENT, SW-NAV. |
| [Continuity](runtime/ins-continuity.md) | R-INS-CONTINUITY. |
| [External initial attitude](runtime/ins-initial-attitude.md) | R-INS-INITIAL-ATTITUDE. |
| [Initial navigation solution](runtime/ins-initial-navigation.md) | R-INS-INITIAL-NAVIGATION. |
| [Diagnostics](runtime/ins-diagnostics.md) | R-INS-DIAGNOSTICS, source, epoch, frame, snapshots and reporting counts. |
| [Navigation outputs](runtime/navigation-output.md) | R-NAV-OUTPUT. |
| [Stationary updates](runtime/zero-velocity.md) | R-ZUPT. |
| [Strict INS initialization](runtime/ins-initialization.md) | R-INS-INITIALIZATION; SW-NAV. |
| [Height preparation](runtime/height-observation.md) | R-HEIGHT-AIDING, local/geographic prediction, prior offset and reference transport. |
| [Barometric altitude](runtime/barometric-altitude.md) | R-BAROMETRIC-ALTITUDE, pressure conversion, supplied-altitude admission and session ingress. |
| [Height aiding](runtime/height-aiding.md) | R-HEIGHT-AIDING, portable GNSS/barometer owner; PX4 filtering/publication remains adapter scope. |
| [Barometer ground effect](runtime/barometer-ground-effect.md) | R-BARO-GROUND-EFFECT; delayed events, scalar residual/covariance and height isolation. Actual PX4 producer/publication remains adapter scope. |
| [Height datum](runtime/height-datum.md) | R-HEIGHT-DATUM. |
| [Frame observations](runtime/frame-observations.md) | R-FRAME-OBSERVATIONS. |
| [Gravity and IMU](runtime/gravity-imu.md) | R-ACCELEROMETER-MAGNITUDE, R-ACCELEROMETER-SAMPLING, R-ACCELEROMETER-CONDITIONS, R-ACCELEROMETER-FUSION, R-IMU-BIAS-INHIBITION, R-IMU-PROCESS-NOISE, R-BIAS-PROCESS-NOISE, R-BIAS-LIMITS, R-VERTICAL-ACCELERATION, R-IMU-PREDICTION; SW-GRAVITY, SW-IMU. |
| [Magnetic model coordination](runtime/magnetic-model.md) | R-MAGNETIC-MODEL; SW-MAGNETIC. |
| [Magnetic aiding](runtime/magnetic.md) | R-MAGNETIC-REFERENCE, R-MAGNETIC-FIELD, R-MAGNETIC-HEADING, R-MAGNETOMETER-FILTER, R-MAGNETOMETER-FUSION, R-MAGNETOMETER-RESET, R-MAGNETOMETER-LIFECYCLE; SW-MAGNETIC. |
| [Storage and alignment](runtime/storage-alignment.md) | R-RING-BUFFER, R-TILT-ALIGNMENT, R-IMU-HISTORY, R-OBSERVATION-HISTORY, R-OUTPUT-PREDICTOR; existing alignment test IDs retain their R-ACCELEROMETER-CONDITIONS prefix. |

## What completeness means here

The review proceeds in both directions:

1. Requirement → consumed/assumed/ignored inputs, equations, success/failure
   effects, thresholds, event transitions and applicable configurations → cases
   or a justified alternate verification method/open criterion.
2. Production header/API group → behavioral owner and case allocation; unowned
   behavior remains a requirement gap. Source behavior cannot silently become a
   normative oracle.
3. Case → meaningful defect detection, independently justified expected result,
   reproducible fixture, profile selection, and all specified observations.
4. Capability → sequences of real operations with coherent priors, source/time
   identities and feedback; passing primitives alone cannot close composition.

No statement/branch/MC/DC percentage is claimed. The finite cases do not prove
all real inputs, arbitrarily long event sequences or all template instantiations.
Formal invariants and source proofs remain complementary evidence, with matching
assumptions and profiles. A substitute backend tests the caller's contract use;
it does not establish the actual producer's correctness.

Case counts refer to table rows, not assertions or executable invocations. A row
may require several input partitions and case/profile executions. The current
design allocates every in-scope requirement file and header group, while explicitly
retaining the gaps below. Historical runs contribute no execution coverage
without mapped, reviewed bindings and a matching build/profile record.

## Decisions needed before acceptance

| Gap | Required action |
|---|---|
| Numerical criteria | Define bounded input/conditioning domains and error budgets for general libm, reductions, SO(3), covariance, solve, filter and repeated-operation cases. Exact fixtures/status/state-machine cases can proceed independently. |
| Contract approval | Review the clarified [F-LINALG derived clauses](../../requirements/math/linalg/operations.md#shared-derived-operations) and [R-TILT-ALIGNMENT](../../requirements/runtime/tilt-alignment.md), alongside the other Draft requirements. Explicit ownership and passing bindings do not approve the contracts or close their general numerical budgets. |
| Publicly unreachable failure inputs | Select a legitimate seam or scoped source proof for malformed private quaternion states and controlled producer failures. Do not fabricate objects through layout casts. |
| Observation of call order | Select passive instrumentation/source evidence where output equality cannot prove a callee was skipped or which arguments it consumed. Actual body tests remain required. |
| Supported instance/target limits | Bind capacities, generic sizes, FTZ/FMA behavior, dependencies and resource budgets to explicit profiles. Non-10000-us AccelerometerSample instantiations need an extended cadence contract. No universal maximum or host-to-target acceptance is implied. |
| Profile acceptance | The runner reconciles configured case IDs and sources. Review required scalar, backend and macro selections against [profiles](profiles.md); registry completeness alone cannot establish profile completeness or numerical acceptance. |

These decisions are not waivers. A case with an unresolved oracle/budget cannot
be reported as passing that property. Requirements remain Draft until the owner
approves their revision; a mechanically complete allocation does not approve them.

The [per-file action list](implementation.md) binds the implementation and review
sequence to primary files.

## Implementation and maintenance order

1. Review the common/profile rules and one complete core transaction family.
   Resolve its domain/fixture/bound questions; establish selectable per-case
   evidence with a small exact/status subset before broad tooling expansion.
2. Implement or qualify primitives and their callers in dependency order:
   scalar/linalg → SO(3) → propagation → correction/reset → observations/gate.
   Add full transactions alongside their dependencies, not only isolated units.
3. Implement runtime state-machine cases and real portable compositions:
   storage/alignment → IMU/gravity → GNSS/navigation → magnetic aiding.
   Independent families may proceed in parallel after shared criteria review.
4. Compare existing tests against this design. Reuse adequate cases, strengthen
   weak or circular oracles, remove redundant cases only after their obligations
   have a reviewed replacement, and retain meaningful defect regressions.
5. Reconcile executable case/profile coverage and measured structural gaps;
   validate negative controls and evidence completeness before accepting a baseline.

This elaborates [V-02](../../../roadmap.md#v-02--design-and-execution-evidence-pilot).
It does not reorder V-01 proofs or bring integration tests into the current scope.
Retained tests are reviewed against this design; historical tests are not a
second authoritative allocation.

## Additional caller tests

The [recorded sensor session family](../replay-session-tests.md) covers the host PX4/KITTI replay
binding outside this core/runtime allocation. Its CTest cases and caller coverage
are counted separately; they do not expand the core/runtime plan's totals.

## Review

Pending owner review. Independent core/runtime design and cross-checking can
identify omissions; they do not establish execution coverage or approval.
