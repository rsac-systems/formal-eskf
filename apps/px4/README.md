# PX4 Application

This directory owns the PX4 estimator module, deployment configuration, host patch and installation tools. The numerical core remains in `include/formal_eskf/`. Installing copies both the wrapper and core headers into PX4; the PX4 build does not reference the original formal-eskf checkout.

The [portable INS session](../../docs/guides/navigation-runtime.md) owns estimator
state, histories, fusion ordering and frames. The wrapper supplies PX4 settings,
decoded inputs, external magnetic lookup results and publication; it does not
maintain a second estimator or history.

Unless stated otherwise, behavior below describes the default profile.

`make menuconfig` exposes **Barometric height aiding** under PX4 features
(`CONFIG_PX4_BAROMETER`, default enabled). Disabling it removes the air-data
subscription, barometric admission and fusion. IMU-only seeding and real gravity
refinement can provide tilt without GNSS or magnetic heading. Relative height,
referenced heading and geographic navigation have independent qualification;
bounded numerical continuity and real-source recovery are integrated. The
[staged acceptance](../../docs/spec/verification/px4-staged-ins-tests.md) identifies
actual consumer tests and remaining flight/target qualification. Common reserved
session/history storage remains allocated.

The supported target is **PX4 v1.16.2**, commit `54f0455ffcd755534539a7cf33a09a20bf71d29d`, on Linux with GCC 11 or newer and C++20. The dedicated `px4_sitl_formal_eskf` board replaces EKF2 with a single-instance formal-eskf INS using the PX4 matrix backend and double precision.

## Source ownership

```text
apps/px4/
  module/        Production C++ and PX4 module build/parameter definitions
  configs/       Deployment board configuration
  patches/       Changes required in the pinned PX4 host
  scripts/       Setup and packaging
```

Tests are kept outside the application:

- [Integration tests](../../tests/integration/px4/README.md): real module/uORB,
  packaging, geographic interfaces and experimental rate configurations.
- [SITL system tests](../../tests/system/px4/README.md): simulated flights and
  independent ULog assessment.
- [Tool unit tests](../../tests/unit/tools/px4/test_sitl_tools.py): scoring and
  flight-driver behavior with synthetic inputs or mocked platform effects.

Module `Kconfig`, CMake and parameter declarations stay with the module because
PX4 consumes them there. The installer also packages the module fixture as
an opt-in host fixture; tests are not linked into the flight binary.

| Source in formal-eskf | Installed location in PX4 | Purpose |
| --- | --- | --- |
| `apps/px4/module/` | `src/modules/formal_eskf/` | uORB adapter, module build, Kconfig and parameter |
| `tests/integration/px4/` C++ fixtures and `tests/support/test_support.hpp` | `src/modules/formal_eskf/tests/` | Opt-in production-module tests |
| `include/formal_eskf/` | `src/modules/formal_eskf/core/include/formal_eskf/` | Current portable core and runtime headers |
| `LICENSE` | `src/modules/formal_eskf/core/LICENSE` | Core and adapter license |
| `apps/px4/configs/formal_eskf.px4board` | `boards/px4/sitl/formal_eskf.px4board` | SIH build with EKF2 disabled |
| `apps/px4/patches/px4-v1.16.2.patch` | Pinned PX4 host files | Startup selection, odometry logging, SIH linkage, timer/lockstep shutdown and wake ordering, unthrottled notifications and manual heading-reset ordering |

Edit the source in formal-eskf, run the installer again, and rebuild PX4. Changes in formal-eskf do not automatically change an already installed package. PX4 receives regular copied files, with no symlinks, submodule or `FORMAL_ESKF_ROOT` dependency.

## Tools

| Entry point | Purpose and effects |
|---|---|
| [scripts/setup.sh](scripts/setup.sh) | Prepare the pinned PX4 checkout and its required submodules, then run the installer. Requires network access when sources are missing. |
| [scripts/install.py](scripts/install.py) | Offline package collection, export, installation or read-only `--check`. Protects local PX4 edits using the previous manifest. |

Both tools provide `--help`. Test commands and their dependencies are documented
in the integration and system guides linked above.

## Setup and build

Run these commands from the formal-eskf repository root. `PX4_ROOT` can be anywhere writable; the sibling path below is only an example.

```bash
PX4_ROOT="$(pwd)/../PX4-Autopilot"
./apps/px4/scripts/setup.sh "$PX4_ROOT"
make -C "$PX4_ROOT" px4_sitl_formal_eskf -j2
```

`setup.sh` clones the pinned revision if the target does not exist, initializes only the required MAVLink, events and compression submodules, and installs the package. An existing PX4 checkout must match the pinned commit. It preserves unrelated edits and stops on conflicting files.

Build dependencies include GCC/G++, CMake, Ninja, Python and PX4's `Tools/setup/requirements.txt` (including `empy<4`). Eigen3 is required for the native test oracle. Python dependencies for optional
checks are listed with their test guides.

For an existing PX4 checkout with dependencies already initialized, installation is offline:

```bash
python3 apps/px4/scripts/install.py --px4 "$PX4_ROOT"
make -C "$PX4_ROOT" px4_sitl_formal_eskf -j2
python3 apps/px4/scripts/install.py --px4 "$PX4_ROOT" --check
```

The installer records source revision, source dirty state, and SHA256 hashes in `src/modules/formal_eskf/package-manifest.json`. `--check` checks the copied files and host patch; it does not establish that the binary has been rebuilt. Each flight records the installed manifest and the tested binary's SHA256.

Installation is repeatable. Previously installed files can be updated only if their contents match the previous manifest or the new package. Conflicting local changes and unknown files in the module cause an error before installation. Reconcile or move those files before retrying. A pre-package POC module has no ownership manifest and must be moved aside before its modified files can be replaced.

## Configure a PX4 profile

From the formal-eskf repository root:

```bash
make menuconfig
make px4-install PX4_DIR="$PX4_ROOT"
make -C "$PX4_ROOT" px4_sitl_formal_eskf -j2
python3 apps/px4/scripts/install.py --px4 "$PX4_ROOT" --config .config --check
```

The menu includes generated INS arithmetic (enabled by default), exact/approximate
prediction and reset, magnetic tilt protection, plus module settings for
barometric height, WMM, ground-effect/gravity/bias enablement, GNSS and magnetic
checks, lifecycle timeouts, noise, gates, bias limits and output
tracking time constants. Decimal values are validated before packaging. See
[configuration ownership](../../docs/guides/configuration.md#px4-deployment-menu)
for units, defaults and retained constraints.
Ground-effect protection defaults OFF; enable `CONFIG_PX4_GROUND_EFFECT=y` in the
packaged Kconfig profile to exercise its delayed event policy. Land detection
remains a separate PX4 producer in either build.

`make px4-install` uses `.config` (override with `CONFIG_FILE=...`), generates the
module's `DeploymentConfig.hpp`, and records both in the package manifest. It
does not edit the default source header. Rebuild and restart to apply changes;
replay keeps its own profile. `FESKF_GPS_CTRL` (position/height/velocity, default 7)
and `FESKF_GPS_CHECK` (ten optional quality checks, default 1023) apply live at the
next completed owner boundary. Kconfig supplies their defaults; saved/live values
take precedence. Unsupported bit requests retain the effective pair, visible with
`formal_eskf status`. Other `FESKF_*` parameters remain startup-only;
`FESKF_GRAV_EN` cannot enable gravity support excluded by the build.

To export this selected profile, use `make px4-export PACKAGE_DIR=output/px4-package`.
The exported installer requires neither Kconfiglib nor the original checkout.
Direct `install.py` without `--config` continues to package the default profile.

### Optional integrated IMU accumulation

Enable `PX4_IMU_ACCUMULATION` in menuconfig and supply both aggregate effective
rate variances (`PX4_AGG_ACCEL_VARIANCE`, `PX4_AGG_GYRO_VARIANCE`). After packaging,
set `FESKF_DT_US` to `10000` before starting the module; its default `4000` matches
the direct build. Mismatched startup periods are rejected. Approximate attitude
prediction is incompatible with this profile; codegen remains enabled for other
operations, while aggregate covariance uses its own dense equations.

The 250 Hz `vehicle_imu` producer remains unchanged. Current output advances each
input; the delayed main filter advances once per emitted group. PX4's scheduler
rounds to real input boundaries, so a requested 10 ms does not force exactly
100 Hz. See the [profile bounds](../../docs/spec/profiles/imu-accumulation.md#implemented-software-profile).
This optional software profile has synthetic tests, not qualified IMU noise or
hardware/flight acceptance. Replay remains direct.

When built with accumulation, `formal_eskf_module_test` selects its aggregate
production-path scenario automatically, including noise binding, wrapped history,
raw-only covariance preservation and exact feedback epochs. The default build
continues to run the full direct regression fixture.

## Export a package to another machine

```bash
python3 apps/px4/scripts/install.py --export build/px4-package
```

The new directory contains `overlay/`, `manifest.json`, the small PX4 patch and a standalone `install.py`. Copy that directory to the destination machine, then run:

```bash
python3 /path/to/px4-package/install.py --px4 /path/to/PX4-Autopilot
make -C /path/to/PX4-Autopilot px4_sitl_formal_eskf -j2
```

The destination requires the pinned PX4 checkout and its build dependencies. It does not need the formal-eskf source repository. Exports require a new directory to avoid overwriting an earlier package. The manifest detects accidental changes to exported payload files and the host patch. Installation records the exact patched host-file hashes; upgrades preserve local edits and preflight all managed files before writing.

## Stationary velocity

ESKF_ZUPT defaults to ON and can be disabled in menuconfig or the host CMake
runtime target. The PX4 package carries the same selection. Qualified delayed
land-detector rest can trigger a zero-velocity correction; landed alone cannot.
The runtime diagnostics expose its separate attempts, outcomes and context epochs.
It does not report GNSS aiding or create navigation validity. See the
[stationary policy](../../docs/spec/architecture/zero-velocity.md).

## POSIX scheduling dependencies

The pinned host patch makes lockstep timer insertion wake a sleeping worker,
joins active timer dispatch during module destruction, and unlinks completed
condition waits before their caller storage is released. Unthrottled uORB
callbacks only schedule the owner; consumed-generation and copy-time checks stay
on its writer. Timers retain simulated-time deadlines, including while paused.
These are host dependency repairs, not an embedded scheduler qualification or
an upstream submission. [I-18 tests](../../tests/integration/px4/README.md#real-scheduling-and-dependency-checks)
cover the actual dependency path and its sanitizer boundary.

## NuttX port prerequisites

The [module selector](module/Kconfig) supports POSIX only. For
[T-50](../../docs/roadmap.md#t-50), keep the following checks separate.

- Build both adapter translation units and link the selected flight image
  with its actual C++ provider. Check C++20 headers, the monotonic timeout
  clock, non-throwing allocation and destruction, and target log formats.
  A session-only build misses these dependencies. Exercise allocation and
  work-queue attachment failures before exposing callbacks.
- Verify [owner lifetime](../../docs/spec/requirements/integration/px4/lifecycle.md)
  against the selected timer driver. On the pinned FMUv6X, the
  [STM32 timer interrupt](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/platforms/nuttx/src/px4/stm/stm32_common/hrt/hrt.c#L615)
  still accesses the timer after the callback returns. Rely on interrupt
  serialization only after checking single-core execution, interrupt masking
  and direct dispatch. Recheck cancellation, input unregistration and late
  work removal on every port. A threaded dispatcher needs its own join.
- Check flash with the retained entry point, command and parameter tables,
  ROMFS and all co-resident modules. Account separately for startup heap,
  queue stack, topic storage and interrupts. A diagnostic link cannot
  establish flight-image fit or timing. Exercise the admitted image on
  hardware before claiming support.

## Heading-reset consumer

The pinned controller patch initializes manual yaw as unlocked and transforms
retained manual yaw state before generating a new target. External target age
handling, gains and message formats remain unchanged. The
[I-07 contract](../../docs/spec/verification/px4-integration-tests.md#i-07--direct-rate-and-accumulated-imu-profiles)
separates this repair from EKF2 magnetic-readiness differences.

## Stop and restart

`formal_eskf stop` requests cooperative exit and wakes the work item. If shutdown
cannot complete within approximately five OS-clock seconds, it returns failure
and retains the owner. `status` reports `stopping`; another `start` is refused
until cleanup completes. A stopped simulator clock does not suspend this wait.
Cleanup unregisters input callbacks, joins POSIX timer dispatch and removes queued
work before releasing the owner under the diagnostic-reader lifetime guard.
A permanently blocked worker requires external intervention, not forced deletion.

## Bias stability

The runtime independently qualifies accelerometer and gyroscope biases after
completed updates. The existing bias topic publishes retained stable flags before
the next monitor evaluation; valid and stable remain separate. Qualification does
not gate estimator bias use. Pinned PX4 VehicleIMU retains ownership of optional
automatic calibration and saving; the module does not enable that setting or
write calibration parameters. See the [policy and ordering](../../docs/spec/architecture/bias-stability.md).

## Delayed fusion

The live module defaults to a 4 ms interval and at least 200 ms fusion lag
(212 ms at nominal 250 Hz). It retains 54 real intervals before the first delayed
step, while propagating current output separately. Warmup does not publish valid
estimates. Attitude precedes delayed fusion; navigation follows matching feedback.
State resets also transform retained/current output.

| Startup parameter | Default | Unit |
|---|---:|---|
| `FESKF_DT_US` | 4000 | us; only this mode is supported |
| `FESKF_DELAY_MS` | 200 | ms minimum lag |
| `FESKF_GPS_DLY` | 0 | ms residual GNSS delay |
| `FESKF_MAG_DLY` | 0 | ms residual magnetic delay |
| `FESKF_BARO_DLY` | 0 | ms residual barometer delay |

Settings are validated together and require restart. See the
[timing profile](../../docs/spec/profiles/px4-sih-250hz.md) for rate, capacity, offset,
freshness, gap and fault rules. Storage does not resize during operation.

The live module's session owns separate working and fixed publication frames. GNSS
position/velocity are fused in receiver geographic axes; height uses the held
ellipsoid/MSL datum. Publication keeps the fixed PX4 map/MSL reference and reports
velocity/attitude in geographic NED at the current body point. Internal frame
events preserve that output and reset history. Automatic selection is enabled
after completed delayed fusion: 1 km displacement or 0.05-degree full-axis change,
with 1 s dwell/retry intervals. The 2 km/0.10-degree working limits and datum/
geographic constraints control navigation validity.
See [origin migration](../../docs/spec/requirements/integration/px4/origin-rebasing.md)
and its [profile](../../docs/spec/profiles/px4-origin-rebasing.md) for the transaction,
remaining target qualification and explicit differences from PX4 geographic dynamics.

Current attitude/navigation timestamps identify latest IMU output; estimator
status/bias and covariance diagnostics identify delayed main state. Navigation
variance fields use delayed covariance proxies, not a current-time error bound.
`formal_eskf status` reports both horizons, lag, admission losses and phase counters.
SIH's PX4 clock is not wall-clock CPU time or a WCET measurement.

## Sensor positions

Set `FESKF_IMU_POS_X/Y/Z` and `FESKF_GPS_POS_X/Y/Z` to the measured IMU and GNSS
antenna positions, in metres from the vehicle body origin (normally its centre
of gravity), with X forward, Y right and Z down. All default to zero, accept
`[-10, 10]` m per axis and require restart. These are installation measurements,
not parameters to tune for a better-looking trajectory.

GNSS position, height and rotational velocity are compensated to the delayed
IMU state before fusion/reset. Current local/global/odometry position and velocity
are transformed back to the body origin. Heading resets include the resulting
body-point reset deltas. This follows PX4's nominal point-compensation design.

Receiver noise and core covariance equations are unchanged. Installation
uncertainty and preprocessing correlations are not modeled; published variances
remain delayed IMU-state proxies, and local acceleration remains at the IMU.
See [the reference-point contract](../../docs/spec/requirements/integration/px4/sensor-positions.md#r-px4-sensor-positions-sensor-and-output-reference-points)
for frames, signs, timing and evidence limits. Physical nonzero installations
require their own validation.

## Interactive flight

```bash
PX4_PARAM_FESKF_EN=1 \
PX4_PARAM_SENS_IMU_MODE=1 \
PX4_PARAM_COM_RC_IN_MODE=4 \
make -C "$PX4_ROOT" px4_sitl_formal_eskf sihsim_quadx
```

Wait for `Ready for takeoff!`, then enter these commands at the `pxh>` prompt:

```text
formal_eskf status
param set MIS_TAKEOFF_ALT 5
commander takeoff
listener vehicle_local_position
listener vehicle_attitude
simulator_sih status
```

When ready to land, enter `commander land`. Wait for `Disarmed by landing` before entering `shutdown`.

## Adapter behavior and verification boundary

- Uses integrated IMU instance 0 in FRD coordinates and `timestamp_sample`. A single work-queue writer owns the filter. Shell diagnostics read a coherent snapshot; a busy reader skips a snapshot without delaying estimation. Snapshot epochs, skipped exchanges and publication failures are reported by `status`.
- Prepares seven output topics before enabling callbacks using invalid, zero-epoch messages. Returned setup failures abort startup; normal publications retain their existing cadence and validity rules.
- Initializes tilt and gyro bias from stationary IMU samples; magnetometer and the selected geographic/stored/zero declination initialize yaw. No EKF2 or ground-truth subscriptions enter the estimator.
- Uses portable GNSS qualification before admitting GNSS aiding. Uses independent velocity, horizontal-position and height gates. Future samples wait; stale/invalid samples cannot refresh health. Velocity and horizontal position have the portable lifecycle and checked resets; each successful reset publishes its deltas/counters. GNSS and magnetic coordination stay with the estimator owner; `HeightAiding` owns two-source height arbitration and offset history.
- Supplies magnetic measurements and geographic lookup results to the portable session, which owns magnetic health, lifecycle, alignment and reset history. `module/DeploymentProfile.hpp` binds the deployment defaults.
- Publishes NED position/velocity, scalar-first body-to-NED quaternions, covariance diagonals, biases and estimator status. Horizontal aiding uses actual fusion/reset progress: report dead reckoning after 1 s, withdraw horizontal validity after 5 s, and stop GNSS sessions after 7 s of missing data or sustained poor quality. Magnetic progress retains its existing freshness check.
- Holds the previous IMU rate for small missing intervals; discontinuities beyond 50 ms and numerical failures latch a restart-required fault. Admissible IMU identity/calibration changes reset only affected biases and covariance before current propagation, retain delayed histories, and preserve ordinary output feedback.
- Reserves a 60 KiB work-queue stack. The module disables fast-math, FMA contraction, exceptions and RTTI. Lockstep virtual-time performance counters do not measure wall-clock CPU cost.

This is a single-sensor SITL POC with low-dynamics IMU startup and simulated sensor noise. It has no redundant sensors or wind, terrain and magnetic-bias states. Delayed fusion and current output prediction use the 250 Hz SIH timing profile; physical receiver delays require their own producer binding and qualification. Magnetic fusion retains a three-component observation with `ESKF_MAG_TILT=1` by default; it reports heading aiding, not 3D magnetic-state estimation. AUTO/3D switching and terrain-based in-flight realignment remain unconnected. See [the magnetic integration contract](../../docs/spec/requirements/integration/px4/magnetic-aiding.md#r-px4-magnetic-aiding-px4-module-magnetic-aiding). Heading variance uses the navigation-frame rotation proxy defined by [R-PX4-FRAME-OUTPUT](../../docs/spec/requirements/integration/px4/output-frames.md#r-px4-frame-output-geographic-and-rotation-variance-output-frames); it is not an exact Euler-yaw variance. Ground fault checks cover source withdrawal/recovery; the GNSS interruption scenario additionally checks one airborne loss/recovery sequence. These cases do not establish general fault-tolerant flight.

Detailed magnetic, gravity, height, GNSS and bias policies belong to the
[requirements](../../docs/spec/README.md). The module uses its
own packaged defaults and startup settings; live EKF2 parameter changes do not
configure it. Default `ESKF_MAG_TILT=1` protects tilt, but the build can select
unrestricted correction. Gravity support is a build choice and `FESKF_GRAV_EN`
is a startup permission; both must allow it. No gravity innovation gate is added.

The module's GNSS sample-time binding differs from pinned EKF2's publication-time
binding; see the [timing profile](../../docs/spec/profiles/px4-sih-250hz.md#source-timestamps-and-admission).
The delayed owner retains actual event epochs; package/build choices do not turn
this into full EKF2 parity. Full module source proof and target qualification
remain open even where portable components already have evidence.

## Validation evidence

Use the installed package manifest, tested binary hash and per-run reports to
identify what actually ran. Development logs remain in local `output/`; they are
not current acceptance simply because they contain PASS. For releases retain the
necessary manifests/results as retrievable artifacts. The
[verification guide](../../docs/guides/verification.md) describes claim boundaries;
[requirements and traceability](../../formal/agent-review/traceability-map.json)
link the declared obligations to source and proof references.
