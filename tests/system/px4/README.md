# PX4 SITL System Tests

These scenarios run the installed estimator inside PX4 SIH with sensors,
controllers and Commander. Follow the [PX4 application setup](../../../apps/px4/README.md#setup-and-build)
first. Commands run from the repository root.

Install the flight driver and analyzer dependencies:

```bash
python3 -m pip install -r tests/system/px4/requirements.txt
```

`run.py` drives the flight; `scenarios.py` defines its actions; `analyze.py`
independently checks the recorded ULog. Offline tests of those tools live in
[`tests/unit/tools/px4/`](../../unit/tools/px4/); they do not establish a system-test pass.

## Select a scenario

```bash
python3 tests/system/px4/run.py --list
```

The stable IDs bind the [system acceptance](../../../docs/spec/verification/px4-integration-tests.md#sitl-system-scenarios).
Discovery starts no PX4 process. Execution requires a fresh output directory;
unknown selections fail before creating it. ULog and provenance hashes bind the
recorded run. Reassessment records the current scorer hash separately; changing
an assessment does not overwrite raw inputs or turn an old verdict into evidence.

## Automatic flight

### S-02: GNSS interruption and recovery

This scenario exercises normal startup, a 5 m hover, a 10 s GNSS publisher
outage and 40 s recovery. IMU, magnetometer and barometer continue. Commander
uses its normal failsafe: with the default parameters, loss of position-based
Offboard availability falls back through Position to Altitude. The independent
analyzer checks actual sensor delivery, truth errors, capability withdrawal,
fusion restart, sustained Commander fallback and reset notifications. Returning
to position Offboard before Commander eligibility recovers is a failure.
The raw and selected GNSS topics must both show the outage, while IMU, magnetic
and barometric input streams continue. A successful driver exit is not a pass.

From the repository root, using the existing pinned PX4 checkout:

```bash
PX4_ROOT="$(pwd)/../PX4-Autopilot"
RUN_DIR="output/px4-sitl/gnss-recovery/$(date +%Y%m%d-%H%M%S)"
python3 apps/px4/scripts/install.py --px4 "$PX4_ROOT"
python3 tests/system/px4/run.py \
  --px4 "$PX4_ROOT" --scenario gnss-recovery --output "$RUN_DIR"
MPLCONFIGDIR="$(pwd)/output/matplotlib" \
  python3 tests/system/px4/analyze.py "$RUN_DIR"
```

`run.py` checks package freshness and incrementally builds the PX4 target before
starting it. The build must already be configured in the application setup guide. It retains
`build.log`, `provenance.json`, `flight.json`, telemetry, the per-run logger setup
and original ULog. `analyze.py` writes `analysis.json` and `flight.png`.
Use a new output directory for each attempt; failed evidence is retained.

Acceptance is [TC-R-PX4-STATUS-STAGED-08](../../../docs/spec/verification/px4-staged-ins-tests.md#sih-gnss-interruption-and-recovery).
The scorer pairs local position and odometry at every logged sample, checks
their NED values and uncertainty, and requires applied GNSS position and
velocity corrections before and after the outage. It also checks IMU bias
sources, epochs, estimates and variances throughout the interruption.
Older runs without status snapshots or the sensor bias topic need a new
flight. The report records the flight and provenance hashes and identifies
the scorer at capture and reassessment.

Inspect peak errors, times without valid 3D output and maximum reported
uncertainty alongside RMSE. Peaks have no acceptance limit. A pass does not
establish covariance calibration, landing physics or hardware performance.
Offline scorer checks run with

```bash
MPLCONFIGDIR="$(pwd)/output/matplotlib" python3 tests/unit/tools/px4/test_sitl_tools.py
```

### S-01: Square flight and ground faults

Run from the formal-eskf repository root in a system terminal:

```bash
PX4_ROOT="$(pwd)/../PX4-Autopilot"
RUN_DIR="output/px4-sitl/square/$(date +%Y%m%d-%H%M%S)"
python3 tests/system/px4/run.py \
  --px4 "$PX4_ROOT" --output "$RUN_DIR" --check-faults
MPLCONFIGDIR="$(pwd)/output/matplotlib" \
  python3 tests/system/px4/analyze.py "$RUN_DIR"
xdg-open "$RUN_DIR/flight.png"
```

The test starts PX4 SIH, uses normal arming, takes off to 5 m, hovers, flies an
8 x 8 m square with a 45-degree heading change, returns, lands and waits for
automatic disarming. It then checks invalid GNSS, GNSS timeout and magnetometer
timeout, including the 7 s horizontal grace/stop interval and resets on recovery.

Ground recovery requires exactly one physical GNSS position/velocity reset in
source diagnostics and coherent nonzero output notifications. Point-local output
mapping may add velocity/attitude notifications; those counters are not physical
source-reset counts. Net mapped deltas are separately checked in S-02 and the
native publication cases. Magnetic checks distinguish outages with and without
horizontal aiding, and verify alignment, fusion flags and heading reset
notifications across three uORB topics.

Omit `--check-faults` for flight only. Each run needs a fresh output directory and
takes a few minutes. Instance 1 uses localhost UDP 14541; `--instance` selects
another instance from 1 through 9.

The script sends MAVLink commands without the force-arm flag. `COM_RC_IN_MODE=4` configures operation without manual stick input; estimator and sensor arming checks remain enabled. Sensor failure checks run after landing and wait for simulation time to advance, with a bounded wall-clock timeout. The script shuts down the PX4 instance it started.

On a host running other builds or verification tools, PX4 boot can exceed the default 60-second startup deadline. Use `--startup-timeout 180` to allow longer startup; the selected deadline is recorded in `provenance.json`. Flight tracking, estimator validity and offline acceptance thresholds remain the same.

Artifacts include `flight.json`, `faults.json`, `provenance.json`, `px4.log` and the original ULog under `rootfs/log/`. The independent analyzer produces `analysis.json` and `flight.png`, comparing estimates against SIH ground truth. It checks finite states and published covariance diagonals, tracking, attitude error, estimate validity, failsafes, automatic landing/disarming and logging dropouts. Both commands must succeed for full acceptance. Each phase records its simulation
epochs; the scorer independently checks all five expected commands (including yaw),
actual armed/OFFBOARD state and the existing 1 m settled tracking limit from ULog.
It also checks output freshness, odometry coverage and logged landing/disarming.
The landing/contact bound remains an ordinary failure when violated; no expected-pass
status is used. Command delivery is not a separate physical yaw-tracking qualification.

### S-03: Staged startup and mode eligibility

```bash
RUN_DIR="output/px4-sitl/staged-startup/$(date +%Y%m%d-%H%M%S)"
python3 tests/system/px4/run.py \
  --px4 "$PX4_ROOT" --scenario staged-startup --output "$RUN_DIR"
MPLCONFIGDIR="$(pwd)/output/matplotlib" \
  python3 tests/system/px4/analyze.py "$RUN_DIR"
```

This scenario starts with IMU and manual input, adds barometer input, then adds
magnetic and GNSS input. It keeps the default equipment requirements:
`SYS_HAS_MAG=1` and `SYS_HAS_BARO=1`. Missing required equipment must reject a
normal arm request even when tilt and manual Stabilized control are usable.
Relative altitude alone also does not bypass the missing-compass check.

Once genuine navigation qualification completes, the scenario normally arms,
hovers, exercises Position and Offboard, then lands. It removes the aiding
sources on the ground and checks capability withdrawal. The scorer checks actual
input streams, estimator validity, held Commander health reports, received arm
commands/acks, consumer response and reset notifications. No force arm or health
flag injection is used. The per-run startup copy and its hash are retained; the
PX4 source and estimator are unchanged.

Output is `analysis.json`; navigation truth errors are descriptive measurements.
This checks initialization and consumer integration, not partial-state flight
accuracy. The detailed acceptance is [S-03](../../../docs/spec/verification/px4-integration-tests.md#sitl-system-scenarios).

### S-04: Magnetic input loss and disturbance

Run each case in a fresh directory:

```bash
for SCENARIO in magnetic-recovery magnetic-disturbance; do
  RUN_DIR="output/px4-sitl/$SCENARIO/$(date +%Y%m%d-%H%M%S)"
  python3 tests/system/px4/run.py --px4 "$PX4_ROOT" --scenario "$SCENARIO" --output "$RUN_DIR"
  MPLCONFIGDIR="$(pwd)/output/matplotlib" python3 tests/system/px4/analyze.py "$RUN_DIR"
done
```

`magnetic-recovery` tests airborne magnetic loss with GNSS aiding, then lands and
checks unaided loss/recovery and the real heading reset. `magnetic-disturbance`
uses a fresh ground run, applies a +2 gauss simulator offset and restores it.
Actual input streams, flags, correction progress, resets and controller outputs
must agree. A disturbed field must inhibit correction even though input continues.
These are software integration checks; airborne disturbance robustness remains
separate. Each case writes `analysis.json` and retains the original ULog.

### S-05: Height-source failures and recovery

Use `--scenario height-recovery` (S-05.1) and `--scenario height-disturbance`
(S-05.2), each with a fresh output directory and the same run/analyze commands
above. These ground cases check actual source outages, pressure rejection,
reference switching and coherent local/global height reset notifications.
Physical disturbance accuracy remains unqualified.

### S-06: IMU loss, history fault and restart

Use `--scenario imu-timeout` (S-06.1) and `--scenario imu-history-fault` (S-06.2).
Both run on the ground and restart the actual module. They check that missing
IMU cannot produce fresh valid output, Commander detects unavailable attitude,
a real excessive IMU gap latches a fault, and only explicit restart recovers it.

The isolated startup copy makes logger poll continuing raw gyro so stopping the
selected-IMU pipeline cannot stall SIH lockstep. MAVLink's independent PX4 boot
clock drives the observation intervals. Startup changes, original ULog and
provenance remain in the run directory; production source is unchanged. These
cases do not qualify airborne failure safety or forced-stop lifetime behavior.

## Where the dynamics run

SIH's forces, torques and equations of motion are compiled into the same `build/px4_sitl_formal_eskf/bin/px4` executable. `simulator_sih`, simulated sensors, the estimator and controllers run as tasks in that process and communicate through uORB. The test uses a 4 ms dynamics step (250 Hz) and lockstep simulation time. SIH has no built-in 3D window; the analyzer supplies the flight plot.

The external Python script supplies MAVLink commands and checks results. The dynamics execute inside PX4.

```mermaid
flowchart LR
    Controllers[PX4 controllers] --> SIH[SIH dynamics]
    SIH --> Sensors[Simulated sensors / uORB]
    Sensors --> Adapter[formal_eskf module]
    Adapter --> Core[Copied formal-eskf headers]
    Core --> Adapter
    Adapter --> Controllers
    SIH --> Truth[Ground truth for offline checks]
```

For artifact retention and claim boundaries, see [validation evidence](../../../apps/px4/README.md#validation-evidence).
