# Portable Navigation Runtime

[Specification index](../README.md). Read the selected contract, its Parent and
Uses dependencies; this catalog does not duplicate approval or execution status.

## Shared and session contracts

| Requirement | Behavior |
|---|---|
| [R-BARO-GROUND-EFFECT](../requirements/runtime/barometer-ground-effect.md) | Optional barometric ground-effect protection |
| [R-BAROMETRIC-ALTITUDE](../requirements/runtime/barometric-altitude.md) | Barometric altitude input and conversion |
| [R-INS-DIAGNOSTICS](../requirements/runtime/diagnostics.md) | Bounded health and diagnostic reporting |
| [R-FRAME-OBSERVATIONS](../requirements/runtime/frame-observations.md) | Observations across Cartesian navigation frames |
| [R-HEIGHT-AIDING](../requirements/runtime/height-aiding.md) | Two-source altitude coordination |
| [R-HEIGHT-DATUM](../requirements/runtime/height-datum.md) | Ellipsoid and MSL height separation |
| [R-INS-ATTACHMENT](../requirements/runtime/ins-attachment.md) | First geographic attachment of a running INS |
| [R-INS-CAPABILITIES](../requirements/runtime/ins-capabilities.md) | Full and partial INS output availability |
| [R-INS-CONTINUITY](../requirements/runtime/ins-continuity.md) | Covariance management without aiding |
| [R-INS-INITIAL-ATTITUDE](../requirements/runtime/ins-initial-attitude.md) | Caller-qualified initial attitude |
| [R-INS-INITIAL-NAVIGATION](../requirements/runtime/ins-initial-navigation.md) | Caller-qualified initial navigation solution |
| [R-INS-INITIALIZATION](../requirements/runtime/ins-initialization.md) | Strict stationary INS initialization |
| [R-INS-SESSION](../requirements/runtime/ins-session.md) | Ordered geographic INS session |
| [R-INS-STARTUP](../requirements/runtime/ins-startup.md) | Staged INS initialization and aiding admission |
| [R-MEASUREMENT-FUSION](../requirements/runtime/measurement-fusion.md) | gated correction of one observation group |
| [R-NAV-CONFIG](../requirements/runtime/navigation-configuration.md) | Reproducible navigation configuration |
| [R-NAV-OUTPUT](../requirements/runtime/navigation-output.md) | Local and global navigation output contracts |
| [R-NAV-PRECISION](../requirements/runtime/navigation-precision.md) | Mixed-precision INS session |
| [R-NAV-RATE](../requirements/runtime/navigation-rate.md) | Qualified direct-input navigation rates |
| [R-ORIGIN-REBASE](../requirements/runtime/origin-rebasing.md) | Cartesian INS state and covariance rebasing |
| [R-OUTPUT-PREDICTOR](../requirements/runtime/output-predictor.md) | current-time output tracking |
| [R-RING-BUFFER](../requirements/runtime/ring-buffer.md) | Fixed-capacity timestamped history |
| [R-SENSOR-INPUT](../requirements/runtime/sensor-input.md) | Sensor input meaning and provenance |
| [R-TILT-ALIGNMENT](../requirements/runtime/tilt-alignment.md) | Covariance-based tilt alignment latch |
| [R-ZUPT](../requirements/runtime/zero-velocity.md) | Optional stationary zero-velocity correction |

## GNSS

| Requirement | Behavior |
|---|---|
| [R-GNSS-CONTROL](../requirements/runtime/gnss/control.md) | GNSS fusion selection and quality controls |
| [R-GNSS-FUSION](../requirements/runtime/gnss/lifecycle.md) | GNSS fusion lifecycle |
| [R-GNSS-QUALITY](../requirements/runtime/gnss/quality.md) | GNSS quality checks and health qualification |
| [R-GNSS-RESET](../requirements/runtime/gnss/reset.md) | checked GNSS position and velocity reset |
| [R-GNSS-VERTICAL-RECOVERY](../requirements/runtime/gnss/vertical-recovery.md) | bounded vertical innovations during IMU faults |

## Gravity

| Requirement | Behavior |
|---|---|
| [R-ACCELEROMETER-CONDITIONS](../requirements/runtime/gravity/conditions.md) | gravity-fusion prerequisites |
| [R-ACCELEROMETER-FUSION](../requirements/runtime/gravity/fusion.md) | conditional gravity correction |
| [R-ACCELEROMETER-MAGNITUDE](../requirements/runtime/gravity/magnitude.md) | filtered gravity-band diagnostic |
| [R-ACCELEROMETER-SAMPLING](../requirements/runtime/gravity/sampling.md) | Rotation-aware gravity observation sampling |

## History

| Requirement | Behavior |
|---|---|
| [R-IMU-HISTORY](../requirements/runtime/history/imu-history.md) | retained IMU timeline |
| [R-OBSERVATION-HISTORY](../requirements/runtime/history/observation-history.md) | delayed observations and context |

## IMU

| Requirement | Behavior |
|---|---|
| [R-IMU-ACCUMULATION](../requirements/runtime/imu/accumulation.md) | Integrated IMU accumulation boundary |
| [R-IMU-BIAS-INHIBITION](../requirements/runtime/imu/bias-inhibition.md) | Decaying-peak bias-learning permissions |
| [R-BIAS-LIMITS](../requirements/runtime/imu/bias-limits.md) | per-axis bias-value limits |
| [R-BIAS-PROCESS-NOISE](../requirements/runtime/imu/bias-process-noise.md) | variance-dependent bias driving noise |
| [R-BIAS-STABILITY](../requirements/runtime/imu/bias-stability.md) | Bias stability qualification |
| [R-IMU-PREDICTION](../requirements/runtime/imu/prediction.md) | IMU policy and prediction composition |
| [R-IMU-PROCESS-NOISE](../requirements/runtime/imu/process-noise.md) | fault-dependent sampled IMU variance |
| [R-IMU-SOURCE](../requirements/runtime/imu/source-change.md) | IMU source change without session reinitialization |
| [R-VERTICAL-ACCELERATION](../requirements/runtime/imu/vertical-health.md) | apparent falling and clipping detection |

## Magnetic

| Requirement | Behavior |
|---|---|
| [R-MAGNETIC-FIELD](../requirements/runtime/magnetic/field.md) | instantaneous magnetic-field plausibility |
| [R-MAGNETOMETER-FUSION](../requirements/runtime/magnetic/fusion.md) | field checks and gated magnetic correction |
| [R-MAGNETOMETER-RESET](../requirements/runtime/magnetic/heading-reset.md) | fixed-field heading and covariance reset |
| [R-MAGNETIC-HEADING](../requirements/runtime/magnetic/heading.md) | aided heading consistency |
| [R-MAGNETOMETER-LIFECYCLE](../requirements/runtime/magnetic/lifecycle.md) | magnetic health and fusion lifecycle |
| [R-MAGNETIC-MODEL](../requirements/runtime/magnetic/model.md) | Magnetic health and heading reference coordination |
| [R-MAGNETIC-REFERENCE](../requirements/runtime/magnetic/reference.md) | geographic magnetic reference adoption |
| [R-MAGNETOMETER-FILTER](../requirements/runtime/magnetic/reset-filter.md) | magnetic data for heading reset |

## Design and acceptance

| Topic | Design / profile | Acceptance |
|---|---|---|
| Session, startup and partial operation | [Runtime design](../architecture/navigation-runtime.md), [staged profile](../profiles/staged-ins.md) | [Staged service](../verification/staged-ins-tests.md), [session](../verification/tests/runtime/ins-session.md) |
| Precision | [Design allocation](../architecture/navigation-runtime.md#mixed-precision-target), [profile](../profiles/navigation-precision.md) | [Precision](../verification/tests/runtime/navigation-precision.md) |
| Integrated IMU increments | [Design](../architecture/imu-aggregate-prediction.md), [profile](../profiles/imu-accumulation.md) | [Accumulation](../verification/tests/runtime/imu-accumulation.md) |
| GNSS control | [Design](../architecture/gnss-control.md), [profile](../profiles/gnss-controls.md) | [Controls](../verification/tests/runtime/gnss-controls.md) |
| Bias stability | [Design](../architecture/bias-stability.md), [profile](../profiles/bias-stability.md) | [Stability](../verification/tests/runtime/bias-stability.md) |
| Stationary update | [Design](../architecture/zero-velocity.md), [profile](../profiles/zero-velocity.md) | [Zero velocity](../verification/tests/runtime/zero-velocity.md) |
| Height aiding | [Barometric profile](../profiles/barometric-height.md) | [Barometric composition](../verification/barometric-height-tests.md), [ground effect](../verification/barometer-ground-effect-tests.md) |
| Coordinates and output | [Rebasing](../architecture/origin-rebasing.md), [output design](../architecture/navigation-output.md), [rebase profile](../profiles/px4-origin-rebasing.md) | [Rebasing](../verification/tests/runtime/origin-rebasing.md), [output](../verification/tests/runtime/navigation-output.md) |
| Configuration and rate | [Configuration](../architecture/navigation-configuration.md), [rate](../architecture/navigation-rate.md), [input/rate profile](../profiles/sensor-input.md) | [Configuration](../verification/tests/runtime/navigation-configuration.md), [rate](../verification/tests/runtime/navigation-rate.md) |
| Inputs and diagnostics | [Runtime design](../architecture/navigation-runtime.md), [input profile](../profiles/sensor-input.md) | [Sensor inputs](../verification/sensor-input-tests.md), [diagnostics](../verification/diagnostic-reporting-tests.md) |

These are navigation routes, not support declarations. Profiles and acceptance
plans retain unresolved numerical/physical/target criteria and configuration
limits. Use the [complete test index](../verification/tests/README.md) for the
remaining component cases and the [roadmap](../../roadmap.md) for planned work.

## Reserved retired IDs

`R-IMU-DYNAMICS` (standalone instantaneous detector) and `R-IMU-BIAS-LEARNING`
(continuous-good qualification) are retired. Their contracts remain in Git at
`7029404`; do not reuse their IDs or convert their missing evidence into PASS.
The active [decaying-peak policy](../requirements/runtime/imu/bias-inhibition.md) is
not a behaviorally equivalent replacement for either retired public API.
