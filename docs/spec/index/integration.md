# Platform and Replay Bindings

[Specification index](../README.md). Read the selected contract, its Parent and
Uses dependencies; this catalog does not duplicate approval or execution status.

## PX4

| Requirement | Behavior |
|---|---|
| [PX4-VERIFY](../requirements/integration/px4/acceptance.md) | acceptance and change control |
| [R-PX4-BARO-GROUND-EFFECT](../requirements/integration/px4/barometer-ground-effect.md) | PX4 module barometer ground effect |
| [PX4-CONFIG](../requirements/integration/px4/configuration.md) | packaged build profile |
| [R-PX4-DELAYED-FUSION](../requirements/integration/px4/delayed-fusion.md) | live module timeline |
| [PX4-EXEC](../requirements/integration/px4/execution.md) | execution and data flow |
| [R-PX4-GNSS-QUALITY](../requirements/integration/px4/gnss-quality.md) | PX4 GNSS integration |
| [R-PX4-GRAVITY](../requirements/integration/px4/gravity-aiding.md) | Delayed gravity-aiding binding |
| [R-HEIGHT-FUSION](../requirements/integration/px4/height-fusion.md) | PX4 GNSS/barometer height management |
| [R-PX4-IMU-BIAS](../requirements/integration/px4/imu-bias.md) | module health and bias-learning inhibition |
| [R-PX4-IMU-HISTORY](../requirements/integration/px4/imu-history.md) | delayed IMU timeline |
| [PX4-LIFE](../requirements/integration/px4/lifecycle.md) | initialization, failure and shutdown |
| [R-PX4-MAGNETIC-AIDING](../requirements/integration/px4/magnetic-aiding.md) | PX4 module magnetic aiding |
| [R-PX4-MAGNETIC-MODEL](../requirements/integration/px4/magnetic-model.md) | PX4 module geographic magnetic reference |
| [R-PX4-OBSERVATION-HISTORY](../requirements/integration/px4/observation-history.md) | delayed observations and context |
| [R-PX4-ORIGIN-REBASE](../requirements/integration/px4/origin-rebasing.md) | Coordinated internal origin migration |
| [R-PX4-FRAME-OUTPUT](../requirements/integration/px4/output-frames.md) | geographic and rotation-variance output frames |
| [R-PX4-OUTPUT-PREDICTOR](../requirements/integration/px4/output-predictor.md) | current-time output tracking |
| [PX4-OWN](../requirements/integration/px4/ownership.md) | ownership and interfaces |
| [PX4-OUT](../requirements/integration/px4/publication.md) | output prediction and publication |
| [PX4-RT](../requirements/integration/px4/real-time.md) | real-time constraints |
| [R-PX4-SENSOR-POSITIONS](../requirements/integration/px4/sensor-positions.md) | sensor and output reference points |
| [R-PX4-STATUS](../requirements/integration/px4/status.md) | confidence and failure reporting |
| [PX4-TIME](../requirements/integration/px4/timestamps.md) | timestamps and bounded history |

## Replay

| Requirement | Behavior |
|---|---|
| [R-REPLAY-GEODESY](../requirements/integration/replay/geodesy.md) | Replay geodetic positions and vector frames |
| [R-REPLAY-GNSS-GATING](../requirements/integration/replay/gnss-gating.md) | Replay GNSS gating |
| [R-REPLAY-GNSS-LIFECYCLE](../requirements/integration/replay/gnss-lifecycle.md) | Replay GNSS lifecycle |
| [R-REPLAY-GNSS-QUALITY](../requirements/integration/replay/gnss-quality.md) | Replay GNSS quality |
| [R-REPLAY-GRAVITY-CONDITIONS](../requirements/integration/replay/gravity-conditions.md) | Replay condition sources (host demo) |
| [R-REPLAY-GRAVITY-SAMPLING](../requirements/integration/replay/gravity-sampling.md) | Replay sampling and tuning |
| [R-REPLAY-BIAS](../requirements/integration/replay/imu-bias.md) | Replay bias-learning binding |
| [R-REPLAY-KITTI](../requirements/integration/replay/kitti-session.md) | Segmented KITTI navigation replay |
| [R-REPLAY-MAGNETIC-FIELD](../requirements/integration/replay/magnetic-field.md) | Replay magnetic field checks |
| [R-REPLAY-MAGNETIC-LIFECYCLE](../requirements/integration/replay/magnetic-lifecycle.md) | Replay magnetic lifecycle |
| [R-REPLAY-MAGNETIC-MODEL](../requirements/integration/replay/magnetic-model.md) | Replay geographic magnetic model |
| [R-REPLAY-MAGNETIC-OBSERVATION](../requirements/integration/replay/magnetic-observation.md) | Replay magnetic observations |
| [R-REPLAY-SESSION](../requirements/integration/replay/session.md) | Recorded sensors through an INS session |

## Legacy reference headings

These former document headings identify reference scopes, not additional active
requirements. Follow the owners below; the scopes are not interchangeable.

| Former heading | Canonical owners |
|---|---|
| `PX4-TIME-BUFFER` | [R-RING-BUFFER](../requirements/runtime/ring-buffer.md) owns storage; [PX4-TIME](../requirements/integration/px4/timestamps.md) owns caller/history use; [PX4-RT](../requirements/integration/px4/real-time.md) owns resource acceptance. |
| `PX4-TIME-IMU` | [R-PX4-IMU-HISTORY](../requirements/integration/px4/imu-history.md) |
| `PX4-TIME-OUTPUT` | [R-PX4-OUTPUT-PREDICTOR](../requirements/integration/px4/output-predictor.md) |
| `PX4-TIME-OBSERVATIONS` | [R-PX4-OBSERVATION-HISTORY](../requirements/integration/px4/observation-history.md) |
| `PX4-TIME-LIVE` | [R-PX4-DELAYED-FUSION](../requirements/integration/px4/delayed-fusion.md), with [PX4-EXEC](../requirements/integration/px4/execution.md) and [PX4-OUT](../requirements/integration/px4/publication.md). |


## Design and acceptance

- PX4: [module design](../architecture/px4-module.md),
  [deployment profile](../profiles/px4-sih-250hz.md) and
  [operating/test guide](../../../integrations/px4/README.md).
- Replay: [session acceptance](../verification/replay-session-tests.md) and
  [validation-data guide](../../guides/validation-data.md).
- [Cross-owner acceptance plans](../verification/README.md#composition-and-platform-acceptance)
  retain native bindings and unresolved physical/target partitions separately.
