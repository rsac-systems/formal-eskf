# PX4-LIFE: initialization, failure and shutdown

**ID:** `PX4-LIFE`

**Status:** Approved

**Applies to:** Single-instance PX4 INS module; linked deployment profile bounds apply.

**Parent:** [SW-PX4](../../software/px4-estimation.md).

**Uses:** [R-INS-INITIALIZATION](../../runtime/ins-initialization.md).

## Basis

[PX4 module architecture](../../../architecture/px4-module.md) identifies the pinned reference, project adaptations and scope.

## Required behavior

The startup description below is the existing strict profile. For the
[staged target](../../../profiles/staged-ins.md), use
[R-INS-STARTUP](../../runtime/ins-startup.md) instead: missing GNSS, barometer or
heading shall not block an otherwise qualified IMU seed and attitude service.
The configured estimator remains one full INS; source qualification and output
capabilities shall not restart it or switch its state dimension. Fault, shutdown
and callback transaction boundaries below remain applicable.

Startup validates the complete configuration and prepares storage, subscriptions
and publications. Alignment qualifies the required sensors, initializes the
filter and synchronizes the output predictor/history before valid output begins.
The portable bootstrap owns stationary accumulation and initial numerical values;
the adapter supplies qualified receiver/context data, external magnetic lookup,
frame/datum setup and publication timing. Preserve receiver-format startup speed
metrics and gauss-valued magnetic accumulation.
No diagnostic or controller may observe a partially initialized estimate.
Changing numerical, timing, capacity or source-selection configuration requires
stop/restart in this baseline; sensor metadata changes follow their source
contracts rather than silently reconfiguring the estimator.

Sensor rejection, source timeout and estimator failure are distinct:

- Rejection leaves that numerical operation's estimate unchanged and does not
  acknowledge fusion. Other permitted aiding may continue.
- Source timeout updates that source's lifecycle and the affected validity;
  it does not by itself reset the entire estimator.
- Numerical failure, an IMU source event that cannot satisfy
  [R-IMU-SOURCE](../../runtime/imu/source-change.md), or loss of required integration
  history latches an estimator fault. An admitted identity/calibration change
  follows that contract's continuation and affected-bias reset; the metadata
  change alone is not a restart condition. Stop further valid
  estimate publication, report the fault and require an explicit restart.

A callback is not a transaction across all sensors. Earlier successful updates
and an attitude already published before a later failure cannot be rolled back.
That attitude describes its recorded epoch and prior completed feedback; no
later publication may claim the failed fusion succeeded. Fault/age reporting
and downstream timestamp checks must make stale output unusable.

On shutdown, stop accepting callbacks, cancel scheduled work, synchronize with
in-flight work and diagnostic readers, then release resources. No callback or
reader may retain access after the estimator is destroyed.

The module's stop command requests cooperative exit and explicitly wakes the
work item. Its administrative wait is bounded to approximately five seconds on
the OS monotonic clock, independently of paused simulation time. Timeout or a
lifecycle-lock error returns failure without deleting the owner, clearing its
handle or permitting a replacement. Status identifies a requested stop as
`stopping`. Safe writer cleanup may complete later; a permanently blocked owner
requires external intervention. An earlier stop waiter must not stop or wait
for a replacement instance after the requested lifetime has ended.

The pinned POSIX timer cancellation used for destruction shall join any active
callout and its subsequent accesses to the retained timer entry. Removing a
queued timer alone is insufficient. The owner unregisters input callbacks,
joins timer dispatch without holding the module-reader lock, removes pending
work, then destroys under that reader lock. Normal numerical callbacks acquire
no new lifecycle-wait lock. This host mechanism is not MCU qualification.
