# PX4 Staged INS Consumer Acceptance

**Status:** Draft

**Scope:** [R-PX4-STATUS](../requirements/integration/px4/status.md),
[R-PX4-GRAVITY](../requirements/integration/px4/gravity-aiding.md),
[R-PX4-IMU-BIAS](../requirements/integration/px4/imu-bias.md),
[R-PX4-MAGNETIC-MODEL](../requirements/integration/px4/magnetic-model.md),
[R-PX4-FRAME-OUTPUT](../requirements/integration/px4/output-frames.md),
[R-INS-CAPABILITIES](../requirements/runtime/ins-capabilities.md) and
[R-INS-ATTACHMENT](../requirements/runtime/ins-attachment.md).

**Level / purpose:** Adapter integration, actual consumer and system regression.
Portable policy/algebra tests remain in [staged INS tests](staged-ins-tests.md).

**Profiles:** Pinned PX4 v1.16.2
`54f0455ffcd755534539a7cf33a09a20bf71d29d`, PX4-matrix binary64 INS and the
[250 Hz profile](../profiles/px4-sih-250hz.md), with the staged target explicitly
identified in the build/settings evidence. Freeze Commander parameters, vehicle
type, selected manual/navigation modes and actual topic/consumer revisions.

**Setup:** Feed deterministic calibrated sensor and delayed land/context records
through the production module. Observe real uORB messages and run the pinned
Commander and multicopter attitude-control consumers for mode/reset decisions.
A module-only mock of those consumers is insufficient. Use known input timing,
truth and publication/reset logs; capture snapshots before/after every event.
No real vehicle is required for host/SITL consumer checks, but those checks do not
establish hardware behavior or physical sensor fidelity.

**Regression:** Required before staged PX4 integration acceptance and whenever
upstream schemas/consumer behavior, source eligibility, frames, reset delivery,
output validity or temporal policy change. Run alongside the portable family;
retain standalone strict-startup component tests under their own contract.
The production module uses the staged session; it has no parallel strict-startup path.

## Cases

| Case ID | Name | Requirement / clause | Conditions, inputs and action | Expected result and oracle | Executable test |
|---|---|---|---|---|---|
| TC-R-PX4-STATUS-STAGED-01 | Support indoor tilt-only manual control | R-PX4-STATUS, staged mapping | Cold start without GNSS/heading/baro; admit real IMU refinement and request the declared manual attitude mode through actual Commander/consumer. | Qualified attitude/current epoch published, absolute heading and navigation unavailable; missing heading alone is not a blanket preflight veto. Verify actual consumer acceptance and control response; no disabled checks or forced health bits. | `staged_consumers`: tilt-only service and actual manual attitude control |
| TC-R-PX4-STATUS-STAGED-02 | Refuse unsupported navigation modes | R-PX4-STATUS; R-INS-CAPABILITIES | Request modes needing position/velocity/heading under each missing capability, then supply prerequisites; vary consumer accuracy parameters around their actual boundaries. | Commander applies its own mode thresholds, recovery hysteresis and exceptions; runtime does not duplicate them. No admission from sensor presence, fake-small P or candidate origin alone. Mode matrix fixed in the fixture. | `staged_consumers`: Stabilized/Altitude/Position transitions; accuracy-threshold combinations remain pending |
| TC-R-PX4-STATUS-STAGED-03 | Map vertical and heading facts honestly | R-PX4-STATUS, field mapping; R-PX4-FRAME-OUTPUT | Relative height only, referenced/unreferenced yaw, independently admitted vertical velocity and unavailable MSL; tilted correlated P at its delayed epoch; inspect synchronized topic snapshots. | Preserve portable facts and PX4 local-Z compatibility OR separately; correct local-level variance before attachment without geometry, geographic mapping after attachment, true heading-control field and unknown diagnostics. No relative baro height presented as MSL or terrain clearance. | `staged_consumers`, `confidence_capabilities`, `navigation_covariance_frame`: relative height, independent facts and covariance/output mapping |
| TC-R-PX4-STATUS-STAGED-04 | Expire sources without expiring supported attitude | R-PX4-STATUS; R-INS-CONTINUITY | Real source loss/recovery and numerical intervention, with distinct receipt/fusion/output clocks; then no IMU, stale output and genuine required-history/numerical faults. | Independent correct withdrawals, no fabricated successful-fusion time, honest reset/fault diagnostics. Current publication cannot hide stale samples; actual consumers react to invalid/stale outputs under unchanged rules. | `staged_consumers`, `confidence_capabilities`, `staged_stack_budget`: real source loss/recovery, fault/stale withdrawal and numerical intervention |
| TC-R-PX4-STATUS-STAGED-05 | Consume first-attachment reset events | R-PX4-STATUS; R-INS-ATTACHMENT | Start with relative yaw and valid local height, then qualified GNSS/North; include nonzero yaw offset, lever arm, delayed/current histories and a real height correction. | Correct topic frames/reference, continuous Z for pure reference change and genuine net reset deltas/counters exactly once. Actual controller/setpoint handling follows the pinned reset contract; no unexplained physical control-error jump. | `staged_consumers`: one real heading reset consumed by the pinned controller; portable attachment/history tests bind the transaction separately |
| TC-R-PX4-STATUS-STAGED-06 | Keep publication atomic on attachment failure | R-PX4-STATUS; R-INS-ATTACHMENT | Fail each preparation stage; retain previous publications; retry after valid sources/history and perform a subsequent ordinary rebase. | No mixed-frame topics, partial new capability or leaked reset count; successful retry publishes one coherent event, later rebasing retains fixed consumer reference. | `staged_attachment_failure`: five injected participants, real uORB preservation and coherent retry; `origin_failure` separately covers ordinary rebasing |
| TC-R-PX4-GRAVITY-STAGED-01 | Bind real pre-alignment gravity inputs | R-PX4-GRAVITY; R-PX4-IMU-BIAS; R-INS-STARTUP | Real module collection/refinement with invalid/rest/clipped contexts, differing integration periods, gravity disabled and horizontal aiding starting/stopping. | No circular tilt guard or invented alignment; production sampling/weight/bias permissions and accepted-correction counters match the portable contract at the actual delayed epoch. | `staged_consumers`, `gravity_conditions`, `gravity_history`, `gravity_periods_and_bias`, `gravity_failure`, `gravity_in_run`: real refinement plus explicit owner fixtures |
| TC-R-PX4-MAGNETIC-MODEL-STAGED-01 | Obtain initial declination before geographic attachment | R-PX4-MAGNETIC-MODEL; R-INS-ATTACHMENT | Qualified GNSS candidate with unavailable INS XY/origin, good/bad/missing provider values and magnetic observations; repeat attempts and then attach. | Bounded lookup at the actual qualified candidate, explicit frame/time provenance, no nonexistent-frame conversion or valid navigation from lookup alone; coherent adoption and normal post-attachment lookup rules. | `staged_consumers`, `polar_heading_unavailable`, `magnetic_model_lookup`, `magnetic_reference_change`: real candidate lookup and source/reference fixtures |
| TC-R-PX4-STATUS-STAGED-07 | Bound staged execution and recovery costs | PX4-RT, existing resource contract; R-INS-ATTACHMENT | Max admitted history occupancy and enabled sources, numerical-guard sweep, attachment success/failure, diagnostics and source recovery on the declared target/build. | Static allocation and bounded work; measure complete call-chain stack, memory and scheduling response against the existing target budget. Host-only or unavailable target evidence is explicitly limited/Blocked, not a WCET pass. | `staged_stack_budget`: actual module guard/recovery execution under the SITL stack reservation; complete high-water/target timing qualification remains pending |
| TC-R-PX4-STATUS-STAGED-08 | Recover from an airborne GNSS interruption | R-PX4-STATUS; R-INS-CAPABILITIES; PX4-VERIFY | Default SIH multicopter, normal hover, actual GNSS publisher stop/start. | Independent truth, capability/fusion transitions, Commander fallback and coherent reset notifications; detailed criteria below. | `tests/system/px4/run.py --scenario gnss-recovery`, then `analyze.py` |

## SIH GNSS interruption and recovery

`TC-R-PX4-STATUS-STAGED-08` extends STATUS-STAGED-04 through the running PX4
Commander and controller. Use the pinned multicopter SIH build, the repository's
default deployment configuration, normal arming and a fresh parameter store.
This case does not change estimator thresholds or disable health checks.

The executable entry is
`tests/system/px4/run.py --scenario gnss-recovery`; independent ULog
assessment is `tests/system/px4/analyze.py`. The scenario establishes
a 5 m hover, records a 5 s baseline, stops `sensor_gps_sim` for 10 s, restarts it
and observes 40 s of recovery. IMU, magnetometer and barometer remain enabled.
All durations use simulation time; wall-clock limits detect a stalled run.

Required observations and predeclared acceptance:

- Prove the fault occurred: GNSS samples exist before/after and are absent from
  the interior of the commanded outage, in both raw `sensor_gps` and selected
  `vehicle_gps_position` delivery. IMU, magnetic and barometric input streams must
  continue across the assessment; an unintended multi-sensor outage is not this
  case. The outage starts airborne in OFFBOARD.
- In this healthy, fixed-IMU scenario, match each logged sensor bias to
  status and status flags on both fusion and publication clocks. Require
  the same nonzero device IDs as the IMU, valid finite accelerometer and
  gyro estimates and finite nonnegative variances. No magnetic bias is
  estimated. A valid estimate need not be stable or saved by VehicleIMU.
- Keep attitude/current-output samples finite and fresh, with no numerical fault.
  Current local-position, attitude and odometry sample age at publication must
  be nonnegative and at most the profile's 100 ms output-age bound.
  Output and truth streams must cover the assessment interval without gaps over
  0.5 s. Periodic Commander/failsafe/land reports have a separate 2 s freshness
  bound and may contain same-tick events; their timestamps must not go backwards.
  Require sample clocks for local position, odometry, attitude and their truth
  references. Pair every logged local-position and odometry sample one-to-one.
  Both odometry frames must be NED. Available position and velocity components
  must equal their local counterparts. Require finite nonnegative variances and
  preserve NaN for unavailable odometry values and variances per R-PX4-STATUS.
  For each available group, the squared local accuracy (eph, epv, evh, evv)
  must agree with the sum of horizontal variances or the vertical variance.
  Allow overlapping binary32 rounding intervals for the separately published
  quantities. This checks publication consistency only. Missing streams,
  invalid clocks or insufficient truth fail assessment.
- Withdraw horizontal validity and stop GNSS position/velocity fusion during
  the outage. For the default profile, assess withdrawal at 6--9 s and fusion
  stop at 8--9 s after stopping GNSS, allowing the declared delayed horizon.
- Record paired module status snapshots during baseline (5 s), late outage
  (3 s after waiting 7 s) and settled recovery (5 s after waiting 35 s).
  Require increasing snapshot times inside each stage and one session throughout.
  Applied GNSS position and velocity counts must each increase during baseline
  and recovery, remain unchanged during late outage and never decrease between
  stages. Resets and fusion flags alone do not demonstrate a correction.
- Observe Commander's navigation-loss failsafe and Altitude response while
  airborne with default `COM_OBL_RC_ACT=0`, `COM_POSCTL_NAVL=0`,
  `COM_OF_LOSS_T=1`, `COM_FAIL_ACT_T=5` and the harness's `COM_RC_IN_MODE=4`.
  PX4's `OffboardChecks` also sets `offboard_control_signal_lost` when a required
  position estimate is invalid. Verify continued reception using the actual
  `offboard_control_mode` topic, not by requiring that flag to remain clear.
  The pinned fallback chain is Offboard -> Position -> Altitude when horizontal
  position is unavailable and altitude service remains. Check the complete
  published mode/health timeline, holding discrete states until their next
  publication rather than interpolating them. After Commander declares position
  invalid, allow 520 ms for the first response: one 500 ms periodic status
  publication plus the scenario's 20 ms logger interval. This is a scoped
  observation allowance, not a scheduler or WCET guarantee. Require a real
  airborne Altitude fallback during the outage and continued failsafe response
  while position remains invalid; a single matching sample is insufficient.
  After fallback, an armed return to position OFFBOARD must wait for both
  `local_position_invalid` and `offboard_control_signal_lost` to clear. Local
  estimator validity alone does not establish Commander eligibility.
  Landing, descending or disarming during recovery is allowed; restoration of
  GNSS does not require automatic return to OFFBOARD. The logger can miss
  transitions shorter than its recording interval; no lossless event claim is made.
- Restore real GNSS fusion and valid horizontal navigation by the final 5 s
  recovery window. Inspect one published recovery event per horizontal
  position/velocity counter and cross-topic reset agreement. One publication
  may aggregate several real reset operations, including changes in mapped
  output axes; its counter increment is not necessarily one. Check the net
  published reset delta against adjacent output samples: residual below 0.1 m
  or 0.1 m/s with sample spacing at most 50 ms, allowing intervening prediction
  and feedback in this hover case. This is a regression bound, not a general
  numerical bound or proof of individual reset operations. Do not fabricate
  qualification, reset flags or successful fusion timestamps in the driver.
- In the baseline and final recovery window, require position RMSE below 1.5 m
  and velocity RMSE below 0.5 m/s against independent SIH truth. Throughout the
  assessment interval, retain the existing attitude RMSE below 5 degrees,
  maximum below 15 degrees and quaternion norm error below 1e-5. These are SIH
  regression bounds, not a deployment accuracy claim.
  Report position and velocity peak errors and sample times over the fixed
  baseline, outage and final recovery windows, including withdrawn outputs.
  Separately report the worst valid 3D sample over the full interval, its
  horizontal reset context, most recent selected GNSS delivery and time
  unavailable. Hold validity to the next sample. No position or velocity peak
  limit is specified. Accuracy during withdrawal is unqualified.

Use geographic references to relate local origins, never fit away estimation
error. Retain raw logs, installed package/configuration, binary and test hashes,
PX4 changes, event epochs and every failed check. Offline negative controls must
reject absent or frozen streams, mismatched axes, units or times, skipped
correction progress, one-sided variance inflation, unsuccessful injection,
missing withdrawal or recovery, numerical faults and reset disagreement.
Preserve quaternion sign equivalence. Matching inflation on both topics and
single-sample spikes below the RMSE limits must remain visible in diagnostics.

The consumer oracle follows the pinned
[OffboardChecks](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/commander/HealthAndArmingChecks/checks/offboardCheck.cpp)
and [failsafe mode selection](https://github.com/PX4/PX4-Autopilot/blob/54f0455ffcd755534539a7cf33a09a20bf71d29d/src/modules/commander/failsafe/failsafe.cpp),
not a mode inferred from a successful test run. Odometry unknown-value semantics
and aggregate reset notifications retain the existing R-PX4-STATUS/PX4-OUT contract.

Landing after the assessment window is cleanup. Contact physics remains outside
this case; the square-flight scenario retains its original landing criterion.
This finite scenario is not broad disturbance, hardware, WCET or proof acceptance.

## Gaps and exclusions

Native functions are in [ModuleTest.cpp](../../../tests/integration/px4/ModuleTest.cpp);
the SIH case has the separate executable binding above.
Bindings cover the stated finite partitions; they do not close every combination
in the conditions column. Complete consumer accuracy/hysteresis combinations
and full target resource qualification remain pending. Module publication wiring
alone is not consumer acceptance. Historical strict-startup/SIH evidence does not
satisfy these staged cases. Target checks use
[PX4-RT](../requirements/integration/px4/real-time.md); unmeasured hardware remains
an evidence gap. Flight-dynamics truth, broad disturbance envelopes, safety
allocation, simulator contact defects and certification are not closed here.

Before execution acceptance, pin the exact modes/parameters, fixture events,
controller-error oracle and numerical tolerances. If a pinned consumer cannot
support tilt-only service with truthful existing fields, record the incompatibility
and return it for design review; do not patch the controller, suppress arming
checks or fabricate healthy status to pass.

## Review

Draft acceptance specification with scoped executable bindings. Run identities,
artifacts and outcomes belong to execution evidence under the [test standard](testing.md), not this specification. Keep these
planned integration cases separate from the executable core/runtime runner totals.

## Current consumer binding

[ModuleTest.cpp](../../../tests/integration/px4/ModuleTest.cpp) runs the pinned
`EstimatorChecks`, `ModeChecks` and `MulticopterAttitudeControl` implementations,
linked from the external PX4 checkout. It supplies real module/uORB output and a
separate calibrated-rate producer. The isolated estimator/mode checks use the
actual rotary-wing mode requirements and single-estimator selection; they are not
a pass of every Commander arming check or hardware sensor check.

The real sequence starts without GNSS/mag/baro, then admits magnetic heading,
relative barometer altitude and full GNSS navigation. It removes GNSS/mag while
retaining IMU/barometer, restores them and finally withholds IMU. At each stage,
actual estimator/mode consumers check Stabilized, Altitude and Position eligibility
with truthful module outputs; relative height does not imply initialized velocity
or MSL. Reset consumption is a partial STATUS-STAGED-05 binding. Source-return
and output-age steps do not qualify every Commander recovery/accuracy boundary.

The attachment-failure fixture retains real qualified sources/history and explicitly
removes the existing geographic attachment to isolate candidate preparation.
Invalid geometry, covariance, height owner, history epoch and output geometry
are injected independently. It compares actual attitude/local/global/odometry
messages at the same sample epoch, removes only the injected fault and retries.
This is a transaction/publication test, not another cold-start trajectory or a
claim that uORB provides an atomic multi-topic transport.

The bounded-stack host fixture keeps the persistent module outside the worker
stack, then executes the production call chain under the configured 60 KiB SITL
reservation. It drains real observations, imposes a declared positive-semidefinite
numerical-prior increment, exercises translation/heading guards and restores real
aiding. This is an execution witness for that build/path, not a stack high-water
measurement, proof of every call path, ARM/STM32 bound or WCET qualification.

The pinned host patch applies a heading reset to the retained manual yaw lock
before generating the next setpoint. The fixture requires no reset-induced yaw
rate on that first update or the next. `consumer_manual_heading` separately
checks locked/unlocked and late-start modes, missed publications, counter rollover
and external/manual transitions. This is a consumer-ordering regression, not
physical flight qualification. See the [pinned consumer adaptation](../../../apps/px4/README.md#heading-reset-consumer).
