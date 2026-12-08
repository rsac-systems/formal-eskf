# PX4 Integration Acceptance

**Status:** Draft

**Scope:** SW-PX4 and its 23 child contracts; single-instance PX4 INS.

**Level / purpose:** Integration / regression, with separate system and target allocations.

**Reference:** PX4 v1.16.2
`54f0455ffcd755534539a7cf33a09a20bf71d29d`, including the project's recorded PX4 patch.

**Owner:** [T-26](../../roadmap.md#t-26), with configuration coverage under T-25,
scorer controls under T-12/T-29, system qualification under T-15/T-16, and target
resources under T-49/T-50. The I/S/Q labels below are local planning references,
not replacements for requirement IDs, existing TC IDs or roadmap IDs.

## Acceptance scope

Retain useful existing tests, make their scope and execution selectable, then
complete the actual input -> module -> output -> consumer paths. Do not rewrite
portable core/runtime numerical tests or use their counts as integration coverage.
Implement the 18 integration families in the order below, followed by the six
system scenarios. Target qualification remains a separate three-part allocation.

Every numbered row below is an acceptance work unit containing the listed
partitions. Several rows reuse existing TC families; one row is not necessarily
one new executable test. There are 91 such units across the 18 integration
families, six system scenarios and three separate qualification allocations.
This allocation is not a coverage percentage or a count of missing tests.

## Scope and boundaries

The scope is the existing single-instance, staged INS application in
[apps/px4](../../../apps/px4/README.md), with PX4 Matrix and binary64 local state.
The numerical core retains this project's formulation, Joseph correction,
quaternion convention, error coordinates and checked transactions. Test the
documented PX4 adaptations; do not demand bit-identical EKF2 estimates.

| Level | Real production boundary | Permitted substitution | What a pass establishes |
|---|---|---|---|
| Deterministic integration | Packaged module, real uORB, portable session and pinned consumers | Controlled clock/timer dispatch; documented dependency-failure injection; explicit isolated state setup for boundary tests | Contract behavior under exact declared event sequences |
| Scheduled integration | Actual PX4 work queue, subscriptions, start/stop/status and readers | Controlled sensor publishers; isolated process for destructive faults | Scheduling/lifetime composition on the tested host, not embedded deadlines |
| SITL system | SIH sensors, module, Commander, controllers and dynamics | Named simulator faults with independently verified delivery effects | Closed-loop software behavior in that simulator/profile |
| Target/physical qualification | Selected board, producer, load and independent truth | Declared HIL/physical stimuli | Only that target/envelope and its measured limits |

The module has six sensor/context inputs (`vehicle_imu`, `vehicle_gps_position`,
`vehicle_magnetometer`, optional `vehicle_air_data`, `vehicle_land_detected`,
`vehicle_status`), one `parameter_update` input, a WMM service, and seven estimate
topics: attitude, local position, global position, odometry, estimator status,
status flags and sensor bias. The CLI/snapshot, package/configuration and platform
lifecycle are additional interfaces. Each is allocated below.

Excluded capabilities are multi-estimator selection, implementing GNSS blending,
terrain/rangefinder, optical flow, external vision, airspeed, magnetic-bias/3D
estimation, fixed-wing navigation qualification and new binary32 PX4 deployment.
Upstream selected/blended GNSS metadata and fixed-wing ground-effect inhibition
are still in scope. Missing capabilities must remain unavailable in outputs.
Lean/ESBMC and the paused T-48 numerical work are not execution prerequisites for
this test-design task and are not resumed by this plan.

## Existing bindings and retained gaps

The [module fixture](../../../tests/integration/px4/ModuleTest.cpp) already
contains useful real-uORB, geometry, reset, failure and consumer checks. Its
executable partition count is not a requirement-coverage denominator. Execution
records remain separate from this design.

| Finding from source inspection | Treatment |
|---|---|
| Executable partitions have stable selectors, isolated process state and assertion-result delivery. Unknown selectors/options fail before execution. | Retain unique assertions and canonical TC bindings; the selector registry is not a requirement-coverage denominator. |
| Common-suite applicability for accumulation, barometer OFF and alternate direct rates remains incomplete. Unselected runs report a gap; explicit smoke selectors remain available. | I-07 must qualify and register all applicable common cases. A successful smoke branch cannot represent the rest of that build. |
| `navigation_tick` and `fuse_mag` call internal phases; some helpers seed qualification/permissions directly. | Retain as isolated composition checks; add real ingress/Run paths for claims about admission, phase ordering and source qualification. Mark setup accesses explicitly. |
| `input_decoding`, `innovation_reporting` and several other cases are operation-level tests inside the module executable. | Keep their useful assertions, label their level; do not count them as complete sensor-to-consumer tests. Moving files is secondary to preserving assertions. |
| `portable_session_equivalence` uses the same decoders and runtime on both sides. | Retain as adapter-sequencing differential evidence; it is not an independent oracle for decoding or filter equations. |
| Native fixture does not start the work-queue manager; normal mutex/reader shutdown is tested separately with controlled dispatch. | Add actual scheduled lifecycle tests. Existing results do not qualify queue interference or forced-stop lifetime. |
| Actual Commander checks, attitude/position controllers, land detector and VehicleIMU are linked. Some consumer inputs are deliberately fabricated boundary candidates. | Retain predicate tests, then connect actual module-produced messages for complete-chain claims. Do not replace these consumers with local policy copies. |
| Default `tick()` publishes most sensors every IMU tick and relies on admission rate limits. | Add independently scheduled 250 Hz IMU, 20 Hz GNSS, 100 Hz magnetic and 200 Hz barometer streams, then jitter/burst partitions. Keep overload tests separately. |
| Packaging/build checks, offline SITL scorer tests and core PX4-backend tests have their own runners. | Reuse them at their respective levels, rather than claiming estimator coverage from installer/scorer success. |
| Real SIH square flight and airborne GNSS recovery exist. | Retain them. Only the GNSS recovery case currently has its detailed retained contract and independent recovery assessment; inspect each extension's oracle before reuse. |
| SIH GPS sets MSL and ellipsoid altitude to the same value. | Use independent nonzero-separation fixtures for datum/sign/attachment tests. SIH flight alone cannot expose those mistakes. |
| GitHub CI has native/tool/static/sanitizer/Lean jobs but no actual PX4 build/module/SITL job. | Add a bounded PX4 integration lane after local selection/registration is trustworthy; system and target tests have separate scheduling. |

### Contract precedence

The staged startup, source continuation, accumulated-IMU and live GNSS contracts
supersede only their explicitly allocated parts of the initial deployment profile.
Retain requirement IDs and approval states. An actual conflict between code and an
adopted contract requires resolution; do not relabel it as editorial cleanup or
change a test expectation to match production.

## Common test design

- Fresh PX4 process/parameter store for independently selected integration cases;
  explicitly reset or retire uORB data, counters and model state between declared
  in-process subcases. Test single-case and combined execution for leakage.
- Default setup uses real cold start and admitted history. Private setup is allowed
  only for named fault/limit partitions, followed by real production operations.
  A helper must not set success/readiness to bypass the behavior under test.
- Record raw sample, publication, arrival, frozen selection, delayed filter and
  current-output epochs independently. An integer chronological ledger computes
  expected admission/selection; it must not call production history helpers.
- Every strict/inclusive limit gets below/equal/above partitions in its actual
  representation (one microsecond or adjacent scalar). Use asymmetric vectors,
  nonzero offsets, nontrivial rotations and correlated PSD priors where relevant.
- Exact flags/counts/epochs and promised preservation use exact comparisons.
  Geometry uses independent long-double/reference-library evaluation plus the
  declared binary32 wire-rounding budget. Expected values must not call the helper
  under test. Reuse justified existing tolerances; unresolved new numerical bounds
  are reviewed before that case can pass, never fitted to observed output.
- Assert progress before a fault, actual injection delivery, the intended branch,
  immediate effects, retained effects and recovery. A final finite value alone is
  insufficient. State/P checks respect per-stage commits, not whole-callback rollback.
- Each selected case produces its stable ID, readable name, profile and result,
  with green `[Pass]`, red `[Fail]`, and explicit non-pass for blocked/not-applicable
  partitions. Missing/duplicate/unregistered required executions fail completion.
- Assertions and failure exit codes remain effective in both Debug and Release.
  Qualify discovery, selection and result handling with deliberate failing cases;
  a successful process with no selected assertions cannot count as a pass.
- Record source/patch/package/binary/configuration hashes, compiler flags, effective
  parameters, clocks, assertions, logs and exit status. A stale binary or missing
  stream cannot inherit an earlier pass. Keep failed attempts; logs stay in `output/`.

## Integration families

Within each family, `Existing` identifies useful candidate evidence, not blanket
completion of every row. The implementation review must bind each required partition
to its actual assertion and profile. Existing canonical TC IDs remain authoritative;
new cases receive IDs only when adopted, without duplicating delegated cases.

### I-01 — Package, build and effective configuration

**Contracts:** PX4-CONFIG, PX4-LIFE, PX4-RT; R-NAV-CONFIG.
**Reuse:** TC-PX4-SENSOR-INPUT-03 and the navigation-configuration family.
**Existing:** `test_package.py`, Kconfig tests, `startup_parameters`,
`timing_parameters`, `sensor_position_parameters`, `gnss_controls`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 01.1 | Export to a standalone directory; install, repeat, update and remove owned files in disposable pinned PX4 checkouts. | Manifest hashes match; repeat is idempotent; unrelated/local/conflicting files survive rejected installation unchanged. Retain wrong-revision and tampered-package cases. |
| 01.2 | Build flight binary and optional test executable from that export, outside the source checkout. Inspect actual compile commands. | Identical algorithm definitions in every module/test TU; C++20, no fast math/contraction/exceptions/RTTI as specified; no tests in flight link; no hidden source-tree dependency; warnings fail the build. |
| 01.3 | Set each startup parameter to valid/default/boundary/invalid values, including delay conversion, history capacity, declination and mounting positions. | Validation completes before usable callback operation; invalid requests fail startup without a valid estimate. Read back effective typed settings, not only generated text. |
| 01.4 | Supply saved GNSS masks, build defaults and conflicting live requests; repeat accepted request and send an invalid pair. | Saved/live precedence follows the contract; rejection preserves the complete effective pair and identity. Configuration ID/revision describes accepted settings, not storage arrival. |
| 01.5 | Change restart-only timing/extrinsics/declination/gravity settings during operation; stop/start afterward. | Current session/history unchanged; new instance validates and adopts settings. Live GNSS exception does not accidentally reload other fields. |

**Executable bindings:** `test_package.py` owns 01.1; its optional `--build-dir`
checks own 01.2 and build the actual exported/installed package. Retain the existing
Kconfig dependency/invalid-selection tests. `PX4.configuration_boundaries` binds
01.3 (direct-250 parameter bounds, exact and next-representable floating limits,
fresh instances and callback registration); `PX4.configuration_precedence` binds
01.4 (defaults, saved overrides, accepted/idempotent/invalid live pairs and effective
identity); `PX4.configuration_restart` binds 01.5 (frozen settings and replacement
instance). Existing `PX4.gnss_controls` retains deferred-owner and active-fusion
checks. These are partitions of the reused canonical families, not new TC IDs.
Real CLI restart belongs to I-02; alternate-rate common execution belongs to I-07.

### I-02 — Lifecycle and startup resource failures

**Contracts:** PX4-LIFE, PX4-OWN, PX4-OUT, PX4-RT.
**Existing:** `resource_failures`, `publication_preparation`, `diagnostic_shutdown`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 02.1 | Real CLI start/status/duplicate-start/stop/status/restart with a fresh parameter store and input publishers. | One instance/writer, valid object/task ownership; repeated commands cannot create a second estimate or use a destroyed owner. Restart requires fresh seed/warmup. |
| 02.2 | Inject module allocation, each perf allocation, mutex initialization and callback registration failure separately. | Startup fails, resources/callbacks are released, no usable output; subsequent clean startup works. Registration failure needs a real dependency seam, not an invented init return value. |
| 02.3 | Fail preparation of each of the seven topics, including first-write allocation. | No fabricated valid startup estimate; short-circuited preparation and cleanup are safe; no stale healthy topic is refreshed on retry. |
| 02.4 | Stop with populated histories, pending aiding/model phase and a diagnostic reader; restart with new source identities. | No callback/reader survives destruction; no old qualification, watermark, reset delta or deferred event is adopted by the new session. Real scheduled contention belongs also to I-18. |

The adopted lifecycle cases are bound in
[LifecycleTest.cpp](../../../tests/integration/px4/LifecycleTest.cpp):

| Case ID | Unit | Executable partitions |
|---|---|---|
| TC-PX4-LIFE-01 | 02.1 | `PX4.lifecycle_commands`: real ModuleBase CLI, one owner, duplicate start, normal stop/status and restart with a new IMU identity. |
| TC-PX4-LIFE-02 | 02.2 | `PX4.lifecycle_resources`: module allocation, each named perf counter, diagnostics mutex and actual uORB callback-registration dependency; cleanup and successful retry. |
| TC-PX4-LIFE-03 | 02.3 | `PX4.lifecycle_publication.*` and `PX4.lifecycle_first_write.*`: each of seven topics, cold first-write allocator failure, no callback/seed, resource cleanup and invalid startup record on retry. Existing `PX4.publication_preparation` checks all seven invalid message layouts. |
| TC-PX4-LIFE-04 | 02.4 | `PX4.lifecycle_commands`: qualified/fusing session, 54 retained IMU records, pending observations and actual lifecycle-lock contention during cleanup; replacement is cold. |

Normal CLI shutdown dispatch is controlled here. The cleanup-lock probe confirms
that owner deletion actually waits while a diagnostic reader holds the existing
PX4 lifecycle guard; it does not replace that mutex. WMM lookup and fusion completion
are synchronous within `Run`, so no independently suspended model request exists
between callbacks. Stopping during scheduled in-flight work, queue interference
and forced timeout remain I-18. Allocator failure targets only the selected topic's
real first data write; successful uORB storage from another case cannot hide that
partition because each selector starts a fresh process.

### I-03 — Input field, unit and provenance binding

**Contracts:** PX4-TIME, R-PX4-IMU-HISTORY, R-PX4-OBSERVATION-HISTORY,
R-PX4-GNSS-QUALITY, R-PX4-MAGNETIC-AIDING, R-HEIGHT-FUSION.
**Reuse:** TC-PX4-SENSOR-INPUT-01; TC-R-HEIGHT-FUSION-BARO-01.
**Existing:** `input_decoding`, `gaps_and_periods`, `barometric_input`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 03.1 | Publish real vehicle_imu with distinct axes/signs, separate angle/velocity durations, different sample/publication/arrival times, IDs and calibration counters. | Correct FRD increments reach admitted current/delayed paths once; no second rotation, duration swap or sample-time fallback to timestamp/UTC. |
| 03.2 | Publish GNSS with distinct lat/lon, N/E/D velocities, nonzero ellipsoid-minus-MSL separation, non-equal hdop/vdop, accuracy fields and spoofing enums. | Degrees/metres/stddev semantics, hypot PDOP, velocity validity and MULTIPLE spoofing mapping reach quality/noise/height correctly. Zero physical ID is not fabricated or rejected solely for a valid selected blend. |
| 03.3 | Publish asymmetric gauss magnetometer vectors and changed IDs/calibration. | Exactly one gauss-to-microtesla conversion; body axes/signs and source identity survive buffering and selection. |
| 03.4 | Run actual VehicleAirData pressure/QNH producer and feed its output to the module; include ordinary supplied-altitude ingress separately. | Metres admitted once, pressure is not fused again; source/epoch preserved. QNH-only changes do not invent calibration/rebase events. Scalar converter tests remain separate. |
| 03.5 | Independently update land/status and create zero/future/stale producer timestamps. | Recorded known-at context retains provenance; no unknown input becomes rest or alignment permission. Ground-effect-specific defaults remain confined to I-12. |

[InputTest.cpp](../../../tests/integration/px4/InputTest.cpp) binds units 03.1,
03.2, 03.3 and 03.5 to `PX4.input_imu`, `PX4.input_gnss`,
`PX4.input_magnetic` and `PX4.input_context` under TC-PX4-SENSOR-INPUT-01.
All enter through real uORB and `Run`, then inspect admitted/selected records and
their actual consumers. The GNSS case checks quality failure bits and the 47 m
height-datum separation; numerical correction/noise binding continues in I-08.
`PX4.input_decoding` retains the zero-sample-time rejection partition.

Unit 03.4 extends TC-R-HEIGHT-FUSION-BARO-01 with `PX4.input_air_data`:
the pinned `VehicleAirData` producer runs at its 20 Hz default with bounded,
varying pressure, followed by actual module admission. A double-precision
standard-atmosphere calculation checks its altitude within 0.02 m, allowing
binary32 producer rounding. This is a unit/conversion oracle, not atmospheric
accuracy qualification. A QNH-only change retains calibration/generation and
does not invent an origin reset. Existing `PX4.barometric_input` retains ordinary
supplied-altitude ingress and delayed source recovery.

### I-04 — Time, selection and delayed execution

**Contracts:** PX4-TIME, PX4-EXEC, R-PX4-IMU-HISTORY,
R-PX4-OBSERVATION-HISTORY, R-PX4-DELAYED-FUSION, R-PX4-OUTPUT-PREDICTOR.
**Reuse:** TC-PX4-SENSOR-INPUT-01/02, TC-R-PX4-STATUS-DIAG-01.
**Existing:** `delayed_pipeline`, `gaps_and_periods`, `interval_boundaries`,
`delayed_source_changes`, `portable_session_equivalence`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 04.1 | Cold seed, fill exactly the derived history length, then wrap more than twice. Default: 54 real 4 ms records. | First main epoch is seed+4 ms, current epoch seed+216 ms; lag 212 ms thereafter. No duplicate seed/history, skipped main step or feedback at a different epoch. Recompute for selected profile. |
| 04.2 | Distinct sample, residual delay and mean-period half-offset; vary mean after admission. | Selection time equals the independently calculated frozen value, once. No double EKF2 110 ms subtraction or retrospective retiming. |
| 04.3 | 20 Hz GNSS with 250 Hz IMU; add phase offsets, bounded jitter, a late-but-admissible packet and a future-to-fusion packet. | Ordinary 50 ms GNSS spacing is usable; a future observation waits. Latest eligible selection/age is determined by the ledger, not by IMU frequency alone. |
| 04.4 | Burst multiple same-source records, duplicates/regressions, empty-queue duplicates and full observation queues. | At most one newest eligible event/source/step; superseded/expired/lost events counted separately; no replay as fresh evidence. GNSS velocity/position/height share one event. |
| 04.5 | Ground/air/rest transitions straddle the fusion horizon; supply new context after an older measurement arrived. | Each policy receives its declared event-time or delayed-IMU context; newest wall context cannot retroactively authorize fusion. Missing context is not positive evidence. |
| 04.6 | Gaps at 200/201 us discrepancy and the 50 ms direct-input limit; no IMU at output-age boundary; full-history loss or epoch mismatch. | Holds replay in identical main/output order but create no gravity/health/rest evidence. Backup expires output at 100 ms without prediction; unsupported loss faults rather than silently catching up. |
| 04.7 | Deliver several uORB updates before Run, including unchanged timestamps and source changes; interleave timer and input callbacks. | Generation loss is distinct from measured-time gaps/admission rejection. One callback's bounded work cannot drain an unbounded backlog or process an interval twice. |

[TimingTest.cpp](../../../tests/integration/px4/TimingTest.cpp) extends
TC-PX4-SENSOR-INPUT-01/02 and the timing/loss portion of TC-R-PX4-STATUS-DIAG-01:

| Units | Selectors / independent oracle |
|---|---|
| 04.1 | `PX4.timing_history`: integer seed/fill/wrap ledger and matching feedback/acknowledgment epochs. |
| 04.2 | `PX4.timing_offsets`: 7 ms residual delay plus the admission-time half period; later admitted period changes actually change the mean. |
| 04.3, 04.5 | `PX4.timing_gnss_schedule`: 24 independent 20 Hz events with bounded arrival jitter, pending/selected ledger, delayed rest/takeoff context and empty-queue duplicate/regression rejection. |
| 04.4, 04.6 | `PX4.timing_burst`: five real observations during one admitted 50 ms IMU gap, newest eligible selection, supersession and no synthetic gravity/rest evidence. |
| 04.4 | `PX4.timing_overflow`: explicit two-slot storage-fault injection; `PX4.timing_age.*`: retained-epoch fault at 99999/100000/100001 us to check caller expiry accounting. Neither represents an ordinary supported-profile loss. |
| 04.6 | `PX4.timing_expiry`, `timing_gap_fault`, `timing_history_fault`: wall-age equality, unsupported 50001 us gap and corrupted pending history epoch. `PX4.gaps_and_periods` retains 200/201 us and overlap boundaries. |
| 04.7 | `PX4.timing_transport`: real one-slot uORB coalescing, unchanged timestamps, latest identity and interleaved no-input callback. |

These cases preserve per-stage commits: a late observation-history mismatch can
retain a preceding successful prediction, but cannot complete feedback/history
acknowledgment or advertise healthy output. The supported timing/storage envelope
normally keeps newly admitted observations ahead of fusion; exceptional retained
storage/epoch partitions are declared injections, not naturally reproduced
deployment failures. I-07 allocates alternate-profile execution.

### I-05 — Staged startup, partial service and first attachment

**Contracts:** PX4-LIFE, PX4-OUT, R-PX4-STATUS and staged R-INS-STARTUP/
CAPABILITIES/CONTINUITY/ATTACHMENT.
**Reuse:** TC-R-PX4-STATUS-STAGED-01 through -06, gravity/model staged cases.
**Existing:** `startup`, `staged_consumers`, `staged_attachment_failure`,
`polar_heading_unavailable`, `staged_stack_budget`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 05.1 | Cold IMU-only start; invalid/clipped/high-dynamics seed then qualifying data, gravity/ZUPT variants. | Seeding is distinct from tilt refinement/history readiness. Only actual supported attitude appears; no GNSS/magnetic/barometric placeholders or small-P shortcut. |
| 05.2 | Add heading, relative barometer and GNSS in different orders, including velocity-only GNSS. | Capabilities become available independently. Relative yaw is not North, relative height is not MSL, velocity is not an invented position origin. Same full INS continues. |
| 05.3 | Start local service, then admit qualified GNSS candidate and WMM/heading with nonzero yaw/height/lever arm and unequal epochs. | First attachment uses a coherent candidate, preserves supported local height for a reference-only change and reports actual resets once. No circular need for already-valid XY to obtain initial model heading. |
| 05.4 | Fail geometry/P/height/history/output preparation during attachment; retry after removing only the injected fault. | All transaction participants/reset records remain consistent; no partial new reference or healthy capability leaks. Earlier independent stages retain their commits. |
| 05.5 | Lose each source, combine GNSS+mag loss, maintain IMU/baro, then recover and finally stop IMU. | Capability degradation/recovery follows evidence, not covariance size alone. Numerical continuity does not masquerade as real aiding; source return does not restart the full INS. Actual consumers are checked in I-15. |

The staged family in [ModuleTest.cpp](../../../tests/integration/px4/ModuleTest.cpp)
extends the existing TC-R-PX4-STATUS-STAGED cases without changing their IDs:

- `PX4.staged_seed.*` covers nonfinite, clipped, rotating and free-fall input,
  deferred seed, explicit nonzero priors and subsequent real gravity refinement.
- `PX4.staged_order.*` covers heading-first, barometer/GNSS-first and velocity-only
  acquisition. Nonzero magnetic East, sensor lever arms and a 47 m height-datum
  separation prevent identity-frame coincidences. An independent ECEF/rotation
  oracle checks the first IMU origin to 1e-5 m for this binary64 fixture, not a
  global accuracy claim. Source/main/output epochs remain distinct.
- `PX4.staged_outage.*` covers each aiding source and combined GNSS/magnetic loss,
  independent retained capabilities, actual recovery and final IMU expiry.
- `PX4.staged_attachment_failure` retains the declared transaction injections and
  retry, with complete nominal/P and every committed output-history payload checked
  after failure. Real publication/reset comparisons remain in that case.
- `PX4.staged_consumers` retains actual Commander/controller acceptance and one-time
  heading-reset delivery; `PX4.polar_heading_unavailable` retains weak-field refusal.

These are controlled native source schedules, not physical motion or flight
qualification. I-07 owns the gravity/ZUPT and alternate-profile build allocation;
I-15 owns the broader consumer mode/reset matrix.

### I-06 — IMU source, clipping and bias protection composition

**Contracts:** R-PX4-IMU-HISTORY, R-PX4-IMU-BIAS, R-PX4-DELAYED-FUSION,
R-IMU-SOURCE and the linked health/noise/bias requirements.
**Reuse:** TC-PX4-SENSOR-INPUT-02 and the existing runtime IMU families.
**Existing:** `imu_source_continuation`, `admission`, `fault`, helper/native suites.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 06.1 | Change accel/gyro/both IDs and calibration counters, unchanged metadata, A-B-A and counter wrap, with populated delayed history. | Only affected bias/P blocks reset before current propagation; old records keep provenance; unaffected blocks preserved; no invented pose reset or whole-session restart. |
| 06.2 | Combine a source change with invalid time/payload, gap and later-stage failure. | Admission/reset precedence and stage commits follow the owner contract; no double reset when old history later reaches fusion. Invalid input does not obtain continuation immunity. |
| 06.3 | Startup versus running accel clipping per axis; gyro clipping; undefined bits; clear flags afterward. | Valid running accel clipping reaches noise/learning/health; initialization/gyro/undefined failures follow their stricter rules. Noise restoration is not latched incorrectly. |
| 06.4 | High force/rate and preceding/current vertical-health fault, separate durations, fresh/stale rest; real and held intervals. | Correct prior/current health order; same six bias permissions reach all admitted corrections; held gaps create no peaks/clipping evidence. Limiting follows successful updates, not rejections. |
| 06.5 | Construct distinguishable prior bias variances around process-noise thresholds; then real recovery. | Actual predictor receives correct per-sample variances/density scaling and suppression/release. Unrelated noise remains unchanged; fault rejects the operation without false progress. |

The direct-250 bindings in [ImuTest.cpp](../../../tests/integration/px4/ImuTest.cpp)
exercise the actual module ingress and delayed prediction:

- `PX4.imu_reset.*` checks all selected bias/P blocks, the complementary frame,
  retained source provenance and controller reset counters at a deliberately
  injected later output failure. The ingress reset remains committed.
- `PX4.imu_change.*` combines replacement identity with invalid time, payload,
  clipping, gap or consumed reset variance. Failed admission/reset cannot commit
  a handoff. Reset-variance corruption is an explicit post-configuration fault
  injection, not an accepted parameter or an assertion that reset validates P.
- `PX4.imu_source_history` covers calibration-counter wrap and a held interval,
  then drains old/new history without resetting the replacement bias twice.
  `PX4.imu_source_continuation` retains actual IDs/calibration, A-B-A, unchanged
  metadata and successful publication checks.
- `PX4.imu_clipping_health` exercises every defined accel mask through uORB,
  independent gyro permission, real clipping-count recovery and expiry of rest.
- `PX4.imu_noise.*` checks every mask and the preceding vertical fault, with
  below/equal/above bias thresholds on distinct axes. Explicitly selected noise
  feeds an independent invocation of the core; a later selection fault exposes
  the prediction boundary. This verifies caller policy and wiring, not an
  independent derivation of the core equations. Bias increments also have a
  separate `density * dt` oracle (absolute tolerance 1e-14 in squared bias units).
- `PX4.imu_noise_recovery` checks normal Run suppression/release/restoration;
  `PX4.imu_peaks_and_holds` checks separate IMU durations, decaying peaks,
  high-dynamics permissions, held-gap exclusion and prior/current health order.
- `PX4.imu_health_order` in ModuleTest.cpp uses real GNSS/barometer height outliers
  and recovery: the new health verdict affects the next prediction's permissions.
  Existing magnetic, gravity and navigation/height correction cases retain bias
  forwarding and post-success limiting checks; I-08 through I-11 add their sensor
  lifecycle/fusion partitions. Alternate mode allocation belongs to I-07.

### I-07 — Direct-rate and accumulated-IMU profiles

**Contracts:** PX4-CONFIG/PX4-EXEC/PX4-TIME, R-NAV-RATE, R-IMU-ACCUMULATION.
**Reuse:** TC-PX4-SENSOR-INPUT-03, TC-R-IMU-ACCUMULATION-05/06, navigation-rate family.
**Existing:** `direct_rate_profile`, `accumulated_profile`, portable aggregate tests.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 07.1 | Separate 250/400/500 Hz direct packages with their actual configured periods, capacities, coefficients and noise. | Every admitted input reaches current propagation; each ready direct interval produces one main prediction. History coverage/output-age constraints hold at period boundaries, not only at nominal rate. |
| 07.2 | 250 Hz input with explicit 10 ms requested aggregate mode; noncommuting turns, changing force, unequal periods and jitter. | Current output advances per input; main P/F work occurs once per emitted aggregate and never on raw-only ticks. Actual duration and prior-frame convention match the independent aggregate reference. |
| 07.3 | Aggregate partial group across source change, held gap, clipping, reset/rebase and missing feedback endpoint. | Correct group discard/retention and provenance; no unmarked mixed-source aggregate, duplicate sample or false gravity observation. Exercise real Run, not only accumulator unit tests. |
| 07.4 | Run common startup/output/fault/consumer cases in every applicable mode; reject missing effective-noise or unsupported combinations. | Explicit case/profile manifest exposes omissions. No early-return smoke pass substitutes for common acceptance; experimental modes remain unqualified for new hardware/noise processes. |

**Executable allocation:** the registry distinguishes common cases, direct-only,
aggregate-only and reference-250 partitions. `--list` exposes inapplicable selectors;
explicitly requesting one is an error, not a successful empty body. Reference-250
partitions retain exact default timing/configuration witnesses. They are not the
alternate-profile acceptance substitute. Common obligations bind as follows:

| Units | Selectors / oracle and scope |
|---|---|
| 07.1, 07.2 | `profile_timing.nominal/minimum/maximum/jitter`: independent chronological endpoint ledger, configured capacity, effective noise, one main prediction per selected interval and unchanged P on raw-only callbacks. |
| 07.2, 07.3 | `profile_aggregate_motion`: independent PX4 rotation-matrix composition/force transport, separate duration sums, clipping union, real-input count and source/hold provenance. Excluded groups cannot increment real gravity sampling. Absolute rotation/force residual bounds are 1e-11 for the declared small-motion fixture, not a physical integration-error budget. |
| 07.3 | `profile_partial.reset/rebase`: actual unfinished group, session reset/rebase transaction, unchanged body-frame accumulator and subsequent Run/feedback/acknowledgment. The reset is explicitly invoked at its owner boundary; sensor-triggered reset paths remain in their sensor families. |
| 07.3 | `profile_source`, `imu_change.*`: real source-event ingress, invalid handoff preservation and no second bias reset when retained history drains. `profile_fault.feedback` removes a retained endpoint tag; it must fail without claiming feedback completion. |
| 07.4 | `lifecycle_*`, `staged_seed.*`, `staged_order.*`, `staged_outage.*`, `staged_attachment_failure`, `staged_consumers`: actual CLI/resources, staged service, source recovery, transaction preservation and pinned consumer calls. Physical durations are retained across rates. |
| 07.4 | `profile_output`, `publication_preparation`, `profile_fault.ingress/feedback`: current/delayed publication epochs, navigation/status cadence, first publication failures, expiry and terminal fault preservation. `input_decoding` retains schema/unit mapping. |

`direct_rate_profile` and `accumulated_profile` also run by default only in their
applicable binaries; they do not replace the common cases. The checked-in
`test-400hz.config`, `test-500hz.config` and `test-aggregate.config` are synthetic
host test configurations. Kconfig tests retain invalid/missing aggregate-noise and
unsupported-combination rejection. Feature-option branches remain allocated to
their respective I-families in the profile table below.

**Heading-reset consumer contract:** `staged_consumers` retains the original
first-heading sequence in direct and aggregate profiles. The pinned host patch
starts without a locked yaw target and transforms retained manual yaw/StickYaw
state before new setpoint generation. A target first created from the reset attitude must not receive that
delta again. Both the first consumed update and the following zero-stick update
retain the physical heading; no artificial readiness delay is used.

`consumer_manual_heading` exercises locked/unlocked yaw, late start, skipped
publications, counter rollover, external-to-manual entry, disabled-to-enabled
control and nonzero yaw stick at the actual controller boundary. Skipped counters
exercise counter detection with the supplied delta; they do not claim to recover
reset deltas absent from messages. `consumer_heading.older/equal/newer` retains
the external setpoint timestamp rule: transform only a target older than the
current attitude. Repeated metadata cannot apply the same delta twice.

This narrow controller-order patch is an explicit exception to the unchanged
consumer baseline; gains, topics, counter format, ESKF equations and external
target adaptation remain unchanged. The distinct `heading_good_for_control`
mapping is still not EKF2's final in-flight magnetic-alignment predicate; this
repair does not add terrain/magnetic states or claim that readiness equivalence.

### I-08 — GNSS quality, controls and recovery

**Contracts:** R-PX4-GNSS-QUALITY, R-PX4-OBSERVATION-HISTORY, R-PX4-STATUS;
R-GNSS-CONTROL/QUALITY/FUSION.
**Reuse:** TC-R-GNSS-CONTROL-05/06/07/08 and staged source-loss cases.
**Existing:** `gnss_controls`, `navigation_*`, `delayed_source_changes`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 08.1 | Drive each of ten quality checks through real selected messages and historical rest/air context; vary enabled mask, missing/invalid data and recovery time. | Mandatory validity never disabled; exact failure bits and qualification timing. No health from rejected/duplicate/rate-limited packets. Use the current default 10 s initial/>1 s recovery policy. |
| 08.2 | All eight fusion masks; all ten individual check bits; invalid/reserved bits; live pair while owner boundary unavailable. | Complete request applied once at the permitted boundary; independent groups and effective readback. No restart, partial application or forced quality reset merely from mask editing. |
| 08.3 | Upstream A/B/blended-zero/A receiver identity on one selected stream; bad replacement data and actual stream-discontinuity fixture separately. | Physical provenance preserved; same logical stream retains generation/quality subject to ordinary checks. Actual replacement invalidates old generation. No adapter-side receiver blending is invented. |
| 08.4 | One selected event: acceptable velocity, rejected position, acceptable height; repeat with other group rejection and late numerical failure. | Velocity -> position -> health -> height uses latest committed priors and the same provenance. Rejection does not undo prior success or reject independent groups. |
| 08.5 | Noise floors/caps and Down variance multiplier at boundaries; nonzero mounting/rate during normal fusion and each recovery reset. | Correct sigma-to-variance and antenna-to-IMU preprocessing precedes gating/reset; no duplicate compensation. Independent selected-observation oracle. |
| 08.6 | Quality failure versus publisher outage versus repeated innovation rejection; return valid samples and disable/re-enable controls. | Independent receipt/quality/fusion/validity clocks: dead reckoning, 5 s usability and configured 7 s lifecycle remain distinct; real reset/correction provenance and no horizontal progress from height. |

**Executable allocation:** `GnssTest.cpp` drives real selected GNSS messages,
historical land context, module Run and session fusion in the reference direct-250
profile. It does not inject qualification or fusion verdicts.

| Units | Selectors / oracle and scope |
|---|---|
| 08.1 | `gnss_quality.<check>.enabled/disabled` covers all ten checks, independent failure bits and in-air clearing of stationary checks. `gnss_mandatory.*` covers bad fix, missing velocity, malformed geography/DOP and invalid consumed numbers with optional checks disabled. `gnss_quality.initial/recovery` selects actual samples at the strict 10 s / 1 s boundaries. I-04 timing cases retain duplicate/stale/rate-limited admission coverage. |
| 08.2 | `gnss_controls` drives all eight fusion masks, individual quality bits, rejected complete requests and deferred owner-boundary application through real parameter notifications. |
| 08.3 | `gnss_quality.source_recovery`, `gnss_controls`, `delayed_source_changes`: physical A/B/blend/A continuity, bad replacement data and ordinary recovery. Genuine logical replacement is explicitly supplied at the session admission boundary; the adapter does not invent a second upstream stream. |
| 08.4 | `gnss_groups.position_rejected/velocity_rejected` observes ordered evaluations of one real selected event and independent correction progress. `gnss_groups.late_failure` injects an indefinite position covariance block immediately before Run: actual velocity correction commits, the subsequent position solve fails and height work stops. This is corruption containment, not admission of non-PSD covariance. `navigation_fusion.*` retains cross-covariance/bias-permission checks at the fusion-owner boundary. |
| 08.5 | `gnss_noise.*` applies actual live disable/re-enable requests, receiver sigmas at/below/above floors and the cap, then checks reset covariance: squared sigmas, the specified sum of horizontal variances, and the Down velocity multiplier. `mounting_reset` uses distinct configured IMU/antenna positions and an independent finite-difference rotation oracle during re-entry. Per-group reset receipts distinguish GNSS resets from other resets that also increment output counters. `rotating_sensor_geometry` retains initial reset and ordinary correction geometry at the owner boundary. |
| 08.6 | `gnss_loss.outage/quality/innovation` distinguishes receipt, quality and correction clocks, 1 s dead reckoning, 5 s usability, 7 s stop/reset policy and recovery with real data. Stop reasons are checked at the transition; later waiting states need not retain the initiating reason. Live disable/re-enable is also exercised by `gnss_controls` and `gnss_noise.*`. |

Noise-reset covariance residuals use an absolute 1e-10 bound in their declared
variance units for the unchanged NED fixture. Rotating re-entry uses a 1e-6 s
central difference and 2e-7 m / m/s residual bounds, matching the existing rig
oracle. These are numerical fixture tolerances, not receiver accuracy claims.
The corrupted-covariance case does not qualify arbitrary fault recovery or prove
PSD preservation. Other-profile timing/startup acceptance remains in I-07.

### I-09 — Barometer, GNSS height and datum

**Contracts:** R-HEIGHT-FUSION, R-PX4-SENSOR-POSITIONS, PX4-OUT;
R-HEIGHT-AIDING/R-HEIGHT-DATUM/R-BAROMETRIC-ALTITUDE.
**Reuse:** TC-R-HEIGHT-FUSION-BARO-01..04, TC-R-HEIGHT-AIDING-BARO-12.
**Existing:** `barometric_*`, `height_*`, timing and geometry fixtures.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 09.1 | Barometer-only local start, later qualified GNSS with unequal MSL/ellipsoid altitude; both sources remain active. | Relative height first, genuine datum attachment later; correct Down sign, held separation and GNSS preference without treating terrain as altitude zero. |
| 09.2 | Default/nondefault delay/filter settings and barometer capacity; selected valid/invalid/duplicate packets around warmup. | Warmup derives from effective timing, not hardcoded 50/51 or reserved capacity; receipt is distinct from selection and correction. |
| 09.3 | GNSS loss -> barometer reference -> first unqualified GNSS -> qualified delayed recovery; inverse source loss and simultaneous outliers. | No reset from first arrival/average invented by the adapter; selected qualified event drives recovery. Independent altitude/variance/reset effects and fallback continuity. |
| 09.4 | Device/calibration switch across delayed horizon, invalid altitude flooding, receipt exactly 400 ms old, upstream QNH change/reversal. | Old generation cannot borrow new receipt; invalid traffic does not refresh it. Ordinary bias/gate/recovery only; no QNH-specific watcher or unreported reset. |
| 09.5 | Barometer OFF with IMU-only and GNSS starts; ON reset/output dependency failure with simultaneous earlier success. | No OFF subscription/work/dummy sample dependency; real ON transaction preserves failed participants and reports only committed resets. No claim of zero common storage. |

**Executable allocation:** the reference direct-250 package binds the following
partitions. `HeightTest.cpp` publishes real air-data/GNSS/context messages through
Run; the existing owner-boundary fault fixtures retain their explicitly narrower
scope. No fake source qualification is used by the new streaming fixtures.

| Units | Selectors / oracle and scope |
|---|---|
| 09.1 | `height_relative.upward/downward` checks actual opposite-sign Down residual/correction without an MSL or geographic datum. `staged_order.barometer_first` supplies barometer first, qualified GNSS before heading, then genuine attachment using unequal paired heights and a nonzero antenna lever arm. |
| 09.2 | `height_warmup.default/extended` checks the exact N/N+1 start boundary, independent LPF recurrence, frozen selected epoch, duplicate/nonfinite arrival exclusion and 128-slot storage independence. Effective delays of 200/239 ms produce N=50/60 at 4 ms; the extended case also sets 40 ms barometer delay. `timing_parameters` retains invalid/frozen parameter checks. |
| 09.3 | `height_loss.barometer/gnss` verifies continued independent height support. `barometric_gnss_recovery` checks the actual qualified delayed sample, IMU lever arm, reset variance and output counter after unqualified return. `height_outliers.opposed/falling` distinguishes ordinary rejection from the existing acceleration-fault exception: agreeing apparent-falling evidence permits a signed five-sigma bounded correction while preserving raw ratios greater than one. No new quality, gate or reset policy is introduced. |
| 09.4 | `height_source.device/calibration` replaces a source with old packets still queued, checks their retirement and delayed requalification. `barometric_input/receipt` checks invalid traffic and exact receipt expiry. `barometric_reference_change.*` checks QNH-like changes/reversals with either reference through ordinary bias/gate rules. |
| 09.5 | `test-barometer-off.config` allocates IMU startup/timing/fault/resource cases and `barometer_disabled`, which starts real GNSS height despite invalid air-data traffic. The latter observes zero barometer admission, receipt, warmup and fusion; the compiled class excludes its subscription. `height_transaction_failure/height_output_failure/height_combined_resets` retain explicit owner-boundary failure and reset-accounting fixtures; output failure preserves a preceding real GNSS velocity correction while rolling back the subsequent height transaction. `gnss_groups.late_failure` separately retains a real Run's earlier successful operation when later work fails. These are distinct transaction boundaries, not a whole-callback rollback claim. |

The relative-sign fixture uses a 1e-3 m residual allowance for its nearly
stationary two-metre step, not a barometer accuracy claim. LPF residuals use
1e-10 m; the bounded-innovation check uses 1e-12 m against the independently
calculated signed limit. Neither synthetic pressure changes nor an accepted
limited correction establish physical atmospheric/fault-detection accuracy.
Barometer OFF is allocated at direct-250; other OFF/rate combinations remain
explicit partial selections rather than an accepted full suite.

### I-10 — Magnetic aiding and WMM

**Contracts:** R-PX4-MAGNETIC-AIDING/MODEL, PX4-OUT, R-PX4-STATUS.
**Reuse:** TC-R-PX4-MAGNETIC-MODEL-STAGED-01; existing magnetic families.
**Existing:** `magnetic_*`, `heading_readiness`, `polar_heading_unavailable`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 10.1 | Actual qualified-candidate WMM lookup before attachment; later estimated-position lookup and dateline crossings. | Correct coordinates, degrees/gauss conversion and common frame; unavailable/invalid lookup preserves prior model; candidate lookup alone grants no heading. |
| 10.2 | Declination masks 0..3, zero/nonzero saved declination, WMM enabled/disabled and require-model check. | Correct geographic -> saved -> magnetic-north fallback; build exclusion cannot claim a model. Separate health model from observation heading field/revision. |
| 10.3 | Successful/failed lookup at exact attempt/adoption boundaries; health-only change versus geographic-heading revision. | Attempt throttling and adoption independent; no lookup on invalid sample; health-only update cannot create yaw reset. |
| 10.4 | Strength/inclination failures, weak horizontal field, inconsistent heading with/without horizontal excitation and GNSS activity. | Correct inhibition/recovery and full versus protected-tilt mode; no false numerical fault for an external bad field. Verify projected heading behavior through actual correction. |
| 10.5 | Missing/duplicate/stale magnetic data, ID/calibration replacement on ground/in air/unknown context; aided and unaided timeouts. | Correct alignment retention/loss, qualification/LPF handling and actual reset before resumed correction when required; never reset and correct the same sample twice. |
| 10.6 | Tilted/nonzero-offset heading reset and failing reset participant; next fast output then consumer. | Real quaternion/local-heading/odometry notifications once, actual body-point changes included; failure leaves reset participants intact. I-15 owns controller response. |

**Executable allocation:** [MagneticTest.cpp](../../../tests/integration/px4/MagneticTest.cpp)
adds real uORB/Run sequences and narrowly identified owner-boundary injections.
The table links these to retained magnetic cases in ModuleTest.cpp:

| Units | Selectors / oracle and scope |
|---|---|
| 10.1 | `magnetic_declination.*` obtains the first model from genuinely qualified GNSS before heading/attachment. `magnetic_lookup.*` distinguishes the retained estimate from a rejected incoming fix. `magnetic_provider_geometry` checks degree/gauss conversion and independently constructed ECEF/NED bases across the dateline. Normal provider calls use the pinned PX4 table; this is adapter wiring evidence, not WMM accuracy validation. |
| 10.2 | Eight `magnetic_declination.*` cases cover masks 0..3 with zero/nonzero saved declination. `test-wmm-off.config` repeats fallback selection with zero external calls. `magnetic_missing_model` supplies an unavailable external result: optional fallback permits compass service, required WMM inhibits it, and a later real lookup recovers through qualification/reset. Magnetic-north-only service cannot claim the true-North prerequisite for attachment. |
| 10.3 | `magnetic_lookup.success/unavailable` checks exact attempt equality, the next eligible sample, unchanged references and throttled retry. `test-wmm-throttle.config` sets a 5 s external attempt interval; `magnetic_adoption.*` injects a changed external declination and observes deferred 10 s adoption, separate health/observation revisions and actual reset permission. Existing `magnetic_model_lookup` retains invalid-sample/origin-trigger checks; native reference-policy tests own exact change-threshold partitions. |
| 10.4 | `magnetic_field.*` sends actual strength, inclination and horizontal-observability disturbances. Restored geometry alone does not clear an independently inconsistent heading latch. `magnetic_projection` isolates the production session correction caller with a nonzero-tilt prior and real field/lifecycle authorization; its Down-vector invariant distinguishes protected from full correction. `test-magnetic-full.config` compiles full correction, inclination checking and required WMM. Existing `magnetic_heading_history` supplies explicit aiding/excitation premises to the real owner phase; it does not simulate physical acceleration observability. |
| 10.5 | `magnetic_source_sequence.*` uses real ground/aided-air context and physical/calibration replacement, including distinct generation, alignment loss/retention and exactly one magnetic reset when required. It checks reset and correction never consume the same event twice. Aggregate output counters may also report independent navigation recovery. Existing `magnetic_input.*`, `magnetic_source.*`, `magnetic_outage.*` and `magnetic_timeout.*` retain isolated owner checks for invalid epochs, unknown/stale context and unaided/timeout branches. |
| 10.6 | `magnetic_tilted_reset` supplies tilted stationary force, nonzero body lever arm and real heading acquisition; it checks body-point reset effects, the next fast attitude delta, cadenced local/odometry counters and no repeated magnetic reset. `magnetic_reset_dependency` supplies replacement events to the real owner phase, faults the output participant through its checked API and checks preservation of nominal/P, all retained output payloads and reset counters. Existing `magnetic_failure.*` retains numerical failure coverage. Actual controller response remains I-15, including I-07 reset-order regressions. |

The external-function wrappers are test-link-only and normally delegate to the
pinned implementation. Only explicitly named unavailable/adoption cases inject
provider results. Model reference vectors use a 1e-10 microtesla comparison;
the projection invariant uses 1e-12 on a unit Down vector. The tilted-reset
publication comparison allows 2e-5 per quaternion coefficient for its intervening
stationary propagation and binary32 topic conversion. These are fixture criteria,
not sensor/model accuracy or flight-safety bounds. The three feature configs
allocate direct-250; unrelated default-only cases are marked inapplicable rather
than silently passing a different profile. Wider feature/rate combinations remain
separate acceptance work.

### I-11 — Gravity correction and optional stationary update

**Contracts:** R-PX4-GRAVITY, R-PX4-IMU-BIAS, R-PX4-STATUS; R-ZUPT.
**Reuse:** TC-R-PX4-GRAVITY-STAGED-01, TC-R-ZUPT-05.
**Existing:** `gravity_*`, `zero_velocity`; runtime ZUPT/sampling families.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 11.1 | Real delayed IMU with unequal dt/rotation, clipping, short gap and completed/partial ~10 ms gravity intervals. | Correct rotation-aware sample/duration and raw-force units; no held-data observation, clipped history leak or duplicate sample. |
| 11.2 | Gravity build OFF versus startup parameter OFF, pre-tilt alignment, high force/rest override and GNSS aiding start/stop. | Build and runtime-disable semantics remain distinct; no circular tilt gate. Eligibility follows real delayed rest/aiding, not covariance or last GNSS receipt alone. |
| 11.3 | Actual LandDetector produces at_rest, then departure/unknown/stale context and GNSS velocity becomes active. | ZUPT uses qualified delayed rest and its cadence; landed alone is insufficient; no navigation/heading capability from a manufactured source flag. Include genuine producer path beyond synthetic rest tests. |
| 11.4 | ZUPT ON/OFF, both tilt-dependent noise branches, gravity OFF + ZUPT ON and both OFF. | Correct initialization/refinement possibility and no hidden gravity dependency; disabled operation has no corrections; no threshold/initial-P changes to force convergence. |
| 11.5 | Numerical failure in gravity/ZUPT after preceding real aiding; subsequent status publication. | Actual commit counters and fault epoch; failed operation preserves its inputs and previous successful operations. Physical false-rest/hover accuracy is Q-03, not certified by these tests. |

**Executable allocation:**

| Units | Registered composition and oracle |
|---|---|
| 11.1 | `gravity_delayed_sample`: real uORB/Run with 4 ms gyro and 4.2 ms acceleration periods; independent long-double planar transport, two-sample/8.4 ms emissions and raw-force LPF, absolute numerical residual below 1e-10. This is a discrete sample-transport check, not physical integration accuracy. Existing `timing_burst`, `gravity_history`, `gravity_conditions.clipped` and I-07 `profile_aggregate_motion` retain gap, clipping and source-boundary coverage. |
| 11.2 | `gravity_startup.enabled/disabled`, existing `gravity_conditions.*` and `gravity_in_run.*`: compile exclusion versus startup request, pre-alignment refinement, high-force/rest eligibility and actual GNSS loss. `gravity_aiding_sequence` adds genuine GNSS recovery, lifecycle inhibition between receiver packets and concurrent barometer operation. |
| 11.3 | `gravity_rest.angular/vibration`: pinned MulticopterLandDetector consumes actual angular-velocity and selected IMU-status messages; its uORB at_rest publication reaches retained delayed context. Departure with landed still true, one-second producer recovery, stale context and new publication are checked. Controlled producer inputs do not establish physical stationary truth. |
| 11.4 | `gravity_startup.*` and `zero_velocity` run in the default, `test-gravity-off.config`, `test-zupt-off.config` and `test-gravity-zupt-off.config` direct-250 builds. Real seed priors remain unchanged; the static truth uses the staged profile's 60 s / 3 degree refinement criterion, not the default fixture's shorter 12 s window. Both ZUPT noise branches and strict 200 ms cadence are observed. With both refinement mechanisms unavailable, seed/history may proceed but attitude stays unavailable. |
| 11.5 | `gravity_late_failure.gravity/stationary`: a real delayed barometer correction precedes explicit fault injection. The gravity case calls the private sampling boundary with a nonfinite force; the stationary case splits actual adapter/session phases and supplies an invalid norm policy before actual completion/ZUPT. State/P, earlier height success, unchanged stationary success clock, one latched fault and invalid status publication are checked. These are declared phase-boundary injections, not spontaneous Run failures. |

Default-only whole-aiding scenarios keep their required sensor/configuration
premises. Alternate builds select explicit gravity/stationary and independent
profile cases; they do not claim the entire default suite. The seed family
also runs with both mechanisms excluded, requiring continued honest unaligned
operation after admission of a valid seed. Neither these host
cases nor earlier owner-boundary fixtures close Q-03 physical-model qualification
or the separate I-07 consumer-order acceptance.

### I-12 — Ground-effect producer-to-height path

**Contracts:** R-PX4-BARO-GROUND-EFFECT, R-HEIGHT-FUSION, R-PX4-STATUS.
**Reuse:** all 12 TC-PX4-BARO-GROUND-EFFECT cases, retaining their finer partitions.
**Existing:** `ground_effect_producer/binding/status_renewal/in_run/missing_context/disabled`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 12.1 | Real pinned LandDetector ramp-up, commanded versus measured descent, horizontal movement available/unavailable, valid/invalid distance. | Its actual request reaches module uORB and delayed policy. Do not infer proximity from our local Z or treat missing terrain as measured clearance. |
| 12.2 | Status/land disagree; one/both missing/stale; status-only update with cached fresh request; exact 3 s and selection/spacing limits. | Correct defaults/precedence and provenance; shift once; only a genuine admitted event renews; other policies' unknown context remains unchanged. |
| 12.3 | Positive/negative requests, zero/positive deadzone, landing/fixed-wing, exact 10 s hold, delayed/no-IMU ticks and restart. | Correct delayed hold/clear/expiry; no wall-time renewal or inherited request. Default OFF and excluded barometer cannot accidentally activate protection. |
| 12.4 | Barometric dips with GNSS present/absent, reference/source changes, outlier and vertical-acceleration exception. | Independent signed raw/applied residual and gate order; covariance/bias semantics preserved; named/packed flags agree. Physical benefit requires Q-03. |

**Executable allocation:**

| Units | Registered composition and oracle |
|---|---|
| 12.1 | Existing `ground_effect_producer.with_gnss/without_gnss` run the pinned MulticopterLandDetector and consume its actual uORB publication. The producer table distinguishes ramp-up, commanded/measured descent, horizontal availability/movement and distance validity. Synthetic inputs establish software composition, not physical near-ground efficacy. |
| 12.2 | `ground_effect_binding.*`, `ground_effect_status_renewal` and `ground_effect_missing_context` retain source precedence, exact 3 s freshness and unavailable/no-update distinctions. `ground_effect_admission` compares actual Run against an independent integer event ledger across ring wrap: 54 IMU slots, 50 protection slots, the pre-fusion lag, one frozen 2 ms shift, rate rejection, latest eligible selection and no callback retry. Portable admission cases retain exact spacing/age arithmetic boundaries; `ground_effect_timing` reuses the startup timing fixture with protection enabled, asserting 50/60 event slots for 200/239 ms delay and frozen running settings; `ground_effect_configuration` retains actual profile-to-correction binding. |
| 12.3 | `ground_effect_in_run` retains landing/fixed-wing and strict 10 s hold; `ground_effect_quiet_restart` separates frozen delayed policy from expired current output and checks pending-history/hold disposal on replacement. Explicit positive/zero-deadzone and barometer-excluded builds run their applicable partitions. `ground_effect_disabled` now checks both exclusion paths; neither admits protection work. |
| 12.4 | `ground_effect_residual.positive/negative/rejected` checks signed raw evidence, gate-before-deadzone, actual nonreference bias training, GNSS isolation and both mode flags. `ground_effect_limited` first establishes vertical-acceleration permission with real agreeing height innovations, then checks limit-before-deadzone on a positive outlier. `ground_effect_source.device/calibration` and `ground_effect_reference` retain protection through source replacement and GNSS loss/re-entry; the ordinary GNSS re-entry height reset remains required. The portable parent allocation owns the independent full covariance/Joseph oracle. |

**Resource acceptance:** `module_memory` reports complete module/session sizes,
separate retained history owners and the additional stack reservation. All
profiles retain the compiled whole-object assertion; the 250 Hz fixture also
checks the 64 KiB history-owner sum. The [SITL memory policy](../profiles/px4-sih-250hz.md#memory-accounting)
sets the justified development allowance and distinguishes it from target RAM.
`test-ground-effect.config` and `test-ground-zero.config` use the ordinary budget,
without a larger test-only allowance; `test-ground-no-baro.config` checks exclusion
of protection when barometer is disabled. The historical 848-byte excess is
resolved by the reviewed budget policy, not by storage reduction or an MCU
qualification claim. Q-01/Q-03 remain separate.

### I-13 — Seven-topic publication contract

**Contracts:** PX4-OUT, R-PX4-FRAME-OUTPUT, R-PX4-STATUS,
R-PX4-OUTPUT-PREDICTOR.
**Reuse:** TC-R-NAV-OUTPUT-01/03/04, staged-03, diagnostic-01/02/07.
**Existing:** `output_mapping/cadence`, `confidence_capabilities`,
`navigation_output_contract`, `navigation_covariance_frame`, `publication_preparation`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 13.1 | Distinct main/current attitudes, positions, biases, covariance and publication times; observe fast attitude before delayed update. | All seven topics use their own documented epochs; navigation after feedback is not required to equal the earlier attitude phase. No current-time covariance is invented. |
| 13.2 | Vary partial capabilities, missing frame/MSL/heading and independent vertical position/velocity. | Correct local-Z compatibility OR, global gates, reference NaNs/zero epoch, solution bits and unavailable odometry values; unsupported fields not healthy zero. |
| 13.3 | Correlated delayed covariance, tilted attitude and nonzero mounting offset; distinct newer output. | Independent full-block rotation for navigation uncertainty; body-local odometry orientation variance; no diagonal-only shortcut or mixing current R with old P. |
| 13.4 | Publish repeatedly without new measurement; vary sample cadence/status throttling; expire/fault then continue timer calls. | No fusion/filter/reset progress from reads; rate limit follows actual sample elapsed time (default navigation 12 ms at 4 ms ticks), fresh delivery cannot disguise stale estimate. |
| 13.5 | Fail each topic delivery after startup; remove subscribers; restart with retained old subscriber data. | Delivery errors counted distinctly from absence of subscribers; state not rolled back; no atomic multi-topic claim. Consumers use timestamp/validity when another topic is old. |

Implemented allocation:

| Unit | Production binding and discriminating checks |
|---|---|
| 13.1 | `output_delivery.*` reads all seven actual uORB records after `Run`; `output_read_only` separates sample and delivery epochs. Existing `output_mapping`, `profile_output` and `delayed_heading_reset` retain distinct current/main data, cadence and fast-attitude-before-feedback checks. |
| 13.2 | `output_missing_datum` checks MSL NaN/invalid with independent geographic and ellipsoid output. `output_vertical_mapping` tests all four height/vertical-velocity wire combinations. Existing `confidence_capabilities.*` now checks each odometry component/variance; `navigation_output_contract` retains absent reference and absent heading gates. Direct boundary inputs establish mapping, not physical source qualification; I-05/I-09 own real support transitions. |
| 13.3 | `output_covariance_blocks` supplies three correlated positive-definite blocks, a tilted delayed attitude, nonzero body offset and distinct newer predictor. Independent forward ECEF/NED bases rotate full blocks at the delayed body point. Double variance tolerance is 1e-10, published variance 4e-6 and standard deviation 2e-6 for this bounded fixture; body orientation diagonals retain exact binary32 casts. These numerical comparison budgets do not qualify geographic domains or physical accuracy. |
| 13.4 | `output_read_only` preserves nominal/P, current/delayed epochs, history size, fusion progress and nonzero reset records across repeated publication and expiry. Existing `output_cadence`, `profile_output`, stale/fault mapping and timing-expiry cases own real input cadence and timer withdrawal. |
| 13.5 | Seven `output_delivery.<topic>` cases fail the real uORB write boundary after startup: the failed record stays old, six other records advance, exactly one error is recorded, real prediction remains committed and the next due delivery recovers. `output_no_subscribers` exercises actual `Run` without ordinary subscribers. `output_restart_messages` keeps external subscriptions across owner destruction and checks invalid zero-epoch replacement records. |

The fixture uses real messages, storage, numerical producers and module methods
with controlled time/dispatch. Explicit publication-boundary priors are identified
in the tests; no atomic seven-topic transaction, current-time covariance or
flight/target qualification is claimed. I-07 consumer-order acceptance and I-12 memory acceptance remain separate
from these publication checks.

### I-14 — Reference points, geometry and internal origin migration

**Contracts:** R-PX4-SENSOR-POSITIONS, R-PX4-FRAME-OUTPUT,
R-PX4-ORIGIN-REBASE, PX4-OUT.
**Reuse:** TC-R-NAV-OUTPUT-01/02/03 and sensor-input reference-point allocation.
**Existing:** `rotating_sensor_geometry`, `body_reference_output`, `origin_*`,
`automatic_origin`, `dateline_output`, `ProjectionProbe`/`analyze_frame.py`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 14.1 | Zero/coincident/nonzero antenna/IMU/body offsets, tilt, gyro bias and rotation; compare startup, normal correction and reset. | Independent rotating-point derivative and ECEF geometry establish position/velocity/height signs and exactly-once compensation at each correct epoch. |
| 14.2 | Cross antimeridian both ways; ordinary/high admitted latitude, height/distance/angle boundaries, nonzero datum separation. | Fixed PX4 spherical XY/MSL-Z and geographic outputs match independent geodesy within predeclared budgets. Raw malformed geography rejected; computed longitude normalized without reset. |
| 14.3 | Explicit rebase after completed fusion, unequal main/current epochs, filled/wrapped histories, faults/LPFs and queued observations. | New origin is delayed estimated IMU point; full P/history/reference transport; external body pose/velocity and setpoint error invariant. Destination gravity refresh checked separately. |
| 14.4 | Candidate failure in state/P/heading/tilt/output histories; simultaneous real recovery reset. | No partial coordinate commit, consumed observation or artificial reset; prior real successful operations remain. Retry uses intact pre-event bundle. |
| 14.5 | Soft trigger/hard limit, exact dwell/retry, stale/distant datum and current-output span exceeding candidate envelope. | At most one eligible event; bounded retry, old-frame continuation within limits; correct capability withdrawal/restoration without fresh aiding fabricated. |
| 14.6 | Repeated rebases and originless/first-attachment alternatives with actual consumer topics. | Public ref_lat/lon/alt/time stay fixed after attachment, real resets remain distinct; no controller reference changes for an internal-only event. Fixed-map domain qualification remains Q-02. |

Implemented allocation:

| Unit | Production binding and discriminating checks |
|---|---|
| 14.1 | `rotating_sensor_geometry` differentiates tilted antenna/IMU point motion independently, including gyro bias, initial reset, regular correction and coincident installation. `body_reference_output` checks newer body output and same-step reset deltas. I-01/I-03 own actual mounting-parameter binding; I-08 retains reset/noise interaction. |
| 14.2 | `dateline_output` checks both computed longitude crossings through actual publication and WMM; `origin_admission` covers admitted geometry, distance/speed/datum edges and exact closed equatorial height limits with outward-millimetre rejection. Existing independent geodesy/projection grid checks remain finite numerical evidence, not Q-02 operating-domain qualification. |
| 14.3 | `origin_transaction` selects an independently constructed geographic IMU point, checks full `J P J^T` against known NED bases and checks every occupied predictor interval after ring wrap. Raw IMU and queued GNSS/magnetic/barometer/context representations stay untouched; heading force LPF rotates while height and vertical-health evidence remain unchanged. Gravity retains configured `[0,0,+g]` in the new frame, separately from frozen-point coordinate invariance. |
| 14.4 | `origin_failure.state/history/covariance/heading/tilt/output` asserts datum/epoch admission before injection and operation-specific failure status. Late-history failure proves earlier scratch entries were prepared, preserves committed owners and succeeds after repairing only the damaged entry. `origin_recovery_failure` uses a declared inactive velocity lifecycle and exhausted frame generation: actual qualified GNSS and `Run` commit a velocity reset before the coordinate candidate fails; repairing the frame candidate cannot replay that reset. The high-latitude geometry fixture supplies a declared heading reference, not WMM observability evidence. |
| 14.5 | `automatic_origin.distance/high_latitude`, `origin_retry`, `origin_current_span` and `origin_unavailable` retain actual callback eligibility, exact dwell/retry, angular span, stale datum and capability recovery checks. |
| 14.6 | `origin_consumer_continuity` publishes three distinct explicit frame events with a frozen current physical point and prior genuine reset record. The unmodified pinned position controller leaves its older setpoint unchanged; public reference, sample epoch and reset records persist. `navigation_output_contract` and staged attachment tests own the originless/first-attachment alternatives. |

Comparison budgets retain the [origin profile](../profiles/px4-origin-rebasing.md):
2e-7 m for retained history positions, 1e-10 m/s for velocity, 1e-12 for rotation
coefficients and 1e-10 for the covariance fixture. Published frozen position/error
uses 2e-6 m plus one binary32 ULP. Byte snapshots apply only to owners the event
must not write; candidate scratch may change on failure. Explicit priors and
injected corruption test transaction composition, not a physical flight or
concurrent scheduler. I-18 and Q-01/Q-02 retain those separate obligations.

### I-15 — Actual Commander and controller consumption

**Contracts:** R-PX4-STATUS, PX4-OUT/PX4-LIFE; staged and navigation-output plans.
**Reuse:** TC-R-PX4-STATUS-STAGED-01..06; TC-R-NAV-OUTPUT-02/04.
**Existing:** `staged_consumers` and `navigation_output_contract`; partial matrices.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 15.1 | Feed truthful module output into actual EstimatorChecks/ModeChecks for Stabilized, Altitude, Position and position Offboard requirements. | Allowed/denied modes follow pinned consumer prerequisites; no force arm, fake healthy fields or disabled checks. Full Commander/Offboard chain is also checked in S-02/S-03. |
| 15.2 | Accuracy just below/equal/above configured COM_POS_FS_EPH/COM_VEL_FS_EVH, previously valid versus invalid, 1 s recovery and 1 s message-age boundaries. | Actual consumer's strict comparison, 2.5x retained-valid accuracy threshold and probation apply. Prefer controlled module prior/output fixtures for exact edges; mark seeded P as setup, not realistic flight. |
| 15.3 | Genuine heading acquisition/reset with manual yaw lock and external attitude setpoints older/equal/newer than output. | Pinned attitude controller consumes the counter once; retain its known one-cycle manual yaw response and expected following-cycle recovery. Do not assert nonexistent zero impulse. |
| 15.4 | Real position/height/velocity/heading recovery resets, multiple same-update resets, 255->0 rollover, older/equal/newer setpoints. | Actual position controller adjusts the appropriate setpoint/filter once according to its timestamp rule; signed net deltas and component/aggregate counters match. Numerical mutation setup alone is not recovery evidence. |
| 15.5 | Source withdrawal, generic numerical/history fault, stale output and restart with fresh/old setpoints. | Consumer rejects unavailable/stale service and reacquires only its real prerequisites. Reading reset messages twice cannot double-adjust; internal rebase cannot trigger a controller reset. |

Implemented allocation (case suffixes below have the `PX4.` prefix):

| Unit | Binding and discriminating checks |
|---|---|
| 15.1 | `staged_consumers` runs actual EstimatorChecks, OffboardChecks and ModeChecks across tilt-only, relative altitude, navigation, source withdrawal and recovery. Position Offboard receives a real position request; an independent angular-rate topic supplies sensor health. No forced arming or healthy estimator fields are injected. The fixture's armed context selects in-flight checks, not full arming approval. |
| 15.2 | `consumer_accuracy.position/velocity` publishes the configured threshold's adjacent float values from declared covariance priors and checks strict versus 2.5x hysteresis through the actual consumer. Position/velocity Offboard uses the respective strict capability; manual Position uses relaxed position validity. A declared previous consumer failure epoch isolates the exact probation boundary; paused real output isolates the age boundary. |
| 15.3 | `staged_consumers` retains real manual heading acquisition; `consumer_manual_heading` covers the reset-order partitions above. `consumer_heading.older/equal/newer` delivers the actual magnetic acquisition reset to the pinned patched attitude controller with external target timestamps; only the older target rotates and a following update cannot rotate it again. |
| 15.4 | `consumer_recovery` withdraws real GNSS/barometer publishers, supplies an explicit drifting prior, then restores GNSS through qualification and delayed fusion. Actual position/height/velocity reset receipts and published deltas reach the pinned position controller. `consumer_reset_matrix` separately exercises owner transactions, same-epoch signed accumulation, byte-counter wrap, older/equal/newer/zero target timestamps and velocity-filter reset/deduplication. It does not substitute for sensor recovery. |
| 15.5 | `consumer_fault_restart` injects invalid IMU through Run, retains the terminal fault across good data, reconstructs the owner and requires real initialization. Actual Commander retains old valid attitude/local messages until its own age limit expires; fresh status invalidity is not an immediate withdrawal of those retained topics. `staged_consumers` covers source loss/staleness, while I-14's `origin_consumer_continuity` covers coordinate-only events. CLI resource ownership remains I-02; concurrent stop remains I-18. |

These cases are allocated to the direct/aggregate common profile group. Boundary
priors and controlled clock calls establish software consumption, not realistic
covariance evolution or full Commander scheduling. Reset comparisons use the
existing output budgets (2e-6 m, 2e-7 m/s, 1e-6 rad; quaternion dot residual
2e-6 for binary32 normalization). Equality/counter/unchanged-object checks remain
exact. The I-07 manual-heading repair has separate direct/aggregate cases; external
target acceptance does not repair it. S-02/S-03 retain the full system mode chain.

### I-16 — Diagnostics and external bias-calibration consumer

**Contracts:** R-PX4-STATUS, PX4-RT, R-BIAS-STABILITY; diagnostic reporting plan.
**Reuse:** TC-R-PX4-STATUS-DIAG-01..07; TC-R-BIAS-STABILITY-04.
**Existing:** `innovation_reporting`, `diagnostic_*`, `bias_confidence/stability`.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 16.1 | Real group corrections/rejections/resets/failures with signed unequal residuals and distinct observation/filter/publication epochs. | Convert residual sign once; preserve raw/applied/filtered meaning, valid NaNs and per-group provenance. Actual event clear -> measurement -> reset order; no filter update on publication. |
| 16.2 | A->B->A masks between publications, two-bit change, no-IMU expiry, fault and uint32/uint8 wrap. | Count completed comparison boundaries, not changed bits or publications; masks/named flags agree; generic faults are not mislabelled accelerometer faults. |
| 16.3 | Valid-not-stable, stable-paused, takeoff, source change and float-rounded variance edges around norm 0.1. | Bias validity/stability independent; Run publishes retained qualification then evaluates new estimate once; no bias-use gating or monitor time earned from timer-only reads. |
| 16.4 | Actual module bias messages -> VehicleIMU candidate -> disarmed calibration save -> new IMU calibration metadata -> module. Add stale/ID mismatch/flags/autocal OFF cases. | Real consumer alone adopts/persists; one affected source reset returns through actual input. Retain existing fabricated candidate predicate tests, but add this complete loop. |
| 16.5 | Slow/contended readers, exchange errors, varied reporting frequency and external logger loss. | Estimator trajectory unchanged by reads; coherent epoch/sequence and accumulated skip/error counts; logger drops explicitly distinguished from sensor loss/publication failure. I-18 owns actual scheduler/lifetime stress. |

Native bindings (`PX4.` prefix; direct-250):

| Units | Executable binding and boundary |
|---|---|
| 16.1 | `diagnostic_events` follows actual GNSS position/velocity/height, barometer and magnetic evaluations into exchanged snapshots and signed reporting filters. Health-only velocity checks retain fresh evidence without claiming fusion. `diagnostic_reset_events` follows real source/calibration withdrawal and recovery; successful resets override measurement filtering. Explicit adapter-only event partitions additionally isolate clear/measurement/reset ordering without claiming another producer execution. `height_outliers.opposed/falling` distinguish raw rejected residuals from the bounded residual actually fused. Earlier source-failure cases retain their numerical producer checks. |
| 16.2 | `diagnostic_mask_transitions`, `diagnostic_flags` and I-15's `consumer_reset_matrix` retain whole-mask comparison, no-IMU expiry, generic-fault mapping and modulo counter boundaries. Mask injection tests are mapping evidence, not sensor failure detectors. |
| 16.3–16.4 | `bias_calibration_roundtrip` uses an explicit nonzero estimated-bias/positive covariance prior, then earns qualification through completed estimates before the actual VehicleIMU adopts, saves and publishes corrected IMU data with new calibration versions. `bias_monitor_transitions` exercises real clipping pause and delayed takeoff. `bias_confidence` checks binary32 variance-norm boundaries; `bias_stability` retains the independent consumer eligibility/strict-save tests. This does not establish physical bias convergence. |
| 16.5 | `diagnostic_noninterference` compares two real owners given identical publications while only one faces exchange contention/errors and extra reads/publications; state, covariance and occupied output history must agree exactly. `diagnostic_logger_loss` runs the real pinned logger buffer/dropout implementation with a deliberately stalled disk writer and then resumes its disk thread. Slow uORB reading, logger overflow, module input loss and publication errors remain separate counts. Existing concurrency/shutdown tests retain their narrower controlled-clock scope. |

The filter oracle uses the specified 0.5 s reporting constant and residual sign,
with a 1e-12 absolute comparison on dimensionless ratios. It does not recompute
the numerical observation model. Calibration arithmetic comparisons use 1e-8 m/s
and 1e-9 rad on the single binary32 4 ms producer interval. Event counters, source
versions and required preservation remain exact. The logger test supplies payloads
to its real write path; it does not claim a complete ULog schema or storage-device
qualification. Its clock is frozen during disk-thread execution. Real module
scheduling and concurrent lifecycle acceptance remain I-18.

### I-17 — Failure composition and fault containment

**Contracts:** PX4-LIFE/PX4-EXEC/PX4-OUT, R-PX4-DELAYED-FUSION, R-INS-SESSION.
**Existing:** `fault`, `height_transaction_failure`, `height_output_failure`,
`delayed_resets_and_failure`, isolated gravity/magnetic/navigation failures.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 17.1 | Valid cold start and steady operation, then inject nonfinite IMU, impossible periods/order, lost required history or feedback epoch mismatch. | Correct stage fault, retained committed horizons, invalid outputs and explicit restart requirement; a later valid sample cannot clear the latch. |
| 17.2 | Reach real gate-pass/solve-failure or late reset/output failure after an earlier successful source; enumerate the supported correction groups. | Rejecting operation and its required reset participants remain atomic, earlier stage success retained; no consumable success event/count from failed work. Distinguish invalid-fixture numerical fault from valid-domain failure. |
| 17.3 | Failure after fast attitude publication but before main completion/navigation/status. | Earlier attitude retains its actual epoch; no later topic claims failed work succeeded; eventual stale/fault consumer behavior explicit. No fictitious rollback of already published data. |
| 17.4 | Aiding overflow/rejection, WMM unavailability, diagnostic contention and topic delivery failure alongside healthy IMU. | Recoverable source/service failures stay isolated as specified; no blanket core fault or fabricated progress. Nondefault compile paths must share the same failure discipline. |

Implemented native bindings:

| Unit | Production binding and fault model |
|---|---|
| 17.1 | `failure_input.seed/mature.nonfinite/period/duplicate` exercise real ingress at two lifecycle phases and verify complete state/P preservation, first-failure origin/count and a retained terminal latch. `timing_history_fault`, `timing_gap_fault` and `profile_fault.ingress/feedback` distinguish admission, observation selection and feedback; `fault.prediction/quality` retain numerical-stage partitions. Existing startup rejection and `consumer_fault_restart` cover pre-seed rejection and explicit reconstruction. |
| 17.2 | `gnss_groups.late_failure` reaches a real accepted position gate and failing solve after a committed velocity correction. `height_output_failure` preserves earlier GNSS work across failed staged height/output recovery. `height_transaction_failure`, `gravity_late_failure.gravity/stationary`, `magnetic_failure.correction/reset` and `navigation_failure.correction/reset` cover the remaining producers and reset participants. They inject documented numerical/storage failures; indefinite/NaN priors are not claimed to be legal covariance inputs or spontaneous valid-domain failures. |
| 17.3 | `delayed_resets_and_failure` inspects actual attitude and all three navigation topics across a late prediction fault, then checks capability withdrawal, retained epochs and no further valid publication. I-15's `consumer_fault_restart` supplies the actual consumer freshness/restart behavior. |
| 17.4 | `service_failure_composition` combines rejected GNSS quality, unavailable WMM refresh, contended diagnostics and failed odometry delivery with genuine prediction/recovery. `timing_overflow` separately exercises constrained observation storage and accounts for overwrite/supersession. These are recoverable dependency/source conditions, not core-fault fixtures. |

Input fault and profile feedback selectors are allocated across configured feature,
rate and accumulation profiles. The combined service fixture uses direct 250 Hz,
including WMM-OFF with an explicit saved declination and full magnetic-model allocations. Existing algorithm and
source-exclusion families retain their separate bindings. Corruption injections
check containment after a fault; they do not establish its physical probability.

### I-18 — Actual scheduling, concurrency and bounded dependency use

**Contracts:** PX4-OWN/PX4-EXEC/PX4-LIFE/PX4-RT/PX4-VERIFY.
**Reuse:** diagnostic-06/07/08, staged-07, TC-PX4-SENSOR-INPUT-04.
**Existing:** controlled `diagnostic_concurrency/shutdown`, stack witness and size
checks; these do not execute the full real scheduling/lifetime envelope.

| Unit | Setup and action | Required observation / oracle |
|---|---|---|
| 18.1 | Actual work queue and IMU callback plus backup timer, synchronized bursts and paused publishers. | Exactly one state writer/no reentrant Run; timer keeps expiry/status alive without fake propagation. If work queue is blocked, do not claim that its backup timer is an independent watchdog. |
| 18.2 | Real status/stop/start concurrent with publishing/Run, repeated loops and long formatter outside snapshot lock. | No use-after-free, data race, deadlock, post-destruction callback or reader. Instrument actual relevant objects where supported; sanitizer unavailability is not a pass. |
| 18.3 | Hold the real Run across the five-second stop timeout with simulation time paused; issue concurrent stops and attempt restart. Hold a real timer callout during cleanup; delay an old stop waiter across replacement startup. | Timeout returns failure and retains the stopping owner; restart is refused until safe cleanup. Timer entry/argument and readers outlive all accesses. An old waiter cannot affect a replacement lifetime. |
| 18.4 | Audit/trace allocations, file/console/network writes and waits after startup under healthy, source-rejection and latched-fault paths. | Attribute dependency first-use and hot-path effects; no module-owned steady allocation or prohibited blocking. Include existing failure logging for inspection; compile flags alone are insufficient. |
| 18.5 | Maximum histories, simultaneous aiding, rebase/reset, readers and logger under controlled host load; measure wall-clock phases. | Report distribution, observed maximum, queue wait, missed data, storage and stack separately. Establish bounded algorithmic work; do not label host/lockstep results hardware WCET. Board acceptance remains Q-01. |

**Implemented allocation:** `formal_eskf_scheduling_test` is a separate opt-in
executable using the actual pinned platform initialization, queue, HRT, uORB and
ModuleBase. Its two production translation units carry function probes and the
selected sanitizer; the fixture invokes the same production shutdown path as the flight module. The simulator clock
advances from host steady time, with an explicit pause in the administrative-timeout case. Each selector runs in its own process, with
fixed measurement storage and a wall-time timeout. These are host integration
cases, not S-series flights or Q-01 qualification.

| Units | Executable binding and boundary |
|---|---|
| 18.1 | `PX4.scheduler.callbacks` exercises live callbacks, a profile-admitted burst behind an explicit writer barrier, generation loss and paused-IMU expiry. `PX4.scheduler.timer` isolates the actual empty HRT queue without an estimator. Neither substitutes dispatch or adds a periodic keepalive to hide dependency latency. |
| 18.2 | `PX4.scheduler.lifecycle` repeats actual start/status/stop with a producer and slow formatter. The formatter pauses only after the real snapshot mutex is released; the real ModuleBase guard must retain owner lifetime while the writer progresses. It checks no surviving callback after stop. |
| 18.3 | `PX4.scheduler.forced_stop` retains the original held-Run reproducer and checks concurrent timeout, restart refusal and later cleanup under ASan. `timer_stop` holds the actual module callout before delegating it, while real HRT dispatch/cancellation and queue cleanup run. `restart_overlap` pauses a real stop waiter after its request while the old owner ends and a new one starts. A crash, timeout, sanitizer report or failed assertion is an ordinary failure. |
| 18.4 | `PX4.scheduler.resources` traces startup-to-steady Run and a real latched gyro-clipping failure; the real one-shot console message is a positive interception control. `load` adds qualified aiding and rejected GNSS. Wrappers delegate real allocation, selected I/O/sleep and lock entry points, count only the Run thread, and do not cover hidden shared-library internal calls. Fault logging is recorded separately from the normal-operation no-I/O contract. |
| 18.5 | `PX4.scheduler.load` uses direct 250 Hz, the maximum 239 ms history setting, real GNSS/magnetic/barometric qualification and initial resets, actual logger delivery, snapshot readers and one CPU worker. An explicit displacement/rebase fixture runs on the single writer and preserves all occupied output history; it does not test automatic geographic eligibility or physical long-range flight. Report Run/output/fusion distributions, first-coalesced-admission queue wait, losses, synchronization and storage separately. Requested/actual POSIX stack reservations and compiler stack reports are not dynamic high-water or target WCET. |

The common scheduling/lifecycle/resource selectors retain compiled rate/accumulation
settings; `load` is allocated to direct 250 Hz with WMM, barometer, gravity and
stationary support. Profile listing does not establish execution of that profile.
Shared PX4 libraries retain their separately configured instrumentation. TSan
warnings in an incompletely instrumented dependency require attribution or a
complete dependency build; they are not suppressed or counted as a clean result.

**Pinned dependency repairs and acceptance boundary:**

- The cooperative stop, synchronous timer join and instance-identity cases retain
  the original lifecycle triggers without forced deletion.
- `timer` retains the empty-queue/20 ms trigger. `timer_ordering` adds earlier
  insertion, rescheduling, queued cancellation and paused simulated time.
  `timer_self_cancel` checks refusal to join the executing callout itself.
- `lockstep_waits` checks already elapsed deadlines, explicit notification with
  no subsequent clock tick, repeated concurrent timeout/storage reuse, and
  deferred thread cancellation. The host patch joins clock dispatch and unlinks
  each wait before its mutex/condition can be released, including before caller
  cancellation cleanup; it does not reverse the caller/list lock order.
- Unthrottled uORB callbacks notify the work queue without reading subscriber
  copy/generation state concurrently with the writer. Interval/threshold changes
  during registration and throttled callback modes are outside this fixture.
- Build the complete linked PX4 source dependencies with the selected sanitizer,
  not only the module/fixture. The prior partial-build WorkQueueManager startup
  reports did not reproduce in the complete instrumented scope; no workaround or
  report suppression is introduced for them. System libraries and unexecuted
  paths retain their own boundary.

All failures remain ordinary failures. These host interleavings and sanitizer
runs do not establish target WCET, dynamic peak stack or universal race freedom.
S-series actual-flight regressions remain separate; Q-01 requires target evidence.

## Profile allocation

Use named immutable packages and record effective settings. The following are
qualification configurations, not a declaration that all are flight supported.
All common lifecycle/time/output/fault cases apply unless a named dependency is
absent; the resulting not-applicable result must explain that exclusion.

| Profile selection | Required test allocation |
|---|---|
| Default direct 250 Hz | All default-applicable I-01..I-18; default system scenarios |
| Codegen OFF; quaternion/reset approximation independently ON, including both ON | Build/definition binding plus targeted prediction/correction/reset/feedback/output composition; retain core's own full numerical matrix separately |
| Magnetic tilt protection OFF | Magnetic numerical/output/reset paths; expected behavior follows the selected full-model contract, not protected-mode assertions |
| Barometer OFF | IMU-only/GNSS startup, common timing/output/fault paths, no intake/height dependency; invalid ground-effect dependency request handled by configuration rules |
| WMM OFF; geographic versus saved/zero heading | Actual fallback/startup/source-recovery/output paths, not the current WMM-required system startup helper |
| Gravity compiled OFF; runtime FESKF_GRAV_EN=0 | Distinct sampling/refinement behavior, ZUPT ON/OFF interactions and honest unaligned result when no source can refine tilt |
| ZUPT OFF | No stationary operation/progress; cold start/refinement remains correctly governed by remaining sources |
| Ground effect ON, deadzone positive and zero | All 12 existing ground-effect partitions, actual producer, height and fault/output interactions; default OFF retained |
| Accel/gyro learning disabled individually and together | Permissions, stored bias use, process noise and sensor-bias consumer flags remain distinct |
| Live GNSS controls | Eight masks, ten individual check bits and invalid requests within the default binary; no rebuild per mask |
| Direct 400 and 500 Hz | Full applicable common families with profile-derived timing/capacity, not only `--rate-profile`; experimental deployment label retained |
| 250 Hz input with aggregate mode | Applicable common families plus I-07.2/3; explicit effective noise, distinct raw/aggregate endpoints and longer-lag budget |

Do not take the full Cartesian product. Cover each changed branch and explicitly
required interactions: gravity x ZUPT, barometer x ground effect, WMM x heading
selection, GNSS mask x source loss, rate/accumulation x history/source/reset, and
algorithm mode x recovery/reset. Freeze the case/profile matrix before claiming
completion. A configuration being buildable is different from all its tests passing.

## SITL system scenarios

These execute actual Commander/controllers; they are not counted as native
integration cases. Reuse `tests/system/px4/run.py`, `scenarios.py` and `analyze.py`.
Extend the existing runner rather than creating a script for every scenario.

| ID / priority | Setup and stimulus | Independent acceptance and existing scope |
|---|---|---|
| S-01 / first | Default package, clean normal startup/arming, 5 m hover, 8 x 8 m square, 45-degree yaw, return/land. | Retain existing square scorer's frozen criteria, SIH truth, sensor/output availability, normal health checks, reset and dropout checks. Landing/contact failure stays a visible result under T-21; no silent relaxation. Executable binding below. |
| S-02 / first | Airborne default GNSS recovery: 5 s baseline, stop actual GNSS publisher 10 s, restore and observe 40 s. | Reuse TC-R-PX4-STATUS-STAGED-08: verify injection, horizontal withdrawal/fusion stop, sustained real Commander fallback, qualified recovery/reset coherence. Existing baseline/final RMSE limits 1.5 m/0.5 m/s, attitude RMSE 5 degrees/max 15 degrees; preserve original assessment windows and failures. Existing scenario, retain. |
| S-03 / second | Start without GNSS/magnetic/baro; use real manual controls and angular-rate producer. Progress tilt-only -> relative altitude -> fully referenced navigation; later remove sources. | Real Stabilized/Altitude/Position/Offboard eligibility and response, truthful fields, no blanket heading veto. Use native I-15 for exact thresholds; system timeline verifies no bypass of full Commander. The staged path is separate from the normal GNSS/WMM startup guard. Missing configured equipment must still block arming. |
| S-04 / second | Magnetic publisher outage and recovery with GNSS present, then without horizontal aiding; controlled field disturbance as a separate injection. | Actual input absence/change, correct alignment/aiding state and real heading reset; finite supported attitude and pinned controller response. Existing post-landing magnetic checks are a starting point, not airborne disturbance qualification. Do not claim physical magnetic robustness from SIH. |
| S-05 / second | Barometer interruption/bad-altitude sequence with GNSS height; GNSS height interruption with barometer; return one source at a time. Separate genuine no-source interval. | Reference/activity and vertical usability match real input/fusion clocks; supported attitude continues; recovery uses qualified delayed sample and coherent Down/altitude resets. Independent SIH height truth; added transient error limits must be fixed before acceptance. QNH is handled as ordinary producer change. |
| S-06 / third | On the ground, stop IMU delivery while sources/status continue, then restart module normally; separate an isolated real numerical/history fault run. | No timer-fabricated prediction or refreshed valid stale attitude; actual Commander invalidity and clean new alignment. No automatic recovery from a latched core fault. Repeat full shutdown/restart rather than only stopping a sensor. In-air terminal-fault safety is not qualified by this ground case. |

**S-01 binding:** `run.py --scenario square` records all five phase epochs and
logs actual trajectory commands, consumer modes and landing state. `analyze.py`
rechecks command delivery, armed/OFFBOARD operation, the existing 1 m settled
tracking bound, truth errors, output freshness and landing/disarming. Missing
phases, frozen commands, altered evidence and unsupported selections fail closed.
The known SIH ground-contact issue retains the original 0.5 m final-ground bound;
commanded 45-degree yaw delivery does not establish a new physical yaw-tracking
accuracy envelope. Offline scorer controls are tool tests, not flight passes.

**S-03 binding:** `run.py --scenario staged-startup` uses the default
`SYS_HAS_MAG=1` / `SYS_HAS_BARO=1` equipment profile throughout. The per-run
startup copy suppresses only the three simulated aiding producers. IMU and real
MAVLink manual input continue; estimator and Commander checks remain enabled.

- Tilt-only output supports Stabilized mode eligibility, but the normal arm
  request must be rejected because configured equipment is missing. Disarmed
  mode selection alone is not evidence of eligibility or arming approval.
- Adding barometer input establishes relative altitude without a global datum.
  Odometry vertical velocity remains unknown: local-Z validity uses PX4's
  height/velocity compatibility OR, not independent velocity admission.
  Altitude mode eligibility is checked independently of the missing-compass
  arming rejection. A manual pitch command must reach the real attitude controller
  while disarmed; this does not establish partial-state flight performance.
- Adding magnetic and GNSS input must establish genuine heading, geographic
  reference and navigation usability. Only then may normal arming, hover,
  Position and position Offboard operation succeed.
- After normal landing/disarming, removing all three aiding sources must withdraw
  their fusion and unsupported navigation outputs while supported attitude
  remains available. Actual raw/selected sensor delivery, held Commander health
  reports, current output freshness and stable reset-counter agreement are checked
  from ULog, separately from driver commands.

The logger retains an observation tail after the last phase. Only instance zero
is requested except for the three sequential raw barometer instances used by
S-05; this bounded selection avoids logger subscription exhaustion. Local-position
and odometry logging retain matching sample epochs without independent decimation
for the validity/NaN checks. Navigation truth errors are reported as measurements, not compared
against newly invented limits. No partial-state flight accuracy, alternate
hardware profile or all-rate/option qualification is claimed. I-07 separately covers the accumulated-profile heading-reset consumer repair;
this default-rate scenario is not its acceptance substitute.

**S-04 bindings:** `magnetic-recovery` (S-04.1) and
`magnetic-disturbance` (S-04.2) use separate fresh runs of the default direct-250
package with real manual input and boot-to-shutdown logging.

- S-04.1 starts with normal arming and a 5 m hover. Stop magnetic publication,
  wait 3 s, observe 3 s; restore, wait 4 s and observe 3 s. GNSS/barometer/IMU
  continue. Magnetic session/heading aiding and heading usability must withdraw,
  but alignment and reset counters must be retained under horizontal aiding.
- After normal landing, stop GNSS and wait 8.5 s for horizontal fusion to stop.
  Repeat magnetic loss with 1.5 s settling and 3 s observation, then recovery
  with 2 s settling and 3 s observation. This unaided stop must clear alignment;
  recovery must produce one coherent quaternion/heading reset across topics.
  A nonzero manual pitch command then reaches the actual Stabilized controller.
- S-04.2 stays disarmed and adds +2 gauss using the pinned simulator's
  `SIM_MAG_OFFSET_X`, separately from source loss. The logged selected field must
  exceed 1 gauss during the disturbed phase, with raw and selected input still
  advancing. This coarse injection check is far beyond nominal simulated noise;
  it is not a sensor-accuracy threshold. A 2 s settling / 3 s observation window
  remains below the 7 s fusion timeout: field rejection inhibits correction while
  retaining the session/alignment. Real module correction counters must stop.
  Restore the parameter to zero, wait 3 s and observe 3 s of resumed correction
  without a spurious heading reset.

ULog independently checks input delivery, flags, resets, physical ground/air state
and actual controller mode/output. CLI snapshots supply actual committed
correction counts; command success alone is insufficient. SIH truth errors are
reported without new physical disturbance bounds. The unaided recovery and field
injection are ground cases; neither qualifies airborne magnetic robustness or
closes the separate I-07 accumulated-mode reset defect. Offline negative controls
cover ineffective injection, correction through rejection, lost reset delivery,
wrong controller mode and missing evidence.

**S-05 bindings:** `height-recovery` (S-05.1) and `height-disturbance`
(S-05.2) run disarmed in Stabilized mode with genuine manual input, default
qualification/gate/timing settings and independent SIH truth.

- S-05.1 stops barometer delivery (1 s settling), restores it (2 s), stops
  GNSS delivery (8.5 s), then removes barometer as well (6 s). Each stable state
  is observed for 3 s. Restore barometer first (2 s), then GNSS through the normal
  qualification wait and another 2 s settling. Both raw and selected streams
  establish the loss/recovery; no observation values or health flags are forged.
- The reference must follow GNSS, then barometer, then none as the respective
  sources disappear. Actual barometer and GNSS-height correction counts must
  progress only while supported. With both sources absent, vertical outputs
  expire while IMU/attitude continue. Previously initialized vertical velocity
  remains supported by continuing height fusion; this differs from S-03's
  initial relative-height-only state, which has no justified velocity seed.
- Barometer recovery preserves height reset count; GNSS re-entry adds exactly
  one height reset. Local Down and global altitude deltas have opposite signs,
  and local/global/estimator counters agree. Unsupported odometry components and
  variances remain NaN, separately from local-position compatibility flags.
- S-05.2 injects +3000 Pa using `SIM_BARO_OFF_P`, upstream of the actual
  pressure-to-altitude conversion. After 0.5 s settling, observe 3 s below the
  5 s fusion timeout. Selected altitude must fall by more than 100 m, rejection
  count must advance and barometer correction must stop while GNSS-height
  correction continues. Restore zero pressure offset and observe recovery after
  3 s settling, without a spurious height reset. The 100 m injection and 10 m
  restoration checks distinguish a gross pressure fault from nominal input;
  they are not physical estimation-accuracy bounds or a QNH-specific mechanism.

Raw barometer logging includes instances 0 through 2 because the real simulator
can allocate a new publication instance at each restart. A stable phase must
contain fresh measured data from an actual instance; a successful CLI command is
insufficient. Missing instances cannot be replaced by selected output. Offline
negative controls cover failed injection, false correction progress, wrong
reference, stale input, missing delivery, retained unsupported outputs and
incorrect reset count/sign. Truth height error is reported, not qualified against
an unapproved transient bound.

**S-06 bindings:** `imu-timeout` (S-06.1) and `imu-history-fault`
(S-06.2) use separate fresh, disarmed runs. These are actual module/Commander
sequences, not private estimator mutations or fabricated fault flags.

- Start from qualified navigation in Stabilized mode. Observe 3 s and retain a
  1 s tail so delayed status brackets the healthy baseline. Stop `sensors`, wait
  2 s and observe 3 s. The selected IMU pipeline stops, while SIH continues raw
  accelerometer/gyro, magnetic, pressure and GNSS publication and physical truth.
  Selected aiding pipelines also stop; this case does not claim their continuity.
- S-06.1 normally stops the estimator, restarts the sensor pipeline, waits 1 s,
  then normally starts the estimator. S-06.2 first restarts sensors while the old
  estimator is alive. The real IMU gap exceeds the direct profile's 50 ms limit;
  input admission must latch the history fault. Observe another 3 s after 2 s
  settling: fresh IMU delivery cannot silently restore the faulted session.
  Then stop/start the estimator explicitly. No forced stop, altered health flag,
  private fault hook or force-arm command is used.
- Missing/faulted intervals must have no new attitude/local/global/odometry
  publication, including re-publication of an old sample under a fresh timestamp.
  Prediction and correction counts and the fusion epoch remain unchanged. Real
  Commander reports attitude invalid, while periodic estimator fault/status and
  raw source clocks continue. Under R-PX4-STATUS a history fault appears in
  module fault/error diagnostics and clears usable solution bits; it must not
  masquerade as an accelerometer fault in the PX4 sensor-fault mask. An ordinary
  input timeout is distinct from the latched input/history fault.
- Each normal restart must produce a new session epoch, requalify through the
  normal startup path and resume real prediction and usable, finite attitude.
  Both before and after phases retain independent SIH truth measurements. Tests
  require actual stop/status/start and a grounded, disarmed vehicle throughout.

The test clock is MAVLink `SYSTEM_TIME.time_boot_ms`, produced from PX4 HRT,
requested at 10 Hz. It must not depend on stale estimator output or host wall
clock. In the isolated per-run `rcS` copy only, logger's polling topic changes
from `vehicle_imu` to continuing raw `sensor_gyro`. Otherwise stopping the
selected pipeline deadlocks SIH lockstep through logger and cannot exercise
consumer timeout. The startup-copy hash is recorded; the installed PX4 source,
production logger default, estimator and controllers remain unchanged. Missing
clock/status/source evidence fails the test. Offline negative controls cover
ineffective injection, refreshed stale output, fabricated prediction, missing
latch/consumer invalidity, stale status and absent explicit restart. This does not
qualify airborne terminal-fault safety, forced-stop resource lifetime (I-18),
or every numerical fault mode.

For every system scenario: log actual sensor delivery, both estimator horizons,
truth and consumer mode/reset outcomes. The driver's exit code is not the oracle.
Record input-fault command and measured delivery effect separately. Compare local
frames using declared geographic references, never best-fit away estimation error.
Use held discrete modes, not interpolated booleans. Reject missing/frozen/gapped
truth, unsuccessful injection, stale package/binary, wrong clock/frame and omitted
assertions. Retain offline negative controls in `tests/unit/tools/px4/`.

New physical error thresholds for S-03..S-06 are not copied from S-02 by convenience.
Software transition/sign/time assertions can be implemented independently; an
unagreed physical/transient bound keeps only that accuracy claim Pending.
There is no requirement to fly the entire compile-option matrix in SIH.

## Target and physical qualification retained separately

| ID | Required work | Prerequisite / owner |
|---|---|---|
| Q-01 | Production board build; full call-chain stack/high-water, RAM, steady allocations, response including queue wait, missed inputs/deadlines, logging/readers and normal/forced stop. Compare default proposed 3.8 ms callback budget against measured real load. | T-49/T-50: selected board/compiler/profile/load and equipment. Existing 60 KiB host stack execution and object sizes are not target acceptance or WCET. |
| Q-02 | Geographic operating envelope, fixed PX4 map distortion, datum age/separation uncertainty, high-latitude/long-range motion and accumulated/rebased output error. | T-09/T-48/T-50: approved domains/error criteria and independent reference. Native grid/analytic tests can proceed; do not resume paused T-48 or infer unlimited range from rebase success. |
| Q-03 | Real sensor timing/noise/bandwidth, IMU handoff, magnetic/WMM/calibration disturbance, baro weather/mounting/ground effect, ZUPT false-rest and recovery accuracy; matched ON/OFF held-out data where applicable. | T-10/T-11/T-14/T-17/T-50: calibrated truth, predefined acceptance and representative data. SIH's simplified sensors/ground contact cannot substitute. |

These are retained obligations, not blockers for the deterministic software cases.
No new rangefinder/terrain/external-vision feature is implied by the qualification plan.

## Organization and execution proposal

Keep the already separated layers:

- `apps/px4/`: deployable module, packaging and operation only.
- `tests/integration/px4/`: package/configuration tests, actual module fixture,
  consumer/producer cases and scheduled host integration.
- `tests/system/px4/`: SIH driver, scenarios and independent assessment.
- `tests/unit/tools/px4/`: runner/scorer negative controls, not flight evidence.

Split ModuleTest gradually into cohesive family sources
with one shared bounded fixture and one entry/registry. Reuse existing test-case
selection/result conventions; keep actual PX4 tests opt-in in the external build.
Do not introduce a generic sensor framework or per-case scripts/directories.
Keep a separate scheduled fixture because its real clock/work queue cannot share
the controlled-timer linker wrappers. Update installer exports and manifest tests
when sources split; the flight binary still excludes test sources.

| Existing execution entry | Planned role |
|---|---|
| `test_package.py`, `test_entrypoints.py` and existing Kconfig tests | I-01 package/configuration checks; retain the current runners |
| `formal_eskf_module_test` and its CTest entry | Selectable deterministic I-family cases; extend this executable instead of adding a runner per family |
| New separately linked scheduled fixture | I-02/I-18 real scheduler/lifetime cases; register in the same opt-in external PX4 build |
| `test_core.sh` | Reused PX4-backend core evidence; it is not a substitute for module cases |
| `tests/system/px4/run.py` and `analyze.py` | S-01..S-06 with scenario-specific setup and independently reviewed assertions |

The scheduled fixture is the only new execution target proposed here. Specific
case selectors and bindings are adopted with the registry, not presented as
commands that already exist.

Adopt one canonical specification per cohesive integration family under the test standard.
The existing staged/ground-effect/baro/diagnostic plans retain their TC IDs;
extract/link their integration allocation instead of copying a second authoritative
table. Component rows remain owned by core/runtime plans. Use the test index as
the entry and keep planned obligations distinct from executable registrations.

### Commit/action order

1. **Baseline reconciliation:** narrow obsolete status/supersession cleanup,
   requirement-to-partition inventory, retained TC/source/profile bindings. Commit
   only canonical necessary plan content when adopted, not execution diaries.
2. **Fixture/registry foundation:** selectable named cases, explicit level/profile
   applicability, isolated setup and machine-readable results. Preserve all unique
   assertions, including direct-phase fixtures, before any cleanup. Test failure,
   unknown selection and missing-registration reporting.
3. **I-01 through I-18, in order:** one family per reviewable commit; if meaningful
   fixture refactoring is large, separate its behavior-preserving commit from new
   assertions. Each family reviews existing cases, fills actual gaps, runs relevant
   profiles and self-reviews oracle/production binding. No blanket rewrite.
4. **S-01 through S-06:** one scenario/scorer contract per commit, including its
   false-pass controls. Retain the existing GNSS scenario rather than duplicating it.
5. **CI binding:** cheap package/configuration and default deterministic module
   selection first; remaining native profiles and default S-01/S-02 in a manual or
   scheduled lane after measuring cost. A changed module/consumer/configuration
   needs the relevant extended families before release. Share commands with local
   runners; no test execution logic duplicated inside YAML. Cap concurrency for
   memory; any caching policy is a separate user choice.
6. **Final reconciliation:** every required row has a real binding, an explicitly
   justified alternate evidence owner or a named unresolved prerequisite. Only then
   retire duplicated assertions/obsolete fixtures; never turn missing data into Pass.

### Completion record per family

Record requirement/TC IDs, producer -> caller -> consumer binding, cases and
partitions executed per profile, substitutions, independent oracle and tolerances,
exact results and evidence identity. Self-review answers: what defect would this
test detect; did the stimulus actually reach that branch; could the same bug appear
on both sides; were earlier commits/failure boundaries checked; what remains untested?
No closure from case count, line coverage, same-helper round trip or successful build alone.

## Requirement allocation cross-check

All 23 PX4 child contracts in the [integration catalog](../index/integration.md)
have an owner below. Parent/portable numerical acceptance is reused by reference,
not duplicated or counted as additional module tests.

| Requirement | Primary families | Additional acceptance |
|---|---|---|
| PX4-OWN | I-02, I-18 | I-04, I-16 |
| PX4-EXEC | I-04, I-07, I-17 | I-18, Q-01 |
| PX4-TIME | I-03, I-04, I-07 | I-12, I-13 |
| PX4-CONFIG | I-01, I-07 | Profile matrix; I-08, I-09, I-11, I-12 |
| PX4-LIFE | I-02, I-05, I-17, I-18 | S-03, S-06 |
| PX4-OUT | I-13, I-15 | I-14, I-17; S-01..S-06 |
| PX4-RT | I-02, I-18 | Q-01 |
| PX4-VERIFY | Registry/evidence, I-01..I-18 | S-01..S-06, Q-01..Q-03 |
| R-PX4-IMU-HISTORY | I-03, I-04, I-06, I-07 | I-17 |
| R-PX4-OBSERVATION-HISTORY | I-03, I-04 | I-08..I-12 |
| R-PX4-DELAYED-FUSION | I-04, I-07, I-17 | I-05, I-13, I-14 |
| R-PX4-OUTPUT-PREDICTOR | I-04, I-07, I-13 | I-14, I-15 |
| R-PX4-GNSS-QUALITY | I-03, I-08 | I-15, S-02 |
| R-PX4-GRAVITY | I-05, I-11 | I-06, Q-03 |
| R-PX4-IMU-BIAS | I-06, I-16 | I-08..I-12 |
| R-HEIGHT-FUSION | I-09 | I-03, I-12, I-14, S-05 |
| R-PX4-MAGNETIC-AIDING | I-10 | I-15, S-04 |
| R-PX4-MAGNETIC-MODEL | I-05, I-10 | I-14, Q-03 |
| R-PX4-BARO-GROUND-EFFECT | I-12 | I-01, I-09, I-16, Q-03 |
| R-PX4-SENSOR-POSITIONS | I-14 | I-01, I-08, I-09, I-15 |
| R-PX4-FRAME-OUTPUT | I-13, I-14 | I-05, I-15, Q-02 |
| R-PX4-ORIGIN-REBASE | I-14 | I-15, I-17, Q-01/Q-02 |
| R-PX4-STATUS | I-05, I-13, I-15, I-16 | S-01..S-06 |

## Review and unresolved acceptance

Existing case bindings are candidates until each partition's actual assertions,
producer/caller path and applicable profile have been reviewed. A name or old
execution result is not an assertion-level coverage audit. Adopted case-family
bindings retain their canonical TC IDs and requirement approval states.

The plan does not approve Draft requirements, repair production, change tuning,
rerun proofs or establish universal completeness. Genuine behavior conflicts,
unsafe forced-stop behavior, new physical limits and unsupported target choices
return for owner decision. Already-specified software cases can proceed without
repeated permission within the authorized implementation scope.
