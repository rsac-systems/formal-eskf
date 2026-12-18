# Recorded sensor session tests

**Status:** Draft
**Scope:** [SW-REPLAY](../requirements/software/replay-aiding.md) and its
[host contracts](../index/integration.md#replay), excluding live hardware timing and navigation accuracy.
**Level / purpose:** Host adapter/session integration.
**Profiles:** Binary64 Eigen and PX4 matrix host backends; current configured codegen/rotation variants.
**Setup:** The [session fixture](../../../tests/replay/test_replay_session.py)
passes independent stationary FRD IMU, geographic GNSS and magnetic samples through
the real Python decoder and compiled `replay_ins --session`. No estimator outputs
or substituted runtime owners supply expected results. Fixed field-provider fixtures
exercise the protocol/basis conversion, not WMM accuracy. Temporary directories own outputs.
**Regression:** Run on replay, startup, history, capabilities, source, fusion or
coordinate changes. CTest `formal_eskf.replay_session` is registered when examples
are enabled; it requires only the Python standard library. Plot checks additionally
require the repository's optional replay dependencies.

## Cases

| Case ID | Name | Requirement / clause | Conditions, inputs and action | Expected result and oracle | Executable test |
|---|---|---|---|---|---|
| TC-R-REPLAY-SESSION-01 | Standard startup and source loss | Startup, availability, source-loss comparison | Stationary 250 Hz IMU, 5 Hz GNSS and 50 Hz magnetic input; clipping absent; compare withdrawal after first heading | Seed precedes tilt/heading; GNSS does not qualify before 10 s; no initial valid output; stationary position/velocity remain within 1e-5 m or m/s (loose roundoff allowance at this fixed location); identical state before withdrawal; heading subsequently unavailable | `ReplaySession.test_standard_startup_and_magnetic_loss` |
| TC-R-REPLAY-SESSION-02 | Reported clipping | Input meaning / startup | All initial accelerometer samples report clipping | No seed, prediction or valid attitude; no fabricated healthy input | `ReplaySession.test_clipped_input_does_not_initialize` |
| TC-R-REPLAY-SESSION-03 | Partial attitude service | Missing sensors / capabilities | IMU only, no GNSS or magnetic input | Tilt/attitude available after refinement; heading/navigation unavailable; no GNSS/magnetic corrections or invented geographic origin | `ReplaySession.test_attitude_only_without_navigation_sensors` |
| TC-R-REPLAY-SESSION-04 | Bad GNSS remains unusable | Runtime quality ownership | Otherwise normal startup with fix type 2 throughout | Heading available, GNSS unqualified, no navigation or GNSS corrections | `ReplaySession.test_bad_gnss_quality_does_not_enable_navigation` |
| TC-R-REPLAY-SESSION-05 | Context and revision provenance | Original epochs and source revision | Land reports at 1 Hz without rest flag, calibration change, unequal IMU intervals and device selection at a sample boundary | Preserve context epochs without inventing rest or refreshing at IMU cadence. Use the latest selection at or before the sample and preserve both intervals, clipping and calibration counters | `ReplaySession.test_original_context_epochs_and_calibration_identity` and [decoder fixture](../../../tests/replay/test_replay_geodesy.py) `ReplayGeodesy.test_px4_imu_selection_uses_sample_time_and_keeps_both_sensor_clocks` |
| TC-R-REPLAY-SESSION-06 | Invalid order | Host boundary rejection | Swap two GNSS rows | Nonzero exit before result directory creation; explicit ordering failure | `ReplaySession.test_unordered_input_fails_before_output` |
| TC-R-REPLAY-SESSION-07 | History fault | No fabricated gap filling / fault output | One-second IMU timestamp hole after startup | Nonzero exit, retained fault status with unavailable attitude, no successful summary | `ReplaySession.test_imu_history_fault_is_not_success` |
| TC-R-REPLAY-SESSION-08 | Runtime model query | Model location/basis ownership | Controlled provider and stationary known location | Provider queried at the session-requested location; normal navigation succeeds; independent equator/90-degree basis oracle in geodesy family | `ReplaySession.test_model_requests_use_real_session_locations`; `ReplayGeodesy.test_magnetic_vector_uses_same_origin` |
| TC-R-REPLAY-SESSION-09 | Missing enabled check input | Input provenance | Enable spoofing quality check without its logged report | Preparation fails before input publication; no healthy substitute | `ReplaySession.test_missing_requested_spoofing_check_is_rejected` |
| TC-R-REPLAY-SESSION-10 | GNSS outage and recovery | R-REPLAY-GNSS-LIFECYCLE | Normal startup and aiding, then 15-second GNSS loss with IMU/magnetic input continuing | Navigation becomes unavailable; existing historical qualification is retained while current health must recover; navigation returns without fabricated gap inputs | `ReplaySession.test_gnss_outage_and_recovery` |
| TC-R-REPLAY-SESSION-11 | Magnetic calibration replacement | R-REPLAY-MAGNETIC-LIFECYCLE | Change calibration revision after normal heading/navigation startup | New generation reaches real session diagnostics; it consumes only new-generation epochs, remains fault-free and restores usable heading | `ReplaySession.test_magnetic_calibration_change_reaches_session` |
| TC-R-REPLAY-SESSION-12 | Reject an incompatible height pair | R-REPLAY-GEODESY, R-GNSS-CONTROL | In a stationary log, lower only MSL by 6 m for 10 s after attachment. | With quality retained, no height evaluation or reset consumes a refused epoch. MSL expires and recovers with new consistent pairs. | `ReplaySession.test_height_pair_refusal_and_recovery` |
| TC-R-REPLAY-SESSION-13 | Distinguish gravity rejection from correction | R-REPLAY-GRAVITY-SAMPLING | With no GNSS or compass, add 4 m/s² along body X for one second after a level start. | Interior intervals report the SI residual and a ratio above one. Only rejection advances during the pulse. Real corrections resume and agree with the summary. | `ReplaySession.test_gravity_gate_reports_force_and_recovery` |
| TC-R-REPLAY-SESSION-14 | Carry recorded gates to the session | R-REPLAY-GNSS-GATING | Set both gates to 3 and inject a single 12 m/s north error at 5 Hz. Separately supply unequal gates. | The rejected epoch uses the configured multiplier, retains the correction count and is followed by a correction. Unequal gates fail before publishing inputs. | `ReplaySession.test_gnss_gate_uses_recorded_sigma`, `ReplaySession.test_unequal_gnss_gates_fail_preparation` |
| TC-R-REPLAY-KITTI-01 | Independent segment startup | R-REPLAY-KITTI / prior, gaps and qualification | Two identical stationary 15-second segments separated by a real outage | Fresh 10-second qualification in each, no gap outputs or synthetic IMU, lost prior heading does not prevent later GNSS, exact per-session/aggregate counts | `KittiSession.test_prior_qualification_and_gap_restart` |
| TC-R-REPLAY-KITTI-02 | Short segment and invalid prior | Partial service and epoch binding | One-second segment; then mismatched prior timestamp | No invented navigation/correction; mismatched prior fails before result creation | `KittiSession.test_short_segment_and_invalid_prior` |
| TC-R-REPLAY-KITTI-03 | Explicit scope | KITTI-only selection | Add a navigation-prior file to ordinary PX4 input | Standard mode rejects the prior instead of importing it or silently changing startup | `KittiSession.test_standard_mode_does_not_use_kitti_prior` |
| TC-R-REPLAY-KITTI-04 | Packet meaning | Input signs, actual intervals and quality | Known FLU vectors, east-zero OXTS yaw, local Up velocity, isolated packet and bad navigation mode | Exact FRD/NED signs, isolated packet skipped, bad quality retained for runtime | `KittiSession.test_no_gap_filling_and_prior_frame_conversion` |
| TC-R-REPLAY-KITTI-05 | Session-owned origin migration | R-REPLAY-GEODESY | Equatorial eastward 20 m/s fixture crosses the host origin trigger | Actual frame epoch advances; fixed display position does not return to zero; adjacent 10 ms display steps stay below 1 m (detects origin jumps, not an accuracy bound) | `KittiSession.test_session_rebase_keeps_display_frame` |

Cases 13 and 14 independently reconstruct the ratio from the imposed
residual, specified multiplier and reported variance. A relative tolerance
of 1e-12 covers binary64 arithmetic and CSV round trips in these stationary
fixtures. This checks scaling and delivery. The covariance model has its
own [innovation tests](tests/core/observations.md).

The [geodesy/host boundary family](../../../tests/replay/test_replay_geodesy.py)
additionally preserves original bad fixes, dual height datums, nonfinite receiver
velocity and all IMU rows, and tests converter failure and output-path protections.
Actual-log plots shall show unavailable intervals as gaps, including heading loss;
manual plot inspection is separate from the standard-library CTest cases.

## Responsibility and fixture retirement

The same-horizon estimator and its policy wrappers are removed. Their CMake CSV
fixtures and wrapper-only native tests do not exercise a retained production path
and are retired with that owner. This does not count as equivalent test coverage
or transfer their proof claims to InsSession.

| Obligation | Retained owner and evidence |
|---|---|
| GNSS quality, lifecycle, gates and resets | [GNSS component tests](../../../tests/runtime/gnss), [fusion tests](../../../tests/runtime/test_measurement_fusion.cpp), session integration and host bad-quality/outage cases above |
| Tilt, gravity conditions and interval sampling | [Gravity component tests](../../../tests/runtime/gravity), [tilt tests](../../../tests/unit/runtime/test_tilt_alignment.cpp), [startup/staged service](../../../tests/runtime/session), host known/unknown clipping and partial-service cases |
| Bias/noise/vertical-health rules | [IMU component tests](../../../tests/runtime/imu), session staged/input-metadata cases; host decoded controls are separate from numerical policy proofs |
| Magnetic health, model, source and recovery | [Magnetic component tests](../../../tests/runtime/magnetic), session source cases, host provider/source-loss/calibration cases |
| Origin transaction and output continuity | [Origin tests](../../../tests/runtime/test_origin_rebase.cpp), [staged attachment/rebase](../../../tests/runtime/session/test_staged.cpp), actual host migration case above; the old explicit-request CSV API is retired |
| CSV/ULog/OXTS boundary and reporting | This host family and [geodesy preparation tests](../../../tests/replay/test_replay_geodesy.py); native policy tests alone do not establish adapter wiring |

Complete combinations of host settings, failed-operation injection and temporal
source composition remain coverage gaps. Pinned legacy replay extraction/proofs
are stale and must continue to fail closed; they cannot certify the new caller.
New proof work is tracked by V-01, not run as part of this refactor.

## Gaps and exclusions

No independent truth, calibrated sensor uncertainty, full live-PX4 equivalence,
complete option/real-time coverage or caller-level Lean/ESBMC proof is claimed.
Real-log execution and sanitizer results belong to run evidence, not this specification.

## Review

Draft; design approval and executed profile coverage remain separate.
