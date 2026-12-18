# Native registration profiles

**Status:** Draft

The [profile plan](profiles.md) sets the coverage goals. This table records
the minimum executable matrix for each configured build. A matching registry
alone does not establish adequacy or discharge supplemental obligations.

Targets omit the `formal_eskf.` prefix. Each **backend** row requires the
listed Eigen target when enabled. Other enabled backends replace a trailing
`.eigen` or append their own suffix. **host** runs once. **cmsis** requires
the storage guard only when CMSIS-DSP is enabled.

Each row applies to every native or partial case bound to its source unless
an explicit ID overrides the default for that target. **exact** and **approx**
follow `ESKF_QUAT_APPROX`. **release** selects the full endurance interval.
**short** selects all other builds. Profile names are literal, space separated.
Review scope changes against the case design before editing this table.

| Source | Target | Scope | Mode | Case IDs | Required profiles |
|---|---|---|---|---|---|
| tests/common/test_compile_contracts.py | common.compile_contracts | host | any | * | host-eigen |
| tests/common/test_compile_contracts.py | common.compile_contracts | host | any | TC-C-LAYER-BOUNDARY-DEPENDENCIES TC-R-RING-BUFFER-01 | host-portable |
| tests/common/test_contracts.cpp | common.contracts | backend | any | * | portable |
| tests/common/test_contracts.cpp | common.contracts | backend | any | TC-C-NUMERICAL-PROFILE-MODES | binary32 binary64 |
| tests/common/test_contracts.cpp | common.contracts | backend | any | TC-C-CPP-SUBSET-INDEPENDENCE | INS.binary32 INS.binary64 |
| tests/core/test_accelerometer.cpp | accelerometer.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_accelerometer.cpp | accelerometer.eigen | backend | any | TC-E-OBS-boundary-ownership | AHRS.accelerometer.binary32 AHRS.accelerometer.binary64 INS.accelerometer.binary32 INS.accelerometer.binary64 |
| tests/core/test_accelerometer.cpp | accelerometer.eigen | backend | any | TC-E-OBS-bias-forwarding | INS.accelerometer.binary32 INS.accelerometer.binary64 |
| tests/core/test_aggregate_prediction.cpp | aggregate_prediction.eigen | backend | any | * | binary32 binary64 |
| tests/core/test_codegen.cpp | codegen.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_correction.cpp | correction.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_correction.cpp | correction.eigen | backend | any | TC-E-CORRECT-preparation TC-E-CORRECT-joseph-prior | AHRS.binary32.M1 AHRS.binary32.M2 AHRS.binary32.M3 AHRS.binary32.M4 AHRS.binary32.M6 AHRS.binary64.M1 AHRS.binary64.M2 AHRS.binary64.M3 AHRS.binary64.M4 AHRS.binary64.M6 INS.binary32.M1 INS.binary32.M2 INS.binary32.M3 INS.binary32.M4 INS.binary32.M6 INS.binary64.M1 INS.binary64.M2 INS.binary64.M3 INS.binary64.M4 INS.binary64.M6 |
| tests/core/test_correction.cpp | correction.eigen | backend | any | TC-E-BIAS-UPDATE-all-permissions | INS.binary32.M1 INS.binary32.M2 INS.binary32.M3 INS.binary32.M4 INS.binary32.M6 INS.binary64.M1 INS.binary64.M2 INS.binary64.M3 INS.binary64.M4 INS.binary64.M6 |
| tests/core/test_correction.cpp | correction.eigen | backend | any | TC-E-BIAS-UPDATE-call-local | INS.binary32 INS.binary64 |
| tests/core/test_covariance.cpp | covariance.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_covariance.cpp | covariance.eigen | backend | any | TC-E-PCOV-noise-frame TC-E-PCOV-finalization | INS+AHRS.binary32 INS+AHRS.binary64 |
| tests/core/test_injection_reset.cpp | injection.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_innovation.cpp | innovation.eigen | backend | any | * | binary32.dim1 binary32.dim2 binary32.dim3 binary64.dim1 binary64.dim2 binary64.dim3 |
| tests/core/test_innovation.cpp | innovation.eigen | backend | any | TC-E-INNOV-preparation-composition | AHRS.binary32 AHRS.binary64 |
| tests/core/test_magnetometer.cpp | magnetometer.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_magnetometer.cpp | magnetometer.eigen | backend | any | TC-E-OBS-bias-forwarding | INS.magnetometer.binary32 INS.magnetometer.binary64 |
| tests/core/test_position.cpp | position.eigen | backend | any | * | INS.position.horizontal.binary32 INS.position.horizontal.binary64 INS.position.vertical.binary32 INS.position.vertical.binary64 |
| tests/benchmark/test_attitude.cpp | attitude_regression.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_sequence.cpp | sequence.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/core/test_types.cpp | types.eigen | backend | any | * | INS+AHRS.binary32 INS+AHRS.binary64 |
| tests/core/test_velocity.cpp | velocity.eigen | backend | any | * | INS.velocity.3d.binary32 INS.velocity.3d.binary64 INS.velocity.horizontal.binary32 INS.velocity.horizontal.binary64 |
| tests/runtime/fusion/test_zero_velocity.cpp | zero_velocity.eigen | backend | any | * | double float |
| tests/runtime/gnss/test_lifecycle.cpp | gnss_fusion.eigen | backend | any | * | protocol |
| tests/runtime/gnss/test_lifecycle.cpp | gnss_fusion.eigen | backend | any | TC-SW-GNSS-01 TC-SW-GNSS-02 | binary32 binary64 |
| tests/runtime/gnss/test_measurement.cpp | navigation_measurement.eigen | backend | any | * | binary32 binary64 |
| tests/runtime/gnss/test_reset.cpp | navigation_reset.eigen | backend | any | * | horizontal_position.binary32 horizontal_position.binary64 velocity.binary32 velocity.binary64 vertical_position.binary32 vertical_position.binary64 vertical_velocity.binary32 vertical_velocity.binary64 |
| tests/runtime/gravity/test_conditions.cpp | accelerometer_conditions.eigen | backend | any | * | double float |
| tests/runtime/gravity/test_fusion.cpp | accelerometer_fusion.eigen | backend | any | * | double-ahrs double-ins float-ahrs float-ins |
| tests/runtime/gravity/test_sampling.cpp | accelerometer_sample.eigen | backend | any | * | double float |
| tests/runtime/height/test_height_aiding.cpp | height_aiding.eigen | backend | any | * | binary32 binary64 |
| tests/runtime/height/test_height_aiding.cpp | height_aiding.eigen | backend | any | TC-R-HEIGHT-AIDING-02 | binary64 |
| tests/runtime/history/test_observation_history.cpp | observation_history.eigen | backend | any | * | binary64 |
| tests/runtime/history/test_observation_history.cpp | observation_history.eigen | backend | any | TC-R-OBSERVATION-HISTORY-01 | double |
| tests/runtime/imu/test_bias_limits.cpp | bias_limits.eigen | backend | any | * | double float |
| tests/runtime/imu/test_bias_process_noise.cpp | bias_process_noise.eigen | backend | any | * | double float |
| tests/runtime/imu/test_prediction.cpp | imu_prediction.eigen | backend | any | * | double float |
| tests/runtime/imu/test_process_noise.cpp | imu_process_noise.eigen | backend | any | * | double float |
| tests/runtime/imu/test_vertical_health.cpp | vertical_acceleration_health.eigen | backend | any | * | double float |
| tests/runtime/magnetic/test_filter.cpp | magnetometer_filter.eigen | backend | any | * | double float |
| tests/runtime/magnetic/test_fusion.cpp | magnetometer_fusion.eigen | backend | any | * | AHRS-double AHRS-float INS-double INS-float |
| tests/runtime/magnetic/test_lifecycle.cpp | magnetometer_lifecycle.eigen | backend | any | * | protocol |
| tests/runtime/magnetic/test_lifecycle.cpp | magnetometer_lifecycle.eigen | backend | any | TC-SW-MAGNETIC-01 TC-SW-MAGNETIC-02 TC-SW-MAGNETIC-03 | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/runtime/magnetic/test_model.cpp | magnetic_model.eigen | backend | any | * | binary32 binary64 |
| tests/runtime/session/test_accumulation.cpp | ins_accumulation.eigen | backend | exact | * | binary32 binary64 paired-binary32 paired-binary64 |
| tests/runtime/session/test_accumulation.cpp | ins_accumulation.eigen | backend | exact | TC-R-IMU-ACCUMULATION-04 | session-binary32 session-binary64 |
| tests/runtime/session/test_accumulation.cpp | ins_accumulation.eigen | backend | exact | TC-R-IMU-ACCUMULATION-06 | binary32 binary64 |
| tests/runtime/session/test_accumulation.cpp | ins_accumulation.eigen | backend | approx | * | reject-approx |
| tests/runtime/session/test_accumulation.cpp | ins_accumulation.eigen | backend | approx | TC-R-IMU-ACCUMULATION-06 | reject-approx-binary32 reject-approx-binary64 |
| tests/runtime/session/test_bias_stability.cpp | ins_bias_stability.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_configuration.cpp | ins_configuration.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_continuity.cpp | ins_continuity.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_continuity.cpp | ins_continuity.eigen | backend | short | TC-R-INS-CONTINUITY-08 | binary64-60s |
| tests/runtime/session/test_continuity.cpp | ins_continuity.eigen | backend | release | TC-R-INS-CONTINUITY-08 | binary64-3600s |
| tests/runtime/session/test_covariance_guard.cpp | covariance_guard.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_diagnostics.cpp | ins_diagnostics.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_sensor_faults.cpp | sensor_faults.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_gnss_controls.cpp | gnss_controls.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_ground_effect.cpp | ground_effect.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_initial_attitude.cpp | ins_initial_attitude.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_initial_navigation.cpp | ins_initial_navigation.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_initialization.cpp | ins_initialization.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_input_metadata.cpp | ins_input_metadata.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_input_metadata.cpp | ins_input_metadata.eigen | backend | any | TC-R-SENSOR-INPUT-23 | binary32 binary64 |
| tests/runtime/session/test_navigation_configuration.cpp | navigation_configuration.eigen | backend | any | * | session |
| tests/runtime/session/test_navigation_output.cpp | navigation_output.eigen | backend | any | * | session |
| tests/runtime/session/test_navigation_rate.cpp | navigation_rate_250.eigen | backend | any | * | 250Hz |
| tests/runtime/session/test_navigation_rate.cpp | navigation_rate_400.eigen | backend | any | * | 400Hz |
| tests/runtime/session/test_navigation_rate.cpp | navigation_rate_500.eigen | backend | any | * | 500Hz |
| tests/runtime/session/test_output_predictor.cpp | output_predictor.eigen | backend | any | * | double |
| tests/runtime/session/test_precision.cpp | ins_precision.eigen | backend | any | * | binary32 binary64 |
| tests/runtime/session/test_session.cpp | ins_session.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_source.cpp | ins_source.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_staged.cpp | ins_staged.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_startup.cpp | ins_startup.eigen | backend | any | * | binary64 |
| tests/runtime/session/test_zero_velocity.cpp | ins_zero_velocity.eigen | backend | any | * | session |
| tests/runtime/session/test_zero_velocity.cpp | ins_zero_velocity.eigen | backend | any | TC-R-ZUPT-01 | discontinuity retained-aiding session |
| tests/runtime/test_frame_observations.cpp | frame_observations.eigen | backend | any | * | binary64 |
| tests/runtime/test_height_datum.cpp | height_datum.eigen | backend | any | * | binary64 |
| tests/runtime/test_measurement_fusion.cpp | measurement_fusion.eigen | backend | any | * | double float |
| tests/runtime/test_origin_rebase.cpp | origin_rebase.eigen | backend | any | * | binary32 binary64 |
| tests/runtime/test_origin_rebase.cpp | origin_rebase.eigen | backend | any | TC-R-ORIGIN-REBASE-TRANSACTION TC-R-FRAME-OBSERVATIONS-RECOVERY | binary64 |
| tests/unit/core/test_bias_reset.cpp | bias_reset.eigen | backend | any | * | binary32 binary64 |
| tests/unit/core/test_prediction.cpp | prediction.eigen | backend | any | * | AHRS.binary32 AHRS.binary64 INS.binary32 INS.binary64 |
| tests/unit/core/test_prediction.cpp | prediction.eigen | backend | any | TC-E-PRED-INS-frozen-acceleration | INS.binary32 INS.binary64 |
| tests/unit/math/test_cmsis_dsp_backend.cpp | linalg.storage.cmsis_dsp | cmsis | any | * | cmsis.tail.binary32 cmsis.tail.binary64 |
| tests/unit/math/test_cmsis_dsp_backend.cpp | linalg.storage.cmsis_dsp | cmsis | any | TC-F-LINALG-CONSTRUCTION | cmsis.guard.binary32 cmsis.guard.binary64 |
| tests/unit/math/test_geodetic_ecef.cpp | geodetic_ecef.eigen | backend | any | * | binary64 |
| tests/unit/math/test_geodetic_ecef.cpp | geodetic_ecef.eigen | backend | any | TC-F-GEO-ECEF-REFERENCE TC-F-GEO-ECEF-GRID | partial.binary64 |
| tests/unit/math/test_linalg.cpp | linalg.eigen | backend | any | * | binary32 binary64 |
| tests/unit/math/test_linalg.cpp | linalg.eigen | backend | any | TC-F-LINALG-FINITE TC-F-LINALG-SYMMETRY TC-F-LINALG-NORMALIZE | candidate.binary32 candidate.binary64 |
| tests/unit/math/test_linalg.cpp | linalg.eigen | backend | any | TC-F-LINALG-NORMALIZE-RESULT | controlled.binary32 controlled.binary64 |
| tests/unit/math/test_local_ned.cpp | local_ned.eigen | backend | any | * | binary64 |
| tests/unit/math/test_local_ned.cpp | local_ned.eigen | backend | any | TC-F-GEO-NED-GEOMETRY | partial.binary64 |
| tests/unit/math/test_scalar.cpp | scalar.standard | host | any | * | binary32 binary64 |
| tests/unit/math/test_scalar.cpp | scalar.standard | host | any | TC-F-SCALAR-POWER-RESULT TC-F-SCALAR-RESULT | controlled.binary32 controlled.binary64 |
| tests/unit/math/test_so3.cpp | so3.eigen | backend | any | * | binary32 binary64 |
| tests/unit/math/test_so3.cpp | so3.eigen | backend | any | TC-SO3-EXP-MAP TC-SO3-SMALL-ANGLE-EXP TC-SO3-LOG-MAP TC-SO3-SMALL-ANGLE-LOG TC-SO3-LOG-INVERSE | partial.binary32 partial.binary64 |
| tests/unit/math/test_so3.cpp | so3.eigen | backend | any | TC-SO3-EXP-FAILURE TC-SO3-LOG-FAILURE | controlled+native.binary32 controlled+native.binary64 |
| tests/unit/math/test_so3.cpp | so3.eigen | backend | any | TC-Q-NORMALIZE-RESULT | controlled.binary32 controlled.binary64 |
| tests/unit/math/test_so3_jacobian.cpp | so3.jacobian | backend | any | * | partial.binary32 partial.binary64 |
| tests/unit/math/test_so3_jacobian.cpp | so3.jacobian | backend | any | TC-F-JR-FAILURE | controlled+native.binary32 controlled+native.binary64 |
| tests/unit/math/test_spd_solve.cpp | linalg.spd | backend | any | * | binary32 binary64 |
| tests/unit/math/test_spd_solve.cpp | linalg.spd | backend | any | TC-F-SOLVE-RESULT | controlled+native.binary32 controlled+native.binary64 |
| tests/unit/math/test_spd_solve.cpp | linalg.spd | backend | any | TC-F-SOLVE-CONDITIONING | partial.binary32 partial.binary64 |
| tests/unit/runtime/gnss/test_quality.cpp | gnss_quality.eigen | backend | any | * | binary32 binary64 |
| tests/unit/runtime/gravity/test_magnitude.cpp | accelerometer_magnitude.eigen | backend | any | * | double float |
| tests/unit/runtime/height/test_barometric_altitude.cpp | barometric_altitude.standard | host | any | * | binary32 binary64 |
| tests/unit/runtime/height/test_height_observation.cpp | height_observation.eigen | backend | any | * | binary32 binary64 |
| tests/unit/runtime/height/test_height_observation.cpp | height_observation.eigen | backend | any | TC-R-HEIGHT-AIDING-BARO-02 | binary64 |
| tests/unit/runtime/imu/test_accumulator.cpp | imu_accumulator.eigen | backend | any | * | binary32 binary64 |
| tests/unit/runtime/imu/test_bias_inhibition.cpp | imu_bias_inhibition.eigen | backend | any | * | double float |
| tests/unit/runtime/imu/test_bias_stability.cpp | bias_stability.eigen | backend | any | * | double float |
| tests/unit/runtime/imu/test_history.cpp | imu_history.eigen | backend | any | * | double |
| tests/unit/runtime/magnetic/test_field.cpp | magnetic_field.eigen | backend | any | * | double float |
| tests/unit/runtime/magnetic/test_heading.cpp | magnetic_heading.eigen | backend | any | * | double float |
| tests/unit/runtime/magnetic/test_reference.cpp | magnetic_reference.eigen | backend | any | * | double float |
| tests/unit/runtime/magnetic/test_reset.cpp | magnetometer_reset.eigen | backend | any | * | AHRS-double AHRS-float INS-double INS-float |
| tests/unit/runtime/test_ring_buffer.cpp | runtime.ring_buffer | host | any | * | portable |
| tests/unit/runtime/test_ring_buffer.cpp | runtime.ring_buffer | host | any | TC-R-RING-BUFFER-11 | host-copy-bound |
| tests/unit/runtime/test_tilt_alignment.cpp | tilt_alignment.eigen | backend | any | * | candidate-double candidate-float |
