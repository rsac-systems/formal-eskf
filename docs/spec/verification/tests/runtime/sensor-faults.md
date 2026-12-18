# INS sensor fault regressions

**Status:** Draft

**Scope:** Session responses under [synthetic challenges](../../../../analysis/mitigations.md#assessment-boundary).
Use the binary64 250 Hz session fixture with a fresh stationary start for each
run. Apply the fault at the caller boundary. Motion truth comes from the input
trajectory, independently of filter status, observations and covariance.
These are change detectors. Reassess any observed improvement as well as
regressions. Reproducing an error does not approve its magnitude for flight.

| Case | Name | Contracts | Stimulus | Expected response | Executable test |
|---|---|---|---|---|---|
| TC-R-FAULT-01 | False rest in motion | R-ZUPT, R-IMU-BIAS-INHIBITION, R-ACCELEROMETER-CONDITIONS | Accelerate to 3 m/s, remove GNSS, inject two seconds of landed alone or landed with rest. Resume real aiding. Repeat with ZUPT off. Separately apply 1.3 g without GNSS. | Only enabled ZUPT plus false rest pulls north speed below 1 m/s. No GNSS progress is invented. Updates stop on delayed release and recovered speed is within 0.2 m/s. Check horizontal bias permission and gravity admission separately in both builds. | Native: [session](../../../../../tests/runtime/session/test_sensor_faults.cpp) |
| TC-R-FAULT-02 | Coherent GNSS drift during hover | R-GNSS-QUALITY, R-GNSS-FUSION | Compare clean hover, a 6 m step and a 30 s half-cosine 6 m shift with its analytic north velocity. | Clean error below 0.1 m. A step causes rejection. The gradual fault can leave both streams usable with 300 corrections each and north error between 5 and 7 m. | Native: [session](../../../../../tests/runtime/session/test_sensor_faults.cpp) |
| TC-R-FAULT-03 | Rotation at constant magnetic strength and inclination | R-MAGNETIC-FIELD, R-MAGNETIC-HEADING | Hover with true North fixed. Compare doubled strength against rotation through 30 degrees over 20 s. Hold the final vector for four seconds. | Over the final 100 observations double strength blocks corrections and withdraws magnetic heading. Rotation can leave all 100 corrections accepted and heading available, consistent and unobservable with error over 20 degrees. | Native: [session](../../../../../tests/runtime/session/test_sensor_faults.cpp) |
| TC-R-FAULT-04 | Reject large dynamic gravity errors and recover tilt | R-ACCELEROMETER-FUSION, R-INS-DIAGNOSTICS | After GNSS loss, apply a level 16 s sin⁴ displacement with 6 m/s² peak along one axis and at 45 degrees. Independently create a 10° roll error while level. | Require accepted and rejected intervals and tilt below 1° four seconds after motion. Peak axial/diagonal tilt below 0.8°/1.3° with ZUPT, 1°/1.7° without. No rejection during the separate gyro-error recovery. At 32 s expect below 1° with default warmup. Without ZUPT, retain the adverse 1–2° residual at 32 s and drift above 3° at 60 s for reassessment. | Native: [session](../../../../../tests/runtime/session/test_sensor_faults.cpp) |
