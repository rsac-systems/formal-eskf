# Integrated IMU proof boundaries

Use the ESBMC runner with the suite names below. Select both binary32 and
binary64. The native controls in `tests/tools/test_esbmc.sh --integrated-imu`
exercise the same harnesses with distinct inputs, replies and failure points.
They do not replace symbolic execution.

## Input boundaries

For [R-SENSOR-INPUT](../../requirements/runtime/sensor-input.md),
`sensor-input` checks IMU identity, clipping metadata, age, period bounds,
increasing time and discontinuity precedence under valid timing parameters.
It checks conversion of each body increment with its own interval. An ordered
pair within the admitted elapsed range uses the previous sample's rates only
for a positive gap beyond tolerance. The previous durations must be positive.
The aggregate handoff preserves start, endpoint and arrival times and includes
any hold exactly once.

The source profiles call the current GNSS, magnetic and barometer push
methods with an arbitrary sample, timing limits and prior watermarks. They
check logical and physical identity, calibration changes, invalid payload
handling at admission, age and spacing, delayed time and the typed record
at ring handoff. The represented mean must be in the positive uint32
microsecond range and the selected ring must have its configured capacity
with a count in range. The reset summary supplies the zero count before a
possible push. The push summary observes every field. Neither summary
establishes retained slot contents. The historical
[observation history](observation-history.md) extraction remains separate.

The observation profiles in `frame-helpers` check one to three projected
position or velocity components with an offset. These checks start
at typed inputs. Correct device units, calibration, clock synchronization and
mapping from actual adapter fields require independent producer evidence.

## Accumulation

For [R-IMU-ACCUMULATION](../../requirements/runtime/imu/accumulation.md),
`imu-accumulation` checks the 32-sample specialization. The schedule profile
checks rounding, capacity, target and minimum intervals. Seed checks parameter
admission, the first endpoint and reset. Segment checks the two duration
guards, angular travel, rotation composition and velocity transport. The push
profile checks a single transition of the complete owner, including ordered
hold and real segments, source changes, clipping, rescheduling and publication.
It compares every retained field after a partial group or failure.

The prior mean must be finite, each accumulated interval within the duration
limit and a nonempty group must start no later than its endpoint. Initialization
and reset establish these premises. The push check verifies preservation and
the mean supplied to rescheduling. Segment and schedule calls in that check
use summaries with their own source profiles. Their results may fail.
The push profile checks the complete angular duration before conversion and
tests the cadence for an arbitrary converted value. The aggregate handoff
in `sensor-input` checks the actual microsecond-to-second conversion.
Quaternion norm, Exp, composition, rotation and Log have separate contracts.

For the accumulator header only, use the existing two-argument minimum and
maximum reference models. The verifier's double minimum overload returns an
integer, and its maximum selects the second operand on a tie. Check the
`height-process` library timing and scalar minimum/maximum profiles for these models.
The native controls use the unmodified standard library.

## Integrated prediction

For [E-PRED-AGGREGATE](../../requirements/core/aggregate-prediction.md),
`aggregate-prediction` checks the nominal path from input validation through
the two bias intervals, raw and corrected angle limits, endpoint rotation,
velocity and trapezoidal position. It observes arguments at the SO(3)
boundaries and allows failing replies.

The joint profile checks stage order, all transition coefficients, noise
scaling, transported bases and the entire candidate supplied to finalization.
It checks separate and in-place destinations independently for state and
covariance, including failure after private updates. It uses the nominal
profile for the shared stages, the INS finite and finish profiles in `reset`
for the covariance guards and finalizer, and separate linear algebra contracts
for the matrix products. The caller checks their operands and propagation of
arbitrary replies. It does not prove backend arithmetic, positive
semidefiniteness under rounding or a deployed error bound.
