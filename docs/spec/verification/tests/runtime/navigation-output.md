# Navigation Output Acceptance Tests

**Status:** Draft

**Scope:** [R-NAV-OUTPUT](../../../requirements/runtime/navigation-output.md), its
[PX4 binding](../../../requirements/integration/px4/publication.md#navigation-output-binding),
and existing session/replay callers. No independent odometry tracker is included.

**Level / purpose:** Component geometry/metadata, session/adapter integration,
actual PX4 consumer behavior and regression of existing outputs.

**Profiles:** Supported binary64 session and declared replay/PX4 bindings. Record
actual algorithm, backend, precision and rate settings per execution. Unimplemented
aggregate/binary32/faster modes do not inherit support. Reuse the
[PX4 profile](../../../profiles/px4-sih-250hz.md) and staged/frame-domain profiles without
introducing new timeout or error constants.

**Setup:** Deterministic monotonic IMU/measurement/context sequences through actual
runtime and adapter callers. Include motion, nonzero IMU offset/rotation rates,
tilted attitudes and correlated positive-definite P. Record main/current/publication
epochs and reference/datum identity. Use independent analytic rigid geometry and
separately validated geodesy/projection calculations. Controller/Commander tests
execute their pinned logic with controlled topics and time; mocked verdicts test
wiring only. Do not change consumers or bypass their guards to pass.

**Regression:** Run affected families after output, reference, reset, capability,
predictor, publication or consumer changes. Reuse existing fixtures with adequate
oracles/scope. The registered session cases execute through the native runner. Replay and actual
PX4 consumer fixtures run through their existing integration targets.

## Cases

| Case ID | Name | Requirement / clause | Conditions, inputs and action | Expected result and oracle | Executable test |
|---|---|---|---|---|---|
| TC-R-NAV-OUTPUT-01 | Product identity and geometry | R-NAV-OUTPUT 1, 2, 5 | Pre-attachment/attached output; stationary and moving/rotating body; zero/nonzero mounting offset; distinct main/current epochs; fixed tangent replay versus PX4 projection; present/missing MSL datum | Analytic point and rotational-velocity transport; independent geodesy/projection/altitude-difference oracle. Correct frame, point, units, session identity and separate sample/publication times. No hidden state mutation or swapped binding. Exercise actual replay exports and PX4 topics. | Partial: [session](../../../../../tests/runtime/session/test_navigation_output.cpp); actual PX4 [module](../../../../../tests/integration/px4/ModuleTest.cpp) and replay fixtures below. |
| TC-R-NAV-OUTPUT-02 | Representation versus reset | R-NAV-OUTPUT 3, 4; PX4-OUT | Feedback, first attachment, GNSS/height/heading resets, multiple same-epoch resets, nonzero lever arm, repeated publication, rollover and repeated internal rebase under motion | Independent ordered event/geometry oracle. Feedback moves output without reset; rebase preserves physical output/reference within bound. Real resets update current/history and report actual deltas exactly once; translations add and rotations compose in order. Verify component/aggregate counters separately, retaining the documented PX4 difference. Actual position controller adjusts older setpoints once and treats newer setpoints according to its timestamp rule. | Partial: [session](../../../../../tests/runtime/session/test_navigation_output.cpp), [binary32 and binary64 reset reporting](navigation-precision.md) in TC-R-NAV-PRECISION-04; actual PX4 [module](../../../../../tests/integration/px4/ModuleTest.cpp) and replay fixtures below. |
| TC-R-NAV-OUTPUT-03 | Delayed uncertainty provenance | R-NAV-OUTPUT 2; R-PX4-FRAME-OUTPUT | Correlated delayed P with distinct current attitude/position; mounting offset; frame rotation/rebase; unavailable fields; delayed/current time skew | Independently rotate full delayed 3x3 blocks with matching delayed state, then extract specified variances. Check body-local odometry orientation and navigation-frame heading/tilt proxies. Portable output identifies covariance epoch/point/limits; PX4 retains existing wire fields. No current/full-body covariance, invented zero uncertainty or datum-error claim. | Partial: [session](../../../../../tests/runtime/session/test_navigation_output.cpp); actual PX4 [module](../../../../../tests/integration/px4/ModuleTest.cpp) and replay fixtures below. |
| TC-R-NAV-OUTPUT-04 | Partial service and real consumers | R-NAV-OUTPUT 4, 5; PX4-OUT | Tilt-only, heading, relative height, reference before alignment, first attachment, source loss/recovery at existing timeout boundaries, history/numerical fault and restart; publication failure; actual Commander/controller inputs | Independent capability/phase table and owner contracts. Supported attitude/height continue; no premature global publication or false North/MSL. Absent-origin metadata follows PX4. Vertical compatibility flags do not promote portable/global capability. Real consumers enforce mode/freshness/reset rules. Earlier valid publications retain their epochs; stale values do not acquire false new progress. Restart cannot claim uninterrupted motion. Failed delivery is observable; reads/publication cause no duplicate fusion/reset. | Partial: [session](../../../../../tests/runtime/session/test_navigation_output.cpp); actual PX4 [module](../../../../../tests/integration/px4/ModuleTest.cpp) and replay fixtures below. |

For the admission checks in TC-R-NAV-OUTPUT-01 use the
[origin profile](../../../profiles/px4-origin-rebasing.md). At the equator
and zero longitude, East equals the ECEF Y displacement. Check both adjacent
values and equality at 1 km (trigger and datum), 2 km (frame) and 100 m/s
(speed). Check datum expiry at 30 s with one microsecond on either side
and reject a future datum. For both height limits perturb the ECEF radius
by one binary64 step before computing Down.

At 84° latitude, 1° of longitude spans about 11.7 km. East offsets of
570/600 m and 1,150/1,200 m straddle the two rotation thresholds before
the distance thresholds. Check each inclusive comparison separately by
moving its cutoff one binary64 step around the represented angle. Repeat
the comparison check at both latitude limits. The cutoff tests isolate
branch decisions. The physical offsets check the default policy.

The moving partition of TC-R-NAV-OUTPUT-01 starts on the equator at
179.99° E and 535 m ellipsoid height. Accelerate east at 10 m/s² for 5 s,
then coast at 50 m/s for 45 s. Divide analytic distance by the equatorial
radius plus height for angular travel. Multiply by the fixed projection
radius for public East. Check each current output to half a cruise sample
(0.1 m) and one acceleration sample (0.04 m/s). Keep the original reference,
cross the dateline and require two automatic 1 km rebases without odometry
resets. The delayed local position returns to zero within 1 µm, while current
local East retains the 10.6 m travelled over the 212 ms lag. These are fixture
resolution checks, separate from global geodesy and flight acceptance.

Continue at 50 m/s with barometric aiding and no new GNSS fix for 20 s.
The last paired fix preceded cutoff by 96 ms. The current and delayed positions
are then approximately 1,004.8 m and 994.2 m from it. Under the
[held datum limits](../../../profiles/px4-origin-rebasing.md), require
[R-INS-CAPABILITIES](../../../requirements/runtime/ins-capabilities.md) to
withdraw MSL availability and aiding with an unreferenced reason. Attitude
and aided relative height remain available. Queue one fresh paired fix.
Require recovery after the 212 ms delay, with no recovery on receipt alone.

Using that fix as the new datum, continue east at 50 m/s for 20 s from
its sample time. Apply −12.5 m/s² eastward acceleration for 8 s, then
coast west for 100 ms. The reversal has zero net displacement. From the
prescribed motion the current point is 995 m east of the fix and the point
212 ms earlier is about 1,005.5 m east. Keep MSL unavailable with relative
height still aided. After 53 more ticks both points are back in range.
Require MSL recovery without another fix, availability at a current age of
30 s and withdrawal on the next 4 ms tick while the delayed age is still
below 30 s. No position accuracy or flight envelope is inferred from this
admission test.

## Oracle and evidence limits

Event counts, admission partitions and integer epoch comparisons are exact within
the specified counter width; include wrap boundaries. Numerical tests use
[C-NUMERICAL-ACCEPTANCE](../../../requirements/common/numerical-acceptance.md) and the
declared frame domain, with independent per-quantity bounds fixed before acceptance.
Include large/small admitted coordinates, boundary longitudes and correlated
priors. Unknown geographic/error/resource bounds remain gaps.

Current body output with delayed IMU covariance is an intentional proxy. Do not
test it against full lever-arm/current covariance and call that absent feature
implemented. Feedback tests check motion tracking as well as continuity; a
constant trajectory or copied main P cannot establish the output claim.

The PX4 fixture executes `navigation_output_contract`, `body_reference_output`,
`navigation_covariance_frame`, `delayed_heading_reset`, origin/attachment tests and
`staged_consumers`. It links the pinned position/attitude controllers and Commander
checks without replacing their verdicts. Replay binding metadata and exports are
checked by [replay tests](../../../../../tests/replay/test_replay_session.py).
Per-target geographic error and resource qualification is still separate.

Four IDs denote scenario families, not four executions or a coverage fraction.
Existing predictor/frame tests are dependencies, not complete composition evidence.
These planned cases establish no physical accuracy, tracking-stability bound,
target WCET, flight readiness or source-level proof.

## Review

Native and integration bindings do not promote the requirement to Approved or
close physical/error/resource qualification. Formal evidence refresh is deferred.
