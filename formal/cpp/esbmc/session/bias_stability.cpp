// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "geographic_frame.hpp"

namespace stability_session_proof
{
using namespace session_proof;
using Monitor = Session::bias_stability_type;
using Record = Monitor::State;
using Conditions = Monitor::Conditions;

struct Outcomes
{
    Record accelerometer, gyroscope;
    bool accelerometer_result, gyroscope_result;
};

Session * owner;
Outcomes const * supplied;
unsigned calls;
Session::vector3_type expected_accelerometer_variance, expected_gyroscope_variance;
bool old_hold, old_air, expected_takeoff;
std::uint64_t old_time, old_completion, old_covariance_time, evaluation;

bool same_record(Record const & a, Record const & b)
{
    return geographic_frame_proof::same_matrix(a.anchor, b.anchor) && a.eligible_us == b.eligible_us &&
           a.last_eligible_us == b.last_eligible_us && a.estimate_us == b.estimate_us &&
           a.evaluation_us == b.evaluation_us && a.device_id == b.device_id && a.calibration == b.calibration &&
           a.stable == b.stable && a.learning == b.learning;
}

void clocks()
{
    __ESBMC_assert(owner->m_time_us == old_time && owner->m_covariance_time_us == old_covariance_time &&
                       owner->m_completed_fusion_us == old_completion && owner->m_bias_stability_hold == old_hold,
                   "Bias monitoring preserves estimate clocks and held evidence until both monitors are evaluated");
}
} // namespace stability_session_proof

namespace formal_eskf::runtime
{
template <>
bool BiasStability<session_proof::Backend>::update(std::uint64_t estimate_us, std::uint64_t evaluation_us,
                                                   vector_type const & bias, vector_type const & variance, double limit,
                                                   Conditions const & conditions)
{
    using namespace stability_session_proof;
    __ESBMC_assert(calls < 2, "Session evaluates each bias monitor at most once per completed estimate");
    bool const accelerometer = calls++ == 0;
    __ESBMC_assert(this == (accelerometer ? &owner->m_accelerometer_stability : &owner->m_gyroscope_stability),
                   "Session keeps accelerometer and gyroscope qualifications independent and ordered");
    __ESBMC_assert(&bias == (accelerometer ? &owner->m_state.b_a : &owner->m_state.b_g) &&
                       estimate_us == old_completion && evaluation_us == evaluation &&
                       session_proof::same(limit, accelerometer ? owner->m_settings.bias_limits.accelerometer
                                                                : owner->m_settings.bias_limits.gyroscope),
                   "Bias monitor receives its actual estimate, configured limit and distinct delayed/latest epochs");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        Scalar const expected_variance =
            accelerometer ? expected_accelerometer_variance(axis) : expected_gyroscope_variance(axis);
        bool const learning = accelerometer ? owner->m_bias_learning_result.bias_update.accelerometer[axis]
                                            : owner->m_bias_learning_result.bias_update.gyroscope[axis];
        __ESBMC_assert(session_proof::same(variance(axis), expected_variance) && conditions.learning[axis] == learning,
                       "Each monitor receives its three matching diagonal variances and learning permissions");
    }
    auto const & parameters = owner->m_bias_learning.parameters();
    auto const & health = owner->m_vertical_health.state();
    __ESBMC_assert(
        conditions.enabled == (accelerometer ? parameters.accelerometer_enabled : parameters.gyroscope_enabled) &&
            conditions.tilt_aligned == owner->m_tilt_alignment.aligned() &&
            conditions.health_available ==
                (health.last_update_time_us == old_time && succeeded(owner->m_bias_learning_result.status)) &&
            conditions.filter_fault == (health.bad_vertical_acceleration || health.bad_clipping) &&
            conditions.held == old_hold && conditions.takeoff == expected_takeoff,
        "Session forwards the shared health mask, individual enable, tilt, hold and known takeoff conditions");
    clocks();
    bool const accepted = accelerometer ? supplied->accelerometer_result : supplied->gyroscope_result;
    if (accepted)
    {
        // A successful monitor result remains unconstrained here; its transition
        // equations and invariant are checked in the matching producer queries.
        m_state = accelerometer ? supplied->accelerometer : supplied->gyroscope;
    }
    return accepted;
}
} // namespace formal_eskf::runtime

namespace stability_session_proof
{
void check(Session & session, Outcomes const & outcomes)
{
    owner = &session;
    supplied = &outcomes;
    calls = 0;
    old_hold = session.m_bias_stability_hold;
    old_air = session.m_bias_stability_in_air;
    old_time = session.m_time_us;
    old_covariance_time = session.m_covariance_time_us;
    old_completion = session.m_completed_fusion_us;
    evaluation = session.m_imu_history.latest_time_us();
    expected_takeoff = session.m_imu_context.land.known && !session.m_imu_context.land.landed && !old_air;
    bool const admitted = !session.m_fault && session.m_phase == Session::Phase::idle && old_completion != 0 &&
                          old_completion == old_time && session.m_bias_stability_completion != old_completion;
    auto const previous_watermark = session.m_bias_stability_completion;
    auto const old_accelerometer = session.m_accelerometer_stability.state();
    auto const old_gyroscope = session.m_gyroscope_stability.state();
    auto const state = session.m_state;
    Scalar covariance_before[225], covariance_after[225];
    covariance_oracle::flatten(session.m_covariance, covariance_before);
    // Independent concrete storage coordinates avoid a second symbolic 15x15
    // selection in each oracle. The production accessor still executes normally.
    auto const & cells = covariance_oracle::cells(session.m_covariance);
    expected_accelerometer_variance(0) = cells.c9.c9;
    expected_accelerometer_variance(1) = cells.c10.c10;
    expected_accelerometer_variance(2) = cells.c11.c11;
    expected_gyroscope_variance(0) = cells.c12.c12;
    expected_gyroscope_variance(1) = cells.c13.c13;
    expected_gyroscope_variance(2) = cells.c14.c14;
    auto const old_fault = session.m_fault;
    auto const old_phase = session.m_phase;

    session.update_bias_stability();
    // Monitoring the same estimate again must never earn another interval.
    session.update_bias_stability();

    __ESBMC_assert(calls == (admitted ? 2U : 0U),
                   "Only a fresh completed idle estimate evaluates both monitors, and a repeated call is inert");
    __ESBMC_assert(same_record(session.m_accelerometer_stability.state(), admitted && outcomes.accelerometer_result
                                                                              ? outcomes.accelerometer
                                                                              : old_accelerometer) &&
                       same_record(session.m_gyroscope_stability.state(),
                                   admitted && outcomes.gyroscope_result ? outcomes.gyroscope : old_gyroscope),
                   "Session retains each independent monitor result and preserves rejected monitor updates");
    __ESBMC_assert(
        session.m_bias_stability_completion == (admitted ? old_completion : previous_watermark) &&
            session.m_bias_stability_hold == (!admitted && old_hold) &&
            session.m_bias_stability_in_air ==
                (admitted && session.m_imu_context.land.known ? !session.m_imu_context.land.landed : old_air),
        "Session consumes hold evidence and the completion watermark once, retaining unknown land state");
    covariance_oracle::flatten(session.m_covariance, covariance_after);
    for (unsigned coefficient = 0; coefficient < 225; ++coefficient)
    {
        __ESBMC_assert(geographic_frame_proof::same(covariance_before[coefficient], covariance_after[coefficient]),
                       "Bias qualification preserves every covariance coefficient");
    }
    __ESBMC_assert(startup_proof::same_state(session.m_state, state) && session.m_time_us == old_time &&
                       session.m_covariance_time_us == old_covariance_time &&
                       session.m_completed_fusion_us == old_completion && session.m_fault == old_fault &&
                       session.m_phase == old_phase,
                   "Bias qualification never changes the estimator state, covariance, clocks or fault/phase");
}
} // namespace stability_session_proof

void verify_session_bias_stability(session_proof::Session session, stability_session_proof::Outcomes outcomes)
{
    stability_session_proof::check(session, outcomes);
}
