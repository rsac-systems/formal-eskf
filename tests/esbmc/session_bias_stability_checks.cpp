// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/bias_stability.cpp"
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible bias-monitor session witness"); }

float nondet_float() { std::abort(); }

namespace
{
using namespace stability_session_proof;
using Record = stability_session_proof::Record;

enum class Guard
{
    fresh,
    faulted,
    magnetic_pending,
    completion_pending,
    no_completion,
    different_estimate,
    already_observed
};

Record record(unsigned tag)
{
    Record value;
    value.anchor(0) = double(tag);
    value.anchor(1) = -0.;
    value.anchor(2) = std::numeric_limits<double>::quiet_NaN();
    value.eligible_us = 20'000'000 + tag;
    value.last_eligible_us = 30'000'000 + tag;
    value.estimate_us = 29'000'000 + tag;
    value.evaluation_us = 30'000'000 + tag;
    value.device_id = 100 + tag;
    value.calibration = static_cast<std::uint8_t>(tag);
    value.stable = true;
    value.learning = true;
    return value;
}

void populate(Session & session, unsigned mask, Guard guard)
{
    session.m_time_us = session.m_covariance_time_us = session.m_completed_fusion_us = 100000;
    session.m_imu_history.m_previous.time_us = 160000;
    session.m_bias_stability_completion = 90000;
    session.m_accelerometer_stability.m_state = record(1);
    session.m_gyroscope_stability.m_state = record(2);
    session.m_tilt_alignment.m_aligned = (mask & 1) != 0;
    session.m_vertical_health.m_state.last_update_time_us = (mask & 2) != 0 ? 100000 : 99999;
    session.m_vertical_health.m_state.bad_vertical_acceleration = (mask & 4) != 0;
    session.m_vertical_health.m_state.bad_clipping = (mask & 8) != 0;
    session.m_bias_stability_hold = (mask & 16) != 0;
    session.m_imu_context.land.known = (mask & 32) != 0;
    session.m_imu_context.land.landed = (mask & 64) != 0;
    session.m_bias_stability_in_air = (mask & 128) != 0;
    session.m_bias_learning_result.status = (mask & 256) != 0 ? Status::domain_error : Status::success;
    auto parameters = session.m_bias_learning.parameters();
    parameters.accelerometer_enabled = (mask & 512) != 0;
    parameters.gyroscope_enabled = (mask & 1024) != 0;
    session.m_bias_learning = Session::bias_learning_type{parameters};
    session.m_settings.bias_limits.accelerometer = 0.4;
    session.m_settings.bias_limits.gyroscope = 0.15;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        session.m_state.b_a(axis) = double(axis + 1);
        session.m_state.b_g(axis) = -double(axis + 1);
        session.m_bias_learning_result.bias_update.accelerometer[axis] = ((mask >> axis) & 1) != 0;
        session.m_bias_learning_result.bias_update.gyroscope[axis] = ((mask >> (axis + 3)) & 1) != 0;
    }
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            session.m_covariance(row, column) = double(100 * row + column + 1);
        }
    }
    session.m_covariance(13, 13) = -0.;
    session.m_covariance(14, 14) = std::numeric_limits<double>::quiet_NaN();

    switch (guard)
    {
    case Guard::fresh:
        break;
    case Guard::faulted:
        session.m_fault = true;
        break;
    case Guard::magnetic_pending:
        session.m_phase = Session::Phase::magnetic_model;
        break;
    case Guard::completion_pending:
        session.m_phase = Session::Phase::fusion_completion;
        break;
    case Guard::no_completion:
        session.m_completed_fusion_us = 0;
        break;
    case Guard::different_estimate:
        session.m_completed_fusion_us = 99999;
        break;
    case Guard::already_observed:
        session.m_bias_stability_completion = session.m_completed_fusion_us;
        break;
    }
}
} // namespace

int main()
{
    auto const parameters = session_proof::profile::session_parameters<Session>();
    for (auto guard : {Guard::fresh, Guard::faulted, Guard::magnetic_pending, Guard::completion_pending,
                       Guard::no_completion, Guard::different_estimate, Guard::already_observed})
    {
        for (unsigned mask = 0; mask < 2048; ++mask)
        {
            Session session{parameters};
            populate(session, mask, guard);
            Outcomes const outcomes{record(3), record(4), (mask & 1) != 0, (mask & 2) != 0};
            check(session, outcomes);
        }
    }

    // Each scenario above now checks all 225 covariance coefficients, including
    // the signed-zero and NaN diagonal values and every unrelated block.
}
