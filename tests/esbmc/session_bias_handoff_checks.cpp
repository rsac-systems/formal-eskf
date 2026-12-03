// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/bias_handoff.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible source-handoff witness"); }

float nondet_float() { std::abort(); }

namespace
{
using namespace bias_handoff_proof;

enum class Change
{
    none,
    accelerometer_device,
    accelerometer_calibration,
    gyroscope_device,
    gyroscope_calibration,
    both,
    missing_accelerometer,
    missing_gyroscope
};

Stability record(unsigned tag)
{
    Stability value;
    value.anchor(0) = double(tag);
    value.anchor(1) = -0.;
    value.anchor(2) = std::numeric_limits<double>::quiet_NaN();
    value.eligible_us = 20'000'000 + tag;
    value.last_eligible_us = 30'000'000 + tag;
    value.estimate_us = 29'000'000 + tag;
    value.evaluation_us = 30'000'000 + tag;
    value.device_id = 100 + tag;
    value.calibration = static_cast<std::uint8_t>(tag);
    value.stable = value.learning = true;
    return value;
}

Input sample(Change change)
{
    Input value;
    value.time_us = 104000;
    value.angular_period_us = 3999;
    value.acceleration_period_us = 4001;
    value.source = {1, 2, 3, 4};
    value.delta_angle_b(0) = 0.1;
    value.delta_velocity_b(2) = -0.;
    switch (change)
    {
    case Change::none:
        break;
    case Change::accelerometer_device:
        ++value.source.accelerometer_id;
        break;
    case Change::accelerometer_calibration:
        ++value.source.accelerometer_calibration;
        break;
    case Change::gyroscope_device:
        ++value.source.gyroscope_id;
        break;
    case Change::gyroscope_calibration:
        ++value.source.gyroscope_calibration;
        break;
    case Change::both:
        ++value.source.accelerometer_id;
        ++value.source.gyroscope_calibration;
        break;
    case Change::missing_accelerometer:
        value.source.accelerometer_id = 0;
        break;
    case Change::missing_gyroscope:
        value.source.gyroscope_id = 0;
        break;
    }
    return value;
}

void populate(Session & session, double accel_variance, double gyro_variance, bool old_fault)
{
    session.m_imu_history.m_previous = sample(Change::none);
    session.m_imu_history.m_previous.time_us = 100000;
    session.m_startup.m_parameters.accelerometer_bias_variance = accel_variance;
    session.m_startup.m_parameters.gyroscope_bias_variance = gyro_variance;
    session.m_accelerometer_stability.m_state = record(1);
    session.m_gyroscope_stability.m_state = record(2);
    session.m_imu_source_changes.accelerometer_time_us = 80000;
    session.m_imu_source_changes.gyroscope_time_us = 81000;
    session.m_bias_stability_completion = 90000;
    session.m_completed_fusion_us = 95000;
    session.m_time_us = session.m_covariance_time_us = 95000;
    session.m_bias_stability_hold = true;
    session.m_bias_stability_in_air = true;
    session.m_zero_velocity.m_previous_rest = true;
    session.m_zero_velocity.m_state.attempts = 42;
    session.m_zero_velocity.m_state.variance = -0.;
    session.m_fault = old_fault;
    session.m_fault_count = std::numeric_limits<std::uint64_t>::max();
    session.m_statistics.errors = std::numeric_limits<std::uint64_t>::max();
    session.m_operation = Operation::input;
    session.m_failure_operation = Operation::prediction;
    session.m_failure_status = Status::domain_error;
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            session.m_covariance(row, column) = double(100 * row + column + 1);
        }
    }
    session.m_covariance(0, 0) = -0.;
    session.m_covariance(14, 14) = std::numeric_limits<double>::quiet_NaN();
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        session.m_state.b_a(axis) = double(axis + 1);
        session.m_state.b_g(axis) = -double(axis + 1);
    }
}
} // namespace

int main()
{
    auto const parameters = session_proof::profile::session_parameters<Session>();
    double const nan = std::numeric_limits<double>::quiet_NaN();
    double const inf = std::numeric_limits<double>::infinity();
    for (auto change :
         {Change::none, Change::accelerometer_device, Change::accelerometer_calibration, Change::gyroscope_device,
          Change::gyroscope_calibration, Change::both, Change::missing_accelerometer, Change::missing_gyroscope})
    {
        for (double accel_variance : {0.25, -0., -1., inf, nan})
        {
            for (double gyro_variance : {0.0025, -0., -1., inf, nan})
            {
                for (unsigned mask = 0; mask < 8; ++mask)
                {
                    Session session{parameters};
                    populate(session, accel_variance, gyro_variance, (mask & 4) != 0);
                    check(session, sample(change), 104001, {(mask & 1) != 0, (mask & 2) != 0});
                }
            }
        }
    }

    // Already-admitted metadata must not reset the new monitor a second time.
    Session session{parameters};
    populate(session, 0.25, 0.0025, false);
    auto const input = sample(Change::both);
    check(session, input, 104001, {true, true});
    session.m_accelerometer_stability.m_state = record(7);
    session.m_gyroscope_stability.m_state = record(8);
    check(session, input, 104001, {true, true});
}
