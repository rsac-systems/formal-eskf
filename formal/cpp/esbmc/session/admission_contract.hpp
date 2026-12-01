// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"
#include "vertical_reset_contract.hpp"

namespace formal_eskf::runtime
{
// Qualified by session/admission.cpp and admission_frame.cpp for this exact
// backend/layout. Keep rejection writes explicit so caller proofs need not
// re-encode the bias/gravity aggregate reset. No outcome is assumed successful.
template <> bool session_proof::Session::accept_imu(ImuInput const & sample, std::uint64_t arrival_us)
{
    bool const accepted = sample.time_us > m_time_us && sample.time_us <= arrival_us &&
                          arrival_us - sample.time_us <= m_settings.output.maximum_age_us &&
                          sample.angular_period_us >= m_imu_timing.minimum_period_us &&
                          sample.angular_period_us <= m_imu_timing.maximum_period_us &&
                          sample.acceleration_period_us >= m_imu_timing.minimum_period_us &&
                          sample.acceleration_period_us <= m_imu_timing.maximum_period_us &&
                          sample.accelerometer_clipping == 0 && sample.gyroscope_clipping == 0;
    if (accepted)
    {
        return true;
    }

    ++m_statistics.rejections;
    m_bias_learning_result.status = Status::success;
    m_bias_learning_result.high_dynamics = true;
    m_bias_learning_result.specific_force_peak = 0;
    m_bias_learning_result.angular_rate_peak = 0;
    m_vertical_health.reset();
    m_gravity.active = false;
    m_gravity.clipping_available = true;
    auto & sampler = m_gravity.sampler;
    sampler.m_interval_us = 0;
    sampler.m_samples = 0;
    sampler.m_clipping_mask = 0;
    sampler.m_average_period_us = 5000;
    sampler.m_required_samples = 2;
    sampler.m_target_period_us = 10000;
    sampler.m_minimum_period_us = 5000;
    sampler.m_magnitude.m_initialized = false;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        m_bias_learning_result.bias_update.accelerometer[axis] = false;
        m_bias_learning_result.bias_update.gyroscope[axis] = false;
        sampler.m_delta_velocity(axis) = 0;
        sampler.m_magnitude.m_filtered_specific_force_b(axis) = 0;
    }
    m_average_imu_interval = m_settings.imu.nominal_interval_s;
    return false;
}
} // namespace formal_eskf::runtime
