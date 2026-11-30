// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "session_fixture.hpp"

namespace accumulation_test
{
struct Layout
{
    static constexpr std::size_t imu_accumulation_capacity = 32;
    static constexpr std::size_t imu_capacity = 64, context_capacity = 256;
    static constexpr std::size_t gnss_capacity = 32, magnetic_capacity = 128, barometer_capacity = 256;
    static constexpr std::uint64_t gravity_interval_us = 10000;
    static constexpr std::size_t ground_effect_capacity = 64;
    static constexpr bool barometer_aiding = true, gravity_aiding = true, ground_effect = true, magnetic_model = true;
};

inline constexpr formal_eskf::runtime::TimingParameters timing{10000, 200, 0, 0, 0};

template <typename Scalar> using Session = formal_eskf::runtime::InsSession<formal_eskf::test::Backend<Scalar>, Layout>;

template <typename Scalar> typename Session<Scalar>::Parameters parameters()
{
    auto p = ins_test_profile::parameters<Session<Scalar>>();
    if constexpr (std::is_same_v<Scalar, float>)
    {
        p.geographic_precision = {0.001, 0x1p-24};
        p.estimator.quaternion_squared_norm_tolerance = 0x1p-16f;
        p.output.gravity_m_s2 = p.estimator.gravity_n(2);
        p.output.minimum_quaternion_norm = p.estimator.minimum_quaternion_norm;
        p.output.quaternion_squared_norm_tolerance = p.estimator.quaternion_squared_norm_tolerance;
    }
    p.accumulation.input = {formal_eskf::runtime::ImuIntegration::integrated,
                            Scalar(0.01),
                            p.estimator.minimum_quaternion_norm,
                            Scalar(1),
                            3800,
                            4200,
                            16000,
                            200,
                            200,
                            400,
                            400};
    p.accumulation.limits = {1, 1};
    p.accumulation.timing = p.observation_timing.imu;
    p.accumulation.timing.filter_interval_us = 10000;
    p.accumulation.timing.minimum_period_us = 6000;
    p.accumulation.timing.maximum_period_us = 16000;
    p.accumulation.timing.maximum_interval_us = 16000;
    p.accumulation.timing.maximum_lag_us = 600000;
    // Explicit synthetic effective rate variances; no raw-variance/count conversion.
    typename formal_eskf::configuration::Ins::template ProcessNoise<typename Session<Scalar>::backend_type> noise;
    using Vector = typename Session<Scalar>::vector3_type;
    noise.specific_force_variance = Vector::from_row_major({Scalar(0.8), Scalar(0.9), Scalar(1.1)});
    noise.angular_rate_variance = Vector::from_row_major({Scalar(0.002), Scalar(0.003), Scalar(0.004)});
    noise.accelerometer_bias_random_walk_variance_density =
        Vector::from_row_major({Scalar(1e-6), Scalar(1e-6), Scalar(1e-6)});
    noise.gyroscope_bias_random_walk_variance_density =
        Vector::from_row_major({Scalar(1e-8), Scalar(1e-8), Scalar(1e-8)});
    p.accumulation.effective_noise = noise;
    p.output.nominal_interval_s = 0.01;
    p.output.aggregate_limits = {1, 1};
    p.settings.imu.nominal_interval_s = Scalar(0.01);
    return p;
}
} // namespace accumulation_test
