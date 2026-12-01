// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/parameter_domain.cpp"
#include "../../formal/cpp/esbmc/session/parameter_dependencies.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible parameter-domain witness"); }

float nondet_float() { std::abort(); }

void check_session_parameter_domain(session_proof::Session::Parameters const & parameters)
{
#if !FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
    check_session_parameter_gnss(parameters);
#endif
    for (bool accepted_quality : {false, true})
    {
        for (bool accepted_squares : {false, true})
        {
            for (bool accepted_durations : {false, true})
            {
#if !FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
                if (!accepted_quality || !accepted_squares || !accepted_durations)
                {
                    continue;
                }
#endif
                parameter_domain::quality_accepted = accepted_quality;
                parameter_domain::squares_accepted = accepted_squares;
                parameter_domain::durations_accepted = accepted_durations;
                auto const expected = parameter_domain::expected_error(parameters);
                for (unsigned character = 0; character < std::max<std::size_t>(1, expected.size); ++character)
                {
                    check_session_parameter_domain(parameters, character, accepted_quality);
                }
            }
        }
    }
}

int main()
{
    using namespace session_proof;
    parameter_dependencies::Inputs algorithms{};
    for (auto & value : algorithms.deviations)
    {
        value = 1.;
    }
    for (auto & value : algorithms.durations)
    {
        value = 1;
    }
    check_session_parameter_algorithms(algorithms);
    auto const complete = algorithms;
    for (unsigned index = 0; index < 7; ++index)
    {
        for (double value :
             {0., -0., -1., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max(),
              std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        {
            algorithms = complete;
            algorithms.deviations[index] = value;
            check_session_parameter_algorithms(algorithms);
        }
    }
    for (unsigned index = 0; index < 19; ++index)
    {
        algorithms = complete;
        algorithms.durations[index] = 0;
        check_session_parameter_algorithms(algorithms);
    }

    for (std::uint64_t left : {0ULL, 1ULL, 4294967295ULL, 18446744073709551615ULL})
    {
        for (std::uint64_t right : {0ULL, 1ULL, 4294967295ULL, 18446744073709551615ULL})
        {
            parameter_domain::check_minimum(left, right);
        }
    }
    parameter_domain::quality_accepted = true;
    parameter_domain::squares_accepted = parameter_domain::durations_accepted = true;
    auto p = profile::session_parameters<Session>();
    __ESBMC_assert(parameter_domain::expected_error(p).reason == nullptr,
                   "Parameter-domain fixture admits a complete baseline profile");
    check_session_parameter_domain(p);
    auto const baseline = p;
    for (double probe : {0., -0., 1., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max(),
                         std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        parameter_domain::scalar_probe = probe;
        for (std::uint64_t duration : {0ULL, 1ULL, 18446744073709551615ULL})
        {
            parameter_domain::duration_probe = duration;
            check_session_parameter_domain(p);
        }
    }
    auto & e = p.estimator;
    auto & s = p.settings;
    auto & g = p.gnss_quality;
    Scalar * const scalars[]{
        &e.dt_min,
        &e.dt_max,
        &p.startup.minimum_interval,
        &p.startup.gravity,
        &p.output.minimum_interval_s,
        &p.output.maximum_interval_s,
        &p.output.nominal_interval_s,
        &s.imu.nominal_interval_s,
        &p.output.gravity_m_s2,
        &e.minimum_quaternion_norm,
        &e.quaternion_squared_norm_tolerance,
        &p.output.minimum_quaternion_norm,
        &p.output.quaternion_squared_norm_tolerance,
        &s.imu.interval_history_weight,
        &s.imu.interval_sample_weight,
        &s.imu.minimum_interval_ratio,
        &s.imu.maximum_interval_ratio,
        &p.bias_learning.maximum_specific_force,
        &p.bias_learning.maximum_angular_rate,
        &p.bias_learning.decay_time_constant,
        &g.maximum_pdop,
        &g.maximum_horizontal_accuracy,
        &g.maximum_vertical_accuracy,
        &g.maximum_speed_accuracy,
        &g.maximum_horizontal_drift,
        &g.maximum_vertical_drift,
        &g.velocity_limit,
        &s.projection_radius_m,
        &s.gnss.gate_sigma,
        &s.gnss.maximum_position_noise_m,
        &s.gnss.minimum_position_noise_m,
        &s.gnss.minimum_velocity_noise_m_s,
        &s.gnss.vertical_variance_multiplier,
        &s.height.minimum_gnss_noise_m,
        &s.magnetic.gate_sigma,
        &s.magnetic.heading_noise_rad,
        &s.magnetic.maximum_heading_variance,
        &s.magnetic.noise_variance,
        &s.magnetic.field.minimum_horizontal_field,
        &s.origin.datum_maximum_distance_m,
        &s.origin.maximum_angle_rad,
        &s.origin.maximum_distance_m,
        &s.origin.maximum_speed_m_s,
        &s.origin.trigger_angle_rad,
        &s.origin.trigger_distance_m,
        &s.output.attitude_reset_resolution,
        &s.output.position_reset_resolution_m,
        &s.output.velocity_reset_resolution_m_s,
        &s.height.barometer_variance,
        &p.geographic_precision.position_m,
        &p.geographic_precision.rotation,
        &s.bias_limits.accelerometer,
        &s.bias_limits.gyroscope,
        &s.imu.faulty_specific_force_variance,
        &s.magnetic.acceleration_limit_m_s2,
        &s.magnetic.field.strength_tolerance,
        &s.magnetic.field.inclination_tolerance,
        &s.magnetic.field.heading_tolerance,
        &p.height.maximum_aided_gnss_variance,
        &s.origin.minimum_height_m,
        &s.origin.maximum_height_m,
        &s.origin.maximum_latitude_deg,
    };
    for (auto field : scalars)
    {
        for (double value :
             {0., -0., -1., 1., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::min(),
              std::numeric_limits<double>::max(), std::numeric_limits<double>::infinity(),
              -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        {
            parameter_domain::check_finite(value);
            p = baseline;
            *field = value;
            check_session_parameter_domain(p);
        }
    }
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        for (double value :
             {0., -0., -1., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        {
            p = baseline;
            e.gravity_n(axis) = value;
            check_session_parameter_domain(p);
            for (auto vector : {&e.process_noise.specific_force_variance, &e.process_noise.angular_rate_variance,
                                &e.process_noise.accelerometer_bias_random_walk_variance_density,
                                &e.process_noise.gyroscope_bias_random_walk_variance_density})
            {
                p = baseline;
                (*vector)(axis) = value;
                check_session_parameter_domain(p);
            }
        }
    }

    std::uint64_t * const durations[]{
        &g.minimum_health_time_us,
        &s.gnss.context_maximum_age_us,
        &s.gnss.maximum_sample_age_us,
        &s.gnss.maximum_aiding_age_us,
        &s.gnss.timing.horizontal_timeout_us,
        &s.gnss.timing.height_data_timeout_us,
        &s.gnss.timing.height_fusion_timeout_us,
        &s.height.context_maximum_age_us,
        &s.imu.rest_maximum_age_us,
        &s.magnetic.context_maximum_age_us,
        &s.magnetic.maximum_heading_age_us,
        &s.magnetic.timing.maximum_interval_us,
        &s.magnetic.timing.fusion_timeout_us,
        &s.origin.datum_maximum_age_us,
        &s.origin.minimum_interval_us,
        &s.origin.retry_interval_us,
        &s.aiding.current_age_us,
        &s.aiding.maximum_age_us,
        &s.output.maximum_age_us,
        &s.output.dead_reckoning_age_us,
        &p.magnetic_lookup_interval_us,
    };
    for (auto field : durations)
    {
        for (std::uint64_t value :
             {0ULL, 1ULL, 9223372036854775807ULL, 9223372036854775808ULL, 18446744073709551615ULL})
        {
            parameter_domain::check_finite(value);
            p = baseline;
            *field = value;
            check_session_parameter_domain(p);
        }
    }

    auto scenario = [&](auto change)
    {
        p = baseline;
        change();
        check_session_parameter_domain(p);
    };
    scenario([&] { s.projection_radius_m = s.gnss.gate_sigma = 0.; });
    scenario([&] { e.minimum_quaternion_norm = p.output.minimum_quaternion_norm = 2.; });
    scenario([&] { e.quaternion_squared_norm_tolerance = p.output.quaternion_squared_norm_tolerance = 1.; });
    scenario([&] { e.gravity_n(2) = p.startup.gravity = p.output.gravity_m_s2 = -1.; });
    scenario([&] { s.imu.interval_history_weight = s.imu.interval_sample_weight = .5; });
    scenario(
        [&]
        {
            s.imu.interval_history_weight = 1.;
            s.imu.interval_sample_weight = 0.;
        });
    scenario([&] { s.origin.minimum_height_m = s.origin.maximum_height_m; });
    scenario([&] { s.origin.trigger_angle_rad = s.origin.maximum_angle_rad; });
    scenario([&] { s.origin.trigger_distance_m = s.origin.maximum_distance_m; });
    scenario([&] { s.gnss.maximum_position_noise_m = s.gnss.minimum_position_noise_m; });
    scenario([&] { s.magnetic.heading_noise_rad = std::numbers::pi; });
    scenario([&] { s.magnetic.field.inclination_tolerance = s.magnetic.field.heading_tolerance = std::numbers::pi; });
    scenario([&] { e.dt_min = double(p.observation_timing.imu.minimum_period_us) / 1000000.; });
    scenario(
        [&]
        {
            p.observation_timing.imu.gap_tolerance_us = 0;
            p.output.timing = p.observation_timing.imu;
            e.dt_min = p.output.minimum_interval_s = 1e-6;
        });
    scenario([&] { p.output.timing.maximum_age_us++; });
    scenario([&] { p.output.timing.barometer_arrival_age_us++; });
    scenario(
        [&]
        {
            p.observation_timing.imu.minimum_period_us = 0;
            p.output.timing = p.observation_timing.imu;
        });
    scenario(
        [&]
        {
            p.observation_timing.imu.filter_interval_us = 2147483648U;
            p.output.timing = p.observation_timing.imu;
        });
    scenario(
        [&]
        {
            p.observation_timing.imu.gap_tolerance_us = std::numeric_limits<std::uint32_t>::max();
            p.output.timing = p.observation_timing.imu;
        });
    scenario(
        [&]
        {
            s.gnss.gate_sigma = 0.;
            s.output.velocity_reset_resolution_m_s = 0.;
        });
    scenario(
        [&]
        {
            e.dt_min = 0.;
            s.gnss.gate_sigma = 0.;
        });
}
