// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_HISTORY_FRAME
#include "../../formal/cpp/esbmc/session/configuration_history.cpp"
#endif
#include "../../formal/cpp/esbmc/session/output_configuration.cpp"
#if FORMAL_ESKF_PROOF_CONFIGURATION_FRAME
#include "../../formal/cpp/esbmc/session/output_configuration_frame.cpp"
#endif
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible output configuration witness"); }

float nondet_float() { std::abort(); }

using output_configuration_proof::Owner;
using output_configuration_proof::Parameters;
namespace profile = session_proof::profile;

void check_domain(Parameters const & parameters, bool expected)
{
    Owner owner(parameters);
    // Direct prediction validates its numerical profile here; configure checks
    // the independently supplied retention profile before admitting storage.
    owner.m_retention.minimum_period_us = 0;
    __ESBMC_assert(output_configuration_proof::check_parameters(owner) == expected,
                   "Output parameter witnesses distinguish accepted and rejected domains");
}

void parameter_cases()
{
    double const nan = std::numeric_limits<double>::quiet_NaN();
    double const infinity = std::numeric_limits<double>::infinity();
    double const denormal = std::numeric_limits<double>::denorm_min();
    double const maximum = std::numeric_limits<double>::max();
    double Parameters::*const positive_fields[] = {&Parameters::gravity_m_s2, &Parameters::minimum_quaternion_norm,
                                                   &Parameters::velocity_time_constant_s,
                                                   &Parameters::position_time_constant_s};
    for (auto field : positive_fields)
    {
        for (double value : {0., -0., -1., nan, infinity, -infinity, denormal, maximum})
        {
            auto parameters = profile::output_parameters;
            parameters.*field = value;
            check_domain(parameters, value == denormal || value == maximum);
        }
    }

    double Parameters::*const nonnegative_fields[] = {&Parameters::quaternion_squared_norm_tolerance,
                                                      &Parameters::attitude_tracking_gain,
                                                      &Parameters::integral_tracking_gain};
    for (auto field : nonnegative_fields)
    {
        for (double value : {0., -0., -1., nan, infinity, -infinity, denormal, maximum})
        {
            auto parameters = profile::output_parameters;
            parameters.*field = value;
            check_domain(parameters, value == 0. || value == denormal || value == maximum);
        }
    }

    for (double value : {0., -0., -1., nan, infinity, -infinity, denormal, maximum})
    {
        auto parameters = profile::output_parameters;
        parameters.minimum_interval_s = parameters.nominal_interval_s = parameters.maximum_interval_s = value;
        check_domain(parameters, value == denormal || value == maximum);
    }
    auto parameters = profile::output_parameters;
    parameters.minimum_interval_s = parameters.nominal_interval_s + 1.;
    check_domain(parameters, false);
    parameters = profile::output_parameters;
    parameters.maximum_interval_s = parameters.nominal_interval_s / 2.;
    check_domain(parameters, false);

    for (double weight : {0., -0., 1., .5, -1., 2., nan, infinity})
    {
        parameters = profile::output_parameters;
        parameters.interval_history_weight = weight;
        parameters.interval_sample_weight = 1. - weight;
        check_domain(parameters, weight == 0. || weight == 1. || weight == .5);
    }
    parameters = profile::output_parameters;
    parameters.interval_history_weight = parameters.interval_sample_weight = .25;
    check_domain(parameters, false);
    parameters = profile::output_parameters;
    parameters.timing.minimum_period_us = 0;
    check_domain(parameters, false);

    parameters = profile::output_parameters;
    parameters.aggregate_limits.raw_angle_rad = nan;
    parameters.aggregate_limits.corrected_angle_rad = -0.;
    check_domain(parameters, true);
}

enum class ConfigurationCase
{
    length_change,
    same_length,
    invalid_request,
    started,
    faulted,
    invalid_parameters,
    invalid_retention,
    insufficient_capacity,
    count
};

void populate_payload(Owner::Sample & sample, unsigned index)
{
    sample.time_us = 101 + index;
    sample.start_time_us = 103 + index;
    sample.angular_period_us = 107 + index;
    startup_proof::Math::sqrt = {1., 0., 0., 0., 0};
    __ESBMC_assert(Owner::quaternion_type::from_coefficients(.5, .5, .5, .5, 1e-6, sample.q_nb) ==
                       formal_eskf::Status::success,
                   "Workspace fixture quaternion is constructible");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.v_n(axis) = 19. + index + axis;
        sample.p_n(axis) = 29. + index + axis;
    }
}

void configuration_cases()
{
    for (unsigned index = 0; index < static_cast<unsigned>(ConfigurationCase::count); ++index)
    {
        Owner owner(profile::output_parameters);
        owner.m_history.m_length = 17;
        owner.m_history.m_count = 3;
        owner.m_history.m_oldest = 5;
        owner.m_history.m_write = 8;
        owner.m_configuration = {11, 13, 17, 19, 23};
        populate_payload(owner.m_current, 1);
        owner.m_current.time_us = 0;
        populate_payload(owner.m_rebase.current, 2);
        for (unsigned slot = 0; slot < session_proof::Layout::imu_capacity; ++slot)
        {
            populate_payload(owner.m_staged[slot], 3 + slot);
        }
        owner.m_staged[63].v_n(0) = std::numeric_limits<double>::quiet_NaN();
        owner.m_staged[63].p_n(1) = -0.;
        for (auto * vector :
             {&owner.m_accel_bias, &owner.m_gyro_bias, &owner.m_angular_rate_correction, &owner.m_output_angular_rate_b,
              &owner.m_velocity_error_sum, &owner.m_position_error_sum, &owner.m_error.attitude_b,
              &owner.m_error.velocity_n, &owner.m_error.position_n, &owner.m_rebase.error.attitude_b,
              &owner.m_rebase.error.velocity_n, &owner.m_rebase.error.position_n, &owner.m_rebase.velocity_sum,
              &owner.m_rebase.position_sum})
        {
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                (*vector)(axis) = 41. + axis;
            }
        }
        owner.m_filter_interval_s = -0.;
        owner.m_fusion_time_us = 73;
        owner.m_tracking = true;
        owner.m_rebase.prepared = true;
        auto request = profile::history::parameters;
        auto const selected = static_cast<ConfigurationCase>(index);
        switch (selected)
        {
        case ConfigurationCase::length_change:
            break;
        case ConfigurationCase::same_length:
            owner.m_history.m_length =
                (std::uint64_t(request.fusion_delay_ms) * 1000 + owner.m_retention.minimum_period_us - 1) /
                    owner.m_retention.minimum_period_us +
                1;
            break;
        case ConfigurationCase::invalid_request:
            request.filter_interval_us = -1;
            break;
        case ConfigurationCase::started:
            owner.m_current.time_us = 53;
            break;
        case ConfigurationCase::faulted:
            owner.m_fault = Owner::Fault::history_loss;
            break;
        case ConfigurationCase::invalid_parameters:
            owner.m_parameters.position_time_constant_s = 0.;
            break;
        case ConfigurationCase::invalid_retention:
            owner.m_retention.minimum_period_us = 0;
            break;
        case ConfigurationCase::insufficient_capacity:
            owner.m_retention.minimum_period_us = 1;
            break;
        case ConfigurationCase::count:
            std::abort();
        }

        bool const expected =
            selected == ConfigurationCase::length_change || selected == ConfigurationCase::same_length;
#if FORMAL_ESKF_PROOF_HISTORY_FRAME
        bool const accepted = configuration_history_proof::check_output(owner, request);
#elif FORMAL_ESKF_PROOF_CONFIGURATION_FRAME
        bool const accepted = configuration_frame_proof::check_output(owner, request);
#else
        bool const accepted = output_configuration_proof::check_configuration(owner, request);
#endif
        __ESBMC_assert(accepted == expected, "Output configure witnesses reach changed/same length and rejection");
    }
}

int main()
{
    parameter_cases();
    configuration_cases();
    std::puts("Output parameter and configuration controls: pass");
}
