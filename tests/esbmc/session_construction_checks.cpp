// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_TEST_CONSTRUCTION == 0
#include "../../formal/cpp/esbmc/session/construction.cpp"
#elif FORMAL_ESKF_TEST_CONSTRUCTION == 5 || FORMAL_ESKF_TEST_CONSTRUCTION == 6
#if FORMAL_ESKF_TEST_CONSTRUCTION == 5
#define FORMAL_ESKF_PROOF_CONSTRUCTION_PROFILE_CALLER 1
#endif
#include "../../formal/cpp/esbmc/session/construction_profile.cpp"
#else
#include "../../formal/cpp/esbmc/session/construction_dependencies.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible construction witness"); }

float nondet_float() { std::abort(); }

using namespace session_proof;

int main()
{
#if FORMAL_ESKF_TEST_CONSTRUCTION == 0
    auto parameters = profile::session_parameters<Session>();
    for (bool accepted : {false, true})
    {
        for (double power :
             {0., -0., 0.5, 2., -1., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        {
            check_session_construction(parameters, accepted, power, 2.);
            check_session_construction(parameters, accepted, 0.5, power);
        }
    }
    parameters.startup.gravity = -1;
    check_session_construction(parameters, true, 0.5, 2.);
    parameters = profile::session_parameters<Session>();
    parameters.continuity.velocity_limit = 0;
    check_session_construction(parameters, true, 0.5, 2.);
    parameters = profile::session_parameters<Session>();
    parameters.height.bias.initial_interval_s = 0;
    check_session_construction(parameters, true, 0.5, 2.);
    parameters = profile::session_parameters<Session>();
    parameters.barometer_model.reference_pressure_pa = std::numeric_limits<double>::quiet_NaN();
    check_session_construction(parameters, true, 0.5, 2.);
#elif FORMAL_ESKF_TEST_CONSTRUCTION == 1
    construction_proof::power = {0.5, 2.};
    auto parameters = profile::session_parameters<Session>();
    Session owner{parameters};
    owner.m_initialized = owner.m_configured = true;
    owner.m_time_us = 11;
    owner.m_seed_time_us = 12;
    owner.m_covariance_time_us = 13;
    owner.m_phase = Session::Phase::magnetic_model;
    owner.m_imu_admissions = 14;
    owner.m_imu_context.time_us = 15;
    owner.m_observations.m_context.m_length = 17;
    owner.m_observations.m_context.m_count = 18;
    owner.m_observations.m_context.m_oldest = 19;
    owner.m_observations.m_context.m_write = 20;
    owner.m_imu_history.m_previous.time_us = 21;
    owner.m_observations.m_seed_time_us = 22;
    owner.m_output.m_current.time_us = 23;
    owner.m_continuity.m_state.epoch_us = 24;
    parameters.accumulation.effective_noise = parameters.estimator.process_noise;
    parameters.accumulation.limits.raw_angle_rad = -0.;
    check_session_construction_parameters(owner, parameters);
    parameters.estimator.dt_min = std::numeric_limits<double>::quiet_NaN();
    check_session_construction_parameters(owner, parameters);
    parameters = profile::session_parameters<Session>();
    parameters.settings.origin.minimum_height_m = parameters.settings.origin.maximum_height_m;
    check_session_construction_parameters(owner, parameters);
#elif FORMAL_ESKF_TEST_CONSTRUCTION == 2
    for (double value : {-0., 1., -2., std::numeric_limits<double>::max(), std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()})
    {
        for (unsigned cell = 0; cell < rows * columns; ++cell)
        {
            Storage storage;
            for (unsigned index = 0; index < rows * columns; ++index)
            {
                Backend::coefficient<rows, columns>(storage, index / columns, index % columns) = value;
            }
            check_session_construction_zero(storage, cell);
        }
    }
#elif FORMAL_ESKF_TEST_CONSTRUCTION == 3
    for (double value : {0., -0., 1., -2., std::numeric_limits<double>::max(), std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()})
    {
        check_session_construction_power(value, 2., 3., 4., 5., 6.);
        check_session_construction_power(1., value, 3., 4., 5., 6.);
        check_session_construction_power(1., 2., value, 4., 5., 6.);
        check_session_construction_power(1., 2., 3., value, 5., 6.);
        check_session_construction_power(1., 2., 3., 4., value, 6.);
        check_session_construction_power(1., 2., 3., 4., 5., value);
    }
#elif FORMAL_ESKF_TEST_CONSTRUCTION == 5
    construction_proof::Barometer result;
    result.m_configured = true;
    result.m_reference_pressure_pa = 12.;
    result.m_height_scale = -0.;
    result.m_exponent = std::numeric_limits<double>::quiet_NaN();
    result.m_minimum_pressure_pa = 15.;
    result.m_maximum_pressure_pa = 16.;
    result.m_minimum_altitude_m = 17.;
    result.m_maximum_altitude_m = 18.;
    auto parameters = profile::session_parameters<Session>();
    parameters.session_id = 17;
    parameters.configuration_id = 19;
    parameters.settings.projection_radius_m = 6379001.;
    parameters.gnss_quality.maximum_pdop = 2.25;
    parameters.height.bias.initial_maximum_variance = 3.5;
    parameters.height.bias.initial_interval_s = 0.013;
    parameters.magnetic_lookup_interval_us = 421;
    auto const baseline = parameters;
    auto check = [&]
    {
        for (bool accepted : {false, true})
        {
            for (auto status : {Status::success, Status::non_finite_input, Status::domain_error, Status::out_of_range,
                                Status::zero_or_unsafe_divisor, Status::non_finite_result})
            {
                for (unsigned character = 0; character < 64; ++character)
                {
                    check_session_construction_profile(parameters, accepted, result, status, character);
                }
            }
        }
    };
    check();
    for (double value : {-0., -1., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        parameters = baseline;
        parameters.settings.imu.nominal_interval_s = value;
        parameters.output.nominal_interval_s = value;
        parameters.estimator.process_noise.angular_rate_variance(2) = value;
        parameters.startup.gravity = value;
        check();
    }
    parameters = baseline;
    parameters.continuity.velocity_limit = 0.;
    check();
    parameters.height.bias.initial_interval_s = 0.;
    check();
    parameters.continuity = baseline.continuity;
    check();
    parameters.startup.gravity = -1.;
    check();
    parameters = baseline;
    ++parameters.output.timing.maximum_lag_us;
    --parameters.observation_timing.imu.filter_interval_us;
    parameters.gnss_fusion.horizontal_position = !parameters.gnss_fusion.horizontal_position;
    parameters.gnss_fusion.height = !parameters.gnss_fusion.height;
    parameters.gnss_fusion.velocity = !parameters.gnss_fusion.velocity;
    parameters.accumulation.effective_noise = parameters.estimator.process_noise;
    check();
#elif FORMAL_ESKF_TEST_CONSTRUCTION == 6
    auto parameters = profile::session_parameters<Session>();
    auto const baseline = parameters;
    construction_proof::Barometer owner;
    owner.m_configured = true;
    owner.m_reference_pressure_pa = -0.;
    owner.m_height_scale = 2.;
    owner.m_exponent = 3.;
    owner.m_minimum_pressure_pa = 4.;
    owner.m_maximum_pressure_pa = std::numeric_limits<double>::quiet_NaN();
    owner.m_minimum_altitude_m = 6.;
    owner.m_maximum_altitude_m = 7.;
    auto const old = owner;
    auto check = [&]
    {
        for (double power : {0., -0., -1., 0.5, 2., std::numeric_limits<double>::max(),
                             std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        {
            owner = old;
            check_session_construction_barometer(owner, parameters, power, 2.);
            owner = old;
            check_session_construction_barometer(owner, parameters, 0.5, power);
        }
    };
    check();
    double * const fields[]{
        &parameters.barometer_model.reference_pressure_pa, &parameters.barometer_model.reference_temperature_k,
        &parameters.barometer_model.lapse_rate_k_per_m,    &parameters.barometer_model.gas_constant,
        &parameters.barometer_model.gravity_m_s2,          &parameters.barometer_model.minimum_altitude_m,
        &parameters.barometer_model.maximum_altitude_m,    &parameters.barometer_sensor.minimum_pressure_pa,
        &parameters.barometer_sensor.maximum_pressure_pa,  &parameters.barometer_sensor.minimum_altitude_m,
        &parameters.barometer_sensor.maximum_altitude_m};
    for (auto field : fields)
    {
        for (double value :
             {0., -0., -1., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max(),
              std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
        {
            parameters = baseline;
            *field = value;
            check();
        }
    }

#else
#error Unknown construction witness
#endif
    std::puts("Session construction native witness: pass");
}
