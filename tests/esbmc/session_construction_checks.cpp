// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_TEST_CONSTRUCTION == 0
#include "../../formal/cpp/esbmc/session/construction.cpp"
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
#else
#error Unknown construction witness
#endif
    std::puts("Session construction native witness: pass");
}
