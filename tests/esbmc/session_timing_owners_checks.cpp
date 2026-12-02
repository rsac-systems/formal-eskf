// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/timing_owners.cpp"
#include "session_settings_fixture.hpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible timing owner witness"); }

float nondet_float() { std::abort(); }

using session_proof::Session;

enum class ConfigurationCase
{
    accepted,
    repeated,
    invalid_timing,
    frozen,
    fault,
    invalid_profile,
    started_imu,
    started_observations,
    started_output,
    started_height,
    count
};

void populate(Session & owner)
{
    settings_owner_controls::populate(owner);
    owner.m_state.p_n(2) = -0.;
    owner.m_state.b_a(1) = 13.;
    owner.m_covariance(14, 14) = std::numeric_limits<double>::quiet_NaN();
    owner.m_parameters.gravity_n(1) = -0.;
    owner.m_settings.origin.maximum_speed_m_s = 17.;
    owner.m_geographic_precision.rotation = -0.;
    owner.m_sensor_positions.imu_b(2) = 19.;
    owner.m_average_imu_interval = -0.;
    owner.m_statistics.rejections = 23;
    owner.m_configuration.id = 29;
    owner.m_configuration.controls_revision = 31;
    owner.m_gravity_enabled = true;
    owner.m_frame_epoch = 37;
    owner.m_heading_aligned = true;
}

int main()
{
    for (unsigned value = 0; value < static_cast<unsigned>(ConfigurationCase::count); ++value)
    {
        auto const selected = static_cast<ConfigurationCase>(value);
        auto check = [&](auto verify)
        {
            Session owner{session_proof::profile::session_parameters<Session>()};
            auto request = session_proof::profile::history::parameters;
            populate(owner);
            switch (selected)
            {
            case ConfigurationCase::accepted:
                break;
            case ConfigurationCase::repeated:
                __ESBMC_assert(owner.configure_timing(request), "Initial timing configure succeeds");
                break;
            case ConfigurationCase::invalid_timing:
                request.filter_interval_us = 0;
                break;
            case ConfigurationCase::frozen:
                owner.m_time_us = 41;
                break;
            case ConfigurationCase::fault:
                owner.m_fault = true;
                break;
            case ConfigurationCase::invalid_profile:
                owner.m_parameters_valid = false;
                break;
            case ConfigurationCase::started_imu:
                owner.m_imu_history.m_previous.time_us = 43;
                break;
            case ConfigurationCase::started_observations:
                owner.m_observations.m_seed_time_us = 47;
                break;
            case ConfigurationCase::started_output:
                owner.m_output.m_current.time_us = 53;
                break;
            case ConfigurationCase::started_height:
                owner.m_height_aiding.m_started = 59;
                break;
            case ConfigurationCase::count:
                __ESBMC_assert(false, "Invalid timing owner case");
                break;
            }
            bool const accepted = verify(owner, request);
            __ESBMC_assert(accepted ==
                               (selected == ConfigurationCase::accepted || selected == ConfigurationCase::repeated),
                           "Timing owner witnesses reach accepted and refused actual transactions");
        };
        check(timing_owner_proof::check_metadata);
        check(timing_owner_proof::check_navigation);
        check(timing_owner_proof::check_inertial);
        check(timing_owner_proof::check_aiding);
        check(timing_owner_proof::check_diagnostics);
    }
}
