// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/observation_configuration.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible observation configuration witness"); }

float nondet_float() { std::abort(); }

using session_proof::Layout;
using session_proof::Observations;
namespace profile = session_proof::profile;

enum class ConfigurationCase
{
    accepted,
    repeated,
    seeded,
    invalid_request,
    invalid_profile,
    different_filter,
    count
};

void seed_retained_fields(Observations & owner)
{
    owner.m_average_period_us = -0.;
    owner.m_latest_time_us = 41;
    owner.m_fusion_time_us = 37;
    owner.m_advanced_at_us = 43;
    owner.m_barometer_push_time_us = 47;
    owner.m_gnss_time = {{11, 3, 5}, 51, 53, 55, 57, 59};
    owner.m_magnetic_time = {{13, 7, 9}, 61, 63, 65, 67, 69};
    owner.m_barometer_time = {{17, 11, 13}, 71, 73, 75, 77, 79};
    owner.m_configuration = {83, 89, 97, 101, 107};
    owner.m_configured = true;
    owner.m_context.m_count = 5;
    owner.m_context.m_oldest = 3;
    owner.m_context.m_write = 8;
    auto & gnss = owner.m_gnss.m_samples[Layout::gnss_capacity - 1];
    gnss.sample.velocity_n(2) = 19.;
    gnss.sample.hdop = std::numeric_limits<double>::quiet_NaN();
    gnss.sample.stamp.source.logical_stream_id = 23;
    auto & magnetic = owner.m_magnetic.m_samples[Layout::magnetic_capacity - 1];
    magnetic.sample.field_b(1) = -0.;
    auto & barometer = owner.m_barometer.m_samples[Layout::barometer_capacity - 1];
    barometer.sample.altitude_m = std::numeric_limits<double>::quiet_NaN();
    auto & context = owner.m_context.m_samples[Layout::context_capacity - 1];
    context.time_us = 29;
    context.fixed_wing = true;
}

void configuration_cases()
{
    for (unsigned index = 0; index < static_cast<unsigned>(ConfigurationCase::count); ++index)
    {
        Observations owner{profile::history::observation_timing};
        seed_retained_fields(owner);
        auto request = profile::history::parameters;
        auto const selected = static_cast<ConfigurationCase>(index);
        switch (selected)
        {
        case ConfigurationCase::accepted:
            owner.m_configured = false;
            break;
        case ConfigurationCase::repeated:
            __ESBMC_assert(owner.configure(request, Layout::imu_capacity), "Initial observation configure succeeds");
            break;
        case ConfigurationCase::seeded:
            owner.m_seed_time_us = 31;
            break;
        case ConfigurationCase::invalid_request:
            request.filter_interval_us = -1;
            break;
        case ConfigurationCase::invalid_profile:
            owner.m_timing.interval_history_weight = std::numeric_limits<double>::quiet_NaN();
            break;
        case ConfigurationCase::different_filter:
            owner.m_filter_timing.maximum_lag_us = 180000;
            break;
        case ConfigurationCase::count:
            std::abort();
        }

        bool const expected = selected == ConfigurationCase::accepted || selected == ConfigurationCase::repeated;
        bool const accepted = observation_configuration_proof::check_configuration(owner, request);
        __ESBMC_assert(accepted == expected, "Observation configure witnesses reach both success and rejection");
    }
}

int main()
{
    configuration_cases();
    std::puts("Observation configuration controls: pass");
}
