// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/imu_configuration.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible IMU configuration witness"); }

float nondet_float() { std::abort(); }

enum class ConfigurationCase
{
    length_change,
    same_length,
    invalid_request,
    started,
    faulted,
    invalid_profile,
    insufficient_capacity,
    count
};

int main()
{
    namespace profile = session_proof::profile;
    using imu_configuration_proof::Owner;
    for (unsigned index = 0; index < static_cast<unsigned>(ConfigurationCase::count); ++index)
    {
        Owner owner;
        owner.m_samples.m_length = 17;
        owner.m_samples.m_count = 3;
        owner.m_samples.m_oldest = 5;
        owner.m_samples.m_write = 8;
        owner.m_configuration = {11, 13, 17, 19, 23};
        owner.m_timing = {101, 103, 107, 109, 113, 127, 131, 137, 139, 149};
        auto request = profile::history::parameters;
        auto timing = profile::history::timing;
        auto const selected = static_cast<ConfigurationCase>(index);
        switch (selected)
        {
        case ConfigurationCase::length_change:
            break;
        case ConfigurationCase::same_length:
            // Independent ceiling count plus the second interval endpoint.
            owner.m_samples.m_length = (std::uint64_t(request.fusion_delay_ms) * 1000 + timing.minimum_period_us - 1) /
                                           timing.minimum_period_us +
                                       1;
            break;
        case ConfigurationCase::invalid_request:
            request.filter_interval_us = -1;
            break;
        case ConfigurationCase::started:
            owner.m_previous.time_us = 53;
            break;
        case ConfigurationCase::faulted:
            owner.m_fault = Owner::Fault::history_loss;
            break;
        case ConfigurationCase::invalid_profile:
            timing.minimum_period_us = 0;
            break;
        case ConfigurationCase::insufficient_capacity:
            timing.minimum_period_us = 1;
            break;
        case ConfigurationCase::count:
            std::abort();
        }

        bool const expected =
            selected == ConfigurationCase::length_change || selected == ConfigurationCase::same_length;
        bool const accepted = imu_configuration_proof::check_configuration(owner, request, timing);
        __ESBMC_assert(accepted == expected, "IMU configure witnesses reach changed/same length and rejection");
    }
    std::puts("IMU configuration result controls: pass");
}
