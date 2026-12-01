// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_HISTORY_FRAME
#include "../../formal/cpp/esbmc/session/configuration_history.cpp"
#endif
#include "../../formal/cpp/esbmc/session/imu_configuration.cpp"
#if FORMAL_ESKF_PROOF_CONFIGURATION_FRAME
#include "../../formal/cpp/esbmc/session/imu_configuration_frame.cpp"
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
        owner.m_previous.source = {101, 103, 107, 109};
        owner.m_previous.angular_period_us = 113;
        owner.m_previous.acceleration_period_us = 127;
        owner.m_previous.accelerometer_clipping = 3;
        owner.m_previous.gyroscope_clipping = 5;
        owner.m_previous.accelerometer_clipping_available = false;
        owner.m_fusion_time_us = 73;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            owner.m_previous.delta_angle_b(axis) = 11. + axis;
            owner.m_previous.delta_velocity_b(axis) = 19. + axis;
        }
        owner.m_previous.delta_angle_b(0) = std::numeric_limits<double>::quiet_NaN();
        owner.m_previous.delta_velocity_b(1) = -0.;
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
#if FORMAL_ESKF_PROOF_HISTORY_FRAME
        bool const accepted = configuration_history_proof::check_imu(owner, request, timing);
#elif FORMAL_ESKF_PROOF_CONFIGURATION_FRAME
        bool const accepted = configuration_frame_proof::check_imu(owner, request, timing);
#else
        bool const accepted = imu_configuration_proof::check_configuration(owner, request, timing);
#endif
        __ESBMC_assert(accepted == expected, "IMU configure witnesses reach changed/same length and rejection");
    }
    std::puts("IMU configuration result controls: pass");
}
