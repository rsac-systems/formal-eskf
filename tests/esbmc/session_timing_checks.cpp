// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_TEST_TIMING_PRODUCER == 2
#include "../../formal/cpp/esbmc/session/timing_frame.cpp"
#elif FORMAL_ESKF_TEST_TIMING_PRODUCER == 1
#include "../../formal/cpp/esbmc/session/timing_dependencies.cpp"
#else
#include "../../formal/cpp/esbmc/session/timing_configuration.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible timing witness"); }

float nondet_float() { std::abort(); }

using session_proof::Session;

#if FORMAL_ESKF_TEST_TIMING_PRODUCER == 2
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

void cold_frame_cases()
{
    for (unsigned value = 0; value < static_cast<unsigned>(ConfigurationCase::count); ++value)
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
        auto timing = session_proof::profile::history::parameters;
        auto const selected = static_cast<ConfigurationCase>(value);

        // Nonzero pre-state also tests preservation beyond reachable cold owners.
        if (selected != ConfigurationCase::accepted)
        {
            owner.m_observations.m_context.m_count = 3;
            owner.m_observations.m_context.m_oldest = 7;
            owner.m_observations.m_context.m_write = 10;
            owner.m_initialized = true;
            owner.m_seed_time_us = 11;
            owner.m_covariance_time_us = 13;
            owner.m_imu_admissions = 2;
            owner.m_imu_context.time_us = 17;
            owner.m_continuity.m_state.epoch_us = 19;
        }

        switch (selected)
        {
        case ConfigurationCase::accepted:
            break;
        case ConfigurationCase::repeated:
            __ESBMC_assert(check_session_timing_cold_frame(owner, timing), "First timing configuration succeeds");
            break;
        case ConfigurationCase::invalid_timing:
            timing.filter_interval_us = 0;
            break;
        case ConfigurationCase::frozen:
            owner.m_time_us = 23;
            break;
        case ConfigurationCase::fault:
            owner.m_fault = true;
            break;
        case ConfigurationCase::invalid_profile:
            owner.m_parameters_valid = false;
            break;
        case ConfigurationCase::started_imu:
            owner.m_imu_history.m_previous.time_us = 29;
            break;
        case ConfigurationCase::started_observations:
            owner.m_observations.m_seed_time_us = 31;
            break;
        case ConfigurationCase::started_output:
            owner.m_output.m_current.time_us = 37;
            break;
        case ConfigurationCase::started_height:
            owner.m_height_aiding.m_started = 41;
            break;
        case ConfigurationCase::count:
            __ESBMC_assert(false, "Invalid timing frame witness");
            break;
        }
        bool const accepted = check_session_timing_cold_frame(owner, timing);
        __ESBMC_assert(accepted == (selected == ConfigurationCase::accepted || selected == ConfigurationCase::repeated),
                       "Timing frame witnesses reach accepted and rejected actual configure chains");
    }
}
#elif FORMAL_ESKF_TEST_TIMING_PRODUCER == 1
enum class TimingCase
{
    accepted,
    invalid_period,
    insufficient_delay,
    negative_sensor_delay,
    imu_started,
    observation_started,
    output_fault,
    height_started,
    count
};

void producer_cases()
{
    for (unsigned value = 0; value < static_cast<unsigned>(TimingCase::count); ++value)
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
        auto timing = session_proof::profile::history::parameters;
        auto imu_timing = owner.m_imu_timing;
        switch (static_cast<TimingCase>(value))
        {
        case TimingCase::accepted:
            __ESBMC_assert(owner.m_imu_history.can_configure(timing, imu_timing) &&
                               owner.m_observations.can_configure(timing, session_proof::Layout::imu_capacity) &&
                               owner.m_output.can_configure(timing) && owner.m_height_aiding.can_configure(timing),
                           "Producer witness exercises successful preflights");
            break;
        case TimingCase::invalid_period:
            timing.filter_interval_us = 0;
            break;
        case TimingCase::insufficient_delay:
            timing.fusion_delay_ms = 1;
            break;
        case TimingCase::negative_sensor_delay:
            timing.gnss_delay_ms = -1;
            break;
        case TimingCase::imu_started:
            owner.m_imu_history.m_previous.time_us = 100;
            break;
        case TimingCase::observation_started:
            owner.m_observations.m_seed_time_us = 100;
            break;
        case TimingCase::output_fault:
            owner.m_output.m_fault = Session::output_predictor_type::Fault::history_loss;
            break;
        case TimingCase::height_started:
            owner.m_height_aiding.m_started = 100;
            break;
        case TimingCase::count:
            __ESBMC_assert(false, "Invalid timing producer witness");
            break;
        }

        check_session_imu_preflight(owner.m_imu_history, timing, imu_timing);
        check_session_observation_preflight(owner.m_observations, timing);
        check_session_output_preflight(owner.m_output, timing);
        check_session_height_preflight(owner.m_height_aiding, timing);
    }
}
#else
void coordinator_cases()
{
    for (unsigned flags = 0; flags < 16; ++flags)
    {
        for (bool valid : {false, true})
        {
            for (bool fault : {false, true})
            {
                for (bool frozen : {false, true})
                {
                    Session owner{session_proof::profile::session_parameters<Session>()};
                    owner.m_parameters_valid = valid;
                    owner.m_fault = fault;
                    owner.m_time_us = frozen ? 100 : 0;
                    owner.m_configuration.error = "prior configuration error";
                    session_timing_proof::Decisions decisions{bool(flags & 1), bool(flags & 2), bool(flags & 4),
                                                              bool(flags & 8)};
                    for (bool configured : {false, true})
                    {
                        owner.m_configured = configured;
                        check_session_timing_configuration(owner, session_proof::profile::history::parameters,
                                                           decisions);
                    }
                }
            }
        }
    }
}
#endif

int main()
{
#if FORMAL_ESKF_TEST_TIMING_PRODUCER == 2
    cold_frame_cases();
#elif FORMAL_ESKF_TEST_TIMING_PRODUCER == 1
    producer_cases();
#else
    coordinator_cases();
#endif
}
