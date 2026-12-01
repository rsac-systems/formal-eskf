// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/participants.cpp"
#include "../../formal/cpp/esbmc/session/observation_frame.cpp"
#include "../../formal/cpp/esbmc/session/participant_frames.cpp"

#ifndef FORMAL_ESKF_TEST_PARTICIPANT
#define FORMAL_ESKF_TEST_PARTICIPANT 0
#endif
static_assert(FORMAL_ESKF_TEST_PARTICIPANT >= 0 && FORMAL_ESKF_TEST_PARTICIPANT < 4);

void verify_session_participant_witness(unsigned scenario)
{
    __ESBMC_assume(scenario < 4);
#if FORMAL_ESKF_TEST_FRAME
    static_assert(FORMAL_ESKF_TEST_PARTICIPANT != 2);
#endif
    if constexpr (FORMAL_ESKF_TEST_PARTICIPANT == 0)
    {
        Session::imu_history_type imu;
        __ESBMC_assert(imu.configure(profile::history::parameters, profile::history::timing),
                       "IMU participant configuration");
        Input input;
        input.time_us = 1000000;
        input.angular_period_us = input.acceleration_period_us = 4000;
        input.source = {11, 22, 3, 4};
        input.delta_angle_b(1) = 0.01;
        input.delta_velocity_b(2) = -0.04;
        if (scenario == 1)
        {
            input.accelerometer_clipping = 1;
            input.accelerometer_clipping_available = false;
        }
        if (scenario == 2)
        {
            input.angular_period_us = 0;
        }
#if FORMAL_ESKF_TEST_FRAME
        for (unsigned i = 0; i < Layout::imu_capacity; ++i)
        {
            imu.m_samples.m_samples[i].sample.delta_velocity_b(1) = Scalar(i) + 0.25;
            imu.m_samples.m_samples[i].time_us = i + 1;
        }
        check_session_imu_seed_frame(imu, input, scenario == 3 ? input.time_us - 1 : input.time_us + 10);
#else
        check_session_imu_seed(imu, input, scenario == 3 ? input.time_us - 1 : input.time_us + 10);
#endif
    }
    if constexpr (FORMAL_ESKF_TEST_PARTICIPANT == 1)
    {
        Session::output_predictor_type output{profile::output_parameters};
        __ESBMC_assert(output.configure(profile::history::parameters), "Output participant configuration");
        State state;
        state.p_n(0) = 2;
        state.v_n(1) = 3;
        state.b_a(0) = 0.25;
        state.b_g(2) = 0.125;
        output.m_rebase.prepared = true;
        if (scenario == 1)
        {
            state.v_n(2) = std::numeric_limits<Scalar>::infinity();
        }
        if (scenario == 2)
        {
            output.m_current.time_us = 9;
        }
#if FORMAL_ESKF_TEST_FRAME
        for (unsigned i = 0; i < Layout::imu_capacity; ++i)
        {
            output.m_history.m_samples[i].p_n(2) = Scalar(i) + 0.5;
            output.m_staged[i].v_n(1) = Scalar(i) + 0.75;
            output.m_history.m_samples[i].time_us = i + 1;
        }
        check_session_output_seed_frame(output, state, scenario == 3 ? 0 : 1000000);
#else
        check_session_output_seed(output, state, scenario == 3 ? 0 : 1000000);
#endif
    }
    if constexpr (FORMAL_ESKF_TEST_PARTICIPANT == 2)
    {
        Continuity continuity{{100., 100., 1., 0.1, 10000, 100., 0.5}};
        continuity.m_state.heading = true;
        continuity.m_state.translation_updates = 7;
        if (scenario == 1)
        {
            continuity.m_parameters.velocity_limit = 0;
        }
        if (scenario == 2)
        {
            continuity.m_state.epoch_us = 9;
        }
        check_session_continuity_seed(continuity, scenario == 3 ? 0 : 1000000);
    }
    if constexpr (FORMAL_ESKF_TEST_PARTICIPANT == 3)
    {
        Observations observations{profile::history::observation_timing};
        __ESBMC_assert(observations.configure(profile::history::parameters, Layout::imu_capacity),
                       "Observation participant configuration");
        Observations::Seed seed;
        seed.context = {1000000, {1000000, true, false, true, false}, {999999, true, true, false}};
        seed.gnss = {999990, {17, 0, 2}};
        if (scenario == 1)
        {
            seed.gnss.time_us = 1000001;
        }
        if (scenario == 2)
        {
            seed.gnss.time_us = 0;
        }
        if (scenario == 3)
        {
            seed.context.time_us = 0;
        }
#if FORMAL_ESKF_TEST_FRAME
        for (unsigned i = 0; i < Layout::gnss_capacity; ++i)
        {
            observations.m_gnss.m_samples[i].sample.latitude_deg = Scalar(i) + 0.5;
        }
        for (unsigned i = 0; i < Layout::magnetic_capacity; ++i)
        {
            observations.m_magnetic.m_samples[i].sample.field_b(1) = Scalar(i) + 1.5;
        }
        for (unsigned i = 0; i < Layout::barometer_capacity; ++i)
        {
            observations.m_barometer.m_samples[i].sample.altitude_m = Scalar(i) + 2.5;
        }
        for (unsigned i = 1; i < Layout::context_capacity; ++i)
        {
            observations.m_context.m_samples[i].time_us = 200 + i;
            observations.m_context.m_samples[i].in_ground_effect = i % 2 != 0;
        }
        check_session_observation_seed_frame(observations, seed);
#else
        check_session_observation_seed(observations, seed);
#endif
    }
}

#ifndef FORMAL_ESKF_TEST_SCENARIO
#define FORMAL_ESKF_TEST_SCENARIO 0
#endif
void verify_session_participant_case() { verify_session_participant_witness(FORMAL_ESKF_TEST_SCENARIO); }

#if FORMAL_ESKF_TEST_NATIVE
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible participant witness"); }

float nondet_float() { std::abort(); }

int main()
{
    for (unsigned scenario = 0; scenario < 4; ++scenario)
    {
        verify_session_participant_witness(scenario);
    }
}
#else
int main() { return 0; }
#endif
