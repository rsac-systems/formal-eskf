// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_TEST_VERTICAL_RESET
#include "../../formal/cpp/esbmc/session/vertical_reset.cpp"
#elif FORMAL_ESKF_TEST_FRAME
#include "../../formal/cpp/esbmc/session/admission_frame.cpp"
#else
#include "../../formal/cpp/esbmc/session/admission.cpp"
#endif

using session_proof::Input;
using session_proof::Session;
namespace profile = session_proof::profile;

#if FORMAL_ESKF_TEST_VERTICAL_RESET
void run_cases()
{
    Session::vertical_health_type owner;
    auto & state = owner.m_state;
    state.likelihood = Session::vertical_health_type::Likelihood::high;
    state.bad_clipping = state.bad_sample = state.bad_vertical_acceleration = true;
    state.last_bad_time_us = 3;
    state.last_good_time_us = 5;
    state.last_update_time_us = 7;
    state.clip_count = {1, 2, 3};
    verify_session_vertical_reset(owner);
}
#else
enum class AdmissionCase
{
    unknown_clipping_clear,
    known_clipping_clear,
    old_time,
    future_time,
    stale_arrival,
    short_angular_period,
    long_angular_period,
    short_force_period,
    long_force_period,
    accelerometer_clipped,
    gyroscope_clipped,
    unknown_clipping_nonzero,
    inclusive_boundaries,
    opposite_boundaries,
    count
};

void admission_case(AdmissionCase scenario)
{
    Session owner{profile::session_parameters<Session>()};
    owner.m_time_us = 1000;
    owner.m_bias_learning_result.high_dynamics = false;
    owner.m_bias_learning_result.specific_force_peak = 7;
    owner.m_vertical_health.m_state.bad_vertical_acceleration = true;
    owner.m_vertical_health.m_state.last_bad_time_us = 900;
    owner.m_gravity.active = true;
    owner.m_gravity.clipping_available = false;
    owner.m_gravity.samples = 7;
    owner.m_gravity.sampler.m_delta_velocity(1) = 9;
    owner.m_gravity.sampler.m_interval_us = 900;
    owner.m_average_imu_interval = 0.003;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        owner.m_vertical_health.m_state.clip_count[axis] = axis + 1;
        owner.m_bias_learning_result.bias_update.accelerometer[axis] = true;
        owner.m_bias_learning_result.bias_update.gyroscope[axis] = true;
    }
    Input input;
    input.accelerometer_clipping_available = false;
    input.time_us = 5000;
    input.angular_period_us = input.acceleration_period_us = 4000;
    std::uint64_t arrival = input.time_us;
    switch (scenario)
    {
    case AdmissionCase::unknown_clipping_clear:
        break;
    case AdmissionCase::known_clipping_clear:
        input.accelerometer_clipping_available = true;
        break;
    case AdmissionCase::old_time:
        input.time_us = 1000;
        break;
    case AdmissionCase::future_time:
        arrival = input.time_us - 1;
        break;
    case AdmissionCase::stale_arrival:
        arrival = input.time_us + owner.m_settings.output.maximum_age_us + 1;
        break;
    case AdmissionCase::short_angular_period:
        input.angular_period_us = owner.m_imu_timing.minimum_period_us - 1;
        break;
    case AdmissionCase::long_angular_period:
        input.angular_period_us = owner.m_imu_timing.maximum_period_us + 1;
        break;
    case AdmissionCase::short_force_period:
        input.acceleration_period_us = owner.m_imu_timing.minimum_period_us - 1;
        break;
    case AdmissionCase::long_force_period:
        input.acceleration_period_us = owner.m_imu_timing.maximum_period_us + 1;
        break;
    case AdmissionCase::accelerometer_clipped:
        input.accelerometer_clipping_available = true;
        input.accelerometer_clipping = 1;
        break;
    case AdmissionCase::gyroscope_clipped:
        input.gyroscope_clipping = 2;
        break;
    case AdmissionCase::unknown_clipping_nonzero:
        input.accelerometer_clipping = 4;
        break;
    case AdmissionCase::inclusive_boundaries:
        arrival = input.time_us + owner.m_settings.output.maximum_age_us;
        input.angular_period_us = owner.m_imu_timing.minimum_period_us;
        input.acceleration_period_us = owner.m_imu_timing.maximum_period_us;
        break;
    case AdmissionCase::opposite_boundaries:
        input.angular_period_us = owner.m_imu_timing.maximum_period_us;
        input.acceleration_period_us = owner.m_imu_timing.minimum_period_us;
        break;
    case AdmissionCase::count:
        __ESBMC_assert(false, "Invalid admission control case");
        break;
    }

#if FORMAL_ESKF_TEST_FRAME
    owner.m_state.p_n(0) = 11;
    owner.m_covariance(14, 14) = 19;
    owner.m_startup.m_filtered.specific_force_b(0) = 23;
    owner.m_startup.m_ready = owner.m_startup.m_collected = true;
    check_session_admission_frame(owner, input, arrival, 224);
#else
    check_session_startup_admission(owner, input, arrival);
#endif
}

void run_cases()
{
    for (unsigned scenario = 0; scenario < static_cast<unsigned>(AdmissionCase::count); ++scenario)
    {
        admission_case(static_cast<AdmissionCase>(scenario));
    }
}
#endif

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible session admission witness"); }

float nondet_float() { std::abort(); }

int main() { run_cases(); }
#else
int main() { return 0; }
#endif
