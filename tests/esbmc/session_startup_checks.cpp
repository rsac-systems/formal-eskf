// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "../../formal/cpp/esbmc/session/startup_frame.hpp"
#include "session_settings_fixture.hpp"
#endif

#include "../../formal/cpp/esbmc/session/admission_contract.hpp"
#if FORMAL_ESKF_TEST_ADMISSION_CONTRACT
#include "session_admission_checks.cpp"
#else
#include "../../formal/cpp/esbmc/session/startup_route.cpp"

using session_proof::Covariance;
using session_proof::Input;
using session_proof::Scalar;
using session_proof::Session;
using session_proof::State;
using session_proof::Status;
namespace profile = session_proof::profile;

enum class StartupCase
{
    collecting,
    ready,
    numerical_failure,
    unconfigured,
    wrong_phase,
    faulted,
    old_time,
    future_time,
    stale_arrival,
    short_period,
    long_period,
    missing_accelerometer,
    missing_gyroscope,
    accelerometer_clipped,
    gyroscope_clipped,
    non_finite_force,
    non_finite_rate,
    same_source,
    unequal_periods,
    calibration_changed,
    expired_land,
    future_vehicle,
    count
};

void startup_case(StartupCase scenario)
{
    Session owner{profile::session_parameters<Session>()};
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    settings_owner_controls::populate<startup_frame_proof::Owners<startup_frame_proof::Route::ordinary>>(owner);
#endif
    __ESBMC_assert(owner.configure_timing(profile::history::parameters), "Reachable ordinary startup configuration");
    owner.m_time_us = 1000;
    owner.m_state.p_n(0) = 3;
    owner.m_covariance(14, 14) = 7;
    owner.m_startup.m_collected = owner.m_startup.m_ready = true;
    owner.m_startup.m_filtered.specific_force_b(0) = 5;
    owner.m_startup.m_filtered.angular_rate_b(1) = 9;
    Input input;
    input.time_us = 10000000;
    input.angular_period_us = input.acceleration_period_us = 4000;
    input.source = {11, 22, 3, 4};
    input.delta_velocity_b(2) = -profile::gravity_m_s2 * 0.004;
    auto arrival = input.time_us + 100;
    bool ready = false;
    auto status = Status::success;

    Session::ContextInput context;
    context.land = {input.time_us, true, true, true, false};
    context.vehicle = {input.time_us, true, false, false};

    switch (scenario)
    {
    case StartupCase::collecting:
        break;
    case StartupCase::ready:
        ready = true;
        break;
    case StartupCase::numerical_failure:
        ready = true;
        status = Status::non_finite_result;
        break;
    case StartupCase::unconfigured:
        owner.m_configured = false;
        break;
    case StartupCase::wrong_phase:
        owner.m_phase = Session::Phase::magnetic_model;
        break;
    case StartupCase::faulted:
        owner.m_fault = true;
        break;
    case StartupCase::old_time:
        input.time_us = owner.m_time_us;
        break;
    case StartupCase::future_time:
        arrival = input.time_us - 1;
        break;
    case StartupCase::stale_arrival:
        arrival = input.time_us + owner.m_settings.output.maximum_age_us + 1;
        break;
    case StartupCase::short_period:
        input.angular_period_us = 0;
        break;
    case StartupCase::long_period:
        input.acceleration_period_us = owner.m_imu_timing.maximum_period_us + 1;
        break;
    case StartupCase::missing_accelerometer:
        input.source.accelerometer_id = 0;
        break;
    case StartupCase::missing_gyroscope:
        input.source.gyroscope_id = 0;
        break;
    case StartupCase::accelerometer_clipped:
        input.accelerometer_clipping = 1;
        break;
    case StartupCase::gyroscope_clipped:
        input.gyroscope_clipping = 2;
        break;
    case StartupCase::non_finite_force:
        input.delta_velocity_b(1) = std::numeric_limits<Scalar>::infinity();
        break;
    case StartupCase::non_finite_rate:
        input.delta_angle_b(0) = std::numeric_limits<Scalar>::quiet_NaN();
        break;
    case StartupCase::same_source:
        owner.m_filtered_imu_source = input.source;
        break;
    case StartupCase::unequal_periods:
        input.angular_period_us = 4200;
        input.acceleration_period_us = 3800;
        break;
    case StartupCase::calibration_changed:
        owner.m_filtered_imu_source = input.source;
        --owner.m_filtered_imu_source.accelerometer_calibration;
        break;
    case StartupCase::expired_land:
        context.land.time_us = input.time_us - owner.m_settings.imu.rest_maximum_age_us;
        break;
    case StartupCase::future_vehicle:
        context.vehicle.time_us = input.time_us + 1;
        break;
    case StartupCase::count:
        __ESBMC_assert(false, "Invalid startup control case");
        break;
    }

    State state;
    state.p_n(0) = 19;
    Covariance covariance;
    covariance(14, 14) = 23;
    startup_proof::Imu rates;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        rates.specific_force_b(axis) = input.delta_velocity_b(axis) / (Scalar(input.acceleration_period_us) * 1e-6);
        rates.angular_rate_b(axis) = input.delta_angle_b(axis) / (Scalar(input.angular_period_us) * 1e-6);
    }
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
    settings_owner_controls::populate_history(owner);
#endif
    check_session_startup_route(owner, input, arrival, context, rates, ready, status, state, covariance, 224);
}

void run_cases()
{
    for (unsigned scenario = 0; scenario < static_cast<unsigned>(StartupCase::count); ++scenario)
    {
        startup_case(static_cast<StartupCase>(scenario));
    }
}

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible ordinary startup witness"); }

float nondet_float() { std::abort(); }

int main() { run_cases(); }
#else
int main() { return 0; }
#endif

#endif
