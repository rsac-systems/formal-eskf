// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "../../formal/cpp/esbmc/session/startup_frame.hpp"
#include "session_settings_fixture.hpp"
#endif

#if FORMAL_ESKF_TEST_PRIOR_NORM
#include "../../formal/cpp/esbmc/session/prior_norm.cpp"
#else
#include "../../formal/cpp/esbmc/session/prior_attitude.cpp"
#endif
#include <bit>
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible prior witness"); }

float nondet_float() { std::abort(); }

using namespace session_proof;

Session::quaternion_type raw_quaternion(double q0, double q1, double q2, double q3)
{
    // Native fixture injection includes malformed priors that the public checked
    // constructor deliberately cannot create. No production path uses this.
    return std::bit_cast<Session::quaternion_type>(std::array<double, 4>{q0, q1, q2, q3});
}

double norm_squared(Session::quaternion_type const & q)
{
    double result = 0;
    result += q.q0() * q.q0();
    result += q.q1() * q.q1();
    result += q.q2() * q.q2();
    result += q.q3() * q.q3();
    return result;
}

void prepare(Session & owner)
{
    owner.m_configured = owner.m_parameters_valid = true;
    owner.m_initialized = owner.m_fault = false;
    owner.m_time_us = owner.m_imu_admissions = 0;
    owner.m_phase = Session::Phase::idle;
    owner.m_state.p_n(1) = 42;
    owner.m_covariance(14, 14) = 73;
}

#if FORMAL_ESKF_TEST_PRIOR_NORM
int main()
{
    for (double value :
         {0., -0., 1., -2., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max(),
          std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        check_session_prior_norm(raw_quaternion(value, 2, 3, 4));
        check_session_prior_norm(raw_quaternion(1, value, 3, 4));
        check_session_prior_norm(raw_quaternion(1, 2, value, 4));
        check_session_prior_norm(raw_quaternion(1, 2, 3, value));
    }
    std::puts("Session prior-norm native witnesses: pass");
}
#else
int main()
{
    Session initial{session_proof::profile::session_parameters<Session>()};
    prepare(initial);
    Session::InitialAttitude prior;
    prior.variance_n = {0.01, 0.02, 0.03};
    Input input;
    input.time_us = 100000;
    input.angular_period_us = input.acceleration_period_us = 4000;
    input.source = {12, 23, 34, 45};
    input.delta_angle_b = Session::vector3_type::from_row_major({0.1, -0.2, 0.3});
    input.delta_velocity_b = Session::vector3_type::from_row_major({-0.4, 0.5, -0.6});
    Session::ContextInput context;
    context.land = {99999, true, true, true, true};
    context.vehicle = {99998, true, false, true};
    startup_proof::Imu rates;
    rates.specific_force_b = Session::vector3_type::from_row_major({1, 2, -9});
    rates.angular_rate_b = Session::vector3_type::from_row_major({0.2, -0.3, 0.4});
    State state;
    state.q_nb = raw_quaternion(0.5, 0.5, 0.5, 0.5);
    state.p_n = Session::vector3_type::from_row_major({2, 3, 4});
    state.v_n = Session::vector3_type::from_row_major({5, 6, 7});
    state.b_a = Session::vector3_type::from_row_major({8, 9, 10});
    state.b_g = Session::vector3_type::from_row_major({11, 12, 13});
    Covariance covariance;
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            covariance(row, column) = 15 * row + column + 1;
        }
    }
    Tilt tilt;
    tilt.m_variance = 0.0123;
    tilt.m_aligned = true;
    auto run = [&](Session & owner, Session::InitialAttitude attitude, Input sample, startup_proof::Imu mean,
                   Status build = Status::success, Status alignment = Status::success, bool seeded = true)
    {
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
        settings_owner_controls::populate_history(owner);
#endif
        check_session_prior(owner, attitude, sample, sample.time_us + 1, context, mean, state, covariance, tilt, build,
                            alignment, seeded, 224, norm_squared(attitude.q_nb));
    };

    for (auto build : {Status::success, Status::non_finite_result})
    {
        for (auto alignment : {Status::success, Status::domain_error})
        {
            for (bool seeded : {false, true})
            {
                prepare(initial);
                run(initial, prior, input, rates, build, alignment, seeded);
            }
        }
    }
    for (auto phase : {Session::Phase::magnetic_model, Session::Phase::fusion_completion})
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
        settings_owner_controls::populate<startup_frame_proof::Owners<startup_frame_proof::Route::attitude>>(owner);
#endif
        prepare(owner);
        owner.m_phase = phase;
        run(owner, prior, input, rates);
    }
    auto rejected = [&](auto change)
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
        settings_owner_controls::populate<startup_frame_proof::Owners<startup_frame_proof::Route::attitude>>(owner);
#endif
        prepare(owner);
        change(owner);
        run(owner, prior, input, rates);
    };
    rejected([](Session & owner) { owner.m_configured = false; });
    rejected([](Session & owner) { owner.m_parameters_valid = false; });
    rejected([](Session & owner) { owner.m_fault = true; });
    rejected([](Session & owner) { owner.m_initialized = true; });
    rejected([](Session & owner) { owner.m_imu_admissions = 1; });
    rejected([](Session & owner) { owner.m_time_us = 100000; });
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        auto mean = rates;
        mean.specific_force_b(axis) = std::numeric_limits<double>::quiet_NaN();
        prepare(initial);
        run(initial, prior, input, mean);
        mean = rates;
        mean.angular_rate_b(axis) = std::numeric_limits<double>::infinity();
        prepare(initial);
        run(initial, prior, input, mean);
    }
    for (double q0 : {0., 2., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        auto attitude = prior;
        attitude.q_nb = raw_quaternion(q0, 0, 0, 0);
        prepare(initial);
        run(initial, attitude, input, rates);
    }
    auto invalid_input = [&](auto change)
    {
        auto sample = input;
        change(sample);
        prepare(initial);
        run(initial, prior, sample, rates);
    };
    invalid_input([](Input & sample) { sample.source.accelerometer_id = 0; });
    invalid_input([](Input & sample) { sample.source.gyroscope_id = 0; });
    invalid_input([](Input & sample) { sample.angular_period_us = 0; });
    invalid_input([](Input & sample) { sample.acceleration_period_us = UINT32_MAX; });
    invalid_input([](Input & sample) { sample.accelerometer_clipping = 1; });
    invalid_input([](Input & sample) { sample.gyroscope_clipping = 2; });
    for (unsigned cell = 0; cell < 225; ++cell)
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
        settings_owner_controls::populate<startup_frame_proof::Owners<startup_frame_proof::Route::attitude>>(owner);
#endif
        prepare(owner);
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
        settings_owner_controls::populate_history(owner);
#endif
        check_session_prior(owner, prior, input, input.time_us + 1, context, rates, state, covariance, tilt,
                            Status::success, Status::success, true, cell, norm_squared(prior.q_nb));
    }
    std::puts("Session attitude-prior native witnesses: pass");
}
#endif
