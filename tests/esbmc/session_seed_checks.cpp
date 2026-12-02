// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "../../formal/cpp/esbmc/session/startup_frame.hpp"
#include "session_settings_fixture.hpp"
#endif

#include "../../formal/cpp/esbmc/session/seed.cpp"

using namespace session_proof;

void verify_session_seed_witness(unsigned mask)
{
    // Independent producer failures exercise each stopping point, including
    // retained writes when an earlier child succeeded. These are control cases,
    // not the arbitrary-input composition proof.
    __ESBMC_assume(mask < 16);
    Session owner{profile::session_parameters<Session>()};
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    settings_owner_controls::populate<startup_frame_proof::Owners<startup_frame_proof::Route::seed>>(owner);
#endif
    __ESBMC_assert(owner.configure_timing(profile::history::parameters), "Reachable session seed configuration");
    Input input;
    input.time_us = 1000000;
    input.angular_period_us = input.acceleration_period_us = 4000;
    input.source.accelerometer_id = 11;
    input.source.gyroscope_id = 22;
    input.delta_velocity_b(2) = -profile::gravity_m_s2 * 0.004;
    owner.m_time_us = input.time_us;
    owner.m_imu_context.time_us = input.time_us;
    owner.m_imu_context.land = {input.time_us, true, true, true, false};
    owner.m_imu_context.vehicle = {input.time_us, true, false, false};
    owner.m_operation = Operation::initialization;
    owner.m_state.p_n(0) = 9;
    owner.m_covariance(14, 14) = 17;
    State state;
    state.p_n(0) = 5;
    state.v_n(1) = 2;
    state.b_a(1) = 0.5;
    state.b_g(2) = 0.25;
    startup_proof::Math::sqrt = {1., 0., 0., 0., 0};
    __ESBMC_assert(Session::quaternion_type::from_coefficients(0., 1., 0., 0., 1e-6, state.q_nb) == Status::success,
                   "Distinct unit attitude fixture");
    Covariance covariance;
    covariance(2, 1) = 4;
    covariance(14, 14) = 4;
    auto prepared = owner.m_height_aiding;
    __ESBMC_assert(prepared.initialize(input.time_us, 123.) == Status::success, "Prepared prior height fixture");
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
    settings_owner_controls::populate_history(owner);
#endif
    check_session_seed(owner, state, covariance, input, input.time_us + 500, (mask & 1) != 0, (mask & 2) != 0,
                       (mask & 4) != 0, (mask & 8) != 0, 224, prepared);
}

void verify_session_seed_rejected_height()
{
    Session owner{profile::session_parameters<Session>()};
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    settings_owner_controls::populate<startup_frame_proof::Owners<startup_frame_proof::Route::seed>>(owner);
#endif
    __ESBMC_assert(owner.configure_timing(profile::history::parameters), "Reachable rejected-height configuration");
    owner.m_imu_context.time_us = 0;
    auto const prepared = owner.m_height_aiding;
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
    settings_owner_controls::populate_history(owner);
#endif
    check_session_seed(owner, {}, {}, {}, 0, false, true, true, true, 224, prepared);
}

#ifndef FORMAL_ESKF_TEST_SCENARIO
#define FORMAL_ESKF_TEST_SCENARIO 15
#endif
void verify_session_seed_case() { verify_session_seed_witness(FORMAL_ESKF_TEST_SCENARIO); }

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible session seed witness"); }

float nondet_float() { std::abort(); }

int main()
{
    for (unsigned mask = 0; mask < 16; ++mask)
    {
        verify_session_seed_witness(mask);
    }
    verify_session_seed_rejected_height();
}
#else
int main() { return 0; }
#endif
