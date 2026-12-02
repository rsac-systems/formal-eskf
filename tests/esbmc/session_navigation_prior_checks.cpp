// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "../../formal/cpp/esbmc/session/startup_frame.hpp"
#include "session_settings_fixture.hpp"
#endif
#include "../../formal/cpp/esbmc/session/prior_navigation.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible navigation-prior witness"); }

float nondet_float() { std::abort(); }

using namespace session_proof;

struct Witness
{
    Session owner{profile::session_parameters<Session>()};
    Session::InitialNavigation prior;
    Input input;
    Session::ContextInput context;
    startup_proof::Imu rates;
    State state;
    Covariance covariance;
    Tilt tilt;
    Status build = Status::success, alignment = Status::success, geographic = Status::success;
    bool seeded = true;
    Status height_result = Status::success;
    double speed = 4;

    Witness()
    {
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
        settings_owner_controls::populate<startup_frame_proof::Owners<startup_frame_proof::Route::navigation>>(owner);
#endif

        owner.m_configured = owner.m_parameters_valid = true;
        owner.m_initialized = owner.m_fault = false;
        owner.m_time_us = owner.m_imu_admissions = 0;
        owner.m_phase = Session::Phase::idle;
        owner.m_state.p_n(1) = 42;
        owner.m_covariance(14, 14) = 73;
        owner.m_origin.time_us = 7;
        owner.m_height_datum.m_separation = 9;
        owner.m_origin_control.attempt_time_us = 11;
        owner.m_origin_control.success_time_us = 13;
        owner.m_origin_control.relative_height_ellipsoid_m = 17;
        prior.attitude.variance_n = {0.01, 0.02, 0.03};
        prior.position = {23, 121, 456};
        prior.altitude_msl_m = 432;
        prior.velocity_n = Session::vector3_type::from_row_major({2, -3, 4});
        prior.position_variance_n = {7, 11, 13};
        prior.velocity_variance_n = {17, 19, 23};
        input.time_us = 100000;
        input.angular_period_us = input.acceleration_period_us = 4000;
        input.source = {12, 23, 34, 45};
        context.land = {99999, true, true, true, true};
        context.vehicle = {99998, true, false, true};
        rates.specific_force_b = Session::vector3_type::from_row_major({1, 2, -9});
        rates.angular_rate_b = Session::vector3_type::from_row_major({0.2, -0.3, 0.4});
        state.p_n = Session::vector3_type::from_row_major({2, 3, 4});
        state.v_n = Session::vector3_type::from_row_major({5, 6, 7});
        state.b_a = Session::vector3_type::from_row_major({8, 9, 10});
        state.b_g = Session::vector3_type::from_row_major({11, 12, 13});
        for (unsigned row = 0; row < 15; ++row)
        {
            for (unsigned column = 0; column < 15; ++column)
            {
                covariance(row, column) = 15 * row + column + 1;
            }
        }
        tilt.m_variance = 0.0123;
        tilt.m_aligned = true;
    }

    void run(unsigned cell = 224)
    {
        auto & origin = navigation_proof::produced_origin;
        origin.m_initialized = true;
        for (unsigned row = 0; row < 3; ++row)
        {
            origin.m_origin_e(row) = 1000 + row;
            for (unsigned column = 0; column < 3; ++column)
            {
                origin.m_C_ne(row, column) = 3 * row + column + 0.5;
            }
        }
        navigation_proof::origin_status = geographic;
        navigation_proof::height_status = height_result;
        // Distinct model payload: the caller must forward all fields, not rebuild
        // the height producer's result. Actual fresh-height effects have their own check.
        navigation_proof::produced_height = owner.m_height_aiding;
        navigation_proof::produced_height.m_origin_altitude = 99;
        navigation_proof::produced_height.m_started = 47;
        navigation_proof::produced_height.m_sessions[1].device_id = 59;
        startup_proof::Math::sqrt.first = speed;
        startup_proof::Math::sin.first = 0.31;
        startup_proof::Math::cos.first = 0.72;
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
        settings_owner_controls::populate_history(owner);
#endif
        check_session_prior(owner, prior, input, input.time_us + 1, context, rates, state, covariance, tilt, build,
                            alignment, seeded, cell, 1.);
    }
};

int main()
{
    for (unsigned cell = 0; cell < 225; ++cell)
    {
        Witness{}.run(cell);
    }
    for (bool geographic : {false, true})
    {
        for (bool aligned : {false, true})
        {
            for (bool seeded : {false, true})
            {
                Witness w;
                w.geographic = geographic ? Status::success : Status::out_of_range;
                w.alignment = aligned ? Status::success : Status::domain_error;
                w.seeded = seeded;
                w.run();
            }
        }
    }
    auto scenario = [](auto change)
    {
        Witness w;
        change(w);
        w.run();
    };
    scenario([](Witness & w) { w.owner.m_configured = false; });
    scenario([](Witness & w) { w.build = Status::non_finite_result; });
    scenario([](Witness & w) { w.input.accelerometer_clipping = 1; });
    scenario([](Witness & w) { w.rates.specific_force_b(1) = NAN; });
    scenario([](Witness & w) { w.speed = INFINITY; });
    scenario([](Witness & w) { w.speed = w.owner.m_settings.origin.maximum_speed_m_s + 1; });
    scenario([](Witness & w) { w.prior.position.latitude_deg = 91; });
    scenario([](Witness & w) { w.prior.position.height_ellipsoid_m = -1e9; });
    scenario([](Witness & w) { w.prior.position.height_ellipsoid_m = 1e9; });
    scenario([](Witness & w) { w.prior.position.height_ellipsoid_m = NAN; });
    scenario([](Witness & w) { w.prior.altitude_msl_m = NAN; });
    scenario([](Witness & w) { w.prior.altitude_msl_m = 1e9; });
    scenario([](Witness & w) { w.height_result = Status::domain_error; });
    scenario([](Witness & w) { w.speed = w.owner.m_settings.origin.maximum_speed_m_s; });
    scenario([](Witness & w) { w.prior.position.latitude_deg = w.owner.m_settings.origin.maximum_latitude_deg; });
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        for (double value : {0., -0., -1., double(INFINITY), double(NAN)})
        {
            scenario([=](Witness & w) { w.prior.position_variance_n[axis] = value; });
            scenario([=](Witness & w) { w.prior.velocity_variance_n[axis] = value; });
        }
    }
    std::puts("Session navigation-prior native witnesses: pass");
}
