// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/output_report.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible output-report witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace reset_report_proof;
    Quaternion rotation;
    startup_proof::Math::sqrt = {std::sqrt(2.), 0., 0., 0., 0};
    __ESBMC_assert(Quaternion::from_coefficients(1., 1., 0., 0., 1e-9, rotation) == Status::success,
                   "Output-report fixture constructs a nonidentity rotation");
    for (bool flip : {false, true})
    {
        Session session{session_proof::profile::session_parameters<Session>()};
        Body before, after;
        before.q_nb = rotation;
        after.q_nb = flip ? -rotation : rotation;
        check_session_output_report(session, before, after, {.attitude = true}, true, 0., 0.);
    }

    double const values[]{0., -0., 0.5, 0.5000000000000001, -2., INFINITY, -INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 128; ++flags)
    {
        Body before, after;
        before.epoch.sample_time_us = 101;
        after.epoch.sample_time_us = 102;
        before.q_nb = rotation;
        after.q_nb = (flags & 32) != 0 ? rotation : Quaternion{};
        before.position_n = Vector::from_row_major({1., 2., 3.});
        before.velocity_n = Vector::from_row_major({4., 5., 6.});
        Session::OutputReset request{};
        request.horizontal_position = (flags & 1) != 0;
        request.velocity = (flags & 2) != 0;
        request.vertical_velocity = (flags & 4) != 0;
        request.attitude = (flags & 8) != 0;
        bool const current = (flags & 16) != 0;

        for (std::uint64_t previous_time : {std::uint64_t{0}, std::uint64_t{100}, UINT64_MAX})
        {
            for (auto count : {0U, 1U, 255U})
            {
                request.height_count = static_cast<std::uint8_t>(count);
                for (double position : values)
                {
                    after.position_n = Vector::from_row_major({position, -0., position + 3.});
                    for (double velocity : values)
                    {
                        Session session{session_proof::profile::session_parameters<Session>()};
                        session.m_settings.output.attitude_reset_resolution = 0.5;
                        session.m_settings.output.position_reset_resolution_m = 0.5;
                        session.m_settings.output.velocity_reset_resolution_m_s = 0.5;
                        session.m_time_us = 100;
                        session.m_covariance_time_us = 97;
                        session.m_state.p_n(0) = NAN;
                        session.m_covariance(0, 14) = -0.;
                        session.m_covariance(14, 0) = NAN;
                        session.m_sensor_positions.imu_b(0) = (flags & 64) != 0 ? 1. : 0.;
                        auto & report = session.m_resets;
                        report.attitude_time_us = report.position_time_us = report.velocity_time_us = previous_time;
                        report.height_time_us = report.vertical_velocity_time_us = previous_time;
                        report.attitude_delta = rotation;
                        report.position_delta = Session::vector2_type::from_row_major({2., -0.});
                        report.velocity_delta = Vector::from_row_major({-1., 2., -0.});
                        report.height_delta = 3.;
                        report.vertical_velocity_delta = -4.;
                        report.attitude_count = report.position_count = report.velocity_count = report.height_count =
                            report.vertical_velocity_count = report.odometry_count = static_cast<std::uint8_t>(count);

                        after.velocity_n = Vector::from_row_major({-0., velocity, velocity + 6.});
                        check_session_output_report(session, before, after, request, current, position, velocity);
                        ++cases;
                    }
                }
            }
        }
    }
    std::printf("Output-report witnesses: %u\n", cases);
}
