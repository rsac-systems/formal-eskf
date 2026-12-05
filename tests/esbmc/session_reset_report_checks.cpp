// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/reset_report.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible reset-report witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace reset_report_proof;
    Quaternion x, y;
    startup_proof::Math::sqrt = {std::sqrt(2.), std::sqrt(2.), 0, 0, 0};
    __ESBMC_assert(Quaternion::from_coefficients(1, 1, 0, 0, 1e-9, x) == Status::success &&
                       Quaternion::from_coefficients(1, 0, 1, 0, 1e-9, y) == Status::success,
                   "Reset-report fixtures construct two noncommuting rotations");
    double const values[]{
        0.,       -0.,       1., -2., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max(),
        INFINITY, -INFINITY, NAN};
    std::uint64_t const times[]{0, 1, 1000, UINT64_MAX};
    unsigned cases = 0;
    for (auto prior_time : times)
    {
        for (auto time : times)
        {
            for (auto count : {0U, 1U, 255U})
            {
                Report report;
                report.attitude_delta = x;
                report.attitude_time_us = report.position_time_us = report.velocity_time_us = prior_time;
                report.height_time_us = report.vertical_velocity_time_us = prior_time;
                report.attitude_count = report.position_count = report.velocity_count =
                    static_cast<std::uint8_t>(count);
                report.height_count = report.vertical_velocity_count = static_cast<std::uint8_t>(count);
                report.odometry_count = 177;
                for (auto value : values)
                {
                    report.position_delta = Session::vector2_type::from_row_major({value, -0.});
                    report.velocity_delta = Vector::from_row_major({2., value, -0.});
                    report.height_delta = value;
                    report.vertical_velocity_delta = value;
                    for (auto amount : values)
                    {
                        auto delta = Vector::from_row_major({amount, -amount, amount});
                        verify_session_reset_report(report, time, y, delta, static_cast<std::uint8_t>(count));
                        ++cases;
                    }
                }
            }
        }
    }
    std::printf("Reset report witnesses: %u\n", cases);
}
