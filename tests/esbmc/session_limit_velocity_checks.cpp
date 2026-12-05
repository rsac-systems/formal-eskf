// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/limit_velocity.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible velocity-limit witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace velocity_limit_proof;
    double const values[]{0., -0., 2., -3., std::numeric_limits<double>::max(), INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 256; ++flags)
    {
        Results results;
        results.preparation = (flags & 2) != 0 ? Status::domain_error : Status::success;
        results.before.status = (flags & 4) != 0 ? Status::non_finite_input : Status::success;
        results.after.status = (flags & 8) != 0 ? Status::non_finite_result : Status::success;
        results.reset = (flags & 16) != 0;
        results.continuity.m_state.velocity_limits = 13;
        results.continuity.m_state.position.m_rank = 2;
        results.continuity.m_state.position.m_axes(1, 1) = 1.;
        results.continuity.m_state.heading = true;
        results.before.epoch.sample_time_us = 101;
        results.after.epoch.sample_time_us = 102;
        auto const axes = std::array<bool, 3>{(flags & 32) != 0, (flags & 64) != 0, (flags & 128) != 0};
        auto const basis = Matrix::from_row_major({0., 1., 0., 0., 0., 1., 1., 0., 0.});
        for (double value : values)
        {
            Session session({});
            session.m_fault = (flags & 1) != 0;
            session.m_time_us = 10;
            session.m_covariance_time_us = 9;
            session.m_fault_count = 7;
            session.m_statistics.errors = 9;
            session.m_failure_status = Status::domain_error;
            session.m_output.m_current.time_us = 13;
            session.m_output.m_current.p_n = Vector::from_row_major({3., 4., 5.});
            session.m_output.m_current.v_n = Vector::from_row_major({6., 7., 8.});
            session.m_output.m_output_angular_rate_b = Vector::from_row_major({1., 2., 3.});
            session.m_state.p_n = Vector::from_row_major({11., 12., 13.});
            session.m_state.v_n = Vector::from_row_major({14., 15., 16.});
            session.m_covariance(0, 14) = NAN;
            session.m_covariance(14, 0) = -0.;
            session.m_continuity.m_state.velocity_limits = 7;
            session.m_continuity.m_state.position.m_rank = 1;
            session.m_continuity.m_state.position.m_axes(2, 0) = 1.;

            auto const velocity = Vector::from_row_major({value, -0., 3.});
            results.before.position_n = velocity;
            results.after.velocity_n = Vector::from_row_major({-2., value, -0.});
            check_session_limit_velocity(session, basis, velocity, axes, results);
            ++cases;
        }
    }
    std::printf("Velocity-limit caller witnesses: %u\n", cases);
}
