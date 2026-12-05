// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/reset_output.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible output-reset witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace output_reset_caller_proof;
    Quaternion rotation;
    startup_proof::Math::sqrt = {std::sqrt(2.), 0., 0., 0., 0};
    __ESBMC_assert(Quaternion::from_coefficients(1, 0, 0, 1, 1e-9, rotation) == Status::success,
                   "Output-reset fixture constructs a nonidentity rotation");
    double const values[]{0., -0., 2., -3., std::numeric_limits<double>::max(), INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 128; ++flags)
    {
        Results replies;
        replies.before.status = (flags & 8) != 0 ? Status::domain_error : Status::success;
        replies.after.status = (flags & 16) != 0 ? Status::non_finite_result : Status::success;
        replies.composition = (flags & 32) != 0 ? Status::non_finite_input : Status::success;
        replies.composed = rotation;
        replies.reset = (flags & 64) != 0;
        replies.before.epoch.sample_time_us = 101;
        replies.after.epoch.sample_time_us = 102;
        Request request{true, false, true, true, 255};
        for (double value : values)
        {
            Session session({});
            session.m_fault = (flags & 1) != 0;
            session.m_output.m_current.time_us = (flags & 2) != 0 ? 13 : 0;
            session.m_time_us = 10;
            session.m_covariance_time_us = 9;
            session.m_fault_count = 7;
            session.m_statistics.errors = 9;
            session.m_failure_status = Status::domain_error;
            session.m_output.m_current.q_nb = rotation;
            session.m_output.m_current.p_n = Vector::from_row_major({3., 4., 5.});
            session.m_output.m_current.v_n = Vector::from_row_major({6., 7., 8.});
            session.m_output.m_output_angular_rate_b = Vector::from_row_major({1., 2., 3.});
            session.m_state.p_n = Vector::from_row_major({11., 12., 13.});
            session.m_state.v_n = Vector::from_row_major({14., 15., 16.});
            session.m_covariance(0, 14) = NAN;
            session.m_covariance(14, 0) = -0.;

            auto v = Vector::from_row_major({value, -0., 3.});
            auto p = Vector::from_row_major({-2., value, -0.});
            replies.before.position_n = v;
            replies.after.velocity_n = p;
            check_session_output_reset(session, (flags & 4) != 0 ? rotation : Quaternion{}, v, p, request, replies);
            ++cases;
        }
    }
    std::printf("Output-reset caller witnesses: %u\n", cases);
}
