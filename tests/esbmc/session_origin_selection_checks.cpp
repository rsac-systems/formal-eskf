// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/origin_selection.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible origin-selection witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace origin_selection_proof;
    std::uint64_t const clocks[]{0, 79, 80, 81, 89, 90, 91, 99, 100, 101, UINT64_MAX};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 1024; ++flags)
    {
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME
        // These controls check retained-owner observations; the functional
        // baseline above remains exhaustive over its original flag fixtures.
        if (!(flags == 0 || flags == 1 || flags == 255 || flags == 1023))
        {
            continue;
        }
#endif
        Replies responses{};
        responses.delayed.within_domain = (flags & 2) != 0;
        responses.delayed.within_frame = (flags & 4) != 0;
        responses.delayed.request = (flags & 8) != 0;
        responses.delayed.datum_usable = (flags & 16) != 0;
        responses.current.within_domain = (flags & 32) != 0;
        responses.current.within_frame = (flags & 64) != 0;
        responses.current.request = true;
        responses.current.datum_usable = (flags & 128) != 0;
        responses.body.status = (flags & 256) != 0 ? Status::success : Status::domain_error;
        responses.rebase = (flags & 512) != 0 ? Status::success : Status::non_finite_result;
        responses.delayed.frame.point = {12., 13., 14.};
        responses.current.frame.point = {15., 16., 17.};
        responses.delayed.frame.ecef = Vector::from_row_major({31., 32., 33.});
        responses.current.frame.ecef = Vector::from_row_major({41., 42., 43.});
        responses.delayed.frame.status = Status::non_finite_input;
        responses.current.frame.status = Status::out_of_range;
        responses.lever_arm = Vector::from_row_major({.5, -.25, 1.});
        responses.body.rotation = Matrix::from_row_major({0., 1., 0., -1., 0., 0., 0., 0., 1.});
        responses.rebased_axes = Matrix::from_row_major({0., 0., 1., 0., 1., 0., -1., 0., 0.});
        for (auto previous_success : clocks)
        {
            for (auto previous_attempt : clocks)
            {
                Session session({});
                session.m_navigation_frame.m_working.m_initialized = (flags & 1) != 0;
                session.m_time_us = 100;
                session.m_covariance_time_us = 97;
                session.m_output.m_current.time_us = 110;
                session.m_output.m_current.p_n = Vector::from_row_major({8., 9., 10.});
                session.m_output.m_current.v_n = Vector::from_row_major({11., 12., 13.});
                session.m_state.p_n = Vector::from_row_major({1., 2., 3.});
                session.m_state.v_n = Vector::from_row_major({4., 5., 6.});
                session.m_origin_control.success_time_us = previous_success;
                session.m_origin_control.attempt_time_us = previous_attempt;
                session.m_origin_control.datum_frame.m_initialized = true;
                session.m_origin_control.datum_frame.m_origin_e(2) = 127.;
                session.m_origin_control.relative_height_ellipsoid_m = -0.;
                session.m_origin_control.output_axes = Matrix::identity();
                session.m_settings.origin.minimum_interval_us = 20;
                session.m_settings.origin.retry_interval_us = 10;
                session.m_statistics.rejections = (flags & 1) != 0 ? UINT64_MAX : 7;
                check_session_origin_selection(session, responses);
                ++cases;
            }
        }
    }
    std::printf("Origin-selection witnesses: %u\n", cases);
}
