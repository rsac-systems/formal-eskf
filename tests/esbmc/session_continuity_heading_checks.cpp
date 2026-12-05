// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_heading.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible continuity-heading witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace continuity_heading_proof;
    std::uint64_t const times[]{0, 1, 79, 80, 81, 99, 100, 101, UINT64_MAX};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 32; ++flags)
    {
        Owner value({});
        value.m_state.epoch_us = 100;
        value.m_state.translation_attempt_us = 99;
        value.m_state.heading = (flags & 8) != 0;
        value.m_state.heading_updates = UINT64_MAX;
        value.m_state.velocity_limits = 7;
        value.m_state.position.m_rank = 2;
        value.m_state.position.m_axes(1, 1) = 1.;
        value.m_parameters.heading_interval_us = 20;
        value.m_parameters.heading_variance_limit = 0.09;
        value.m_parameters.heading_noise_variance = 0.25;
        Covariance covariance;
        covariance(3, 7) = NAN;
        covariance(14, 0) = -0.;
        Reply reply;
        reply.covariance(0, 14) = NAN;
        reply.covariance(8, 8) = 0.081;
        reply.result.applied = (flags & 16) != 0;

        for (auto attempt : times)
        {
            value.m_state.heading_attempt_us = attempt;
            for (auto real_time : times)
            {
                for (auto status : {Status::success, Status::domain_error})
                {
                    reply.result.status = status;
                    verify_continuity_heading(value, covariance, {}, (flags & 1) != 0, (flags & 2) != 0,
                                              (flags & 4) != 0, real_time, reply);
                    ++cases;
                }
            }
            verify_continuity_begin(value, attempt);
            auto unseeded = value;
            unseeded.m_state.epoch_us = 0;
            verify_continuity_begin(unseeded, attempt);
            cases += 2;
        }
    }
    std::printf("Continuity clock/heading witnesses: %u\n", cases);
}
