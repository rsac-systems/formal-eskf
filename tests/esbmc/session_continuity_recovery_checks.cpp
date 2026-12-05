// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_recovery.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible continuity-recovery witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace continuity_recovery_proof;
    unsigned cases = 0;
    for (unsigned mask = 0; mask < 8; ++mask)
    {
#ifdef FORMAL_ESKF_PROOF_RECOVERY_MASK
        if (mask != FORMAL_ESKF_PROOF_RECOVERY_MASK)
        {
            continue;
        }
#endif
        for (unsigned failed_call = 0; failed_call <= 6; ++failed_call)
        {
#ifdef FORMAL_ESKF_PROOF_RECOVERY_STOP
            if (failed_call != FORMAL_ESKF_PROOF_RECOVERY_STOP)
            {
                continue;
            }
#endif
            for (unsigned variant = 0; variant < 4; ++variant)
            {
                Owner value({});
                value.m_state.epoch_us = 100;
                value.m_state.translation_attempt_us = 99;
                value.m_state.heading_attempt_us = 98;
                value.m_state.frame_epoch = 42;
                value.m_state.heading = true;
                value.m_state.translation_updates = 81;
                value.m_state.heading_updates = 82;
                value.m_state.velocity_limits = UINT64_MAX;
                value.m_state.position.m_rank = 2;
                value.m_state.velocity.m_rank = 1;
                value.m_state.position.m_axes(1, 0) = 0.5;
                value.m_state.velocity.m_axes(2, 2) = -0.;
                value.m_parameters.position_variance_limit = NAN;
                value.m_parameters.velocity_variance_limit = -0.;
                value.m_parameters.heading_interval_us = 57;
                Matrix basis;
                basis(0, 1) = 1.;
                basis(1, 2) = 1.;
                basis(2, 0) = 1.;
                if (variant == 1)
                {
                    basis(0, 0) = NAN;
                }
                if (variant == 2)
                {
                    basis(2, 1) = -0.;
                }
                if (variant == 3)
                {
                    basis(1, 1) = std::numeric_limits<double>::max();
                }
                Results results;
                for (unsigned index = 0; index < 6; ++index)
                {
                    auto & reply = results.calls[index];
                    reply.status = index == failed_call ? Status::domain_error : Status::success;
                    reply.subspace.m_rank = index % 4;
                    reply.subspace.m_axes(index % 3, (index + 1) % 3) = 0.125 * (index + 1);
                    reply.subspace.m_axes(2, 2) = -0.;
                    reply.subspace.m_axes(0, 0) = NAN;
                }
                verify_continuity_recovery(value, basis, {(mask & 1) != 0, (mask & 2) != 0, (mask & 4) != 0},
                                           UINT64_MAX, results);
                ++cases;
            }
        }
    }
    __ESBMC_assert(cases != 0, "Every continuity-recovery partition has feasible native witnesses");
    std::printf("Continuity recovery witnesses: %u\n", cases);
}
