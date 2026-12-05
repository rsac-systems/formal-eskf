// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_loop.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Feasible translation sweep witness"); }

float nondet_float() { std::abort(); }

namespace continuity_translation_proof
{
double nondet_double() { std::abort(); }
} // namespace continuity_translation_proof

int main()
{
    using namespace continuity_loop_proof;
    unsigned cases = 0;
    for (unsigned stop = 0; stop <= 6; ++stop)
    {
        for (unsigned mask = 0; mask < 64; ++mask)
        {
            for (unsigned admission = 0; admission < 3; ++admission)
            {
                Owner owner{{.position_variance_limit = 11., .velocity_variance_limit = 13.}};
                owner.m_state.epoch_us = admission == 0 ? 0 : 101;
                owner.m_state.translation_attempt_us = admission == 1 ? 100 : 101;
                owner.m_state.translation_updates = UINT64_MAX;
                owner.m_state.heading = true;
                owner.m_state.frame_epoch = 99;
                Covariance P = Covariance::identity();
                P(0, 14) = NAN;
                P(14, 0) = -0.;
                Matrix basis = Matrix::identity();
                std::array<bool, 6> blocked{};
                std::array<Reply, 6> replies;
                for (unsigned axis = 0; axis < 6; ++axis)
                {
                    auto & response = replies[axis];
                    response.status = axis == stop ? Status::non_finite_result : Status::success;
                    response.applied = (mask & (1U << axis)) != 0;
                    blocked[axis] = response.applied;
                    response.covariance = Covariance::identity() * double(axis + 2);
                    response.covariance(14, axis) = -0.;
                    response.position.m_rank = axis % 4;
                    response.velocity.m_rank = (axis + 1) % 4;
                    response.position.m_axes = Matrix::identity() * double(axis + 3);
                    response.velocity.m_axes = Matrix::identity() * double(axis + 4);
                }
                supplied = &replies;
#if FORMAL_ESKF_PROOF_TRANSLATION_WITNESS
                frame_relation::witness_ready = false;
                frame_relation::select_covariance(cases % 15, (cases / 15) % 15);
#endif
                check_continuity_loop(owner, P, basis, blocked);
                ++cases;
            }
        }
    }
    std::printf("Translation sweep controls: %u sequences\n", cases);
}
