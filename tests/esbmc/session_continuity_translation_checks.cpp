// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_translation.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible translation witness"); }

float nondet_float() { std::abort(); }

namespace continuity_translation_proof
{
unsigned reply_sequence;

double nondet_double() { return double(++reply_sequence); }
} // namespace continuity_translation_proof

void check_reply_fields()
{
    using namespace continuity_translation_proof;
    Covariance covariance;
    Matrix axes;
    arbitrary_cells(formal_eskf::linalg::detail::MatrixAccess::storage(covariance).values);
    arbitrary_cells(formal_eskf::linalg::detail::MatrixAccess::storage(axes).values);
    __ESBMC_assert(reply_sequence == 234, "Complete independent reply field sequence");
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            __ESBMC_assert(covariance(row, column) == double(1 + 15 * row + column),
                           "Complete independent reply field sequence");
        }
    }
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(axes(row, column) == double(226 + 3 * row + column),
                           "Complete independent reply field sequence");
        }
    }
}

int main()
{
    check_reply_fields();

    using namespace continuity_translation_proof;
    for (unsigned mask = 0; mask < 64; ++mask)
    {
        std::array<bool, 6> affected{};
        for (unsigned index = 0; index < 6; ++index)
        {
            affected[index] = (mask & (1U << index)) != 0;
        }
        for (unsigned begin = 0; begin < 8; ++begin)
        {
            verify_translation_next_direction(affected, begin);
        }
        verify_translation_next_direction(affected, UINT32_MAX);
    }

    unsigned cases = 0;
    Matrix const basis = Matrix::from_row_major({0., 1., 0., 0., 0., 1., 1., 0., 0.});
    for (unsigned mask = 0; mask < 64; ++mask)
    {
        for (unsigned failure = 0; failure < 43; ++failure)
        {
            Owner owner{{.position_variance_limit = 41., .velocity_variance_limit = 43.}};
            owner.m_state.epoch_us = 101;
            owner.m_state.translation_attempt_us = 100;
            owner.m_state.translation_updates = UINT64_MAX;
            owner.m_state.position.m_axes(2, 0) = 1.;
            owner.m_state.position.m_rank = 1;
            owner.m_state.velocity.m_axes(1, 0) = 1.;
            owner.m_state.velocity.m_rank = 1;
            owner.m_state.heading = true;
            owner.m_state.heading_updates = 73;
            owner.m_state.frame_epoch = 71;
            Covariance covariance = Covariance::identity();
            covariance(0, 14) = NAN;
            covariance(14, 0) = -0.;
            Replies outcomes;
            std::array<bool, 6> unavailable{};
            for (unsigned axis = 0; axis < 6; ++axis)
            {
                unavailable[axis] = (mask & (1U << axis)) != 0;
                auto & result = outcomes.results[axis];
                result.status = failure == axis + 1 ? Status::domain_error : Status::success;
                result.applied = (mask & (1U << axis)) != 0;
                outcomes.covariance[axis] = Covariance::identity() * double(axis + 2);
                outcomes.covariance[axis](14, axis) = -0.;
                for (unsigned direction = 0; direction < 6; ++direction)
                {
                    result.affected[direction] = ((mask + axis) & (1U << direction)) != 0;
                    outcomes.statuses[axis][direction] =
                        failure == 7 + axis * 6 + direction ? Status::non_finite_result : Status::success;
                    auto & subspace = outcomes.subspaces[axis][direction];
                    subspace.m_rank = direction % 4;
                    subspace.m_axes = Matrix::identity() * double(10 * axis + direction + 1);
                    subspace.m_axes(0, 2) = NAN;
                    subspace.m_axes(2, 0) = -0.;
                }
            }
            for (unsigned admission = 0; admission < 3; ++admission)
            {
                owner.m_state.epoch_us = admission == 0 ? 0 : 101;
                owner.m_state.translation_attempt_us = admission == 2 ? 101 : 100;
                auto candidate = owner;
                auto candidate_covariance = covariance;
#if FORMAL_ESKF_PROOF_TRANSLATION_WITNESS
                frame_relation::witness_ready = false;
                frame_relation::select_covariance(cases % 15, (cases / 15) % 15);
#endif
                check_continuity_translation(candidate, candidate_covariance, basis, unavailable, outcomes);
                ++cases;
            }
        }
    }
    std::printf("Continuity translation witnesses: %u\n", cases);
}
