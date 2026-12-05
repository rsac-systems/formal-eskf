// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY
#define FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY 0
#endif

namespace continuity_recovery_proof
{
using namespace session_proof;
using Owner = Session::continuity_type;
using Subspace = Owner::Subspace;
using Matrix = Owner::matrix_type;
using Vector = Owner::vector_type;

struct Reply
{
    Subspace subspace;
    Status status;
};

struct Results
{
    std::array<Reply, 6> calls;
};

struct ExpectedCall
{
    Subspace before;
    Matrix matrix;
    Vector direction;
};

Owner const * owner;
Owner const * original;
Results const * replies;
std::array<ExpectedCall, 6> requests;
unsigned consumed, expected_count;
#if FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 3
std::array<bool, 6> position_call;
Subspace expected_position, expected_velocity;
#endif

bool same_subspace(Subspace const & a, Subspace const & b)
{
    return a.m_rank == b.m_rank && frame_relation::same_matrix(a.m_axes, b.m_axes);
}

void unpublished()
{
    __ESBMC_assert(frame_relation::same_continuity(*owner, *original),
                   "Continuity recovery retains its public owner until staged work succeeds");
}
} // namespace continuity_recovery_proof

namespace formal_eskf::runtime
{
#if FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 3
// The copied candidate may be changed even by a failing include. No successful
// numerical geometry or failure preservation is assumed for this caller check.
template <> Status InsContinuity<session_proof::Backend>::Subspace::include(continuity_recovery_proof::Vector direction)
{
    using namespace continuity_recovery_proof;
    __ESBMC_assert(consumed < expected_count && consumed < 6,
                   "Velocity provenance visits only the requested position and velocity directions");
    auto const index = consumed++;
    unpublished();
    __ESBMC_assert(this != &owner->m_state.position && this != &owner->m_state.velocity &&
                       same_subspace(*this, position_call[index] ? expected_position : expected_velocity) &&
                       frame_relation::same_matrix(direction, requests[index].direction),
                   "Velocity provenance modifies distinct staged owners in position-then-velocity order");
    // The observer advances from the supplied reply, never from production
    // scratch. It checks each staged predecessor without storing six copies.
    if (position_call[index])
    {
        expected_position = replies->calls[index].subspace;
    }
    else
    {
        expected_velocity = replies->calls[index].subspace;
    }
    *this = replies->calls[index].subspace;
    return replies->calls[index].status;
}
#else
template <>
Status InsContinuity<session_proof::Backend>::Subspace::transform(continuity_recovery_proof::Matrix const & matrix)
{
    using namespace continuity_recovery_proof;
    __ESBMC_assert(consumed < expected_count && consumed < 2,
                   "Continuity recovery transforms exactly its selected subspaces");
    auto const index = consumed++;
    unpublished();
    __ESBMC_assert(same_subspace(*this, requests[index].before) &&
                       frame_relation::same_matrix(matrix, requests[index].matrix),
                   "Continuity recovery sends the original subspace and exact transform");
    if constexpr (FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 0)
    {
        __ESBMC_assert(this != &owner->m_state.position && this != &owner->m_state.velocity,
                       "Continuity rebase uses staged position and velocity subspaces");
    }
    else
    {
        auto const * target =
            FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 1 ? &owner->m_state.position : &owner->m_state.velocity;
        __ESBMC_assert(this == target, "Observed-subspace recovery changes only its selected public owner");
    }
    // Actual Subspace::transform must establish this transactional contract.
    // Arbitrary success includes every rank and coefficient; its geometry is
    // a separate producer property, never an assumed navigation conclusion.
    if (succeeded(replies->calls[index].status))
    {
        *this = replies->calls[index].subspace;
    }
    return replies->calls[index].status;
}
#endif
} // namespace formal_eskf::runtime

void verify_continuity_recovery(continuity_recovery_proof::Owner value, continuity_recovery_proof::Matrix basis,
                                std::array<bool, 3> selected, std::uint64_t frame_epoch,
                                continuity_recovery_proof::Results results)
{
    using namespace continuity_recovery_proof;
    static_assert(FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY >= 0 && FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY <= 3);
#ifdef FORMAL_ESKF_PROOF_RECOVERY_MASK
    static_assert(FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 3 && FORMAL_ESKF_PROOF_RECOVERY_MASK >= 0 &&
                  FORMAL_ESKF_PROOF_RECOVERY_MASK < 8);
    // The eight registered masks partition the complete three-Boolean domain.
    // Every owner, basis coefficient, producer outcome and failure remains arbitrary.
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        selected[axis] = (FORMAL_ESKF_PROOF_RECOVERY_MASK & (1U << axis)) != 0;
    }
#endif
#ifdef FORMAL_ESKF_PROOF_RECOVERY_STOP
    constexpr unsigned calls =
        2U * (((FORMAL_ESKF_PROOF_RECOVERY_MASK & 1U) != 0) + ((FORMAL_ESKF_PROOF_RECOVERY_MASK & 2U) != 0) +
              ((FORMAL_ESKF_PROOF_RECOVERY_MASK & 4U) != 0));
    static_assert(FORMAL_ESKF_PROOF_RECOVERY_STOP >= 0 && FORMAL_ESKF_PROOF_RECOVERY_STOP <= calls);
    // Each mask also partitions by the first failing call, or by all calls
    // succeeding. Later results and the selected failure code remain arbitrary.
#if FORMAL_ESKF_PROOF_RECOVERY_STOP > 0
    for (unsigned call = 0; call < FORMAL_ESKF_PROOF_RECOVERY_STOP; ++call)
    {
        results.calls[call].status = Status::success;
    }
#endif
    if constexpr (FORMAL_ESKF_PROOF_RECOVERY_STOP < calls)
    {
        __ESBMC_assume(results.calls[FORMAL_ESKF_PROOF_RECOVERY_STOP].status != Status::success);
    }
#endif
    auto const before = value;
    auto const basis_before = basis;
    auto const selected_before = selected;
    auto expected = value;
    owner = &value;
    original = &before;
    replies = &results;
    consumed = expected_count = 0;
    Status expected_status = Status::success;

#if FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 0
    requests[0].before = before.m_state.position;
    requests[0].matrix = basis;
    expected_count = 1;
    expected_status = results.calls[0].status;
    if (succeeded(expected_status))
    {
        requests[1].before = before.m_state.velocity;
        requests[1].matrix = basis;
        expected_count = 2;
        expected_status = results.calls[1].status;
        if (succeeded(expected_status))
        {
            expected.m_state.position = results.calls[0].subspace;
            expected.m_state.velocity = results.calls[1].subspace;
            expected.m_state.frame_epoch = frame_epoch;
        }
    }
    auto const actual = value.rebase(basis, frame_epoch);
#elif FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 1 || FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 2
    constexpr bool position = FORMAL_ESKF_PROOF_CONTINUITY_RECOVERY == 1;
    requests[0].before = position ? before.m_state.position : before.m_state.velocity;
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            double coefficient = row == column ? 1. : 0.;
            // Per-coefficient oracle retains the specified IEEE subtraction
            // order; it does not invoke unobserved_projection or matrix products.
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                if (selected[axis])
                {
                    coefficient -= basis(axis, row) * basis(axis, column);
                }
            }
            requests[0].matrix(row, column) = coefficient;
        }
    }
    expected_count = 1;
    expected_status = results.calls[0].status;
    if (succeeded(expected_status))
    {
        if constexpr (position)
        {
            expected.m_state.position = results.calls[0].subspace;
        }
        else
        {
            expected.m_state.velocity = results.calls[0].subspace;
        }
    }
    auto const actual = position ? value.recover_position(basis, selected) : value.recover_velocity(basis, selected);
    (void)frame_epoch;
#else
    auto position = before.m_state.position;
    auto velocity = before.m_state.velocity;
    expected_position = position;
    expected_velocity = velocity;
    bool changed = false;
    for (unsigned axis = 0; axis < 3 && succeeded(expected_status); ++axis)
    {
        if (!selected[axis])
        {
            continue;
        }
        changed = true;
        for (unsigned kind = 0; kind < 2 && succeeded(expected_status); ++kind)
        {
            auto & request = requests[expected_count];
            position_call[expected_count] = kind == 0;
            for (unsigned coefficient = 0; coefficient < 3; ++coefficient)
            {
                request.direction(coefficient) = basis(axis, coefficient);
            }
            auto const & response = results.calls[expected_count++];
            expected_status = response.status;
            if (kind == 0)
            {
                position = response.subspace;
            }
            else
            {
                velocity = response.subspace;
            }
        }
    }
    if (succeeded(expected_status))
    {
        expected.m_state.position = position;
        expected.m_state.velocity = velocity;
        expected.m_state.velocity_limits += changed;
    }
    auto const actual = value.limited_velocity(basis, selected);
    (void)frame_epoch;
#endif
    __ESBMC_assert(actual == expected_status && consumed == expected_count,
                   "Continuity recovery preserves first-failure status and consumes no later producer");
    __ESBMC_assert(
        frame_relation::same_continuity(value, expected) && frame_relation::same_matrix(basis, basis_before) &&
            selected[0] == selected_before[0] && selected[1] == selected_before[1] && selected[2] == selected_before[2],
        "Continuity recovery publishes only its successful selected transaction and retains all other fields");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
