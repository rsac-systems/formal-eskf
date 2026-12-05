// SPDX-License-Identifier: BSD-3-Clause

#include "continuity_translation.cpp"
#include "continuity_steps.hpp"

namespace continuity_loop_proof
{
using namespace continuity_translation_proof;

struct Reply
{
    Status status;
    bool applied;
    Covariance covariance;
    Subspace position, velocity;
};

#if FORMAL_ESKF_TEST_NATIVE
std::array<Reply, 6> const * supplied;

Reply reply(unsigned index) { return (*supplied)[index]; }
#else
Reply reply(unsigned)
{
    Reply value;
    value.status = continuity_translation_proof::nondet_status();
    value.applied = continuity_translation_proof::nondet_bool();
    arbitrary_cells(formal_eskf::linalg::detail::MatrixAccess::storage(value.covariance).values);
    value.position.m_rank = continuity_translation_proof::nondet_size();
    value.velocity.m_rank = continuity_translation_proof::nondet_size();
    arbitrary_cells(formal_eskf::linalg::detail::MatrixAccess::storage(value.position.m_axes).values);
    arbitrary_cells(formal_eskf::linalg::detail::MatrixAccess::storage(value.velocity.m_axes).values);
    return value;
}
#endif

Owner * live;
Covariance * live_covariance;
Matrix const * original_basis;
std::array<bool, 6> const * original_mask;
Owner expected{{}};
CovarianceSnapshot expected_P;
unsigned visited;
Status result;

void check_live()
{
    __ESBMC_assert(frame_relation::same_continuity(*live, expected) && matches_covariance(*live_covariance, expected_P),
                   "Translation sweep retains the complete prior publication between axis calls");
}
} // namespace continuity_loop_proof

namespace continuity_steps
{
Status axis_contract(Owner & owner, Covariance & covariance, Matrix const & basis,
                     std::array<bool, 6> const & unavailable, std::size_t axis)
{
    using namespace continuity_loop_proof;
    __ESBMC_assert(&owner == live && &covariance == live_covariance && &basis == original_basis &&
                       &unavailable == original_mask && axis == visited && axis < 6 && succeeded(result),
                   "Translation sweep invokes each original axis once and stops immediately on failure");
    continuity_loop_proof::check_live();
    auto const outcome = reply(visited++);
    result = outcome.status;
    // The separately proved axis either publishes one complete result or leaves
    // its incoming owner and covariance intact. No producer success is assumed.
    if (succeeded(outcome.status) && outcome.applied)
    {
        covariance = outcome.covariance;
        owner.m_state.position = outcome.position;
        owner.m_state.velocity = outcome.velocity;
        ++owner.m_state.translation_updates;
        expected_P = observe_covariance(outcome.covariance);
        expected.m_state.position = outcome.position;
        expected.m_state.velocity = outcome.velocity;
        ++expected.m_state.translation_updates;
    }
    return outcome.status;
}
} // namespace continuity_steps

void check_continuity_loop(continuity_loop_proof::Owner & owner, session_proof::Covariance & covariance,
                           continuity_loop_proof::Matrix const & basis, std::array<bool, 6> const & unavailable)
{
    using namespace continuity_loop_proof;
    auto const before_basis = basis;
    auto const before_mask = unavailable;
    live = &owner;
    live_covariance = &covariance;
    original_basis = &basis;
    original_mask = &unavailable;
    expected = owner;
    expected_P = observe_covariance(covariance);
    visited = 0;
    bool const admitted = owner.m_state.epoch_us != 0 && owner.m_state.translation_attempt_us != owner.m_state.epoch_us;
    result = admitted ? Status::success : Status::out_of_range;
    if (admitted)
    {
        expected.m_state.translation_attempt_us = owner.m_state.epoch_us;
    }

    auto const actual = continuity_steps::sweep(owner, covariance, basis, unavailable);

    __ESBMC_assert(actual == result && (!admitted           ? visited == 0
                                        : succeeded(result) ? visited == 6
                                                            : visited > 0),
                   "Translation sweep admits once per epoch, visits six axes and returns the first failed status");
    continuity_loop_proof::check_live();
    __ESBMC_assert(frame_relation::same_matrix(basis, before_basis) && unavailable == before_mask,
                   "Translation sweep retains both borrowed inputs through every axis");
}

#if !FORMAL_ESKF_TEST_NATIVE
void verify_continuity_loop(continuity_loop_proof::Owner owner, session_proof::Covariance covariance,
                            continuity_loop_proof::Matrix basis, std::array<bool, 6> unavailable, unsigned row,
                            unsigned column)
{
    __ESBMC_assume(row < 15 && column < 15);
    frame_relation::select_covariance(row, column);
    check_continuity_loop(owner, covariance, basis, unavailable);
}

#endif
