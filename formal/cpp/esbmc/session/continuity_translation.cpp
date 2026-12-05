// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "storage_zero.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_TRANSLATION_STEP
#define FORMAL_ESKF_PROOF_TRANSLATION_STEP 0
#endif
#ifndef FORMAL_ESKF_PROOF_TRANSLATION_EXTRACTED
#define FORMAL_ESKF_PROOF_TRANSLATION_EXTRACTED 0
#endif

namespace continuity_translation_proof
{
using namespace session_proof;
using Owner = Session::continuity_type;
using Subspace = Owner::Subspace;
using Vector = Owner::vector_type;
using Matrix = Owner::matrix_type;
using Result = formal_eskf::runtime::CovarianceGuardResult;

struct GuardReply
{
    Result result;
    Covariance covariance;
};

struct IncludeReply
{
    Subspace subspace;
    Status status;
};

extern double nondet_double();

// Each scalar is a fresh unconstrained reply. Direct field traversal avoids
// repeated index dispatch in the harness; no production access is replaced.
inline void arbitrary_cells(double & cell) { cell = nondet_double(); }

template <typename Cell> void arbitrary_cells(formal_eskf::verification::CovarianceRow<Cell> & cells)
{
    arbitrary_cells(cells.c0);
    arbitrary_cells(cells.c1);
    arbitrary_cells(cells.c2);
    arbitrary_cells(cells.c3);
    arbitrary_cells(cells.c4);
    arbitrary_cells(cells.c5);
    arbitrary_cells(cells.c6);
    arbitrary_cells(cells.c7);
    arbitrary_cells(cells.c8);
    arbitrary_cells(cells.c9);
    arbitrary_cells(cells.c10);
    arbitrary_cells(cells.c11);
    arbitrary_cells(cells.c12);
    arbitrary_cells(cells.c13);
    arbitrary_cells(cells.c14);
}

template <typename Cell, std::size_t Count>
void arbitrary_cells(formal_eskf::verification::ScalarArray<Cell, Count> & cells)
{
    arbitrary_cells(cells.head);
    if constexpr (Count > 1)
    {
        arbitrary_cells(cells.tail);
    }
}

inline void arbitrary_cells(formal_eskf::verification::CovarianceCells<double> & cells) { arbitrary_cells(cells.rows); }

#if FORMAL_ESKF_TEST_NATIVE
// Native witnesses provide a fixed sequence. Symbolic execution obtains a
// fresh arbitrary reply at each producer boundary, without a nested result array.
struct Replies
{
    std::array<Result, 6> results;
    std::array<Covariance, 6> covariance;
    std::array<std::array<Subspace, 6>, 6> subspaces;
    std::array<std::array<Status, 6>, 6> statuses;
};

Replies const * native_replies;

GuardReply guard_reply(unsigned axis) { return {native_replies->results[axis], native_replies->covariance[axis]}; }

IncludeReply include_reply(unsigned axis, unsigned direction)
{
    return {native_replies->subspaces[axis][direction], native_replies->statuses[axis][direction]};
}
#else
extern double nondet_double();
extern bool nondet_bool();
extern std::size_t nondet_size();
extern Status nondet_status();

GuardReply guard_reply(unsigned)
{
    GuardReply reply;
    reply.result.status = nondet_status();
    reply.result.applied = nondet_bool();
    for (unsigned axis = 0; axis < 6; ++axis)
    {
        reply.result.affected[axis] = nondet_bool();
    }
    arbitrary_cells(formal_eskf::linalg::detail::MatrixAccess::storage(reply.covariance).values);
    return reply;
}

IncludeReply include_reply(unsigned, unsigned)
{
    IncludeReply reply;
    reply.status = nondet_status();
    reply.subspace.m_rank = nondet_size();
    arbitrary_cells(formal_eskf::linalg::detail::MatrixAccess::storage(reply.subspace.m_axes).values);
    return reply;
}
#endif

enum class Stage
{
    guard,
    provenance,
    complete
};
Stage expected_stage;
Status expected_status;
unsigned expected_axis, expected_direction;
Result current;
Owner * owner;
Covariance * original;
Matrix const * basis;
std::array<bool, 6> const * unavailable;
Owner expected_owner{{}};
#ifndef FORMAL_ESKF_PROOF_TRANSLATION_WITNESS
#define FORMAL_ESKF_PROOF_TRANSLATION_WITNESS (!FORMAL_ESKF_TEST_NATIVE)
#endif

// Only the passive oracle snapshot is projected. Production storage, arbitrary
// producer replies and all source writes retain their complete 225 coefficients.
// Native controls exercise both this observation and the full-matrix relation.
#if FORMAL_ESKF_PROOF_TRANSLATION_WITNESS
using CovarianceSnapshot = double;

CovarianceSnapshot observe_covariance(Covariance const & value)
{
    return frame_relation::selected_cell(covariance_oracle::cells(value), frame_relation::watched_row,
                                         frame_relation::watched_column);
}

bool matches_covariance(Covariance const & value, CovarianceSnapshot expected)
{
    return frame_relation::same(observe_covariance(value), expected);
}
#else
using CovarianceSnapshot = Covariance;

CovarianceSnapshot observe_covariance(Covariance const & value) { return value; }

bool matches_covariance(Covariance const & value, CovarianceSnapshot const & expected)
{
    return frame_relation::same_matrix(value, expected);
}
#endif
CovarianceSnapshot expected_covariance;
CovarianceSnapshot candidate_covariance;
Subspace position, velocity;
Subspace * staged_position;
Subspace * staged_velocity;

bool same_subspace(Subspace const & a, Subspace const & b)
{
    return a.m_rank == b.m_rank && frame_relation::same_matrix(a.m_axes, b.m_axes);
}

void check_live()
{
    __ESBMC_assert(frame_relation::same_continuity(*owner, expected_owner) &&
                       matches_covariance(*original, expected_covariance),
                   "Translation retains complete previous publications until the next axis is prepared");
}

void next_axis()
{
    ++expected_axis;
    expected_stage = expected_axis == 6 ? Stage::complete : Stage::guard;
}

unsigned next_affected(std::array<bool, 6> const & affected, unsigned begin)
{
    // Constant-index reads avoid repeated symbolic array dispatch in the
    // independent expected-call automaton.
    for (unsigned index = 0; index < 6; ++index)
    {
        if (begin <= index && affected[index])
        {
            return index;
        }
    }
    return begin < 6 ? 6 : begin;
}

void next_direction()
{
    expected_direction = next_affected(current.affected, expected_direction);
    if (expected_direction < 6)
    {
        expected_stage = Stage::provenance;
        return;
    }
    // The oracle advances from supplied replies, never from production scratch.
    // The next callback or final assertion verifies the required publication.
    expected_covariance = candidate_covariance;
    expected_owner.m_state.position = position;
    expected_owner.m_state.velocity = velocity;
    ++expected_owner.m_state.translation_updates;
    next_axis();
}
} // namespace continuity_translation_proof

namespace formal_eskf::runtime
{
template <>
CovarianceGuardResult regularize_translation_covariance<session_proof::Backend>(
    session_proof::Covariance const & covariance, continuity_translation_proof::Matrix const & rotation,
    std::array<bool, 6> const & blocked, std::size_t axis, double limit, session_proof::Covariance & output)
{
    using namespace continuity_translation_proof;
    __ESBMC_assert(expected_stage == Stage::guard && axis == expected_axis && axis < 6 && &covariance == original &&
                       &output != original && &rotation == basis && &blocked == unavailable &&
                       frame_relation::same(limit, axis < 3 ? expected_owner.parameters().position_variance_limit
                                                            : expected_owner.parameters().velocity_variance_limit),
                   "Translation visits each of six original covariance directions once with its own bound");
    check_live();
    auto const reply = guard_reply(expected_axis);
    current = reply.result;
    candidate_covariance = observe_covariance(reply.covariance);
    position = expected_owner.m_state.position;
    velocity = expected_owner.m_state.velocity;
    staged_position = staged_velocity = nullptr;
    expected_direction = 0;
    output = reply.covariance;
    expected_status = current.status;
    if (!succeeded(expected_status))
    {
        expected_stage = Stage::complete;
    }
    else if (!current.applied)
    {
        next_axis();
    }
    else
    {
        next_direction();
    }
    return current;
}

template <> Status continuity_translation_proof::Subspace::include(continuity_translation_proof::Vector direction)
{
    using namespace continuity_translation_proof;
    __ESBMC_assert(expected_stage == Stage::provenance && expected_axis < 6 && expected_direction < 6,
                   "Translation records each affected direction exactly once");
    check_live();
    unsigned const selected = expected_direction;
    unsigned const row = selected % 3;
    auto const expected_input = Vector::from_row_major({(*basis)(row, 0), (*basis)(row, 1), (*basis)(row, 2)});
    bool const is_position = selected < 3;
    auto & staged = is_position ? staged_position : staged_velocity;
    if (staged == nullptr)
    {
        staged = this;
    }
    __ESBMC_assert(
        this == staged && this != &owner->m_state.position && this != &owner->m_state.velocity &&
            (staged_position == nullptr || staged_velocity == nullptr || staged_position != staged_velocity) &&
            same_subspace(*this, is_position ? position : velocity) &&
            frame_relation::same_matrix(direction, expected_input),
        "Translation records affected basis rows in distinct position and velocity scratch owners");
    auto const reply = include_reply(expected_axis, selected);
    *this = reply.subspace;
    if (is_position)
    {
        position = reply.subspace;
    }
    else
    {
        velocity = reply.subspace;
    }
    expected_status = reply.status;
    if (!succeeded(expected_status))
    {
        expected_stage = Stage::complete;
    }
    else
    {
        ++expected_direction;
        next_direction();
    }
    return reply.status;
}
} // namespace formal_eskf::runtime

#if FORMAL_ESKF_PROOF_TRANSLATION_STEP || FORMAL_ESKF_PROOF_TRANSLATION_EXTRACTED
#include "continuity_steps.hpp"
#endif
#if FORMAL_ESKF_PROOF_TRANSLATION_EXTRACTED
namespace continuity_steps
{
Status axis_contract(Owner & owner, Covariance & covariance, Matrix const & basis,
                     std::array<bool, 6> const & unavailable, std::size_t index)
{
    return axis(owner, covariance, basis, unavailable, index);
}
} // namespace continuity_steps
#endif

void verify_translation_next_direction(std::array<bool, 6> affected, unsigned begin)
{
    auto expected = begin;
    while (expected < 6 && !affected[expected])
    {
        ++expected;
    }
    __ESBMC_assert(continuity_translation_proof::next_affected(affected, begin) == expected,
                   "Translation observer selects the first affected direction without changing its domain");
}

void check_continuity_translation_run(continuity_translation_proof::Owner & value,
                                      session_proof::Covariance & covariance,
                                      continuity_translation_proof::Matrix const & rotation,
                                      std::array<bool, 6> const & blocked, unsigned axis = 0)
{
    using namespace continuity_translation_proof;
    owner = &value;
    original = &covariance;
    basis = &rotation;
    unavailable = &blocked;
    auto const original_rotation = rotation;
    auto const original_blocked = blocked;
    expected_owner = value;
    expected_covariance = observe_covariance(covariance);
#if FORMAL_ESKF_PROOF_TRANSLATION_STEP
    expected_axis = axis;
    expected_direction = 0;
    expected_stage = Stage::guard;
    expected_status = Status::success;
    Status const actual = continuity_steps::axis(value, covariance, rotation, blocked, axis);
    bool const completed = expected_axis == axis + 1 && succeeded(expected_status);
    bool const failed = expected_axis == axis && expected_stage == Stage::complete && !succeeded(expected_status);
    __ESBMC_assert(
        (completed || failed) && actual == expected_status,
        "Translation axis stops at its first guard or provenance failure and publishes only a complete axis");
#else
    (void)axis;
    expected_axis = expected_direction = 0;
    bool const admitted = value.state().epoch_us != 0 && value.state().translation_attempt_us != value.state().epoch_us;
    expected_stage = admitted ? Stage::guard : Stage::complete;
    expected_status = admitted ? Status::success : Status::out_of_range;
    if (admitted)
    {
        expected_owner.m_state.translation_attempt_us = value.state().epoch_us;
    }
#if FORMAL_ESKF_PROOF_TRANSLATION_EXTRACTED
    Status const actual = continuity_steps::sweep(value, covariance, rotation, blocked);
#else
    Status const actual = value.translation(covariance, rotation, blocked);
#endif
    __ESBMC_assert(expected_stage == Stage::complete && actual == expected_status,
                   "Translation stops at the first guard or provenance failure within its bounded six-axis sweep");
#endif
    __ESBMC_assert(
        frame_relation::same_continuity(value, expected_owner) && matches_covariance(covariance, expected_covariance),
        "Translation publishes covariance with complete provenance per successful axis and retains earlier axes");
    __ESBMC_assert(frame_relation::same_matrix(rotation, original_rotation) && blocked == original_blocked,
                   "Translation preserves the borrowed frame basis and unavailable-direction mask");
}

#if FORMAL_ESKF_TEST_NATIVE
void check_continuity_translation(continuity_translation_proof::Owner & value, session_proof::Covariance & covariance,
                                  continuity_translation_proof::Matrix const & rotation,
                                  std::array<bool, 6> const & blocked,
                                  continuity_translation_proof::Replies const & outcomes)
{
    continuity_translation_proof::native_replies = &outcomes;
#if FORMAL_ESKF_PROOF_TRANSLATION_STEP
    for (unsigned axis = 0; axis < 6; ++axis)
    {
        auto local = value;
        auto local_covariance = covariance;
        check_continuity_translation_run(local, local_covariance, rotation, blocked, axis);
    }
#else
    check_continuity_translation_run(value, covariance, rotation, blocked);
#endif
}
#else
void verify_continuity_translation_axis(continuity_translation_proof::Owner value, session_proof::Covariance covariance,
                                        continuity_translation_proof::Matrix rotation, std::array<bool, 6> blocked,
                                        unsigned axis, unsigned witness_row, unsigned witness_column)
{
    __ESBMC_assume(axis < 6 && witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
    check_continuity_translation_run(value, covariance, rotation, blocked, axis);
}

int main() { return 0; }
#endif
