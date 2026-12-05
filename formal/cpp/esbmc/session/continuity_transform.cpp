// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

namespace continuity_transform_proof
{
using namespace session_proof;
using Subspace = Session::continuity_type::Subspace;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;

struct Reply
{
    Subspace value;
    Status status;
};

Subspace const * owner;
Subspace const * initial;
Matrix const * transform;
std::array<Reply, 3> const * replies;
Subspace expected_scratch;
Subspace * scratch;
unsigned calls;

bool same(Subspace const & a, Subspace const & b)
{
    return a.m_rank == b.m_rank && frame_relation::same_matrix(a.m_axes, b.m_axes);
}
} // namespace continuity_transform_proof

namespace formal_eskf::runtime
{
template <>
Status InsContinuity<session_proof::Backend>::Subspace::include(continuity_transform_proof::Vector direction)
{
    using namespace continuity_transform_proof;
    __ESBMC_assert(calls < initial->m_rank && calls < 3 && this != owner,
                   "Subspace transform inserts each active column into a distinct candidate");
    if (calls == 0)
    {
        scratch = this;
    }
    __ESBMC_assert(this == scratch && same(*owner, *initial) && same(*this, expected_scratch),
                   "Subspace transform retains its complete public owner through all candidate insertions");
    Vector expected;
    for (unsigned row = 0; row < 3; ++row)
    {
        double coefficient = 0.;
        for (unsigned column = 0; column < 3; ++column)
        {
            coefficient += (*continuity_transform_proof::transform)(row, column) * initial->m_axes(column, calls);
        }
        expected(row) = coefficient;
    }
    __ESBMC_assert(frame_relation::same_matrix(direction, expected),
                   "Subspace transform supplies the ordered matrix product of each original basis column");
    auto const & reply = (*replies)[calls++];
    // Overapproximate even a failing producer's scratch writes. The original
    // public owner must remain unchanged until every insertion succeeds.
    *this = reply.value;
    expected_scratch = reply.value;
    return reply.status;
}
} // namespace formal_eskf::runtime

void verify_continuity_subspace_transform(continuity_transform_proof::Subspace value,
                                          continuity_transform_proof::Matrix rotation,
                                          std::array<continuity_transform_proof::Reply, 3> outcomes)
{
    using namespace continuity_transform_proof;
    __ESBMC_assume(value.m_rank <= 3);
    auto const before = value;
    auto const input = rotation;
    owner = &value;
    initial = &before;
    transform = &rotation;
    replies = &outcomes;
    scratch = nullptr;
    calls = 0;
    expected_scratch = {};
    bool finite = true;
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            finite &= std::isfinite(rotation(row, column));
        }
    }
    unsigned expected_calls = 0;
    Status wanted = finite ? Status::success : Status::non_finite_input;
    Subspace candidate;
    while (wanted == Status::success && expected_calls < before.m_rank)
    {
        auto const & response = outcomes[expected_calls++];
        candidate = response.value;
        wanted = response.status;
    }

    Status const actual = value.transform(rotation);

    __ESBMC_assert(actual == wanted && calls == expected_calls &&
                       same(value, wanted == Status::success ? candidate : before),
                   "Subspace transformation commits all successful insertions or preserves the complete old owner");
    __ESBMC_assert(frame_relation::same_matrix(rotation, input),
                   "Subspace transformation preserves every borrowed matrix coefficient");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
