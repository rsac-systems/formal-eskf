// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

namespace continuity_subspace_proof
{
using namespace session_proof;
using Subspace = Session::continuity_type::Subspace;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
Vector const * expected_norm_input;
double norm_result;
unsigned norm_calls;
bool norm_expected;

bool same_coefficient(double left, double right)
{
    return (std::isnan(left) && std::isnan(right)) ||
           (left == right && (left != 0. || bool(std::signbit(left)) == bool(std::signbit(right))));
}

bool same(Subspace const & a, Subspace const & b)
{
    return a.m_rank == b.m_rank && frame_relation::same_matrix(a.m_axes, b.m_axes);
}

// Ordered scalar oracle; do not obtain a projection from Subspace::affected,
// linalg::dot or a second invocation of the operation being checked.
double projection(Matrix const & axes, unsigned column, Vector const & direction)
{
    double result = 0.;
    for (unsigned row = 0; row < 3; ++row)
    {
        result += axes(row, column) * direction(row);
    }
    return result;
}
} // namespace continuity_subspace_proof

namespace formal_eskf::linalg
{
// The matching norm producer executes the complete backend reduction and scalar
// dispatch. This boundary checks the caller's complete transformed input first.
template <> double norm<session_proof::Backend, 3>(continuity_subspace_proof::Vector const & value)
{
    using namespace continuity_subspace_proof;
    __ESBMC_assert(norm_expected && norm_calls++ == 0,
                   "Subspace insertion requests one norm after both ordered orthogonalization passes");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same_coefficient(value(axis), (*expected_norm_input)(axis)),
                       "Subspace insertion requests one norm of every final coefficient after both passes");
    }
    return norm_result;
}
} // namespace formal_eskf::linalg

void verify_continuity_subspace_relation(double left, double right)
{
    __ESBMC_assert(continuity_subspace_proof::same_coefficient(left, right) == bool(frame_relation::same(left, right)),
                   "Subspace scalar relation preserves signed zero and exactly the original NaN classification");
}

void verify_continuity_subspace_affected(continuity_subspace_proof::Subspace owner,
                                         continuity_subspace_proof::Vector direction)
{
    using namespace continuity_subspace_proof;
    __ESBMC_assume(owner.m_rank <= 3);
    auto const before = owner;
    auto const input = direction;
    bool expected = owner.m_rank == 3;
    for (unsigned column = 0; column < owner.m_rank; ++column)
    {
        expected |= std::abs(projection(owner.m_axes, column, direction)) > Subspace::resolution;
    }

    bool const actual = owner.affected(direction);

    __ESBMC_assert(actual == expected && same(owner, before) && frame_relation::same_matrix(direction, input),
                   "Subspace intersection uses every active direction, strict resolution and the full-rank shortcut");
    __ESBMC_assert(owner.empty() == (owner.m_rank == 0), "Only zero rank reports an empty subspace");
}

void verify_continuity_subspace_include(continuity_subspace_proof::Subspace owner,
                                        continuity_subspace_proof::Vector direction, double root)
{
    using namespace continuity_subspace_proof;
    __ESBMC_assume(owner.m_rank <= 3);
#ifdef FORMAL_ESKF_PROOF_SUBSPACE_RANK
    static_assert(FORMAL_ESKF_PROOF_SUBSPACE_RANK >= 0 && FORMAL_ESKF_PROOF_SUBSPACE_RANK <= 3);
    // Four mandatory ranks cover the complete admitted owner domain. All basis
    // entries, direction coefficients and root outcomes remain arbitrary.
    owner.m_rank = FORMAL_ESKF_PROOF_SUBSPACE_RANK;
#endif
    auto expected = owner;
    auto const input = direction;
    bool const finite = std::isfinite(direction(0)) && std::isfinite(direction(1)) && std::isfinite(direction(2));
    bool const calculate = finite && owner.m_rank < 3;
    Status wanted = finite ? Status::success : Status::non_finite_input;
    auto orthogonalized = input;
    // This pure oracle is evaluated independently of source admission. Its
    // values are used only when the source is allowed to request the norm.
    // The contract preserves the original two ordered orthogonalization
    // passes. It makes no floating-point orthonormality/error-bound claim.
    for (unsigned pass = 0; pass < 2; ++pass)
    {
        for (unsigned column = 0; column < owner.m_rank; ++column)
        {
            double const coefficient = projection(owner.m_axes, column, orthogonalized);
            for (unsigned row = 0; row < 3; ++row)
            {
                orthogonalized(row) -= coefficient * owner.m_axes(row, column);
            }
        }
    }
    if (calculate)
    {
        if (!std::isfinite(root))
        {
            wanted = Status::non_finite_result;
        }
        else if (root > Subspace::resolution)
        {
            for (unsigned row = 0; row < 3; ++row)
            {
                expected.m_axes(row, owner.m_rank) = orthogonalized(row) / root;
            }
            ++expected.m_rank;
            if (expected.m_rank == 3)
            {
                for (unsigned row = 0; row < 3; ++row)
                {
                    for (unsigned column = 0; column < 3; ++column)
                    {
                        expected.m_axes(row, column) = row == column ? 1. : 0.;
                    }
                }
            }
        }
    }
    expected_norm_input = &orthogonalized;
    norm_result = root;
    norm_calls = 0;
    norm_expected = calculate;

    Status const actual = owner.include(input);

    __ESBMC_assert(
        actual == wanted && same(owner, expected) && owner.m_rank <= 3,
        "Subspace insertion preserves failed or unresolved directions and publishes only its selected column");
    __ESBMC_assert(norm_calls == unsigned(calculate),
                   "Subspace insertion requests one norm after both ordered orthogonalization passes");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
