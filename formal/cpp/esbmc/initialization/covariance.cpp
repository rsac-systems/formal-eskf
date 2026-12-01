// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace
{
using namespace startup_proof;
using Matrix3 = formal_eskf::linalg::Matrix<Backend, 3, 3>;
Quaternion rotation_input;
Matrix3 rotation_result, left_product, transported;
Matrix3 variance_input;
unsigned rotations, products;

bool same_matrix(Matrix3 const & a, Matrix3 const & b)
{
    bool equal = true;
    for (std::size_t row = 0; row < 3; ++row)
    {
        for (std::size_t column = 0; column < 3; ++column)
        {
            equal &= same(a(row, column), b(row, column));
        }
    }
    return equal;
}
} // namespace

// Exact argument/return composition. Rotation and 3x3 products retain arbitrary
// returns; numerical properties are supplied by their independent producers.
namespace formal_eskf::so3
{
template <> Matrix3 to_rotation_matrix<Backend>(Quaternion const & q)
{
    __ESBMC_assert(rotations++ == 0, "Seed covariance constructs its attitude rotation exactly once");
    rotation_input = q;
    return rotation_result;
}
} // namespace formal_eskf::so3

namespace formal_eskf::linalg
{
template <> template <> Matrix3 Matrix3::operator*<3>(Matrix3 const & other) const
{
    __ESBMC_assert(rotations == 1 && products < 2, "Seed covariance uses two ordered transport products");
    if (products++ == 0)
    {
        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t column = 0; column < 3; ++column)
            {
                __ESBMC_assert(same((*this)(row, column), rotation_result(column, row)),
                               "First covariance transport operand is the transposed rotation");
            }
        }
        __ESBMC_assert(same_matrix(other, variance_input), "First transport uses the supplied local-level uncertainty");
        return left_product;
    }
    __ESBMC_assert(same_matrix(*this, left_product) && same_matrix(other, rotation_result),
                   "Second transport multiplies the complete first result by the original rotation");
    return transported;
}
} // namespace formal_eskf::linalg

void verify_startup_covariance(Startup owner, State candidate, Matrix3 variance, State state, Covariance covariance,
                               Matrix3 rotation, Matrix3 first, Matrix3 second)
{
    Snapshot saved;
    capture(owner, saved);
    auto const candidate_saved = FORMAL_ESKF_PROOF_ALIAS ? state : candidate;
    auto const state_saved = state;
    auto const external_candidate = candidate;
    auto const variance_saved = variance;
    Scalar covariance_saved[225];
    covariance_oracle::flatten(covariance, covariance_saved);
    rotation_result = rotation;
    variance_input = variance;
    left_product = first;
    transported = second;
    rotations = products = 0;

    auto const status = owner.seed_covariance(FORMAL_ESKF_PROOF_ALIAS ? state : candidate, variance, state, covariance);
    Scalar covariance_after[225];
    covariance_oracle::flatten(covariance, covariance_after);
    bool finite = true;
    for (std::size_t row = 0; row < 15; ++row)
    {
        for (std::size_t column = 0; column < 15; ++column)
        {
            Scalar expected{};
            if (row >= 6 && row < 9 && column >= 6 && column < 9)
            {
                expected = second(row - 6, column - 6);
            }
            else if (row == column)
            {
                if (row < 3)
                {
                    expected = saved.m_parameters.position_variance[row];
                }
                else if (row < 6)
                {
                    expected = saved.m_parameters.velocity_variance[row - 3];
                }
                else
                {
                    expected = row < 12 ? saved.m_parameters.accelerometer_bias_variance
                                        : saved.m_parameters.gyroscope_bias_variance;
                }
            }
            finite &= std::isfinite(expected);
            __ESBMC_assert(
                same(covariance_after[row * 15 + column],
                     status == Status::success ? expected : covariance_saved[row * 15 + column]),
                "Seed covariance publishes every required coefficient and zero cross-block, or preserves the prior "
                "output");
        }
    }

    __ESBMC_assert(status == (finite ? Status::success : Status::non_finite_result),
                   "The complete candidate covariance determines publication or non-finite rejection");
    if (finite)
    {
        __ESBMC_assert(same_state(state, candidate_saved), "Successful seed publishes the complete nominal candidate");
    }
    else
    {
        __ESBMC_assert(same_state(state, state_saved), "Failed covariance preparation preserves nominal output");
    }
    __ESBMC_assert(rotations == 1 && products == 2 && same(rotation_input.q0(), candidate_saved.q_nb.q0()) &&
                       same(rotation_input.q1(), candidate_saved.q_nb.q1()) &&
                       same(rotation_input.q2(), candidate_saved.q_nb.q2()) &&
                       same(rotation_input.q3(), candidate_saved.q_nb.q3()),
                   "Seed transport receives the candidate attitude, including the output-alias case");
    __ESBMC_assert(same_state(candidate, external_candidate) && same_matrix(variance, variance_saved),
                   "Seed transport preserves the separate candidate and local-level covariance inputs");
    same_owner(owner, saved);
}
