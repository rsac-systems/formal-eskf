// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include "boundary.hpp"

namespace output_rebase_proof
{
using namespace output_boundary;
using Matrix = formal_eskf::linalg::Matrix<Backend, 3, 3>;

inline bool same_quaternion(Quaternion const & a, Quaternion const & b)
{
    bool result = same(a.q0(), b.q0());
    result &= same(a.q1(), b.q1());
    result &= same(a.q2(), b.q2());
    result &= same(a.q3(), b.q3());
    return result;
}

template <typename M> bool same_matrix(M const & a, M const & b)
{
    bool result = true;
    for (unsigned row = 0; row < M::row_count; ++row)
    {
        for (unsigned column = 0; column < M::column_count; ++column)
        {
            result = same(a(row, column), b(row, column)) & result;
        }
    }
    return result;
}

inline Scalar dot(Matrix const & axes, unsigned row, Vector const & vector)
{
    Scalar value{0};
    for (unsigned column = 0; column < 3; ++column)
    {
        value += axes(row, column) * vector(column);
    }
    return value;
}

inline void expect_rebase_current(Sample const & sample)
{
    rebase_integers[0] = sample.time_us;
    rebase_integers[1] = sample.start_time_us;
    rebase_integers[2] = sample.angular_period_us;
    auto const q = sample.q_nb.coefficients();
    for (unsigned i = 0; i < 4; ++i)
    {
        rebase_values[i] = q(i);
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        rebase_values[4 + i] = sample.v_n(i);
        rebase_values[7 + i] = sample.p_n(i);
    }
}

inline void expect_staged(std::size_t slot, Sample const & sample)
{
    staged_integers[slot][0] = sample.time_us;
    staged_integers[slot][1] = sample.start_time_us;
    staged_integers[slot][2] = sample.angular_period_us;
    auto const q = sample.q_nb.coefficients();
    for (unsigned i = 0; i < 4; ++i)
    {
        staged_values[slot][i] = q(i);
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        staged_values[slot][4 + i] = sample.v_n(i);
        staged_values[slot][7 + i] = sample.p_n(i);
    }
}
} // namespace output_rebase_proof
