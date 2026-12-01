// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using namespace startup_proof;

void verify_startup_scale(Vector input, Scalar weight)
{
    auto const saved = input;
    auto const result = input * weight;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(result(axis), saved(axis) * weight) && same(input(axis), saved(axis)),
                       "Startup scale producer computes every ordered coefficient product and preserves input");
    }
}

void verify_startup_add(Vector a, Vector b)
{
    auto const saved_a = a;
    auto const saved_b = b;
    auto const result = a + b;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(result(axis), saved_a(axis) + saved_b(axis)) && same(a(axis), saved_a(axis)) &&
                           same(b(axis), saved_b(axis)),
                       "Startup addition producer computes every ordered coefficient sum and preserves both inputs");
    }
}

void verify_startup_norm(Vector input, Scalar root)
{
    Scalar saved[3];
    covariance_oracle::flatten(input, saved);
    Math::sqrt = {root, Scalar{0}, Scalar{0}, Scalar{0}, 0};
    Scalar squared{};
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        squared += saved[axis] * saved[axis];
    }

    auto const result = formal_eskf::linalg::norm(input);
    __ESBMC_assert(Math::sqrt.calls == 1 && same(Math::sqrt.argument0, squared) && same(result, root),
                   "Startup norm forwards its ordered sum of squares to one scalar root and returns it unchanged");
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(input(axis), saved[axis]), "Startup norm preserves every input coefficient");
    }
}

using Matrix3 = formal_eskf::linalg::Matrix<Backend, 3, 3>;

void verify_startup_product(Matrix3 a, Matrix3 b)
{
    Scalar left[9], right[9], result[9];
    covariance_oracle::flatten(a, left);
    covariance_oracle::flatten(b, right);
    auto const actual = a * b;
    covariance_oracle::flatten(actual, result);
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            Scalar expected{};
            for (unsigned inner = 0; inner < 3; ++inner)
            {
                expected += left[3 * row + inner] * right[3 * inner + column];
            }
            __ESBMC_assert(same(result[3 * row + column], expected),
                           "Startup transport product uses every ordered row/column coefficient");
            __ESBMC_assert(same(a(row, column), left[3 * row + column]) &&
                               same(b(row, column), right[3 * row + column]),
                           "Startup transport products preserve both complete operands");
        }
    }
}

void verify_startup_rotation(Quaternion q)
{
    Scalar const a = q.q0(), b = q.q1(), c = q.q2(), d = q.q3();
    // Sola (115), with the production IEEE evaluation order; all inputs remain
    // arbitrary, so these coefficient/frame checks do not assert orthogonality.
    Scalar expected[9] = {a * a + b * b - c * c - d * d, Scalar{2} * (b * c - a * d),   Scalar{2} * (b * d + a * c),
                          Scalar{2} * (b * c + a * d),   a * a - b * b + c * c - d * d, Scalar{2} * (c * d - a * b),
                          Scalar{2} * (b * d - a * c),   Scalar{2} * (c * d + a * b),   a * a - b * b - c * c + d * d};
    Scalar result[9];
    covariance_oracle::flatten(formal_eskf::so3::to_rotation_matrix(q), result);
    for (unsigned i = 0; i < 9; ++i)
    {
        __ESBMC_assert(same(result[i], expected[i]), "Startup rotation follows the scalar-first coefficient equations");
    }
    __ESBMC_assert(same(q.q0(), a) && same(q.q1(), b) && same(q.q2(), c) && same(q.q3(), d),
                   "Startup covariance rotation preserves its quaternion input");
}
