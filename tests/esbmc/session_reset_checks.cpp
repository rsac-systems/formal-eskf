// SPDX-License-Identifier: BSD-3-Clause

#define main session_reset_unused_main
#include "../../formal/cpp/esbmc/reset.cpp"
#undef main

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible reset witness"); }

float nondet_float() { std::abort(); }

int main()
{
    Error error;
    Matrix covariance, output, product, finished;
    Matrix3 jacobian;
    for (std::size_t row = 0; row < 15; ++row)
    {
        for (std::size_t column = 0; column < 15; ++column)
        {
            Scalar const index = Scalar(15 * row + column);
            covariance(row, column) = index + 1;
            output(row, column) = index + 301;
            product(row, column) = index + 601;
            finished(row, column) = index + 901;
        }
    }
    covariance(0, 0) = -Scalar{0};
    finished(14, 14) = std::numeric_limits<Scalar>::quiet_NaN();
    for (unsigned first = 0; first < 9; ++first)
    {
        for (unsigned second = 0; second < 9; ++second)
        {
            for (bool finite : {false, true})
            {
                verify_reset(error, covariance, output, jacobian, static_cast<Status>(first), product, finished,
                             static_cast<Status>(second), finite);
            }
        }
    }
    error.delta_theta_b(2) = std::numeric_limits<Scalar>::quiet_NaN();
    verify_reset(error, covariance, output, jacobian, Status::success, product, finished, Status::success, true);
}
