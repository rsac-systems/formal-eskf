// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/tilt.cpp"
#include <bit>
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible tilt witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace tilt_proof;
    verify_tilt_initialization();
    Quaternion const q = std::bit_cast<Quaternion>(std::array<double, 4>{0.5, -0.5, 0.5, 0.5});
    Matrix const P = Matrix::from_row_major({1, 2, 3, 4, 5, 6, 7, 8, 9});
    Matrix const rotation = Matrix::from_row_major({2, 3, 5, 7, 11, 13, 17, 19, 23});
    Matrix const middle = Matrix::from_row_major({29, 31, 37, 41, 43, 47, 53, 59, 61});
    Matrix const small = Matrix::from_row_major({0.0001, 0.01, 0.02, 0.03, 0.0002, 0.04, 0.05, 0.06, 9});
    double const limit_squared = Alignment::tilt_limit * Alignment::tilt_limit;

    auto run = [&](Quaternion attitude, Matrix covariance, Matrix world)
    {
        for (bool aligned : {false, true})
        {
            for (double variance : {17., -0., std::numeric_limits<double>::quiet_NaN()})
            {
                Alignment owner;
                owner.m_aligned = aligned;
                owner.m_variance = variance;
                check_tilt_alignment(owner, attitude, covariance, rotation, middle, world);
            }
        }
    };
    run(q, P, small);

    // The strict threshold, high variance, signed zero, failure and ignored Down
    // diagonal must all remain reachable independently of the previous latch.
    for (double value :
         {0., -0., limit_squared, std::nextafter(limit_squared, 0.), 1., -1., std::numeric_limits<double>::max()})
    {
        Matrix world = small;
        world(0, 0) = value;
        world(1, 1) = 0;
        run(q, P, world);
        world(0, 0) = 0;
        world(1, 1) = value;
        run(q, P, world);
    }
    Matrix world = small;
    world(0, 0) = world(1, 1) = std::numeric_limits<double>::max();
    run(q, P, world);
    world = small;
    world(2, 2) = -1;
    run(q, P, world);

    for (double invalid : {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        for (unsigned cell = 0; cell < 9; ++cell)
        {
            Matrix covariance = P;
            covariance(cell / 3, cell % 3) = invalid;
            run(q, covariance, small);
            world = small;
            world(cell / 3, cell % 3) = invalid;
            run(q, P, world);
        }
        for (unsigned axis = 0; axis < 4; ++axis)
        {
            auto coefficients = std::bit_cast<std::array<double, 4>>(q);
            coefficients[axis] = invalid;
            run(std::bit_cast<Quaternion>(coefficients), P, small);
        }
    }
    std::puts("Session tilt native witnesses: pass");
}
