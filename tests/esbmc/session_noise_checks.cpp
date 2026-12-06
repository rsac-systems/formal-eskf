// SPDX-License-Identifier: BSD-3-Clause

#define main session_noise_unused_main
#include "../../formal/cpp/esbmc/process_noise.cpp"
#undef main

#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible noise witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace noise_proof;
    InsCovariance prior;
    for (unsigned row = 0; row < 12; ++row)
    {
        for (unsigned column = 0; column < 12; ++column)
        {
            prior(row, column) = Scalar(12 * row + column + 1);
        }
    }
    prior(7, 8) = -Scalar{0};
    prior(9, 1) = std::numeric_limits<Scalar>::quiet_NaN();

#if !FORMAL_ESKF_PROOF_STORAGE_CONTRACT
    for (unsigned row = 0; row < 12; ++row)
    {
        for (unsigned column = 0; column < 12; ++column)
        {
            verify_ins_storage(InsCovariance{}, prior, row, column);
        }
    }
#endif

    Scalar const nan = std::numeric_limits<Scalar>::quiet_NaN();
    Scalar const inf = std::numeric_limits<Scalar>::infinity();
    for (unsigned block = 0; block < 4; ++block)
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            for (Scalar variance :
                 {Scalar{0}, -Scalar{0}, Scalar{0.25}, Scalar{-1}, nan, inf, std::numeric_limits<Scalar>::max()})
            {
                InsNoise noise;
                Vector3 * groups[] = {&noise.specific_force_variance, &noise.angular_rate_variance,
                                      &noise.accelerometer_bias_random_walk_variance_density,
                                      &noise.gyroscope_bias_random_walk_variance_density};
                (*groups[block])(axis) = variance;
                for (Scalar dt :
                     {Scalar{0.125}, Scalar{2}, Scalar{0}, Scalar{-1}, nan, inf, std::numeric_limits<Scalar>::max()})
                {
                    verify_ins_process_noise(noise, dt, prior);
                }
            }
        }
    }
    return 0;
}
