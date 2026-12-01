// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/input_rates.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible mean-rate witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using session_proof::Scalar;
    Scalar const values[] = {0.,
                             -0.,
                             1.,
                             -3.,
                             std::numeric_limits<Scalar>::denorm_min(),
                             std::numeric_limits<Scalar>::max(),
                             std::numeric_limits<Scalar>::infinity(),
                             std::numeric_limits<Scalar>::quiet_NaN()};
    std::uint32_t const periods[] = {0, 1, 3800, 4200, std::numeric_limits<std::uint32_t>::max()};
    for (auto angular : periods)
    {
        for (auto force : periods)
        {
            for (unsigned value = 0; value < 8; ++value)
            {
                session_proof::Input input;
                input.source = {11, 22, 3, 4};
                input.time_us = 12345;
                input.angular_period_us = angular;
                input.acceleration_period_us = force;
                input.accelerometer_clipping = 3;
                input.gyroscope_clipping = 5;
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    input.delta_angle_b(axis) = values[(value + axis) % 8];
                    input.delta_velocity_b(axis) = values[(value + 2 * axis + 1) % 8];
                }
                verify_session_mean_rates(input);
            }
        }
    }
}
