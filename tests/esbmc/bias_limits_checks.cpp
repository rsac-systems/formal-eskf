// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/imu_policies.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible bias limit witness"); }

float nondet_float() { std::abort(); }

int main()
{
    Scalar const values[]{Scalar{0},
                          -Scalar{0},
                          Scalar{-1},
                          Scalar{1},
                          Scalar{2},
                          std::numeric_limits<Scalar>::denorm_min(),
                          std::numeric_limits<Scalar>::max(),
                          Scalar{INFINITY},
                          Scalar{-INFINITY},
                          Scalar{NAN}};
    State state;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        state.p_n(axis) = axis == 0 ? Scalar{NAN} : -Scalar{0};
        state.v_n(axis) = axis == 1 ? Scalar{INFINITY} : Scalar{-3};
        state.b_a(axis) = Scalar{0.5};
        state.b_g(axis) = Scalar{-0.5};
    }

    unsigned cases = 0;
    for (auto value : values)
    {
        for (auto limit : values)
        {
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                auto input = state;
                input.b_a(axis) = value;
                input.b_g(axis) = -value;
                verify_bias_limits(input, {limit, Scalar{1}});
                verify_bias_limits(input, {Scalar{1}, limit});
                cases += 2;
            }
        }
    }
    std::printf("Bias limit producer witnesses: %u\n", cases);
}
