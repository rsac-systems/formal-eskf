// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/guard_input.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Feasible guard-input fixture"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace session_proof;
    double const values[]{
        0.,       -0.,       1., -1., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max(),
        INFINITY, -INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            for (double value : values)
            {
                auto asymmetric = Covariance::identity();
                asymmetric(row, column) = value;
                verify_continuity_guard_input(asymmetric);

                auto symmetric = asymmetric;
                symmetric(column, row) = value;
                verify_continuity_guard_input(symmetric);
                cases += 2;
            }
        }
    }
    auto mixed = Covariance::identity();
    mixed(0, 0) = -1.;
    mixed(2, 3) = 0.5;
    mixed(14, 14) = NAN;
    verify_continuity_guard_input(mixed);
    std::printf("Guard-input witnesses: %u\n", cases + 1);
}
