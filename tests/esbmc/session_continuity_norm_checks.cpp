// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_norm.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Feasible norm witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using Vector = session_proof::Session::vector3_type;
    double const values[]{
        0.,       -0.,       1., -2., std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max(),
        INFINITY, -INFINITY, NAN};
    unsigned cases = 0;
    for (double first : values)
    {
        for (double second : values)
        {
            for (double root : values)
            {
                verify_continuity_norm(Vector::from_row_major({first, second, -0.}), root);
                verify_continuity_norm(Vector::from_row_major({-0., first, second}), root);
                ++cases;
            }
        }
    }
    std::printf("Continuity norm witnesses: %u\n", 2 * cases);
}
