// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/origin_product.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Invalid origin matrix fixture"); }

float nondet_float() { std::abort(); }

int main()
{
    double const values[] = {0.,
                             -0.,
                             1.,
                             -2.,
                             INFINITY,
                             -INFINITY,
                             NAN,
                             std::numeric_limits<double>::max(),
                             std::numeric_limits<double>::denorm_min()};
    unsigned cases = 0;
    for (auto x : values)
    {
        for (auto y : values)
        {
            auto const matrix =
                session_proof::Session::matrix3_type::from_row_major({x, 2., -3., 4., x, 6., -7., 8., x});
            auto const input = session_proof::Session::vector3_type::from_row_major({y, -2., 3.});
            verify_origin_product(matrix, input);
            ++cases;
        }
    }
    std::printf("Origin matrix product witnesses: %u\n", cases);
}
