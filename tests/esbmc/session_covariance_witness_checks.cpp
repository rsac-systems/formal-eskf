// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/covariance_witness.cpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible covariance witness"); }

float nondet_float() { std::abort(); }

int main(int argc, char ** argv)
{
    using session_proof::Covariance;
    Covariance a, b;
    if (argc > 1)
    {
        if (std::strcmp(argv[1], "missing") == 0)
        {
            (void)frame_relation::same_matrix(a, b);
        }
        else if (std::strcmp(argv[1], "repeated") == 0)
        {
            frame_relation::select_covariance(0, 0);
            frame_relation::select_covariance(0, 0);
        }
        else
        {
            frame_relation::select_covariance(15, 0);
        }
        return 1;
    }

    // Distinct coefficients make any missing, transposed or duplicated selector visible.
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            a(row, column) = b(row, column) = 1 + row * 15 + column;
        }
    }
    double const values[]{0., -0., 1., -1., NAN, INFINITY, -INFINITY, std::numeric_limits<double>::denorm_min()};
    unsigned count = 0;
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            auto const before = a(row, column);
            __ESBMC_assert(frame_relation::selected_cell(covariance_oracle::cells(a), row, column) == before,
                           "Covariance selector retains every row and column");
            for (double x : values)
            {
                for (double y : values)
                {
                    a(row, column) = x;
                    b(row, column) = y;
                    frame_relation::witness_ready = false;
                    verify_session_covariance_witness(a, b, row, column);
                    __ESBMC_assert(bool(frame_relation::same_matrix(a, b)) == contract_proof::same(x, y),
                                   "Covariance witness distinguishes signs, finite values and NaN classification");
                    ++count;
                }
            }
            a(row, column) = b(row, column) = before;
        }
    }
    std::printf("Covariance witness native cases: %u\n", count);
}
