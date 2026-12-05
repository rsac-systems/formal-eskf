// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/covariance_witness.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Feasible covariance observer"); }

float nondet_float() { std::abort(); }

int main()
{
    session_proof::Covariance value;
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            value(row, column) = double(15 * row + column + 1);
        }
    }

    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            double const original = value(row, column);
            for (double special : {original, 0., -0., static_cast<double>(INFINITY), static_cast<double>(NAN)})
            {
                value(row, column) = special;
                auto const & cells = covariance_oracle::cells(value);
                verify_covariance_witness(cells, row, column);
                __ESBMC_assert(frame_relation::same(frame_relation::selected_cell(cells, row, column), special),
                               "Covariance observer reads each distinct physical coefficient");
            }
            value(row, column) = original;
        }
    }
    std::puts("Covariance observer controls: 225 coordinates, distinct values and IEEE boundaries");
}
