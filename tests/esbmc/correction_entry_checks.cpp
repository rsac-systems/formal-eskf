// SPDX-License-Identifier: BSD-3-Clause

#define main correction_matrix_unused_main
#include "../../formal/cpp/esbmc/correction_matrix.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible matrix-entry witness"); }

float nondet_float() { std::abort(); }

int main()
{
    static_assert(rows == 15 && inner == 15 && (columns == 1 || columns == 2 || columns == 3 || columns == 15));
    Left left;
    Right right;
    for (std::size_t row = 0; row < rows; ++row)
    {
        for (std::size_t column = 0; column < inner; ++column)
        {
            left(row, column) = static_cast<Scalar>(100 * row + column) + Scalar{0.25};
        }
    }
    for (std::size_t row = 0; row < inner; ++row)
    {
        for (std::size_t column = 0; column < columns; ++column)
        {
            right(row, column) = -static_cast<Scalar>(100 * column + row) - Scalar{0.5};
        }
    }

    for (std::size_t row = 0; row < rows; ++row)
    {
        for (std::size_t column = 0; column < columns; ++column)
        {
            verify_correction_entry(left, right, row, column, Scalar{7});
        }
    }
}
