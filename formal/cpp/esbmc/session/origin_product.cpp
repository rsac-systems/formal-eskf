// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"
#include "frame_relation.hpp"

void verify_origin_product(session_proof::Session::matrix3_type matrix, session_proof::Session::vector3_type input)
{
    auto const original_matrix = matrix;
    auto const original_input = input;
    auto const actual = matrix * input;
    for (unsigned row = 0; row < 3; ++row)
    {
        double expected = 0.;
        expected += original_matrix(row, 0) * original_input(0);
        expected += original_matrix(row, 1) * original_input(1);
        expected += original_matrix(row, 2) * original_input(2);
        __ESBMC_assert(frame_relation::same(actual(row), expected),
                       "Origin matrix action preserves all ordered IEEE coefficients");
    }
    __ESBMC_assert(frame_relation::same_matrix(matrix, original_matrix) &&
                       frame_relation::same_matrix(input, original_input),
                   "Origin matrix action retains both borrowed inputs");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
