// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "frame_relation.hpp"

void verify_session_covariance_witness(session_proof::Covariance a, session_proof::Covariance b, unsigned row,
                                       unsigned column)
{
    __ESBMC_assume(row < 15 && column < 15);
    frame_relation::select_covariance(row, column);
    auto const observed = frame_relation::same_matrix(a, b);
    // Enumerate constant access coordinates instead of a symbolic aggregate address.
    // The independently selected row/column still ranges over every coefficient.
    for (unsigned r = 0; r < 15; ++r)
    {
        for (unsigned c = 0; c < 15; ++c)
        {
            if (row == r && column == c)
            {
                __ESBMC_assert(
                    observed == frame_relation::same(a(r, c), b(r, c)),
                    "The independent witness compares the exact selected coefficient over the complete matrix");
            }
        }
    }
}

namespace covariance_witness_proof
{
using frame_relation::selected_column;
using Cells = formal_eskf::verification::CovarianceRow<formal_eskf::verification::CovarianceRow<double>>;

double old_selection(Cells const & rows, unsigned row, unsigned column)
{
    return row == 0    ? selected_column(rows.c0, column)
           : row == 1  ? selected_column(rows.c1, column)
           : row == 2  ? selected_column(rows.c2, column)
           : row == 3  ? selected_column(rows.c3, column)
           : row == 4  ? selected_column(rows.c4, column)
           : row == 5  ? selected_column(rows.c5, column)
           : row == 6  ? selected_column(rows.c6, column)
           : row == 7  ? selected_column(rows.c7, column)
           : row == 8  ? selected_column(rows.c8, column)
           : row == 9  ? selected_column(rows.c9, column)
           : row == 10 ? selected_column(rows.c10, column)
           : row == 11 ? selected_column(rows.c11, column)
           : row == 12 ? selected_column(rows.c12, column)
           : row == 13 ? selected_column(rows.c13, column)
                       : selected_column(rows.c14, column);
}
} // namespace covariance_witness_proof

void verify_covariance_witness(covariance_witness_proof::Cells cells, unsigned row, unsigned column)
{
    __ESBMC_assume(row < 15 && column < 15);
    __ESBMC_assert(frame_relation::same(frame_relation::selected_cell(cells, row, column),
                                        covariance_witness_proof::old_selection(cells, row, column)),
                   "Selected-row witness preserves every arbitrary IEEE coefficient in the complete domain");
}
