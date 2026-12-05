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
