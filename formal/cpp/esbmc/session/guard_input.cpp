// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

void verify_continuity_guard_input(session_proof::Covariance covariance)
{
    using namespace session_proof;
    auto const before = covariance;
    bool finite = true;
    bool symmetric = true;
    bool nonnegative_diagonal = true;
    for (unsigned row = 0; row < 15; ++row)
    {
        nonnegative_diagonal &= !(covariance(row, row) < 0.);
        for (unsigned column = 0; column < 15; ++column)
        {
            finite &= std::isfinite(covariance(row, column));
            double const difference = std::abs(covariance(row, column) - covariance(column, row));
            symmetric &= std::isfinite(difference) && difference <= 0.;
        }
    }
    Status const expected = !finite                             ? Status::non_finite_input
                            : symmetric && nonnegative_diagonal ? Status::success
                                                                : Status::domain_error;

    Status const actual = formal_eskf::runtime::detail::guard_covariance_input(covariance);

    __ESBMC_assert(actual == expected,
                   "Covariance guard admission prioritizes nonfinite input over symmetry and diagonal errors");
    __ESBMC_assert(frame_relation::same_matrix(covariance, before),
                   "Covariance guard admission preserves every input coefficient");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
