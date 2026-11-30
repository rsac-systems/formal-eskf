// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

// Full IEEE inputs; no finite/success premise and no substituted arithmetic.
void verify_output_rate_operations(output_proof::Vector left, output_proof::Vector right)
{
    using namespace output_proof;
    auto const before_left = left;
    auto const before_right = right;
    auto const sum = left + right;
    auto const difference = left - right;
    for (std::size_t i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(sum(i), before_left(i) + before_right(i)),
                       "Output rate producer uses IEEE coefficient addition");
        __ESBMC_assert(same(difference(i), before_left(i) - before_right(i)),
                       "Output rate producer uses IEEE coefficient subtraction");
        __ESBMC_assert(same(left(i), before_left(i)) && same(right(i), before_right(i)),
                       "Output rate producers preserve both inputs");
    }
}
