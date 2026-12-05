// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "frame_relation.hpp"

void verify_continuity_norm(session_proof::Session::vector3_type input, double root)
{
    using namespace session_proof;
    auto const before = input;
    double expected = 0.;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        expected += input(axis) * input(axis);
    }
    startup_proof::Math::sqrt = {root, 0., 0., 0., 0};

    double const actual = formal_eskf::linalg::norm(input);

    auto const & calls = startup_proof::Math::sqrt;
    __ESBMC_assert(calls.calls == 1 && frame_relation::same(calls.argument0, expected),
                   "Continuity norm dispatches the complete ordered three-coefficient squared norm");
    __ESBMC_assert(frame_relation::same(actual, root) && frame_relation::same_matrix(input, before),
                   "Continuity norm returns the supplied scalar result and preserves every input coefficient");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
