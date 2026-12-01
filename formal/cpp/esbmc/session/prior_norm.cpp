// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

void check_session_prior_norm(startup_proof::Quaternion const & q)
{
    auto input = q.coefficients();
    auto const before = input;
    auto const actual = formal_eskf::linalg::squared_norm(input);
    session_proof::Scalar expected = 0;
    expected += q.q0() * q.q0();
    expected += q.q1() * q.q1();
    expected += q.q2() * q.q2();
    expected += q.q3() * q.q3();
    __ESBMC_assert(session_proof::same(actual, expected),
                   "Prior norm producer uses all four scalar-first coefficients in the backend evaluation order");
    for (unsigned axis = 0; axis < 4; ++axis)
    {
        __ESBMC_assert(session_proof::same(input(axis), before(axis)),
                       "Prior norm producer preserves every input coefficient");
    }
}

void verify_session_prior_norm(startup_proof::Quaternion q) { check_session_prior_norm(q); }
