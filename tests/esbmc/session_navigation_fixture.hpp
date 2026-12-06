// SPDX-License-Identifier: BSD-3-Clause
#pragma once

namespace navigation_fixture
{
using namespace geographic_frame_proof;

template <typename Matrix> void fill(Matrix & matrix, double base)
{
    for (unsigned row = 0; row < Matrix::row_count; ++row)
    {
        for (unsigned column = 0; column < Matrix::column_count; ++column)
        {
            matrix(row, column) = base + 3. * row - .25 * column;
        }
    }
}

Ned ned(double base, bool initialized)
{
    Ned value;
    value.m_initialized = initialized;
    fill(value.m_origin_e, base);
    fill(value.m_C_ne, base + 10.);
    return value;
}

Frame frame(double base)
{
    Frame value;
    value.m_working = ned(base, true);
    value.m_reference = ned(base + 100., true);
    fill(value.m_to_reference.rotation, base + 200.);
    fill(value.m_to_reference.translation, base + 300.);
    fill(value.m_next_reference.rotation, base + 400.);
    fill(value.m_next_reference.translation, base + 500.);
    auto & candidate = value.m_candidate;
    candidate.frame = ned(base + 600., true);
    fill(candidate.transform.rotation, base + 700.);
    fill(candidate.transform.translation, base + 800.);
    startup_proof::Math::sqrt = {1., 1., 0., 0., 0};
    using Quaternion = Session::quaternion_type;
    __ESBMC_assert(Quaternion::from_coefficients(.5, .5, -.5, .5, 1e-9, candidate.rotation) == Status::success &&
                       Quaternion::from_coefficients(0., 0., 1., 0., 1e-9, candidate.state.q_nb) == Status::success,
                   "Navigation fixture constructs distinct valid rotations through the public interface");
    fill(candidate.state.p_n, base + 1100.);
    fill(candidate.state.v_n, base + 1200.);
    fill(candidate.state.b_a, base + 1300.);
    fill(candidate.state.b_g, base + 1400.);
    fill(candidate.covariance, base + 1500.);
    value.m_generation = 19;
    value.m_prepared = true;
    return value;
}

} // namespace navigation_fixture

#if FORMAL_ESKF_TEST_NATIVE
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible navigation witness"); }

float nondet_float() { std::abort(); }
#endif
