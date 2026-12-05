// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_subspace.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible subspace witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace continuity_subspace_proof;
    double const values[]{0.,
                          -0.,
                          Subspace::resolution,
                          -Subspace::resolution,
                          0.5,
                          -2.,
                          std::numeric_limits<double>::denorm_min(),
                          std::numeric_limits<double>::max(),
                          INFINITY,
                          -INFINITY,
                          NAN};
    for (double left : values)
    {
        for (double right : values)
        {
            verify_continuity_subspace_relation(left, right);
        }
    }
    unsigned cases = 0;
    for (unsigned rank = 0; rank <= 3; ++rank)
    {
#ifdef FORMAL_ESKF_PROOF_SUBSPACE_RANK
        if (rank != FORMAL_ESKF_PROOF_SUBSPACE_RANK)
        {
            continue;
        }
#endif
        Subspace initial;
        initial.m_rank = rank;
        initial.m_axes = Matrix::from_row_major({0.3, -0.2, 1., 0.4, 0.5, -2., 0.1, -0.7, 3.});
        for (double value : values)
        {
            for (double root : values)
            {
                Vector const direction = Vector::from_row_major({value, -0., root});
                verify_continuity_subspace_affected(initial, direction);
                verify_continuity_subspace_include(initial, direction, root);
                ++cases;
            }
        }
        // Isolate strict projection equality independently of normalization.
        initial.m_axes = Matrix::identity();
        verify_continuity_subspace_affected(initial, Vector::from_row_major({Subspace::resolution, 0., 0.}));
        verify_continuity_subspace_include(initial, Vector::from_row_major({1., 2., 3.}), Subspace::resolution);
        ++cases;
    }
    __ESBMC_assert(cases != 0, "Every subspace rank has feasible native witnesses");
    std::printf("Continuity subspace witnesses: %u\n", cases);
}
