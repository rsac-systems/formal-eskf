// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/continuity_transform.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible subspace-transform witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace continuity_transform_proof;
    double const values[]{0., -0., 1., -2., std::numeric_limits<double>::max(), INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned rank = 0; rank <= 3; ++rank)
    {
        Subspace initial;
        initial.m_rank = rank;
        initial.m_axes = Matrix::from_row_major({0.3, -0.2, 1., 0.4, 0.5, -2., 0.1, -0.7, 3.});
        for (unsigned stop = 0; stop <= 3; ++stop)
        {
            for (double value : values)
            {
                Matrix const rotation = Matrix::from_row_major({value, 2., -1., -3., 4., 0.2, 0.3, -5., value});
                std::array<Reply, 3> outcomes;
                for (unsigned column = 0; column < 3; ++column)
                {
                    outcomes[column].status = column == stop ? Status::non_finite_result : Status::success;
                    outcomes[column].value.m_rank = column + 1;
                    outcomes[column].value.m_axes = rotation * double(column + 1);
                }
                verify_continuity_subspace_transform(initial, rotation, outcomes);
                ++cases;
            }
        }
    }
    std::printf("Continuity subspace-transform witnesses: %u\n", cases);
}
