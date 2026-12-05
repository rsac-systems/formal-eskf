// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/magnetometer_filter.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic filter witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace magnetic_filter_proof;
    Scalar const values[]{Scalar{0},
                          -Scalar{0},
                          Scalar{-1},
                          Scalar{0.25},
                          std::numeric_limits<Scalar>::denorm_min(),
                          std::numeric_limits<Scalar>::max(),
                          Scalar{INFINITY},
                          Scalar{-INFINITY},
                          Scalar{NAN}};
    unsigned cases = 0;
    for (bool initialized : {false, true})
    {
        for (bool reseed : {false, true})
        {
            for (auto prior : values)
            {
                for (auto measured : values)
                {
                    Filter filter;
                    filter.m_initialized = initialized;
                    filter.m_field_b = Vector::from_row_major({prior, -Scalar{0}, Scalar{-2}});
                    Vector const sample = Vector::from_row_major({measured, Scalar{0.5}, Scalar{1}});
                    verify_magnetic_filter_initialization(filter);
                    verify_magnetic_filter_update(filter, sample, reseed);
                    ++cases;
                }
            }
        }
    }
    std::printf("Magnetic filter producer witnesses: %u\n", cases);
}
