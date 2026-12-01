// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/library.cpp"

void verify_session_library_witness()
{
    __ESBMC_assert(std::round(2.) == std::formal_eskf_proof_startup_round(2.),
                   "The startup rounding model agrees with the native exact-integer operation");
    verify_session_array_models(0., -0., std::numeric_limits<Scalar>::quiet_NaN(),
                                std::numeric_limits<Scalar>::infinity(), std::numeric_limits<Scalar>::max(),
                                std::numeric_limits<Scalar>::denorm_min(), -1.,
                                {{0, 1, UINT64_MAX, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18}});
    for (unsigned length = 0; length <= 19; ++length)
    {
        for (unsigned failure = 0; failure <= 19; ++failure)
        {
            verify_session_all_of(failure, length);
        }
    }
}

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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible session library witness"); }

float nondet_float() { std::abort(); }

int main() { verify_session_library_witness(); }
#else
int main() { return 0; }
#endif
