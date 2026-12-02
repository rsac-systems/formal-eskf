// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/context_caller.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible context caller witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace selection_proof;
    for (unsigned watched = 0; watched < 128; ++watched)
    {
        for (auto seed : {std::uint64_t{0}, std::uint64_t{10}, UINT64_MAX})
        {
            Observations history{formal_eskf::runtime::ObservationTiming{}};
            history.m_seed_time_us = seed;
            history.m_fusion_time_us = 20;
            Context const result{71, {73, true, false, true, false}, {79, false, true, false}};
            for (auto time : {std::uint64_t{0}, std::uint64_t{9}, std::uint64_t{10}, std::uint64_t{20},
                              std::uint64_t{21}, UINT64_MAX})
            {
                check_context_caller(history, time, UINT64_MAX, result, watched);
            }
        }
    }
}
