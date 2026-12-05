// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/innovation_reset.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible innovation-reset witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace innovation_reset_proof;
    for (unsigned bits = 0; bits < 8; ++bits)
    {
        Owner owner{UINT64_MAX, {}, UINT64_MAX - 1};
        for (unsigned index = 0; index < event_count; ++index)
        {
            owner.events[index] = {bool(bits & 1), bool(bits & 2),         bool(bits & 4),
                                   100 + index,    index == 0 ? NAN : -0., index == 0 ? -0. : NAN};
        }
        check(owner);
    }
    std::printf("Innovation reset: %u events, all Boolean combinations and IEEE frames\n", event_count);
}
