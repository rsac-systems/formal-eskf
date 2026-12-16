// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool ok, char const * message)
{
    if (!ok)
    {
        std::fprintf(stderr, "%s\n", message);
        std::exit(1);
    }
}

void __ESBMC_assume(bool ok) { __ESBMC_assert(ok, "Infeasible proof fixture"); }

float nondet_float() { std::abort(); }
