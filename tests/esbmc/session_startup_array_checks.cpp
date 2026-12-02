// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/startup_array.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>

unsigned rejected;

void __ESBMC_assert(bool condition, char const * description)
{
    if (condition)
    {
        return;
    }
    if (std::strcmp(description, "Startup caller must not access history payload storage") != 0)
    {
        std::abort();
    }
    ++rejected;
}

void __ESBMC_assume(bool condition)
{
    if (!condition)
    {
        std::abort();
    }
}

float nondet_float() { std::abort(); }

int main()
{
    using Array = std::FormalEskfStartupArray<int, 4>;
    static_assert(!std::is_copy_constructible_v<Array> && !std::is_copy_assignable_v<Array>);
    Array storage;
    Array const & view = storage;

    (void)view[0];
    if (rejected != 1)
    {
        return 1;
    }
    storage[3] = 7;
    if (rejected != 2)
    {
        return 2;
    }
    storage.fill(11);
    if (rejected != 3)
    {
        return 3;
    }
    std::puts("Startup array boundary: read, write and fill rejected");
}
