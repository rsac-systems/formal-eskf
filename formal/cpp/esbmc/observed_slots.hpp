// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "contracts.hpp"
#include <array>
#include <limits>

// push indexes storage exactly once. Name the accessed element and
// one arbitrary distinct element. All other cells remain present.
// The index and its bounds remain those of the full production array.
// A second access is outside this abstraction and must fail the proof.
namespace std
{
template <typename T, size_t Size> struct ObservedSlots
{
    static_assert(Size > 2);
    T destination, untouched;
    T other[Size - 2];
    inline static size_t index, calls;
#ifdef FORMAL_ESKF_TEST_NATIVE
    void fill(T const & value)
    {
        destination = untouched = value;
        for (auto & cell : other)
        {
            cell = value;
        }
    }
#endif

    T & operator[](size_t i)
    {
        __ESBMC_assert(i < Size && calls == 0, "A push accesses one in-bounds physical slot");
        ++calls;
        index = i;
        return destination;
    }
};
} // namespace std

#define array ObservedSlots
#define private public
#include <formal_eskf/runtime/history/ring_buffer.hpp>
#undef array
#undef private
