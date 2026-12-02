// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "../initialization/support.hpp"

// Operation abstraction, NOT storage. In configuration calls, history is either untouched
// or overwritten by one whole-array default fill. The actual typed-reset proofs
// supply the 64-slot data effects. Indexing/copying is deliberately unsupported:
// a future payload-dependent caller must fail here and receive its own model.
// No target layout, construction, indexed access or general array claim follows.
namespace std
{
template <typename Value, size_t Size> class FormalEskfConfigurationArray
{
public:
    Value last_fill{};
    unsigned fill_calls{};

    FormalEskfConfigurationArray() = default;
    FormalEskfConfigurationArray(FormalEskfConfigurationArray const &) = delete;
    FormalEskfConfigurationArray & operator=(FormalEskfConfigurationArray const &) = delete;

    void fill(Value const & value)
    {
        last_fill = value;
        ++fill_calls;
    }

    Value & operator[](size_t)
    {
        __ESBMC_assert(false, "Configuration must not inspect or mutate individual payload cells");
        return last_fill;
    }

    Value const & operator[](size_t) const
    {
        __ESBMC_assert(false, "Configuration must not inspect or mutate individual payload cells");
        return last_fill;
    }
};
} // namespace std

// Restrict the substitution to the ring's backing array. All owner methods,
// timing/parameter validation, allocation, reset and sample types remain actual.
// Do not use this header for constructor, prediction or other history proofs.
#define private public
#define array FormalEskfConfigurationArray
#include <formal_eskf/runtime/history/ring_buffer.hpp>
#undef array
#undef private
