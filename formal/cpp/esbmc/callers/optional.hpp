// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <optional>
#include <type_traits>

extern void __ESBMC_assert(bool, char const *);

// Value contract for caller payloads. It has no allocation, lifetime, padding or
// target-STL claim. By-value assignment separates payload semantics from the
// verifier's temporary-reference handling; qualification covers value and alias
// behavior independently of caller assertions.
namespace std
{
template <typename Value> struct formal_eskf_caller_optional
{
    static_assert(std::is_trivially_copyable_v<Value>);
    bool engaged{};
    Value value{};

    formal_eskf_caller_optional() = default;

    formal_eskf_caller_optional(nullopt_t) {}

    formal_eskf_caller_optional(Value const & input) : engaged(true), value(input) {}

    formal_eskf_caller_optional(formal_eskf_caller_optional const &) = default;

    formal_eskf_caller_optional & operator=(formal_eskf_caller_optional input)
    {
        engaged = input.engaged;
        value = input.value;
        return *this;
    }

    bool has_value() const { return engaged; }

    explicit operator bool() const { return engaged; }

    Value const & operator*() const
    {
        __ESBMC_assert(engaged, "Caller optional access requires a value");
        return value;
    }
};
} // namespace std

#ifndef FORMAL_ESKF_CALLER_NATIVE_OPTIONAL
#define optional formal_eskf_caller_optional
#endif
