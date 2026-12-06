// SPDX-License-Identifier: BSD-3-Clause
#include "optional.hpp"
#include <cstdint>

extern bool nondet_bool();
extern unsigned nondet_unsigned();
extern std::uint64_t nondet_time();

namespace
{
struct Payload
{
    unsigned identity;
    std::uint64_t time;
};
} // namespace

extern "C" void verify_caller_optional()
{
    bool const available = nondet_bool();
    Payload const payload{nondet_unsigned(), nondet_time()};
    std::optional<Payload> input = available ? std::optional<Payload>{payload} : std::nullopt;
    std::optional<Payload> output;
    __ESBMC_assert(!output.has_value(), "Default caller optional is empty");
    output = input;
    __ESBMC_assert(output.has_value() == available && input.has_value() == available,
                   "Optional assignment preserves engagement and source");
    if (available)
    {
        __ESBMC_assert((*output).identity == payload.identity && (*output).time == payload.time &&
                           (*input).identity == payload.identity && (*input).time == payload.time,
                       "Optional assignment retains every payload field");
    }

    auto const * alias = &output;
    output = *alias;
    __ESBMC_assert(output.has_value() == available, "Self assignment preserves engagement");
    if (available)
    {
        __ESBMC_assert((*output).identity == payload.identity && (*output).time == payload.time,
                       "Self assignment preserves the payload");
    }

    output = std::optional<Payload>{payload};
    __ESBMC_assert(output.has_value() && (*output).identity == payload.identity && (*output).time == payload.time,
                   "Temporary optional assignment publishes the complete payload");
    output = std::nullopt;
    __ESBMC_assert(!output.has_value() && input.has_value() == available,
                   "Clearing an optional does not clear its source");
}

extern "C" void reject_caller_optional()
{
    std::optional<unsigned> output;
    (void)*output; // Required negative control: the named engaged-access assertion.
}
