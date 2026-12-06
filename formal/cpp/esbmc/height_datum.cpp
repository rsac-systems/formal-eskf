// SPDX-License-Identifier: BSD-3-Clause
#if FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY
#include "initialization/support.hpp"
#endif
#include "scalar_support.hpp"
#include <cstdint>

#include <formal_eskf/runtime/frames/height_datum.hpp>

#ifndef FORMAL_ESKF_PROOF_REVERSE
#define FORMAL_ESKF_PROOF_REVERSE 0
#endif

namespace datum_proof
{
using formal_eskf::Status;
using scalar_proof::same;
using scalar_proof::Scalar;
static_assert(sizeof(Scalar) == 8);

#if FORMAL_ESKF_PROOF_SESSION_GEOGRAPHY
using Backend = startup_proof::Backend;
#else
struct Backend
{
    using value_type = Scalar;
    using scalar_math_type = scalar_proof::Math;
};
#endif

using Datum = formal_eskf::runtime::HeightDatum<Backend>;

bool unchanged(Datum const & a, Datum const & b)
{
    return a.time_us() == b.time_us() && a.initialized() == b.initialized() && same(a.separation_m(), b.separation_m());
}
} // namespace datum_proof

void verify_datum_reset(datum_proof::Datum datum)
{
    using namespace datum_proof;
    Datum const initial;
    __ESBMC_assert(initial.time_us() == 0 && !initial.initialized() && same(initial.separation_m(), Scalar{0}),
                   "datum: constructor revokes availability and initializes storage");
    datum.reset();
    __ESBMC_assert(unchanged(datum, initial), "datum: reset clears all owned state");
}

void verify_datum_update(datum_proof::Datum datum, std::uint64_t time, double ellipsoid, double msl)
{
    using namespace datum_proof;
    auto const before = datum;
    bool const explicit_finite = std::isfinite(ellipsoid) && std::isfinite(msl);
    bool const increasing = time > before.time_us();
    Scalar expected_separation = ellipsoid - msl;
    if (before.time_us() != 0)
    {
        Scalar const seconds = static_cast<Scalar>(time - before.time_us()) * 1e-6;
        expected_separation =
            before.separation_m() + (seconds / (Scalar{10} + seconds)) * (expected_separation - before.separation_m());
    }
    auto const expected = !explicit_finite                      ? Status::non_finite_input
                          : !increasing                         ? Status::out_of_range
                          : !std::isfinite(expected_separation) ? Status::non_finite_result
                                                                : Status::success;
    auto const status = datum.update(time, ellipsoid, msl);
    __ESBMC_assert(status == expected, "datum: input, strictly increasing epoch and finite-result precedence");
    if (status == Status::success)
    {
        __ESBMC_assert(datum.initialized() && datum.time_us() == time &&
                           same(datum.separation_m(), expected_separation) && std::isfinite(datum.separation_m()),
                       "datum: first difference or ordered ten-second recurrence and finite state invariant");
    }
    else
    {
        __ESBMC_assert(unchanged(datum, before), "datum: failed update preserves complete owner");
    }
}

void verify_datum_conversion(datum_proof::Datum datum, double input, double output)
{
    using namespace datum_proof;
    static_assert(scalar_proof::alias <= 1);
    auto const before = datum;
    Scalar const source = input;
    Scalar * destination = &output;
    if constexpr (scalar_proof::alias == 1)
    {
        destination = &input;
    }
    Scalar const previous = *destination;
    Scalar const candidate =
        FORMAL_ESKF_PROOF_REVERSE ? source + before.separation_m() : source - before.separation_m();
    Status const expected = !std::isfinite(source)      ? Status::non_finite_input
                            : before.time_us() == 0     ? Status::domain_error
                            : !std::isfinite(candidate) ? Status::non_finite_result
                                                        : Status::success;
    auto const status =
        FORMAL_ESKF_PROOF_REVERSE ? datum.to_ellipsoid(input, *destination) : datum.to_msl(input, *destination);
    __ESBMC_assert(status == expected && same(*destination, expected == Status::success ? candidate : previous),
                   "datum: signed height conversion or complete failed output frame");
    __ESBMC_assert(unchanged(datum, before), "datum: conversion preserves datum history");
    __ESBMC_assert(scalar_proof::alias == 1 || same(input, source), "datum: disjoint input is unchanged");
}

int main() { return 0; }
