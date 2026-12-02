// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <type_traits>

extern void __ESBMC_assert(bool, char const *);

namespace construction_proof
{
struct Power
{
    double first{}, second{}, base0{}, exponent0{}, base1{}, exponent1{};
    unsigned calls{};
};

inline Power power;
} // namespace construction_proof

namespace std
{
// Same explicit libm boundary as the scalar power proofs. The two atmospheric
// endpoint results are independent; no accuracy or successful-result premise.
inline double formal_eskf_construction_pow(double base, double exponent)
{
    auto & p = construction_proof::power;
    __ESBMC_assert(p.calls < 2, "Construction requests at most two atmospheric powers");
    if (p.calls++ == 0)
    {
        p.base0 = base;
        p.exponent0 = exponent;
        return p.first;
    }
    p.base1 = base;
    p.exponent1 = exponent;
    return p.second;
}
} // namespace std

// Standard headers precede the token substitution. Only StandardMath::pow and
// the positive_pow forwarding call use this token in the production headers.
// The existing sqrt alpha-renaming remains owned by session/support.hpp.
#define pow formal_eskf_construction_pow
#include "cold_state.hpp"
#undef pow

namespace construction_proof
{
using session_proof::Session;
inline bool parameters_accepted;
inline char const * parameter_rejection = "parameter rejection";
inline Session::Parameters const * requested_parameters;
inline unsigned parameter_calls;

} // namespace construction_proof

#if FORMAL_ESKF_PROOF_CONSTRUCTION_SUMMARIES
namespace formal_eskf::runtime
{
// The actual static validator's cold-field frame is checked separately.
// Arbitrary rejection/acceptance does not classify valid parameter domains.
template <> char const * session_proof::Session::parameter_error(Parameters const & parameters)
{
    __ESBMC_assert(&parameters == construction_proof::requested_parameters &&
                       construction_proof::parameter_calls++ == 0,
                   "Construction validates the original complete profile exactly once");
    return construction_proof::parameters_accepted ? nullptr : construction_proof::parameter_rejection;
}
} // namespace formal_eskf::runtime

#include "storage_zero.hpp"

namespace construction_proof
{
using storage_zero_proof::covariance_zeros;
using storage_zero_proof::rotation_zeros;
using storage_zero_proof::scalar_zeros;
using storage_zero_proof::vector_zeros;
} // namespace construction_proof
#endif
