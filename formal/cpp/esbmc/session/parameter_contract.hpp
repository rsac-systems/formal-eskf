// SPDX-License-Identifier: BSD-3-Clause
#pragma once

// Three explicit producer boundaries: GNSS validation and the two standard
// all_of traversals. Returned booleans are unrestricted. The caller checks
// complete arguments, actual predicates and admission-prefix obligations;
// parameter_dependencies.cpp supplies the matching actual producer semantics.
#include <algorithm>
#include <cstdint>
#include <numbers>

#ifndef FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
#define FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER 0
#endif

#if FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
namespace std
{
template <typename Predicate> bool formal_eskf_proof_all_of(double const *, double const *, Predicate);
template <typename Predicate> bool formal_eskf_proof_all_of(std::uint64_t const *, std::uint64_t const *, Predicate);
} // namespace std
#endif
#include "support.hpp"

namespace parameter_domain
{
using Quality = formal_eskf::runtime::GnssQuality<session_proof::Backend>;
inline Quality::parameters_type const * requested_quality;
inline bool quality_accepted;
inline unsigned quality_calls;
inline bool prefix_quality, prefix_squares, prefix_durations;
inline session_proof::Session::Parameters const * requested;
inline bool squares_accepted, durations_accepted;
inline unsigned squares_calls, durations_calls;
inline double scalar_probe;
inline std::uint64_t duration_probe;
} // namespace parameter_domain

#if FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
namespace std
{
template <typename Predicate>
bool formal_eskf_proof_all_of(double const * first, double const * last, Predicate predicate)
{
    __ESBMC_assert(parameter_domain::prefix_squares,
                   "Reaching squared deviations establishes every preceding admission clause");
    __ESBMC_assume(parameter_domain::prefix_squares);
    auto const & s = parameter_domain::requested->settings;
    double const expected[]{s.gnss.gate_sigma,
                            s.gnss.maximum_position_noise_m,
                            s.gnss.minimum_position_noise_m,
                            s.gnss.minimum_velocity_noise_m_s,
                            s.height.minimum_gnss_noise_m,
                            s.magnetic.gate_sigma,
                            s.magnetic.heading_noise_rad};
    __ESBMC_assert(last == first + 7 && parameter_domain::squares_calls++ == 0,
                   "The squared-deviation predicate receives seven values exactly once");
    for (unsigned i = 0; i < 7; ++i)
    {
        __ESBMC_assert(session_proof::same(first[i], expected[i]),
                       "The squared-deviation predicate receives every original field");
    }
    double const square = parameter_domain::scalar_probe * parameter_domain::scalar_probe;
    __ESBMC_assert(predicate(parameter_domain::scalar_probe) == (std::isfinite(square) && square > 0),
                   "The supplied predicate accepts exactly positive finite rounded squares");
    return parameter_domain::squares_accepted;
}

template <typename Predicate>
bool formal_eskf_proof_all_of(std::uint64_t const * first, std::uint64_t const * last, Predicate predicate)
{
    __ESBMC_assert(parameter_domain::prefix_durations,
                   "Reaching required durations establishes every preceding admission clause");
    __ESBMC_assume(parameter_domain::prefix_durations);
    auto const & p = *parameter_domain::requested;
    auto const & s = p.settings;
    std::uint64_t const expected[]{s.gnss.context_maximum_age_us,
                                   s.gnss.maximum_sample_age_us,
                                   s.gnss.maximum_aiding_age_us,
                                   s.gnss.timing.horizontal_timeout_us,
                                   s.gnss.timing.height_data_timeout_us,
                                   s.gnss.timing.height_fusion_timeout_us,
                                   s.height.context_maximum_age_us,
                                   s.imu.rest_maximum_age_us,
                                   s.magnetic.context_maximum_age_us,
                                   s.magnetic.maximum_heading_age_us,
                                   s.magnetic.timing.maximum_interval_us,
                                   s.magnetic.timing.fusion_timeout_us,
                                   s.origin.datum_maximum_age_us,
                                   s.origin.minimum_interval_us,
                                   s.origin.retry_interval_us,
                                   s.aiding.current_age_us,
                                   s.output.maximum_age_us,
                                   s.output.dead_reckoning_age_us,
                                   p.magnetic_lookup_interval_us};
    __ESBMC_assert(last == first + 19 && parameter_domain::durations_calls++ == 0,
                   "The nonzero-duration predicate receives nineteen values exactly once");
    for (unsigned i = 0; i < 19; ++i)
    {
        __ESBMC_assert(first[i] == expected[i], "The nonzero-duration predicate receives every original field");
    }
    __ESBMC_assert(predicate(parameter_domain::duration_probe) == (parameter_domain::duration_probe != 0),
                   "The supplied predicate accepts exactly nonzero durations");
    return parameter_domain::durations_accepted;
}
} // namespace std
#endif

#if FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
namespace formal_eskf::runtime
{
template <> Status parameter_domain::Quality::validate_parameters(parameters_type const & parameters)
{
    __ESBMC_assert(parameter_domain::prefix_quality,
                   "Reaching GNSS quality establishes every preceding admission clause");
    __ESBMC_assume(parameter_domain::prefix_quality);
    __ESBMC_assert(&parameters == parameter_domain::requested_quality && parameter_domain::quality_calls++ == 0,
                   "Static parameter validation passes the complete GNSS profile to its producer once");
    return parameter_domain::quality_accepted ? Status::success : Status::domain_error;
}
} // namespace formal_eskf::runtime
#endif
