// SPDX-License-Identifier: BSD-3-Clause
#ifdef __clang__
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wkeyword-macro"
#endif
#include "geodesy_support.hpp"
#ifdef __clang__
#pragma clang diagnostic pop
#endif
#include <formal_eskf/runtime/frames/height_datum.hpp>

#ifndef FORMAL_ESKF_PROOF_MSL_CONTRACT
#define FORMAL_ESKF_PROOF_MSL_CONTRACT 0
#endif

namespace geography_frame_proof
{
using geodesy_proof::Backend;
using geodesy_proof::Frame;
using geodesy_proof::Position;
using geodesy_proof::same_matrix;
using geodesy_proof::Status;
using geodesy_proof::Vector;
namespace geo = formal_eskf::geodesy;
using Transform = geo::NedTransform<Backend>;
using Datum = formal_eskf::runtime::HeightDatum<Backend>;

#if FORMAL_ESKF_PROOF_MSL_CONTRACT
// Overapproximating producer returns. No success, numerical validity or geographic
// accuracy is assumed. Actual matching geodesy producers are mandatory dependencies.
struct Calls
{
    inline static Frame working{}, built{};
    inline static Vector local{}, ecef{};
    inline static Position geographic{};
    inline static Transform transform{};
    inline static Status ned_status{}, inverse_status{}, origin_status{}, transform_status{};
    inline static unsigned stage{};
};
#endif
} // namespace geography_frame_proof

#if FORMAL_ESKF_PROOF_MSL_CONTRACT
namespace formal_eskf::geodesy
{
template <>
inline Status LocalNed<geodesy_proof::Backend>::ned_to_ecef(vector_type const & input, vector_type & output) const
{
    using geography_frame_proof::Calls;
    __ESBMC_assert(Calls::stage++ == 0 && geodesy_proof::same(*this, Calls::working) &&
                       geodesy_proof::same_matrix(input, Calls::local),
                   "MSL caller: working-frame position converted first");
    if (Calls::ned_status == Status::success)
    {
        output = Calls::ecef;
    }
    return Calls::ned_status;
}

template <>
inline Status ecef_to_geodetic<geodesy_proof::Backend>(geodesy_proof::Vector const & input, GeodeticPosition & output)
{
    using geography_frame_proof::Calls;
    __ESBMC_assert(Calls::stage++ == 1 && geodesy_proof::same_matrix(input, Calls::ecef),
                   "MSL caller: inverse geography uses the preceding ECEF result");
    if (Calls::inverse_status == Status::success)
    {
        output = Calls::geographic;
    }
    return Calls::inverse_status;
}

template <> inline Status LocalNed<geodesy_proof::Backend>::set_origin(GeodeticPosition const & origin)
{
    using geography_frame_proof::Calls;
    __ESBMC_assert(Calls::stage++ == 2 && geodesy_proof::same(origin, Calls::geographic),
                   "MSL caller: new local basis is at the estimated geographic position");
    if (Calls::origin_status == Status::success)
    {
        *this = Calls::built;
    }
    return Calls::origin_status;
}

template <>
inline Status LocalNed<geodesy_proof::Backend>::transform_to(LocalNed const & destination,
                                                             NedTransform<geodesy_proof::Backend> & output) const
{
    using geography_frame_proof::Calls;
    __ESBMC_assert(Calls::stage++ == 3 && geodesy_proof::same(*this, Calls::working) &&
                       geodesy_proof::same(destination, Calls::built),
                   "MSL caller: transform direction is working to estimated local basis");
    if (Calls::transform_status == Status::success)
    {
        output = Calls::transform;
    }
    return Calls::transform_status;
}
} // namespace formal_eskf::geodesy
#endif

#include <formal_eskf/runtime/fusion/frame_observations.hpp>

#if !FORMAL_ESKF_PROOF_MSL_CONTRACT
void verify_ned_transform(geodesy_proof::Frame source, geodesy_proof::Frame other,
                          geography_frame_proof::Transform output)
{
    using namespace geodesy_proof;
    using geography_frame_proof::Transform;
    static_assert(FORMAL_ESKF_PROOF_ALIAS <= 1);
    Frame const before_source = source, before_other = other;
    Frame const * destination = &other;
    if constexpr (FORMAL_ESKF_PROOF_ALIAS == 1)
    {
        destination = &source;
    }
    auto const before = output;
    Transform expected;
    bool result_finite = true;
    for (unsigned i = 0; i < 3; ++i)
    {
        expected.translation(i) = 0;
        for (unsigned k = 0; k < 3; ++k)
        {
            expected.translation(i) += destination->m_C_ne(i, k) * (source.m_origin_e(k) - destination->m_origin_e(k));
        }
        result_finite = result_finite && std::isfinite(expected.translation(i));
        for (unsigned j = 0; j < 3; ++j)
        {
            expected.rotation(i, j) = 0;
            for (unsigned k = 0; k < 3; ++k)
            {
                expected.rotation(i, j) += destination->m_C_ne(i, k) * source.m_C_ne(j, k);
            }
            result_finite = result_finite && std::isfinite(expected.rotation(i, j));
        }
    }
    Status const expected_status = !source.initialized() || !destination->initialized() ? Status::domain_error
                                   : !result_finite                                     ? Status::non_finite_result
                                                                                        : Status::success;
    auto const status = source.transform_to(*destination, output);
    __ESBMC_assert(status == expected_status, "NED transform: initialization before finite-result admission");
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(
            same(output.translation(i), status == Status::success ? expected.translation(i) : before.translation(i)),
            "NED transform: target basis times source-minus-target origin");
        for (unsigned j = 0; j < 3; ++j)
        {
            __ESBMC_assert(same(output.rotation(i, j),
                                status == Status::success ? expected.rotation(i, j) : before.rotation(i, j)),
                           "NED transform: target basis times source transpose");
        }
    }
    __ESBMC_assert(same(source, before_source) && same(other, before_other),
                   "NED transform: both source owners preserved");
}
#else
void verify_msl_observation(geodesy_proof::Vector position, geodesy_proof::Frame working,
                            geography_frame_proof::Datum datum, double measurement,
                            formal_eskf::runtime::FrameObservation<geodesy_proof::Backend, 1> output,
                            geodesy_proof::Vector ecef, geodesy_proof::Position geographic, geodesy_proof::Frame built,
                            geography_frame_proof::Transform transform, formal_eskf::Status ned_status,
                            formal_eskf::Status inverse_status, formal_eskf::Status origin_status,
                            formal_eskf::Status transform_status)
{
    using namespace geodesy_proof;
    using geography_frame_proof::Calls;
    auto const before = output;
    auto const old_position = position;
    auto const old_working = working;
    auto const old_datum = datum;
    Calls::working = working;
    Calls::local = position;
    Calls::ecef = ecef;
    Calls::geographic = geographic;
    Calls::built = built;
    Calls::transform = transform;
    Calls::ned_status = ned_status;
    Calls::inverse_status = inverse_status;
    Calls::origin_status = origin_status;
    Calls::transform_status = transform_status;
    Calls::stage = 0;

    bool const finite_input = std::isfinite(position(0)) && std::isfinite(position(1)) && std::isfinite(position(2)) &&
                              std::isfinite(measurement);
    double const altitude = geographic.height_ellipsoid_m - datum.separation_m();
    Status const datum_status = !std::isfinite(geographic.height_ellipsoid_m) ? Status::non_finite_input
                                : !datum.initialized()                        ? Status::domain_error
                                : !std::isfinite(altitude)                    ? Status::non_finite_result
                                                                              : Status::success;
    double const residual = altitude - measurement;
    Status expected = Status::non_finite_input;
    unsigned stages = 0;
    if (finite_input)
    {
        ++stages;
        expected = ned_status;
        if (expected == Status::success)
        {
            ++stages;
            expected = inverse_status;
        }
        if (expected == Status::success)
        {
            expected = datum_status;
        }
        if (expected == Status::success)
        {
            ++stages;
            expected = origin_status;
        }
        if (expected == Status::success)
        {
            ++stages;
            expected = transform_status;
        }
        if (expected == Status::success && !std::isfinite(residual))
        {
            expected = Status::non_finite_result;
        }
    }
    auto const status = formal_eskf::runtime::msl_height_observation(position, working, datum, measurement, output);
    __ESBMC_assert(status == expected && Calls::stage == stages, "MSL caller: ordered producer failure propagation");
    __ESBMC_assert(same(output.innovation(0), status == Status::success ? residual : before.innovation(0)),
                   "MSL caller: estimated MSL minus measured MSL with held geoid separation");
    for (unsigned j = 0; j < 15; ++j)
    {
        double const coefficient = j < 3 ? transform.rotation(2, j) : 0;
        __ESBMC_assert(same(output.H(0, j), status == Status::success ? coefficient : before.H(0, j)),
                       "MSL caller: only the geographic Down position row is published");
    }
    __ESBMC_assert(same_matrix(position, old_position) && same(working, old_working) &&
                       datum.time_us() == old_datum.time_us() && same(datum.separation_m(), old_datum.separation_m()),
                   "MSL caller: complete input owner preservation");
}
#endif

int main() { return 0; }
