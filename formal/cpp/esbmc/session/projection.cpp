// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"

namespace map_proof
{
using geographic_frame_proof::same;
using Scalar = session_proof::Session::geographic_math_type;
constexpr double radians = 0x1.1df46a2529d39p-6;
constexpr double degrees = 0x1.ca5dc1a63c1f8p+5;

struct Values
{
    double sin_lat, cos_lat, cos_delta, angle, sin_angle, sin_delta;
};

Values values;
double latitude, delta, argument;
unsigned sines, cosines, angles;

// Keep the backend pi and absolute value. Observe transcendental arguments
// and model their replies independently of the projection's arithmetic.
struct Math : Scalar
{
    static double sin(double input)
    {
        ++sines;
        if (sines == 1)
        {
            __ESBMC_assert(same(input, latitude), "Sine takes latitude in radians");
            return values.sin_lat;
        }
        if (sines == 2 && values.angle > 0.)
        {
            __ESBMC_assert(same(input, values.angle), "The nonzero scale uses the returned central angle");
            return values.sin_angle;
        }
        __ESBMC_assert(same(input, delta), "East uses target minus reference longitude");
        return values.sin_delta;
    }

    static double cos(double input)
    {
        ++cosines;
        __ESBMC_assert(same(input, cosines == 1 ? latitude : delta),
                       "Use latitude then the longitude difference for cosine");
        return cosines == 1 ? values.cos_lat : values.cos_delta;
    }

    static double acos(double input)
    {
        ++angles;
        __ESBMC_assert(same(input, argument), "Clamp the spherical dot product before taking the angle");
        return values.angle;
    }
};

using Map = formal_eskf::runtime::SphericalProjection<Math>;

bool rounded(float actual, double expected)
{
    auto const narrowed = static_cast<float>(expected);
    return __builtin_bit_cast(std::uint32_t, actual) == __builtin_bit_cast(std::uint32_t, narrowed) ||
           (std::isnan(actual) && std::isnan(narrowed));
}

void check_project(Map const & map, double lat, double lon, Values response)
{
    __ESBMC_assume(response.angle >= 0. && response.angle <= Scalar::pi());
    __ESBMC_assume(response.angle == 0. || response.sin_angle > 0.);
    values = response;
    latitude = lat * radians;
    delta = lon * radians - map.m_longitude;
    sines = cosines = angles = 0;
    double const c0 = map.m_cos_latitude, s0 = map.m_sin_latitude;
    double const c = response.cos_lat, s = response.sin_lat, d = response.cos_delta;
    argument = std::clamp(s0 * s + c0 * c * d, -1., 1.);
    double const factor = response.angle > 0. ? response.angle / response.sin_angle : 1.;
    double const n = factor * (c0 * s - s0 * c * d) * map.m_radius;
    double const e = factor * c * response.sin_delta * map.m_radius;
    float north{}, east{};
    map.project(lat, lon, north, east);
    __ESBMC_assert(sines == (response.angle > 0. ? 3U : 2U) && cosines == 2 && angles == 1,
                   "Coincident points skip only the singular scale division");
    __ESBMC_assert(rounded(north, n) && rounded(east, e),
                   "Publish oriented north and east in metres after float rounding");
}
} // namespace map_proof

void verify_session_spherical_origin(map_proof::Map map, double lat, double lon, std::uint64_t time, double sine,
                                     double cosine)
{
    using namespace map_proof;
    auto const radius = map.m_radius;
    sines = cosines = angles = 0;
    latitude = lat * radians;
    values.sin_lat = sine;
    values.cos_lat = cosine;
    map.set_origin(lat, lon, time);
    __ESBMC_assert(map.initialized() && map.time_us() == time && same(map.m_radius, radius) &&
                       same(map.m_latitude, latitude) && same(map.m_longitude, lon * radians) &&
                       same(map.latitude_deg(), latitude * degrees) &&
                       same(map.longitude_deg(), (lon * radians) * degrees),
                   "Refresh reference degrees, epoch and cache without rescaling the sphere");
    __ESBMC_assert(sines == 1 && cosines == 1 && angles == 0 && same(map.m_sin_latitude, sine) &&
                       same(map.m_cos_latitude, cosine),
                   "Cache both trigonometric values of the new reference");
}

void verify_session_spherical_project(map_proof::Map map, double lat, double lon, map_proof::Values response,
                                      double dot)
{
    auto const clamped = std::clamp(dot, -1., 1.);
    __ESBMC_assert(geographic_frame_proof::same(clamped, dot < -1.  ? -1.
                                                         : dot > 1. ? 1.
                                                                    : dot),
                   "Saturate both ends of the acos domain");
    map_proof::check_project(map, lat, lon, response);
}
