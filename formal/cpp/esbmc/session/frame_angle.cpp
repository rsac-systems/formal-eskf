// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"

namespace frame_angle_proof
{
using namespace geographic_frame_proof;
using Matrix = Session::matrix3_type;
using Vector = Session::vector3_type;
using Math = startup_proof::Math;

void check_arguments(Matrix const & rotation, double norm)
{
    double const x = rotation(2, 1) - rotation(1, 2);
    double const y = rotation(0, 2) - rotation(2, 0);
    double const z = rotation(1, 0) - rotation(0, 1);
    __ESBMC_assert(
        Math::sqrt.calls == 1 && Math::atan2.calls == 1 &&
            geographic_frame_proof::same(Math::sqrt.argument0, (x * x + y * y) + z * z) &&
            geographic_frame_proof::same(Math::atan2.y0, norm) &&
            geographic_frame_proof::same(Math::atan2.x0, ((rotation(0, 0) + rotation(1, 1)) + rotation(2, 2)) - 1.),
        "Frame angle passes the complete skew norm and trace to ordered scalar primitives");
}
} // namespace frame_angle_proof

void verify_session_frame_angle(frame_angle_proof::Matrix rotation, double norm, double angle)
{
    using namespace frame_angle_proof;
    auto const before = rotation;
    Math::sqrt = {norm, 0., 0., 0., 0};
    Math::atan2 = {angle, 0., 0., 0., 0., 0., 0};
    double const result = Session::frame_angle(rotation);
    check_arguments(rotation, norm);
    __ESBMC_assert(geographic_frame_proof::same(result, angle) && same_matrix(rotation, before),
                   "Frame angle preserves the input and returns the scalar result without a range assumption");
}

void check_session_output_frame_supported(session_proof::Session & session, frame_angle_proof::Vector position,
                                          geographic_frame_proof::Position point, frame_angle_proof::Matrix rotation,
                                          double norm, double angle, double distance)
{
    using namespace frame_angle_proof;
    Math::sqrt = {norm, 0., 0., 0., 0};
    Math::atan2 = {angle, 0., 0., 0., 0., 0., 0};
    Math::hypot = {distance, 0., 0., 0., 0., 0., 0};
    auto const & limits = session.m_settings.origin;
    bool const domain = std::abs(point.latitude_deg) <= limits.maximum_latitude_deg &&
                        point.height_ellipsoid_m >= limits.minimum_height_m &&
                        point.height_ellipsoid_m <= limits.maximum_height_m;
    bool const nearby = domain && distance <= limits.maximum_distance_m;
    bool const expected = nearby && angle <= limits.maximum_angle_rad;
    auto const result = session.output_frame_supported(position, point, rotation);
    __ESBMC_assert(result == expected && Math::hypot.calls == unsigned(domain) &&
                       Math::sqrt.calls == unsigned(nearby) && Math::atan2.calls == unsigned(nearby),
                   "Output frame support requires admitted latitude, height, distance and angle in order");
    if (domain)
    {
        __ESBMC_assert(geographic_frame_proof::same(Math::hypot.y0, position(0)) &&
                           geographic_frame_proof::same(Math::hypot.x0, position(1)),
                       "Output frame support uses horizontal distance without vertical position");
    }
    if (nearby)
    {
        check_arguments(rotation, norm);
    }
}

void verify_session_output_frame_supported(session_proof::Session session, frame_angle_proof::Vector position,
                                           geographic_frame_proof::Position point, frame_angle_proof::Matrix rotation,
                                           double norm, double angle, double distance)
{
    check_session_output_frame_supported(session, position, point, rotation, norm, angle, distance);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
