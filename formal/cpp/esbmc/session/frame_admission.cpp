// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"

namespace frame_admission_proof
{
using namespace geographic_frame_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Geographic = Session::GeographicFrame;

struct Replies
{
    Geographic geographic;
    Vector datum_offset;
    double speed, angle, distance, datum_distance;
    Status datum_status;
};

Session const * owner;
Vector const * position;
Replies const * replies;
unsigned stage;
} // namespace frame_admission_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::GeographicFrame session_proof::Session::geographic_frame(vector3_type const & input) const
{
    using namespace frame_admission_proof;
    __ESBMC_assert(stage++ == 0 && this == owner && same_matrix(input, *position),
                   "Frame admission begins with the complete requested position");
    return replies->geographic;
}

template <> double session_proof::Session::frame_angle(matrix3_type const & input)
{
    using namespace frame_admission_proof;
    __ESBMC_assert(stage++ == 1 && same_matrix(input, replies->geographic.rotation),
                   "Frame admission uses the returned geographic rotation after geographic success");
    return replies->angle;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::ecef_to_ned(vector_type const & input, vector_type & output) const
{
    using namespace frame_admission_proof;
    __ESBMC_assert(stage++ == 2 && this == &owner->m_origin_control.datum_frame &&
                       same_matrix(input, replies->geographic.ecef),
                   "Frame admission checks datum distance from its own geographic anchor");
    if (replies->datum_status == Status::success)
    {
        output = replies->datum_offset;
    }
    return replies->datum_status;
}
} // namespace formal_eskf::geodesy

void check_session_frame_admission(session_proof::Session & session, frame_admission_proof::Vector position,
                                   frame_admission_proof::Vector velocity, std::uint64_t time,
                                   frame_admission_proof::Replies outcomes)
{
    using namespace frame_admission_proof;
    owner = &session;
    frame_admission_proof::position = &position;
    replies = &outcomes;
    stage = 0;
    startup_proof::Math::sqrt = {outcomes.speed, outcomes.datum_distance, 0., 0., 0};
    startup_proof::Math::hypot = {outcomes.distance, 0., 0., 0., 0., 0., 0};
    auto const navigation = session.m_navigation_frame;
    auto const datum = session.m_height_datum;
    auto const anchor = session.m_origin_control.datum_frame;
    auto const & limits = session.m_settings.origin;
    auto const & point = outcomes.geographic.point;
    bool const located = outcomes.geographic.status == Status::success;
    bool const domain = located && std::abs(point.latitude_deg) <= limits.maximum_latitude_deg &&
                        point.height_ellipsoid_m >= limits.minimum_height_m &&
                        point.height_ellipsoid_m <= limits.maximum_height_m && std::isfinite(outcomes.speed) &&
                        outcomes.speed <= limits.maximum_speed_m_s;
    bool const frame =
        located && outcomes.distance <= limits.maximum_distance_m && outcomes.angle <= limits.maximum_angle_rad;
    bool const requested =
        located && (outcomes.distance >= limits.trigger_distance_m || outcomes.angle >= limits.trigger_angle_rad);
    bool const timed = located && datum.m_time_us != 0 && time >= datum.m_time_us &&
                       time - datum.m_time_us <= limits.datum_maximum_age_us;
    bool const usable =
        timed && outcomes.datum_status == Status::success && outcomes.datum_distance <= limits.datum_maximum_distance_m;

    auto const actual = session.frame_admission(position, velocity, time);

    __ESBMC_assert(actual.within_domain == domain && actual.within_frame == frame && actual.request == requested &&
                       actual.datum_usable == usable && actual.frame.status == outcomes.geographic.status &&
                       same_position(actual.frame.point, point) &&
                       same_matrix(actual.frame.ecef, outcomes.geographic.ecef) &&
                       same_matrix(actual.frame.rotation, outcomes.geographic.rotation),
                   "Frame admission keeps domain, trigger, maximum-frame and datum decisions independent");
    __ESBMC_assert(
        stage == (located ? 2U + unsigned(timed) : 1U) &&
            startup_proof::Math::sqrt.calls ==
                unsigned(located) + unsigned(timed && outcomes.datum_status == Status::success) &&
            startup_proof::Math::hypot.calls == unsigned(located),
        "Frame admission evaluates geometry only after geographic success and datum only at an admitted epoch");
    if (located)
    {
        double speed_square = 0.;
        for (unsigned i = 0; i < 3; ++i)
        {
            speed_square += velocity(i) * velocity(i);
        }
        __ESBMC_assert(geographic_frame_proof::same(startup_proof::Math::sqrt.argument0, speed_square) &&
                           geographic_frame_proof::same(startup_proof::Math::hypot.y0, position(0)) &&
                           geographic_frame_proof::same(startup_proof::Math::hypot.x0, position(1)),
                       "Frame admission uses all velocity axes and horizontal position only");
        if (timed && outcomes.datum_status == Status::success)
        {
            double square = 0.;
            for (unsigned i = 0; i < 3; ++i)
            {
                square += outcomes.datum_offset(i) * outcomes.datum_offset(i);
            }
            __ESBMC_assert(geographic_frame_proof::same(startup_proof::Math::sqrt.argument1, square),
                           "Frame admission checks all datum-offset axes");
        }
    }
    __ESBMC_assert(same_frame(session.m_navigation_frame, navigation) &&
                       same_ned(session.m_origin_control.datum_frame, anchor) &&
                       session.m_height_datum.m_time_us == datum.m_time_us &&
                       geographic_frame_proof::same(session.m_height_datum.m_separation, datum.m_separation),
                   "Frame admission preserves live frame and datum owners");
}

void verify_session_frame_admission(session_proof::Session session, frame_admission_proof::Vector position,
                                    frame_admission_proof::Vector velocity, std::uint64_t time,
                                    frame_admission_proof::Replies outcomes)
{
    check_session_frame_admission(session, position, velocity, time, outcomes);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
