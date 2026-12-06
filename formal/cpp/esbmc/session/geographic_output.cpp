// SPDX-License-Identifier: BSD-3-Clause

#include "output_geometry_support.hpp"

namespace geographic_output_proof
{
using namespace output_geometry_proof;

struct GeographicReplies
{
    Session::GeographicFrame frame;
    Status datum_status;
    double msl;
    float north, east;
};

GeographicReplies const * geographic;
Ned const * working;
Session::height_datum_type const * datum;
Session::NavigationOrigin const * origin;
unsigned frame_calls, datum_calls, projection_calls;
} // namespace geographic_output_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::GeographicFrame
session_proof::Session::geographic_frame(vector3_type const & position, geographic_frame_type const & source) const
{
    using namespace geographic_output_proof;
    __ESBMC_assert(this == owner && frame_calls++ == 0 && rotations == 2 && frame_rotations == 0 &&
                       &source == working && same_matrix(position, arguments->position - replies->position_offset),
                   "Geographic output converts the lever-arm-corrected body point using the requested working origin");
    return geographic->frame;
}

template <>
void session_proof::Session::projection_type::project(double latitude, double longitude, float & north,
                                                      float & east) const
{
    using namespace geographic_output_proof;
    __ESBMC_assert(
        this == &origin->projection && projection_calls++ == 0 && frame_calls == 1 && frame_rotations == 1 &&
            normalizations == 1 && replies->normalization_status == Status::success &&
            geographic_frame_proof::same(latitude, geographic->frame.point.latitude_deg) &&
            geographic_frame_proof::same(longitude, geographic->frame.point.longitude_deg),
        "Geographic output projects the current geographic body point into the unchanged fixed consumer map");
    north = geographic->north;
    east = geographic->east;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::runtime
{
template <> Status HeightDatum<session_proof::Backend>::to_msl(double height, double & result) const
{
    using namespace geographic_output_proof;
    __ESBMC_assert(this == datum && datum_calls++ == 0 && frame_calls == 1 && frame_rotations == 0 &&
                       geographic->frame.status == Status::success && initialized() &&
                       geographic_frame_proof::same(height, geographic->frame.point.height_ellipsoid_m),
                   "Geographic output converts ellipsoid height with the supplied initialized datum");
    result = geographic->msl;
    return geographic->datum_status;
}
} // namespace formal_eskf::runtime

void check_session_geographic_output(session_proof::Session & session, output_geometry_proof::Arguments input,
                                     output_geometry_proof::Replies outcomes,
                                     geographic_output_proof::GeographicReplies earth, unsigned aliases)
{
    using namespace geographic_output_proof;
    __ESBMC_assume(aliases < 4);
    auto const original_input = input;
    initialize(session, original_input, outcomes);
    geographic = &earth;
    // Both owner-resident and independent source frames are part of the private
    // interface. No callee may mutate any of these borrowed inputs.
    Ned independent = session.m_origin_control.datum_frame;
    auto independent_datum = session.m_height_datum;
    auto independent_origin = session.m_origin;
    working = aliases & 1 ? &session.m_navigation_frame.m_working : &independent;
    datum = aliases & 2 ? &session.m_height_datum : &independent_datum;
    origin = aliases & 2 ? &session.m_origin : &independent_origin;
    frame_calls = datum_calls = projection_calls = 0;
    requested_rotation = earth.frame.rotation;
    auto const before_frame = session.m_navigation_frame;
    auto const before_origin = session.m_origin;
    auto const before_datum_frame = session.m_origin_control.datum_frame;
    auto const before_datum = session.m_height_datum;
    auto const actual = session.geographic_output(input.position, input.velocity, input.attitude, input.angular_rate,
                                                  *working, *datum, *origin);
    __ESBMC_assert(same_arguments(input, original_input), "Geographic output retains every supplied kinematic input");
    __ESBMC_assert(same_configuration(session), "Geographic output retains the lever arm and normalization setting");
    bool const admitted = earth.frame.status == Status::success;
    bool const converted = admitted && outcomes.rotation_status == Status::success;
    bool const projected = converted && outcomes.normalization_status == Status::success;
    Body expected;
    expected.status = earth.frame.status;
    if (admitted)
    {
        expected.rotation = earth.frame.rotation;
        expected.geographic = earth.frame.point;
        expected.geographic_available = true;
        expected.msl_available = before_datum.initialized() && earth.datum_status == Status::success;
        if (before_datum.initialized())
        {
            expected.altitude_msl_m = earth.msl;
        }
        expected.status = outcomes.rotation_status;
        if (converted)
        {
            expected.q_nb = outcomes.normalized;
            expected.status = outcomes.normalization_status;
        }
        if (projected)
        {
            double const down = expected.msl_available
                                    ? before_origin.altitude_msl_m - earth.msl
                                    : before_origin.height_ellipsoid_m - earth.frame.point.height_ellipsoid_m;
            expected.position_n = Vector::from_row_major({double(earth.north), double(earth.east), down});
            expected.velocity_n = product(earth.frame.rotation, input.velocity - outcomes.velocity_offset);
            if (!finite_coefficients(expected.position_n) || !finite_coefficients(expected.velocity_n))
            {
                expected.status = Status::non_finite_result;
            }
        }
    }
    __ESBMC_assert(
        reset_report_proof::same_body(actual, expected),
        "Geographic output keeps projection, ellipsoid/MSL selection, attitude and finite-result status distinct");
    __ESBMC_assert(rotations == 2 && frame_calls == 1 &&
                       datum_calls == unsigned(admitted && before_datum.initialized()) &&
                       frame_rotations == unsigned(admitted) && normalizations == unsigned(converted) &&
                       projection_calls == unsigned(projected),
                   "Geographic output does not project after geographic or attitude failure");
    __ESBMC_assert(same_frame(session.m_navigation_frame, before_frame) &&
                       same_origin(session.m_origin, before_origin) && same_ned(independent, before_datum_frame) &&
                       same_ned(session.m_origin_control.datum_frame, before_datum_frame) &&
                       same_origin(independent_origin, before_origin) &&
                       independent_datum.m_time_us == before_datum.m_time_us &&
                       session.m_height_datum.m_time_us == before_datum.m_time_us &&
                       geographic_frame_proof::same(independent_datum.m_separation, before_datum.m_separation) &&
                       geographic_frame_proof::same(session.m_height_datum.m_separation, before_datum.m_separation),
                   "Geographic output preserves both live and independent frame/datum/reference inputs");
}

void verify_session_geographic_output(session_proof::Session session, output_geometry_proof::Arguments input,
                                      output_geometry_proof::Replies outcomes,
                                      geographic_output_proof::GeographicReplies earth, unsigned aliases)
{
    check_session_geographic_output(session, input, outcomes, earth, aliases);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
