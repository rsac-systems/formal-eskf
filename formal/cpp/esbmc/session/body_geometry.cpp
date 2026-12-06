// SPDX-License-Identifier: BSD-3-Clause

#include "output_geometry_support.hpp"

namespace body_geometry_proof
{
using namespace output_geometry_proof;
Body supplied_body;
bool supported;
unsigned geographic_calls, support_calls;
} // namespace body_geometry_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::BodyOutput
session_proof::Session::geographic_output(vector3_type const & position, vector3_type const & velocity,
                                          quaternion_type const & attitude, vector3_type const & angular,
                                          geographic_frame_type const & working, height_datum_type const & datum,
                                          NavigationOrigin const & origin) const
{
    using namespace body_geometry_proof;
    __ESBMC_assert(this == owner && geographic_calls++ == 0 && rotations == 2 && frame_rotations == 0 &&
                       same_matrix(position, arguments->position) && same_matrix(velocity, arguments->velocity) &&
                       same_matrix(attitude.coefficients(), arguments->attitude.coefficients()) &&
                       same_matrix(angular, arguments->angular_rate) && &working == &m_navigation_frame.m_working &&
                       &datum == &m_height_datum && &origin == &m_origin,
                   "Body geometry forwards the original IMU-point estimate and live frame/datum/reference owners");
    return supplied_body;
}

template <>
bool session_proof::Session::output_frame_supported(vector3_type const & position,
                                                    geodesy::GeodeticPosition const & point,
                                                    matrix3_type const & axes) const
{
    using namespace body_geometry_proof;
    __ESBMC_assert(this == owner && geographic_calls == 1 && support_calls++ == 0 && frame_rotations == 0 &&
                       supplied_body.status == Status::success && same_matrix(position, arguments->position) &&
                       same_position(point, supplied_body.geographic) && same_matrix(axes, supplied_body.rotation),
                   "Body geometry checks geographic support only after successful construction");
    return supported;
}
} // namespace formal_eskf::runtime

void check_session_body_geometry(session_proof::Session & session, output_geometry_proof::Arguments input,
                                 output_geometry_proof::Replies outcomes, output_geometry_proof::Body geographic,
                                 bool allowed)
{
    using namespace body_geometry_proof;
    auto const original_input = input;
    initialize(session, original_input, outcomes);
    supplied_body = geographic;
    supported = allowed;
    geographic_calls = support_calls = 0;
    requested_rotation = session.m_origin_control.output_axes;
    auto const before_frame = session.m_navigation_frame;
    auto const before_state = session.m_state;
    auto const before_origin = session.m_origin;
    bool const initialized = session.m_initialized;
    bool const msl_initialized = session.m_msl_initialized;
    bool const attached = session.m_navigation_frame.m_working.m_initialized;
    bool const accepted = attached && geographic.status == Status::success && allowed;
    auto const actual = session.body_output(input.position, input.velocity, input.attitude, input.angular_rate);
    __ESBMC_assert(same_arguments(input, original_input), "Body geometry retains every supplied kinematic input");
    __ESBMC_assert(same_configuration(session), "Body geometry retains the lever arm and normalization setting");
    Body expected;
    if (!attached && initialized)
    {
        expected.rotation = Matrix::identity();
        expected.q_nb = input.attitude;
        expected.position_n = input.position - outcomes.position_offset;
        expected.velocity_n = input.velocity - outcomes.velocity_offset;
        expected.msl_available = msl_initialized;
        if (msl_initialized)
        {
            expected.altitude_msl_m = before_origin.altitude_msl_m - expected.position_n(2);
        }
        expected.status = finite_coefficients(expected.position_n) && finite_coefficients(expected.velocity_n) &&
                                  finite_coefficients(input.attitude.coefficients())
                              ? Status::success
                              : Status::non_finite_result;
    }
    else if (accepted)
    {
        expected = geographic;
    }
    else if (attached)
    {
        expected.rotation = requested_rotation;
        expected.status = outcomes.rotation_status;
        if (outcomes.rotation_status == Status::success)
        {
            expected.status = outcomes.normalization_status;
            expected.q_nb = outcomes.normalized;
        }
        expected.position_n = product(requested_rotation, input.position - outcomes.position_offset);
        expected.velocity_n = product(requested_rotation, input.velocity - outcomes.velocity_offset);
    }
    bool const fallback = attached && !accepted;
    __ESBMC_assert(reset_report_proof::same_body(actual, expected),
                   "Body geometry preserves local, geographic and attitude-only fallback fields without manufacturing "
                   "availability");
    __ESBMC_assert(rotations == 2 && geographic_calls == unsigned(attached) &&
                       support_calls == unsigned(attached && geographic.status == Status::success) &&
                       frame_rotations == unsigned(fallback) &&
                       normalizations == unsigned(fallback && outcomes.rotation_status == Status::success),
                   "Body geometry stops each fallible branch at its first failure");
    __ESBMC_assert(same_frame(session.m_navigation_frame, before_frame) &&
                       frame_relation::same_state(session.m_state, before_state) &&
                       same_origin(session.m_origin, before_origin) && session.m_initialized == initialized &&
                       session.m_msl_initialized == msl_initialized &&
                       same_matrix(session.m_origin_control.output_axes, requested_rotation),
                   "Body geometry never publishes changes to the estimate or navigation owners");
}

void verify_session_body_geometry(session_proof::Session session, output_geometry_proof::Arguments input,
                                  output_geometry_proof::Replies outcomes, output_geometry_proof::Body geographic,
                                  bool allowed)
{
    check_session_body_geometry(session, input, outcomes, geographic, allowed);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
