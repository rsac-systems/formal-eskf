// SPDX-License-Identifier: BSD-3-Clause

#include "geographic_frame.hpp"
#include "frame_relation.hpp"

#ifndef FORMAL_ESKF_PROOF_FRAME_LOOKUP
#define FORMAL_ESKF_PROOF_FRAME_LOOKUP 0
#endif

namespace frame_lookup_proof
{
using namespace geographic_frame_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
Session const * owner;
Vector offset;
Session::GeographicFrame result;
bool supported;
unsigned stage;
} // namespace frame_lookup_proof

namespace formal_eskf::so3
{
template <>
frame_lookup_proof::Vector rotate<session_proof::Backend>(UnitQuaternion<session_proof::Backend> const & attitude,
                                                          frame_lookup_proof::Vector const & input)
{
    using namespace frame_lookup_proof;
    __ESBMC_assert(stage++ == 0 && &attitude == &owner->m_state.q_nb && &input == &owner->m_sensor_positions.imu_b,
                   "Delayed frame uses the delayed attitude and physical IMU offset");
    return offset;
}
} // namespace formal_eskf::so3

namespace formal_eskf::runtime
{
template <>
session_proof::Session::GeographicFrame session_proof::Session::geographic_frame(vector3_type const & input) const
{
    using namespace frame_lookup_proof;
    __ESBMC_assert(stage++ == 1 && this == owner && same_matrix(input, m_state.p_n - offset),
                   "Delayed frame looks up the body point in the delayed working frame");
    return result;
}

template <>
bool session_proof::Session::output_frame_supported(vector3_type const & position,
                                                    geodesy::GeodeticPosition const & point,
                                                    matrix3_type const & rotation) const
{
    using namespace frame_lookup_proof;
    __ESBMC_assert(stage++ == 2 && this == owner && &position == &m_state.p_n && result.status == Status::success &&
                       same_position(point, result.point) && same_matrix(rotation, result.rotation),
                   "Delayed output axes check the original delayed point and its successful body frame");
    return supported;
}
} // namespace formal_eskf::runtime

void check_session_frame_lookup(session_proof::Session & session, frame_lookup_proof::Vector lever_arm,
                                session_proof::Session::GeographicFrame geographic, bool allowed,
                                frame_lookup_proof::Vector reference)
{
    using namespace frame_lookup_proof;
    static_assert(FORMAL_ESKF_PROOF_FRAME_LOOKUP >= 0 && FORMAL_ESKF_PROOF_FRAME_LOOKUP <= 2);
    owner = &session;
    offset = lever_arm;
    result = geographic;
    supported = allowed;
    stage = 0;
    auto const frame = session.m_navigation_frame;
    auto const state = session.m_state;
    if constexpr (FORMAL_ESKF_PROOF_FRAME_LOOKUP == 0)
    {
        auto const actual = session.delayed_body_frame();
        __ESBMC_assert(stage == 2 && actual.status == geographic.status && same_matrix(actual.ecef, geographic.ecef) &&
                           same_position(actual.point, geographic.point) &&
                           same_matrix(actual.rotation, geographic.rotation),
                       "Delayed body-frame lookup returns the complete producer result including failure");
    }
    else if constexpr (FORMAL_ESKF_PROOF_FRAME_LOOKUP == 1)
    {
        bool const working = frame.m_working.m_initialized;
        auto const actual = session.delayed_output_axes();
        auto const expected = !working                                          ? Matrix::identity()
                              : geographic.status == Status::success && allowed ? geographic.rotation
                                                                                : session.m_origin_control.output_axes;
        __ESBMC_assert(
            same_matrix(actual, expected) &&
                stage == (working ? 2U + unsigned(geographic.status == Status::success) : 0U),
            "Delayed output axes use identity before attachment and held axes for an unsupported geographic frame");
    }
    else
    {
        auto const actual = session.magnetic_reference(reference);
        for (unsigned row = 0; row < 3; ++row)
        {
            double value = 0.;
            for (unsigned column = 0; column < 3; ++column)
            {
                value += frame.m_to_reference.rotation(column, row) * reference(column);
            }
            __ESBMC_assert(geographic_frame_proof::same(actual(row), value),
                           "Magnetic reference rotates fixed axes back into working axes without translating a field");
        }
        __ESBMC_assert(stage == 0, "Magnetic reference requires no geographic point lookup");
    }
    __ESBMC_assert(same_frame(session.m_navigation_frame, frame) && frame_relation::same_state(session.m_state, state),
                   "Frame lookup and magnetic reference preserve all live navigation fields");
}

void verify_session_frame_lookup(session_proof::Session session, frame_lookup_proof::Vector lever_arm,
                                 session_proof::Session::GeographicFrame geographic, bool allowed,
                                 frame_lookup_proof::Vector reference)
{
    check_session_frame_lookup(session, lever_arm, geographic, allowed, reference);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
