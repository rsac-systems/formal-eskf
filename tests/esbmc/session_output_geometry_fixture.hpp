// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "session_navigation_fixture.hpp"

namespace output_geometry_fixture
{
using namespace output_geometry_proof;

void prepare(Session & session, Arguments & input, Replies & outcomes, unsigned flags, double value)
{
    session.m_navigation_frame = navigation_fixture::frame(5.);
    session.m_navigation_frame.m_working.m_initialized = (flags & 1) != 0;
    session.m_initialized = (flags & 2) != 0;
    session.m_msl_initialized = (flags & 4) != 0;
    session.m_height_datum.m_time_us = (flags & 4) ? 19 : 0;
    session.m_height_datum.m_separation = 22.;
    session.m_origin_control.datum_frame = navigation_fixture::ned(12., true);
    session.m_origin.altitude_msl_m = 220.;
    session.m_origin.height_ellipsoid_m = 242.;
    session.m_origin_control.output_axes = Matrix::from_row_major({0., 1., 0., -1., 0., 0., 0., 0., 1.});
    session.m_sensor_positions.imu_b = Vector::from_row_major({.2, -.3, .4});
    input.position = Vector::from_row_major({1., 2., value});
    input.velocity = Vector::from_row_major({-1., value, 2.});
    input.angular_rate = Vector::from_row_major({.5, -.25, 1.});
    input.attitude = session.m_navigation_frame.m_candidate.state.q_nb;
    outcomes.position_offset = Vector::from_row_major({.1, .2, -.3});
    outcomes.velocity_offset = Vector::from_row_major({-.2, .3, .1});
    outcomes.rotation = session.m_navigation_frame.m_candidate.rotation;
    outcomes.normalized = session.m_navigation_frame.m_candidate.state.q_nb;
    outcomes.rotation_status = flags & 8 ? Status::success : Status::non_finite_input;
    outcomes.normalization_status = flags & 16 ? Status::success : Status::out_of_range;
}
} // namespace output_geometry_fixture
