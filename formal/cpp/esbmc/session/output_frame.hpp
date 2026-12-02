// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "parameter_frame.hpp"

namespace configuration_frame_proof
{
using Output = session_proof::Session::output_predictor_type;
using geographic_frame_proof::same;
using geographic_frame_proof::same_matrix;

unsigned same_sample(Output::Sample const & a, Output::Sample const & b)
{
    return (a.time_us == b.time_us) & (a.start_time_us == b.start_time_us) &
           (a.angular_period_us == b.angular_period_us) & same(a.q_nb.q0(), b.q_nb.q0()) &
           same(a.q_nb.q1(), b.q_nb.q1()) & same(a.q_nb.q2(), b.q_nb.q2()) & same(a.q_nb.q3(), b.q_nb.q3()) &
           same_matrix(a.v_n, b.v_n) & same_matrix(a.p_n, b.p_n);
}

unsigned same_error(Output::TrackingError const & a, Output::TrackingError const & b)
{
    return same_matrix(a.attitude_b, b.attitude_b) & same_matrix(a.velocity_n, b.velocity_n) &
           same_matrix(a.position_n, b.position_n);
}

} // namespace configuration_frame_proof
