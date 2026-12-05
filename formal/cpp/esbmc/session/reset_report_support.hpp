// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"
#include "frame_relation.hpp"

namespace reset_report_proof
{
using namespace session_proof;
using Report = Session::ResetReport;
using Body = Session::BodyOutput;
using Vector = Session::vector3_type;
using Quaternion = Session::quaternion_type;

inline bool same_report(Report const & a, Report const & b)
{
    return frame_relation::same_matrix(a.attitude_delta.coefficients(), b.attitude_delta.coefficients()) &&
           frame_relation::same_matrix(a.position_delta, b.position_delta) &&
           frame_relation::same_matrix(a.velocity_delta, b.velocity_delta) &&
           frame_relation::same(a.height_delta, b.height_delta) &&
           frame_relation::same(a.vertical_velocity_delta, b.vertical_velocity_delta) &&
           a.attitude_time_us == b.attitude_time_us && a.position_time_us == b.position_time_us &&
           a.velocity_time_us == b.velocity_time_us && a.height_time_us == b.height_time_us &&
           a.vertical_velocity_time_us == b.vertical_velocity_time_us && a.attitude_count == b.attitude_count &&
           a.position_count == b.position_count && a.velocity_count == b.velocity_count &&
           a.height_count == b.height_count && a.vertical_velocity_count == b.vertical_velocity_count &&
           a.odometry_count == b.odometry_count;
}

inline bool same_body(Body const & a, Body const & b)
{
    auto const & x = a.epoch;
    auto const & y = b.epoch;
    return x.session_id == y.session_id && x.seed_time_us == y.seed_time_us && x.frame_epoch == y.frame_epoch &&
           x.reference_time_us == y.reference_time_us && x.sample_time_us == y.sample_time_us &&
           a.binding == b.binding && a.status == b.status && frame_relation::same_matrix(a.position_n, b.position_n) &&
           frame_relation::same_matrix(a.velocity_n, b.velocity_n) &&
           frame_relation::same_matrix(a.q_nb.coefficients(), b.q_nb.coefficients()) &&
           frame_relation::same_matrix(a.rotation, b.rotation) &&
           frame_relation::same(a.geographic.latitude_deg, b.geographic.latitude_deg) &&
           frame_relation::same(a.geographic.longitude_deg, b.geographic.longitude_deg) &&
           frame_relation::same(a.geographic.height_ellipsoid_m, b.geographic.height_ellipsoid_m) &&
           frame_relation::same(a.altitude_msl_m, b.altitude_msl_m) &&
           a.geographic_available == b.geographic_available && a.msl_available == b.msl_available;
}
} // namespace reset_report_proof
