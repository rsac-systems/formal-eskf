// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace magnetic_contract
{
using namespace session_proof;
using Lifecycle = Session::magnetic_lifecycle_type;
using Conditions = Lifecycle::Conditions;
using Sample = Session::MagneticSample;

bool same_conditions(Conditions const & a, Conditions const & b)
{
    return a.enabled == b.enabled && a.ready == b.ready && a.starting_allowed == b.starting_allowed &&
           a.horizontal_aiding == b.horizontal_aiding && a.at_rest == b.at_rest && a.flight_state == b.flight_state &&
           a.heading_consistent == b.heading_consistent && a.heading_aligned == b.heading_aligned;
}

bool same_source(Lifecycle::Source const & a, Lifecycle::Source const & b)
{
    return a.device_id == b.device_id && a.calibration_count == b.calibration_count && a.reference_id == b.reference_id;
}

bool same_sample(Sample const & a, Sample const & b)
{
    return same_source(a.source, b.source) && a.time_us == b.time_us && a.fresh == b.fresh && a.usable == b.usable &&
           covariance_oracle::same_matrix(a.field_b, b.field_b);
}

bool same_lifecycle(Lifecycle const & a, Lifecycle const & b)
{
    auto const & x = a.m_state;
    auto const & y = b.m_state;
    return x.active == y.active && x.action == y.action && x.filter_reset == y.filter_reset &&
           x.stop_reason == y.stop_reason && x.recovery_reason == y.recovery_reason &&
           x.last_field_failure_time_us == y.last_field_failure_time_us && x.start_time_us == y.start_time_us &&
           x.last_fuse_time_us == y.last_fuse_time_us && x.last_reset_time_us == y.last_reset_time_us &&
           a.m_parameters.health_time_us == b.m_parameters.health_time_us &&
           a.m_parameters.maximum_interval_us == b.m_parameters.maximum_interval_us &&
           a.m_parameters.fusion_timeout_us == b.m_parameters.fusion_timeout_us &&
           same_source(a.m_source, b.m_source) && a.m_update_time_us == b.m_update_time_us &&
           a.m_sample_time_us == b.m_sample_time_us && a.m_sample_count == b.m_sample_count &&
           a.m_reset_on_timeout == b.m_reset_on_timeout && a.m_reset_sample_qualified == b.m_reset_sample_qualified &&
           a.m_heading_reset_required == b.m_heading_reset_required;
}

} // namespace magnetic_contract
