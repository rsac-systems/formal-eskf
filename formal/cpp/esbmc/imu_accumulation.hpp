// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "contracts.hpp"
#include <formal_eskf/runtime/history/imu_input.hpp>
#include <formal_eskf/so3/rotation_vector.hpp>
// The embedded library truncates min(double, double) to int and max
// returns its second argument on ties. Use the existing reference models
// only for these three calls. Native controls use the host standard library.
#ifndef FORMAL_ESKF_TEST_NATIVE
#include "height_support.hpp"
#define min formal_eskf_proof_min
#define max formal_eskf_proof_max
#endif
#define private public
#include <formal_eskf/runtime/sensors/imu/accumulator.hpp>
#undef private
#ifndef FORMAL_ESKF_TEST_NATIVE
#undef max
#undef min
#endif

namespace accumulation_proof
{
using namespace contract_proof;
using namespace formal_eskf::runtime;
constexpr std::size_t capacity = 32;
using Owner = ImuAccumulator<Linalg, capacity>;
using Group = Owner::aggregate_type;
using Parameters = Owner::Parameters;
using Interval = ImuInterval<Linalg>;
using Input = ImuInput<Linalg>;

bool same_source(ImuSource const & a, ImuSource const & b)
{
    return a.accelerometer_id == b.accelerometer_id && a.gyroscope_id == b.gyroscope_id &&
           a.accelerometer_calibration == b.accelerometer_calibration &&
           a.gyroscope_calibration == b.gyroscope_calibration;
}

bool same_input(Input const & a, Input const & b)
{
    return same_source(a.source, b.source) && a.time_us == b.time_us && a.angular_period_us == b.angular_period_us &&
           a.acceleration_period_us == b.acceleration_period_us &&
           a.accelerometer_clipping == b.accelerometer_clipping &&
           a.accelerometer_clipping_available == b.accelerometer_clipping_available &&
           a.gyroscope_clipping == b.gyroscope_clipping && same_vector(a.delta_angle_b, b.delta_angle_b) &&
           same_vector(a.delta_velocity_b, b.delta_velocity_b);
}

bool same_group(Group const & a, Group const & b)
{
    return same_input(a.sample, b.sample) && a.samples == b.samples && same_source(a.first_source, b.first_source) &&
           a.time_us == b.time_us && a.arrival_time_us == b.arrival_time_us && a.start_time_us == b.start_time_us &&
           a.accelerometer_changed == b.accelerometer_changed && a.gyroscope_changed == b.gyroscope_changed &&
           a.accelerometer_clipping == b.accelerometer_clipping && a.has_hold == b.has_hold;
}

bool same_parameters(Parameters const & a, Parameters const & b)
{
    return a.producer == b.producer && same(a.target_interval_s, b.target_interval_s) &&
           same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) &&
           same(a.maximum_angle_rad, b.maximum_angle_rad) && a.minimum_period_us == b.minimum_period_us &&
           a.maximum_period_us == b.maximum_period_us && a.maximum_duration_us == b.maximum_duration_us &&
           a.maximum_window_skew_us == b.maximum_window_skew_us &&
           a.maximum_endpoint_skew_us == b.maximum_endpoint_skew_us &&
           a.maximum_aggregate_window_skew_us == b.maximum_aggregate_window_skew_us &&
           a.maximum_aggregate_endpoint_skew_us == b.maximum_aggregate_endpoint_skew_us;
}

bool same_owner(Owner const & a, Owner const & b)
{
    return same_parameters(a.m_parameters, b.m_parameters) && same_group(a.m_group, b.m_group) &&
           same_vector(a.m_rotation.coefficients(), b.m_rotation.coefficients()) &&
           same_source(a.m_source, b.m_source) && same(a.m_angle_travel, b.m_angle_travel) &&
           same(a.mean_interval_s(), b.mean_interval_s()) && same(a.target_interval_s(), b.target_interval_s()) &&
           same(a.minimum_interval_s(), b.minimum_interval_s()) && a.endpoint() == b.endpoint() &&
           a.required_samples() == b.required_samples();
}
} // namespace accumulation_proof
