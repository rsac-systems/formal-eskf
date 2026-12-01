// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "geographic_frame.hpp"

namespace configuration_storage_proof
{
using Interval = session_proof::Session::imu_history_type::interval_type;
using Output = session_proof::Session::output_predictor_type;
using ImuRing = formal_eskf::runtime::RingBuffer<Interval, session_proof::Layout::imu_capacity>;
using OutputRing = formal_eskf::runtime::RingBuffer<Output::Sample, session_proof::Layout::imu_capacity>;
using geographic_frame_proof::same;

unsigned default_sample(Interval const & interval)
{
    auto const & input = interval.sample;
    unsigned equal = (interval.time_us == 0) & (interval.start_time_us == 0) & (interval.hold_period_us == 0) &
                     (interval.arrival_time_us == 0) & (input.time_us == 0) & (input.angular_period_us == 0) &
                     (input.acceleration_period_us == 0) & (input.accelerometer_clipping == 0) &
                     (input.gyroscope_clipping == 0) & input.accelerometer_clipping_available &
                     (input.source.accelerometer_id == 0) & (input.source.gyroscope_id == 0) &
                     (input.source.accelerometer_calibration == 0) & (input.source.gyroscope_calibration == 0);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal &= same(input.delta_angle_b(axis), 0.) & same(input.delta_velocity_b(axis), 0.) &
                 same(interval.held_rate.specific_force_b(axis), 0.) &
                 same(interval.held_rate.angular_rate_b(axis), 0.);
    }
    return equal;
}

unsigned default_sample(Output::Sample const & sample)
{
    unsigned equal = (sample.time_us == 0) & (sample.start_time_us == 0) & (sample.angular_period_us == 0) &
                     same(sample.q_nb.q0(), 1.) & same(sample.q_nb.q1(), 0.) & same(sample.q_nb.q2(), 0.) &
                     same(sample.q_nb.q3(), 0.);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal &= same(sample.v_n(axis), 0.) & same(sample.p_n(axis), 0.);
    }
    return equal;
}

} // namespace configuration_storage_proof
