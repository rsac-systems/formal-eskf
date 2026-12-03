// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <output/boundary.hpp>

namespace output_correspondence
{
using namespace output_proof;
static_assert(FORMAL_ESKF_PROOF_FRAME_FIRST == 0 && FORMAL_ESKF_PROOF_FRAME_END == 64);

void initialize(Output & result, std::size_t length, std::size_t count, std::size_t oldest)
{
    auto & ring = result.m_history;
    ring.m_length = length;
    ring.m_count = count;
    ring.m_oldest = oldest;
    ring.m_write = (oldest + count) % length;
    result.m_fusion_time_us = 100000;
    result.m_filter_interval_s = Scalar{0.004};
    result.m_tracking = true;
    result.m_rebase.prepared = true;
    for (std::size_t slot = 0; slot < 64; ++slot)
    {
        auto & sample = ring.m_samples[slot];
        auto const rank = (slot + length - oldest) % length;
        sample.time_us = 104000 + rank * 4000;
        sample.start_time_us = sample.time_us - 4000;
        sample.angular_period_us = 4000;
        sample.q_nb.m_q0 = Scalar{1};
        sample.q_nb.m_q1 = Scalar{0.125};
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            sample.v_n(axis) = Scalar(slot + 1) / Scalar{16} + Scalar(axis);
            sample.p_n(axis) = Scalar(slot + 2) + Scalar(axis) / Scalar{4};
            result.m_staged[slot].v_n(axis) = -Scalar(slot + axis + 1);
            result.m_staged[slot].p_n(axis) = Scalar(slot + axis + 3);
        }
        result.m_staged[slot].time_us = slot + 13;
        result.m_staged[slot].q_nb.m_q2 = -Scalar{0};
    }
    auto const newest = (oldest + (count == 0 ? 0 : count - 1)) % length;
    result.m_current = ring.m_samples[newest];
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        result.m_accel_bias(axis) = Scalar(axis + 1) / Scalar{8};
        result.m_gyro_bias(axis) = -Scalar(axis + 1) / Scalar{16};
        result.m_output_angular_rate_b(axis) = Scalar(axis + 1);
        result.m_angular_rate_correction(axis) = -Scalar{0};
        result.m_velocity_error_sum(axis) = Scalar(axis + 1) / Scalar{4};
        result.m_position_error_sum(axis) = -Scalar(axis + 1) / Scalar{8};
        result.m_rebase.current.v_n(axis) = Scalar(axis + 3);
        result.m_rebase.velocity_sum(axis) = Scalar(axis + 5);
    }
}

void compare(Output & expected, Output & actual)
{
    output_frames::owner = &expected;
    output_frames::capture();
    output_frames::owner = &actual;
    output_frames::check();
}

// Native fixtures respect the non-copyable owner. Copy typed fields through the
// existing complete frame description, then verify both owners agree before use.
void copy_fixture(Output & source, Output & destination)
{
    output_frames::owner = &source;
    output_frames::capture();
    output_frames::owner = &destination;
    output_boundary::restore_outer();
    for (std::size_t slot = 0; slot < 64; ++slot)
    {
        destination.m_history.m_samples[slot] = source.m_history.m_samples[slot];
    }
    compare(source, destination);
}

} // namespace output_correspondence
