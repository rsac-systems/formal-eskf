// SPDX-License-Identifier: BSD-3-Clause

#include "reset_report_support.hpp"

// This property owns epoch selection, accumulation direction and the report
// write footprint. Quaternion/vector arithmetic remains its matching producer.
void verify_session_reset_report(reset_report_proof::Report report, std::uint64_t time,
                                 reset_report_proof::Quaternion rotation, reset_report_proof::Vector delta,
                                 std::uint8_t count)
{
    using namespace reset_report_proof;
    auto expected = report;
    auto const old_rotation = rotation;
    auto const old_delta = delta;
    constexpr unsigned group = FORMAL_ESKF_PROOF_RESET_GROUP;
    static_assert(group < 5);
    if constexpr (group == 0)
    {
        expected.attitude_delta = time == report.attitude_time_us ? rotation * report.attitude_delta : rotation;
        expected.attitude_time_us = time;
        expected.attitude_count = static_cast<std::uint8_t>(report.attitude_count + 1U);
        report.record_attitude(time, rotation);
    }
    else if constexpr (group == 1)
    {
        for (unsigned axis = 0; axis < 2; ++axis)
        {
            expected.position_delta(axis) =
                time == report.position_time_us ? report.position_delta(axis) + delta(axis) : delta(axis);
        }
        expected.position_time_us = time;
        expected.position_count = static_cast<std::uint8_t>(report.position_count + 1U);
        report.record_position(time, Session::vector2_type::from_row_major({delta(0), delta(1)}));
    }
    else if constexpr (group == 2)
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expected.velocity_delta(axis) =
                time == report.velocity_time_us ? report.velocity_delta(axis) + delta(axis) : delta(axis);
        }
        expected.velocity_time_us = time;
        expected.velocity_count = static_cast<std::uint8_t>(report.velocity_count + 1U);
        report.record_velocity(time, delta);
    }
    else if constexpr (group == 3)
    {
        expected.height_delta = time == report.height_time_us ? report.height_delta + delta(2) : delta(2);
        expected.height_time_us = time;
        expected.height_count = static_cast<std::uint8_t>(report.height_count + count);
        report.record_height(time, delta(2), count);
    }
    else
    {
        expected.vertical_velocity_delta =
            time == report.vertical_velocity_time_us ? report.vertical_velocity_delta + delta(2) : delta(2);
        expected.vertical_velocity_time_us = time;
        expected.vertical_velocity_count = static_cast<std::uint8_t>(report.vertical_velocity_count + 1U);
        report.record_vertical_velocity(time, delta(2));
    }

    __ESBMC_assert(same_report(report, expected),
                   "Reset report keeps exact epoch accumulation, modulo counters and every unrelated field");
    __ESBMC_assert(frame_relation::same_matrix(rotation.coefficients(), old_rotation.coefficients()) &&
                       frame_relation::same_matrix(delta, old_delta),
                   "Reset reporting preserves its complete borrowed inputs");
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
