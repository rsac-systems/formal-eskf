// SPDX-License-Identifier: BSD-3-Clause

#include "reset_report_support.hpp"

// Report policy is separate from output reconstruction and from the scalar
// library. Arbitrary hypot replies include failure-like non-finite values; this
// method has no status return and must retain its actual comparison behavior.
void check_session_output_report(session_proof::Session & session, session_proof::Session::BodyOutput before,
                                 session_proof::Session::BodyOutput after, session_proof::Session::OutputReset request,
                                 bool current, double first_hypot, double second_hypot)
{
    using namespace reset_report_proof;
    auto const state = session.m_state;
    auto const covariance = session.m_covariance;
    auto const time = session.m_time_us;
    auto const covariance_time = session.m_covariance_time_us;
    auto const fault = session.m_fault;
    auto expected = session.m_resets;
    auto const previous_before = before;
    auto const previous_after = after;
    auto const position = after.position_n - before.position_n;
    auto const velocity = after.velocity_n - before.velocity_n;
    // Compare both full coefficient tuples independently of the production predicate.
    auto const & a = before.q_nb;
    auto const & b = after.q_nb;
    bool const equal = b.q0() == a.q0() && b.q1() == a.q1() && b.q2() == a.q2() && b.q3() == a.q3();
    bool const opposite = b.q0() == -a.q0() && b.q1() == -a.q1() && b.q2() == -a.q2() && b.q3() == -a.q3();
    auto const rotation = (equal || opposite) ? Quaternion::identity() : b * a.inverse();
    auto const imaginary = rotation.coefficients().template segment<1, 3>();
    // Numerical producer contracts own quaternion multiplication and max_abs.
    // This policy check does not assert a norm or rotation error bound.
    double const rotation_amount = formal_eskf::linalg::max_abs(imaginary);
    auto const & settings = session.m_settings.output;
    bool const rotated = current && rotation_amount > settings.attitude_reset_resolution &&
                         formal_eskf::linalg::squared_norm(session.m_sensor_positions.imu_b) > 0.;
    bool const position_probe = current && !(request.horizontal_position || rotated);
    bool const velocity_probe = current && !(request.velocity || rotated);
    double const velocity_hypot = position_probe ? second_hypot : first_hypot;
    bool const record_position = request.horizontal_position || rotated ||
                                 (position_probe && first_hypot > settings.position_reset_resolution_m);
    bool const record_height = request.height_count != 0 || rotated ||
                               (current && std::abs(position(2)) > settings.position_reset_resolution_m);
    bool const record_velocity =
        request.velocity || rotated || (velocity_probe && velocity_hypot > settings.velocity_reset_resolution_m_s);
    bool const record_vertical = request.vertical_velocity || rotated ||
                                 (current && std::abs(velocity(2)) > settings.velocity_reset_resolution_m_s);
    bool const record_attitude = request.attitude || (current && rotation_amount > settings.attitude_reset_resolution);

    if (record_position)
    {
        for (unsigned axis = 0; axis < 2; ++axis)
        {
            expected.position_delta(axis) =
                expected.position_time_us == time ? expected.position_delta(axis) + position(axis) : position(axis);
        }
        expected.position_time_us = time;
        expected.position_count = static_cast<std::uint8_t>(expected.position_count + 1U);
    }
    if (record_height)
    {
        expected.height_delta = expected.height_time_us == time ? expected.height_delta + position(2) : position(2);
        expected.height_time_us = time;
        expected.height_count =
            static_cast<std::uint8_t>(expected.height_count + (request.height_count == 0 ? 1U : request.height_count));
    }
    if (record_velocity)
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expected.velocity_delta(axis) =
                expected.velocity_time_us == time ? expected.velocity_delta(axis) + velocity(axis) : velocity(axis);
        }
        expected.velocity_time_us = time;
        expected.velocity_count = static_cast<std::uint8_t>(expected.velocity_count + 1U);
    }
    if (record_vertical)
    {
        expected.vertical_velocity_delta =
            expected.vertical_velocity_time_us == time ? expected.vertical_velocity_delta + velocity(2) : velocity(2);
        expected.vertical_velocity_time_us = time;
        expected.vertical_velocity_count = static_cast<std::uint8_t>(expected.vertical_velocity_count + 1U);
    }
    if (record_attitude)
    {
        expected.attitude_delta = expected.attitude_time_us == time ? rotation * expected.attitude_delta : rotation;
        expected.attitude_time_us = time;
        expected.attitude_count = static_cast<std::uint8_t>(expected.attitude_count + 1U);
    }
    unsigned const requested_count = unsigned(request.height_count) + unsigned(request.vertical_velocity);
    expected.odometry_count =
        static_cast<std::uint8_t>(expected.odometry_count + (requested_count == 0 ? 1U : requested_count));
    startup_proof::Math::hypot = {first_hypot, second_hypot, 0., 0., 0., 0., 0};

    session.record_output_reset(before, after, request, current);

    __ESBMC_assert(same_report(session.m_resets, expected),
                   "Output report selects the requested or resolved body deltas, retains epochs and wraps counters");
    auto const & calls = startup_proof::Math::hypot;
    __ESBMC_assert(calls.calls == unsigned(position_probe) + unsigned(velocity_probe),
                   "Output report evaluates horizontal norms only for unresolved current-output reset decisions");
    if (position_probe)
    {
        __ESBMC_assert(frame_relation::same(calls.y0, position(0)) && frame_relation::same(calls.x0, position(1)),
                       "Output position report measures the horizontal body-position delta");
    }
    if (velocity_probe)
    {
        __ESBMC_assert(frame_relation::same(position_probe ? calls.y1 : calls.y0, velocity(0)) &&
                           frame_relation::same(position_probe ? calls.x1 : calls.x0, velocity(1)),
                       "Output velocity report measures the horizontal body-velocity delta");
    }
    __ESBMC_assert(frame_relation::same_state(session.m_state, state) &&
                       frame_relation::same_matrix(session.m_covariance, covariance) && session.m_time_us == time &&
                       session.m_covariance_time_us == covariance_time && session.m_fault == fault,
                   "Reset reporting never changes the estimator, covariance or failure state");
    __ESBMC_assert(same_body(before, previous_before) && same_body(after, previous_after),
                   "Reset reporting preserves complete borrowed before and after body estimates");
}

void verify_session_output_report(session_proof::Session session, session_proof::Session::BodyOutput before,
                                  session_proof::Session::BodyOutput after, session_proof::Session::OutputReset request,
                                  bool current, double first_hypot, double second_hypot)
{
    check_session_output_report(session, before, after, request, current, first_hypot, second_hypot);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
