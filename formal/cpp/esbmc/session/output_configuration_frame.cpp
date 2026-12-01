// SPDX-License-Identifier: BSD-3-Clause

#include "parameter_frame.hpp"

namespace configuration_frame_proof
{
using Output = session_proof::Session::output_predictor_type;
using Timing = formal_eskf::runtime::TimingParameters;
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

bool check_output(Output & owner, Timing request)
{
    auto const parameters = owner.m_parameters;
    auto const retention = owner.m_retention;
    auto const current = owner.m_current;
    auto const rebase = owner.m_rebase;
    auto const error = owner.m_error;
    auto const accel = owner.m_accel_bias;
    auto const gyro = owner.m_gyro_bias;
    auto const correction = owner.m_angular_rate_correction;
    auto const rate = owner.m_output_angular_rate_b;
    auto const velocity_sum = owner.m_velocity_error_sum;
    auto const position_sum = owner.m_position_error_sum;
    auto const interval = owner.m_filter_interval_s;
    auto const fusion = owner.m_fusion_time_us;
    auto const tracking = owner.m_tracking;
    auto const fault = owner.m_fault;
    auto const length = owner.m_history.m_length;
    auto const count = owner.m_history.m_count;
    auto const oldest = owner.m_history.m_oldest;
    auto const write = owner.m_history.m_write;
    Output::Sample staged[session_proof::Layout::imu_capacity];
    for (unsigned slot = 0; slot < session_proof::Layout::imu_capacity; ++slot)
    {
        staged[slot] = owner.m_staged[slot];
    }

    bool const accepted = owner.configure(request);
    __ESBMC_assert(
        construction_proof::same_output(owner.m_parameters, parameters) &
            imu_proof::same_timing(owner.m_retention, retention) & same_sample(owner.m_current, current) &
            same_sample(owner.m_rebase.current, rebase.current) & same_error(owner.m_rebase.error, rebase.error) &
            same_error(owner.m_error, error) & same_matrix(owner.m_rebase.velocity_sum, rebase.velocity_sum) &
            same_matrix(owner.m_rebase.position_sum, rebase.position_sum) & same_matrix(owner.m_accel_bias, accel) &
            same_matrix(owner.m_gyro_bias, gyro) & same_matrix(owner.m_angular_rate_correction, correction) &
            same_matrix(owner.m_output_angular_rate_b, rate) & same_matrix(owner.m_velocity_error_sum, velocity_sum) &
            same_matrix(owner.m_position_error_sum, position_sum) & same(owner.m_filter_interval_s, interval) &
            (owner.m_fusion_time_us == fusion) & (owner.m_tracking == tracking) & (owner.m_fault == fault) &
            !owner.m_rebase.prepared,
        "Output configuration retains parameters, output, tracking, bias and rebase payloads");
    unsigned workspace_retained = 1;
    for (unsigned slot = 0; slot < session_proof::Layout::imu_capacity; ++slot)
    {
        workspace_retained &= same_sample(owner.m_staged[slot], staged[slot]);
    }
    __ESBMC_assert(workspace_retained, "Output configuration retains every physical workspace sample");
    if (accepted && length != owner.m_configuration.imu_length)
    {
        __ESBMC_assert(owner.m_history.m_count == 0 && owner.m_history.m_oldest == 0 && owner.m_history.m_write == 0,
                       "Changed output allocation clears every ring cursor");
    }
    else
    {
        __ESBMC_assert(owner.m_history.m_count == count && owner.m_history.m_oldest == oldest &&
                           owner.m_history.m_write == write,
                       "Rejected or unchanged output allocation retains every ring cursor");
    }
    return accepted;
}
} // namespace configuration_frame_proof

void verify_session_output_configuration_frame(configuration_frame_proof::Output owner,
                                               formal_eskf::runtime::TimingParameters request)
{
    configuration_frame_proof::check_output(owner, request);
}
