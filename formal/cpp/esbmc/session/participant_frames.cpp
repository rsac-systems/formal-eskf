// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "../output/support.hpp"

using namespace session_proof;

namespace
{
using Output = Session::output_predictor_type;

bool same_sample(Output::Sample const & a, Output::Sample const & b)
{
    bool equal = a.time_us == b.time_us && a.start_time_us == b.start_time_us &&
                 a.angular_period_us == b.angular_period_us && same(a.q_nb.q0(), b.q_nb.q0()) &&
                 same(a.q_nb.q1(), b.q_nb.q1()) && same(a.q_nb.q2(), b.q_nb.q2()) && same(a.q_nb.q3(), b.q_nb.q3());
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal = equal && same(a.p_n(axis), b.p_n(axis)) && same(a.v_n(axis), b.v_n(axis));
    }
    return equal;
}

bool same_error(Output::TrackingError const & a, Output::TrackingError const & b)
{
    bool equal = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal = equal && same(a.attitude_b(axis), b.attitude_b(axis)) && same(a.velocity_n(axis), b.velocity_n(axis)) &&
                same(a.position_n(axis), b.position_n(axis));
    }
    return equal;
}
} // namespace

void check_session_imu_seed_frame(Session::imu_history_type & owner, Input input, std::uint64_t arrival)
{
    Session::imu_history_type::interval_type saved[Layout::imu_capacity];
    auto const configuration = owner.m_configuration;
    auto const length = owner.m_samples.m_length;
    auto const count = owner.m_samples.m_count;
    auto const oldest = owner.m_samples.m_oldest;
    auto const write = owner.m_samples.m_write;
    for (unsigned i = 0; i < Layout::imu_capacity; ++i)
    {
        saved[i] = owner.m_samples.m_samples[i];
    }
    (void)owner.seed(input, arrival);
    __ESBMC_assert(imu_proof::same_configuration(owner.m_configuration, configuration) &&
                       owner.m_samples.m_length == length && owner.m_samples.m_count == count &&
                       owner.m_samples.m_oldest == oldest && owner.m_samples.m_write == write,
                   "IMU seed leaves every history cursor and configuration field unchanged");
    for (unsigned i = 0; i < Layout::imu_capacity; ++i)
    {
        auto const & a = owner.m_samples.m_samples[i];
        auto const & b = saved[i];
        __ESBMC_assert(a.time_us == b.time_us && a.start_time_us == b.start_time_us &&
                           a.hold_period_us == b.hold_period_us && a.arrival_time_us == b.arrival_time_us &&
                           same_input(a.sample, b.sample) && startup_proof::same_imu(a.held_rate, b.held_rate),
                       "IMU seed preserves every field of all sixty-four physical intervals");
    }
}

void check_session_output_seed_frame(Output & owner, State state, std::uint64_t epoch)
{
    Output::Sample history[Layout::imu_capacity], staged[Layout::imu_capacity];
    auto const parameters = owner.m_parameters;
    auto const retention = owner.m_retention;
    auto const configuration = owner.m_configuration;
    auto const rebase = owner.m_rebase;
    auto const error = owner.m_error;
    auto const angular = owner.m_angular_rate_correction;
    auto const rate = owner.m_output_angular_rate_b;
    auto const velocity_sum = owner.m_velocity_error_sum;
    auto const position_sum = owner.m_position_error_sum;
    auto const interval = owner.m_filter_interval_s;
    auto const tracking = owner.m_tracking;
    auto const length = owner.m_history.m_length;
    auto const count = owner.m_history.m_count;
    auto const oldest = owner.m_history.m_oldest;
    auto const write = owner.m_history.m_write;
    for (unsigned i = 0; i < Layout::imu_capacity; ++i)
    {
        history[i] = owner.m_history.m_samples[i];
        staged[i] = owner.m_staged[i];
    }
    (void)owner.seed(state, epoch);
    __ESBMC_assert(output_proof::same_parameters(owner.m_parameters, parameters) &&
                       imu_proof::same_timing(owner.m_retention, retention) &&
                       imu_proof::same_configuration(owner.m_configuration, configuration) &&
                       same(owner.m_filter_interval_s, interval) && owner.m_tracking == tracking &&
                       owner.m_history.m_length == length && owner.m_history.m_count == count &&
                       owner.m_history.m_oldest == oldest && owner.m_history.m_write == write,
                   "Output seed retains all configuration, history metadata and feedback timing");
    __ESBMC_assert(same_sample(owner.m_rebase.current, rebase.current) &&
                       same_error(owner.m_rebase.error, rebase.error) && same_error(owner.m_error, error),
                   "Output seed invalidates the staged rebase without changing its payload or tracking error");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(owner.m_angular_rate_correction(axis), angular(axis)) &&
                           same(owner.m_output_angular_rate_b(axis), rate(axis)) &&
                           same(owner.m_velocity_error_sum(axis), velocity_sum(axis)) &&
                           same(owner.m_position_error_sum(axis), position_sum(axis)) &&
                           same(owner.m_rebase.velocity_sum(axis), rebase.velocity_sum(axis)) &&
                           same(owner.m_rebase.position_sum(axis), rebase.position_sum(axis)),
                       "Output seed preserves every feedback and staged integral coefficient");
    }
    for (unsigned i = 0; i < Layout::imu_capacity; ++i)
    {
        __ESBMC_assert(same_sample(owner.m_history.m_samples[i], history[i]) &&
                           same_sample(owner.m_staged[i], staged[i]),
                       "Output seed preserves all sixty-four retained and workspace samples");
    }
}

void verify_session_imu_seed_frame(Session::imu_history_type owner, Input input, std::uint64_t arrival)
{
    check_session_imu_seed_frame(owner, input, arrival);
}

void verify_session_output_seed_frame(Output owner, State state, std::uint64_t epoch)
{
    check_session_output_seed_frame(owner, state, epoch);
}
