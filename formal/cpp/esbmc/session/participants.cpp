// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using namespace session_proof;
using Continuity = Session::continuity_type;

void check_session_continuity_seed(Continuity & owner, std::uint64_t epoch)
{
    auto const before = owner.m_state;
    auto const p = owner.m_parameters;
    bool const valid = std::isfinite(p.position_variance_limit) && p.position_variance_limit > 0 &&
                       std::isfinite(p.velocity_variance_limit) && p.velocity_variance_limit > 0 &&
                       std::isfinite(p.heading_variance_limit) && p.heading_variance_limit >= 0 &&
                       std::isfinite(p.heading_noise_variance) && p.heading_noise_variance > 0 &&
                       p.heading_interval_us > 0 && std::isfinite(p.velocity_limit) && p.velocity_limit > 0 &&
                       std::isfinite(p.bias_direction_cosine) && p.bias_direction_cosine >= 0 &&
                       p.bias_direction_cosine < 1;
    bool const accepted = valid && epoch != 0 && before.epoch_us == 0;
    bool const result = owner.seed(epoch);
    auto const & after = owner.m_state;
    __ESBMC_assert(
        result == accepted && after.epoch_us == (accepted ? epoch : before.epoch_us) &&
            after.translation_attempt_us == (accepted ? epoch : before.translation_attempt_us) &&
            after.heading_attempt_us == (accepted ? epoch : before.heading_attempt_us),
        "Continuity seed accepts its complete parameter/epoch domain and publishes all three clocks together");
    __ESBMC_assert(
        after.heading == before.heading && after.frame_epoch == before.frame_epoch &&
            after.translation_updates == before.translation_updates &&
            after.heading_updates == before.heading_updates && after.velocity_limits == before.velocity_limits &&
            after.position.m_rank == before.position.m_rank && after.velocity.m_rank == before.velocity.m_rank,
        "Continuity seed does not fabricate observable subspaces, updates or frame changes");
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(same(after.position.m_axes(row, column), before.position.m_axes(row, column)) &&
                               same(after.velocity.m_axes(row, column), before.velocity.m_axes(row, column)),
                           "Continuity seed retains every position and velocity subspace coefficient");
        }
    }
    auto const & retained = owner.m_parameters;
    __ESBMC_assert(same(retained.position_variance_limit, p.position_variance_limit) &&
                       same(retained.velocity_variance_limit, p.velocity_variance_limit) &&
                       same(retained.heading_variance_limit, p.heading_variance_limit) &&
                       same(retained.heading_noise_variance, p.heading_noise_variance) &&
                       retained.heading_interval_us == p.heading_interval_us &&
                       same(retained.velocity_limit, p.velocity_limit) &&
                       same(retained.bias_direction_cosine, p.bias_direction_cosine),
                   "Continuity seed retains its complete configuration");
}

void check_session_imu_seed(Session::imu_history_type & owner, Input input, std::uint64_t arrival)
{
    using ImuOwner = Session::imu_history_type;
    auto const previous = owner.m_previous;
    auto const timing = owner.m_timing;
    auto const fault = owner.m_fault;
    auto const fusion_time = owner.m_fusion_time_us;
    auto const supplied = input;
    bool const accepted = owner.m_samples.valid() && previous.time_us == 0 && fault == ImuOwner::Fault::none &&
                          formal_eskf::runtime::valid_imu_input(input, arrival, timing);
    bool const result = owner.seed(input, arrival);
    __ESBMC_assert(result == accepted && owner.m_fusion_time_us == (accepted ? input.time_us : fusion_time),
                   "IMU seed combines actual admission with history readiness and publishes the sample epoch");
    if (accepted)
    {
        __ESBMC_assert(same_input(owner.m_previous, supplied), "IMU seed retains the complete admitted input");
    }
    else
    {
        __ESBMC_assert(same_input(owner.m_previous, previous), "Rejected IMU seed retains the complete previous input");
    }
    __ESBMC_assert(imu_proof::same_timing(owner.m_timing, timing) && owner.m_fault == fault &&
                       same_input(input, supplied),
                   "IMU seeding preserves timing, fault classification and supplied sample");
}

void check_session_output_seed(Session::output_predictor_type & owner, State state, std::uint64_t epoch)
{
    using Output = Session::output_predictor_type;
    auto const current = owner.m_current;
    auto const accel_bias = owner.m_accel_bias;
    auto const gyro_bias = owner.m_gyro_bias;
    auto const fusion_time = owner.m_fusion_time_us;
    auto const fault = owner.m_fault;
    auto const supplied = state;
    bool const accepted = owner.m_history.valid() && current.time_us == 0 && fault == Output::Fault::none &&
                          epoch != 0 && owner.valid_state(state);
    bool const result = owner.seed(state, epoch);
    auto const & after = owner.m_current;
    __ESBMC_assert(result == accepted && !owner.m_rebase.prepared && owner.m_fault == fault &&
                       after.time_us == (accepted ? epoch : current.time_us) &&
                       after.start_time_us == (accepted ? epoch : current.start_time_us) &&
                       after.angular_period_us == (accepted ? 0 : current.angular_period_us) &&
                       owner.m_fusion_time_us == (accepted ? epoch : fusion_time),
                   "Output seed invalidates pending rebase, then publishes its complete clocks only on admission");
    auto const & attitude = after.q_nb;
    __ESBMC_assert(same(attitude.q0(), accepted ? state.q_nb.q0() : current.q_nb.q0()) &&
                       same(attitude.q1(), accepted ? state.q_nb.q1() : current.q_nb.q1()) &&
                       same(attitude.q2(), accepted ? state.q_nb.q2() : current.q_nb.q2()) &&
                       same(attitude.q3(), accepted ? state.q_nb.q3() : current.q_nb.q3()),
                   "Output seed publishes every attitude coefficient or preserves the old attitude");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(
            same(after.p_n(axis), accepted ? state.p_n(axis) : current.p_n(axis)) &&
                same(after.v_n(axis), accepted ? state.v_n(axis) : current.v_n(axis)) &&
                same(owner.m_accel_bias(axis), accepted ? state.b_a(axis) : accel_bias(axis)) &&
                same(owner.m_gyro_bias(axis), accepted ? state.b_g(axis) : gyro_bias(axis)),
            "Output seed publishes all position, velocity and bias coefficients or preserves them on failure");
    }
    __ESBMC_assert(startup_proof::same_state(state, supplied), "Output seeding preserves the supplied complete state");
}

void verify_session_continuity_seed(Continuity owner, std::uint64_t epoch)
{
    check_session_continuity_seed(owner, epoch);
}

void verify_session_imu_seed(Session::imu_history_type owner, Input input, std::uint64_t arrival)
{
    check_session_imu_seed(owner, input, arrival);
}

void verify_session_output_seed(Session::output_predictor_type owner, State state, std::uint64_t epoch)
{
    check_session_output_seed(owner, state, epoch);
}
