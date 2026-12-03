// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "geographic_frame.hpp"

namespace bias_handoff_proof
{
using namespace session_proof;
using Monitor = Session::bias_stability_type;
using Stability = Monitor::State;
using History = Session::imu_history_type;
using Rest = formal_eskf::runtime::ZeroVelocityUpdate<Backend>::State;

struct Outcomes
{
    bool can_push, push;
};

Session * owner;
Input const * input;
Outcomes outcomes;
std::uint64_t arrival;
unsigned preflights, pushes;
bool changed;

bool same_stability(Stability const & a, Stability const & b)
{
    return geographic_frame_proof::same_matrix(a.anchor, b.anchor) && a.eligible_us == b.eligible_us &&
           a.last_eligible_us == b.last_eligible_us && a.estimate_us == b.estimate_us &&
           a.evaluation_us == b.evaluation_us && a.device_id == b.device_id && a.calibration == b.calibration &&
           a.stable == b.stable && a.learning == b.learning;
}

bool cleared(Stability const & value, std::uint32_t device, std::uint8_t calibration)
{
    bool anchor = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        anchor = anchor && session_proof::same(value.anchor(axis), 0.);
    }
    return anchor && value.eligible_us == 0 && value.last_eligible_us == 0 && value.estimate_us == 0 &&
           value.evaluation_us == 0 && value.device_id == device && value.calibration == calibration && !value.stable &&
           !value.learning;
}

bool same_rest(Rest const & a, Rest const & b)
{
    return a.sample.time_us == b.sample.time_us && a.sample.context_time_us == b.sample.context_time_us &&
           a.sample.known_at_us == b.sample.known_at_us && same_source(a.sample.source, b.sample.source) &&
           a.sample.at_rest == b.sample.at_rest && a.sample.tilt_aligned == b.sample.tilt_aligned &&
           a.sample.vertical_velocity_aiding == b.sample.vertical_velocity_aiding &&
           a.last_success_us == b.last_success_us && a.attempts == b.attempts && a.successes == b.successes &&
           session_proof::same(a.variance, b.variance) && a.status == b.status && a.attempted == b.attempted &&
           a.fused == b.fused;
}
} // namespace bias_handoff_proof

namespace formal_eskf::runtime
{
template <>
bool ImuHistory<session_proof::Backend, session_proof::Layout::imu_capacity>::can_push(input_type const & sample,
                                                                                       std::uint64_t now_us) const
{
    using namespace bias_handoff_proof;
    __ESBMC_assert(this == &owner->m_imu_history && &sample == input && now_us == arrival && preflights++ == 0 &&
                       pushes == 0 && changed,
                   "Source handoff preflights the exact history and input before numerical reset or insertion");
    return outcomes.can_push;
}

template <>
bool ImuHistory<session_proof::Backend, session_proof::Layout::imu_capacity>::push(input_type const & sample,
                                                                                   std::uint64_t now_us)
{
    using namespace bias_handoff_proof;
    __ESBMC_assert(this == &owner->m_imu_history && &sample == input && now_us == arrival && pushes++ == 0 &&
                       preflights == unsigned(changed),
                   "Source handoff inserts the exact received sample once after any required preflight");
    if (outcomes.push)
    {
        m_previous = sample;
    }
    // Ring payload, fault and fusion metadata are producer-owned and are not
    // observed by this caller. No relation between the two Boolean outcomes is
    // assumed: even extra failure combinations must preserve monitor ordering.
    return outcomes.push;
}
} // namespace formal_eskf::runtime

namespace bias_handoff_proof
{
void check(Session & session, Input const & sample, std::uint64_t now, Outcomes supplied)
{
    owner = &session;
    input = &sample;
    outcomes = supplied;
    arrival = now;
    preflights = pushes = 0;
    auto const previous = session.m_imu_history.m_previous;
    auto const old_input = sample;
    auto const old_state = session.m_state;
    Scalar old_covariance[225], new_covariance[225];
    covariance_oracle::flatten(session.m_covariance, old_covariance);
    auto const accel = session.m_accelerometer_stability.state();
    auto const gyro = session.m_gyroscope_stability.state();
    auto const source_times = session.m_imu_source_changes;
    auto const watermark = session.m_bias_stability_completion;
    auto const completed = session.m_completed_fusion_us;
    bool const hold = session.m_bias_stability_hold, air = session.m_bias_stability_in_air;
    auto const rest = session.m_zero_velocity.state();
    bool const resting = session.m_zero_velocity.m_previous_rest;
    auto const time = session.m_time_us, covariance_time = session.m_covariance_time_us;
    auto const operation = session.m_operation, failure_operation = session.m_failure_operation;
    auto const failure_status = session.m_failure_status;
    auto const errors = session.m_statistics.errors, faults = session.m_fault_count;
    bool const fault = session.m_fault;
    bool const accel_changed = previous.source.accelerometer_id != sample.source.accelerometer_id ||
                               previous.source.accelerometer_calibration != sample.source.accelerometer_calibration;
    bool const gyro_changed = previous.source.gyroscope_id != sample.source.gyroscope_id ||
                              previous.source.gyroscope_calibration != sample.source.gyroscope_calibration;
    changed = accel_changed || gyro_changed;
    bool const identified = sample.source.accelerometer_id != 0 && sample.source.gyroscope_id != 0;
    bool const preflight = changed && identified;
    bool const reset_called = preflight && supplied.can_push;
    auto const & prior = session.m_startup.parameters();
    bool const finite = (!accel_changed || std::isfinite(prior.accelerometer_bias_variance)) &&
                        (!gyro_changed || std::isfinite(prior.gyroscope_bias_variance));
    bool const nonnegative = (!accel_changed || !(prior.accelerometer_bias_variance < 0.)) &&
                             (!gyro_changed || !(prior.gyroscope_bias_variance < 0.));
    auto const reset_status = !finite        ? Status::non_finite_input
                              : !nonnegative ? Status::domain_error
                                             : Status::success;
    bool const reset_committed = reset_called && succeeded(reset_status);
    bool const push_called = !changed || (preflight && (!supplied.can_push || reset_committed));
    bool const result_expected = push_called && supplied.push;
    bool const publish = result_expected && (!changed || supplied.can_push);
    bool const reset_accel = publish && accel_changed, reset_gyro = publish && gyro_changed;
    auto const final_operation = push_called && (!changed || supplied.can_push) ? Operation::input
                                 : reset_called                                 ? Operation::bias_reset
                                                                                : operation;
    auto const expected_failure = reset_called && !succeeded(reset_status) ? reset_status : Status::out_of_range;
    bool const new_fault = !result_expected && !fault;

    bool const result = session.admit_imu(sample, now);
    __ESBMC_assert(
        result == result_expected && preflights == unsigned(preflight) && pushes == unsigned(push_called),
        "Source handoff preserves identity/preflight/reset/push failure precedence without assuming success");
    __ESBMC_assert(reset_accel ? cleared(session.m_accelerometer_stability.state(), sample.source.accelerometer_id,
                                         sample.source.accelerometer_calibration)
                               : same_stability(session.m_accelerometer_stability.state(), accel),
                   "Only an admitted accelerometer handoff clears its complete qualification and binds identity");
    __ESBMC_assert(reset_gyro ? cleared(session.m_gyroscope_stability.state(), sample.source.gyroscope_id,
                                        sample.source.gyroscope_calibration)
                              : same_stability(session.m_gyroscope_stability.state(), gyro),
                   "Only an admitted gyroscope handoff clears its complete qualification and binds identity");
    __ESBMC_assert(session.m_imu_source_changes.accelerometer_time_us ==
                           (reset_accel ? sample.time_us : source_times.accelerometer_time_us) &&
                       session.m_imu_source_changes.gyroscope_time_us ==
                           (reset_gyro ? sample.time_us : source_times.gyroscope_time_us) &&
                       session.m_bias_stability_completion == (publish && changed ? completed : watermark) &&
                       session.m_zero_velocity.m_previous_rest == (!(publish && changed) && resting) &&
                       same_rest(session.m_zero_velocity.state(), rest),
                   "Source handoff consumes the old completion and breaks only the rest chain after admission");

    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(
            session_proof::same(session.m_state.b_a(axis),
                                reset_committed && accel_changed ? 0. : old_state.b_a(axis)) &&
                session_proof::same(session.m_state.b_g(axis),
                                    reset_committed && gyro_changed ? 0. : old_state.b_g(axis)),
            "A successful numerical bias reset remains committed even if subsequent history insertion fails");
    }
    covariance_oracle::flatten(session.m_covariance, new_covariance);
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            bool const selected_row = (row >= 9 && row < 12 && accel_changed) || (row >= 12 && gyro_changed);
            bool const selected_column =
                (column >= 9 && column < 12 && accel_changed) || (column >= 12 && gyro_changed);
            Scalar expected = old_covariance[row * 15 + column];
            if (reset_committed && (selected_row || selected_column))
            {
                expected = row != column ? 0.
                           : row < 12    ? prior.accelerometer_bias_variance
                                         : prior.gyroscope_bias_variance;
            }
            __ESBMC_assert(geographic_frame_proof::same(new_covariance[row * 15 + column], expected),
                           "Actual bias reset restricts only selected covariance rows/columns");
        }
    }
    __ESBMC_assert(
        geographic_frame_proof::same_matrix(session.m_state.p_n, old_state.p_n) &&
            geographic_frame_proof::same_matrix(session.m_state.v_n, old_state.v_n) &&
            geographic_frame_proof::same_matrix(session.m_state.q_nb.coefficients(), old_state.q_nb.coefficients()),
        "Actual bias reset retains navigation state");
    __ESBMC_assert(session.m_operation == final_operation && session.m_fault == (fault || !result_expected) &&
                       session.m_statistics.errors == errors + unsigned(new_fault) &&
                       session.m_fault_count == faults + unsigned(new_fault) &&
                       session.m_failure_operation == (new_fault ? final_operation : failure_operation) &&
                       session.m_failure_status == (new_fault ? expected_failure : failure_status),
                   "Source handoff latches only the first failure with its owning operation and exact status");
    __ESBMC_assert(
        same_input(session.m_imu_history.m_previous, result_expected ? sample : previous) &&
            same_input(sample, old_input) && session.m_time_us == time &&
            session.m_covariance_time_us == covariance_time && session.m_completed_fusion_us == completed &&
            session.m_bias_stability_hold == hold && session.m_bias_stability_in_air == air,
        "Handoff retains estimate epochs, independent input and qualification context across producer outcomes");
}
} // namespace bias_handoff_proof

void verify_session_bias_handoff(session_proof::Session session, session_proof::Input input, std::uint64_t arrival,
                                 bias_handoff_proof::Outcomes outcomes)
{
    bias_handoff_proof::check(session, input, arrival, outcomes);
}
