// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#include "vertical_reset_contract.hpp"

using session_proof::Input;
using session_proof::same;
using session_proof::same_input;
using session_proof::Scalar;
using session_proof::Session;
using session_proof::Status;

bool session_startup_admissible(Session const & owner, Input const & input, std::uint64_t arrival)
{
    auto const epoch = owner.m_time_us;
    auto const maximum_age = owner.m_settings.output.maximum_age_us;
    auto const & timing = owner.m_imu_timing;
    return input.time_us > epoch && input.time_us <= arrival && arrival - input.time_us <= maximum_age &&
           input.angular_period_us >= timing.minimum_period_us && input.angular_period_us <= timing.maximum_period_us &&
           input.acceleration_period_us >= timing.minimum_period_us &&
           input.acceleration_period_us <= timing.maximum_period_us && input.accelerometer_clipping == 0 &&
           input.gyroscope_clipping == 0;
}

void check_session_startup_admission(Session & owner, Input input, std::uint64_t arrival)
{
    auto const supplied = input;
    auto const timing = owner.m_imu_timing;
    auto const epoch = owner.m_time_us;
    auto const maximum_age = owner.m_settings.output.maximum_age_us;
    auto const nominal = owner.m_settings.imu.nominal_interval_s;
    auto const previous_average = owner.m_average_imu_interval;
    auto const rejections = owner.m_statistics.rejections;
    auto const fault = owner.m_fault;
    auto const initialized = owner.m_initialized;
    auto const phase = owner.m_phase;
    auto const gravity = owner.m_gravity;

    // Snapshot scalar fields, not the verifier's std::array-containing State copy.
    auto const likelihood = owner.m_vertical_health.m_state.likelihood;
    auto const bad_clipping = owner.m_vertical_health.m_state.bad_clipping;
    auto const bad_sample = owner.m_vertical_health.m_state.bad_sample;
    auto const bad_vertical = owner.m_vertical_health.m_state.bad_vertical_acceleration;
    auto const last_bad = owner.m_vertical_health.m_state.last_bad_time_us;
    auto const last_good = owner.m_vertical_health.m_state.last_good_time_us;
    auto const last_update = owner.m_vertical_health.m_state.last_update_time_us;
    std::uint16_t clipping[3];
    bool accelerometer[3], gyroscope[3];
    auto const bias_status = owner.m_bias_learning_result.status;
    auto const high_dynamics = owner.m_bias_learning_result.high_dynamics;
    auto const force_peak = owner.m_bias_learning_result.specific_force_peak;
    auto const rate_peak = owner.m_bias_learning_result.angular_rate_peak;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        clipping[axis] = owner.m_vertical_health.m_state.clip_count[axis];
        accelerometer[axis] = owner.m_bias_learning_result.bias_update.accelerometer[axis];
        gyroscope[axis] = owner.m_bias_learning_result.bias_update.gyroscope[axis];
    }

    bool const admitted = session_startup_admissible(owner, input, arrival);
    bool const result = owner.accept_imu(input, arrival);
    __ESBMC_assert(result == admitted && owner.m_statistics.rejections == rejections + !admitted,
                   "Startup admission uses increasing fresh time, both inclusive periods and no reported clipping");
    auto const & after_bias = owner.m_bias_learning_result;
    __ESBMC_assert(after_bias.status == (admitted ? bias_status : Status::success) &&
                       after_bias.high_dynamics == (admitted ? high_dynamics : true) &&
                       same(after_bias.specific_force_peak, admitted ? force_peak : Scalar{0}) &&
                       same(after_bias.angular_rate_peak, admitted ? rate_peak : Scalar{0}),
                   "Rejected startup input clears stale bias permissions and motion evidence");
    auto const & after_vertical = owner.m_vertical_health.m_state;
    __ESBMC_assert(after_vertical.likelihood ==
                           (admitted ? likelihood : Session::vertical_health_type::Likelihood::low) &&
                       after_vertical.bad_clipping == (admitted && bad_clipping) &&
                       after_vertical.bad_sample == (admitted && bad_sample) &&
                       after_vertical.bad_vertical_acceleration == (admitted && bad_vertical) &&
                       after_vertical.last_bad_time_us == (admitted ? last_bad : 0) &&
                       after_vertical.last_good_time_us == (admitted ? last_good : 0) &&
                       after_vertical.last_update_time_us == (admitted ? last_update : 0),
                   "Rejected startup input clears all vertical-health qualifications and clocks");
    auto const & after = owner.m_gravity;
    auto const & sampler = after.sampler;
    auto const & prior_sampler = gravity.sampler;
    __ESBMC_assert(after.active == (admitted && gravity.active) &&
                       after.clipping_available == (!admitted || gravity.clipping_available) &&
                       after.samples == gravity.samples && after.corrections == gravity.corrections &&
                       after.interval_us == gravity.interval_us &&
                       sampler.m_interval_us == (admitted ? prior_sampler.m_interval_us : 0) &&
                       sampler.m_samples == (admitted ? prior_sampler.m_samples : 0) &&
                       sampler.m_clipping_mask == (admitted ? prior_sampler.m_clipping_mask : 0) &&
                       same(sampler.m_average_period_us, admitted ? prior_sampler.m_average_period_us : Scalar{5000}) &&
                       sampler.m_required_samples == (admitted ? prior_sampler.m_required_samples : 2) &&
                       same(sampler.m_target_period_us, admitted ? prior_sampler.m_target_period_us : Scalar{10000}) &&
                       same(sampler.m_minimum_period_us, admitted ? prior_sampler.m_minimum_period_us : Scalar{5000}) &&
                       sampler.m_magnitude.m_initialized == (admitted && prior_sampler.m_magnitude.m_initialized) &&
                       same(owner.m_average_imu_interval, admitted ? previous_average : nominal),
                   "Rejected startup input discards pending gravity history but retains session counters");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(
            after_vertical.clip_count[axis] == (admitted ? clipping[axis] : 0) &&
                after_bias.bias_update.accelerometer[axis] == (admitted && accelerometer[axis]) &&
                after_bias.bias_update.gyroscope[axis] == (admitted && gyroscope[axis]) &&
                same(sampler.m_delta_velocity(axis), admitted ? prior_sampler.m_delta_velocity(axis) : Scalar{0}) &&
                same(sampler.m_magnitude.m_filtered_specific_force_b(axis),
                     admitted ? prior_sampler.m_magnitude.m_filtered_specific_force_b(axis) : Scalar{0}),
            "Startup admission retains or clears every axis of the pending evidence");
    }

    __ESBMC_assert(owner.m_time_us == epoch && owner.m_fault == fault && owner.m_initialized == initialized &&
                       owner.m_phase == phase && owner.m_settings.output.maximum_age_us == maximum_age &&
                       same(owner.m_settings.imu.nominal_interval_s, nominal) &&
                       imu_proof::same_timing(owner.m_imu_timing, timing) && same_input(input, supplied),
                   "Admission itself changes no estimator epoch, fault, readiness, phase, timing or supplied input");
}

void verify_session_startup_admission(Session owner, Input input, std::uint64_t arrival)
{
    check_session_startup_admission(owner, input, arrival);
}
