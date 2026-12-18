// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "geographic_frame.hpp"
#include "frame_relation.hpp"
#include "diagnostic_contract.hpp"

namespace session_gravity_proof
{
using namespace session_proof;
static_assert(Layout::gravity_aiding);
using Sampler = Session::gravity_sampler_type;
using Tilt = formal_eskf::runtime::TiltAlignment<Backend>;
using Fusion = formal_eskf::runtime::detail::GravityUpdate<Backend>;
using Conditions = formal_eskf::runtime::AccelerometerFusionConditions;
using Imu = Session::imu_type;
using Matrix3 = Session::matrix3_type;
using Vector = Session::vector3_type;

struct Results
{
    Status tilt_status, limit_status;
    Tilt tilt;
    Sampler sampler;
    Sampler::Result observation;
    Fusion fusion;
    State corrected, limited;
    Covariance covariance;
    double gravity_squared;
};

Session * caller;
Input captured_input;
Imu captured_imu;
std::uint8_t captured_clipping;
Results const * supplied;
unsigned tilts, samples, weights, corrections, limits;

bool same_conditions(formal_eskf::runtime::AccelerometerFusionCheck const & a,
                     formal_eskf::runtime::AccelerometerFusionCheck const & b)
{
    return a.status == b.status && a.active == b.active && a.sample_eligible == b.sample_eligible;
}

bool same_sampler(Sampler const & a, Sampler const & b)
{
    return frame_relation::same_matrix(a.m_magnitude.m_filtered_specific_force_b,
                                       b.m_magnitude.m_filtered_specific_force_b) &&
           a.m_magnitude.m_initialized == b.m_magnitude.m_initialized &&
           frame_relation::same_matrix(a.m_delta_velocity, b.m_delta_velocity) && a.m_interval_us == b.m_interval_us &&
           a.m_samples == b.m_samples && a.m_clipping_mask == b.m_clipping_mask &&
           frame_relation::same(a.m_average_period_us, b.m_average_period_us) &&
           a.m_required_samples == b.m_required_samples &&
           frame_relation::same(a.m_target_period_us, b.m_target_period_us) &&
           frame_relation::same(a.m_minimum_period_us, b.m_minimum_period_us);
}
} // namespace session_gravity_proof

#if FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT
namespace formal_eskf::linalg
{
template <>
double dot<session_proof::Backend, 3>(session_gravity_proof::Vector const & left,
                                      session_gravity_proof::Vector const & right)
{
    using namespace session_gravity_proof;
    __ESBMC_assert(weights++ == 0 && samples == 1 && corrections == 0 && &left == &caller->m_parameters.gravity_n &&
                       &right == &left,
                   "Gravity obtains its observation weight from the complete configured gravity vector");
    return supplied->gravity_squared;
}
} // namespace formal_eskf::linalg
#endif

namespace formal_eskf::runtime
{
template <>
Status session_gravity_proof::Tilt::update(so3::UnitQuaternion<session_proof::Backend> const & q,
                                           session_gravity_proof::Matrix3 const & covariance)
{
    using namespace session_gravity_proof;
    __ESBMC_assert(this == &caller->m_tilt_alignment && tilts++ == 0 && samples == 0 && corrections == 0 &&
                       &q == &caller->m_state.q_nb && caller->m_operation == Operation::gravity,
                   "Gravity checks current tilt before sampling or correction, even when fusion is disabled");
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(frame_relation::same(covariance(row, column), caller->m_covariance(6 + row, 6 + column)),
                           "Gravity tilt update receives every current body-error attitude covariance entry");
        }
    }
    *this = supplied->tilt;
    return supplied->tilt_status;
}

template <>
session_gravity_proof::Sampler::Result
session_gravity_proof::Sampler::update(ImuSample<session_proof::Backend> const & imu, std::uint64_t period,
                                       int clipping, double minimum)
{
    using namespace session_gravity_proof;
    __ESBMC_assert(this == &caller->m_gravity.sampler && tilts == 1 && samples++ == 0 && corrections == 0 &&
                       supplied->tilt_status == Status::success && period == captured_input.acceleration_period_us &&
                       clipping == captured_clipping &&
                       frame_relation::same(minimum, caller->m_parameters.minimum_quaternion_norm),
                   "Gravity sampler receives acceleration duration, admitted clipping and configured norm after tilt");
    double const ratio = double(captured_input.angular_period_us) / captured_input.acceleration_period_us;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(frame_relation::same(imu.specific_force_b(axis), captured_imu.specific_force_b(axis)) &&
                           frame_relation::same(imu.angular_rate_b(axis), captured_imu.angular_rate_b(axis) * ratio),
                       "Gravity preserves specific force and preserves angle integral across unequal IMU periods");
    }
    // Permit all sampler-owned writes, including failure-side writes. Its own
    // atomicity and arithmetic are separate producer obligations.
    *this = supplied->sampler;
    return supplied->observation;
}

template <>
detail::GravityUpdate<session_proof::Backend> detail::fuse_gravity_interval<session_proof::Backend>(
    session_proof::State & state, session_proof::Covariance & covariance, session_gravity_proof::Vector const & force,
    session_gravity_proof::Vector const & gravity, session_gravity_proof::Matrix3 const & noise,
    AccelerometerFusionConditions const & conditions,
    AccelerometerMagnitude<session_proof::Backend>::Result const & magnitude, double minimum,
    configuration::Ins::BiasUpdate const & permissions)
{
    using namespace session_gravity_proof;
    auto const & observation = supplied->observation;
    __ESBMC_assert(corrections++ == 0 && samples == 1 && observation.status == Status::success && observation.ready &&
                       &state == &caller->m_state && &covariance == &caller->m_covariance &&
                       &permissions == &caller->m_bias_learning_result.bias_update &&
                       &gravity == &caller->m_parameters.gravity_n &&
                       frame_relation::same(minimum, caller->m_parameters.minimum_quaternion_norm) &&
                       frame_relation::same_matrix(force, observation.specific_force_b),
                   "Gravity corrects only complete intervals with in-place state/P and unchanged bias permissions");
    auto const & lifecycle = caller->m_gnss.lifecycle.m_state;
    __ESBMC_assert(
        conditions.enabled == caller->m_gravity_enabled && conditions.attitude_seeded == caller->m_initialized &&
            conditions.horizontal_aiding == (lifecycle.horizontal_position.active || lifecycle.velocity.active) &&
            conditions.at_rest == (caller->m_imu_context.land.known && caller->m_imu_context.land.at_rest) &&
            magnitude.status == observation.magnitude.status &&
            magnitude.within_gravity_band == observation.magnitude.within_gravity_band &&
            frame_relation::same(magnitude.squared_norm, observation.magnitude.squared_norm),
        "Gravity eligibility uses current navigation, known rest and the same interval magnitude result");
#if FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT
    double const squared = supplied->gravity_squared;
#else
    double squared = 0.;
#endif
    for (unsigned axis = 0; axis < 3; ++axis)
    {
#if !FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT
        squared += gravity(axis) * gravity(axis);
#endif
        __ESBMC_assert(conditions.clipped[axis] == ((observation.clipping_mask & (1 << axis)) != 0),
                       "Gravity forwards every interval clipping axis without inventing unavailable clipping");
    }
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(frame_relation::same(noise(row, column), (row == column ? 1. : 0.) * squared),
                           "Gravity keeps the configured unnormalized gravity-squared observation weight");
        }
    }
    state = supplied->corrected;
    covariance = supplied->covariance;
    return supplied->fusion;
}

template <> Status limit_bias<session_proof::Backend>(session_proof::State & state, BiasLimits<double> bounds)
{
    using namespace session_gravity_proof;
    __ESBMC_assert(limits++ == 0 && corrections == 1 && supplied->fusion.measurement.status == Status::success &&
                       supplied->fusion.measurement.decision == FusionDecision::fused && &state == &caller->m_state &&
                       frame_relation::same_state(state, supplied->corrected) &&
                       frame_relation::same(bounds.accelerometer, caller->m_settings.bias_limits.accelerometer) &&
                       frame_relation::same(bounds.gyroscope, caller->m_settings.bias_limits.gyroscope),
                   "Gravity limits bias after successful fusion using the committed correction and owned bounds");
    state = supplied->limited;
    return supplied->limit_status;
}
} // namespace formal_eskf::runtime

namespace session_gravity_proof
{
void check(Session & owner, Input const & input, Imu const & imu, std::uint8_t clipping, Results const & results)
{
    caller = &owner;
    supplied = &results;
    captured_input = input;
    captured_imu = imu;
    captured_clipping = clipping;
    tilts = samples = weights = corrections = limits = 0;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const gravity = owner.m_gravity;
    auto const conditions = owner.m_gravity_conditions;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const fault = owner.m_fault;
    auto const failure = owner.m_failure_status;
    auto const failure_operation = owner.m_failure_operation;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed = owner.m_completed_fusion_us;
    auto const order = owner.m_evaluation_order;
    auto const diagnostic = owner.report(Session::Group::gravity);
    auto const source = owner.m_gravity_source;
    auto const availability = owner.m_gravity_clipping_available;
    auto const tilt_ok = results.tilt_status == Status::success;
    auto const sampled = tilt_ok && results.observation.status == Status::success;
    auto const correct = sampled && results.observation.ready;
    auto const fused = correct && results.fusion.measurement.status == Status::success &&
                       results.fusion.measurement.decision == formal_eskf::runtime::FusionDecision::fused;
    auto const finished = correct && results.fusion.measurement.status == Status::success &&
                          (!fused || results.limit_status == Status::success);
    auto const diagnostic_update = tilt_ok && (!sampled || correct);
    auto const clipping_available = gravity.clipping_available && input.accelerometer_clipping_available;
    auto const horizontal =
        owner.m_gnss.lifecycle.m_state.horizontal_position.active || owner.m_gnss.lifecycle.m_state.velocity.active;
    auto const active = correct ? results.fusion.conditions.active
                        : sampled && (!owner.m_gravity_enabled || horizontal || !owner.m_initialized) ? false
                                                                                                      : gravity.active;
    Status const status = !tilt_ok   ? results.tilt_status
                          : !sampled ? results.observation.status
                          : correct && results.fusion.measurement.status != Status::success
                              ? results.fusion.measurement.status
                          : fused ? results.limit_status
                                  : Status::success;

    auto expected_report = diagnostic;
    if (diagnostic_update)
    {
        diagnostic_proof::Epoch epoch;
        epoch.session_id = owner.m_session_id;
        epoch.raw_time_us = epoch.selection_time_us = input.time_us;
        epoch.arrival_time_us = owner.m_delayed_imu_arrival_us;
        epoch.evaluation_time_us = time;
        epoch.frame_epoch = owner.m_frame_epoch;
        epoch.order = order + 1;
        epoch.interval_us = sampled ? results.observation.interval_us : 0;
        epoch.device_id = input.source.accelerometer_id;
        epoch.calibration_count = input.source.accelerometer_calibration;
        auto const & result = results.fusion.measurement;
        bool const attempted = sampled && results.fusion.conditions.sample_eligible;
        auto const code = sampled ? result.status : results.observation.status;
        using Outcome = diagnostic_proof::Outcome;
        using Decision = formal_eskf::runtime::FusionDecision;
        auto const outcome = !attempted ? (code == Status::success ? Outcome::inhibited : Outcome::failed)
                             : result.decision == Decision::fused    ? Outcome::corrected
                             : result.decision == Decision::rejected ? Outcome::rejected
                                                                     : Outcome::failed;
        expected_report = diagnostic_proof::evaluation(diagnostic, epoch, outcome, code, attempted);
        if (attempted)
        {
            expected_report.dimension = 3;
            expected_report.gate_valid = result.diagnostics_valid;
            if (result.diagnostics_valid)
            {
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    expected_report.innovation[axis] = result.innovation(axis);
                    expected_report.fusion_innovation[axis] = result.innovation(axis);
                    expected_report.variance[axis] = result.innovation_variance(axis);
                    expected_report.test_ratio[axis] = result.test_ratio(axis);
                }
            }
        }
    }

    owner.fuse_gravity(input, imu, clipping);
#if FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT
    __ESBMC_assert(weights == unsigned(correct),
                   "Gravity constructs its observation weight exactly once for each correction attempt");
#endif
    __ESBMC_assert(tilts == 1 && samples == unsigned(tilt_ok) && corrections == unsigned(correct) &&
                       limits == unsigned(fused),
                   "Gravity stops at the first failed producer and never corrects a partial interval");
    __ESBMC_assert(owner.m_tilt_alignment.m_aligned == results.tilt.m_aligned &&
                       frame_relation::same(owner.m_tilt_alignment.m_variance, results.tilt.m_variance) &&
                       same_sampler(owner.m_gravity.sampler, tilt_ok ? results.sampler : gravity.sampler),
                   "Gravity retains the actual tilt and sampler effects, including permitted failure-side writes");
    __ESBMC_assert((fused     ? frame_relation::same_state(owner.m_state, results.limited)
                    : correct ? frame_relation::same_state(owner.m_state, results.corrected)
                              : frame_relation::same_state(owner.m_state, state)) &&
                       (correct ? frame_relation::same_matrix(owner.m_covariance, results.covariance)
                                : frame_relation::same_matrix(owner.m_covariance, covariance)),
                   "Gravity preserves earlier correction commits when later bias limiting fails");
    __ESBMC_assert(owner.m_gravity.active == active &&
                       owner.m_gravity.clipping_available ==
                           (sampled ? results.observation.ready || clipping_available : gravity.clipping_available) &&
                       owner.m_gravity.samples == gravity.samples + unsigned(finished) &&
                       owner.m_gravity.corrections == gravity.corrections + unsigned(finished && fused) &&
                       owner.m_gravity.interval_us ==
                           (finished ? results.observation.interval_us : gravity.interval_us) &&
                       same_conditions(owner.m_gravity_conditions, correct ? results.fusion.conditions : conditions),
                   "Gravity distinguishes mode activity, interval completion and successful correction accounting");
    __ESBMC_assert(owner.m_fault == (fault || status != Status::success) &&
                       owner.m_fault_count == faults + unsigned(!fault && status != Status::success) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && status != Status::success) &&
                       owner.m_failure_status == (!fault && status != Status::success ? status : failure) &&
                       owner.m_failure_operation ==
                           (!fault && status != Status::success ? Operation::gravity : failure_operation),
                   "Gravity retains the first fault and increments fault accounting only once");
    __ESBMC_assert(diagnostic_proof::same(owner.report(Session::Group::gravity), expected_report) &&
                       owner.m_evaluation_order == order + unsigned(diagnostic_update) &&
                       same_source(owner.m_gravity_source, diagnostic_update ? input.source : source) &&
                       owner.m_gravity_clipping_available == (diagnostic_update ? clipping_available : availability),
                   "Gravity diagnostics retain actual source, epochs, missing clipping and correction outcome");
    __ESBMC_assert(same_input(input, captured_input) && startup_proof::same_imu(imu, captured_imu) &&
                       owner.m_time_us == time && owner.m_covariance_time_us == covariance_time &&
                       owner.m_completed_fusion_us == completed && owner.m_operation == Operation::gravity,
                   "Gravity preserves borrowed input and estimator/covariance/completion epochs");
}
} // namespace session_gravity_proof

#if !FORMAL_ESKF_PROOF_GRAVITY_WEIGHT_CONTRACT
void verify_session_gravity_weight(session_gravity_proof::Vector gravity)
{
    auto const before = gravity;
    auto const result = formal_eskf::linalg::dot(gravity, gravity);
    double expected = 0.;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        expected += before(axis) * before(axis);
    }
    __ESBMC_assert(frame_relation::same(result, expected),
                   "Session gravity weight preserves the ordered binary64 squared norm");
    __ESBMC_assert(frame_relation::same_matrix(gravity, before), "Session gravity weight preserves its complete input");
}
#endif

void verify_session_gravity_fusion(session_proof::Session owner, session_proof::Input input,
                                   session_gravity_proof::Imu imu, std::uint8_t clipping,
                                   session_gravity_proof::Results results)
{
    session_gravity_proof::check(owner, input, imu, clipping, results);
}
