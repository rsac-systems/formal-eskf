// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "magnetic_contract.hpp"
#include "diagnostic_contract.hpp"

namespace magnetic_fusion_proof
{
using namespace session_proof;
using magnetic_contract::Lifecycle;
using magnetic_contract::Sample;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Result = formal_eskf::runtime::MagnetometerFusionResult<Backend>;
using Decision = formal_eskf::runtime::FusionDecision;

struct Results
{
    Result fusion;
    State corrected, limited;
    Covariance covariance;
    Status limit_status;
    Vector observation, health;
};

Session * caller;
Sample captured;
Results supplied;
unsigned fusions, limits, observations, healths;
} // namespace magnetic_fusion_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::vector3_type session_proof::Session::magnetic_reference(vector3_type const & input) const
{
    using namespace magnetic_fusion_proof;
    __ESBMC_assert(this == caller && fusions == 0, "Magnetic fusion transforms references before correction");
    if (&input == &m_magnetic_model.observation_n())
    {
        ++observations;
        return supplied.observation;
    }
    __ESBMC_assert(&input == &m_magnetic_model.health_n(), "Magnetic fusion distinguishes its two model references");
    ++healths;
    return supplied.health;
}

template <>
MagnetometerFusionResult<session_proof::Backend> fuse_magnetometer<session_proof::Backend>(
    session_proof::State const & state, session_proof::Covariance const & covariance,
    magnetic_fusion_proof::Vector const & body, magnetic_fusion_proof::Vector const & observation,
    magnetic_fusion_proof::Vector const * health, magnetic_fusion_proof::Matrix const & noise,
    MagneticFieldParameters<double> const & parameters, bool heading_observable, double minimum, double sigma,
    session_proof::State & state_output, session_proof::Covariance & covariance_output,
    configuration::Ins::BiasUpdate const & permissions, MagneticFieldChecks const & checks)
{
    using namespace magnetic_fusion_proof;
    __ESBMC_assert(fusions++ == 0 && observations == 1 && healths == 1 && limits == 0 && &state == &caller->m_state &&
                       &state_output == &state && &covariance == &caller->m_covariance &&
                       &covariance_output == &covariance && covariance_oracle::same_matrix(body, captured.field_b) &&
                       covariance_oracle::same_matrix(observation, supplied.observation) &&
                       (health != nullptr) == caller->m_magnetic_model.available() &&
                       (health == nullptr || covariance_oracle::same_matrix(*health, supplied.health)) &&
                       &parameters == &caller->m_settings.magnetic.field && !heading_observable &&
                       &checks == &caller->m_settings.magnetic.checks &&
                       &permissions == &caller->m_bias_learning_result.bias_update &&
                       same(minimum, caller->m_parameters.minimum_quaternion_norm) &&
                       same(sigma, caller->m_settings.magnetic.gate_sigma),
                   "Magnetic fusion passes actual in-place state/P, model availability, checks and bias permissions");
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(
                same(noise(row, column), (row == column ? 1. : 0.) * caller->m_settings.magnetic.noise_variance),
                "Magnetic fusion preserves the configured observation covariance without retuning");
        }
    }
    // Overapproximate writes on failure as well as success. Caller proof cannot
    // silently depend on transaction-wide rollback of a numerical producer.
    state_output = supplied.corrected;
    covariance_output = supplied.covariance;
    return supplied.fusion;
}

} // namespace formal_eskf::runtime

// Execute lifecycle feedback together with the session caller. Reuse the
// independently defined component oracle for recovery and timeout transitions.
#include "../magnetometer_lifecycle_support.hpp"

namespace formal_eskf::runtime
{
template <> Status limit_bias<session_proof::Backend>(session_proof::State & state, BiasLimits<double> bounds)
{
    using namespace magnetic_fusion_proof;
    __ESBMC_assert(limits++ == 0 && fusions == 1 && &state == &caller->m_state &&
                       supplied.fusion.fusion.status == Status::success &&
                       supplied.fusion.fusion.decision == Decision::fused &&
                       caller->m_magnetic.lifecycle.m_state.action == Lifecycle::Action::none &&
                       startup_proof::same_state(state, supplied.corrected) &&
                       same(bounds.accelerometer, caller->m_settings.bias_limits.accelerometer) &&
                       same(bounds.gyroscope, caller->m_settings.bias_limits.gyroscope),
                   "Magnetic fusion limits bias only after successful lifecycle feedback and numerical fusion");
    state = supplied.limited;
    return supplied.limit_status;
}
} // namespace formal_eskf::runtime

namespace magnetic_fusion_proof
{
void check(Session & owner, Sample const & sample, Results const & results)
{
    caller = &owner;
    captured = sample;
    supplied = results;
    fusions = limits = observations = healths = 0;
    auto const lifecycle = owner.m_magnetic.lifecycle;
    auto const events = owner.m_innovations.magnetic;
    auto const diagnostic = owner.report(Session::Group::magnetic);
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const failure = owner.m_failure_status;
    auto const failure_operation = owner.m_failure_operation;
    auto const operation = owner.m_operation;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completion = owner.m_completed_fusion_us;
    auto const order = owner.m_evaluation_order;
    auto const & fusion = results.fusion.fusion;
    auto expected_lifecycle = lifecycle;
    bool const decision_valid = fusion.decision == Decision::fused || fusion.decision == Decision::failed ||
                                fusion.decision == Decision::rejected;
    Status const feedback =
        !decision_valid ? Status::domain_error
        : lifecycle.m_state.action != Lifecycle::Action::fuse || sample.time_us != lifecycle.m_sample_time_us
            ? Status::out_of_range
            : Status::success;
    if (feedback == Status::success)
    {
        expected_lifecycle.m_state.action = Lifecycle::Action::none;
        if (fusion.decision == Decision::fused)
        {
            expected_lifecycle.m_state.start_time_us =
                lifecycle.m_state.active ? lifecycle.m_state.start_time_us : lifecycle.m_update_time_us;
            expected_lifecycle.m_state.active = true;
            expected_lifecycle.m_state.last_fuse_time_us = lifecycle.m_update_time_us;
            expected_lifecycle.m_state.stop_reason = Lifecycle::StopReason::none;
        }
        else if (fusion.decision == Decision::failed)
        {
            mag_lifecycle_proof::recovery(expected_lifecycle.m_state, Lifecycle::RecoveryReason::fusion_failed);
        }
        else
        {
            expected_lifecycle.m_state.stop_reason = Lifecycle::StopReason::innovation_rejected;
            mag_lifecycle_proof::timeout(expected_lifecycle);
        }
    }
    bool const limited =
        feedback == Status::success && fusion.status == Status::success && fusion.decision == Decision::fused;
    Status const status = feedback != Status::success        ? feedback
                          : fusion.status != Status::success ? fusion.status
                          : limited                          ? results.limit_status
                                                             : Status::success;

    diagnostic_proof::Epoch epoch;
    epoch.session_id = owner.m_session_id;
    epoch.raw_time_us = owner.m_magnetic.input.sample.stamp.time_us;
    epoch.arrival_time_us = owner.m_magnetic.input.arrival_time_us;
    epoch.selection_time_us = owner.m_magnetic.input.time_us;
    epoch.evaluation_time_us = time;
    epoch.source_generation = owner.m_magnetic.input.generation;
    epoch.frame_epoch = owner.m_frame_epoch;
    epoch.order = order + 1;
    epoch.device_id = owner.m_magnetic.input.sample.stamp.source.device_id;
    epoch.calibration_count = owner.m_magnetic.input.sample.stamp.source.calibration_count;
    epoch.reference_id = owner.m_magnetic_model.reference_id();
    auto const outcome = fusion.decision == Decision::fused      ? diagnostic_proof::Outcome::corrected
                         : fusion.decision == Decision::rejected ? diagnostic_proof::Outcome::rejected
                                                                 : diagnostic_proof::Outcome::failed;
    auto expected_report = diagnostic_proof::evaluation(diagnostic, epoch, outcome, fusion.status, true);
    expected_report.dimension = 3;
    expected_report.gate_valid = fusion.diagnostics_valid;
    if (fusion.diagnostics_valid)
    {
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expected_report.innovation[axis] = expected_report.fusion_innovation[axis] = fusion.innovation(axis);
            expected_report.variance[axis] = fusion.innovation_variance(axis);
            expected_report.test_ratio[axis] = fusion.test_ratio(axis);
        }
    }

    bool const accepted = owner.fuse_magnetic_observation(sample);
    __ESBMC_assert(accepted == (status == Status::success) && fusions == 1 && limits == unsigned(limited) &&
                       magnetic_contract::same_lifecycle(owner.m_magnetic.lifecycle, expected_lifecycle),
                   "Magnetic fusion always feeds back its decision before handling numerical failure or bias limiting");
    __ESBMC_assert(startup_proof::same_state(owner.m_state, limited ? results.limited : results.corrected) &&
                       covariance_oracle::same_matrix(owner.m_covariance, results.covariance),
                   "Magnetic fusion retains prior correction effects through feedback and limiting failures");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        auto const & event = owner.m_innovations.magnetic[axis];
        __ESBMC_assert(event.clear == events[axis].clear && event.reset == events[axis].reset && event.measurement &&
                           event.time_us == sample.time_us && same(event.innovation, fusion.innovation(axis)) &&
                           same(event.test_ratio, fusion.diagnostics_valid ? fusion.test_ratio(axis) : double(NAN)),
                       "Magnetic fusion keeps every innovation event and marks invalid ratios unavailable");
    }
    __ESBMC_assert(diagnostic_proof::same(owner.report(Session::Group::magnetic), expected_report) &&
                       owner.m_evaluation_order == order + 1 && owner.m_fault == (fault || status != Status::success) &&
                       owner.m_fault_count == faults + unsigned(!fault && status != Status::success) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && status != Status::success) &&
                       owner.m_failure_status == (!fault && status != Status::success ? status : failure) &&
                       owner.m_failure_operation ==
                           (!fault && status != Status::success ? operation : failure_operation),
                   "Magnetic fusion records its actual outcome and preserves the first fault");
    __ESBMC_assert(magnetic_contract::same_sample(sample, captured) && owner.m_time_us == time &&
                       owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completion &&
                       owner.m_operation == operation,
                   "Magnetic fusion preserves borrowed measurement and estimator/completion clocks");
}
} // namespace magnetic_fusion_proof

void verify_session_magnetic_fusion(session_proof::Session owner, magnetic_contract::Sample sample,
                                    magnetic_fusion_proof::Results results)
{
    magnetic_fusion_proof::check(owner, sample, results);
}
