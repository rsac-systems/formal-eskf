// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "diagnostic_contract.hpp"
#include "observation_frame.hpp"

namespace gnss_health_proof
{
using namespace session_proof;
using Observation = Session::GnssVelocityObservation;
using Evidence = formal_eskf::runtime::NavigationInnovationCheck<Backend, 3>;

Session * caller;
Observation const * input;
Evidence supplied;
unsigned calls;
} // namespace gnss_health_proof

namespace formal_eskf::runtime
{
template <>
gnss_health_proof::Evidence check_frame_velocity(session_proof::State const & state,
                                                 session_proof::Covariance const & covariance,
                                                 FrameObservation<session_proof::Backend, 3> const & observation,
                                                 session_proof::Session::matrix3_type const & V, double minimum,
                                                 double sigma, GnssVelocityConditions<double> const & conditions)
{
    using namespace gnss_health_proof;
    __ESBMC_assert(calls++ == 0 && &state == &caller->m_state && &covariance == &caller->m_covariance &&
                       &observation == &input->model && &V == &input->covariance && &conditions == &input->conditions &&
                       same(minimum, caller->m_parameters.minimum_quaternion_norm) &&
                       same(sigma, caller->m_settings.gnss.gate_sigma),
                   "GNSS health checks the original prior and prepared model without invoking correction");
    // The check has no mutable numerical outputs. Any result, including a
    // failed status with populated diagnostics, remains possible here.
    return supplied;
}
} // namespace formal_eskf::runtime

namespace gnss_health_proof
{
void check(Session & owner, Observation const & observation, Evidence const & evidence)
{
    caller = &owner;
    input = &observation;
    supplied = evidence;
    calls = 0;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const prior_vertical = owner.m_gnss.vertical_innovation;
    auto const prior_ratios = owner.m_gnss.velocity_test_ratios;
    auto const selected = owner.m_gnss.input;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed = owner.m_completed_fusion_us;
    auto const order = owner.m_evaluation_order;
    auto const operation = owner.m_operation;
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const failure = owner.m_failure_status;
    auto const failed_operation = owner.m_failure_operation;

    diagnostic_proof::Epoch epoch;
    epoch.session_id = owner.m_session_id;
    epoch.raw_time_us = selected.sample.stamp.time_us;
    epoch.arrival_time_us = selected.arrival_time_us;
    epoch.selection_time_us = selected.time_us;
    epoch.evaluation_time_us = time;
    epoch.source_generation = selected.generation;
    epoch.frame_epoch = owner.m_frame_epoch;
    epoch.order = order + 1;
    epoch.device_id = selected.sample.stamp.source.device_id;
    epoch.calibration_count = selected.sample.stamp.source.calibration_count;
    bool const failed = evidence.gate.status != Status::success;
    auto expected = diagnostic_proof::evaluation(
        owner.report(Session::Group::gnss_velocity), epoch,
        failed ? diagnostic_proof::Outcome::failed : diagnostic_proof::Outcome::checked, evidence.gate.status, false);
    expected.dimension = 3;
    expected.gate_valid = evidence.gate.diagnostics_valid;
    expected.innovation_limited = evidence.innovation_limited;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        if (evidence.gate.diagnostics_valid)
        {
            expected.innovation[axis] = evidence.gate.innovation(axis);
            expected.variance[axis] = evidence.gate.innovation_variance(axis);
            expected.test_ratio[axis] = evidence.gate.test_ratio(axis);
        }
        expected.fusion_innovation[axis] = evidence.fusion_innovation(axis);
    }

    owner.check_gnss_velocity_observation(observation);
    __ESBMC_assert(calls == 1 && diagnostic_proof::same(owner.report(Session::Group::gnss_velocity), expected) &&
                       owner.m_evaluation_order == order + 1,
                   "GNSS health publishes check-only evidence and actual epochs without a correction attempt");
    auto const & vertical = owner.m_gnss.vertical_innovation;
    __ESBMC_assert(vertical.active == (failed ? prior_vertical.active : evidence.gate.diagnostics_valid) &&
                       same(vertical.innovation, failed ? prior_vertical.innovation : -evidence.fusion_innovation(2)) &&
                       same(vertical.variance, failed ? prior_vertical.variance : evidence.gate.innovation_variance(2)),
                   "GNSS health preserves previous vertical evidence on failure and uses the Down innovation sign");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        auto const ratio = failed                            ? prior_ratios(axis)
                           : evidence.gate.diagnostics_valid ? evidence.gate.test_ratio(axis)
                                                             : double(NAN);
        __ESBMC_assert(same(owner.m_gnss.velocity_test_ratios(axis), ratio),
                       "GNSS health retains ratios on failure and marks unavailable diagnostics as NaN");
    }
    __ESBMC_assert(owner.m_fault == (fault || failed) && owner.m_fault_count == faults + unsigned(!fault && failed) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       owner.m_failure_status == (!fault && failed ? evidence.gate.status : failure) &&
                       owner.m_failure_operation == (!fault && failed ? operation : failed_operation),
                   "GNSS health latches only the first failure without changing the caller operation");
    __ESBMC_assert(startup_proof::same_state(owner.m_state, state) &&
                       covariance_oracle::same_matrix(owner.m_covariance, covariance) &&
                       observation_configuration_proof::same_gnss(owner.m_gnss.input, selected) &&
                       owner.m_time_us == time && owner.m_covariance_time_us == covariance_time &&
                       owner.m_completed_fusion_us == completed && owner.m_operation == operation,
                   "GNSS check-only health preserves numerical state, selected input and prediction clocks");
}
} // namespace gnss_health_proof

void verify_session_gnss_health(session_proof::Session owner, gnss_health_proof::Observation observation,
                                gnss_health_proof::Evidence evidence)
{
    gnss_health_proof::check(owner, observation, evidence);
}
