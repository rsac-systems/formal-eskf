// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "geographic_frame.hpp"
#include "frame_relation.hpp"
#include "diagnostic_contract.hpp"
#include "../gnss_lifecycle_support.hpp"

namespace gnss_velocity_proof
{
using namespace session_proof;
using Observation = Session::GnssVelocityObservation;
using Vector = Session::vector3_type;
using Continuity = Session::continuity_type;
using Lifecycle = Session::gnss_lifecycle_type;
using Action = Lifecycle::Action;
using Result = formal_eskf::runtime::NavigationFusionResult<Backend, 3>;
using Reset = formal_eskf::runtime::NavigationReset;

struct Results
{
    Result fusion;
    State corrected, feedback_state, reset_state;
    Covariance corrected_covariance, reset_covariance;
    Continuity recovered{{}};
    Lifecycle feedback_lifecycle;
    Status feedback_status, reset_status, recovery_status, output_status;
    bool feedback_return, reset_required, output_return, rejected;
};

Session * caller;
Observation const * observation;
Results const * supplied;
State before_state;
Covariance before_covariance;
unsigned fusions, feedbacks, probes, resets, recoveries, outputs;
bool full_reset;

using frame_relation::same_continuity;

} // namespace gnss_velocity_proof

namespace formal_eskf::runtime
{
template <>
NavigationFusionResult<session_proof::Backend, 3> fuse_frame_velocity<session_proof::Backend>(
    session_proof::State const & state, session_proof::Covariance const & covariance,
    FrameObservation<session_proof::Backend, 3> const & model, session_proof::Session::matrix3_type const & noise,
    double minimum, double sigma, GnssVelocityConditions<double> const & conditions, session_proof::State & output,
    session_proof::Covariance & covariance_output, configuration::Ins::BiasUpdate const & permission)
{
    using namespace gnss_velocity_proof;
    __ESBMC_assert(fusions++ == 0 && !full_reset && &state == &caller->m_state && &output == &state &&
                       &covariance == &caller->m_covariance && &covariance_output == &covariance &&
                       &model == &observation->model && &noise == &observation->covariance &&
                       &conditions == &observation->conditions &&
                       &permission == &caller->m_bias_learning_result.bias_update &&
                       frame_relation::same(minimum, caller->m_parameters.minimum_quaternion_norm) &&
                       frame_relation::same(sigma, caller->m_settings.gnss.gate_sigma),
                   "GNSS velocity correction forwards original observation and in-place state/P with bias permissions");
    output = supplied->corrected;
    covariance_output = supplied->corrected_covariance;
    return supplied->fusion;
}

template <>
bool session_proof::Session::record_gps_fusion(gnss_lifecycle_type::Group group, FusionDecision decision, Status status)
{
    using namespace gnss_velocity_proof;
    __ESBMC_assert(this == caller && feedbacks++ == 0 && fusions == 1 && probes == 0 &&
                       group == Lifecycle::Group::velocity && decision == supplied->fusion.fusion.decision &&
                       status == supplied->fusion.fusion.status,
                   "GNSS velocity records its actual fusion outcome before height-recovery selection");
    m_state = supplied->feedback_state;
    m_gnss.lifecycle = supplied->feedback_lifecycle;
    m_gnss.velocity_rejected = supplied->rejected;
    if (supplied->feedback_status != Status::success)
    {
        (void)check(supplied->feedback_status);
    }
    return supplied->feedback_return;
}

template <>
bool session_proof::Session::height_type::reset_required(std::uint64_t time,
                                                         GnssFusion::VerticalAccelerationTimes const & health) const
{
    using namespace gnss_velocity_proof;
    __ESBMC_assert(this == &caller->m_height_aiding && probes++ == 0 && feedbacks == 1 && supplied->feedback_return &&
                       time == caller->m_time_us &&
                       health.update_time_us == caller->m_vertical_health.state().last_update_time_us &&
                       health.last_good_time_us == caller->m_vertical_health.state().last_good_time_us,
                   "GNSS velocity tests recovery using delayed time and actual vertical-health epochs after feedback");
    return supplied->reset_required;
}

template <>
Status
reset_navigation_in_frame<session_proof::Backend>(session_proof::State & state, session_proof::Covariance & covariance,
                                                  geodesy::NedTransform<session_proof::Backend> const & frame,
                                                  NavigationReset group, gnss_velocity_proof::Vector const & value,
                                                  gnss_velocity_proof::Vector const & variance, double minimum,
                                                  gnss_velocity_proof::Vector & delta)
{
    using namespace gnss_velocity_proof;
    __ESBMC_assert(resets++ == 0 && &state != &caller->m_state && &covariance != &caller->m_covariance &&
                       &frame == &observation->frame && &value == &observation->velocity_n &&
                       &variance == &observation->variances &&
                       frame_relation::same(minimum, caller->m_parameters.minimum_quaternion_norm) &&
                       group == (full_reset ? Reset::velocity : Reset::vertical_velocity) &&
                       (full_reset ? frame_relation::same_state(state, before_state)
                                   : frame_relation::same_state(state, supplied->feedback_state)) &&
                       (full_reset ? frame_relation::same_matrix(covariance, before_covariance)
                                   : frame_relation::same_matrix(covariance, supplied->corrected_covariance)),
                   "GNSS velocity stages the requested axes from the latest prior without editing live state/P");
    // A broad failure effect verifies caller staging independently of producer rollback.
    state = supplied->reset_state;
    covariance = supplied->reset_covariance;
    delta = observation->velocity_n;
    return supplied->reset_status;
}

template <>
Status session_proof::Session::continuity_type::recover_velocity(matrix_type const & basis,
                                                                 std::array<bool, 3> const & axes)
{
    using namespace gnss_velocity_proof;
    __ESBMC_assert(recoveries++ == 0 && resets == 1 && supplied->reset_status == Status::success &&
                       this != &caller->m_continuity && same_continuity(*this, caller->m_continuity) &&
                       &basis == &observation->frame.rotation && axes[0] == full_reset && axes[1] == full_reset &&
                       axes[2],
                   "GNSS velocity recovers exactly the reset axes on staged continuity only after numerical success");
    *this = supplied->recovered;
    return supplied->recovery_status;
}

template <>
bool session_proof::Session::reset_output(quaternion_type const & q, vector3_type const & v, vector3_type const & p,
                                          OutputReset request)
{
    using namespace gnss_velocity_proof;
    __ESBMC_assert(
        this == caller && outputs++ == 0 && recoveries == 1 && supplied->recovery_status == Status::success &&
            (full_reset ? frame_relation::same_state(m_state, before_state)
                        : frame_relation::same_state(m_state, supplied->feedback_state)) &&
            (full_reset ? frame_relation::same_matrix(m_covariance, before_covariance)
                        : frame_relation::same_matrix(m_covariance, supplied->corrected_covariance)) &&
            frame_relation::same_matrix(q.coefficients(), quaternion_type{}.coefficients()) &&
            frame_relation::same_matrix(p, Vector{}) && request.velocity == full_reset && request.vertical_velocity &&
            !request.attitude && !request.horizontal_position && request.height_count == 0,
        "GNSS velocity synchronizes output before committing the staged main-state reset");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(frame_relation::same(v(axis), supplied->reset_state.v_n(axis) - m_state.v_n(axis)),
                       "GNSS velocity output reset receives the exact working-frame velocity increment");
    }
    if (supplied->output_status != Status::success)
    {
        (void)check(supplied->output_status);
    }
    return supplied->output_return;
}
} // namespace formal_eskf::runtime

namespace gnss_velocity_proof
{
void check(Session & owner, Observation const & input, Results const & results)
{
    caller = &owner;
    observation = &input;
    supplied = &results;
    before_state = owner.m_state;
    before_covariance = owner.m_covariance;
    fusions = feedbacks = probes = resets = recoveries = outputs = 0;
    auto const action = owner.m_gnss.lifecycle.state().velocity.action;
    full_reset = action == Action::reset;
    bool const fuse = action == Action::fuse;
    bool const probe = fuse && results.feedback_return;
    bool const reset = full_reset || (probe && results.reset_required);
    bool const recover = reset && results.reset_status == Status::success;
    auto const continuity = owner.m_continuity;
    auto expected_lifecycle = owner.m_gnss.lifecycle;
    if (fuse)
    {
        expected_lifecycle = results.feedback_lifecycle;
    }
    bool const acknowledge = full_reset && recover && results.recovery_status == Status::success;
    Status const feedback =
        owner.m_gnss.sample.time_us == expected_lifecycle.m_sample_time_us ? Status::success : Status::out_of_range;
    if (acknowledge && feedback == Status::success)
    {
        auto & target = expected_lifecycle.m_state.velocity;
        target.start_time_us = target.active ? target.start_time_us : expected_lifecycle.m_update_time_us;
        target.action = Action::none;
        target.active = true;
        target.recovery_required = false;
        target.stop_reason = Lifecycle::StopReason::none;
        target.last_reset_time_us = expected_lifecycle.m_update_time_us;
    }
    bool const output =
        recover && results.recovery_status == Status::success && (!full_reset || feedback == Status::success);
    bool const committed = output && results.output_return;
    bool const accepted = (!fuse || results.feedback_return) && (!reset || committed);
    auto const lifecycle = owner.m_gnss.lifecycle;
    auto const seed = owner.m_velocity_seed_time_us;
    auto const ratios = owner.m_gnss.velocity_test_ratios;
    auto const rejected = owner.m_gnss.velocity_rejected;
    auto const vertical = owner.m_gnss.vertical_innovation;
    auto const events = owner.m_innovations.velocity;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completion = owner.m_completed_fusion_us;
    auto const diagnostic = owner.report(Session::Group::gnss_velocity);
    auto const order = owner.m_evaluation_order;
    diagnostic_proof::Epoch epoch;
    epoch.session_id = owner.m_session_id;
    epoch.raw_time_us = owner.m_gnss.input.sample.stamp.time_us;
    epoch.arrival_time_us = owner.m_gnss.input.arrival_time_us;
    epoch.selection_time_us = owner.m_gnss.input.time_us;
    epoch.evaluation_time_us = time;
    epoch.source_generation = owner.m_gnss.input.generation;
    epoch.frame_epoch = owner.m_frame_epoch;
    epoch.order = order + 1;
    epoch.device_id = owner.m_gnss.input.sample.stamp.source.device_id;
    epoch.calibration_count = owner.m_gnss.input.sample.stamp.source.calibration_count;
    auto const & fusion = results.fusion.fusion;
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const failure = owner.m_failure_status;
    auto const failed_operation = owner.m_failure_operation;
    Status const first = fuse && results.feedback_status != Status::success      ? results.feedback_status
                         : reset && results.reset_status != Status::success      ? results.reset_status
                         : recover && results.recovery_status != Status::success ? results.recovery_status
                         : acknowledge && feedback != Status::success            ? feedback
                         : output                                                ? results.output_status
                                                                                 : Status::success;

    bool const actual = owner.fuse_gps_velocity(input);
    __ESBMC_assert(actual == accepted && fusions == unsigned(fuse) && feedbacks == unsigned(fuse) &&
                       probes == unsigned(probe) && resets == unsigned(reset) && recoveries == unsigned(recover) &&
                       outputs == unsigned(output),
                   "GNSS velocity follows complete correction/reset ordering and first-failure exits");
    __ESBMC_assert(
        (committed ? frame_relation::same_state(owner.m_state, results.reset_state)
         : fuse    ? frame_relation::same_state(owner.m_state, results.feedback_state)
                   : frame_relation::same_state(owner.m_state, before_state)) &&
            (committed ? frame_relation::same_matrix(owner.m_covariance, results.reset_covariance)
             : fuse    ? frame_relation::same_matrix(owner.m_covariance, results.corrected_covariance)
                       : frame_relation::same_matrix(owner.m_covariance, before_covariance)) &&
            (committed ? same_continuity(owner.m_continuity, results.recovered)
                       : same_continuity(owner.m_continuity, continuity)) &&
            (full_reset && !committed
                 ? gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, lifecycle)
                 : gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, expected_lifecycle)),
        "GNSS velocity commits staged reset owners together and preserves prior correction through later failure");
    __ESBMC_assert(owner.m_velocity_seed_time_us == (full_reset && committed ? time : seed) &&
                       owner.m_gnss.velocity_rejected == (full_reset && committed ? false
                                                          : fuse                  ? results.rejected
                                                                                  : rejected),
                   "GNSS velocity only a complete full reset reseeds velocity and clears rejection");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        double const expected = full_reset && committed ? 0.
                                : fuse ? (fusion.diagnostics_valid ? fusion.test_ratio(axis) : double(NAN))
                                       : ratios(axis);
        __ESBMC_assert(
            frame_relation::same(owner.m_gnss.velocity_test_ratios(axis), expected),
            "GNSS velocity keeps correction ratios through Down-only recovery and marks unavailable evidence");
        auto const & event = owner.m_innovations.velocity[axis];
        auto const & old = events[axis];
        __ESBMC_assert(event.clear == old.clear && event.measurement == (fuse || old.measurement) &&
                           event.reset == (full_reset && committed ? true : old.reset) &&
                           event.time_us ==
                               (fuse || (full_reset && committed) ? owner.m_gnss.sample.time_us : old.time_us) &&
                           frame_relation::same(event.innovation, fuse ? fusion.innovation(axis) : old.innovation) &&
                           frame_relation::same(event.test_ratio, fuse ? expected : old.test_ratio),
                       "GNSS velocity preserves innovation events and records only completed reset authority");
    }
    bool const replace_vertical = (full_reset && committed) || probe;
    __ESBMC_assert(owner.m_gnss.vertical_innovation.active == (full_reset && committed ? true
                                                               : probe                 ? fusion.diagnostics_valid
                                                                                       : vertical.active) &&
                       frame_relation::same(owner.m_gnss.vertical_innovation.innovation,
                                            full_reset && committed ? 0.
                                            : probe                 ? -results.fusion.fusion_innovation(2)
                                                                    : vertical.innovation) &&
                       frame_relation::same(owner.m_gnss.vertical_innovation.variance,
                                            full_reset && committed ? input.variances(2)
                                            : replace_vertical      ? fusion.innovation_variance(2)
                                                                    : vertical.variance),
                   "GNSS velocity preserves vertical-health evidence on early failure and retains the Down sign");
    auto expected_report = diagnostic;
    if (fuse)
    {
        auto const outcome =
            fusion.decision == formal_eskf::runtime::FusionDecision::fused      ? diagnostic_proof::Outcome::corrected
            : fusion.decision == formal_eskf::runtime::FusionDecision::rejected ? diagnostic_proof::Outcome::rejected
                                                                                : diagnostic_proof::Outcome::failed;
        expected_report = diagnostic_proof::evaluation(diagnostic, epoch, outcome, fusion.status, true);
        expected_report.dimension = 3;
        expected_report.gate_valid = fusion.diagnostics_valid;
        expected_report.innovation_limited = results.fusion.innovation_limited;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            if (fusion.diagnostics_valid)
            {
                expected_report.innovation[axis] = fusion.innovation(axis);
                expected_report.variance[axis] = fusion.innovation_variance(axis);
                expected_report.test_ratio[axis] = fusion.test_ratio(axis);
            }
            expected_report.fusion_innovation[axis] = results.fusion.fusion_innovation(axis);
        }
    }
    if (reset)
    {
        epoch.order += fuse;
        auto const status = committed ? Status::success : !fault && first != Status::success ? first : failure;
        expected_report.reset = {epoch, status, true, committed};
        expected_report.counts.resets += committed;
        expected_report.counts.reset_failures += !committed;
        if (committed)
            expected_report.last_reset_us = time;
    }
    __ESBMC_assert(diagnostic_proof::same(owner.report(Session::Group::gnss_velocity), expected_report) &&
                       owner.m_evaluation_order == order + unsigned(fuse) + unsigned(reset),
                   "GNSS velocity reports each correction and staged reset with its actual epoch and commit result");
    __ESBMC_assert(owner.m_fault == (fault || first != Status::success) &&
                       owner.m_fault_count == faults + unsigned(!fault && first != Status::success) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && first != Status::success) &&
                       owner.m_failure_status == (!fault && first != Status::success ? first : failure) &&
                       owner.m_failure_operation ==
                           (!fault && first != Status::success ? Operation::gnss_velocity : failed_operation) &&
                       owner.m_operation == Operation::gnss_velocity && owner.m_time_us == time &&
                       owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completion,
                   "GNSS velocity preserves first-failure provenance and all prediction epochs");
}
} // namespace gnss_velocity_proof

void verify_session_gnss_velocity(session_proof::Session owner, gnss_velocity_proof::Observation observation,
                                  gnss_velocity_proof::Results results, unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    gnss_velocity_proof::check(owner, observation, results);
}
