// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "frame_relation.hpp"
#include "diagnostic_contract.hpp"
#include "../gnss_lifecycle_support.hpp"

namespace gnss_position_proof
{
using namespace session_proof;
using Vector = Session::vector3_type;
using Vector2 = Session::vector2_type;
using Frame = formal_eskf::geodesy::NedTransform<Backend>;
using Model = formal_eskf::runtime::FrameObservation<Backend, 2>;
using Result = formal_eskf::runtime::FusionResult<Backend, 2>;
using Continuity = Session::continuity_type;
using Lifecycle = Session::gnss_lifecycle_type;
using Action = Lifecycle::Action;

struct Results
{
    Frame frame;
    Vector offset, rotated_offset;
    double variance;
    Model model;
    Result fusion;
    State corrected, feedback_state, reset_state;
    Covariance corrected_covariance, reset_covariance;
    Continuity recovered{{}};
    Lifecycle feedback_lifecycle;
    Status frame_status, model_status, feedback_status, reset_status, recovery_status, output_status;
    bool feedback_return, output_return, rejected;
};

Session * caller;
Results const * supplied;
State before_state;
Covariance before_covariance;
Vector2 measurement;
double variance;
unsigned frames, offsets, products, squares, models, fusions, feedbacks, resets, recoveries, outputs;

using frame_relation::same_continuity;

double clamped_noise(Session const & owner)
{
    auto const accuracy = owner.m_gnss.input.sample.horizontal_accuracy_m;
    auto const lower = owner.m_settings.gnss.minimum_position_noise_m;
    auto const upper = owner.m_settings.gnss.maximum_position_noise_m;
    auto const floored = accuracy < lower ? lower : accuracy;
    return upper < floored ? upper : floored;
}

} // namespace gnss_position_proof

#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
namespace formal_eskf::linalg
{
template <>
template <>
gnss_position_proof::Vector Matrix<session_proof::Backend, 3, 3>::operator*
    <1>(gnss_position_proof::Vector const & right) const
{
    using namespace gnss_position_proof;
    __ESBMC_assert(products++ == 0 && frames == 1 && offsets == 1 && models == 0 &&
                       frame_relation::same_matrix(*this, supplied->frame.rotation) &&
                       frame_relation::same_matrix(right, supplied->offset),
                   "GNSS position rotates the complete receiver offset in the prepared frame");
    return supplied->rotated_offset;
}
} // namespace formal_eskf::linalg
#endif

namespace formal_eskf::runtime
{
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
template <> double session_proof::Session::square(double value)
{
    using namespace gnss_position_proof;
    __ESBMC_assert(squares++ == 0 && frames == 1 && offsets == 1 && models == 1 &&
                       frame_relation::same(value, clamped_noise(*caller)),
                   "GNSS position squares the ordered bounded noise after successful preparation");
    return supplied->variance;
}
#endif

template <> Status session_proof::Session::gnss_frame(geodesy::NedTransform<backend_type> & frame) const
{
    using namespace gnss_position_proof;
    __ESBMC_assert(this == caller && frames++ == 0 && offsets == 0 && models == 0,
                   "GNSS position prepares its recovery frame before offset and observation");
    frame = supplied->frame;
    return supplied->frame_status;
}

template <> session_proof::Session::vector3_type session_proof::Session::gnss_position_offset() const
{
    using namespace gnss_position_proof;
    __ESBMC_assert(this == caller && frames == 1 && offsets++ == 0 && models == 0,
                   "GNSS position queries the receiver offset only after successful frame preparation");
    return supplied->offset;
}

template <>
Status position_observation<session_proof::Backend, 2>(gnss_position_proof::Vector const & position,
                                                       gnss_position_proof::Vector2 const & value,
                                                       linalg::Matrix<session_proof::Backend, 2, 3> const & projection,
                                                       gnss_position_proof::Vector2 const & offset,
                                                       gnss_position_proof::Model & output)
{
    using namespace gnss_position_proof;
    __ESBMC_assert(&position == &caller->m_state.p_n && offsets == 1 && models++ == 0 &&
                       frame_relation::same_matrix(value, measurement),
                   "GNSS position negates the rotated receiver offset in the observation axes");
    for (unsigned row = 0; row < 2; ++row)
    {
        __ESBMC_assert(frame_relation::same(offset(row), supplied->frame.translation(row)),
                       "GNSS position uses horizontal frame translation");
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(frame_relation::same(projection(row, column), supplied->frame.rotation(row, column)),
                           "GNSS position uses the two horizontal projection rows");
        }
    }
    output = supplied->model;
    return supplied->model_status;
}

template <>
FusionResult<session_proof::Backend, 2> fuse_measurement<session_proof::Backend, 2>(
    session_proof::State const & state, session_proof::Covariance const & covariance,
    gnss_position_proof::Vector2 const & innovation, linalg::Matrix<session_proof::Backend, 2, 15> const & H,
    session_proof::Session::matrix2_type const & noise, double minimum, double sigma, session_proof::State & output,
    session_proof::Covariance & covariance_output, configuration::Ins::BiasUpdate const & permission)
{
    using namespace gnss_position_proof;
    __ESBMC_assert(fusions++ == 0 && models == 1 && &state == &caller->m_state && &output == &state &&
                       &covariance == &caller->m_covariance && &covariance_output == &covariance &&
                       frame_relation::same_matrix(innovation, supplied->model.innovation) &&
                       frame_relation::same_matrix(H, supplied->model.H) &&
                       frame_relation::same(minimum, caller->m_parameters.minimum_quaternion_norm) &&
                       frame_relation::same(sigma, caller->m_settings.gnss.gate_sigma) &&
                       &permission == &caller->m_bias_learning_result.bias_update,
                   "GNSS position forwards the complete prepared model and live correction permissions");
    for (unsigned row = 0; row < 2; ++row)
    {
        for (unsigned column = 0; column < 2; ++column)
        {
            __ESBMC_assert(frame_relation::same(noise(row, column), double(row == column) * variance),
                           "GNSS position clamps accuracy before squaring and preserves IEEE noise arithmetic");
        }
    }
    output = supplied->corrected;
    covariance_output = supplied->corrected_covariance;
    return supplied->fusion;
}

template <>
bool session_proof::Session::record_gps_fusion(gnss_lifecycle_type::Group group, FusionDecision decision, Status status)
{
    using namespace gnss_position_proof;
    __ESBMC_assert(this == caller && feedbacks++ == 0 && fusions == 1 &&
                       group == Lifecycle::Group::horizontal_position && decision == supplied->fusion.decision &&
                       status == supplied->fusion.status,
                   "GNSS position feeds back the actual correction outcome to its own lifecycle group");
    m_state = supplied->feedback_state;
    m_gnss.lifecycle = supplied->feedback_lifecycle;
    m_gnss.position_rejected = supplied->rejected;
    (void)check(supplied->feedback_status);
    return supplied->feedback_return;
}

template <>
Status
reset_navigation_in_frame<session_proof::Backend>(session_proof::State & state, session_proof::Covariance & covariance,
                                                  geodesy::NedTransform<session_proof::Backend> const & frame,
                                                  NavigationReset group, gnss_position_proof::Vector const & value,
                                                  gnss_position_proof::Vector const & noise, double minimum,
                                                  gnss_position_proof::Vector & delta)
{
    using namespace gnss_position_proof;
    __ESBMC_assert(resets++ == 0 && models == 1 && &state != &caller->m_state && &covariance != &caller->m_covariance &&
                       frame_relation::same_state(state, before_state) &&
                       frame_relation::same_matrix(covariance, before_covariance) &&
                       frame_relation::same_matrix(frame.rotation, supplied->frame.rotation) &&
                       frame_relation::same_matrix(frame.translation, supplied->frame.translation) &&
                       group == NavigationReset::horizontal_position &&
                       frame_relation::same(value(0), measurement(0)) &&
                       frame_relation::same(value(1), measurement(1)) && frame_relation::same(value(2), 0.) &&
                       frame_relation::same(noise(0), variance) && frame_relation::same(noise(1), variance) &&
                       frame_relation::same(noise(2), 0.) &&
                       frame_relation::same(minimum, caller->m_parameters.minimum_quaternion_norm),
                   "GNSS position stages only horizontal recovery with the original prior, frame and noise");
    state = supplied->reset_state;
    covariance = supplied->reset_covariance;
    delta = supplied->offset;
    return supplied->reset_status;
}

template <>
Status session_proof::Session::continuity_type::recover_position(matrix_type const & basis,
                                                                 std::array<bool, 3> const & axes)
{
    using namespace gnss_position_proof;
    __ESBMC_assert(recoveries++ == 0 && resets == 1 && supplied->reset_status == Status::success &&
                       this != &caller->m_continuity && same_continuity(*this, caller->m_continuity) &&
                       frame_relation::same_matrix(basis, supplied->frame.rotation) && axes[0] && axes[1] && !axes[2],
                   "GNSS position recovers horizontal continuity on a staged owner only");
    *this = supplied->recovered;
    return supplied->recovery_status;
}

template <>
bool session_proof::Session::reset_output(quaternion_type const & q, vector3_type const & v, vector3_type const & p,
                                          OutputReset request)
{
    using namespace gnss_position_proof;
    __ESBMC_assert(this == caller && outputs++ == 0 && recoveries == 1 &&
                       supplied->recovery_status == Status::success &&
                       frame_relation::same_state(m_state, before_state) &&
                       frame_relation::same_matrix(m_covariance, before_covariance) &&
                       frame_relation::same_matrix(q.coefficients(), quaternion_type{}.coefficients()) &&
                       frame_relation::same_matrix(v, Vector{}) && request.horizontal_position && !request.velocity &&
                       !request.vertical_velocity && !request.attitude && request.height_count == 0,
                   "GNSS position synchronizes output before committing the staged main-state reset");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(frame_relation::same(p(axis), supplied->reset_state.p_n(axis) - before_state.p_n(axis)),
                       "GNSS position output receives the exact working-frame position increment");
    }
    (void)check(supplied->output_status);
    return supplied->output_return;
}
} // namespace formal_eskf::runtime

namespace gnss_position_proof
{
void check(Session & owner, Results const & results)
{
    caller = &owner;
    supplied = &results;
    before_state = owner.m_state;
    before_covariance = owner.m_covariance;
    frames = offsets = products = squares = models = fusions = feedbacks = resets = recoveries = outputs = 0;
    for (unsigned row = 0; row < 2; ++row)
    {
#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
        double const offset = results.rotated_offset(row);
#else
        double offset = 0.;
        for (unsigned column = 0; column < 3; ++column)
        {
            offset += results.frame.rotation(row, column) * results.offset(column);
        }
#endif
        measurement(row) = -offset;
    }
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
    variance = results.variance;
#else
    auto const noise = clamped_noise(owner);
    variance = noise * noise;
#endif
    auto const action = owner.m_gnss.lifecycle.state().horizontal_position.action;
    bool const prepare = action != Action::none;
    bool const model = prepare && results.frame_status == Status::success;
    bool const ready = model && results.model_status == Status::success;
    bool const reset = ready && action == Action::reset;
    bool const fuse = ready && action == Action::fuse;
    bool const recover = reset && results.reset_status == Status::success;
    bool const acknowledge = recover && results.recovery_status == Status::success;
    auto const lifecycle = owner.m_gnss.lifecycle;
    auto next_lifecycle = lifecycle;
    Status const feedback =
        owner.m_gnss.sample.time_us == lifecycle.m_sample_time_us ? Status::success : Status::out_of_range;
    if (acknowledge && feedback == Status::success)
    {
        auto & target = next_lifecycle.m_state.horizontal_position;
        target.start_time_us = target.active ? target.start_time_us : lifecycle.m_update_time_us;
        target.action = Action::none;
        target.active = true;
        target.recovery_required = false;
        target.stop_reason = Lifecycle::StopReason::none;
        target.last_reset_time_us = lifecycle.m_update_time_us;
    }
    bool const output = acknowledge && feedback == Status::success;
    bool const committed = output && results.output_return;
    bool const accepted = (!prepare || ready) && (!reset || committed) && (!fuse || results.feedback_return);
    auto const continuity = owner.m_continuity;
    auto const events = owner.m_innovations.position;
    auto const ratio = owner.m_gnss.position_test_ratio;
    auto const rejected = owner.m_gnss.position_rejected;
    auto const diagnostic = owner.report(Session::Group::gnss_position);
    auto const order = owner.m_evaluation_order;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completion = owner.m_completed_fusion_us;
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const failure = owner.m_failure_status;
    auto const failed_operation = owner.m_failure_operation;
    Status const first = prepare && results.frame_status != Status::success      ? results.frame_status
                         : model && results.model_status != Status::success      ? results.model_status
                         : fuse                                                  ? results.feedback_status
                         : reset && results.reset_status != Status::success      ? results.reset_status
                         : recover && results.recovery_status != Status::success ? results.recovery_status
                         : acknowledge && feedback != Status::success            ? feedback
                         : output                                                ? results.output_status
                                                                                 : Status::success;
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

    bool const actual = owner.fuse_gps_position();
#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
    __ESBMC_assert(products == unsigned(model),
                   "GNSS position rotates its offset only after successful frame preparation");
#endif
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
    __ESBMC_assert(squares == unsigned(ready),
                   "GNSS position squares its bounded noise only after successful observation preparation");
#endif
    __ESBMC_assert(actual == accepted && frames == unsigned(prepare) && offsets == unsigned(model) &&
                       models == unsigned(model) && fusions == unsigned(fuse) && feedbacks == unsigned(fuse) &&
                       resets == unsigned(reset) && recoveries == unsigned(recover) && outputs == unsigned(output),
                   "GNSS position follows complete preparation, correction and reset first-failure routes");
    __ESBMC_assert((committed ? frame_relation::same_state(owner.m_state, results.reset_state)
                    : fuse    ? frame_relation::same_state(owner.m_state, results.feedback_state)
                              : frame_relation::same_state(owner.m_state, before_state)) &&
                       (committed ? frame_relation::same_matrix(owner.m_covariance, results.reset_covariance)
                        : fuse    ? frame_relation::same_matrix(owner.m_covariance, results.corrected_covariance)
                                  : frame_relation::same_matrix(owner.m_covariance, before_covariance)) &&
                       (committed ? same_continuity(owner.m_continuity, results.recovered)
                                  : same_continuity(owner.m_continuity, continuity)) &&
                       (committed ? gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, next_lifecycle)
                        : fuse
                            ? gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, results.feedback_lifecycle)
                            : gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, lifecycle)),
                   "GNSS position publishes staged reset owners together and retains correction failure effects");
    double const maximum = results.fusion.test_ratio(0) < results.fusion.test_ratio(1) ? results.fusion.test_ratio(1)
                                                                                       : results.fusion.test_ratio(0);
    double const expected_ratio = committed ? 0.
                                  : fuse    ? (results.fusion.diagnostics_valid ? maximum : double(NAN))
                                            : ratio;
    __ESBMC_assert(frame_relation::same(owner.m_gnss.position_test_ratio, expected_ratio) &&
                       owner.m_gnss.position_rejected == (committed ? false
                                                          : fuse    ? results.rejected
                                                                    : rejected),
                   "GNSS position clears rejection only after complete reset and retains current correction evidence");
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        auto const & event = owner.m_innovations.position[axis];
        auto const & old = events[axis];
        __ESBMC_assert(
            event.clear == old.clear && event.measurement == (fuse || old.measurement) &&
                event.reset == (committed || old.reset) &&
                event.time_us == (fuse || committed ? owner.m_gnss.sample.time_us : old.time_us) &&
                frame_relation::same(event.innovation, fuse ? results.fusion.innovation(axis) : old.innovation) &&
                frame_relation::same(
                    event.test_ratio,
                    fuse ? (results.fusion.diagnostics_valid ? results.fusion.test_ratio(axis) : double(NAN))
                         : old.test_ratio),
            "GNSS position retains event history and records only completed reset authority");
    }
    auto report = diagnostic;
    bool const preparation_failed = prepare && !ready;
    if (preparation_failed)
    {
        report = diagnostic_proof::evaluation(diagnostic, epoch, diagnostic_proof::Outcome::failed,
                                              fault ? failure : first, false);
    }
    if (fuse)
    {
        auto const & f = results.fusion;
        auto const outcome =
            f.decision == formal_eskf::runtime::FusionDecision::fused      ? diagnostic_proof::Outcome::corrected
            : f.decision == formal_eskf::runtime::FusionDecision::rejected ? diagnostic_proof::Outcome::rejected
                                                                           : diagnostic_proof::Outcome::failed;
        report = diagnostic_proof::evaluation(diagnostic, epoch, outcome, f.status, true);
        report.dimension = 2;
        report.gate_valid = f.diagnostics_valid;
        for (unsigned axis = 0; axis < 2; ++axis)
        {
            if (f.diagnostics_valid)
            {
                report.innovation[axis] = report.fusion_innovation[axis] = f.innovation(axis);
                report.variance[axis] = f.innovation_variance(axis);
                report.test_ratio[axis] = f.test_ratio(axis);
            }
        }
    }
    if (reset)
    {
        report.reset = {epoch,
                        committed                            ? Status::success
                        : !fault && first != Status::success ? first
                                                             : failure,
                        true, committed};
        report.counts.resets += committed;
        report.counts.reset_failures += !committed;
        if (committed)
            report.last_reset_us = time;
    }
    __ESBMC_assert(
        diagnostic_proof::same(owner.report(Session::Group::gnss_position), report) &&
            owner.m_evaluation_order == order + unsigned(preparation_failed || fuse || reset),
        "GNSS position reports preparation, correction and reset with their actual epochs and commit result");
    __ESBMC_assert(owner.m_fault == (fault || first != Status::success) &&
                       owner.m_fault_count == faults + unsigned(!fault && first != Status::success) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && first != Status::success) &&
                       owner.m_failure_status == (!fault && first != Status::success ? first : failure) &&
                       owner.m_failure_operation ==
                           (!fault && first != Status::success ? Operation::gnss_position : failed_operation) &&
                       owner.m_operation == Operation::gnss_position && owner.m_time_us == time &&
                       owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completion,
                   "GNSS position preserves first-failure provenance and prediction epochs");
}
} // namespace gnss_position_proof

void verify_session_gnss_position(session_proof::Session owner, gnss_position_proof::Results results,
                                  unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    gnss_position_proof::check(owner, results);
}
