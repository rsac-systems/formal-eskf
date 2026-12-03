// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

// Caller protocol only. Prediction, aiding, continuity, feedback, acknowledgement
// and geographic producer effects remain explicit composition dependencies.
namespace fusion_protocol_proof
{
using namespace session_proof;
using Model = std::optional<Session::magnetic_model_type::sample_type>;
using Interval = Session::imu_history_type::interval_type;

struct Decisions
{
    bool magnetic_fault, continuity_ok, feedback_ok, acknowledgement_ok;
    bool attachment_ok, attachment_fault, origin_fault;
    std::uint64_t attachment_rejections;
    Status stationary_status;
};

struct Estimate
{
    State state;
    Covariance covariance;
};

Session * owner;
Model const * supplied_model;
Interval const * delayed_interval;
Decisions outcomes;
Estimate magnetic_result, stationary_result, continuity_result;
std::uint64_t epoch, previous_completion, attachment_rejections;
unsigned magnetic_calls, stationary_calls, continuity_calls, feedback_calls, acknowledgement_calls;
unsigned attachment_calls, origin_calls, delayed_calls, prediction_calls;

void common_epoch()
{
    __ESBMC_assert(owner->m_time_us == epoch && owner->m_covariance_time_us == epoch,
                   "Fusion stages retain one estimator and covariance epoch");
}

void unpublished_completion()
{
    common_epoch();
    __ESBMC_assert(owner->m_completed_fusion_us == previous_completion,
                   "Fusion completion is not published before output and IMU acknowledgement");
}

void apply(Estimate const & estimate)
{
    owner->m_state = estimate.state;
    owner->m_covariance = estimate.covariance;
}
} // namespace fusion_protocol_proof

namespace formal_eskf::runtime
{
using namespace fusion_protocol_proof;

template <> Interval const * Session::imu_history_type::delayed() const
{
    __ESBMC_assert(this == &owner->m_imu_history && delayed_calls++ == 0 && prediction_calls == 0,
                   "Fusion begin queries its actual delayed IMU owner once");
    return delayed_interval;
}

template <> void Session::predict_and_fuse(Interval const & interval)
{
    __ESBMC_assert(this == owner && &interval == delayed_interval && delayed_calls == 1 && prediction_calls++ == 0,
                   "Fusion begin passes the exact selected interval once to prediction");
    // This terminal call has no caller statements after it. Its state transition
    // is deliberately outside the begin-routing claim (T-40).
}

template <> void Session::complete_magnetic(Model const & model)
{
    __ESBMC_assert(this == owner && &model == supplied_model && magnetic_calls++ == 0 && stationary_calls == 0 &&
                       continuity_calls == 0 && feedback_calls == 0 && acknowledgement_calls == 0,
                   "Fusion completion forwards the original model before all subsequent stages");
    unpublished_completion();
    m_operation = Operation::magnetic;
    // Either outcome may have partially updated the estimate. No rollback or
    // finite/SPD numerical result is assumed by this protocol proof.
    apply(magnetic_result);
    if (outcomes.magnetic_fault)
    {
        check(Status::out_of_range);
    }
}

template <>
Status Session::zero_velocity_type::update(Sample const & sample, state_type & state, covariance_type & covariance,
                                           value_type minimum_norm, configuration::Ins::BiasUpdate const & mask)
{
    __ESBMC_assert(this == &owner->m_zero_velocity && &state == &owner->m_state &&
                       &covariance == &owner->m_covariance && &mask == &owner->m_bias_learning_result.bias_update &&
                       magnetic_calls == 1 && !outcomes.magnetic_fault && stationary_calls++ == 0 &&
                       continuity_calls == 0 && feedback_calls == 0 && acknowledgement_calls == 0,
                   "Stationary correction receives the actual estimate and bias policy after magnetic processing");
    unpublished_completion();
    __ESBMC_assert(sample.time_us == epoch && sample.context_time_us == owner->m_imu_context.land.time_us &&
                       sample.known_at_us == owner->m_imu_context.time_us &&
                       same_source(sample.source, owner->m_filtered_imu_source) &&
                       sample.at_rest == (owner->m_zero_velocity_imu_valid && owner->m_imu_context.land.known &&
                                          owner->m_imu_context.land.at_rest) &&
                       sample.tilt_aligned == owner->m_tilt_alignment.aligned() &&
                       sample.vertical_velocity_aiding == owner->m_gnss.lifecycle.state().velocity.active &&
                       same(minimum_norm, owner->m_parameters.minimum_quaternion_norm),
                   "Stationary correction uses the complete current fusion context and configured norm threshold");
    apply(stationary_result);
    return outcomes.stationary_status;
}

template <> bool Session::maintain_continuity()
{
    __ESBMC_assert(this == owner && magnetic_calls == 1 && !outcomes.magnetic_fault &&
                       stationary_calls == unsigned(ESKF_ZUPT != 0) && continuity_calls++ == 0 && feedback_calls == 0 &&
                       acknowledgement_calls == 0 && !m_fault,
                   "Continuity runs only after preceding aiding stages succeed");
    unpublished_completion();
    apply(continuity_result);
    if (!outcomes.continuity_ok)
    {
        check(Status::out_of_range);
    }
    return outcomes.continuity_ok;
}

template <> bool Session::output_predictor_type::correct(std::uint64_t time, state_type const & state)
{
    __ESBMC_assert(this == &owner->m_output && time == epoch && &state == &owner->m_state &&
                       startup_proof::same_state(state, continuity_result.state) && continuity_calls == 1 &&
                       outcomes.continuity_ok && feedback_calls++ == 0 && acknowledgement_calls == 0 &&
                       owner->m_phase == Session::Phase::idle && !owner->m_model_request.required,
                   "Output feedback uses the final fused estimate at the common epoch before IMU acknowledgement");
    unpublished_completion();
    return outcomes.feedback_ok;
}

template <> bool Session::imu_history_type::complete(std::uint64_t time)
{
    __ESBMC_assert(this == &owner->m_imu_history && time == epoch && feedback_calls == 1 && outcomes.feedback_ok &&
                       acknowledgement_calls++ == 0,
                   "IMU completion acknowledges exactly the epoch already accepted by output feedback");
    unpublished_completion();
    return outcomes.acknowledgement_ok;
}

template <> bool Session::attach_navigation()
{
    __ESBMC_assert(this == owner && feedback_calls == 1 && acknowledgement_calls == 1 && outcomes.feedback_ok &&
                       outcomes.acknowledgement_ok && m_completed_fusion_us == epoch &&
                       !m_navigation_frame.initialized() && attachment_calls++ == 0 && origin_calls == 0,
                   "Navigation attachment follows successful completion publication only when no frame exists");
    m_statistics.rejections = outcomes.attachment_rejections;
    attachment_rejections = m_statistics.rejections;
    if (outcomes.attachment_fault)
    {
        check(Status::out_of_range);
    }
    return outcomes.attachment_ok;
}

template <> void Session::update_origin()
{
    __ESBMC_assert(this == owner && feedback_calls == 1 && acknowledgement_calls == 1 && outcomes.feedback_ok &&
                       outcomes.acknowledgement_ok && m_completed_fusion_us == epoch && origin_calls++ == 0,
                   "Origin handling follows successful output and IMU completion");
    common_epoch();
    if (attachment_calls != 0)
    {
        __ESBMC_assert(m_statistics.rejections == attachment_rejections + !outcomes.attachment_ok,
                       "Deferred attachment records one caller rejection after preserving producer diagnostics");
    }
    if (outcomes.origin_fault)
    {
        check(Status::out_of_range);
    }
}
} // namespace formal_eskf::runtime

namespace fusion_protocol_proof
{
void check_begin(Session & session, Interval const & interval, bool available)
{
    __ESBMC_assume(!session.m_fault && session.m_phase == Session::Phase::idle);
    owner = &session;
    delayed_interval = available ? &interval : nullptr;
    delayed_calls = prediction_calls = 0;
    auto const time = session.m_time_us;
    auto const completed = session.m_completed_fusion_us;
    session.begin_fusion();
    __ESBMC_assert(delayed_calls == 1 && prediction_calls == unsigned(available),
                   "Valid fusion begin predicts exactly when a delayed interval exists");
    // A missing sample is a wait, not a successful prediction or a fault.
    if (!available)
    {
        __ESBMC_assert(!session.m_fault && session.m_phase == Session::Phase::idle && session.m_time_us == time &&
                           session.m_completed_fusion_us == completed,
                       "Missing delayed IMU retains the idle phase and completed/estimator epochs");
    }
}

void check_completion(Session & session, Model const & model, Decisions decisions, Estimate magnetic,
                      Estimate stationary, Estimate continuity)
{
    __ESBMC_assume(!session.m_fault && (session.m_phase == Session::Phase::magnetic_model ||
                                        session.m_phase == Session::Phase::fusion_completion));
    __ESBMC_assume(session.m_time_us == session.m_covariance_time_us);
    owner = &session;
    supplied_model = &model;
    outcomes = decisions;
    magnetic_result = magnetic;
    stationary_result = stationary;
    continuity_result = continuity;
    epoch = session.m_time_us;
    previous_completion = session.m_completed_fusion_us;
    magnetic_calls = stationary_calls = continuity_calls = feedback_calls = acknowledgement_calls = 0;
    attachment_calls = origin_calls = 0;
    auto const old_request = session.m_model_request;
    bool const had_frame = session.m_navigation_frame.initialized();
    auto const accel = session.m_accelerometer_stability.state();
    auto const gyro = session.m_gyroscope_stability.state();
    auto const stability_epoch = session.m_bias_stability_completion;

    bool const result = session.complete_fusion(model);
    bool const stationary_ok = !ESKF_ZUPT || succeeded(decisions.stationary_status);
    bool const aided = !decisions.magnetic_fault && stationary_ok;
    bool const ready = aided && decisions.continuity_ok;
    bool const completed = ready && decisions.feedback_ok && decisions.acknowledgement_ok;
    bool const early = !decisions.magnetic_fault && (!stationary_ok || !decisions.continuity_ok);
    __ESBMC_assert(magnetic_calls == 1 && stationary_calls == unsigned(ESKF_ZUPT && !decisions.magnetic_fault) &&
                       continuity_calls == unsigned(aided) && feedback_calls == unsigned(ready) &&
                       acknowledgement_calls == unsigned(ready && decisions.feedback_ok) &&
                       attachment_calls == unsigned(completed && !had_frame) && origin_calls == unsigned(completed) &&
                       result == completed,
                   "Fusion completion preserves ordered short circuiting across every independent stage outcome");
    common_epoch();
    __ESBMC_assert(session.m_completed_fusion_us == (completed ? epoch : previous_completion) &&
                       session.m_fault ==
                           (!completed || decisions.origin_fault || (!had_frame && decisions.attachment_fault)),
                   "Only accepted feedback and acknowledgement publish completion; later origin faults remain visible");
    if (!early)
    {
        auto const & request = session.m_model_request;
        __ESBMC_assert(session.m_phase == Session::Phase::idle && !request.required && request.latitude_deg == 0. &&
                           request.longitude_deg == 0. && request.origin_latitude_deg == 0. &&
                           request.origin_longitude_deg == 0.,
                       "Completion clears every consumed model request field before feedback");
    }
    else
    {
        __ESBMC_assert(session.m_model_request.required == old_request.required &&
                           same(session.m_model_request.latitude_deg, old_request.latitude_deg) &&
                           same(session.m_model_request.longitude_deg, old_request.longitude_deg) &&
                           same(session.m_model_request.origin_latitude_deg, old_request.origin_latitude_deg) &&
                           same(session.m_model_request.origin_longitude_deg, old_request.origin_longitude_deg),
                       "Early aiding failure does not consume the pending model request");
    }
    bool const pause = completed && stability_epoch != previous_completion;
    __ESBMC_assert(session.m_accelerometer_stability.state().last_eligible_us == (pause ? 0 : accel.last_eligible_us) &&
                       session.m_gyroscope_stability.state().last_eligible_us == (pause ? 0 : gyro.last_eligible_us) &&
                       session.m_accelerometer_stability.state().learning == (!pause && accel.learning) &&
                       session.m_gyroscope_stability.state().learning == (!pause && gyro.learning),
                   "Skipped bias monitoring pauses both qualifications only after accepted completion");
    auto const & after_accel = session.m_accelerometer_stability.state();
    auto const & after_gyro = session.m_gyroscope_stability.state();
    __ESBMC_assert(contract_proof::same_vector(after_accel.anchor, accel.anchor) &&
                       contract_proof::same_vector(after_gyro.anchor, gyro.anchor) &&
                       after_accel.eligible_us == accel.eligible_us && after_gyro.eligible_us == gyro.eligible_us &&
                       after_accel.stable == accel.stable && after_gyro.stable == gyro.stable &&
                       after_accel.device_id == accel.device_id && after_gyro.device_id == gyro.device_id &&
                       after_accel.calibration == accel.calibration && after_gyro.calibration == gyro.calibration &&
                       after_accel.estimate_us == accel.estimate_us && after_gyro.estimate_us == gyro.estimate_us &&
                       after_accel.evaluation_us == accel.evaluation_us &&
                       after_gyro.evaluation_us == gyro.evaluation_us &&
                       session.m_bias_stability_completion == stability_epoch,
                   "Skipped bias monitoring retains anchors, duration, stable, source identity and consumed epochs");
    auto const previous_feedback = feedback_calls;
    auto const previous_acknowledgement = acknowledgement_calls;
    __ESBMC_assert(!session.complete_fusion(model) && feedback_calls == previous_feedback &&
                       acknowledgement_calls == previous_acknowledgement && magnetic_calls == 1,
                   "A repeated completion cannot replay aiding, feedback or IMU acknowledgement");
}
} // namespace fusion_protocol_proof

void verify_session_begin_protocol(session_proof::Session owner, fusion_protocol_proof::Interval interval,
                                   bool available)
{
    fusion_protocol_proof::check_begin(owner, interval, available);
}

void verify_session_completion_protocol(session_proof::Session owner, fusion_protocol_proof::Model model,
                                        fusion_protocol_proof::Decisions decisions,
                                        fusion_protocol_proof::Estimate magnetic,
                                        fusion_protocol_proof::Estimate stationary,
                                        fusion_protocol_proof::Estimate continuity)
{
    fusion_protocol_proof::check_completion(owner, model, decisions, magnetic, stationary, continuity);
}
