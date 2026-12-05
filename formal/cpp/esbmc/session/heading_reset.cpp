// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "reset_report_support.hpp"
#include "magnetic_contract.hpp"
#include "../magnetometer_lifecycle_support.hpp"

namespace heading_reset_proof
{
using namespace session_proof;
using Quaternion = Session::quaternion_type;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Heading = formal_eskf::runtime::MagneticHeading<Backend>;
using Tilt = formal_eskf::runtime::TiltAlignment<Backend>;
using Continuity = Session::continuity_type;
using Output = Session::output_predictor_type;
using Body = Session::BodyOutput;
using Lifecycle = Session::magnetic_lifecycle_type;

struct Results
{
    State aligned, rebased, realigned;
    Covariance aligned_covariance, rebased_covariance, realigned_covariance;
    Quaternion delta, residual;
    Vector reference;
    Heading heading;
    Tilt tilt;
    Continuity continuity{{}};
    Body before, after;
    Status align, origin, realign, heading_status, continuity_status, tilt_status;
    bool output_prepared, output_reset;
};

Session * owner;
Results const * replies;
State const * prior;
Covariance const * prior_covariance;
State * candidate;
Covariance * candidate_covariance;
Heading const * original_heading;
Tilt const * original_tilt;
Continuity const * original_continuity;
bool local;
unsigned references, alignments, origins, headings, continuities, tilts, bodies, preparations, commits, reset_calls,
    reports;

bool same_heading(Heading const & a, Heading const & b)
{
    return frame_relation::same_matrix(a.m_acceleration, b.m_acceleration) &&
           frame_relation::same(a.m_state.innovation, b.m_state.innovation) &&
           frame_relation::same(a.m_state.filtered_innovation, b.m_state.filtered_innovation) &&
           frame_relation::same(a.m_state.horizontal_acceleration, b.m_state.horizontal_acceleration) &&
           a.m_state.innovation_valid == b.m_state.innovation_valid && a.m_state.observable == b.m_state.observable &&
           a.m_state.consistent == b.m_state.consistent && a.m_heading_seed_pending == b.m_heading_seed_pending;
}

bool same_tilt(Tilt const & a, Tilt const & b)
{
    return a.m_aligned == b.m_aligned && frame_relation::same(a.m_variance, b.m_variance);
}

void staged_only()
{
    __ESBMC_assert(frame_relation::same_state(owner->m_state, *prior) &&
                       frame_relation::same_matrix(owner->m_covariance, *prior_covariance) &&
                       same_heading(owner->m_magnetic.heading, *original_heading) &&
                       same_tilt(owner->m_tilt_alignment, *original_tilt) &&
                       frame_relation::same_continuity(owner->m_continuity, *original_continuity),
                   "Heading reset prepares distinct candidates before publishing any main participant");
}

Status lifecycle_reset(Lifecycle & value, std::uint64_t time, bool success)
{
    if (value.m_state.action != Lifecycle::Action::reset || time != value.m_sample_time_us)
    {
        return Status::out_of_range;
    }
    auto & state = value.m_state;
    state.action = Lifecycle::Action::none;
    if (success)
    {
        if (state.start_time_us == 0)
        {
            state.start_time_us = value.m_update_time_us;
        }
        state.active = true;
        state.recovery_reason = Lifecycle::RecoveryReason::none;
        state.stop_reason = Lifecycle::StopReason::none;
        state.last_reset_time_us = value.m_update_time_us;
        value.m_heading_reset_required = false;
    }
    else
    {
        state.recovery_reason = Lifecycle::RecoveryReason::reset_failed;
        mag_lifecycle_proof::stop(state, Lifecycle::StopReason::recovery_required);
    }
    return Status::success;
}
} // namespace heading_reset_proof

namespace formal_eskf::runtime
{
template <>
session_proof::Session::vector3_type session_proof::Session::magnetic_reference(vector3_type const & reference) const
{
    using namespace heading_reset_proof;
    __ESBMC_assert(this == owner && references++ == 0 && alignments == 0 &&
                       &reference == &m_magnetic_model.observation_n(),
                   "Heading reset first transforms the owned magnetic observation reference");
    return replies->reference;
}

template <>
Status reset_magnetic_heading<session_proof::Backend>(
    session_proof::State const & state, session_proof::Covariance const & covariance,
    heading_reset_proof::Vector const & body, heading_reset_proof::Vector const & reference, double variance,
    double horizontal, double minimum, session_proof::State & state_output,
    session_proof::Covariance & covariance_output, heading_reset_proof::Quaternion & delta)
{
    using namespace heading_reset_proof;
    staged_only();
    bool const first = alignments++ == 0;
    __ESBMC_assert(references == 1 && &state == &state_output && &covariance == &covariance_output &&
                       &state != &owner->m_state && &covariance != &owner->m_covariance &&
                       frame_relation::same_matrix(body, owner->m_magnetic.filter.field_b()) &&
                       frame_relation::same(variance, owner->m_settings.magnetic.heading_noise_rad *
                                                          owner->m_settings.magnetic.heading_noise_rad) &&
                       frame_relation::same(horizontal, owner->m_settings.magnetic.field.minimum_horizontal_field) &&
                       frame_relation::same(minimum, owner->m_parameters.minimum_quaternion_norm),
                   "Heading reset uses exact configured noise and disjoint in-place candidate state and covariance");
    __ESBMC_assert(
        (first ? frame_relation::same_state(state, *prior) : frame_relation::same_state(state, replies->rebased)) &&
            (first ? frame_relation::same_matrix(covariance, *prior_covariance)
                   : frame_relation::same_matrix(covariance, replies->rebased_covariance)) &&
            (first ? frame_relation::same_matrix(reference, replies->reference)
                   : frame_relation::same_matrix(reference, owner->m_magnetic_model.observation_n())) &&
            (first ? origins == 0 : local && origins == 1 && alignments == 2),
        "Local gauge reset establishes heading variance again only after origin rotation");
    candidate = &state_output;
    candidate_covariance = &covariance_output;
    // Arbitrary scratch writes on failure are allowed; callers may not publish
    // them. The independent numerical producer supplies stronger local contracts.
    if (first)
    {
        state_output = replies->aligned;
        covariance_output = replies->aligned_covariance;
        delta = replies->delta;
    }
    else
    {
        state_output = replies->realigned;
        covariance_output = replies->realigned_covariance;
        delta = replies->residual;
    }
    return first ? replies->align : replies->realign;
}

template <>
Status rebase_origin<session_proof::Backend>(session_proof::State const & state,
                                             session_proof::Covariance const & covariance,
                                             geodesy::NedTransform<session_proof::Backend> const & transform,
                                             double minimum, session_proof::State & state_output,
                                             session_proof::Covariance & covariance_output)
{
    using namespace heading_reset_proof;
    staged_only();
    __ESBMC_assert(local && origins++ == 0 && alignments == 1 && replies->align == Status::success &&
                       &state == &owner->m_state && &covariance == &owner->m_covariance && &state_output == candidate &&
                       &covariance_output == candidate_covariance &&
                       frame_relation::same_matrix(transform.rotation, so3::to_rotation_matrix(replies->delta)) &&
                       frame_relation::same_matrix(transform.translation, Vector{}) &&
                       frame_relation::same(minimum, owner->m_parameters.minimum_quaternion_norm),
                   "Local heading reset rotates the original state and covariance with zero translation");
    state_output = replies->rebased;
    covariance_output = replies->rebased_covariance;
    return replies->origin;
}

template <> Status heading_reset_proof::Heading::rebase(so3::UnitQuaternion<session_proof::Backend> const & delta)
{
    using namespace heading_reset_proof;
    staged_only();
    __ESBMC_assert(headings++ == 0 && this != &owner->m_magnetic.heading && same_heading(*this, *original_heading) &&
                       alignments == 2 && replies->realign == Status::success && continuities == 0 &&
                       frame_relation::same_matrix(delta.coefficients(), replies->delta.coefficients()),
                   "Local reset prepares heading history with the first gauge rotation after realignment");
    *this = replies->heading;
    return replies->heading_status;
}

template <> Status heading_reset_proof::Continuity::rebase(matrix_type const & rotation, std::uint64_t epoch)
{
    using namespace heading_reset_proof;
    staged_only();
    __ESBMC_assert(continuities++ == 0 && this != &owner->m_continuity &&
                       frame_relation::same_continuity(*this, *original_continuity) && headings == 1 &&
                       replies->heading_status == Status::success && tilts == 0 &&
                       frame_relation::same_matrix(rotation, so3::to_rotation_matrix(replies->delta)) &&
                       epoch == owner->m_navigation_frame.generation(),
                   "Local reset prepares continuity in the existing navigation generation before tilt");
    *this = replies->continuity;
    return replies->continuity_status;
}

template <>
Status heading_reset_proof::Tilt::rebase(so3::UnitQuaternion<session_proof::Backend> const & rotation,
                                         linalg::Matrix<session_proof::Backend, 3, 3> const & covariance)
{
    using namespace heading_reset_proof;
    staged_only();
    __ESBMC_assert(
        tilts++ == 0 && this != &owner->m_tilt_alignment && same_tilt(*this, *original_tilt) && continuities == 1 &&
            replies->continuity_status == Status::success &&
            frame_relation::same_matrix(rotation.coefficients(), replies->realigned.q_nb.coefficients()) &&
            frame_relation::same_matrix(covariance, replies->realigned_covariance.template block<6, 6, 3, 3>()),
        "Local reset refreshes tilt from the final staged attitude and body-error covariance block");
    *this = replies->tilt;
    return replies->tilt_status;
}

template <> heading_reset_proof::Body session_proof::Session::body_output() const
{
    using namespace heading_reset_proof;
    staged_only();
    __ESBMC_assert(this == owner && bodies++ == 0 && local && origins == 1 && preparations == 0,
                   "Local reset captures current body output even when a later staged preparation failed");
    return replies->before;
}

template <>
heading_reset_proof::Body
session_proof::Session::body_output(vector3_type const & position, vector3_type const & velocity,
                                    quaternion_type const & attitude, vector3_type const & angular) const
{
    using namespace heading_reset_proof;
    staged_only();
    auto const rotation = so3::to_rotation_matrix(replies->delta);
    auto const & current = m_output.current();
    __ESBMC_assert(
        this == owner && bodies++ == 1 && local && preparations == 0 &&
            frame_relation::same_matrix(position, rotation * current.p_n) &&
            frame_relation::same_matrix(velocity, rotation * current.v_n) &&
            frame_relation::same_matrix(attitude.coefficients(), (replies->delta * current.q_nb).coefficients()) &&
            frame_relation::same_matrix(angular, m_output.angular_rate_b()),
        "Local reset rotates current output using the first delta and preserves body angular rate");
    return replies->after;
}

template <>
bool heading_reset_proof::Output::prepare_rebase(quaternion_type const & delta, vector3_type const & translation)
{
    using namespace heading_reset_proof;
    staged_only();
    __ESBMC_assert(this == &owner->m_output && preparations++ == 0 && bodies == 2 && tilts == 1 &&
                       replies->tilt_status == Status::success && replies->before.status == Status::success &&
                       replies->after.status == Status::success &&
                       frame_relation::same_matrix(delta.coefficients(), replies->delta.coefficients()) &&
                       frame_relation::same_matrix(translation, Vector{}),
                   "Output history preparation follows every participant and both valid body outputs");
    // Private preparation workspace is outside this caller's publication claim.
    return replies->output_prepared;
}

template <> void heading_reset_proof::Output::commit_rebase()
{
    using namespace heading_reset_proof;
    __ESBMC_assert(this == &owner->m_output && commits++ == 0 && preparations == 1 && replies->output_prepared &&
                       frame_relation::same_state(owner->m_state, replies->realigned) &&
                       frame_relation::same_matrix(owner->m_covariance, replies->realigned_covariance),
                   "Output history commits only after successful preparation and main candidate publication");
}

template <>
bool session_proof::Session::reset_output(quaternion_type const & delta, vector3_type const & velocity,
                                          vector3_type const & position, OutputReset request)
{
    using namespace heading_reset_proof;
    staged_only();
    __ESBMC_assert(this == owner && !local && reset_calls++ == 0 && alignments == 1 && origins == 0 &&
                       frame_relation::same_matrix(delta.coefficients(), replies->delta.coefficients()) &&
                       frame_relation::same_matrix(velocity, Vector{}) &&
                       frame_relation::same_matrix(position, Vector{}) && request.attitude && !request.velocity &&
                       !request.horizontal_position && !request.vertical_velocity && request.height_count == 0,
                   "Attached heading reset forwards only the attitude reset before publishing main state");
    return replies->output_reset;
}

template <>
void session_proof::Session::record_output_reset(BodyOutput const & before, BodyOutput const & after,
                                                 OutputReset request, bool current)
{
    using namespace heading_reset_proof;
    __ESBMC_assert(this == owner && reports++ == 0 && local && commits == 1 &&
                       reset_report_proof::same_body(before, replies->before) &&
                       reset_report_proof::same_body(after, replies->after) && request.attitude && !request.velocity &&
                       !request.horizontal_position && !request.vertical_velocity && request.height_count == 0 &&
                       current && same_heading(m_magnetic.heading, replies->heading) &&
                       same_tilt(m_tilt_alignment, replies->tilt) &&
                       frame_relation::same_continuity(m_continuity, replies->continuity),
                   "Local reset reports exact body deltas after publishing all staged participants");
}
} // namespace formal_eskf::runtime

void check_session_heading_reset(session_proof::Session & value, std::uint64_t time,
                                 heading_reset_proof::Results const & results)
{
    using namespace heading_reset_proof;
    owner = &value;
    replies = &results;
    auto const state = value.m_state;
    auto const covariance = value.m_covariance;
    auto const heading = value.m_magnetic.heading;
    auto const tilt = value.m_tilt_alignment;
    auto const continuity = value.m_continuity;
    auto lifecycle = value.m_magnetic.lifecycle;
    auto const events = value.m_innovations.magnetic;
    auto const frame_epoch = value.m_frame_epoch;
    auto const external = value.m_external_heading;
    auto const aligned = value.m_heading_aligned;
    auto const reference_id = value.m_heading_reference_id;
    auto const reference = value.m_heading_reference;
    auto const epoch = value.m_time_us;
    auto const covariance_epoch = value.m_covariance_time_us;
    prior = &state;
    prior_covariance = &covariance;
    original_heading = &heading;
    original_tilt = &tilt;
    original_continuity = &continuity;
    local = !value.m_navigation_frame.axes_known();
    references = alignments = origins = headings = continuities = tilts = bodies = preparations = commits =
        reset_calls = reports = 0;

    Status status = results.align;
    bool const gauge = local && status == Status::success;
    if (gauge)
    {
        status = results.origin != Status::success              ? results.origin
                 : results.realign != Status::success           ? results.realign
                 : results.heading_status != Status::success    ? results.heading_status
                 : results.continuity_status != Status::success ? results.continuity_status
                                                                : results.tilt_status;
        if (status == Status::success && (results.before.status != Status::success ||
                                          results.after.status != Status::success || !results.output_prepared))
        {
            status = Status::non_finite_result;
        }
    }
    Status const feedback = lifecycle_reset(lifecycle, time, status == Status::success);
    bool const reset_output = feedback == Status::success && status == Status::success && !local;
    bool const accepted = feedback == Status::success && status == Status::success && (local || results.output_reset);
    auto expected_lifecycle = value.m_magnetic.lifecycle;
    if (feedback != Status::success)
    {
        status = feedback;
    }
    else if (reset_output && !results.output_reset)
    {
        Status const failure = lifecycle_reset(expected_lifecycle, time, false);
        status = failure == Status::success ? Status::out_of_range : failure;
    }
    else
    {
        expected_lifecycle = lifecycle;
    }
    auto expected_heading = heading;
    auto expected_continuity = continuity;
    if (accepted && local)
    {
        expected_heading = results.heading;
        expected_continuity = results.continuity;
    }
    if (accepted)
    {
        expected_heading.m_state.innovation = 0.;
        expected_heading.m_state.filtered_innovation = 0.;
        expected_heading.m_state.innovation_valid = false;
        expected_heading.m_state.consistent = true;
        expected_heading.m_heading_seed_pending = false;
        expected_continuity.m_state.heading = false;
    }

    Status const actual = value.reset_magnetic_heading(time);

    __ESBMC_assert(actual == status && origins == unsigned(gauge) &&
                       alignments == 1U + unsigned(gauge && results.origin == Status::success) &&
                       headings ==
                           unsigned(gauge && results.origin == Status::success && results.realign == Status::success) &&
                       continuities == unsigned(headings != 0 && results.heading_status == Status::success) &&
                       tilts == unsigned(continuities != 0 && results.continuity_status == Status::success) &&
                       bodies == 2U * unsigned(gauge) &&
                       preparations == unsigned(tilts != 0 && results.tilt_status == Status::success &&
                                                results.before.status == Status::success &&
                                                results.after.status == Status::success) &&
                       commits == unsigned(accepted && local) && reset_calls == unsigned(reset_output) &&
                       reports == unsigned(accepted && local),
                   "Heading reset preserves first-failure order and local-gauge versus attached transactions");
    // Select complete scalar relations rather than conditional references to
    // different aggregate objects. Every coefficient and outcome is retained.
    bool const same_state = !accepted ? frame_relation::same_state(value.m_state, state)
                            : local   ? frame_relation::same_state(value.m_state, results.realigned)
                                      : frame_relation::same_state(value.m_state, results.aligned);
    bool const same_covariance = !accepted ? frame_relation::same_matrix(value.m_covariance, covariance)
                                 : local ? frame_relation::same_matrix(value.m_covariance, results.realigned_covariance)
                                         : frame_relation::same_matrix(value.m_covariance, results.aligned_covariance);
    bool const same_tilt_state =
        accepted && local ? same_tilt(value.m_tilt_alignment, results.tilt) : same_tilt(value.m_tilt_alignment, tilt);
    __ESBMC_assert(same_state && same_covariance && same_tilt_state &&
                       same_heading(value.m_magnetic.heading, expected_heading) &&
                       frame_relation::same_continuity(value.m_continuity, expected_continuity) &&
                       magnetic_contract::same_lifecycle(value.m_magnetic.lifecycle, expected_lifecycle),
                   "Heading reset publishes successful complete participants and preserves failed candidates");
    auto const wanted_reference =
        value.m_magnetic_model.heading_source() == Session::magnetic_model_type::HeadingSource::magnetic_north
            ? formal_eskf::runtime::InsCapabilities::HeadingReference::magnetic_north
            : formal_eskf::runtime::InsCapabilities::HeadingReference::true_north;
    __ESBMC_assert(value.m_frame_epoch == frame_epoch + unsigned(accepted && local) &&
                       value.m_external_heading == (accepted ? false : external) &&
                       value.m_heading_aligned == (accepted ? true : aligned) &&
                       value.m_heading_reference_id ==
                           (accepted ? value.m_magnetic_model.reference_id() : reference_id) &&
                       value.m_heading_reference == (accepted ? wanted_reference : reference) &&
                       value.m_time_us == epoch && value.m_covariance_time_us == covariance_epoch,
                   "Only a committed real heading reset changes qualification and gauge provenance");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        auto const & before = events[axis];
        auto const & after = value.m_innovations.magnetic[axis];
        __ESBMC_assert(after.reset == (accepted || before.reset) &&
                           after.time_us == (accepted ? time : before.time_us) && after.clear == before.clear &&
                           after.measurement == before.measurement &&
                           frame_relation::same(after.innovation, before.innovation) &&
                           frame_relation::same(after.test_ratio, before.test_ratio),
                       "Magnetic reset marks each axis at the reset epoch while preserving other event fields");
    }
}

void verify_session_heading_reset(session_proof::Session value, std::uint64_t time,
                                  heading_reset_proof::Results results, unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    check_session_heading_reset(value, time, results);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
