// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "origin_frame.hpp"
#include "geographic_frame.hpp"
#include "frame_relation.hpp"
#include "origin_participants.hpp"

namespace origin_rebase_proof
{
using namespace geographic_frame_proof;
using Matrix = Session::matrix3_type;
using Vector = Session::vector3_type;
using Quaternion = Session::quaternion_type;
using Candidate = Frame::candidate_type;
using Heading = formal_eskf::runtime::MagneticHeading<Backend>;
using Tilt = formal_eskf::runtime::TiltAlignment<Backend>;
using Continuity = Session::continuity_type;
using Output = Session::output_predictor_type;

struct Replies
{
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    Session::output_predictor_type::RebaseCandidate output_scratch;
#endif
    Candidate candidate;
    Frame::transform_type reference;
    Heading heading;
    Tilt tilt;
    Continuity continuity{{}};
    std::array<Status, 4> status;
    double distance, angle;
    bool output_prepared;
    Output::Sample output_current;
};

struct Snapshot
{
    State state;
    Covariance covariance;
    Frame navigation;
    Heading heading;
    Tilt tilt;
    Continuity continuity{{}};
    Session::NavigationOrigin origin;
    Session::OriginControl control;
    std::uint64_t epoch;
};

Session * owner;
Snapshot const * prior;
Replies const * replies;
Session::FrameAdmission const * current;
unsigned stage, angle_calls;

using origin_participants_proof::same_heading;
using origin_participants_proof::same_tilt;

void unpublished()
{
    __ESBMC_assert(
        origin_participants_proof::same_origin_frame(owner->m_origin_control.datum_frame, prior->control.datum_frame) &&
            geographic_frame_proof::same(owner->m_origin_control.relative_height_ellipsoid_m,
                                         prior->control.relative_height_ellipsoid_m) &&
            frame_relation::same_matrix(owner->m_origin_control.output_axes, prior->control.output_axes) &&
            owner->m_origin_control.attempt_time_us == prior->control.attempt_time_us &&
            owner->m_origin_control.success_time_us == prior->control.success_time_us,
        "Origin transaction preserves the complete origin control until preparation succeeds");
    __ESBMC_assert(
        frame_relation::same_state(owner->m_state, prior->state) &&
            origin_participants_proof::same_covariance(owner->m_covariance, prior->covariance) &&
            origin_participants_proof::same_origin_frame(owner->m_navigation_frame.m_working,
                                                         prior->navigation.m_working) &&
            origin_participants_proof::same_origin_frame(owner->m_navigation_frame.m_reference,
                                                         prior->navigation.m_reference) &&
            frame_relation::same_matrix(owner->m_navigation_frame.m_to_reference.rotation,
                                        prior->navigation.m_to_reference.rotation) &&
            frame_relation::same_matrix(owner->m_navigation_frame.m_to_reference.translation,
                                        prior->navigation.m_to_reference.translation) &&
            owner->m_navigation_frame.m_generation == prior->navigation.m_generation &&
            same_heading(owner->m_magnetic.heading, prior->heading) &&
            same_tilt(owner->m_tilt_alignment, prior->tilt) &&
            frame_relation::same_continuity(owner->m_continuity, prior->continuity) &&
            owner->m_frame_epoch == prior->epoch && same_origin(owner->m_origin, prior->origin),
        "Origin transaction retains every main participant and fixed output reference until preparation succeeds");
}
} // namespace origin_rebase_proof

namespace formal_eskf::runtime
{
template <>
Status NavigationFrame<session_proof::Backend>::prepare(state_type const & state, covariance_type const & covariance,
                                                        double minimum, GeographicPrecision const & precision)
{
    using namespace origin_rebase_proof;
    unpublished();
    __ESBMC_assert(stage++ == 0 && this == &owner->m_navigation_frame && &state == &owner->m_state &&
                       &covariance == &owner->m_covariance && &precision == &owner->m_geographic_precision &&
                       frame_relation::same(minimum, owner->m_parameters.minimum_quaternion_norm),
                   "Origin transaction prepares owned navigation scratch from the original state and covariance");
    // Scratch is deliberately arbitrary even on failure. Live navigation data
    // remains owned by the actual commit method, checked separately in T-42.
    m_candidate = replies->candidate;
    m_next_reference = replies->reference;
    m_prepared = replies->status[0] == Status::success;
    return replies->status[0];
}

template <> double session_proof::Session::frame_angle(matrix3_type const & axes)
{
    using namespace origin_rebase_proof;
    __ESBMC_assert(stage == 1 && angle_calls++ == 0 &&
                       frame_relation::same_matrix(axes, current->frame.rotation *
                                                             linalg::transpose(replies->candidate.transform.rotation)),
                   "Origin transaction checks current geographic axes against the prepared working rotation");
    return replies->angle;
}

template <>
Status MagneticHeading<session_proof::Backend>::rebase(so3::UnitQuaternion<session_proof::Backend> const & rotation)
{
    using namespace origin_rebase_proof;
    unpublished();
    __ESBMC_assert(stage++ == 1 && angle_calls == 1 && this != &owner->m_magnetic.heading &&
                       same_heading(*this, prior->heading) &&
                       frame_relation::same_matrix(rotation.coefficients(), replies->candidate.rotation.coefficients()),
                   "Origin transaction stages complete heading history using the candidate quaternion");
    *this = replies->heading;
    return replies->status[1];
}

template <>
Status TiltAlignment<session_proof::Backend>::rebase(so3::UnitQuaternion<session_proof::Backend> const & rotation,
                                                     linalg::Matrix<session_proof::Backend, 3, 3> const & covariance)
{
    using namespace origin_rebase_proof;
    unpublished();
    __ESBMC_assert(
        stage++ == 2 && this != &owner->m_tilt_alignment && same_tilt(*this, prior->tilt) &&
            frame_relation::same_matrix(rotation.coefficients(), replies->candidate.state.q_nb.coefficients()) &&
            frame_relation::same_matrix(covariance, replies->candidate.covariance.template block<6, 6, 3, 3>()),
        "Origin transaction stages tilt from the candidate attitude-error covariance block");
    *this = replies->tilt;
    return replies->status[2];
}

template <> Status InsContinuity<session_proof::Backend>::rebase(matrix_type const & rotation, std::uint64_t epoch)
{
    using namespace origin_rebase_proof;
    unpublished();
    __ESBMC_assert(stage++ == 3 && this != &owner->m_continuity &&
                       frame_relation::same_continuity(*this, prior->continuity) &&
                       frame_relation::same_matrix(rotation, replies->candidate.transform.rotation) &&
                       epoch == prior->navigation.m_generation + 1,
                   "Origin transaction stages numerical provenance with the next navigation generation");
    *this = replies->continuity;
    return replies->status[3];
}

template <>
bool OutputPredictor<session_proof::Backend, 64>::prepare_rebase(quaternion_type const & rotation,
                                                                 vector3_type const & translation)
{
    using namespace origin_rebase_proof;
    unpublished();
    __ESBMC_assert(
        stage++ == 4 && this == &owner->m_output &&
            frame_relation::same_matrix(rotation.coefficients(), replies->candidate.rotation.coefficients()) &&
            frame_relation::same_matrix(translation, replies->candidate.transform.translation),
        "Origin transaction prepares output history only after all main staged producers succeed");
    // Output scratch/history publication is a separate producer obligation.
    // This caller neither accesses nor copies its storage. Native controls use
    // physical storage; the symbolic caller may use the rejecting storage model.
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    origin_frame_proof::prepare_output(*this, replies->output_scratch, replies->output_prepared);
#endif
    return replies->output_prepared;
}

template <> void OutputPredictor<session_proof::Backend, 64>::commit_rebase()
{
    using namespace origin_rebase_proof;
    __ESBMC_assert(stage++ == 5 && replies->output_prepared && this == &owner->m_output &&
                       frame_relation::same_state(owner->m_state, replies->candidate.state) &&
                       origin_participants_proof::same_covariance(owner->m_covariance, replies->candidate.covariance) &&
                       origin_participants_proof::same_origin_frame(owner->m_navigation_frame.m_working,
                                                                    replies->candidate.frame) &&
                       origin_participants_proof::same_origin_frame(owner->m_navigation_frame.m_reference,
                                                                    prior->navigation.m_reference) &&
                       owner->m_navigation_frame.m_generation == prior->navigation.m_generation + 1 &&
                       owner->m_frame_epoch == prior->epoch + 1 && !owner->m_navigation_frame.m_prepared,
                   "Origin transaction commits navigation then the frame epoch before output history exactly once");
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    origin_frame_proof::commit_output(*this, replies->output_current);
#else
    m_current = replies->output_current;
#endif
}
} // namespace formal_eskf::runtime

void check_session_origin_rebase(session_proof::Session & session, session_proof::Session::FrameAdmission delayed,
                                 session_proof::Session::FrameAdmission current, origin_rebase_proof::Replies outcomes)
{
    origin_frame_proof::Snapshot<origin_frame_proof::Route::rebase> retained(session);
    using namespace origin_rebase_proof;
    // The only production caller, update_origin, establishes this before
    // admission or a rebase attempt. First attachment is a separate transaction.
    __ESBMC_assume(session.m_navigation_frame.initialized());
    owner = &session;
    replies = &outcomes;
    origin_rebase_proof::current = &current;
    stage = angle_calls = 0;
    Snapshot before{
        session.m_state,          session.m_covariance, session.m_navigation_frame, session.m_magnetic.heading,
        session.m_tilt_alignment, session.m_continuity, session.m_origin,           session.m_origin_control,
        session.m_frame_epoch};
    prior = &before;
    startup_proof::Math::hypot = {outcomes.distance, 0., 0., 0., 0., 0., 0};
    bool const admitted = session.m_initialized && !session.m_fault && session.m_output.ready() &&
                          session.m_height_datum.initialized() &&
                          session.m_output.fusion_time_us() == session.m_time_us &&
                          session.m_imu_history.fusion_time_us() == session.m_time_us && delayed.within_domain &&
                          current.within_domain && delayed.datum_usable && current.datum_usable;
    bool const located = admitted && outcomes.status[0] == Status::success;
    bool const nearby = located && !(outcomes.distance > session.m_settings.origin.maximum_distance_m);
    bool const oriented = nearby && !(outcomes.angle > session.m_settings.origin.maximum_angle_rad);
    unsigned calls = unsigned(admitted);
    Status expected = admitted ? outcomes.status[0] : Status::domain_error;
    if (located)
    {
        expected = Status::domain_error;
        if (oriented)
        {
            expected = Status::success;
            for (unsigned i = 1; i < 4 && expected == Status::success; ++i)
            {
                ++calls;
                expected = outcomes.status[i];
            }
            if (expected == Status::success)
            {
                ++calls;
                expected = outcomes.output_prepared ? Status::success : Status::non_finite_result;
                calls += unsigned(outcomes.output_prepared);
            }
        }
    }
    auto const original_output_position = session.m_output.current().p_n;
    auto const actual = session.rebase_navigation(delayed, current);
    retained.check(session);
    bool const success = expected == Status::success;
    __ESBMC_assert(actual == expected && stage == calls && angle_calls == unsigned(nearby) &&
                       startup_proof::Math::hypot.calls == unsigned(located),
                   "Origin transaction preserves admission, distance-angle ordering and first producer failure");
    if (located)
    {
        auto const position =
            outcomes.candidate.transform.rotation * original_output_position + outcomes.candidate.transform.translation;
        __ESBMC_assert(frame_relation::same(startup_proof::Math::hypot.y0, position(0)) &&
                           frame_relation::same(startup_proof::Math::hypot.x0, position(1)),
                       "Origin transaction checks the complete transformed current horizontal point");
    }
    auto expected_navigation = before.navigation;
    if (admitted)
    {
        expected_navigation.m_candidate = outcomes.candidate;
        expected_navigation.m_next_reference = outcomes.reference;
        expected_navigation.m_prepared = outcomes.status[0] == Status::success;
    }
    if (success)
    {
        expected_navigation.m_working = outcomes.candidate.frame;
        expected_navigation.m_to_reference = outcomes.reference;
        expected_navigation.m_generation = before.navigation.m_generation + 1;
        expected_navigation.m_prepared = false;
    }
    __ESBMC_assert(
        origin_participants_proof::same_navigation(session.m_navigation_frame, expected_navigation) &&
            (success ? frame_relation::same_state(session.m_state, outcomes.candidate.state)
                     : frame_relation::same_state(session.m_state, before.state)) &&
            (success ? origin_participants_proof::same_covariance(session.m_covariance, outcomes.candidate.covariance)
                     : origin_participants_proof::same_covariance(session.m_covariance, before.covariance)) &&
            session.m_frame_epoch == before.epoch + unsigned(success),
        "Origin transaction publishes exactly the prepared navigation state and covariance or preserves all live data");
    if (!success)
    {
        unpublished();
    }
    __ESBMC_assert(origin_participants_proof::same_origin_frame(session.m_origin_control.datum_frame,
                                                                before.control.datum_frame) &&
                       geographic_frame_proof::same(session.m_origin_control.relative_height_ellipsoid_m,
                                                    before.control.relative_height_ellipsoid_m) &&
                       session.m_origin_control.attempt_time_us == before.control.attempt_time_us &&
                       session.m_origin_control.success_time_us == before.control.success_time_us,
                   "Origin transaction preserves datum ownership and caller-managed attempt and success clocks");
    __ESBMC_assert(
        origin_participants_proof::same_origin_frame(session.m_navigation_frame.m_reference,
                                                     before.navigation.m_reference) &&
            same_origin(session.m_origin, before.origin) &&
            (success ? same_heading(session.m_magnetic.heading, outcomes.heading)
                     : same_heading(session.m_magnetic.heading, before.heading)) &&
            (success ? same_tilt(session.m_tilt_alignment, outcomes.tilt)
                     : same_tilt(session.m_tilt_alignment, before.tilt)) &&
            (success ? frame_relation::same_continuity(session.m_continuity, outcomes.continuity)
                     : frame_relation::same_continuity(session.m_continuity, before.continuity)) &&
            frame_relation::same_matrix(session.m_origin_control.output_axes,
                                        success
                                            ? before.control.output_axes *
                                                  formal_eskf::linalg::transpose(outcomes.candidate.transform.rotation)
                                            : before.control.output_axes),
        "Origin transaction publishes staged participants together while retaining the fixed output reference");
}

void verify_session_origin_rebase(session_proof::Session session, session_proof::Session::FrameAdmission delayed,
                                  session_proof::Session::FrameAdmission current, origin_rebase_proof::Replies outcomes,
                                  unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    check_session_origin_rebase(session, delayed, current, outcomes);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
