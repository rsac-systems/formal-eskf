// SPDX-License-Identifier: BSD-3-Clause

#include "origin_frame.hpp"
#include "support.hpp"
#include "frame_relation.hpp"
#include "origin_participants.hpp"

namespace origin_selection_proof
{
using namespace session_proof;
using Admission = Session::FrameAdmission;
using Geographic = Session::GeographicFrame;
using Matrix = Session::matrix3_type;
using Vector = Session::vector3_type;
using Quaternion = Session::quaternion_type;

struct Replies
{
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    Session::output_predictor_type::RebaseCandidate output_scratch;
    Session::output_predictor_type::Sample output_current;
#endif
    Admission delayed, current;
    Geographic body;
    Vector lever_arm;
    Matrix rebased_axes;
    Status rebase;
};

Session * owner;
Replies const * replies;
unsigned frame_calls, rotation_calls, body_calls, rebase_calls;

bool same(Admission const & a, Admission const & b)
{
    return a.within_domain == b.within_domain && a.within_frame == b.within_frame && a.request == b.request &&
           a.datum_usable == b.datum_usable && a.frame.status == b.frame.status &&
           frame_relation::same_matrix(a.frame.ecef, b.frame.ecef) &&
           frame_relation::same_matrix(a.frame.rotation, b.frame.rotation) &&
           frame_relation::same(a.frame.point.latitude_deg, b.frame.point.latitude_deg) &&
           frame_relation::same(a.frame.point.longitude_deg, b.frame.point.longitude_deg) &&
           frame_relation::same(a.frame.point.height_ellipsoid_m, b.frame.point.height_ellipsoid_m);
}
} // namespace origin_selection_proof

namespace formal_eskf::so3
{
template <>
origin_selection_proof::Vector rotate<session_proof::Backend>(origin_selection_proof::Quaternion const & rotation,
                                                              origin_selection_proof::Vector const & offset)
{
    using namespace origin_selection_proof;
    __ESBMC_assert(rotation_calls++ == 0 && frame_calls == 2 && body_calls == 0 &&
                       &rotation == &owner->m_output.current().q_nb && &offset == &owner->m_sensor_positions.imu_b,
                   "Origin selection uses current output attitude and the physical IMU lever arm");
    return replies->lever_arm;
}
} // namespace formal_eskf::so3

namespace formal_eskf::runtime
{
template <>
session_proof::Session::FrameAdmission session_proof::Session::frame_admission(vector3_type const & position,
                                                                               vector3_type const & velocity,
                                                                               std::uint64_t time) const
{
    using namespace origin_selection_proof;
    __ESBMC_assert(this == owner && frame_calls < 2 && rotation_calls == 0 && body_calls == 0 && rebase_calls == 0 &&
                       time == owner->m_output.current().time_us,
                   "Origin selection evaluates both estimates at the current publication epoch before mutation");
    bool const current = frame_calls++ == 1;
    __ESBMC_assert(&position == (current ? &m_output.current().p_n : &m_state.p_n) &&
                       &velocity == (current ? &m_output.current().v_n : &m_state.v_n),
                   "Origin selection validates delayed state before current output with original references");
    return current ? replies->current : replies->delayed;
}

template <>
session_proof::Session::GeographicFrame session_proof::Session::geographic_frame(vector3_type const & position) const
{
    using namespace origin_selection_proof;
    __ESBMC_assert(this == owner && body_calls++ == 0 && rotation_calls == 1 && rebase_calls == 0 &&
                       frame_relation::same_matrix(position, m_output.current().p_n - replies->lever_arm),
                   "Origin axis refresh evaluates the current body point after removing the rotated IMU offset");
    return replies->body;
}

template <>
Status session_proof::Session::rebase_navigation(FrameAdmission const & delayed, FrameAdmission const & current)
{
    using namespace origin_selection_proof;
    __ESBMC_assert(this == owner && rebase_calls++ == 0 && frame_calls == 2 && same(delayed, replies->delayed) &&
                       same(current, replies->current) && m_origin_control.attempt_time_us == m_time_us,
                   "Origin selection records the attempt before passing both unchanged admission results");
    bool const refresh = replies->current.within_domain && replies->current.within_frame;
    __ESBMC_assert(body_calls == unsigned(refresh) && rotation_calls == unsigned(refresh),
                   "Origin selection completes the independent output-axis refresh before the rebase attempt");
    // This caller subsequently reads only the status. Other transaction fields
    // are the coordinated rebase producer's obligation, not a claimed rollback.
    if (replies->rebase == Status::success)
    {
        m_origin_control.output_axes = replies->rebased_axes;
    }
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    // A failed coordinated producer may stop before preparation, retaining old
    // scratch, or during preparation. Both are admitted by arbitrary scratch.
    origin_frame_proof::prepare_output(m_output, replies->output_scratch,
                                       replies->rebase == Status::success || replies->output_scratch.prepared);
    if (replies->rebase == Status::success)
    {
        origin_frame_proof::commit_output(m_output, replies->output_current);
    }
#endif
    return replies->rebase;
}
} // namespace formal_eskf::runtime

void check_session_origin_selection(session_proof::Session & session, origin_selection_proof::Replies outcomes)
{
    origin_frame_proof::Snapshot<origin_frame_proof::Route::selection> retained(session);
    using namespace origin_selection_proof;
    owner = &session;
    replies = &outcomes;
    frame_calls = rotation_calls = body_calls = rebase_calls = 0;
    auto const before = session.m_origin_control;
    auto const rejections = session.m_statistics.rejections;
    auto const epoch = session.m_time_us;
    auto const covariance_epoch = session.m_covariance_time_us;
    bool const attached = session.m_navigation_frame.initialized();
    bool const refresh = attached && outcomes.current.within_domain && outcomes.current.within_frame;
    auto elapsed = [epoch](std::uint64_t prior, std::uint64_t interval)
    {
        if (prior == 0)
        {
            return true;
        }
        if (prior > epoch)
        {
            return false;
        }
        return epoch - prior >= interval;
    };
    bool const attempt = attached && outcomes.delayed.request && outcomes.delayed.within_domain &&
                         outcomes.current.within_domain && outcomes.delayed.datum_usable &&
                         outcomes.current.datum_usable &&
                         elapsed(before.success_time_us, session.m_settings.origin.minimum_interval_us) &&
                         elapsed(before.attempt_time_us, session.m_settings.origin.retry_interval_us);
    bool const success = attempt && outcomes.rebase == Status::success;
    Matrix axes = before.output_axes;
    if (refresh && outcomes.body.status == Status::success)
    {
        axes = outcomes.body.rotation;
    }
    if (success)
    {
        axes = outcomes.rebased_axes;
    }

    session.update_origin();
    retained.check(session);
    __ESBMC_assert(
        origin_participants_proof::same_origin_frame(session.m_origin_control.datum_frame, before.datum_frame) &&
            geographic_frame_proof::same(session.m_origin_control.relative_height_ellipsoid_m,
                                         before.relative_height_ellipsoid_m),
        "Origin selection preserves the height datum frame and relative-height anchor");

    __ESBMC_assert(frame_calls == 2U * unsigned(attached) && rotation_calls == unsigned(refresh) &&
                       body_calls == unsigned(refresh) && rebase_calls == unsigned(attempt),
                   "Origin selection keeps current-axis refresh independent of migration request and retry admission");
    __ESBMC_assert(session.m_origin_control.attempt_time_us == (attempt ? epoch : before.attempt_time_us) &&
                       session.m_origin_control.success_time_us == (success ? epoch : before.success_time_us) &&
                       session.m_statistics.rejections == rejections + unsigned(attempt && !success),
                   "Origin selection distinguishes attempt, successful migration and rejected transaction clocks");
    __ESBMC_assert(frame_relation::same_matrix(session.m_origin_control.output_axes, axes) &&
                       session.m_time_us == epoch && session.m_covariance_time_us == covariance_epoch,
                   "Origin selection retains explicit axis refresh and does not advance estimator epochs");
}

void verify_session_origin_selection(session_proof::Session session, origin_selection_proof::Replies outcomes,
                                     unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    check_session_origin_selection(session, outcomes);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
