// SPDX-License-Identifier: BSD-3-Clause

#include "reset_report_support.hpp"

namespace velocity_limit_proof
{
using namespace session_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Quaternion = Session::quaternion_type;
using Body = Session::BodyOutput;
using Continuity = Session::continuity_type;
using Output = Session::output_predictor_type;
using reset_report_proof::same_body;

struct Results
{
    Continuity continuity{{}};
    Status preparation;
    Body before, after;
    bool reset;
};

Session * owner;
Results const * replies;
State prior;
Continuity continuity_before{{}};
Matrix basis;
Vector velocity;
std::array<bool, 3> limited;
unsigned preparations, bodies, reset_calls, reports;

void unchanged_main()
{
    __ESBMC_assert(frame_relation::same_state(owner->m_state, prior) &&
                       frame_relation::same_continuity(owner->m_continuity, continuity_before),
                   "Velocity limiting publishes neither main velocity nor continuity before history success");
}
} // namespace velocity_limit_proof

namespace formal_eskf::runtime
{
template <>
Status velocity_limit_proof::Continuity::limited_velocity(matrix_type const & input, std::array<bool, 3> const & axes)
{
    using namespace velocity_limit_proof;
    __ESBMC_assert(this != &owner->m_continuity && preparations++ == 0 && bodies == 0 && reset_calls == 0 &&
                       reports == 0 && frame_relation::same_continuity(*this, continuity_before) &&
                       frame_relation::same_matrix(input, basis) && axes[0] == limited[0] && axes[1] == limited[1] &&
                       axes[2] == limited[2],
                   "Velocity limiting prepares a distinct complete continuity copy with the original basis and axes");
    unchanged_main();
    // Even failed preparation may overwrite its scratch owner. The caller must
    // not publish it until every required downstream operation succeeds.
    *this = replies->continuity;
    return replies->preparation;
}

template <> velocity_limit_proof::Body session_proof::Session::body_output() const
{
    using namespace velocity_limit_proof;
    __ESBMC_assert(this == owner && preparations == 1 && replies->preparation == Status::success && bodies++ == 0 &&
                       reset_calls == 0 && reports == 0,
                   "Velocity limiting captures body output only after successful continuity preparation");
    unchanged_main();
    return replies->before;
}

template <>
velocity_limit_proof::Body
session_proof::Session::body_output(vector3_type const & position, vector3_type const & candidate_velocity,
                                    quaternion_type const & attitude, vector3_type const & angular) const
{
    using namespace velocity_limit_proof;
    auto const delta = velocity - prior.v_n;
    __ESBMC_assert(this == owner && preparations == 1 && bodies++ == 1 && reset_calls == 0 && reports == 0 &&
                       &position == &owner->m_output.current().p_n && &attitude == &owner->m_output.current().q_nb &&
                       frame_relation::same_matrix(candidate_velocity, owner->m_output.current().v_n + delta) &&
                       frame_relation::same_matrix(angular, owner->m_output.angular_rate_b()),
                   "Velocity limiting prepares current output with the main-state velocity delta and retained pose");
    unchanged_main();
    return replies->after;
}

template <>
bool velocity_limit_proof::Output::apply_reset(quaternion_type const & rotation, vector3_type const & delta,
                                               vector3_type const & position)
{
    using namespace velocity_limit_proof;
    __ESBMC_assert(
        this == &owner->m_output && preparations == 1 && bodies == 2 && reset_calls++ == 0 && reports == 0 &&
            replies->before.status == Status::success && replies->after.status == Status::success &&
            frame_relation::same_matrix(rotation.coefficients(), Quaternion{}.coefficients()) &&
            frame_relation::same_matrix(position, Vector{}) && frame_relation::same_matrix(delta, velocity - prior.v_n),
        "Velocity limiting reset_calls output history once after both body admissions with translation-only delta");
    unchanged_main();
    // History transaction state/failure frames are the apply_reset producer's
    // obligation. This caller reads no output state after the summarized call.
    return replies->reset;
}

template <>
void session_proof::Session::record_output_reset(BodyOutput const & before, BodyOutput const & after,
                                                 OutputReset request, bool current)
{
    using namespace velocity_limit_proof;
    State expected = prior;
    expected.v_n = velocity;
    __ESBMC_assert(this == owner && reports++ == 0 && bodies == 2 && reset_calls == 1 && replies->reset &&
                       frame_relation::same_state(m_state, expected) &&
                       frame_relation::same_continuity(m_continuity, replies->continuity) &&
                       same_body(before, replies->before) && same_body(after, replies->after) && current &&
                       !request.attitude && !request.horizontal_position && request.height_count == 0 &&
                       request.velocity == (limited[0] || limited[1]) && request.vertical_velocity == limited[2],
                   "Velocity-limit reporting follows both main commits with exact horizontal and vertical requests");
}
} // namespace formal_eskf::runtime

void check_session_limit_velocity(session_proof::Session & session, velocity_limit_proof::Matrix basis,
                                  velocity_limit_proof::Vector velocity, std::array<bool, 3> limited,
                                  velocity_limit_proof::Results results)
{
    using namespace velocity_limit_proof;
    owner = &session;
    replies = &results;
    velocity_limit_proof::basis = basis;
    velocity_limit_proof::velocity = velocity;
    velocity_limit_proof::limited = limited;
    prior = session.m_state;
    continuity_before = session.m_continuity;
    preparations = bodies = reset_calls = reports = 0;
    auto const covariance = session.m_covariance;
    auto const fault = session.m_fault;
    auto const faults = session.m_fault_count;
    auto const errors = session.m_statistics.errors;
    auto const failure = session.m_failure_status;
    auto const failure_operation = session.m_failure_operation;
    auto const operation = session.m_operation;
    auto const time = session.m_time_us;
    auto const covariance_time = session.m_covariance_time_us;
    Status const status = results.preparation != Status::success     ? results.preparation
                          : results.before.status != Status::success ? results.before.status
                          : results.after.status != Status::success  ? results.after.status
                          : !results.reset                           ? Status::out_of_range
                                                                     : Status::success;
    bool const success = status == Status::success;
    bool const prepared = results.preparation == Status::success;
    bool const history =
        prepared && results.before.status == Status::success && results.after.status == Status::success;

    bool const actual = session.limit_velocity(basis, velocity, limited);

    __ESBMC_assert(actual == success && preparations == 1 && bodies == 2U * unsigned(prepared) &&
                       reset_calls == unsigned(history) && reports == unsigned(success),
                   "Velocity limiting retains first-failure order and commits only after output reset success");
    State expected = prior;
    if (success)
    {
        expected.v_n = velocity;
    }
    __ESBMC_assert(
        frame_relation::same_state(session.m_state, expected) &&
            frame_relation::same_continuity(session.m_continuity, success ? results.continuity : continuity_before) &&
            frame_relation::same_matrix(session.m_covariance, covariance) && session.m_time_us == time &&
            session.m_covariance_time_us == covariance_time && session.m_operation == operation,
        "Velocity limiting preserves unrelated estimates and epochs and quarantines failed staged continuity");
    __ESBMC_assert(session.m_fault == (fault || !success) &&
                       session.m_fault_count == faults + unsigned(!fault && !success) &&
                       session.m_statistics.errors == errors + unsigned(!fault && !success) &&
                       session.m_failure_status == (!fault && !success ? status : failure) &&
                       session.m_failure_operation == (!fault && !success ? operation : failure_operation),
                   "Velocity limiting latches a new failure once and retains the original failure provenance");
}

void verify_session_limit_velocity(session_proof::Session session, velocity_limit_proof::Matrix basis,
                                   velocity_limit_proof::Vector velocity, std::array<bool, 3> limited,
                                   velocity_limit_proof::Results results)
{
    check_session_limit_velocity(session, basis, velocity, limited, results);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
