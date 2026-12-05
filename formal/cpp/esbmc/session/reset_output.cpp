// SPDX-License-Identifier: BSD-3-Clause

#include "reset_report_support.hpp"

namespace output_reset_caller_proof
{
using namespace session_proof;
using Vector = Session::vector3_type;
using Quaternion = Session::quaternion_type;
using Body = Session::BodyOutput;
using reset_report_proof::same_body;
using Request = Session::OutputReset;
using Output = Session::output_predictor_type;

struct Results
{
    Body before, after;
    Quaternion composed;
    Status composition;
    bool reset;
};

Session * owner;
Results const * replies;
Quaternion delta_q;
Vector delta_v, delta_p;
Request request;
bool seeded;
unsigned bodies, compositions, reset_calls, reports;

} // namespace output_reset_caller_proof

namespace formal_eskf::so3
{
template <>
Status compose_normalized<session_proof::Backend>(output_reset_caller_proof::Quaternion const & a,
                                                  output_reset_caller_proof::Quaternion const & b, double minimum,
                                                  output_reset_caller_proof::Quaternion & result)
{
    using namespace output_reset_caller_proof;
    __ESBMC_assert(compositions++ == 0 && bodies == 1 && reset_calls == 0 && reports == 0 && seeded &&
                       frame_relation::same_matrix(a.coefficients(), delta_q.coefficients()) &&
                       &b == &owner->m_output.current().q_nb &&
                       frame_relation::same(minimum, owner->m_parameters.minimum_quaternion_norm),
                   "Output reset composes the original delta on the current attitude after capturing before");
    // The parent never reads this scratch value after a failed composition.
    // Allow arbitrary writes even on failure rather than assume atomicity here.
    result = replies->composed;
    return replies->composition;
}
} // namespace formal_eskf::so3

namespace formal_eskf::runtime
{
template <> output_reset_caller_proof::Body session_proof::Session::body_output() const
{
    using namespace output_reset_caller_proof;
    __ESBMC_assert(this == owner && bodies++ == 0 && seeded && compositions == 0 && reset_calls == 0 && reports == 0,
                   "Seeded output reset captures current body output before any numerical or history reset");
    return replies->before;
}

template <>
output_reset_caller_proof::Body
session_proof::Session::body_output(vector3_type const & position, vector3_type const & velocity,
                                    quaternion_type const & attitude, vector3_type const & angular) const
{
    using namespace output_reset_caller_proof;
    __ESBMC_assert(this == owner && bodies < 2 && reset_calls == 0 && reports == 0,
                   "Body candidates are prepared before output-history reset and reporting");
    bool const before = bodies++ == 0;
    Vector expected_position, expected_velocity, expected_angular;
    Quaternion expected_attitude;
    if (before)
    {
        __ESBMC_assert(!seeded && compositions == 0, "Only an unseeded output reconstructs its pre-reset body state");
        expected_position = owner->m_state.p_n - delta_p;
        expected_velocity = owner->m_state.v_n - delta_v;
        expected_attitude = delta_q.inverse() * owner->m_state.q_nb;
    }
    else if (seeded)
    {
        expected_position = owner->m_output.current().p_n + delta_p;
        expected_velocity = owner->m_output.current().v_n + delta_v;
        expected_attitude = compositions != 0 ? replies->composed : owner->m_output.current().q_nb;
        expected_angular = owner->m_output.angular_rate_b();
    }
    else
    {
        expected_position = owner->m_state.p_n;
        expected_velocity = owner->m_state.v_n;
        expected_attitude = owner->m_state.q_nb;
    }
    __ESBMC_assert(frame_relation::same_matrix(position, expected_position) &&
                       frame_relation::same_matrix(velocity, expected_velocity) &&
                       frame_relation::same_matrix(attitude.coefficients(), expected_attitude.coefficients()) &&
                       frame_relation::same_matrix(angular, expected_angular),
                   "Body preparation uses the correct epoch, delta direction, attitude and angular rate");
    return before ? replies->before : replies->after;
}

template <>
bool output_reset_caller_proof::Output::apply_reset(quaternion_type const & q, vector3_type const & v,
                                                    vector3_type const & p)
{
    using namespace output_reset_caller_proof;
    __ESBMC_assert(this == &owner->m_output && seeded && bodies == 2 && reset_calls++ == 0 && reports == 0 &&
                       replies->before.status == Status::success && replies->after.status == Status::success &&
                       frame_relation::same_matrix(q.coefficients(), delta_q.coefficients()) &&
                       frame_relation::same_matrix(v, delta_v) && frame_relation::same_matrix(p, delta_p),
                   "Output history receives the original reset once only after both body candidates are admitted");
    // No post-state or rollback claim for this owner is made by this caller
    // property. Its complete publication/failure frame belongs to apply_reset.
    // The parent has no subsequent output-owner read before the terminal report.
    return replies->reset;
}

template <>
void session_proof::Session::record_output_reset(BodyOutput const & before, BodyOutput const & after,
                                                 OutputReset selection, bool current)
{
    using namespace output_reset_caller_proof;
    __ESBMC_assert(
        this == owner && reports++ == 0 && bodies == 2 && reset_calls == unsigned(seeded) &&
            (!seeded || replies->reset) && same_body(before, replies->before) && same_body(after, replies->after) &&
            current == seeded && selection.attitude == request.attitude && selection.velocity == request.velocity &&
            selection.horizontal_position == request.horizontal_position &&
            selection.vertical_velocity == request.vertical_velocity && selection.height_count == request.height_count,
        "Reset reporting receives both exact body candidates and the original request after successful reset");
}
} // namespace formal_eskf::runtime

void check_session_output_reset(session_proof::Session & session, output_reset_caller_proof::Quaternion rotation,
                                output_reset_caller_proof::Vector velocity, output_reset_caller_proof::Vector position,
                                output_reset_caller_proof::Request selection,
                                output_reset_caller_proof::Results results)
{
    using namespace output_reset_caller_proof;
    owner = &session;
    replies = &results;
    delta_q = rotation;
    delta_v = velocity;
    delta_p = position;
    request = selection;
    seeded = session.m_output.current().time_us != 0;
    bodies = compositions = reset_calls = reports = 0;
    auto const state = session.m_state;
    auto const covariance = session.m_covariance;
    auto const fault = session.m_fault;
    auto const faults = session.m_fault_count;
    auto const errors = session.m_statistics.errors;
    auto const failure = session.m_failure_status;
    auto const failure_operation = session.m_failure_operation;
    auto const operation = session.m_operation;
    auto const time = session.m_time_us;
    auto const covariance_time = session.m_covariance_time_us;
    bool const identity = rotation.q0() == 1. && rotation.q1() == 0. && rotation.q2() == 0. && rotation.q3() == 0.;
    bool const compose = seeded && !identity;
    Status const status = compose && results.composition != Status::success ? results.composition
                          : results.before.status != Status::success        ? results.before.status
                          : results.after.status != Status::success         ? results.after.status
                          : seeded && !results.reset                        ? Status::out_of_range
                                                                            : Status::success;
    bool const failed = status != Status::success;
    bool const prepared = !compose || results.composition == Status::success;
    bool const history =
        seeded && prepared && results.before.status == Status::success && results.after.status == Status::success;
    bool const actual = session.reset_output(rotation, velocity, position, selection);

    __ESBMC_assert(actual == !failed && bodies == 1U + unsigned(prepared) && compositions == unsigned(compose) &&
                       reset_calls == unsigned(history) && reports == unsigned(!failed),
                   "Output reset preserves first-failure precedence, identity bypass and seed-only routing");
    __ESBMC_assert(session.m_fault == (fault || failed) &&
                       session.m_fault_count == faults + unsigned(!fault && failed) &&
                       session.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       session.m_failure_status == (!fault && failed ? status : failure) &&
                       session.m_failure_operation == (!fault && failed ? operation : failure_operation),
                   "Output reset latches a new failure once and retains any earlier failure");
    __ESBMC_assert(frame_relation::same_state(session.m_state, state) &&
                       frame_relation::same_matrix(session.m_covariance, covariance) && session.m_time_us == time &&
                       session.m_covariance_time_us == covariance_time && session.m_operation == operation,
                   "Output reset preserves main state, covariance and estimator epochs before terminal reporting");
}

void verify_session_output_reset(session_proof::Session session, output_reset_caller_proof::Quaternion rotation,
                                 output_reset_caller_proof::Vector velocity, output_reset_caller_proof::Vector position,
                                 output_reset_caller_proof::Request selection,
                                 output_reset_caller_proof::Results results)
{
    check_session_output_reset(session, rotation, velocity, position, selection, results);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif
