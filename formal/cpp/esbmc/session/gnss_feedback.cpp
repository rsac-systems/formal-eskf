// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "frame_relation.hpp"
#include "../gnss_lifecycle_support.hpp"

namespace gnss_feedback_proof
{
using namespace session_proof;
using Group = Session::gnss_lifecycle_type::Group;
using Decision = formal_eskf::runtime::FusionDecision;

struct Results
{
    State limited;
    Status limit_status;
};

Session * caller;
Results const * supplied;
unsigned limits;
} // namespace gnss_feedback_proof

namespace formal_eskf::runtime
{
template <> Status limit_bias<session_proof::Backend>(session_proof::State & state, BiasLimits<double> bounds)
{
    using namespace gnss_feedback_proof;
    __ESBMC_assert(limits++ == 0 && &state == &caller->m_state &&
                       frame_relation::same(bounds.accelerometer, caller->m_settings.bias_limits.accelerometer) &&
                       frame_relation::same(bounds.gyroscope, caller->m_settings.bias_limits.gyroscope),
                   "GNSS feedback limits the live bias with its configured bounds at most once");
    state = supplied->limited;
    return supplied->limit_status;
}
} // namespace formal_eskf::runtime

namespace gnss_feedback_proof
{
void check(Session & owner, Group group, Decision decision, Status numerical, Results const & results)
{
    caller = &owner;
    supplied = &results;
    limits = 0;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto lifecycle = owner.m_gnss.lifecycle;
    auto const feedback =
        gnss_lifecycle_proof::fusion_oracle(lifecycle, group, owner.m_gnss.sample.time_us, decision, {});
    bool const limit = feedback == Status::success && numerical == Status::success && decision == Decision::fused;
    Status const status = feedback != Status::success    ? feedback
                          : numerical != Status::success ? numerical
                          : limit                        ? results.limit_status
                                                         : Status::success;
    bool const failed = status != Status::success;
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const previous_failure = owner.m_failure_status;
    auto const operation = owner.m_operation;
    auto const failed_operation = owner.m_failure_operation;
    auto const rejected_position = owner.m_gnss.position_rejected;
    auto const rejected_velocity = owner.m_gnss.velocity_rejected;
    auto const rejections = owner.m_statistics.rejections;
    auto const corrections = owner.m_gnss.corrections;
    auto const sample_time = owner.m_gnss.sample.time_us;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed = owner.m_completed_fusion_us;

    bool const accepted = owner.record_gps_fusion(group, decision, numerical);
    __ESBMC_assert(accepted == !failed && limits == unsigned(limit) &&
                       gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, lifecycle),
                   "GNSS feedback consumes actual lifecycle authority before numerical status and bias limiting");
    __ESBMC_assert(owner.m_gnss.velocity_rejected ==
                           (group == Group::velocity ? decision == Decision::rejected : rejected_velocity) &&
                       owner.m_gnss.position_rejected ==
                           (group != Group::velocity ? decision == Decision::rejected : rejected_position) &&
                       owner.m_statistics.rejections ==
                           rejections + unsigned(!failed && decision == Decision::rejected) &&
                       owner.m_gnss.corrections == corrections + unsigned(!failed && decision == Decision::fused),
                   "GNSS feedback counts only completed outcomes while retaining the current rejection decision");
    __ESBMC_assert(owner.m_fault == (fault || failed) && owner.m_fault_count == faults + unsigned(!fault && failed) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       owner.m_failure_status == (!fault && failed ? status : previous_failure) &&
                       owner.m_failure_operation == (!fault && failed ? operation : failed_operation),
                   "GNSS feedback preserves first-failure precedence across lifecycle, numerical and limit failures");
    __ESBMC_assert(limit ? frame_relation::same_state(owner.m_state, results.limited)
                         : frame_relation::same_state(owner.m_state, state),
                   "GNSS feedback retains the complete limiter result including failure-side writes");
    __ESBMC_assert(frame_relation::same_matrix(owner.m_covariance, covariance),
                   "GNSS feedback preserves every covariance coefficient");
    __ESBMC_assert(owner.m_time_us == time && owner.m_covariance_time_us == covariance_time &&
                       owner.m_completed_fusion_us == completed && owner.m_gnss.sample.time_us == sample_time &&
                       owner.m_operation == operation,
                   "GNSS feedback preserves prediction, completion and selected-sample epochs");
}
} // namespace gnss_feedback_proof

void verify_session_gnss_feedback(session_proof::Session owner, gnss_feedback_proof::Group group,
                                  gnss_feedback_proof::Decision decision, session_proof::Status numerical,
                                  gnss_feedback_proof::Results results)
{
    gnss_feedback_proof::check(owner, group, decision, numerical, results);
}
