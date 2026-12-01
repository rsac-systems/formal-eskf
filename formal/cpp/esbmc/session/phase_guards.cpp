// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using session_proof::Session;
using session_proof::Status;

namespace formal_eskf::runtime
{
// These calls are forbidden under this proof's invalid-phase/fault premise.
// Assertions check unreachability; no successful numerical producer is modeled.
template <> Session::imu_history_type::interval_type const * Session::imu_history_type::delayed() const
{
    __ESBMC_assert(false, "Rejected fusion begin cannot inquire delayed IMU history");
    return nullptr;
}

template <> void Session::predict_and_fuse(imu_history_type::interval_type const &)
{
    __ESBMC_assert(false, "Rejected fusion begin cannot enter numerical prediction");
}

template <> void Session::complete_magnetic(std::optional<magnetic_model_type::sample_type> const &)
{
    __ESBMC_assert(false, "Rejected fusion completion cannot enter magnetic processing");
}

template <>
Status Session::zero_velocity_type::update(Sample const &, state_type &, covariance_type &, value_type,
                                           configuration::Ins::BiasUpdate const &)
{
    __ESBMC_assert(false, "Rejected fusion completion cannot enter stationary correction");
    return Status::out_of_range;
}

template <> bool Session::maintain_continuity()
{
    __ESBMC_assert(false, "Rejected fusion completion cannot enter continuity correction");
    return false;
}

template <> bool Session::output_predictor_type::correct(std::uint64_t, state_type const &)
{
    __ESBMC_assert(false, "Rejected fusion completion cannot enter output feedback");
    return false;
}

template <> bool Session::imu_history_type::complete(std::uint64_t)
{
    __ESBMC_assert(false, "Rejected fusion completion cannot acknowledge IMU history");
    return false;
}

template <> bool Session::attach_navigation()
{
    __ESBMC_assert(false, "Rejected fusion completion cannot attach navigation");
    return false;
}

template <> void Session::update_origin()
{
    __ESBMC_assert(false, "Rejected fusion completion cannot change navigation origin");
}
} // namespace formal_eskf::runtime

void check_session_phase_guard(Session & owner, bool completion, unsigned cell)
{
    __ESBMC_assume(cell < 225);
    bool const fault = owner.m_fault;
    auto const phase = owner.m_phase;
    bool const invalid = completion
                             ? phase != Session::Phase::magnetic_model && phase != Session::Phase::fusion_completion
                             : phase != Session::Phase::idle;
    __ESBMC_assume(fault || invalid);

    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const epoch = owner.m_time_us;
    auto const completed = owner.m_completed_fusion_us;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const failed_operation = owner.m_failure_operation;
    auto const failed_status = owner.m_failure_status;
    auto const request = owner.m_model_request;

    if (completion)
    {
        __ESBMC_assert(!owner.complete_fusion({}), "Rejected fusion completion returns failure");
    }
    else
    {
        owner.begin_fusion();
    }

    __ESBMC_assert(
        owner.m_fault && owner.m_statistics.errors == errors + !fault && owner.m_fault_count == faults + !fault &&
            owner.m_failure_operation == (fault ? failed_operation : session_proof::Operation::fusion_sequence) &&
            owner.m_failure_status == (fault ? failed_status : Status::out_of_range),
        "Invalid fusion phase latches the first protocol error without recounting an existing fault");
    __ESBMC_assert(owner.m_operation == session_proof::Operation::fusion_sequence && owner.m_phase == phase &&
                       owner.m_time_us == epoch && owner.m_completed_fusion_us == completed,
                   "Rejected fusion phases retain phase and completed/estimator epochs");
    session_proof::Scalar actual[225], previous[225];
    covariance_oracle::flatten(owner.m_covariance, actual);
    covariance_oracle::flatten(covariance, previous);
    __ESBMC_assert(startup_proof::same_state(owner.m_state, state) && session_proof::same(actual[cell], previous[cell]),
                   "Rejected fusion phases preserve every main state and covariance coefficient");
    __ESBMC_assert(owner.m_model_request.required == request.required &&
                       session_proof::same(owner.m_model_request.latitude_deg, request.latitude_deg) &&
                       session_proof::same(owner.m_model_request.longitude_deg, request.longitude_deg) &&
                       session_proof::same(owner.m_model_request.origin_latitude_deg, request.origin_latitude_deg) &&
                       session_proof::same(owner.m_model_request.origin_longitude_deg, request.origin_longitude_deg),
                   "Rejected fusion phases do not consume the pending magnetic model request");
}

void verify_session_phase_guard(Session owner, bool completion, unsigned cell)
{
    check_session_phase_guard(owner, completion, cell);
}
