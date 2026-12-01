// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using session_proof::Session;
using session_proof::Status;

void check_session_status(Session & owner, Status status, Status later)
{
    bool const fault = owner.m_fault;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const operation = owner.m_operation;
    auto const failure_operation = owner.m_failure_operation;
    auto const failure_status = owner.m_failure_status;
    auto const phase = owner.m_phase;
    auto const epoch = owner.m_time_us;

    bool const accepted = owner.check(status);
    bool const failed = status != Status::success;
    __ESBMC_assert(accepted == !failed && owner.m_fault == (fault || failed),
                   "Status check returns producer success and retains a latched fault");
    __ESBMC_assert(owner.m_statistics.errors == errors + static_cast<std::uint64_t>(!fault && failed) &&
                       owner.m_fault_count == faults + static_cast<std::uint64_t>(!fault && failed),
                   "Only the first failure increments error and fault counters");
    __ESBMC_assert(owner.m_failure_operation == (!fault && failed ? operation : failure_operation) &&
                       owner.m_failure_status == (!fault && failed ? status : failure_status),
                   "First failing operation/status are retained across propagated errors");
    __ESBMC_assert(owner.m_phase == phase && owner.m_time_us == epoch && owner.m_operation == operation,
                   "Status checks cannot advance the session protocol or estimator epoch");

    auto const first_errors = owner.m_statistics.errors;
    auto const first_faults = owner.m_fault_count;
    auto const first_operation = owner.m_failure_operation;
    auto const first_status = owner.m_failure_status;
    bool const latched = owner.m_fault;
    bool const later_result = owner.check(later);
    bool const new_fault = !latched && later != Status::success;
    __ESBMC_assert(later_result == (later == Status::success) && owner.m_fault == (latched || new_fault) &&
                       owner.m_statistics.errors == first_errors + new_fault &&
                       owner.m_fault_count == first_faults + new_fault &&
                       owner.m_failure_operation == (new_fault ? operation : first_operation) &&
                       owner.m_failure_status == (new_fault ? later : first_status),
                   "A second status latches only a new failure; later checks never clear or recount a fault");
    __ESBMC_assert(owner.m_phase == phase && owner.m_time_us == epoch && owner.m_operation == operation,
                   "Repeated status checks preserve the protocol and estimator epoch");
}

void check_session_timing_status(Session & owner, bool accepted)
{
    bool const fault = owner.m_fault;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const operation = owner.m_operation;
    auto const failure_operation = owner.m_failure_operation;
    auto const failure_status = owner.m_failure_status;
    auto const phase = owner.m_phase;
    auto const epoch = owner.m_time_us;

    bool const result = owner.check_timing(accepted);
    bool const first = !fault && !accepted;
    __ESBMC_assert(result == accepted && owner.m_fault == (fault || !accepted),
                   "Timing checks preserve the producer decision and latch failures");
    __ESBMC_assert(owner.m_statistics.errors == errors + static_cast<std::uint64_t>(first) &&
                       owner.m_fault_count == faults + static_cast<std::uint64_t>(first) &&
                       owner.m_failure_operation == (first ? operation : failure_operation) &&
                       owner.m_failure_status == (first ? Status::out_of_range : failure_status),
                   "A first timing fault records out-of-range once; existing fault provenance is retained");
    __ESBMC_assert(owner.m_phase == phase && owner.m_time_us == epoch && owner.m_operation == operation,
                   "Timing checks cannot consume a phase or alter the estimator clock");
}

void check_session_recent(Session const & owner, std::uint64_t sample, std::uint64_t maximum_age)
{
    auto const epoch = owner.m_time_us;
    bool const expected = sample != 0 && sample <= epoch && epoch - sample <= maximum_age;
    __ESBMC_assert(owner.recent(sample, maximum_age) == expected && owner.m_time_us == epoch,
                   "Freshness excludes zero/future epochs and includes the exact maximum age without underflow");
}

void verify_session_status(Session owner, Status status, Status later) { check_session_status(owner, status, later); }

void verify_session_timing_status(Session owner, bool accepted) { check_session_timing_status(owner, accepted); }

void verify_session_recent(Session owner, std::uint64_t sample, std::uint64_t maximum_age)
{
    check_session_recent(owner, sample, maximum_age);
}
