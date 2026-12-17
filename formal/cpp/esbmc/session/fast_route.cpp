// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

namespace fast_proof
{
using namespace session_proof;
using History = Session::imu_history_type;
using Predictor = Session::output_predictor_type;
using Interval = History::interval_type;
using ImuDecision = Session::ImuAdmission;
static_assert(Layout::imu_capacity == 64);

struct Results
{
    bool admitted, bias_failure, recorded, predicted;
    Status bias_error;
    // Every post-push cursor and count fits. The owner still uses size_t.
    std::uint8_t length, count, write;
};

Session * owner;
Input const * input;
Session::ContextInput const * received;
std::uint64_t arrival;
Results result;
unsigned admissions, records, predictions;

bool newest(Interval const & interval)
{
    auto const & ring = owner->m_imu_history.m_samples;
    auto const previous = ring.m_write == 0 ? ring.m_length - 1 : ring.m_write - 1;
    return &interval == &ring.m_samples[previous];
}

bool same_event(Session::ContextInput const & left, Session::ContextInput const & right)
{
    return same_context({0, left.land, left.vehicle}, {0, right.land, right.vehicle}) &&
           left.land.in_ground_effect == right.land.in_ground_effect;
}
} // namespace fast_proof

namespace formal_eskf::runtime
{
using namespace fast_proof;

// The bias handoff and IMU push proofs own the payload. On success use
// arbitrary post-push cursors and contents. Execute latest() in the caller.
template <> bool Session::admit_imu(ImuInput const & sample, std::uint64_t now)
{
    __ESBMC_assert(this == owner && &sample == input && now == arrival && !admissions && !records && !predictions &&
                       m_operation == Operation::input && same_event(m_context, *received),
                   "Only the original IMU and receiver time reach admission before fast output");
    ++admissions;
    if (!result.admitted)
    {
        if (result.bias_failure)
        {
            m_operation = Operation::bias_reset;
            return check(result.bias_error);
        }
        return check_timing(false);
    }
    auto & history = m_imu_history;
    auto & ring = history.m_samples;
    ring.m_length = result.length;
    ring.m_count = result.count;
    ring.m_write = result.write;
    __ESBMC_assume(ring.m_length > 0 && ring.m_length <= Layout::imu_capacity && ring.m_write < ring.m_length &&
                   ring.m_count > 0 && ring.m_count <= ring.m_length);
    history.m_fault = History::Fault::none;
    __ESBMC_assert(history.latest() != nullptr, "A successful real push supplies a non-null interval");
    return true;
}

template <>
bool Observations::record_imu(Interval const & interval, LandState const & land, VehicleState const & vehicle)
{
    __ESBMC_assert(this == &owner->m_observations && admissions == 1 && result.admitted && !records && !predictions &&
                       newest(interval) && &land == &received->land && &vehicle == &received->vehicle &&
                       owner->m_imu_admission == ImuDecision::accepted && owner->m_operation == Operation::input,
                   "Record the newest interval and both original contexts before prediction");
    ++records;
    return result.recorded;
}

template <> bool Predictor::predict(Interval const & interval, ImuAggregate<Backend> const * endpoint)
{
    __ESBMC_assert(this == &owner->m_output && records == 1 && result.recorded && !predictions && newest(interval) &&
                       endpoint == nullptr && owner->m_operation == Operation::output_prediction,
                   "Direct prediction consumes the same newest slot without an aggregate");
    ++predictions;
    return result.predicted;
}
} // namespace formal_eskf::runtime

namespace fast_proof
{
void check_route(Session & session, Input const & sample, std::uint64_t now, Session::ContextInput const & context,
                 Results response)
{
    session.m_initialized = true;
    __ESBMC_assume(!response.bias_failure || response.bias_error != Status::success);
    owner = &session;
    received = &context;
    input = &sample;
    arrival = now;
    result = response;
    admissions = records = predictions = 0;
    auto const prior = session.m_context;
    auto const phase = session.m_phase;
    auto const failed = session.m_fault;
    auto const faults = session.m_fault_count;
    auto const errors = session.m_statistics.errors;
    auto const operation = session.m_failure_operation;
    auto const status = session.m_failure_status;
    auto const attempts = session.m_output_prediction_attempts;
    auto const received_count = session.m_imu_admissions;
    auto const rejected = session.m_imu_rejections;
    bool const ready = !failed && session.m_configured && phase == Session::Phase::idle;
    bool const pushed = ready && response.admitted;
    bool const predict = pushed && response.recorded;
    bool const bias = ready && !pushed && response.bias_failure;
    bool const fault = !failed && !(predict && response.predicted);
    auto const last = predict ? Operation::output_prediction : bias ? Operation::bias_reset : Operation::input;
    auto const reason = bias ? response.bias_error : Status::out_of_range;
    auto const decision = !ready   ? ImuDecision::session_fault
                          : pushed ? ImuDecision::accepted
                                   : ImuDecision::owner_rejected;

    session.process_imu(sample, now, context);
    __ESBMC_assert(admissions == unsigned(ready) && records == unsigned(pushed) && predictions == unsigned(predict),
                   "A rejection stops at its first failed owner without replaying earlier events");
    __ESBMC_assert(session.m_imu_raw_time_us == sample.time_us && session.m_imu_arrival_time_us == now &&
                       same_source(session.m_diagnostic_imu_source, sample.source) &&
                       session.m_imu_admission == decision && session.m_imu_admissions == received_count + 1 &&
                       session.m_imu_rejections == rejected + !pushed &&
                       session.m_output_prediction_attempts == attempts + predict,
                   "Reception and output counters distinguish admission from downstream failures");
    __ESBMC_assert(session.m_operation == last && session.m_initialized && session.m_phase == phase &&
                       same_event(session.m_context, ready ? context : prior),
                   "Commit input context only after entering the idle initialized path");
    __ESBMC_assert(session.m_fault == (failed || fault) && session.m_fault_count == faults + fault &&
                       session.m_statistics.errors == errors + fault &&
                       session.m_failure_operation == (fault ? last : operation) &&
                       session.m_failure_status == (fault ? reason : status),
                   "Only the first failure latches its own operation and status");
    owner = nullptr;
    input = nullptr;
    received = nullptr;
}
} // namespace fast_proof

void verify_session_fast_route(session_proof::Session session, session_proof::Input sample, std::uint64_t now,
                               session_proof::Session::ContextInput context, fast_proof::Results response)
{
    fast_proof::check_route(session, sample, now, context, response);
}
