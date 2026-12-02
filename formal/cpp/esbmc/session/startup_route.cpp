// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "startup_frame.hpp"
#endif
#include "support.hpp"
#include "admission_contract.hpp"

namespace
{
using session_proof::Backend;
using session_proof::Context;
using session_proof::Covariance;
using session_proof::Input;
using session_proof::Layout;
using session_proof::Operation;
using session_proof::same;
using session_proof::same_context;
using session_proof::same_input;
using session_proof::same_source;
using session_proof::Scalar;
using session_proof::Session;
using session_proof::State;
using session_proof::Status;
Session * expected_owner;
Input expected_input;
startup_proof::Imu expected_rates;
State produced_state, previous_state;
Covariance produced_covariance, previous_covariance;
Context expected_context;
std::uint64_t expected_arrival, previous_seed_time, previous_covariance_time;
unsigned rate_calls, updates, builds, handoffs, checked_coefficient;
bool ready_result, source_changed;
Status build_status;

void unpublished()
{
    Scalar cells[225], previous[225];
    covariance_oracle::flatten(expected_owner->m_covariance, cells);
    covariance_oracle::flatten(previous_covariance, previous);
    __ESBMC_assert(same(cells[checked_coefficient], previous[checked_coefficient]),
                   "Ordinary startup publishes no covariance before the seed transaction");
    __ESBMC_assert(!expected_owner->m_initialized && expected_owner->m_seed_time_us == previous_seed_time &&
                       expected_owner->m_covariance_time_us == previous_covariance_time,
                   "Ordinary startup publishes no readiness or seed epoch before the seed transaction");
    auto const & state = expected_owner->m_state;
    for (unsigned axis = 0; axis < 4; ++axis)
    {
        __ESBMC_assert(same(state.q_nb.coefficients()(axis), previous_state.q_nb.coefficients()(axis)),
                       "Ordinary startup publishes no attitude coefficient before the seed transaction");
    }
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(
            same(state.p_n(axis), previous_state.p_n(axis)) && same(state.v_n(axis), previous_state.v_n(axis)) &&
                same(state.b_a(axis), previous_state.b_a(axis)) && same(state.b_g(axis), previous_state.b_g(axis)),
            "Ordinary startup publishes no translational or bias coefficient before the seed transaction");
    }
}
} // namespace

namespace formal_eskf::runtime
{
// Exact-type producer: input_rates.cpp. Arbitrary IEEE returns overapproximate
// all numerical outcomes; the caller must validate and forward the same six
// coefficients. No finiteness or successful collection is assumed.
template <> startup_proof::Imu ImuInput<session_proof::Backend>::mean_rates() const
{
    __ESBMC_assert(rate_calls++ == 0 && same_input(*this, expected_input),
                   "The pre-seed mean-rate call consumes the complete admitted IMU once");
    return expected_rates;
}

// The cold-start premise must make the running-session branch unreachable.
// Assert this boundary instead of expanding its unrelated prediction graph.
// This is an assertion, not an assumption or an admitted producer result.
template <> bool Session::admit_imu(Input const &, std::uint64_t)
{
    __ESBMC_assert(false, "An uninitialized startup event cannot enter running-session IMU admission");
    return false;
}

// These two component contracts are qualified by the startup suite. Their
// result domains deliberately include every failure; internal filter fields
// are outside this route proof's postconditions.
template <> bool startup_proof::Startup::update(imu_type const & input, value_type angular, value_type force)
{
    __ESBMC_assert(this == &expected_owner->m_startup && updates++ == 0 && builds == 0 && handoffs == 0 &&
                       startup_proof::same_imu(input, expected_rates) &&
                       same(angular, Scalar(expected_input.angular_period_us) * Scalar(1e-6)) &&
                       same(force, Scalar(expected_input.acceleration_period_us) * Scalar(1e-6)),
                   "Ordinary startup forwards both independent periods and all six admitted mean-rate coefficients");
    __ESBMC_assert(same_source(expected_owner->m_filtered_imu_source, expected_input.source) &&
                       same_context(expected_owner->m_imu_context, expected_context),
                   "Startup collection binds the complete source identity and qualified common-epoch context");
    if (source_changed)
    {
        __ESBMC_assert(!m_collected && !m_ready, "A changed startup source discards prior collection and readiness");
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            __ESBMC_assert(same(m_filtered.specific_force_b(axis), Scalar{0}) &&
                               same(m_filtered.angular_rate_b(axis), Scalar{0}),
                           "A changed startup source discards every prior filter coefficient");
        }
    }
    unpublished();
    return ready_result;
}

template <> Status startup_proof::Startup::seed(state_type & state, covariance_type & covariance) const
{
    __ESBMC_assert(this == &expected_owner->m_startup && updates == 1 && ready_result && builds++ == 0 &&
                       handoffs == 0 && expected_owner->m_operation == Operation::initialization,
                   "Only a ready collection attempts one numerical seed under initialization provenance");
    unpublished();
    if (build_status == Status::success)
    {
        state = produced_state;
        covariance = produced_covariance;
    }
    return build_status;
}

template <>
bool Session::seed(state_type const & state, covariance_type const & covariance, Input const & input,
                   std::uint64_t arrival, height_type const * height)
{
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
    startup_history_proof::before_participant();
#endif
    Scalar actual[225], expected[225];
    covariance_oracle::flatten(covariance, actual);
    covariance_oracle::flatten(produced_covariance, expected);
    __ESBMC_assert(this == expected_owner && updates == 1 && builds == 1 && handoffs++ == 0 &&
                       build_status == Status::success && startup_proof::same_state(state, produced_state) &&
                       same(actual[checked_coefficient], expected[checked_coefficient]) &&
                       same_input(input, expected_input) && arrival == expected_arrival && height == nullptr,
                   "Ordinary startup hands the exact complete numerical seed and IMU to the common transaction");
    __ESBMC_assert(!m_fault && m_time_us == input.time_us && same_context(m_imu_context, expected_context),
                   "Ordinary startup establishes the transaction's healthy common-epoch premises");
    auto const & ring = m_observations.m_context;
    __ESBMC_assert(ring.m_length == Layout::context_capacity && ring.m_count == 0 && ring.m_oldest == 0 &&
                       ring.m_write == 0,
                   "Startup handoff retains the fresh context-history invariant required by its transaction");
    unpublished();
    // This is a terminal handoff: process_imu discards the result and immediately
    // returns. No post-handoff owner frame is claimed here. The separate seed
    // transaction proof owns all child writes, publication and failure effects.
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
    startup_history_proof::after_participant();
#endif
    return false;
}
} // namespace formal_eskf::runtime

void check_session_startup_route(Session & owner, Input input, std::uint64_t arrival, Session::ContextInput context,
                                 startup_proof::Imu rates, bool ready, Status status, State candidate,
                                 Covariance covariance, unsigned cell)
{
    __ESBMC_assume(!owner.m_initialized && cell < 225);
    // Repeat the already required value so symex prunes the running-session
    // branch before expanding its numerical calls. This does not narrow inputs.
    owner.m_initialized = false;
    // Established by cold construction/configuration, not a general owner state.
    auto const & ring = owner.m_observations.m_context;
    __ESBMC_assume(ring.m_length == Layout::context_capacity && ring.m_count == 0 && ring.m_oldest == 0 &&
                   ring.m_write == 0);
    expected_owner = &owner;
    expected_input = input;
    expected_rates = rates;
    expected_arrival = arrival;
    produced_state = candidate;
    produced_covariance = covariance;
    ready_result = ready;
    build_status = status;
    checked_coefficient = cell;
    rate_calls = updates = builds = handoffs = 0;
    previous_state = owner.m_state;
    previous_covariance = owner.m_covariance;
    previous_seed_time = owner.m_seed_time_us;
    previous_covariance_time = owner.m_covariance_time_us;
    auto const time = owner.m_time_us;
    auto const admissions = owner.m_imu_admissions;
    auto const rejections = owner.m_imu_rejections;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const failure_operation = owner.m_failure_operation;
    auto const failure_status = owner.m_failure_status;
    auto const fault = owner.m_fault;
    auto const source = owner.m_filtered_imu_source;
    auto const phase = owner.m_phase;
    bool const event = !owner.m_fault && owner.m_configured && phase == Session::Phase::idle;
    auto const & timing = owner.m_imu_timing;
    bool const admitted = input.time_us > time && input.time_us <= arrival &&
                          arrival - input.time_us <= owner.m_settings.output.maximum_age_us &&
                          input.angular_period_us >= timing.minimum_period_us &&
                          input.angular_period_us <= timing.maximum_period_us &&
                          input.acceleration_period_us >= timing.minimum_period_us &&
                          input.acceleration_period_us <= timing.maximum_period_us &&
                          input.accelerometer_clipping == 0 && input.gyroscope_clipping == 0;
    bool const identified = input.source.accelerometer_id != 0 && input.source.gyroscope_id != 0;
    bool const finite = formal_eskf::linalg::all_finite(rates.specific_force_b) &&
                        formal_eskf::linalg::all_finite(rates.angular_rate_b);
    bool const collected = event && admitted && identified && finite;
    source_changed = !same_source(source, input.source);
    expected_context = {input.time_us, context.land, context.vehicle};
    auto const age = owner.m_settings.imu.rest_maximum_age_us;
    expected_context.land.known &= context.land.time_us <= input.time_us && input.time_us - context.land.time_us < age;
    expected_context.vehicle.known &=
        context.vehicle.time_us <= input.time_us && input.time_us - context.vehicle.time_us < age;
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    startup_frame_proof::Snapshot<startup_frame_proof::Route::ordinary> const retained{owner};
#endif
    owner.process_imu(input, arrival, context);
    __ESBMC_assert(rate_calls == unsigned(event && admitted && identified) && updates == unsigned(collected) &&
                       builds == unsigned(collected && ready) &&
                       handoffs == unsigned(collected && ready && status == Status::success),
                   "Ordinary startup performs collection, numerical construction and handoff only in that order");
    if (handoffs == 0)
    {
        __ESBMC_assert(owner.m_imu_admissions == admissions + 1 && owner.m_imu_rejections == rejections + !collected &&
                           owner.m_imu_raw_time_us == input.time_us && owner.m_imu_arrival_time_us == arrival &&
                           same_source(owner.m_diagnostic_imu_source, input.source),
                       "Every startup event records its raw input once; only rejected admission increments rejection");
        auto const decision = !event        ? Session::ImuAdmission::session_fault
                              : !admitted   ? Session::ImuAdmission::invalid_input
                              : !identified ? Session::ImuAdmission::unavailable
                              : !finite     ? Session::ImuAdmission::invalid_input
                                            : Session::ImuAdmission::accepted;
        __ESBMC_assert(
            owner.m_imu_admission == decision && owner.m_phase == phase &&
                owner.m_time_us == (collected ? input.time_us : time),
            "Startup diagnostics distinguish protocol, input and source rejection without advancing a phase");
        bool const first_error = !fault && (!event || (collected && ready && status != Status::success));
        __ESBMC_assert(
            owner.m_fault == (fault || first_error) && owner.m_statistics.errors == errors + first_error &&
                owner.m_fault_count == faults + first_error &&
                owner.m_failure_operation ==
                    (first_error ? (event ? Operation::initialization : Operation::input) : failure_operation) &&
                owner.m_failure_status == (first_error ? (event ? status : Status::out_of_range) : failure_status),
            "Startup latches a first protocol or numerical failure once without relabeling input rejection");
        unpublished();
    }
    __ESBMC_assert(same_input(input, expected_input), "Startup routing retains every field of the supplied IMU");
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    retained.check(owner);
#endif
}

void verify_session_startup_route(Session owner, Input input, std::uint64_t arrival, Session::ContextInput context,
                                  startup_proof::Imu rates, bool ready, Status status, State candidate,
                                  Covariance covariance, unsigned cell)
{
    check_session_startup_route(owner, input, arrival, context, rates, ready, status, candidate, covariance, cell);
}
