// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "startup_frame.hpp"
#endif
#include "support.hpp"
#include "admission_contract.hpp"

#ifndef FORMAL_ESKF_PROOF_NAVIGATION
#define FORMAL_ESKF_PROOF_NAVIGATION 0
#endif

namespace
{
using namespace session_proof;
using Tilt = formal_eskf::runtime::TiltAlignment<Backend>;
using Matrix3 = formal_eskf::linalg::Matrix<Backend, 3, 3>;
Session * expected_owner;
Session::InitialAttitude expected_prior;
Input expected_input;
startup_proof::Imu expected_rates;
State candidate_state, previous_state;
Covariance candidate_covariance, previous_covariance;
Tilt candidate_tilt;
Context expected_context;
Status seed_status, tilt_status;
bool handoff_result, initially_initialized;
Scalar norm_result;
unsigned norms, builds, conversions, tilts, handoffs, checked_cell;
std::uint64_t expected_arrival, seed_epoch, covariance_epoch;

void unpublished()
{
    Scalar actual[225], previous[225];
    covariance_oracle::flatten(expected_owner->m_covariance, actual);
    covariance_oracle::flatten(previous_covariance, previous);
    bool covariance_retained = true;
    for (unsigned cell = 0; cell < 225; ++cell)
    {
        covariance_retained &= same(actual[cell], previous[cell]);
    }
    __ESBMC_assert(startup_proof::same_state(expected_owner->m_state, previous_state) && covariance_retained &&
                       expected_owner->m_initialized == initially_initialized &&
                       expected_owner->m_seed_time_us == seed_epoch &&
                       expected_owner->m_covariance_time_us == covariance_epoch,
                   "Attitude prior publishes no main estimate before the common seed transaction");
}
} // namespace

#if FORMAL_ESKF_PROOF_NAVIGATION
#include "prior_navigation_contract.hpp"
#endif

namespace formal_eskf::linalg
{
// Exact-type arithmetic is checked by prior_norm.cpp. Independent arbitrary
// IEEE returns include all outcomes; the caller still owns the norm gate.
template <> Scalar squared_norm<Backend, 4>(Vector<Backend, 4> const & q)
{
    __ESBMC_assert(norms++ == 0 && builds == 0 && same(q(0), expected_prior.q_nb.q0()) &&
                       same(q(1), expected_prior.q_nb.q1()) && same(q(2), expected_prior.q_nb.q2()) &&
                       same(q(3), expected_prior.q_nb.q3()),
                   "Attitude prior computes its original four-coefficient norm once before numerical seeding");
    return norm_result;
}
} // namespace formal_eskf::linalg

namespace formal_eskf::runtime
{
// Arbitrary status/output values include every result of the actual startup
// producer. Its numerical correctness is checked by the startup selector.
template <>
Status startup_proof::Startup::seed_attitude(state_type::quaternion_type const & q,
                                             std::array<Scalar, 3> const & variance, state_type & state,
                                             covariance_type & covariance) const
{
    __ESBMC_assert(this == &expected_owner->m_startup && builds++ == 0 && conversions == 0 && tilts == 0 &&
                       handoffs == 0 && same(q.q0(), expected_prior.q_nb.q0()) &&
                       same(q.q1(), expected_prior.q_nb.q1()) && same(q.q2(), expected_prior.q_nb.q2()) &&
                       same(q.q3(), expected_prior.q_nb.q3()),
                   "Attitude prior forwards the original scalar-first quaternion to the actual startup owner");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(variance[axis], expected_prior.variance_n[axis]),
                       "Attitude prior preserves all three NED uncertainty components");
    }
    unpublished();
    state = candidate_state;
    covariance = candidate_covariance;
    return seed_status;
}

template <> startup_proof::Imu ImuInput<Backend>::mean_rates() const
{
    __ESBMC_assert(conversions++ == 0 && builds == 1 && seed_status == Status::success && tilts == 0 && handoffs == 0 &&
                       same_input(*this, expected_input),
                   "Attitude prior converts the complete admitted IMU only after successful numerical seeding");
    unpublished();
    return expected_rates;
}

// A full-domain output abstraction, not an assumed successful tilt operation.
// No numerical property or unrelated owner frame follows from this summary.
template <> Status Tilt::update(so3::UnitQuaternion<Backend> const & q, Matrix3 const & covariance)
{
    __ESBMC_assert(tilts++ == 0 && conversions == 1 && handoffs == 0 && same(q.q0(), candidate_state.q_nb.q0()) &&
                       same(q.q1(), candidate_state.q_nb.q1()) && same(q.q2(), candidate_state.q_nb.q2()) &&
                       same(q.q3(), candidate_state.q_nb.q3()),
                   "Attitude prior tests the prepared attitude before handing off the seed");
    Scalar expected[225];
    covariance_oracle::flatten(candidate_covariance, expected);
    for (unsigned row = 0; row < 3; ++row)
    {
        for (unsigned column = 0; column < 3; ++column)
        {
            __ESBMC_assert(same(covariance(row, column), expected[(6 + row) * 15 + 6 + column]),
                           "Attitude prior passes the complete body-error attitude covariance block to tilt alignment");
        }
    }
    unpublished();
    *this = candidate_tilt;
    return tilt_status;
}

template <>
bool Session::seed(state_type const & state, covariance_type const & covariance, Input const & input,
                   std::uint64_t arrival, height_type const * height)
{
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
    startup_history_proof::before_participant();
#endif
#if FORMAL_ESKF_PROOF_NAVIGATION
    navigation_proof::check_prepared(state, covariance, height);
#else
    Scalar actual[225], expected[225];
    covariance_oracle::flatten(covariance, actual);
    covariance_oracle::flatten(candidate_covariance, expected);
    __ESBMC_assert(this == expected_owner && handoffs++ == 0 && tilts == 1 && tilt_status == Status::success &&
                       startup_proof::same_state(state, candidate_state) &&
                       same(actual[checked_cell], expected[checked_cell]) && same_input(input, expected_input) &&
                       arrival == expected_arrival && height == nullptr,
                   "Attitude-only initialization hands off the unchanged seed without inventing a height reference");
#endif
    __ESBMC_assert(this == expected_owner && same_input(input, expected_input) && arrival == expected_arrival,
                   "Prior seed retains the caller identity, complete input and arrival clock");
    __ESBMC_assert(m_time_us == input.time_us && same_context(m_imu_context, expected_context) &&
                       m_operation == Operation::initialization && m_imu_raw_time_us == input.time_us &&
                       m_imu_arrival_time_us == arrival && same_source(m_diagnostic_imu_source, input.source) &&
                       m_imu_admission == ImuAdmission::accepted && m_imu_admissions == 1,
                   "Attitude prior establishes the common seed epoch and complete input provenance");
    auto const & ring = m_observations.m_context;
    __ESBMC_assert(ring.m_length == Layout::context_capacity && ring.m_count == 0 && ring.m_oldest == 0 &&
                       ring.m_write == 0,
                   "Attitude prior retains the fresh context ring required by the common seed transaction");
    unpublished();
    // Only the handoff and the unconditional heading/tilt writes after success
    // are checked here. Seed's child effects/publication are separate proofs.
#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
    startup_history_proof::after_participant();
#endif
    return handoff_result;
}
} // namespace formal_eskf::runtime

#if FORMAL_ESKF_PROOF_NAVIGATION
using Prior = Session::InitialNavigation;
#else
using Prior = Session::InitialAttitude;
#endif

void check_session_prior(Session & owner, Prior supplied, Input input, std::uint64_t arrival,
                         Session::ContextInput context, startup_proof::Imu rates, State state, Covariance covariance,
                         Tilt tilt, Status build, Status alignment, bool seeded, unsigned cell, Scalar norm)
{
#if FORMAL_ESKF_PROOF_NAVIGATION
    auto const & prior = supplied.attitude;
#else
    auto const & prior = supplied;
#endif
    __ESBMC_assume(cell < 225);
    auto const & ring = owner.m_observations.m_context;
    __ESBMC_assume(ring.m_length == Layout::context_capacity && ring.m_count == 0 && ring.m_oldest == 0 &&
                   ring.m_write == 0);
    expected_owner = &owner;
    initially_initialized = owner.m_initialized;
    expected_prior = prior;
    expected_input = input;
    expected_rates = rates;
    expected_arrival = arrival;
    candidate_state = state;
    candidate_covariance = covariance;
    candidate_tilt = tilt;
    seed_status = build;
    tilt_status = alignment;
    handoff_result = seeded;
    norm_result = norm;
    norms = builds = conversions = tilts = handoffs = 0;
    checked_cell = cell;
    previous_state = owner.m_state;
    previous_covariance = owner.m_covariance;
    seed_epoch = owner.m_seed_time_us;
    covariance_epoch = owner.m_covariance_time_us;

    bool const entry = owner.m_configured && owner.m_parameters_valid && !owner.m_fault && !owner.m_initialized &&
                       owner.m_phase == Session::Phase::idle && owner.m_imu_admissions == 0 &&
                       input.source.accelerometer_id != 0 && input.source.gyroscope_id != 0;
    bool const normalized =
        std::isfinite(norm) && !(std::abs(norm - 1.) > owner.m_parameters.quaternion_squared_norm_tolerance);
    auto const & timing = owner.m_imu_timing;
    bool const admitted = input.time_us > owner.m_time_us && input.time_us <= arrival &&
                          arrival - input.time_us <= owner.m_settings.output.maximum_age_us &&
                          input.angular_period_us >= timing.minimum_period_us &&
                          input.angular_period_us <= timing.maximum_period_us &&
                          input.acceleration_period_us >= timing.minimum_period_us &&
                          input.acceleration_period_us <= timing.maximum_period_us &&
                          input.accelerometer_clipping == 0 && input.gyroscope_clipping == 0;
    bool finite = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        finite &= std::isfinite(rates.specific_force_b(axis)) && std::isfinite(rates.angular_rate_b(axis));
    }
    expected_context = {input.time_us, context.land, context.vehicle};
    auto const age = owner.m_settings.imu.rest_maximum_age_us;
    expected_context.land.known &= context.land.time_us <= input.time_us && input.time_us - context.land.time_us < age;
    expected_context.vehicle.known &=
        context.vehicle.time_us <= input.time_us && input.time_us - context.vehicle.time_us < age;
    bool const built = entry && normalized;
    bool const converted = built && build == Status::success && admitted;
#if FORMAL_ESKF_PROOF_NAVIGATION
    navigation_proof::begin(owner, supplied);
    bool const aligned = navigation_proof::eligible(converted && finite, owner, supplied, input);
#else
    bool const aligned = converted && finite;
#endif
    bool const handed = aligned && alignment == Status::success;
    auto const admissions = owner.m_imu_admissions;
    auto const epoch = owner.m_time_us;
    auto const operation = owner.m_operation;
    auto const old_tilt = owner.m_tilt_alignment;
    auto const heading = owner.m_heading_aligned;
    auto const external = owner.m_external_heading;
    auto const reference = owner.m_heading_reference;
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    startup_frame_proof::Snapshot<(FORMAL_ESKF_PROOF_NAVIGATION ? startup_frame_proof::Route::navigation
                                                                : startup_frame_proof::Route::attitude)> const retained{
        owner};
#endif
#if FORMAL_ESKF_PROOF_NAVIGATION
    bool const result = owner.initialize_navigation(supplied, input, arrival, context);
#else
    bool const result = owner.initialize_attitude(prior, input, arrival, context);
#endif
    bool const ordered = norms == unsigned(entry) && builds == unsigned(built) && conversions == unsigned(converted) &&
                         tilts == unsigned(aligned) && handoffs == unsigned(handed) && result == (handed && seeded);
    __ESBMC_assert(
        ordered, "Attitude prior enforces entry, quaternion, seed, admission, finite-rate, tilt and handoff ordering");
#if FORMAL_ESKF_PROOF_NAVIGATION
    // Prove the complete route before using it to check publication. This cut
    // retains its assertion obligation; it does not assume preparation succeeds.
    __ESBMC_assume(ordered);
    navigation_proof::finish(owner, supplied, input, result);
#endif
    if (handoffs == 0)
    {
        __ESBMC_assert(owner.m_imu_admissions == admissions,
                       "Rejected attitude prior does not consume a startup IMU admission");
        __ESBMC_assert(
            owner.m_time_us == epoch && owner.m_operation == operation && owner.m_heading_aligned == heading &&
                owner.m_external_heading == external && owner.m_heading_reference == reference &&
                same(owner.m_tilt_alignment.m_variance, old_tilt.m_variance) &&
                owner.m_tilt_alignment.m_aligned == old_tilt.m_aligned,
            "Rejection before handoff retains the estimator epoch, operation and heading/tilt qualification");
        unpublished();
    }
    if (result)
    {
        __ESBMC_assert(owner.m_heading_aligned && owner.m_external_heading &&
                           owner.m_heading_reference ==
                               formal_eskf::runtime::InsCapabilities::HeadingReference::true_north &&
                           same(owner.m_tilt_alignment.m_variance, tilt.m_variance) &&
                           owner.m_tilt_alignment.m_aligned == tilt.m_aligned,
                       "A successful prior publishes the prepared tilt and explicit true-North heading qualification");
    }
    __ESBMC_assert(same_input(input, expected_input), "Attitude prior preserves the complete input sample");
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    retained.check(owner);
#endif
}
