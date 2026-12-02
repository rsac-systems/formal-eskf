// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
#include "startup_frame.hpp"
#endif
#include "support.hpp"
#include "height_frame.hpp"

#ifndef FORMAL_ESKF_PROOF_PRIOR
#define FORMAL_ESKF_PROOF_PRIOR 0
#endif
static_assert(FORMAL_ESKF_PROOF_PRIOR == 0 || FORMAL_ESKF_PROOF_PRIOR == 1);

namespace
{
using namespace session_proof;
using ImuOwner = Session::imu_history_type;
using ObservationOwner = Session::observation_history_type;
using OutputOwner = Session::output_predictor_type;
using ContinuityOwner = Session::continuity_type;

// Producer boundaries retain independent failure outcomes. Successful writes
// follow each producer's declared footprint; they are not whole-session rollback.
Session * expected_owner;
Input expected_input;
State expected_state, unpublished_state;
Covariance unpublished_covariance;
std::uint64_t unpublished_seed_time, unpublished_covariance_time;
bool unpublished_initialized;
Context expected_context;
std::uint64_t expected_arrival, expected_epoch;
bool imu_success, observations_success, output_success, continuity_success;
unsigned imus, observations, outputs, continuities, checked_coefficient;

bool same_covariance(Covariance const & a, Covariance const & b)
{
    Scalar left[225], right[225];
    covariance_oracle::flatten(a, left);
    covariance_oracle::flatten(b, right);
    return same(left[checked_coefficient], right[checked_coefficient]);
}

void main_unpublished()
{
    __ESBMC_assert(startup_proof::same_state(expected_owner->m_state, unpublished_state) &&
                       same_covariance(expected_owner->m_covariance, unpublished_covariance) &&
                       expected_owner->m_seed_time_us == unpublished_seed_time &&
                       expected_owner->m_covariance_time_us == unpublished_covariance_time &&
                       expected_owner->m_initialized == unpublished_initialized,
                   "No main seed output is exposed before the last required producer succeeds");
}

void check_bias_stability(Session::bias_stability_type::State const & actual,
                          Session::bias_stability_type::State const & old, bool success, std::uint32_t device,
                          std::uint8_t calibration)
{
    __ESBMC_assert(actual.device_id == (success ? device : old.device_id) &&
                       actual.calibration == (success ? calibration : old.calibration) &&
                       actual.eligible_us == (success ? 0 : old.eligible_us) &&
                       actual.last_eligible_us == (success ? 0 : old.last_eligible_us) &&
                       actual.estimate_us == (success ? 0 : old.estimate_us) &&
                       actual.evaluation_us == (success ? 0 : old.evaluation_us) &&
                       actual.stable == (!success && old.stable) && actual.learning == (!success && old.learning),
                   "Only a complete seed resets bias qualification and binds the matching sensor identity");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(same(actual.anchor(axis), success ? Scalar{0} : old.anchor(axis)),
                       "Bias stability anchor resets after complete seeding and survives partial failure");
    }
}

} // namespace

namespace formal_eskf::runtime
{
// Each history frame brackets only its owning seed participant. Other producer
// contracts retain that owner; the final caller check also covers early returns.
template <> bool ImuOwner::seed(Input const & input, std::uint64_t arrival)
{
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 6
    startup_history_proof::before_participant();
#endif
    main_unpublished();
    __ESBMC_assert(this == &expected_owner->m_imu_history && imus++ == 0 && observations == 0 && outputs == 0 &&
                       continuities == 0 && same_input(input, expected_input) && arrival == expected_arrival,
                   "Session seeds the actual IMU owner once with the complete input and arrival clock");
    if (imu_success)
    {
        m_previous = input;
        m_fusion_time_us = input.time_us;
    }
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 6
    startup_history_proof::after_participant();
#endif
    return imu_success;
}

template <> bool ObservationOwner::seed(Seed const & seed)
{
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 8
    startup_history_proof::before_participant();
#endif
    main_unpublished();
    __ESBMC_assert(this == &expected_owner->m_observations && imus == 1 && imu_success && observations++ == 0 &&
                       outputs == 0 && continuities == 0 && same_context(seed.context, expected_context),
                   "Observation seed follows successful IMU seed with the complete common-epoch context");
    __ESBMC_assert(seed.gnss.time_us == 0 && seed.magnetic.time_us == 0 && seed.barometer.time_us == 0 &&
                       seed.gnss.source.device_id == 0 && seed.magnetic.source.device_id == 0 &&
                       seed.barometer.source.device_id == 0 && seed.gnss.source.calibration_count == 0 &&
                       seed.magnetic.source.calibration_count == 0 && seed.barometer.source.calibration_count == 0 &&
                       seed.gnss.source.logical_stream_id == 0 && seed.magnetic.source.logical_stream_id == 0 &&
                       seed.barometer.source.logical_stream_id == 0,
                   "Initialization does not fabricate consumed navigation observations or identities");
    if (observations_success)
    {
        // The typed producer proves this complete field/index footprint. Copy
        // fields explicitly here to avoid a verifier aggregate-copy explosion.
#if FORMAL_ESKF_TEST_NATIVE || FORMAL_ESKF_PROOF_STARTUP_FRAME < 6
        ContextRecord const value{snapshot({}, seed.context.time_us, seed.context.land, seed.context.vehicle)};
        auto & cell = m_context.m_samples[0];
        cell.time_us = value.time_us;
        cell.land_time_us = value.land_time_us;
        cell.vehicle_time_us = value.vehicle_time_us;
        cell.land_known = value.land_known;
        cell.landed = value.landed;
        cell.at_rest = value.at_rest;
        cell.in_ground_effect = value.in_ground_effect;
        cell.vehicle_known = value.vehicle_known;
        cell.armed = value.armed;
        cell.fixed_wing = value.fixed_wing;
#endif
        // The actual seed producer proves the context-cell write. The caller
        // history profile treats payload storage as opaque and checks metadata.
        m_context.m_write = 1;
        m_context.m_count = 1;
        m_gnss_time = {seed.gnss.source, seed.gnss.time_us};
        m_magnetic_time = {seed.magnetic.source, seed.magnetic.time_us};
        m_barometer_time = {seed.barometer.source, seed.barometer.time_us};
        m_seed_time_us = m_latest_time_us = m_fusion_time_us = seed.context.time_us;
    }
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 8
    startup_history_proof::after_participant();
#endif
    return observations_success;
}

template <> bool OutputOwner::seed(state_type const & state, std::uint64_t epoch)
{
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 7
    startup_history_proof::before_participant();
#endif
    main_unpublished();
    __ESBMC_assert(this == &expected_owner->m_output && observations == 1 && observations_success && outputs++ == 0 &&
                       continuities == 0 && startup_proof::same_state(state, expected_state) && epoch == expected_epoch,
                   "Output seed follows observation seed and receives the same complete state and epoch");
    m_rebase.prepared = false;
    if (output_success)
    {
        m_current = {epoch, epoch, 0, state.q_nb, state.v_n, state.p_n};
        m_accel_bias = state.b_a;
        m_gyro_bias = state.b_g;
        m_fusion_time_us = epoch;
    }
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 7
    startup_history_proof::after_participant();
#endif
    return output_success;
}

template <> bool ContinuityOwner::seed(std::uint64_t epoch)
{
    main_unpublished();
    __ESBMC_assert(this == &expected_owner->m_continuity && outputs == 1 && output_success && continuities++ == 0 &&
                       epoch == expected_epoch,
                   "Continuity seeding follows output publication at the common seed epoch");
    if (continuity_success)
    {
        m_state.epoch_us = m_state.translation_attempt_us = m_state.heading_attempt_us = epoch;
    }
    return continuity_success;
}

// The actual height initializer and copying are deliberately retained below.
// Its finite configuration/domain check is not turned into opaque success.
} // namespace formal_eskf::runtime

void check_session_seed(Session & owner, State state, Covariance covariance, Input input, std::uint64_t arrival,
                        bool imu_ok, bool observations_ok, bool output_ok, bool continuity_ok, unsigned coefficient,
                        Height const & prepared)
{
    __ESBMC_assume(coefficient < 225);
    checked_coefficient = coefficient;
    // Both current startup callers establish this before the private transaction.
    __ESBMC_assume(!owner.m_fault && owner.m_time_us == input.time_us && owner.m_imu_context.time_us == input.time_us);
    // This private seed is reached only before initialization. A prior partial
    // seed latches m_fault and prevents a second attempt. Constructor/startup
    // callers must establish the empty context metadata; no payload is fixed.
    auto const & ring = owner.m_observations.m_context;
    __ESBMC_assume(ring.m_length == Layout::context_capacity && ring.m_count == 0 && ring.m_oldest == 0 &&
                   ring.m_write == 0);

#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    startup_frame_proof::Snapshot<startup_frame_proof::Route::seed> const retained{owner};
#endif
    expected_owner = &owner;
    expected_input = input;
    expected_state = state;
    expected_context = owner.m_imu_context;
    expected_epoch = input.time_us;
    expected_arrival = arrival;
    imu_success = imu_ok;
    observations_success = observations_ok;
    output_success = output_ok;
    continuity_success = continuity_ok;
    imus = observations = outputs = continuities = 0;

    unpublished_state = owner.m_state;
    unpublished_covariance = owner.m_covariance;
    unpublished_seed_time = owner.m_seed_time_us;
    unpublished_covariance_time = owner.m_covariance_time_us;
    unpublished_initialized = owner.m_initialized;
    auto const prior_state = owner.m_state;
    auto const prior_covariance = owner.m_covariance;
    auto const prior_seed = owner.m_seed_time_us;
    auto const prior_covariance_time = owner.m_covariance_time_us;
    bool const prior_initialized = owner.m_initialized;
    auto const prior_accel_stability = owner.m_accelerometer_stability.state();
    auto const prior_gyro_stability = owner.m_gyroscope_stability.state();
    auto const input_state = state;
    auto const input_covariance = covariance;
    auto const source_input = input;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const operation = owner.m_operation;
    auto const previous_height = owner.m_height_aiding;
    auto const supplied_height = prepared;
    bool const height_ok =
        FORMAL_ESKF_PROOF_PRIOR ||
        (owner.m_time_us != 0 && owner.m_height_aiding.valid_parameters() && owner.m_height_aiding.valid_altitude(0.));
    bool const success = height_ok && imu_ok && observations_ok && output_ok && continuity_ok;

    bool const result = owner.seed(state, covariance, input, arrival, FORMAL_ESKF_PROOF_PRIOR ? &prepared : nullptr);
    __ESBMC_assert(result == success && owner.m_fault == !success && owner.m_statistics.errors == errors + !success &&
                       owner.m_fault_count == faults + !success,
                   "Seed succeeds only after every required owner; the first failure latches exactly once");
    __ESBMC_assert(imus == static_cast<unsigned>(height_ok) &&
                       observations == static_cast<unsigned>(height_ok && imu_ok) &&
                       outputs == static_cast<unsigned>(height_ok && imu_ok && observations_ok) &&
                       continuities == static_cast<unsigned>(height_ok && imu_ok && observations_ok && output_ok),
                   "Required seed producers short circuit in height/IMU/observation/output/continuity order");
    if constexpr (FORMAL_ESKF_PROOF_PRIOR)
    {
        __ESBMC_assert(same_height(owner.m_height_aiding, supplied_height),
                       "Prepared height is copied completely before participant seeding and survives later rejection");
    }
    else if (height_ok)
    {
        check_empty_height(owner.m_height_aiding, previous_height, expected_epoch);
    }
    else
    {
        __ESBMC_assert(same_height(owner.m_height_aiding, previous_height),
                       "Rejected relative-height initialization retains the complete height owner");
    }
    __ESBMC_assert(same_height(prepared, supplied_height), "Session seeding preserves the supplied prepared height");
    if (success)
    {
        __ESBMC_assert(startup_proof::same_state(owner.m_state, state) &&
                           same_covariance(owner.m_covariance, covariance) && owner.m_initialized &&
                           owner.m_seed_time_us == expected_epoch && owner.m_covariance_time_us == expected_epoch,
                       "Only the complete seed publishes main state, covariance, readiness and common epochs");
    }
    else
    {
        __ESBMC_assert(startup_proof::same_state(owner.m_state, prior_state) &&
                           same_covariance(owner.m_covariance, prior_covariance) &&
                           owner.m_initialized == prior_initialized && owner.m_seed_time_us == prior_seed &&
                           owner.m_covariance_time_us == prior_covariance_time,
                       "Failure retains all main seed outputs without rolling back successful child owners");
        __ESBMC_assert(
            owner.m_failure_operation == operation &&
                owner.m_failure_status == (height_ok ? Status::out_of_range : Status::domain_error),
            "Seed failure provenance distinguishes numerical height rejection from required-history failure");
    }
    if (height_ok && imu_ok)
    {
        __ESBMC_assert(same_input(owner.m_imu_history.m_previous, input) &&
                           owner.m_imu_history.m_fusion_time_us == expected_epoch,
                       "Later rejection retains the complete successful IMU seed");
    }
    if (height_ok && imu_ok && observations_ok)
    {
        __ESBMC_assert(owner.m_observations.m_seed_time_us == expected_epoch &&
                           owner.m_observations.m_latest_time_us == expected_epoch &&
                           owner.m_observations.m_fusion_time_us == expected_epoch,
                       "Later rejection retains the successful observation seed clocks");
    }
    if (height_ok && imu_ok && observations_ok && output_ok)
    {
        __ESBMC_assert(owner.m_output.m_current.time_us == expected_epoch &&
                           owner.m_output.m_current.start_time_us == expected_epoch &&
                           owner.m_output.m_current.angular_period_us == 0 &&
                           owner.m_output.m_fusion_time_us == expected_epoch &&
                           same(owner.m_output.m_current.q_nb.q0(), state.q_nb.q0()) &&
                           same(owner.m_output.m_current.q_nb.q1(), state.q_nb.q1()) &&
                           same(owner.m_output.m_current.q_nb.q2(), state.q_nb.q2()) &&
                           same(owner.m_output.m_current.q_nb.q3(), state.q_nb.q3()),
                       "Continuity rejection retains the successful current-output seed");
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            __ESBMC_assert(same(owner.m_output.m_current.v_n(axis), state.v_n(axis)) &&
                               same(owner.m_output.m_current.p_n(axis), state.p_n(axis)) &&
                               same(owner.m_output.m_accel_bias(axis), state.b_a(axis)) &&
                               same(owner.m_output.m_gyro_bias(axis), state.b_g(axis)),
                           "Successful output seeding retains every position, velocity and bias coefficient");
        }
    }
    if (success)
    {
        __ESBMC_assert(owner.m_continuity.m_state.epoch_us == expected_epoch &&
                           owner.m_continuity.m_state.translation_attempt_us == expected_epoch &&
                           owner.m_continuity.m_state.heading_attempt_us == expected_epoch,
                       "Every continuity clock starts at the same seed epoch");
    }
    check_bias_stability(owner.m_accelerometer_stability.state(), prior_accel_stability, success,
                         input.source.accelerometer_id, input.source.accelerometer_calibration);
    check_bias_stability(owner.m_gyroscope_stability.state(), prior_gyro_stability, success, input.source.gyroscope_id,
                         input.source.gyroscope_calibration);
    __ESBMC_assert(startup_proof::same_state(state, input_state) && same_covariance(covariance, input_covariance) &&
                       same_input(input, source_input),
                   "Seeding preserves every supplied state, covariance and IMU input");
#if FORMAL_ESKF_PROOF_STARTUP_FRAME
    retained.check(owner);
#endif
}

// ESBMC materializes a symbolic owner directly; native controls call the same
// checker by reference because production histories deliberately forbid copying.
void verify_session_seed(Session owner, State state, Covariance covariance, Input input, std::uint64_t arrival,
                         bool imu_ok, bool observations_ok, bool output_ok, bool continuity_ok, unsigned coefficient,
                         Height prepared)
{
    check_session_seed(owner, state, covariance, input, arrival, imu_ok, observations_ok, output_ok, continuity_ok,
                       coefficient, prepared);
}
