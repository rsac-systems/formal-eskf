// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "geographic_frame.hpp"
#include "frame_relation.hpp"
#include "observation_frame.hpp"
#include "../gnss_lifecycle_support.hpp"

namespace gnss_fusion_proof
{
using namespace session_proof;
using Lifecycle = Session::gnss_lifecycle_type;
using Frame = formal_eskf::runtime::NavigationFrame<Backend>;
using Transform = formal_eskf::geodesy::NedTransform<Backend>;
using Observation = Session::GnssVelocityObservation;
using Innovation = Session::vertical_health_type::Innovation;
using Diagnostic = formal_eskf::runtime::FusionDiagnostic;

struct Effect
{
    State state;
    Covariance covariance;
    Lifecycle lifecycle;
    Innovation vertical;
    Diagnostic diagnostic;
    Status status;
    bool result;
};

struct Results
{
    bool heading, affected_north, affected_east;
    Status axes_status, frame_status, check_status;
    Frame::frame_type axes;
    Transform frame;
    Observation observation;
    Innovation checked_vertical;
    Effect velocity, position;
};

Session * caller;
Session::imu_type const * input;
Results const * supplied;
Lifecycle expected_update;
unsigned axes_calls, frame_calls, directions, observations, checks, velocities, positions;

bool same_innovation(Innovation const & a, Innovation const & b)
{
    return a.active == b.active && frame_relation::same(a.innovation, b.innovation) &&
           frame_relation::same(a.variance, b.variance);
}

bool same_observation(Observation const & a, Observation const & b)
{
    return a.status == b.status && frame_relation::same_matrix(a.frame.rotation, b.frame.rotation) &&
           frame_relation::same_matrix(a.frame.translation, b.frame.translation) &&
           frame_relation::same_matrix(a.model.innovation, b.model.innovation) &&
           frame_relation::same_matrix(a.model.H, b.model.H) &&
           frame_relation::same_matrix(a.velocity_n, b.velocity_n) &&
           frame_relation::same_matrix(a.variances, b.variances) &&
           frame_relation::same_matrix(a.covariance, b.covariance) &&
           a.conditions.bad_vertical_acceleration == b.conditions.bad_vertical_acceleration &&
           frame_relation::same(a.conditions.speed_accuracy, b.conditions.speed_accuracy) &&
           frame_relation::same(a.conditions.maximum_speed_accuracy, b.conditions.maximum_speed_accuracy);
}

void apply(Effect const & effect, Session::Group group)
{
    // Projected child effects, including arbitrary partial writes on failure.
    // The caller never consumes other reset/history effects in this boundary;
    // their complete contracts belong to the child reset/fusion obligations.
    caller->m_state = effect.state;
    caller->m_covariance = effect.covariance;
    caller->m_gnss.lifecycle = effect.lifecycle;
    caller->m_gnss.vertical_innovation = effect.vertical;
    caller->report(group) = effect.diagnostic;
    static_cast<void>(caller->check(effect.status));
}

void after_update()
{
    auto const & actual = caller->m_gnss.lifecycle;
    auto const & expected = expected_update;
    // Separate independent field groups, retaining the complete controller relation.
    // One large conjunction repeatedly asks the solver to rediscover every transition.
    __ESBMC_assert(
        gnss_lifecycle_proof::same_group(actual.m_state.horizontal_position, expected.m_state.horizontal_position),
        "GNSS sequence decides all permissions with the actual lifecycle: horizontal position");
    __ESBMC_assert(
        gnss_lifecycle_proof::same_group(actual.m_state.vertical_position, expected.m_state.vertical_position),
        "GNSS sequence decides all permissions with the actual lifecycle: vertical position");
    __ESBMC_assert(gnss_lifecycle_proof::same_group(actual.m_state.velocity, expected.m_state.velocity),
                   "GNSS sequence decides all permissions with the actual lifecycle: velocity");
    __ESBMC_assert(gnss_lifecycle_proof::same_parameters(actual.m_parameters, expected.m_parameters),
                   "GNSS sequence decides all permissions with the actual lifecycle: parameters");
    __ESBMC_assert(actual.m_state.vertical_velocity_reset_reason == expected.m_state.vertical_velocity_reset_reason &&
                       actual.m_state.last_vertical_velocity_reset_time_us ==
                           expected.m_state.last_vertical_velocity_reset_time_us &&
                       actual.m_state.restart_quality == expected.m_state.restart_quality &&
                       actual.m_vertical_velocity_reset_pending == expected.m_vertical_velocity_reset_pending,
                   "GNSS sequence decides all permissions with the actual lifecycle: recovery and quality");
    __ESBMC_assert(actual.m_update_time_us == expected.m_update_time_us &&
                       actual.m_sample_time_us == expected.m_sample_time_us &&
                       actual.m_last_quality_pass_us == expected.m_last_quality_pass_us,
                   "GNSS sequence decides all permissions with the actual lifecycle: epochs");
}
} // namespace gnss_fusion_proof

namespace formal_eskf::runtime
{
template <> bool session_proof::Session::navigation_heading_valid() const
{
    __ESBMC_assert(this == gnss_fusion_proof::caller, "GNSS sequence queries its own heading authority");
    return gnss_fusion_proof::supplied->heading;
}

template <> Status NavigationFrame<session_proof::Backend>::initialize_axes(geodesy::GeodeticPosition const & point)
{
    using namespace gnss_fusion_proof;
    auto const & gps = caller->m_gnss.input.sample;
    __ESBMC_assert(this == &caller->m_navigation_frame && axes_calls++ == 0 && frame_calls == 0 && observations == 0 &&
                       frame_relation::same(point.latitude_deg, gps.latitude_deg) &&
                       frame_relation::same(point.longitude_deg, gps.longitude_deg) &&
                       frame_relation::same(point.height_ellipsoid_m, gps.altitude_ellipsoid_m),
                   "GNSS sequence initializes directions from the selected physical fix before frame preparation");
    m_reference = supplied->axes;
    return supplied->axes_status;
}

template <> Status session_proof::Session::gnss_frame(geodesy::NedTransform<backend_type> & frame) const
{
    using namespace gnss_fusion_proof;
    __ESBMC_assert(this == caller && frame_calls++ == 0 && observations == 0 && velocities == 0 && positions == 0,
                   "GNSS sequence prepares the recovery frame before any observation or correction");
    frame = supplied->frame;
    return supplied->frame_status;
}

template <> bool InsContinuity<session_proof::Backend>::Subspace::affected(vector_type const & direction) const
{
    using namespace gnss_fusion_proof;
    __ESBMC_assert(this == &caller->m_continuity.m_state.position && frame_calls == 1 && directions < 2,
                   "GNSS sequence checks position provenance in its prepared observation frame");
    for (unsigned column = 0; column < 3; ++column)
    {
        __ESBMC_assert(frame_relation::same(direction(column), supplied->frame.rotation(directions, column)),
                       "GNSS sequence uses North and East rows rather than body axes for recovery");
    }
    return directions++ == 0 ? supplied->affected_north : supplied->affected_east;
}

template <>
session_proof::Session::GnssVelocityObservation
session_proof::Session::gnss_velocity_observation(imu_type const & imu) const
{
    using namespace gnss_fusion_proof;
    __ESBMC_assert(this == caller && &imu == input && observations++ == 0 && checks == 0 && velocities == 0 &&
                       positions == 0 && m_operation == Operation::gnss_velocity,
                   "GNSS sequence forwards the original IMU to one velocity observation after control");
    after_update();
    return supplied->observation;
}

template <> void session_proof::Session::check_gnss_velocity_observation(GnssVelocityObservation const & observation)
{
    using namespace gnss_fusion_proof;
    __ESBMC_assert(this == caller && observations == 1 && checks++ == 0 && velocities == 0 && positions == 0 &&
                       same_observation(observation, supplied->observation),
                   "GNSS sequence forwards all observation fields to check-only health without fusion");
    m_gnss.vertical_innovation = supplied->checked_vertical;
    static_cast<void>(check(supplied->check_status));
}

template <> bool session_proof::Session::fuse_gps_velocity(GnssVelocityObservation const & observation)
{
    using namespace gnss_fusion_proof;
    __ESBMC_assert(this == caller && observations == 1 && checks == 0 && velocities++ == 0 && positions == 0 &&
                       same_observation(observation, supplied->observation),
                   "GNSS sequence fuses velocity once before position with the unchanged prepared observation");
    after_update();
    apply(supplied->velocity, Group::gnss_velocity);
    return supplied->velocity.result;
}

template <> bool session_proof::Session::fuse_gps_position()
{
    using namespace gnss_fusion_proof;
    __ESBMC_assert(this == caller && positions++ == 0 && checks == 0 && (velocities == 0 || supplied->velocity.result),
                   "GNSS position follows successful velocity or the explicit position-only route");
    if (velocities == 0)
    {
        after_update();
    }
    m_operation = Operation::gnss_position;
    apply(supplied->position, Group::gnss_position);
    return supplied->position.result;
}
} // namespace formal_eskf::runtime

namespace gnss_fusion_proof
{
void check(Session & owner, Session::imu_type const & imu, Results const & results)
{
    caller = &owner;
    input = &imu;
    supplied = &results;
    axes_calls = frame_calls = directions = observations = checks = velocities = positions = 0;
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const lifecycle = owner.m_gnss.lifecycle;
    auto const gnss = owner.m_gnss.input;
    auto const input_before = imu;
    auto const quality_fail = owner.m_gnss.quality.m_last_fail_us;
    auto const quality_pass = owner.m_gnss.quality.m_last_pass_us;
    auto const vertical = owner.m_gnss.vertical_innovation;
    auto const max_age = owner.m_statistics.max_fusion_age;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed_time = owner.m_completed_fusion_us;
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const failure = owner.m_failure_status;
    auto const failure_operation = owner.m_failure_operation;
    auto const old_axes = owner.m_navigation_frame.m_reference;
    bool const good = owner.gps_good();
    bool const source =
        owner.m_output.m_current.time_us == 0 || (owner.m_observations.gnss_source().available() &&
                                                  owner.m_observations.gnss_generation() == owner.m_gnss.generation);
    bool const attached = owner.m_navigation_frame.m_working.m_initialized;
    bool const aligned = owner.m_initialized && source && owner.m_tilt_alignment.m_aligned && owner.m_heading_aligned &&
                         (attached || results.heading);
    bool const initialize_axes =
        aligned && owner.m_gnss_fusion.velocity && !old_axes.m_initialized && owner.m_gnss.sample.time_us != 0 && good;
    bool const axes_ok = !initialize_axes || results.axes_status == Status::success;
    bool const velocity_ready = aligned && (initialize_axes ? results.axes.m_initialized : old_axes.m_initialized);
    bool const position_ready = aligned && attached;
    bool const metadata = owner.m_gnss.metadata_valid && owner.m_gnss.quality_result.status == Status::success;
    bool const prepare_frame = axes_ok && metadata &&
                               ((owner.m_gnss_fusion.velocity && velocity_ready) ||
                                (owner.m_gnss_fusion.horizontal_position && position_ready));
    bool const recovery_frame = prepare_frame && results.frame_status == Status::success;
    bool const update = axes_ok && (!prepare_frame || recovery_frame);

    Lifecycle::Conditions conditions{};
    conditions.horizontal_position = {owner.m_gnss_fusion.horizontal_position, position_ready, false,
                                      recovery_frame && (results.affected_north || results.affected_east)};
    conditions.velocity = {owner.m_gnss_fusion.velocity, velocity_ready, false,
                           recovery_frame && owner.m_continuity.m_state.velocity.m_rank != 0};
    expected_update = lifecycle;
    auto const status = gnss_lifecycle_proof::validation(lifecycle, time, conditions, owner.m_settings.gnss.timing,
                                                         owner.m_gnss.sample);
    if (update)
    {
        __ESBMC_assume(gnss_lifecycle_proof::invariant(lifecycle));
        gnss_lifecycle_proof::revoke(expected_update);
        if (status == Status::success)
        {
            gnss_lifecycle_proof::update_oracle(expected_update, time, conditions, owner.m_settings.gnss.timing,
                                                owner.m_gnss.sample);
        }
    }
    bool const control = update && status == Status::success;
    bool const ready_sample = control && (velocity_ready || position_ready) && owner.m_gnss.sample.time_us != 0;
    bool const eligible = ready_sample && metadata;
    bool const observe = eligible && owner.m_gnss_fusion.velocity && velocity_ready;
    bool const observation_ok = observe && results.observation.status == Status::success;
    bool const check_only = observation_ok && !good && expected_update.m_state.velocity.active;
    bool const fuse_velocity = observation_ok && good;
    bool const fuse_position = eligible && good && (!observe || (observation_ok && results.velocity.result));
    bool const finished = fuse_velocity && results.velocity.result && fuse_position && results.position.result;
    auto expected_vertical = vertical;
    if ((control && !expected_update.m_state.velocity.active) || (ready_sample && !metadata))
    {
        expected_vertical = {};
    }
    if (check_only)
    {
        expected_vertical = results.checked_vertical;
    }
    if (fuse_velocity)
    {
        expected_vertical = results.velocity.vertical;
    }
    if (fuse_position)
    {
        expected_vertical = results.position.vertical;
    }

    Status expected_failure = Status::success;
    Operation error_operation = Operation::gnss_control;
    if (initialize_axes && results.axes_status != Status::success)
    {
        expected_failure = results.axes_status;
    }
    else if (prepare_frame && results.frame_status != Status::success)
    {
        expected_failure = results.frame_status;
    }
    else if (update && status != Status::success)
    {
        expected_failure = status;
    }
    else
    {
        error_operation = Operation::gnss_velocity;
        if (observe && results.observation.status != Status::success)
        {
            expected_failure = results.observation.status;
        }
        else if (check_only && results.check_status != Status::success)
        {
            expected_failure = results.check_status;
        }
        else if (fuse_velocity && results.velocity.status != Status::success)
        {
            expected_failure = results.velocity.status;
        }
        else if (fuse_position)
        {
            error_operation = Operation::gnss_position;
            expected_failure = results.position.status;
        }
    }
    bool const failed = expected_failure != Status::success;

    owner.fuse_gps(imu);
    __ESBMC_assert(axes_calls == unsigned(initialize_axes) && frame_calls == unsigned(prepare_frame) &&
                       directions == (recovery_frame ? 1U + unsigned(!results.affected_north) : 0U) &&
                       observations == unsigned(observe) && checks == unsigned(check_only) &&
                       velocities == unsigned(fuse_velocity) && positions == unsigned(fuse_position),
                   "GNSS sequence preserves all admission, recovery, health-only and first-failure routes");
    __ESBMC_assert(
        fuse_position   ? gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, results.position.lifecycle)
        : fuse_velocity ? gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, results.velocity.lifecycle)
                        : gnss_lifecycle_proof::same_controller(owner.m_gnss.lifecycle, expected_update),
        "GNSS sequence retains actual control or the latest child lifecycle including failure writes");
    __ESBMC_assert((fuse_position   ? frame_relation::same_state(owner.m_state, results.position.state)
                    : fuse_velocity ? frame_relation::same_state(owner.m_state, results.velocity.state)
                                    : frame_relation::same_state(owner.m_state, state)) &&
                       (fuse_position   ? frame_relation::same_matrix(owner.m_covariance, results.position.covariance)
                        : fuse_velocity ? frame_relation::same_matrix(owner.m_covariance, results.velocity.covariance)
                                        : frame_relation::same_matrix(owner.m_covariance, covariance)),
                   "GNSS sequence preserves every state/P coefficient from the latest numerical child");
    __ESBMC_assert(same_innovation(owner.m_gnss.vertical_innovation, expected_vertical) &&
                       owner.m_gnss.quality.m_last_fail_us ==
                           (control && expected_update.m_state.restart_quality ? 0 : quality_fail) &&
                       owner.m_gnss.quality.m_last_pass_us ==
                           (control && expected_update.m_state.restart_quality ? 0 : quality_pass),
                   "GNSS sequence clears stale vertical evidence and restarts only recent quality clocks");
    auto const age = time - owner.m_gnss.sample.time_us;
    __ESBMC_assert(owner.m_statistics.max_fusion_age == (finished && age > max_age ? age : max_age),
                   "GNSS maximum fusion age advances only after both numerical operations complete");
    __ESBMC_assert(owner.m_fault == (fault || failed) && owner.m_fault_count == faults + unsigned(!fault && failed) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       owner.m_failure_status == (!fault && failed ? expected_failure : failure) &&
                       owner.m_failure_operation == (!fault && failed ? error_operation : failure_operation),
                   "GNSS sequence retains first-failure provenance including existing latched faults");
    __ESBMC_assert(owner.m_time_us == time && owner.m_covariance_time_us == covariance_time &&
                       owner.m_completed_fusion_us == completed_time &&
                       observation_configuration_proof::same_gnss(owner.m_gnss.input, gnss) &&
                       startup_proof::same_imu(imu, input_before) &&
                       (initialize_axes
                            ? geographic_frame_proof::same_ned(owner.m_navigation_frame.m_reference, results.axes)
                            : geographic_frame_proof::same_ned(owner.m_navigation_frame.m_reference, old_axes)),
                   "GNSS sequence retains selected input and prediction epochs with only the admitted axes effect");
}
} // namespace gnss_fusion_proof

void verify_session_gnss_fusion(session_proof::Session owner, session_proof::Session::imu_type imu,
                                gnss_fusion_proof::Results results, unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    gnss_fusion_proof::check(owner, imu, results);
}

// Both predicates must describe exactly the same typed frame relation. The
// branch-free version avoids expanding NaN/zero alternatives per stored cell.
void verify_session_gnss_frame_relation(double a, double b)
{
    __ESBMC_assert(bool(frame_relation::same(a, b)) == contract_proof::same(a, b) &&
                       bool(geographic_frame_proof::same(a, b)) == contract_proof::same(a, b),
                   "GNSS frame predicate preserves IEEE equality, signed zero and NaN classification");
}
