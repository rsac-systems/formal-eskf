// SPDX-License-Identifier: BSD-3-Clause

#include "diagnostic_records.cpp"
#include "configuration_frame.hpp"

// The verifier lowers the returned aggregate to a bounded byte copy.
static_assert(sizeof(session_proof::Session::Diagnostics) <= 4608);

namespace snapshot_proof
{
using session_proof::Session;
using Capabilities = formal_eskf::runtime::InsCapabilities;
Session const * expected_owner;
std::uint64_t capture_time;
Capabilities supplied_capabilities;
unsigned capability_calls;

unsigned same(Capabilities::Capability const & a, Capabilities::Capability const & b)
{
    return (a.available == b.available) & (a.aided == b.aided) & (a.aiding_time_us == b.aiding_time_us) &
           (a.reasons == b.reasons);
}

unsigned same(Capabilities const & a, Capabilities const & b)
{
    return (a.session_epoch_us == b.session_epoch_us) & (a.frame_epoch == b.frame_epoch) &
           (a.output_time_us == b.output_time_us) & (a.covariance_time_us == b.covariance_time_us) &
           (a.gnss_generation == b.gnss_generation) & (a.magnetic_generation == b.magnetic_generation) &
           (a.barometer_generation == b.barometer_generation) & (a.seeded == b.seeded) &
           (a.tilt_aligned == b.tilt_aligned) & (a.history_ready == b.history_ready) &
           (a.geographic_attached == b.geographic_attached) & (a.heading_reference == b.heading_reference) &
           same(a.attitude, b.attitude) & same(a.heading, b.heading) &
           same(a.horizontal_position, b.horizontal_position) & same(a.horizontal_velocity, b.horizontal_velocity) &
           same(a.vertical_position, b.vertical_position) & same(a.vertical_velocity, b.vertical_velocity) &
           same(a.global_position, b.global_position) & same(a.msl_altitude, b.msl_altitude);
}

bool same(Session::bias_stability_type::State const & a, Session::bias_stability_type::State const & b)
{
    return geographic_frame_proof::same_matrix(a.anchor, b.anchor) && a.eligible_us == b.eligible_us &&
           a.last_eligible_us == b.last_eligible_us && a.estimate_us == b.estimate_us &&
           a.evaluation_us == b.evaluation_us && a.device_id == b.device_id && a.calibration == b.calibration &&
           a.stable == b.stable && a.learning == b.learning;
}

bool same(Session::zero_velocity_type::State const & a, Session::zero_velocity_type::State const & b)
{
    return a.sample.time_us == b.sample.time_us && a.sample.context_time_us == b.sample.context_time_us &&
           a.sample.known_at_us == b.sample.known_at_us &&
           session_proof::same_source(a.sample.source, b.sample.source) && a.sample.at_rest == b.sample.at_rest &&
           a.sample.tilt_aligned == b.sample.tilt_aligned &&
           a.sample.vertical_velocity_aiding == b.sample.vertical_velocity_aiding &&
           a.last_success_us == b.last_success_us && a.attempts == b.attempts && a.successes == b.successes &&
           diagnostic_proof::same(a.variance, b.variance) && a.status == b.status && a.attempted == b.attempted &&
           a.fused == b.fused;
}

bool same(Session::gnss_lifecycle_type::GroupState const & a, Session::gnss_lifecycle_type::GroupState const & b)
{
    return a.active == b.active && a.action == b.action && a.recovery_required == b.recovery_required &&
           a.stop_reason == b.stop_reason && a.start_time_us == b.start_time_us &&
           a.last_fuse_time_us == b.last_fuse_time_us && a.last_reset_time_us == b.last_reset_time_us;
}

bool same(Session::gnss_lifecycle_type::State const & a, Session::gnss_lifecycle_type::State const & b)
{
    return same(a.horizontal_position, b.horizontal_position) && same(a.vertical_position, b.vertical_position) &&
           same(a.velocity, b.velocity) && a.vertical_velocity_reset_reason == b.vertical_velocity_reset_reason &&
           a.last_vertical_velocity_reset_time_us == b.last_vertical_velocity_reset_time_us &&
           a.restart_quality == b.restart_quality;
}

bool same(Session::magnetic_lifecycle_type::State const & a, Session::magnetic_lifecycle_type::State const & b)
{
    return a.active == b.active && a.action == b.action && a.filter_reset == b.filter_reset &&
           a.stop_reason == b.stop_reason && a.recovery_reason == b.recovery_reason &&
           a.last_field_failure_time_us == b.last_field_failure_time_us && a.start_time_us == b.start_time_us &&
           a.last_fuse_time_us == b.last_fuse_time_us && a.last_reset_time_us == b.last_reset_time_us;
}

bool same(Session::ResetReport const & a, Session::ResetReport const & b)
{
    return geographic_frame_proof::same_matrix(a.attitude_delta.coefficients(), b.attitude_delta.coefficients()) &&
           geographic_frame_proof::same_matrix(a.position_delta, b.position_delta) &&
           geographic_frame_proof::same_matrix(a.velocity_delta, b.velocity_delta) &&
           diagnostic_proof::same(a.height_delta, b.height_delta) &&
           diagnostic_proof::same(a.vertical_velocity_delta, b.vertical_velocity_delta) &&
           a.attitude_time_us == b.attitude_time_us && a.position_time_us == b.position_time_us &&
           a.velocity_time_us == b.velocity_time_us && a.height_time_us == b.height_time_us &&
           a.vertical_velocity_time_us == b.vertical_velocity_time_us && a.attitude_count == b.attitude_count &&
           a.position_count == b.position_count && a.velocity_count == b.velocity_count &&
           a.height_count == b.height_count && a.vertical_velocity_count == b.vertical_velocity_count &&
           a.odometry_count == b.odometry_count;
}
} // namespace snapshot_proof

namespace formal_eskf::runtime
{
// Only the capability policy is abstracted. Its result is unconstrained; the
// snapshot must forward it unchanged at the caller's assessment clock. Its
// read-only producer contract remains an explicit T-41 composition dependency.
template <> InsCapabilities session_proof::Session::capabilities(std::uint64_t now) const
{
    __ESBMC_assert(this == snapshot_proof::expected_owner && now == snapshot_proof::capture_time &&
                       snapshot_proof::capability_calls++ == 0,
                   "Diagnostic snapshot assesses capabilities once on the actual owner at the capture clock");
    return snapshot_proof::supplied_capabilities;
}
} // namespace formal_eskf::runtime

namespace snapshot_proof
{
void prepare(Session & owner, std::uint64_t now, Capabilities const & capabilities)
{
    expected_owner = &owner;
    capture_time = now;
    supplied_capabilities = capabilities;
    capability_calls = 0;
}

void check(Session & owner, std::uint64_t now, Capabilities const & capabilities)
{
    prepare(owner, now, capabilities);
    auto const view = owner.diagnostics(now);
    auto const & s = owner;
    __ESBMC_assert(capability_calls == 1 && same(view.capabilities, capabilities),
                   "Snapshot forwards the complete capability producer result without reclassifying it");
    __ESBMC_assert(
        view.local_scalar_bits == 64 && view.geographic_scalar_bits == 64 &&
            view.zero_velocity_enabled == bool(ESKF_ZUPT) && view.session_id == s.m_session_id &&
            view.capture_time_us == now && view.output_time_us == s.m_output.m_current.time_us &&
            view.covariance_time_us == s.m_covariance_time_us && view.completed_fusion_us == s.m_completed_fusion_us &&
            view.frame_epoch == s.m_frame_epoch && view.evaluations == s.m_evaluation_order &&
            view.predictions == s.m_prediction_attempts && view.output_predictions == s.m_output_prediction_attempts &&
            view.faults == s.m_fault_count && view.imu_admissions == s.m_imu_admissions &&
            view.imu_rejections == s.m_imu_rejections && view.imu_raw_time_us == s.m_imu_raw_time_us &&
            view.imu_arrival_time_us == s.m_imu_arrival_time_us &&
            view.lag_us == (view.output_time_us >= s.m_time_us ? view.output_time_us - s.m_time_us : 0),
        "Snapshot retains distinct session, capture, raw, arrival, output and covariance epochs and counters");
    auto const & c = view.configuration;
    auto const & configured = s.m_configuration;
    __ESBMC_assert(c.id == configured.id && c.revision == configured.revision &&
                       c.controls_revision == configured.controls_revision &&
                       c.controls_after_fusion_us == configured.controls_after_fusion_us &&
                       c.rejections == configured.rejections && c.error == configured.error &&
                       c.ready == (s.m_configured && s.m_parameters_valid && !s.m_fault) &&
                       c.frozen == (s.m_time_us != 0),
                   "Snapshot retains configuration identity and computes only its existing readiness/frozen view");
    __ESBMC_assert(same(view.accelerometer_stability, s.m_accelerometer_stability.m_state) &&
                       same(view.gyroscope_stability, s.m_gyroscope_stability.m_state) &&
                       same(view.zero_velocity, s.m_zero_velocity.m_state),
                   "Snapshot forwards complete qualification and stationary-update evidence");
    __ESBMC_assert(session_proof::same_source(view.imu_source, s.m_diagnostic_imu_source) &&
                       session_proof::same_source(view.gravity_source, s.m_gravity_source) &&
                       view.imu_admission == s.m_imu_admission &&
                       view.covariance_available == (s.m_initialized && !s.m_fault),
                   "Snapshot keeps source identity and covariance availability distinct");
    for (unsigned i = 0; i < 15; ++i)
    {
        __ESBMC_assert(diagnostic_proof::same(view.covariance_diagonal[i], s.m_initialized ? s.m_covariance(i, i) : 0.),
                       "Snapshot exposes only the delayed diagonal and leaves uninitialized covariance unavailable");
    }
    __ESBMC_assert(view.imu_entries == s.m_imu_history.m_samples.entries() &&
                       view.imu_capacity == s.m_imu_history.m_configuration.imu_length &&
                       view.observation_entries[0] == s.m_observations.m_gnss.entries() &&
                       view.observation_entries[1] == s.m_observations.m_magnetic.entries() &&
                       view.observation_entries[2] == s.m_observations.m_barometer.entries() &&
                       view.observation_capacity[0] == s.m_observations.m_gnss.get_length() &&
                       view.observation_capacity[1] == s.m_observations.m_magnetic.get_length() &&
                       view.observation_capacity[2] == s.m_observations.m_barometer.get_length(),
                   "Snapshot reports actual history occupancy and configured active capacities");
    __ESBMC_assert(view.initialized == s.m_initialized && view.fault == s.m_fault &&
                       view.output_ready == s.m_output.ready() &&
                       view.gravity_supported == session_proof::Layout::gravity_aiding &&
                       view.gravity_enabled == s.m_gravity_enabled &&
                       view.gravity_clipping_available == s.m_gravity_clipping_available &&
                       view.barometer_supported == session_proof::Layout::barometer_aiding && view.phase == s.m_phase &&
                       view.failure_operation == s.m_failure_operation && view.failure_status == s.m_failure_status &&
                       view.history_fault == s.m_imu_history.fault(),
                   "Snapshot reports current support, phase and fault provenance without advancing them");
    for (unsigned i = 0; i < 6; ++i)
    {
        diagnostic_proof::check_same(view.groups[i], s.m_reports[i], "Snapshot preserves every diagnostic group field");
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(reporting_proof::same(view.inputs[i], s.m_admissions[i]),
                       "Snapshot preserves all source admission and selection evidence");
    }
    __ESBMC_assert(reporting_proof::same(view.gnss_quality_epoch, s.m_gnss_quality_epoch) &&
                       reporting_proof::same(view.gnss_quality, s.m_diagnostic_gnss_quality) &&
                       view.gnss_quality_evaluated == s.m_gnss_quality_evaluated &&
                       view.gnss_selection == s.m_gnss_selection &&
                       view.gnss_consumed_time_us == s.m_gnss.sample_time_us &&
                       reporting_proof::same(view.magnetic_quality_epoch, s.m_magnetic_quality_epoch) &&
                       reporting_proof::same(view.magnetic_quality, s.m_diagnostic_magnetic_quality) &&
                       view.magnetic_quality_evaluated == s.m_magnetic_quality_evaluated &&
                       view.magnetic_consumed_time_us == s.m_magnetic.sample_time_us,
                   "Snapshot does not retimestamp qualification evidence using a consumed watermark");
    __ESBMC_assert(view.gnss_checks == s.m_gnss.quality_parameters.enabled_checks &&
                       view.gnss_fusion.horizontal_position == s.m_gnss_fusion.horizontal_position &&
                       view.gnss_fusion.height == s.m_gnss_fusion.height &&
                       view.gnss_fusion.velocity == s.m_gnss_fusion.velocity &&
                       view.gnss_motion.in_air == s.m_gnss_quality_motion.in_air &&
                       view.gnss_motion.vehicle_at_rest == s.m_gnss_quality_motion.vehicle_at_rest &&
                       same(view.gnss, s.m_gnss.lifecycle.m_state) &&
                       same(view.magnetic, s.m_magnetic.lifecycle.m_state),
                   "Snapshot reports policy configuration and lifecycle state separately");
    for (unsigned i = 0; i < 2; ++i)
    {
        auto const & source = s.m_height_aiding.session(i == 0 ? Session::height_type::Source::barometer
                                                               : Session::height_type::Source::gnss);
        __ESBMC_assert(view.height[i].active == source.active && view.height[i].fault == source.fault &&
                           view.height[i].stop_reason == source.stop_reason,
                       "Snapshot forwards both independent height-source states");
    }
    __ESBMC_assert(view.height_reference == s.m_height_aiding.reference() &&
                       view.gravity_conditions.status == s.m_gravity_conditions.status &&
                       view.gravity_conditions.active == s.m_gravity_conditions.active &&
                       view.gravity_conditions.sample_eligible == s.m_gravity_conditions.sample_eligible &&
                       same(view.resets, s.m_resets),
                   "Snapshot retains height authority, gravity permission and complete reset accounting");
    // The pinned direct profile disables ground effect; its report is explicitly unsupported.
    auto const & g = view.ground_effect;
    __ESBMC_assert(!view.ground_effect_supported && view.ground_effect_entries == 0 &&
                       view.ground_effect_capacity == 0 && view.ground_effect_hold_us == 0 &&
                       diagnostic_proof::same(view.ground_effect_deadzone_m, 0.) && g.event.time_us == 0 &&
                       g.event.land_time_us == 0 && g.event.vehicle_time_us == 0 && g.event.half_period_us == 0 &&
                       g.event.sources == 0 && g.event.in_air && !g.event.fixed_wing && !g.event.request &&
                       g.evaluation_time_us == 0 && g.adoption_time_us == 0 && g.last_detection_us == 0 && !g.active &&
                       view.ground_effect_counts.admitted == 0 && view.ground_effect_counts.rejected == 0 &&
                       view.ground_effect_counts.rate_rejected == 0 && view.ground_effect_counts.overwritten == 0 &&
                       view.ground_effect_counts.expired == 0 && view.ground_effect_counts.superseded == 0 &&
                       view.ground_effect_counts.selected == 0,
                   "Disabled ground effect reports unsupported defaults");
}
} // namespace snapshot_proof

void verify_session_reporting_snapshot(session_proof::Session owner, std::uint64_t now,
                                       snapshot_proof::Capabilities capabilities)
{
    snapshot_proof::check(owner, now, capabilities);
}
