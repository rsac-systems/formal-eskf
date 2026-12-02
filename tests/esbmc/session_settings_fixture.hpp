// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "../../formal/cpp/esbmc/session/settings_frame.hpp"

namespace settings_owner_controls
{
using session_proof::Session;

template <typename Scope = settings_owner_proof::AllOwners> void populate(Session & owner)
{
    if constexpr (Scope::startup)
    {
        owner.m_startup.m_ready = true;
    }
    if constexpr (Scope::continuity)
    {
        owner.m_continuity.m_state.velocity_limits = 19;
    }
    if constexpr (Scope::origin)
    {
        owner.m_origin.height_ellipsoid_m = 23.;
    }
    if constexpr (Scope::navigation_frame)
    {
        owner.m_navigation_frame.m_candidate.covariance(14, 14) = 29.;
    }
    if constexpr (Scope::height_datum)
    {
        owner.m_height_datum.m_time_us = 31;
    }
    if constexpr (Scope::origin_control)
    {
        owner.m_origin_control.output_axes(2, 1) = 37.;
    }

    if constexpr (Scope::tilt_alignment)
    {
        owner.m_tilt_alignment.m_variance = 41.;
    }
    if constexpr (Scope::gravity)
    {
        owner.m_gravity.sampler.m_delta_velocity(2) = 43.;
    }
    if constexpr (Scope::bias_learning)
    {
        owner.m_bias_learning.m_angular_rate_peak = 47.;
    }
    if constexpr (Scope::accelerometer_stability)
    {
        owner.m_accelerometer_stability.m_state.anchor(2) = 53.;
    }
    if constexpr (Scope::gyroscope_stability)
    {
        owner.m_gyroscope_stability.m_state.anchor(2) = 59.;
    }
    if constexpr (Scope::zero_velocity)
    {
        owner.m_zero_velocity.m_previous_rest = true;
    }
    if constexpr (Scope::bias_learning_result)
    {
        owner.m_bias_learning_result.bias_update.gyroscope[2] = true;
    }
    if constexpr (Scope::vertical_health)
    {
        owner.m_vertical_health.m_state.last_update_time_us = 61;
    }

    if constexpr (Scope::imu_context)
    {
        owner.m_imu_context.time_us = 67;
    }
    if constexpr (Scope::barometer)
    {
        owner.m_barometer.sample.altitude_m = 71.;
    }
    if constexpr (Scope::height_aiding)
    {
        owner.m_height_aiding.m_sessions[1].bias.value = 73.;
    }
    if constexpr (Scope::barometric)
    {
        owner.m_barometric.m_maximum_altitude_m = 79.;
    }
    if constexpr (Scope::ground_effect)
    {
        owner.m_ground_effect.m_history.m_samples[0].time_us = 83;
    }
    if constexpr (Scope::magnetic)
    {
        owner.m_magnetic.corrections = 89;
    }
    if constexpr (Scope::magnetic_model)
    {
        owner.m_magnetic_model.m_lookup_count = 97;
    }
    if constexpr (Scope::gnss)
    {
        owner.m_gnss.velocity_test_ratios(2) = 101.;
    }

    if constexpr (Scope::resets)
    {
        owner.m_resets.odometry_count = 103;
    }
    if constexpr (Scope::innovations)
    {
        owner.m_innovations.clear_height = true;
    }
    if constexpr (Scope::context)
    {
        owner.m_context.land.time_us = 107;
    }
    if constexpr (Scope::model_request)
    {
        owner.m_model_request.origin_longitude_deg = 109.;
    }
    if constexpr (Scope::diagnostic_imu_source)
    {
        owner.m_diagnostic_imu_source.gyroscope_calibration = 5;
    }
    if constexpr (Scope::gravity_source)
    {
        owner.m_gravity_source.gyroscope_calibration = 7;
    }
    if constexpr (Scope::reports)
    {
        owner.m_reports[5].counts.reset_failures = 113;
    }
    if constexpr (Scope::admissions)
    {
        owner.m_admissions[2].overflow = true;
    }
    if constexpr (Scope::gnss_quality_epoch)
    {
        owner.m_gnss_quality_epoch.calibration_count = 11;
    }
    if constexpr (Scope::magnetic_quality_epoch)
    {
        owner.m_magnetic_quality_epoch.calibration_count = 13;
    }
    if constexpr (Scope::diagnostic_magnetic_quality)
    {
        owner.m_diagnostic_magnetic_quality.heading_error = 127.;
    }
    if constexpr (Scope::diagnostic_gnss_quality)
    {
        owner.m_diagnostic_gnss_quality.last_pass_us = 131;
    }
    if constexpr (Scope::gnss_quality_motion)
    {
        owner.m_gnss_quality_motion.in_air = true;
    }
    if constexpr (Scope::gravity_conditions)
    {
        owner.m_gravity_conditions.sample_eligible = true;
    }
    if constexpr (Scope::filtered_imu_source)
    {
        owner.m_filtered_imu_source.gyroscope_calibration = 17;
    }
    if constexpr (Scope::imu_source_changes)
    {
        owner.m_imu_source_changes.gyroscope_time_us = 137;
    }
    if constexpr (Scope::pending_magnetic)
    {
        owner.m_pending_magnetic.field_b(2) = 139.;
    }
    if constexpr (Scope::pending_conditions)
    {
        owner.m_pending_conditions.heading_aligned = true;
    }

    if constexpr (Scope::height_datum)
    {
        owner.m_height_datum.m_separation = -0.;
    }

    if constexpr (Scope::bias_learning)
    {
        owner.m_bias_learning.m_specific_force_peak = std::numeric_limits<double>::quiet_NaN();
    }

    if constexpr (Scope::gnss)
    {
        owner.m_gnss.input.sample.velocity_n(2) = -0.;
    }

    if constexpr (Scope::reports)
    {
        owner.m_reports[5].test_ratio[2] = std::numeric_limits<double>::quiet_NaN();
    }
}

#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
inline void populate_history(Session & owner)
{
    for (unsigned slot : {0U, 63U})
    {
        owner.m_imu_history.m_samples.m_samples[slot].time_us = 151 + slot;
        owner.m_imu_history.m_samples.m_samples[slot].sample.delta_angle_b(1) =
            std::numeric_limits<double>::quiet_NaN();
        owner.m_output.m_history.m_samples[slot].p_n(2) = 157 + slot;
        owner.m_output.m_staged[slot].p_n(1) = 163 + slot;
        owner.m_output.m_staged[slot].v_n(0) = -0.;
    }
    for (unsigned slot : {0U, 127U})
    {
        owner.m_observations.m_barometer.m_samples[slot].sample.altitude_m = 167 + slot;
        owner.m_observations.m_context.m_samples[slot].vehicle_time_us = 173 + slot;
    }
    owner.m_observations.m_gnss.m_samples[15].sample.stamp.time_us = 179;
    owner.m_observations.m_magnetic.m_samples[63].sample.field_b(2) = 181;
}
#endif

} // namespace settings_owner_controls
