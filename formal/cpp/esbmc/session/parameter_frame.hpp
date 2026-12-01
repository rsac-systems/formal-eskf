// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "geographic_frame.hpp"

namespace construction_proof
{
using geographic_frame_proof::same;
using session_proof::Scalar;
using session_proof::Session;

// Typed leaf comparisons: preserve signed zero and NaN classification. Padding
// and NaN payloads are not part of the profile-copy contract. Pure field
// comparisons accumulate unsigned 0/1 results without symbolic branch expansion.
inline unsigned same_settings(formal_eskf::runtime::InsSettings<Scalar> const & a,
                              formal_eskf::runtime::InsSettings<Scalar> const & b)
{
    return same(a.bias_limits.accelerometer, b.bias_limits.accelerometer) &
           same(a.bias_limits.gyroscope, b.bias_limits.gyroscope) & same(a.projection_radius_m, b.projection_radius_m) &
           same(a.gnss.gate_sigma, b.gnss.gate_sigma) &
           same(a.gnss.maximum_position_noise_m, b.gnss.maximum_position_noise_m) &
           same(a.gnss.minimum_position_noise_m, b.gnss.minimum_position_noise_m) &
           same(a.gnss.minimum_velocity_noise_m_s, b.gnss.minimum_velocity_noise_m_s) &
           same(a.gnss.vertical_variance_multiplier, b.gnss.vertical_variance_multiplier) &
           same(a.height.barometer_variance, b.height.barometer_variance) &
           same(a.height.minimum_gnss_noise_m, b.height.minimum_gnss_noise_m) &
           same(a.imu.faulty_specific_force_variance, b.imu.faulty_specific_force_variance) &
           same(a.imu.interval_history_weight, b.imu.interval_history_weight) &
           same(a.imu.interval_sample_weight, b.imu.interval_sample_weight) &
           same(a.imu.maximum_interval_ratio, b.imu.maximum_interval_ratio) &
           same(a.imu.minimum_interval_ratio, b.imu.minimum_interval_ratio) &
           same(a.imu.nominal_interval_s, b.imu.nominal_interval_s) &
           same(a.magnetic.acceleration_limit_m_s2, b.magnetic.acceleration_limit_m_s2) &
           same(a.magnetic.field.strength_tolerance, b.magnetic.field.strength_tolerance) &
           same(a.magnetic.field.inclination_tolerance, b.magnetic.field.inclination_tolerance) &
           same(a.magnetic.field.heading_tolerance, b.magnetic.field.heading_tolerance) &
           same(a.magnetic.field.minimum_horizontal_field, b.magnetic.field.minimum_horizontal_field) &
           same(a.magnetic.gate_sigma, b.magnetic.gate_sigma) &
           same(a.magnetic.heading_noise_rad, b.magnetic.heading_noise_rad) &
           same(a.magnetic.maximum_heading_variance, b.magnetic.maximum_heading_variance) &
           same(a.magnetic.noise_variance, b.magnetic.noise_variance) &
           same(a.origin.datum_maximum_distance_m, b.origin.datum_maximum_distance_m) &
           same(a.origin.maximum_angle_rad, b.origin.maximum_angle_rad) &
           same(a.origin.maximum_distance_m, b.origin.maximum_distance_m) &
           same(a.origin.maximum_height_m, b.origin.maximum_height_m) &
           same(a.origin.maximum_latitude_deg, b.origin.maximum_latitude_deg) &
           same(a.origin.maximum_speed_m_s, b.origin.maximum_speed_m_s) &
           same(a.origin.minimum_height_m, b.origin.minimum_height_m) &
           same(a.origin.trigger_angle_rad, b.origin.trigger_angle_rad) &
           same(a.origin.trigger_distance_m, b.origin.trigger_distance_m) &
           same(a.output.attitude_reset_resolution, b.output.attitude_reset_resolution) &
           same(a.output.position_reset_resolution_m, b.output.position_reset_resolution_m) &
           same(a.output.velocity_reset_resolution_m_s, b.output.velocity_reset_resolution_m_s) &
           (a.gnss.context_maximum_age_us == b.gnss.context_maximum_age_us) &
           (a.gnss.maximum_sample_age_us == b.gnss.maximum_sample_age_us) &
           (a.gnss.maximum_aiding_age_us == b.gnss.maximum_aiding_age_us) &
           (a.gnss.timing.horizontal_timeout_us == b.gnss.timing.horizontal_timeout_us) &
           (a.gnss.timing.height_data_timeout_us == b.gnss.timing.height_data_timeout_us) &
           (a.gnss.timing.height_fusion_timeout_us == b.gnss.timing.height_fusion_timeout_us) &
           (a.height.context_maximum_age_us == b.height.context_maximum_age_us) &
           (a.height.ground_effect_timeout_us == b.height.ground_effect_timeout_us) &
           (a.imu.rest_maximum_age_us == b.imu.rest_maximum_age_us) &
           (a.magnetic.checks.strength == b.magnetic.checks.strength) &
           (a.magnetic.checks.inclination == b.magnetic.checks.inclination) &
           (a.magnetic.checks.require_reference == b.magnetic.checks.require_reference) &
           (a.magnetic.context_maximum_age_us == b.magnetic.context_maximum_age_us) &
           (a.magnetic.maximum_heading_age_us == b.magnetic.maximum_heading_age_us) &
           (a.magnetic.timing.health_time_us == b.magnetic.timing.health_time_us) &
           (a.magnetic.timing.maximum_interval_us == b.magnetic.timing.maximum_interval_us) &
           (a.magnetic.timing.fusion_timeout_us == b.magnetic.timing.fusion_timeout_us) &
           (a.origin.datum_maximum_age_us == b.origin.datum_maximum_age_us) &
           (a.origin.minimum_interval_us == b.origin.minimum_interval_us) &
           (a.origin.retry_interval_us == b.origin.retry_interval_us) &
           (a.aiding.current_age_us == b.aiding.current_age_us) & (a.aiding.maximum_age_us == b.aiding.maximum_age_us) &
           (a.output.dead_reckoning_age_us == b.output.dead_reckoning_age_us) &
           (a.output.maximum_age_us == b.output.maximum_age_us);
}

inline unsigned same_continuity(Session::continuity_type::Parameters const & a,
                                Session::continuity_type::Parameters const & b)
{
    return same(a.position_variance_limit, b.position_variance_limit) &
           same(a.velocity_variance_limit, b.velocity_variance_limit) &
           same(a.heading_variance_limit, b.heading_variance_limit) &
           same(a.heading_noise_variance, b.heading_noise_variance) & same(a.velocity_limit, b.velocity_limit) &
           same(a.bias_direction_cosine, b.bias_direction_cosine) & (a.heading_interval_us == b.heading_interval_us);
}

inline unsigned same_quality(formal_eskf::runtime::GnssQualityParameters<Scalar> const & a,
                             formal_eskf::runtime::GnssQualityParameters<Scalar> const & b)
{
    return same(a.maximum_pdop, b.maximum_pdop) & same(a.maximum_horizontal_accuracy, b.maximum_horizontal_accuracy) &
           same(a.maximum_vertical_accuracy, b.maximum_vertical_accuracy) &
           same(a.maximum_speed_accuracy, b.maximum_speed_accuracy) &
           same(a.maximum_horizontal_drift, b.maximum_horizontal_drift) &
           same(a.maximum_vertical_drift, b.maximum_vertical_drift) & same(a.velocity_limit, b.velocity_limit) &
           (a.minimum_satellites == b.minimum_satellites) & (a.minimum_health_time_us == b.minimum_health_time_us) &
           (a.enabled_checks.satellites == b.enabled_checks.satellites) &
           (a.enabled_checks.pdop == b.enabled_checks.pdop) &
           (a.enabled_checks.horizontal_accuracy == b.enabled_checks.horizontal_accuracy) &
           (a.enabled_checks.vertical_accuracy == b.enabled_checks.vertical_accuracy) &
           (a.enabled_checks.speed_accuracy == b.enabled_checks.speed_accuracy) &
           (a.enabled_checks.horizontal_drift == b.enabled_checks.horizontal_drift) &
           (a.enabled_checks.vertical_drift == b.enabled_checks.vertical_drift) &
           (a.enabled_checks.horizontal_speed == b.enabled_checks.horizontal_speed) &
           (a.enabled_checks.vertical_speed == b.enabled_checks.vertical_speed) &
           (a.enabled_checks.spoofed == b.enabled_checks.spoofed);
}

inline unsigned same_bias_learning(Session::bias_learning_type::Parameters const & a,
                                   Session::bias_learning_type::Parameters const & b)
{
    return same(a.maximum_specific_force, b.maximum_specific_force) &
           same(a.maximum_angular_rate, b.maximum_angular_rate) & same(a.decay_time_constant, b.decay_time_constant) &
           (a.accelerometer_enabled == b.accelerometer_enabled) & (a.gyroscope_enabled == b.gyroscope_enabled);
}

inline unsigned same_observation_timing(formal_eskf::runtime::ObservationTiming const & a,
                                        formal_eskf::runtime::ObservationTiming const & b)
{
    return same(a.interval_history_weight, b.interval_history_weight) &
           same(a.interval_sample_weight, b.interval_sample_weight) & (a.maximum_age_us == b.maximum_age_us) &
           (a.gnss_spacing_us == b.gnss_spacing_us) & (a.magnetic_spacing_us == b.magnetic_spacing_us) &
           (a.barometer_spacing_us == b.barometer_spacing_us) & imu_proof::same_timing(a.imu, b.imu);
}

inline unsigned same_height(Session::height_type::Parameters const & a, Session::height_type::Parameters const & b)
{
    return same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) & (a.fusion_timeout_us == b.fusion_timeout_us) &
           same(a.minimum_altitude_m, b.minimum_altitude_m) & same(a.maximum_altitude_m, b.maximum_altitude_m) &
           (a.barometer_timeout_us == b.barometer_timeout_us) & (a.gnss_timeout_us == b.gnss_timeout_us) &
           (a.barometer_maximum_age_us == b.barometer_maximum_age_us) &
           (a.gnss_maximum_age_us == b.gnss_maximum_age_us) & same(a.barometer_lpf_gain, b.barometer_lpf_gain) &
           (a.barometer_warmup_samples == b.barometer_warmup_samples) &
           same(a.reset_velocity_variance, b.reset_velocity_variance) &
           same(a.maximum_aided_gnss_variance, b.maximum_aided_gnss_variance) &
           same(a.ground_effect_deadzone_m, b.ground_effect_deadzone_m) & same(a.gate_sigma, b.gate_sigma) &
           same(a.bias.initial_maximum_variance, b.bias.initial_maximum_variance) &
           same(a.bias.initial_interval_s, b.bias.initial_interval_s) & same(a.bias.offset_ratio, b.bias.offset_ratio) &
           same(a.bias.offset_duration_s, b.bias.offset_duration_s) &
           same(a.bias.process_variance_density, b.bias.process_variance_density) &
           same(a.bias.offset_variance_multiplier, b.bias.offset_variance_multiplier) &
           same(a.bias.minimum_variance, b.bias.minimum_variance) &
           same(a.bias.measurement_variance_floor, b.bias.measurement_variance_floor) &
           same(a.bias.gate_squared, b.bias.gate_squared) &
           same(a.bias.ratio_filter_time_s, b.bias.ratio_filter_time_s) &
           same(a.bias_limits.accelerometer, b.bias_limits.accelerometer) &
           same(a.bias_limits.gyroscope, b.bias_limits.gyroscope) &
           (a.zero_velocity_on_barometer_reset == b.zero_velocity_on_barometer_reset);
}

inline unsigned same_output(formal_eskf::runtime::OutputParameters const & a,
                            formal_eskf::runtime::OutputParameters const & b)
{
    return same(a.gravity_m_s2, b.gravity_m_s2) & same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) &
           same(a.quaternion_squared_norm_tolerance, b.quaternion_squared_norm_tolerance) &
           same(a.minimum_interval_s, b.minimum_interval_s) & same(a.maximum_interval_s, b.maximum_interval_s) &
           same(a.nominal_interval_s, b.nominal_interval_s) &
           same(a.velocity_time_constant_s, b.velocity_time_constant_s) &
           same(a.position_time_constant_s, b.position_time_constant_s) &
           same(a.interval_history_weight, b.interval_history_weight) &
           same(a.interval_sample_weight, b.interval_sample_weight) &
           same(a.attitude_tracking_gain, b.attitude_tracking_gain) &
           same(a.integral_tracking_gain, b.integral_tracking_gain) &
           same(a.aggregate_limits.raw_angle_rad, b.aggregate_limits.raw_angle_rad) &
           same(a.aggregate_limits.corrected_angle_rad, b.aggregate_limits.corrected_angle_rad) &
           imu_proof::same_timing(a.timing, b.timing);
}

inline unsigned same_noise(formal_eskf::configuration::Ins::ProcessNoise<session_proof::Backend> const & a,
                           formal_eskf::configuration::Ins::ProcessNoise<session_proof::Backend> const & b)
{
    unsigned equal = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal = equal & same(a.specific_force_variance(axis), b.specific_force_variance(axis)) &
                same(a.angular_rate_variance(axis), b.angular_rate_variance(axis)) &
                same(a.accelerometer_bias_random_walk_variance_density(axis),
                     b.accelerometer_bias_random_walk_variance_density(axis)) &
                same(a.gyroscope_bias_random_walk_variance_density(axis),
                     b.gyroscope_bias_random_walk_variance_density(axis));
    }
    return equal;
}

inline unsigned same_estimator(Session::types_type::parameter_type const & a,
                               Session::types_type::parameter_type const & b)
{
    unsigned equal = same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) &
                     same(a.quaternion_squared_norm_tolerance, b.quaternion_squared_norm_tolerance) &
                     same(a.dt_min, b.dt_min) & same(a.dt_max, b.dt_max) & same_noise(a.process_noise, b.process_noise);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal = equal & same(a.gravity_n(axis), b.gravity_n(axis));
    }
    return equal;
}

inline unsigned same_accumulation(Session::Accumulation const & a, Session::Accumulation const & b)
{
    unsigned const fields =
        (a.input.producer == b.input.producer) & same(a.input.target_interval_s, b.input.target_interval_s) &
        same(a.input.minimum_quaternion_norm, b.input.minimum_quaternion_norm) &
        same(a.input.maximum_angle_rad, b.input.maximum_angle_rad) &
        (a.input.minimum_period_us == b.input.minimum_period_us) &
        (a.input.maximum_period_us == b.input.maximum_period_us) &
        (a.input.maximum_duration_us == b.input.maximum_duration_us) &
        (a.input.maximum_window_skew_us == b.input.maximum_window_skew_us) &
        (a.input.maximum_endpoint_skew_us == b.input.maximum_endpoint_skew_us) &
        (a.input.maximum_aggregate_window_skew_us == b.input.maximum_aggregate_window_skew_us) &
        (a.input.maximum_aggregate_endpoint_skew_us == b.input.maximum_aggregate_endpoint_skew_us) &
        imu_proof::same_timing(a.timing, b.timing) & same(a.limits.raw_angle_rad, b.limits.raw_angle_rad) &
        same(a.limits.corrected_angle_rad, b.limits.corrected_angle_rad) &
        (a.effective_noise.has_value() == b.effective_noise.has_value());
    return fields && (!a.effective_noise.has_value() || same_noise(*a.effective_noise, *b.effective_noise));
}

inline unsigned same_profile(Session::Parameters const & a, Session::Parameters const & b)
{
    auto const & am = a.barometer_model;
    auto const & bm = b.barometer_model;
    auto const & al = a.barometer_sensor;
    auto const & bl = b.barometer_sensor;
    return (a.session_id == b.session_id) & (a.configuration_id == b.configuration_id) &
           same_settings(a.settings, b.settings) &
           same(a.geographic_precision.position_m, b.geographic_precision.position_m) &
           same(a.geographic_precision.rotation, b.geographic_precision.rotation) &
           same_estimator(a.estimator, b.estimator) & same_accumulation(a.accumulation, b.accumulation) &
           startup_proof::same_parameters(a.startup, b.startup) & same_continuity(a.continuity, b.continuity) &
           same_observation_timing(a.observation_timing, b.observation_timing) & same_output(a.output, b.output) &
           same_height(a.height, b.height) & same_bias_learning(a.bias_learning, b.bias_learning) &
           same_quality(a.gnss_quality, b.gnss_quality) &
           (a.gnss_fusion.horizontal_position == b.gnss_fusion.horizontal_position) &
           (a.gnss_fusion.height == b.gnss_fusion.height) & (a.gnss_fusion.velocity == b.gnss_fusion.velocity) &
           (a.magnetic_lookup_interval_us == b.magnetic_lookup_interval_us) &
           same(am.reference_pressure_pa, bm.reference_pressure_pa) &
           same(am.reference_temperature_k, bm.reference_temperature_k) &
           same(am.lapse_rate_k_per_m, bm.lapse_rate_k_per_m) & same(am.gas_constant, bm.gas_constant) &
           same(am.gravity_m_s2, bm.gravity_m_s2) & same(am.minimum_altitude_m, bm.minimum_altitude_m) &
           same(am.maximum_altitude_m, bm.maximum_altitude_m) & same(al.minimum_pressure_pa, bl.minimum_pressure_pa) &
           same(al.maximum_pressure_pa, bl.maximum_pressure_pa) & same(al.minimum_altitude_m, bl.minimum_altitude_m) &
           same(al.maximum_altitude_m, bl.maximum_altitude_m);
}

} // namespace construction_proof
