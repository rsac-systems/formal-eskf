// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "../initialization/support.hpp"
#define private public
#include <formal_eskf/runtime/sensors/imu/imu.hpp>
#undef private
#include "geographic_frame.hpp"

namespace settings_owner_proof
{
static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect);

// Typed projections compare values rather than padding. Use local append
// cursors, as in geographic_frame.hpp, so the verifier can resolve each access
// without tracking mutable counter members through hundreds of calls.
template <unsigned Reals, unsigned Ordinals> struct Snapshot
{
    double values[Reals]{};
    std::uint64_t ordinals[Ordinals]{};

    bool same(Snapshot const & before) const
    {
        unsigned equal = 1;
        for (unsigned cell = 0; cell < Reals; ++cell)
        {
            equal &= geographic_frame_proof::same(values[cell], before.values[cell]);
        }
        for (unsigned cell = 0; cell < Ordinals; ++cell)
        {
            equal &= ordinals[cell] == before.ordinals[cell];
        }
        return equal;
    }
};

template <typename T> std::uint64_t ordinal_value(T value)
{
    static_assert(std::is_integral_v<T> || std::is_enum_v<T>);
    static_assert(sizeof(T) <= sizeof(std::uint64_t));
    return static_cast<std::uint64_t>(value);
}

// Caller frames may omit a complete participant only when its matching
// producer frame is an explicit composition dependency. Default retains all.
struct AllOwners
{
    static constexpr bool startup = true;
    static constexpr bool continuity = true;
    static constexpr bool origin = true;
    static constexpr bool navigation_frame = true;
    static constexpr bool height_datum = true;
    static constexpr bool origin_control = true;
    static constexpr bool tilt_alignment = true;
    static constexpr bool gravity = true;
    static constexpr bool bias_learning = true;
    static constexpr bool accelerometer_stability = true;
    static constexpr bool gyroscope_stability = true;
    static constexpr bool zero_velocity = true;
    static constexpr bool bias_learning_result = true;
    static constexpr bool vertical_health = true;
    static constexpr bool imu_context = true;
    static constexpr bool barometer = true;
    static constexpr bool height_aiding = true;
    static constexpr bool barometric = true;
    static constexpr bool ground_effect = true;
    static constexpr bool magnetic = true;
    static constexpr bool magnetic_heading = true;
    static constexpr bool magnetic_model = true;
    static constexpr bool gnss = true;
    static constexpr bool resets = true;
    static constexpr bool innovations = true;
    static constexpr bool navigation_innovations = true;
    static constexpr bool context = true;
    static constexpr bool model_request = true;
    static constexpr bool diagnostic_imu_source = true;
    static constexpr bool gravity_source = true;
    static constexpr bool reports = true;
    static constexpr bool admissions = true;
    static constexpr bool gnss_quality_epoch = true;
    static constexpr bool magnetic_quality_epoch = true;
    static constexpr bool diagnostic_magnetic_quality = true;
    static constexpr bool diagnostic_gnss_quality = true;
    static constexpr bool gnss_quality_motion = true;
    static constexpr bool gravity_conditions = true;
    static constexpr bool filtered_imu_source = true;
    static constexpr bool imu_source_changes = true;
    static constexpr bool pending_magnetic = true;
    static constexpr bool pending_conditions = true;
};

using NavigationSnapshot = Snapshot<393, 25>;

template <typename Scope = AllOwners> void capture(session_proof::Session const & owner, NavigationSnapshot & snapshot)
{
    auto * next_real = snapshot.values;
    auto * next_ordinal = snapshot.ordinals;

    if constexpr (Scope::startup)
    {
        *next_real++ = owner.m_startup.m_parameters.gravity;
        *next_real++ = owner.m_startup.m_parameters.minimum_force_ratio;
        *next_real++ = owner.m_startup.m_parameters.maximum_force_ratio;
        *next_real++ = owner.m_startup.m_parameters.maximum_angular_rate;
        *next_real++ = owner.m_startup.m_parameters.filter_time_constant;
        *next_real++ = owner.m_startup.m_parameters.minimum_interval;
        *next_real++ = owner.m_startup.m_parameters.minimum_quaternion_norm;
        for (unsigned slot = 0; slot < 3; ++slot)
        {
            *next_real++ = owner.m_startup.m_parameters.position_variance[slot];
        }
        for (unsigned slot = 0; slot < 3; ++slot)
        {
            *next_real++ = owner.m_startup.m_parameters.velocity_variance[slot];
        }
        *next_real++ = owner.m_startup.m_parameters.tilt_variance;
        *next_real++ = owner.m_startup.m_parameters.accelerometer_bias_variance;
        *next_real++ = owner.m_startup.m_parameters.gyroscope_bias_variance;
        geographic_frame_proof::append(owner.m_startup.m_filtered.specific_force_b, next_real);
        geographic_frame_proof::append(owner.m_startup.m_filtered.angular_rate_b, next_real);
        *next_ordinal++ = ordinal_value(owner.m_startup.m_collected);
        *next_ordinal++ = ordinal_value(owner.m_startup.m_ready);
    }
    else
    {
        next_real += 22;
        next_ordinal += 2;
    }

    if constexpr (Scope::continuity)
    {
        *next_real++ = owner.m_continuity.m_parameters.position_variance_limit;
        *next_real++ = owner.m_continuity.m_parameters.velocity_variance_limit;
        *next_real++ = owner.m_continuity.m_parameters.heading_variance_limit;
        *next_real++ = owner.m_continuity.m_parameters.heading_noise_variance;
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_parameters.heading_interval_us);
        *next_real++ = owner.m_continuity.m_parameters.velocity_limit;
        *next_real++ = owner.m_continuity.m_parameters.bias_direction_cosine;
        geographic_frame_proof::append(owner.m_continuity.m_state.position.m_axes, next_real);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.position.m_rank);
        geographic_frame_proof::append(owner.m_continuity.m_state.velocity.m_axes, next_real);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.velocity.m_rank);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.heading);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.epoch_us);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.translation_attempt_us);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.heading_attempt_us);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.frame_epoch);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.translation_updates);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.heading_updates);
        *next_ordinal++ = ordinal_value(owner.m_continuity.m_state.velocity_limits);
    }
    else
    {
        next_real += 24;
        next_ordinal += 11;
    }

    if constexpr (Scope::origin)
    {
        *next_real++ = owner.m_origin.projection.m_radius;
        *next_real++ = owner.m_origin.projection.m_latitude;
        *next_real++ = owner.m_origin.projection.m_longitude;
        *next_real++ = owner.m_origin.projection.m_sin_latitude;
        *next_real++ = owner.m_origin.projection.m_cos_latitude;
        *next_ordinal++ = ordinal_value(owner.m_origin.projection.m_time_us);
        *next_ordinal++ = ordinal_value(owner.m_origin.projection.m_initialized);
        *next_ordinal++ = ordinal_value(owner.m_origin.time_us);
        *next_real++ = owner.m_origin.altitude_msl_m;
        *next_real++ = owner.m_origin.height_ellipsoid_m;
    }
    else
    {
        next_real += 7;
        next_ordinal += 3;
    }

    if constexpr (Scope::navigation_frame)
    {
        geographic_frame_proof::append(owner.m_navigation_frame.m_working.m_origin_e, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_working.m_C_ne, next_real);
        *next_ordinal++ = ordinal_value(owner.m_navigation_frame.m_working.m_initialized);
        geographic_frame_proof::append(owner.m_navigation_frame.m_reference.m_origin_e, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_reference.m_C_ne, next_real);
        *next_ordinal++ = ordinal_value(owner.m_navigation_frame.m_reference.m_initialized);
        geographic_frame_proof::append(owner.m_navigation_frame.m_to_reference.rotation, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_to_reference.translation, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_next_reference.rotation, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_next_reference.translation, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.frame.m_origin_e, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.frame.m_C_ne, next_real);
        *next_ordinal++ = ordinal_value(owner.m_navigation_frame.m_candidate.frame.m_initialized);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.transform.rotation, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.transform.translation, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.rotation.coefficients(), next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.state.p_n, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.state.v_n, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.state.q_nb.coefficients(), next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.state.b_a, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.state.b_g, next_real);
        geographic_frame_proof::append(owner.m_navigation_frame.m_candidate.covariance, next_real);
        *next_ordinal++ = ordinal_value(owner.m_navigation_frame.m_generation);
        *next_ordinal++ = ordinal_value(owner.m_navigation_frame.m_prepared);
    }
    else
    {
        next_real += 317;
        next_ordinal += 5;
    }

    if constexpr (Scope::height_datum)
    {
        *next_real++ = owner.m_height_datum.m_separation;
        *next_ordinal++ = ordinal_value(owner.m_height_datum.m_time_us);
    }
    else
    {
        next_real += 1;
        next_ordinal += 1;
    }

    if constexpr (Scope::origin_control)
    {
        geographic_frame_proof::append(owner.m_origin_control.datum_frame.m_origin_e, next_real);
        geographic_frame_proof::append(owner.m_origin_control.datum_frame.m_C_ne, next_real);
        *next_ordinal++ = ordinal_value(owner.m_origin_control.datum_frame.m_initialized);
        *next_ordinal++ = ordinal_value(owner.m_origin_control.attempt_time_us);
        *next_ordinal++ = ordinal_value(owner.m_origin_control.success_time_us);
        geographic_frame_proof::append(owner.m_origin_control.output_axes, next_real);
        *next_real++ = owner.m_origin_control.relative_height_ellipsoid_m;
    }
    else
    {
        next_real += 22;
        next_ordinal += 3;
    }

    __ESBMC_assert(next_real == snapshot.values + 393 && next_ordinal == snapshot.ordinals + 25,
                   "Settings navigation snapshot includes the complete typed field allocation");
}

using InertialSnapshot = Snapshot<24, 64>;

template <typename Scope = AllOwners> void capture(session_proof::Session const & owner, InertialSnapshot & snapshot)
{
    auto * next_real = snapshot.values;
    auto * next_ordinal = snapshot.ordinals;

    if constexpr (Scope::tilt_alignment)
    {
        *next_real++ = owner.m_tilt_alignment.m_variance;
        *next_ordinal++ = ordinal_value(owner.m_tilt_alignment.m_aligned);
    }
    else
    {
        next_real += 1;
        next_ordinal += 1;
    }

    if constexpr (Scope::gravity)
    {
        geographic_frame_proof::append(owner.m_gravity.sampler.m_magnitude.m_filtered_specific_force_b, next_real);
        *next_ordinal++ = ordinal_value(owner.m_gravity.sampler.m_magnitude.m_initialized);
        geographic_frame_proof::append(owner.m_gravity.sampler.m_delta_velocity, next_real);
        *next_ordinal++ = ordinal_value(owner.m_gravity.sampler.m_interval_us);
        *next_ordinal++ = ordinal_value(owner.m_gravity.sampler.m_samples);
        *next_ordinal++ = ordinal_value(owner.m_gravity.sampler.m_clipping_mask);
        *next_real++ = owner.m_gravity.sampler.m_average_period_us;
        *next_ordinal++ = ordinal_value(owner.m_gravity.sampler.m_required_samples);
        *next_real++ = owner.m_gravity.sampler.m_target_period_us;
        *next_real++ = owner.m_gravity.sampler.m_minimum_period_us;
        *next_ordinal++ = ordinal_value(owner.m_gravity.active);
        *next_ordinal++ = ordinal_value(owner.m_gravity.clipping_available);
        *next_ordinal++ = ordinal_value(owner.m_gravity.samples);
        *next_ordinal++ = ordinal_value(owner.m_gravity.corrections);
        *next_ordinal++ = ordinal_value(owner.m_gravity.interval_us);
    }
    else
    {
        next_real += 9;
        next_ordinal += 10;
    }

    if constexpr (Scope::bias_learning)
    {
        *next_real++ = owner.m_bias_learning.m_parameters.maximum_specific_force;
        *next_real++ = owner.m_bias_learning.m_parameters.maximum_angular_rate;
        *next_real++ = owner.m_bias_learning.m_parameters.decay_time_constant;
        *next_ordinal++ = ordinal_value(owner.m_bias_learning.m_parameters.accelerometer_enabled);
        *next_ordinal++ = ordinal_value(owner.m_bias_learning.m_parameters.gyroscope_enabled);
        *next_real++ = owner.m_bias_learning.m_specific_force_peak;
        *next_real++ = owner.m_bias_learning.m_angular_rate_peak;
    }
    else
    {
        next_real += 5;
        next_ordinal += 2;
    }

    if constexpr (Scope::accelerometer_stability)
    {
        geographic_frame_proof::append(owner.m_accelerometer_stability.m_state.anchor, next_real);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.eligible_us);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.last_eligible_us);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.estimate_us);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.evaluation_us);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.device_id);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.calibration);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.stable);
        *next_ordinal++ = ordinal_value(owner.m_accelerometer_stability.m_state.learning);
    }
    else
    {
        next_real += 3;
        next_ordinal += 8;
    }

    if constexpr (Scope::gyroscope_stability)
    {
        geographic_frame_proof::append(owner.m_gyroscope_stability.m_state.anchor, next_real);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.eligible_us);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.last_eligible_us);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.estimate_us);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.evaluation_us);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.device_id);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.calibration);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.stable);
        *next_ordinal++ = ordinal_value(owner.m_gyroscope_stability.m_state.learning);
    }
    else
    {
        next_real += 3;
        next_ordinal += 8;
    }

    if constexpr (Scope::zero_velocity)
    {
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.time_us);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.context_time_us);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.known_at_us);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.source.accelerometer_id);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.source.gyroscope_id);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.source.accelerometer_calibration);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.source.gyroscope_calibration);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.at_rest);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.tilt_aligned);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.sample.vertical_velocity_aiding);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.last_success_us);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.attempts);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.successes);
        *next_real++ = owner.m_zero_velocity.m_state.variance;
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.status);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.attempted);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_state.fused);
        *next_ordinal++ = ordinal_value(owner.m_zero_velocity.m_previous_rest);
    }
    else
    {
        next_real += 1;
        next_ordinal += 17;
    }

    if constexpr (Scope::bias_learning_result)
    {
        *next_ordinal++ = ordinal_value(owner.m_bias_learning_result.status);
        *next_ordinal++ = ordinal_value(owner.m_bias_learning_result.high_dynamics);
        *next_real++ = owner.m_bias_learning_result.specific_force_peak;
        *next_real++ = owner.m_bias_learning_result.angular_rate_peak;
        for (unsigned slot = 0; slot < 3; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_bias_learning_result.bias_update.accelerometer[slot]);
        }
        for (unsigned slot = 0; slot < 3; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_bias_learning_result.bias_update.gyroscope[slot]);
        }
    }
    else
    {
        next_real += 2;
        next_ordinal += 8;
    }

    if constexpr (Scope::vertical_health)
    {
        *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.likelihood);
        for (unsigned slot = 0; slot < 3; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.clip_count[slot]);
        }
        *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.bad_clipping);
        *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.bad_sample);
        *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.bad_vertical_acceleration);
        *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.last_bad_time_us);
        *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.last_good_time_us);
        *next_ordinal++ = ordinal_value(owner.m_vertical_health.m_state.last_update_time_us);
    }
    else
    {
        next_ordinal += 10;
    }

    __ESBMC_assert(next_real == snapshot.values + 24 && next_ordinal == snapshot.ordinals + 64,
                   "Settings inertial snapshot includes the complete typed field allocation");
}

using AidingSnapshot = Snapshot<135, 284>;

template <bool RetainWarmup = true, typename Scope = AllOwners>
void capture(session_proof::Session const & owner, AidingSnapshot & snapshot)
{
    auto * next_real = snapshot.values;
    auto * next_ordinal = snapshot.ordinals;

    if constexpr (Scope::imu_context)
    {
        *next_ordinal++ = ordinal_value(owner.m_imu_context.time_us);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.land.time_us);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.land.known);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.land.landed);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.land.at_rest);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.land.in_ground_effect);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.vehicle.time_us);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.vehicle.known);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.vehicle.armed);
        *next_ordinal++ = ordinal_value(owner.m_imu_context.vehicle.fixed_wing);
    }
    else
    {
        next_ordinal += 10;
    }

    if constexpr (Scope::barometer)
    {
        *next_ordinal++ = ordinal_value(owner.m_barometer.time_us);
        *next_ordinal++ = ordinal_value(owner.m_barometer.arrival_time_us);
        *next_ordinal++ = ordinal_value(owner.m_barometer.residual_delay_us);
        *next_ordinal++ = ordinal_value(owner.m_barometer.half_period_us);
        *next_ordinal++ = ordinal_value(owner.m_barometer.sample.stamp.time_us);
        *next_ordinal++ = ordinal_value(owner.m_barometer.sample.stamp.source.device_id);
        *next_ordinal++ = ordinal_value(owner.m_barometer.sample.stamp.source.calibration_count);
        *next_ordinal++ = ordinal_value(owner.m_barometer.sample.stamp.source.logical_stream_id);
        *next_real++ = owner.m_barometer.sample.altitude_m;
        *next_ordinal++ = ordinal_value(owner.m_barometer.generation);
    }
    else
    {
        next_real += 1;
        next_ordinal += 9;
    }

    if constexpr (Scope::height_aiding)
    {
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_gnss_reference_initialized);
        *next_real++ = owner.m_height_aiding.m_parameters.bias.initial_maximum_variance;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.initial_interval_s;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.offset_ratio;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.offset_duration_s;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.process_variance_density;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.offset_variance_multiplier;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.minimum_variance;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.measurement_variance_floor;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.gate_squared;
        *next_real++ = owner.m_height_aiding.m_parameters.bias.ratio_filter_time_s;
        *next_real++ = owner.m_height_aiding.m_parameters.bias_limits.accelerometer;
        *next_real++ = owner.m_height_aiding.m_parameters.bias_limits.gyroscope;
        *next_real++ = owner.m_height_aiding.m_parameters.minimum_quaternion_norm;
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_parameters.fusion_timeout_us);
        *next_real++ = owner.m_height_aiding.m_parameters.minimum_altitude_m;
        *next_real++ = owner.m_height_aiding.m_parameters.maximum_altitude_m;
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_parameters.barometer_timeout_us);
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_parameters.gnss_timeout_us);
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_parameters.barometer_maximum_age_us);
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_parameters.gnss_maximum_age_us);
        *next_real++ = owner.m_height_aiding.m_parameters.barometer_lpf_gain;
        // Timing may replace this one height setting. Its exact value is checked
        // by the height timing producer and matching coordinator binding.
        if constexpr (RetainWarmup)
        {
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_parameters.barometer_warmup_samples);
        }
        else
        {
            *next_ordinal++ = 0;
        }
        *next_real++ = owner.m_height_aiding.m_parameters.reset_velocity_variance;
        *next_real++ = owner.m_height_aiding.m_parameters.maximum_aided_gnss_variance;
        *next_real++ = owner.m_height_aiding.m_parameters.ground_effect_deadzone_m;
        *next_real++ = owner.m_height_aiding.m_parameters.gate_sigma;
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_parameters.zero_velocity_on_barometer_reset);
        for (unsigned slot = 0; slot < 2; ++slot)
        {
            *next_real++ = owner.m_height_aiding.m_sessions[slot].bias.value;
            *next_real++ = owner.m_height_aiding.m_sessions[slot].bias.variance;
            *next_real++ = owner.m_height_aiding.m_sessions[slot].bias.maximum_variance;
            *next_real++ = owner.m_height_aiding.m_sessions[slot].bias.signed_ratio;
            *next_real++ = owner.m_height_aiding.m_sessions[slot].bias.positive_time;
            *next_real++ = owner.m_height_aiding.m_sessions[slot].bias.negative_time;
            *next_real++ = owner.m_height_aiding.m_sessions[slot].bias.dt;
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].fusion.decision);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].fusion.status);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].fusion.diagnostics_valid);
            geographic_frame_proof::append(owner.m_height_aiding.m_sessions[slot].fusion.innovation, next_real);
            geographic_frame_proof::append(owner.m_height_aiding.m_sessions[slot].fusion.innovation_variance,
                                           next_real);
            geographic_frame_proof::append(owner.m_height_aiding.m_sessions[slot].fusion.test_ratio, next_real);
            *next_real++ = owner.m_height_aiding.m_sessions[slot].fusion_innovation;
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].innovation_limited);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].sample_time);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].data_time);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].progress_time);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].fused_time);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].reset_time);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].device_id);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].calibration_count);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].generation);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].logical_stream_id);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].active);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].fusion_reset);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].fault);
            *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_sessions[slot].stop_reason);
        }
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_reference);
        *next_real++ = owner.m_height_aiding.m_origin_altitude;
        *next_real++ = owner.m_height_aiding.m_barometer_lpf;
        *next_real++ = owner.m_height_aiding.m_precision.position_m;
        *next_real++ = owner.m_height_aiding.m_precision.rotation;
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_barometer_samples);
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_started);
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_tick);
        *next_ordinal++ = ordinal_value(owner.m_height_aiding.m_last_height_progress);
    }
    else
    {
        next_real += 46;
        next_ordinal += 47;
    }

    if constexpr (Scope::barometric)
    {
        *next_ordinal++ = ordinal_value(owner.m_barometric.m_configured);
        *next_real++ = owner.m_barometric.m_reference_pressure_pa;
        *next_real++ = owner.m_barometric.m_height_scale;
        *next_real++ = owner.m_barometric.m_exponent;
        *next_real++ = owner.m_barometric.m_minimum_pressure_pa;
        *next_real++ = owner.m_barometric.m_maximum_pressure_pa;
        *next_real++ = owner.m_barometric.m_minimum_altitude_m;
        *next_real++ = owner.m_barometric.m_maximum_altitude_m;
    }
    else
    {
        next_real += 7;
        next_ordinal += 1;
    }

    if constexpr (Scope::ground_effect)
    {
        for (unsigned slot = 0; slot < 1; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].time_us);
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].land_time_us);
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].vehicle_time_us);
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].half_period_us);
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].sources);
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].in_air);
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].fixed_wing);
            *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_samples[slot].request);
        }
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_length);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_oldest);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_write);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_history.m_count);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.time_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.land_time_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.vehicle_time_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.half_period_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.sources);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.in_air);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.fixed_wing);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.event.request);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.evaluation_time_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.adoption_time_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.last_detection_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_state.active);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_counts.admitted);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_counts.rejected);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_counts.rate_rejected);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_counts.overwritten);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_counts.expired);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_counts.superseded);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_counts.selected);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_hold_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_last_processing_us);
        *next_ordinal++ = ordinal_value(owner.m_ground_effect.m_last_selection_us);
    }
    else
    {
        next_ordinal += 34;
    }

    if constexpr (Scope::magnetic)
    {
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.arrival_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.residual_delay_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.half_period_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.sample.stamp.time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.sample.stamp.source.device_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.sample.stamp.source.calibration_count);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.sample.stamp.source.logical_stream_id);
        geographic_frame_proof::append(owner.m_magnetic.input.sample.field_b, next_real);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.input.generation);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.land.time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.land.known);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.land.landed);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.land.at_rest);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.land.in_ground_effect);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.vehicle.time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.vehicle.known);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.vehicle.armed);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.context.vehicle.fixed_wing);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.generation);
        // A coordinated frame change owns heading history, not the sensor,
        // filter, lifecycle, calibration or observation fields around it.
        if constexpr (Scope::magnetic_heading)
        {
            geographic_frame_proof::append(owner.m_magnetic.heading.m_acceleration, next_real);
            *next_real++ = owner.m_magnetic.heading.m_state.innovation;
            *next_real++ = owner.m_magnetic.heading.m_state.filtered_innovation;
            *next_real++ = owner.m_magnetic.heading.m_state.horizontal_acceleration;
            *next_ordinal++ = ordinal_value(owner.m_magnetic.heading.m_state.innovation_valid);
            *next_ordinal++ = ordinal_value(owner.m_magnetic.heading.m_state.observable);
            *next_ordinal++ = ordinal_value(owner.m_magnetic.heading.m_state.consistent);
            *next_ordinal++ = ordinal_value(owner.m_magnetic.heading.m_heading_seed_pending);
        }
        else
        {
            next_real += 6;
            next_ordinal += 4;
        }
        geographic_frame_proof::append(owner.m_magnetic.filter.m_field_b, next_real);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.filter.m_initialized);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.active);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.action);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.filter_reset);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.stop_reason);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.recovery_reason);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.last_field_failure_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.start_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.last_fuse_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_state.last_reset_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_parameters.health_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_parameters.maximum_interval_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_parameters.fusion_timeout_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_source.device_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_source.calibration_count);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_source.reference_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_update_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_sample_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_sample_count);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_reset_on_timeout);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_reset_sample_qualified);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.lifecycle.m_heading_reset_required);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.status);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.accepted);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.diagnostics_valid);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.strength_checked);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.inclination_checked);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.heading_checked);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.failures.reference);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.failures.strength);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.failures.inclination);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.failures.horizontal_field);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.field.failures.heading);
        *next_real++ = owner.m_magnetic.observation.field.strength;
        *next_real++ = owner.m_magnetic.observation.field.reference_strength;
        *next_real++ = owner.m_magnetic.observation.field.inclination_error;
        *next_real++ = owner.m_magnetic.observation.field.heading_error;
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.fusion.decision);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.fusion.status);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.observation.fusion.diagnostics_valid);
        geographic_frame_proof::append(owner.m_magnetic.observation.fusion.innovation, next_real);
        geographic_frame_proof::append(owner.m_magnetic.observation.fusion.innovation_variance, next_real);
        geographic_frame_proof::append(owner.m_magnetic.observation.fusion.test_ratio, next_real);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.source.device_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.source.calibration_count);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.source.reference_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.sample_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.horizontal_aiding);
        *next_ordinal++ = ordinal_value(owner.m_magnetic.corrections);
    }
    else
    {
        next_real += 25;
        next_ordinal += 66;
    }

    if constexpr (Scope::magnetic_model)
    {
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_lookup_interval_us);
        *next_real++ = owner.m_magnetic_model.m_model.m_state.model.declination;
        *next_real++ = owner.m_magnetic_model.m_model.m_state.model.inclination;
        *next_real++ = owner.m_magnetic_model.m_model.m_state.model.strength;
        geographic_frame_proof::append(owner.m_magnetic_model.m_model.m_state.field_n, next_real);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_model.m_state.reference_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_model.m_state.last_check_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_model.m_update_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_settings.geographic_heading);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_settings.saved_heading);
        *next_real++ = owner.m_magnetic_model.m_settings.saved_declination;
        geographic_frame_proof::append(owner.m_magnetic_model.m_observation, next_real);
        *next_real++ = owner.m_magnetic_model.m_declination;
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_heading_source);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_reference_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_last_lookup_time);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_model.m_lookup_count);
    }
    else
    {
        next_real += 11;
        next_ordinal += 10;
    }

    if constexpr (Scope::gnss)
    {
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.arrival_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.residual_delay_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.half_period_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.stamp.time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.stamp.source.device_id);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.stamp.source.calibration_count);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.stamp.source.logical_stream_id);
        *next_real++ = owner.m_gnss.input.sample.latitude_deg;
        *next_real++ = owner.m_gnss.input.sample.longitude_deg;
        *next_real++ = owner.m_gnss.input.sample.altitude_msl_m;
        *next_real++ = owner.m_gnss.input.sample.altitude_ellipsoid_m;
        geographic_frame_proof::append(owner.m_gnss.input.sample.velocity_n, next_real);
        *next_real++ = owner.m_gnss.input.sample.horizontal_accuracy_m;
        *next_real++ = owner.m_gnss.input.sample.vertical_accuracy_m;
        *next_real++ = owner.m_gnss.input.sample.speed_accuracy_m_s;
        *next_real++ = owner.m_gnss.input.sample.hdop;
        *next_real++ = owner.m_gnss.input.sample.vdop;
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.fix_type);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.satellites);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.velocity_valid);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.sample.spoofed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.input.generation);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.land.time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.land.known);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.land.landed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.land.at_rest);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.land.in_ground_effect);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.vehicle.time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.vehicle.known);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.vehicle.armed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.context.vehicle.fixed_wing);
        *next_ordinal++ = ordinal_value(owner.m_gnss.generation);
        *next_real++ = owner.m_gnss.previous_fix.m_radius;
        *next_real++ = owner.m_gnss.previous_fix.m_latitude;
        *next_real++ = owner.m_gnss.previous_fix.m_longitude;
        *next_real++ = owner.m_gnss.previous_fix.m_sin_latitude;
        *next_real++ = owner.m_gnss.previous_fix.m_cos_latitude;
        *next_ordinal++ = ordinal_value(owner.m_gnss.previous_fix.m_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.previous_fix.m_initialized);
        *next_real++ = owner.m_gnss.reference.latitude_deg;
        *next_real++ = owner.m_gnss.reference.longitude_deg;
        *next_real++ = owner.m_gnss.reference.height_ellipsoid_m;
        *next_ordinal++ = ordinal_value(owner.m_gnss.reference_stamp.time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.reference_stamp.source.device_id);
        *next_ordinal++ = ordinal_value(owner.m_gnss.reference_stamp.source.calibration_count);
        *next_ordinal++ = ordinal_value(owner.m_gnss.reference_stamp.source.logical_stream_id);
        *next_ordinal++ = ordinal_value(owner.m_gnss.reference_generation);
        geographic_frame_proof::append(owner.m_gnss.quality.m_position_rate, next_real);
        geographic_frame_proof::append(owner.m_gnss.quality.m_velocity, next_real);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_sample_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_update_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_last_fail_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_last_pass_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.satellites);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.pdop);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.horizontal_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.vertical_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.speed_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.horizontal_drift);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.vertical_drift);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.horizontal_speed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.vertical_speed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_failures.spoofed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_previous_position_valid);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality.m_qualified);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_parameters.minimum_satellites);
        *next_real++ = owner.m_gnss.quality_parameters.maximum_pdop;
        *next_real++ = owner.m_gnss.quality_parameters.maximum_horizontal_accuracy;
        *next_real++ = owner.m_gnss.quality_parameters.maximum_vertical_accuracy;
        *next_real++ = owner.m_gnss.quality_parameters.maximum_speed_accuracy;
        *next_real++ = owner.m_gnss.quality_parameters.maximum_horizontal_drift;
        *next_real++ = owner.m_gnss.quality_parameters.maximum_vertical_drift;
        *next_real++ = owner.m_gnss.quality_parameters.velocity_limit;
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_parameters.minimum_health_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.decision);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.status);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.satellites);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.pdop);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.horizontal_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.vertical_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.speed_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.horizontal_drift);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.vertical_drift);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.horizontal_speed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.vertical_speed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.failures.spoofed);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.invalid_fix);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.qualified);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.drift_valid);
        *next_real++ = owner.m_gnss.quality_result.horizontal_drift;
        *next_real++ = owner.m_gnss.quality_result.vertical_drift;
        *next_real++ = owner.m_gnss.quality_result.horizontal_speed;
        *next_real++ = owner.m_gnss.quality_result.vertical_speed;
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.last_fail_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.quality_result.last_pass_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.horizontal_position.active);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.horizontal_position.action);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.horizontal_position.recovery_required);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.horizontal_position.stop_reason);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.horizontal_position.start_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.horizontal_position.last_fuse_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.horizontal_position.last_reset_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_position.active);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_position.action);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_position.recovery_required);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_position.stop_reason);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_position.start_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_position.last_fuse_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_position.last_reset_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.velocity.active);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.velocity.action);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.velocity.recovery_required);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.velocity.stop_reason);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.velocity.start_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.velocity.last_fuse_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.velocity.last_reset_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.vertical_velocity_reset_reason);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.last_vertical_velocity_reset_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_state.restart_quality);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_parameters.horizontal_timeout_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_parameters.height_data_timeout_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_parameters.height_fusion_timeout_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_update_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_sample_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_last_quality_pass_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.lifecycle.m_vertical_velocity_reset_pending);
        *next_ordinal++ = ordinal_value(owner.m_gnss.sample.time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.sample.quality);
        *next_ordinal++ = ordinal_value(owner.m_gnss.sample.quality_available);
        *next_ordinal++ = ordinal_value(owner.m_gnss.vertical_innovation.active);
        *next_real++ = owner.m_gnss.vertical_innovation.innovation;
        *next_real++ = owner.m_gnss.vertical_innovation.variance;
        *next_real++ = owner.m_gnss.previous_altitude;
        *next_real++ = owner.m_gnss.previous_ellipsoid_altitude;
        *next_ordinal++ = ordinal_value(owner.m_gnss.device_id);
        *next_ordinal++ = ordinal_value(owner.m_gnss.sample_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss.metadata_valid);
        *next_ordinal++ = ordinal_value(owner.m_gnss.corrections);
        *next_ordinal++ = ordinal_value(owner.m_gnss.position_rejected);
        *next_ordinal++ = ordinal_value(owner.m_gnss.velocity_rejected);
        *next_real++ = owner.m_gnss.position_test_ratio;
        geographic_frame_proof::append(owner.m_gnss.velocity_test_ratios, next_real);
    }
    else
    {
        next_real += 45;
        next_ordinal += 107;
    }

    __ESBMC_assert(next_real == snapshot.values + 135 && next_ordinal == snapshot.ordinals + 284,
                   "Settings aiding snapshot includes the complete typed field allocation");
}

using DiagnosticsSnapshot = Snapshot<118, 452>;

template <typename Scope = AllOwners> void capture(session_proof::Session const & owner, DiagnosticsSnapshot & snapshot)
{
    auto * next_real = snapshot.values;
    auto * next_ordinal = snapshot.ordinals;

    if constexpr (Scope::resets)
    {
        geographic_frame_proof::append(owner.m_resets.attitude_delta.coefficients(), next_real);
        geographic_frame_proof::append(owner.m_resets.position_delta, next_real);
        geographic_frame_proof::append(owner.m_resets.velocity_delta, next_real);
        *next_real++ = owner.m_resets.height_delta;
        *next_real++ = owner.m_resets.vertical_velocity_delta;
        *next_ordinal++ = ordinal_value(owner.m_resets.attitude_time_us);
        *next_ordinal++ = ordinal_value(owner.m_resets.position_time_us);
        *next_ordinal++ = ordinal_value(owner.m_resets.velocity_time_us);
        *next_ordinal++ = ordinal_value(owner.m_resets.height_time_us);
        *next_ordinal++ = ordinal_value(owner.m_resets.vertical_velocity_time_us);
        *next_ordinal++ = ordinal_value(owner.m_resets.attitude_count);
        *next_ordinal++ = ordinal_value(owner.m_resets.position_count);
        *next_ordinal++ = ordinal_value(owner.m_resets.velocity_count);
        *next_ordinal++ = ordinal_value(owner.m_resets.height_count);
        *next_ordinal++ = ordinal_value(owner.m_resets.vertical_velocity_count);
        *next_ordinal++ = ordinal_value(owner.m_resets.odometry_count);
    }
    else
    {
        next_real += 11;
        next_ordinal += 11;
    }

    if constexpr (Scope::innovations)
    {
        if constexpr (Scope::navigation_innovations)
        {
            for (unsigned slot = 0; slot < 2; ++slot)
            {
                *next_ordinal++ = ordinal_value(owner.m_innovations.position[slot].clear);
                *next_ordinal++ = ordinal_value(owner.m_innovations.position[slot].measurement);
                *next_ordinal++ = ordinal_value(owner.m_innovations.position[slot].reset);
                *next_ordinal++ = ordinal_value(owner.m_innovations.position[slot].time_us);
                *next_real++ = owner.m_innovations.position[slot].innovation;
                *next_real++ = owner.m_innovations.position[slot].test_ratio;
            }
            for (unsigned slot = 0; slot < 3; ++slot)
            {
                *next_ordinal++ = ordinal_value(owner.m_innovations.velocity[slot].clear);
                *next_ordinal++ = ordinal_value(owner.m_innovations.velocity[slot].measurement);
                *next_ordinal++ = ordinal_value(owner.m_innovations.velocity[slot].reset);
                *next_ordinal++ = ordinal_value(owner.m_innovations.velocity[slot].time_us);
                *next_real++ = owner.m_innovations.velocity[slot].innovation;
                *next_real++ = owner.m_innovations.velocity[slot].test_ratio;
            }
        }
        else
        {
            next_real += 10;
            next_ordinal += 20;
        }
        for (unsigned slot = 0; slot < 3; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_innovations.magnetic[slot].clear);
            *next_ordinal++ = ordinal_value(owner.m_innovations.magnetic[slot].measurement);
            *next_ordinal++ = ordinal_value(owner.m_innovations.magnetic[slot].reset);
            *next_ordinal++ = ordinal_value(owner.m_innovations.magnetic[slot].time_us);
            *next_real++ = owner.m_innovations.magnetic[slot].innovation;
            *next_real++ = owner.m_innovations.magnetic[slot].test_ratio;
        }
        for (unsigned slot = 0; slot < 2; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_innovations.height[slot].time_us);
            *next_real++ = owner.m_innovations.height[slot].innovation;
            *next_real++ = owner.m_innovations.height[slot].test_ratio;
            *next_ordinal++ = ordinal_value(owner.m_innovations.height[slot].valid);
            *next_ordinal++ = ordinal_value(owner.m_innovations.height[slot].source_changed);
            *next_ordinal++ = ordinal_value(owner.m_innovations.height[slot].measurement);
            *next_ordinal++ = ordinal_value(owner.m_innovations.height[slot].reset);
        }
        *next_ordinal++ = ordinal_value(owner.m_innovations.clear_height);
    }
    else
    {
        next_real += 20;
        next_ordinal += 43;
    }

    if constexpr (Scope::context)
    {
        *next_ordinal++ = ordinal_value(owner.m_context.land.time_us);
        *next_ordinal++ = ordinal_value(owner.m_context.land.known);
        *next_ordinal++ = ordinal_value(owner.m_context.land.landed);
        *next_ordinal++ = ordinal_value(owner.m_context.land.at_rest);
        *next_ordinal++ = ordinal_value(owner.m_context.land.in_ground_effect);
        *next_ordinal++ = ordinal_value(owner.m_context.vehicle.time_us);
        *next_ordinal++ = ordinal_value(owner.m_context.vehicle.known);
        *next_ordinal++ = ordinal_value(owner.m_context.vehicle.armed);
        *next_ordinal++ = ordinal_value(owner.m_context.vehicle.fixed_wing);
    }
    else
    {
        next_ordinal += 9;
    }

    if constexpr (Scope::model_request)
    {
        *next_ordinal++ = ordinal_value(owner.m_model_request.required);
        *next_real++ = owner.m_model_request.latitude_deg;
        *next_real++ = owner.m_model_request.longitude_deg;
        *next_real++ = owner.m_model_request.origin_latitude_deg;
        *next_real++ = owner.m_model_request.origin_longitude_deg;
    }
    else
    {
        next_real += 4;
        next_ordinal += 1;
    }

    if constexpr (Scope::diagnostic_imu_source)
    {
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_imu_source.accelerometer_id);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_imu_source.gyroscope_id);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_imu_source.accelerometer_calibration);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_imu_source.gyroscope_calibration);
    }
    else
    {
        next_ordinal += 4;
    }

    if constexpr (Scope::gravity_source)
    {
        *next_ordinal++ = ordinal_value(owner.m_gravity_source.accelerometer_id);
        *next_ordinal++ = ordinal_value(owner.m_gravity_source.gyroscope_id);
        *next_ordinal++ = ordinal_value(owner.m_gravity_source.accelerometer_calibration);
        *next_ordinal++ = ordinal_value(owner.m_gravity_source.gyroscope_calibration);
    }
    else
    {
        next_ordinal += 4;
    }

    if constexpr (Scope::reports)
    {
        for (unsigned slot = 0; slot < 6; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.session_id);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.raw_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.arrival_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.selection_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.evaluation_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.source_generation);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.frame_epoch);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.order);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.interval_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.device_id);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.reference_id);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].epoch.calibration_count);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].outcome);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].status);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].transaction_status);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].gate_valid);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].innovation_limited);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].dimension);
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                *next_real++ = owner.m_reports[slot].innovation[axis];
            }
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                *next_real++ = owner.m_reports[slot].variance[axis];
            }
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                *next_real++ = owner.m_reports[slot].test_ratio[axis];
            }
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                *next_real++ = owner.m_reports[slot].fusion_innovation[axis];
            }
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].last_correction_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].last_reset_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.session_id);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.raw_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.arrival_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.selection_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.evaluation_time_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.source_generation);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.frame_epoch);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.order);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.interval_us);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.device_id);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.reference_id);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.epoch.calibration_count);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.status);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.attempted);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].reset.committed);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].counts.evaluations);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].counts.attempts);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].counts.corrected);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].counts.rejected);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].counts.failed);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].counts.resets);
            *next_ordinal++ = ordinal_value(owner.m_reports[slot].counts.reset_failures);
        }
    }
    else
    {
        next_real += 72;
        next_ordinal += 252;
    }

    if constexpr (Scope::admissions)
    {
        for (unsigned slot = 0; slot < 3; ++slot)
        {
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].input.time_us);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].input.source.device_id);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].input.source.calibration_count);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].input.source.logical_stream_id);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].arrival_time_us);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].attempts);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].accepted);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].rejected);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].result.decision);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].result.source_changed);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].result.source_discarded);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].result.overwritten);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].selected);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].superseded);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].expired);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].source_discarded);
            *next_ordinal++ = ordinal_value(owner.m_admissions[slot].overflow);
        }
    }
    else
    {
        next_ordinal += 51;
    }

    if constexpr (Scope::gnss_quality_epoch)
    {
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.session_id);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.raw_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.arrival_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.selection_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.evaluation_time_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.source_generation);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.frame_epoch);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.order);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.interval_us);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.device_id);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.reference_id);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_epoch.calibration_count);
    }
    else
    {
        next_ordinal += 12;
    }

    if constexpr (Scope::magnetic_quality_epoch)
    {
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.session_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.raw_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.arrival_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.selection_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.evaluation_time_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.source_generation);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.frame_epoch);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.order);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.interval_us);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.device_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.reference_id);
        *next_ordinal++ = ordinal_value(owner.m_magnetic_quality_epoch.calibration_count);
    }
    else
    {
        next_ordinal += 12;
    }

    if constexpr (Scope::diagnostic_magnetic_quality)
    {
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.status);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.accepted);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.diagnostics_valid);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.strength_checked);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.inclination_checked);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.heading_checked);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.failures.reference);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.failures.strength);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.failures.inclination);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.failures.horizontal_field);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_magnetic_quality.failures.heading);
        *next_real++ = owner.m_diagnostic_magnetic_quality.strength;
        *next_real++ = owner.m_diagnostic_magnetic_quality.reference_strength;
        *next_real++ = owner.m_diagnostic_magnetic_quality.inclination_error;
        *next_real++ = owner.m_diagnostic_magnetic_quality.heading_error;
    }
    else
    {
        next_real += 4;
        next_ordinal += 11;
    }

    if constexpr (Scope::diagnostic_gnss_quality)
    {
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.decision);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.status);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.satellites);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.pdop);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.horizontal_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.vertical_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.speed_accuracy);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.horizontal_drift);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.vertical_drift);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.horizontal_speed);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.vertical_speed);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.failures.spoofed);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.invalid_fix);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.qualified);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.drift_valid);
        *next_real++ = owner.m_diagnostic_gnss_quality.horizontal_drift;
        *next_real++ = owner.m_diagnostic_gnss_quality.vertical_drift;
        *next_real++ = owner.m_diagnostic_gnss_quality.horizontal_speed;
        *next_real++ = owner.m_diagnostic_gnss_quality.vertical_speed;
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.last_fail_us);
        *next_ordinal++ = ordinal_value(owner.m_diagnostic_gnss_quality.last_pass_us);
    }
    else
    {
        next_real += 4;
        next_ordinal += 17;
    }

    if constexpr (Scope::gnss_quality_motion)
    {
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_motion.in_air);
        *next_ordinal++ = ordinal_value(owner.m_gnss_quality_motion.vehicle_at_rest);
    }
    else
    {
        next_ordinal += 2;
    }

    if constexpr (Scope::gravity_conditions)
    {
        *next_ordinal++ = ordinal_value(owner.m_gravity_conditions.status);
        *next_ordinal++ = ordinal_value(owner.m_gravity_conditions.active);
        *next_ordinal++ = ordinal_value(owner.m_gravity_conditions.sample_eligible);
    }
    else
    {
        next_ordinal += 3;
    }

    if constexpr (Scope::filtered_imu_source)
    {
        *next_ordinal++ = ordinal_value(owner.m_filtered_imu_source.accelerometer_id);
        *next_ordinal++ = ordinal_value(owner.m_filtered_imu_source.gyroscope_id);
        *next_ordinal++ = ordinal_value(owner.m_filtered_imu_source.accelerometer_calibration);
        *next_ordinal++ = ordinal_value(owner.m_filtered_imu_source.gyroscope_calibration);
    }
    else
    {
        next_ordinal += 4;
    }

    if constexpr (Scope::imu_source_changes)
    {
        *next_ordinal++ = ordinal_value(owner.m_imu_source_changes.accelerometer_time_us);
        *next_ordinal++ = ordinal_value(owner.m_imu_source_changes.gyroscope_time_us);
    }
    else
    {
        next_ordinal += 2;
    }

    if constexpr (Scope::pending_magnetic)
    {
        geographic_frame_proof::append(owner.m_pending_magnetic.field_b, next_real);
        *next_ordinal++ = ordinal_value(owner.m_pending_magnetic.source.device_id);
        *next_ordinal++ = ordinal_value(owner.m_pending_magnetic.source.calibration_count);
        *next_ordinal++ = ordinal_value(owner.m_pending_magnetic.source.reference_id);
        *next_ordinal++ = ordinal_value(owner.m_pending_magnetic.time_us);
        *next_ordinal++ = ordinal_value(owner.m_pending_magnetic.fresh);
        *next_ordinal++ = ordinal_value(owner.m_pending_magnetic.usable);
    }
    else
    {
        next_real += 3;
        next_ordinal += 6;
    }

    if constexpr (Scope::pending_conditions)
    {
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.enabled);
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.ready);
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.starting_allowed);
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.horizontal_aiding);
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.at_rest);
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.flight_state);
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.heading_consistent);
        *next_ordinal++ = ordinal_value(owner.m_pending_conditions.heading_aligned);
    }
    else
    {
        next_ordinal += 8;
    }

    __ESBMC_assert(next_real == snapshot.values + 118 && next_ordinal == snapshot.ordinals + 452,
                   "Settings diagnostics snapshot includes the complete typed field allocation");
}

} // namespace settings_owner_proof
