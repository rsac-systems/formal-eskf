/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "contracts.hpp"
#include "height_support.hpp"
#include "step_correction_support.hpp"
#include <formal_eskf/runtime/sensors/gnss/gnss_lifecycle.hpp>
#include <formal_eskf/runtime/fusion/navigation.hpp>
#include <formal_eskf/runtime/sensors/imu/vertical_acceleration_health.hpp>
#include "../../../integrations/px4/module/DeploymentProfile.hpp"
#include <formal_eskf/runtime/fusion/frame_navigation.hpp>
// Expose private producer state only after dependencies are loaded. ESBMC
// mistakes a member named finite for its C intrinsic; alpha-renaming retains
// the actual body. The bounded library models are checked separately.
#include "height_sessions.hpp"
#define array FormalEskfHeightSessions
#define private public
#ifndef FORMAL_ESKF_PROOF_HEIGHT_LIBRARY
#define max formal_eskf_proof_max
#define min formal_eskf_proof_min
#define any_of formal_eskf_proof_any_of
#endif
#define finite formal_eskf_proof_finite
#ifdef FORMAL_ESKF_PROOF_HEIGHT_HEADER
#include FORMAL_ESKF_PROOF_HEIGHT_HEADER
#else
#include "../../../include/formal_eskf/runtime/sensors/height/height_aiding.hpp"
#endif
#undef finite
#undef any_of
#undef min
#undef max
#undef private
#undef array

namespace height_proof
{
using contract_proof::Scalar;
using correction_proof::same;
using correction_proof::same_matrix;
using formal_eskf::Status;
using Manager = formal_eskf::runtime::HeightAiding<step_correction_proof::Backend>;
using Source = Manager::Source;
using Reason = Manager::StopReason;
using Session = Manager::Session;
using Sample = Manager::Sample;
using Result = Manager::Result;
using Bias = formal_eskf::runtime::HeightBias<Scalar>;
namespace setting = formal_eskf::px4::profile::height;
static_assert(setting::fusion_timeout_us == 5000000U && setting::barometer_timeout_us == 400000U &&
                  setting::gnss_timeout_us == 1000000U && setting::barometer_maximum_age_us == 200000U &&
                  setting::gnss_maximum_age_us == 500000U && setting::minimum_altitude_m == -12000.0 &&
                  setting::maximum_altitude_m == 100000.0 && setting::barometer_lpf_gain == 0.1 &&
                  setting::maximum_aided_gnss_variance == 100.0 && setting::gate_sigma == 5.0 &&
                  setting::reset_velocity_variance == 10.0,
              "height deployment defaults match their specified constants");

// Current direct-250 Hz deployment: 200 ms lag yields 50 warmup samples.
// verify_height_configuration checks the actual timing producer separately.
inline constexpr unsigned warmup_samples = 50;

inline Manager::Parameters parameters()
{
    auto result = formal_eskf::px4::profile::height_parameters<Manager>();
    result.barometer_warmup_samples = warmup_samples;
    result.zero_velocity_on_barometer_reset = false;
    return result;
}

inline void bind_parameters(Manager & owner)
{
    // Cover both the session's disabled option and the standalone helper option.
    bool const reset_velocity = owner.m_parameters.zero_velocity_on_barometer_reset;
    owner.m_parameters = parameters();
    owner.m_parameters.zero_velocity_on_barometer_reset = reset_velocity;
}

inline bool same_parameters(Manager::Parameters const & a, Manager::Parameters const & b)
{
    unsigned equal = same(a.minimum_quaternion_norm, b.minimum_quaternion_norm);
    equal &= (a.fusion_timeout_us == b.fusion_timeout_us);
    equal &= (same(a.minimum_altitude_m, b.minimum_altitude_m));
    equal &= (same(a.maximum_altitude_m, b.maximum_altitude_m));
    equal &= (a.barometer_timeout_us == b.barometer_timeout_us);
    equal &= (a.gnss_timeout_us == b.gnss_timeout_us);
    equal &= (a.barometer_maximum_age_us == b.barometer_maximum_age_us);
    equal &= (a.gnss_maximum_age_us == b.gnss_maximum_age_us);
    equal &= (same(a.barometer_lpf_gain, b.barometer_lpf_gain));
    equal &= (a.barometer_warmup_samples == b.barometer_warmup_samples);
    equal &= (same(a.reset_velocity_variance, b.reset_velocity_variance));
    equal &= (same(a.maximum_aided_gnss_variance, b.maximum_aided_gnss_variance));
    equal &= (same(a.ground_effect_deadzone_m, b.ground_effect_deadzone_m));
    equal &= (same(a.gate_sigma, b.gate_sigma));
    equal &= (same(a.bias.initial_maximum_variance, b.bias.initial_maximum_variance));
    equal &= (same(a.bias.initial_interval_s, b.bias.initial_interval_s));
    equal &= (same(a.bias.offset_ratio, b.bias.offset_ratio));
    equal &= (same(a.bias.offset_duration_s, b.bias.offset_duration_s));
    equal &= (same(a.bias.process_variance_density, b.bias.process_variance_density));
    equal &= (same(a.bias.offset_variance_multiplier, b.bias.offset_variance_multiplier));
    equal &= (same(a.bias.minimum_variance, b.bias.minimum_variance));
    equal &= (same(a.bias.measurement_variance_floor, b.bias.measurement_variance_floor));
    equal &= (same(a.bias.gate_squared, b.bias.gate_squared));
    equal &= (same(a.bias.ratio_filter_time_s, b.bias.ratio_filter_time_s));
    equal &= (same(a.bias_limits.accelerometer, b.bias_limits.accelerometer));
    equal &= (same(a.bias_limits.gyroscope, b.bias_limits.gyroscope));
    equal &= (a.zero_velocity_on_barometer_reset == b.zero_velocity_on_barometer_reset);
    return equal;
}

inline bool same_diagnostic(Manager::DiagnosticUpdate const & a, Manager::DiagnosticUpdate const & b)
{
    return a.time_us == b.time_us && same(a.innovation, b.innovation) && same(a.test_ratio, b.test_ratio) &&
           a.valid == b.valid && a.source_changed == b.source_changed && a.measurement == b.measurement &&
           a.reset == b.reset;
}

inline bool same_bias(Bias const & a, Bias const & b)
{
    unsigned equal = same(a.value, b.value);
    equal &= (same(a.variance, b.variance));
    equal &= (same(a.maximum_variance, b.maximum_variance));
    equal &= (same(a.signed_ratio, b.signed_ratio));
    equal &= (same(a.positive_time, b.positive_time));
    equal &= (same(a.negative_time, b.negative_time));
    equal &= (same(a.dt, b.dt));
    return equal;
}

// Scratch may contain nonfinite arithmetic; update() rejects it before commit.
// The ceiling is always ordered, so the standard clamp precondition holds.
inline bool bias_domain(Bias const & bias)
{
    return std::isfinite(bias.maximum_variance) &&
           bias.maximum_variance >= static_cast<Scalar>(formal_eskf::px4::profile::height_bias::minimum_variance) &&
           (!std::isfinite(bias.variance) || bias.variance >= Scalar{0});
}

inline bool same_precision(formal_eskf::runtime::GeographicPrecision const & a,
                           formal_eskf::runtime::GeographicPrecision const & b)
{
    return (__builtin_bit_cast(std::uint64_t, a.position_m) == __builtin_bit_cast(std::uint64_t, b.position_m) ||
            (std::isnan(a.position_m) && std::isnan(b.position_m))) &&
           (__builtin_bit_cast(std::uint64_t, a.rotation) == __builtin_bit_cast(std::uint64_t, b.rotation) ||
            (std::isnan(a.rotation) && std::isnan(b.rotation)));
}

inline bool same_evidence(Manager::Evidence const & a, Manager::Evidence const & b)
{
    return a.evaluated == b.evaluated && a.limited == b.limited && a.reset_attempted == b.reset_attempted &&
           a.reset_status == b.reset_status && a.fusion.status == b.fusion.status &&
           a.fusion.decision == b.fusion.decision && a.fusion.diagnostics_valid == b.fusion.diagnostics_valid &&
           same_matrix(a.fusion.innovation, b.fusion.innovation) &&
           same_matrix(a.fusion.innovation_variance, b.fusion.innovation_variance) &&
           same_matrix(a.fusion.test_ratio, b.fusion.test_ratio) && same(a.fusion_innovation, b.fusion_innovation);
}

inline bool same_owner_constants(Manager const & a, Manager const & b)
{
    return same_parameters(a.m_parameters, b.m_parameters) && same(a.m_origin_altitude, b.m_origin_altitude) &&
           a.m_started == b.m_started && a.m_tick == b.m_tick && same_precision(a.m_precision, b.m_precision);
}

inline bool history_domain(Manager const & owner, std::uint64_t epoch)
{
    if (owner.m_started > epoch || owner.m_tick > epoch || owner.m_last_height_progress > epoch ||
        owner.m_barometer_samples > warmup_samples + 1U)
    {
        return false;
    }
    for (auto const & aid : owner.m_sessions)
    {
        if (aid.data_time > aid.sample_time || aid.sample_time > epoch || aid.progress_time > epoch ||
            aid.fused_time > epoch || aid.reset_time > epoch || !bias_domain(aid.bias))
        {
            return false;
        }
    }
    return true;
}

inline bool same_session(Session const & a, Session const & b)
{
    auto const & x = a.fusion;
    auto const & y = b.fusion;
    return same_bias(a.bias, b.bias) && x.status == y.status && x.decision == y.decision &&
           x.diagnostics_valid == y.diagnostics_valid && same_matrix(x.innovation, y.innovation) &&
           same_matrix(x.innovation_variance, y.innovation_variance) && same_matrix(x.test_ratio, y.test_ratio) &&
           same(a.fusion_innovation, b.fusion_innovation) && a.innovation_limited == b.innovation_limited &&
           a.sample_time == b.sample_time && a.data_time == b.data_time && a.progress_time == b.progress_time &&
           a.fused_time == b.fused_time && a.reset_time == b.reset_time && a.logical_stream_id == b.logical_stream_id &&
           a.device_id == b.device_id && a.calibration_count == b.calibration_count && a.generation == b.generation &&
           a.active == b.active && a.fusion_reset == b.fusion_reset && a.fault == b.fault &&
           a.stop_reason == b.stop_reason;
}

inline bool same_manager(Manager const & a, Manager const & b)
{
    return same_parameters(a.m_parameters, b.m_parameters) && same_session(a.m_sessions[0U], b.m_sessions[0U]) &&
           same_session(a.m_sessions[1U], b.m_sessions[1U]) && a.m_reference == b.m_reference &&
           same(a.m_origin_altitude, b.m_origin_altitude) && same(a.m_barometer_lpf, b.m_barometer_lpf) &&
           a.m_barometer_samples == b.m_barometer_samples && a.m_started == b.m_started && a.m_tick == b.m_tick &&
           a.m_last_height_progress == b.m_last_height_progress &&
           a.m_gnss_reference_initialized == b.m_gnss_reference_initialized &&
           same_precision(a.m_precision, b.m_precision);
}

inline bool same_result(Result const & a, Result const & b)
{
    return same_evidence(a.evidence[0], b.evidence[0]) && same_evidence(a.evidence[1], b.evidence[1]) &&
           same_diagnostic(a.diagnostics[0], b.diagnostics[0]) && same_diagnostic(a.diagnostics[1], b.diagnostics[1]) &&
           same_matrix(a.position_delta_n, b.position_delta_n) && same_matrix(a.velocity_delta_n, b.velocity_delta_n) &&
           a.status == b.status && a.fused == b.fused && a.rejected == b.rejected &&
           a.height_resets == b.height_resets && a.velocity_resets == b.velocity_resets &&
           same(a.height_delta, b.height_delta) && same(a.velocity_delta, b.velocity_delta);
}

inline bool same_sample(Sample const & a, Sample const & b)
{
    return a.time_us == b.time_us && a.device_id == b.device_id && a.calibration_count == b.calibration_count &&
           same(a.altitude, b.altitude) && same(a.variance, b.variance) && a.qualified == b.qualified &&
           a.generation == b.generation && a.logical_stream_id == b.logical_stream_id;
}

inline bool altitude_valid(Scalar altitude)
{
    return std::isfinite(altitude) && altitude > static_cast<Scalar>(setting::minimum_altitude_m) &&
           altitude < static_cast<Scalar>(setting::maximum_altitude_m);
}

// Inductive owner properties established by construction/initialization and
// preserved by every source transition. They do not require finite scratch
// bias values: update rejects those before publishing the candidate.
inline bool control_domain(Manager const & owner)
{
    constexpr Scalar lpf_bound{131072};
    bool const reference_valid = owner.m_reference == Source::none ||
                                 (owner.m_reference == Source::barometer && owner.m_sessions[0U].active) ||
                                 (owner.m_reference == Source::gnss && owner.m_sessions[1U].active);
    bool intervals_valid = true;
    for (auto const & aid : owner.m_sessions)
    {
        intervals_valid = intervals_valid && std::isfinite(aid.bias.dt) && aid.bias.dt >= Scalar{0};
    }
    return altitude_valid(owner.m_origin_altitude) && std::isfinite(owner.m_barometer_lpf) &&
           owner.m_barometer_lpf >= -lpf_bound && owner.m_barometer_lpf <= lpf_bound && reference_valid &&
           intervals_valid;
}

inline void stopped(Manager & expected, Source source, Reason reason)
{
    auto & aid = expected.m_sessions[source == Source::barometer ? 0U : 1U];
    aid.active = false;
    aid.stop_reason = reason;
    aid.fusion = {};
    if (expected.m_reference == source)
    {
        expected.m_reference = Source::none;
    }
}

} // namespace height_proof
