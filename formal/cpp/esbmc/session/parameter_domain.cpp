// SPDX-License-Identifier: BSD-3-Clause

#include "parameter_contract.hpp"

namespace parameter_domain
{
using session_proof::Scalar;
using session_proof::Session;

// Use the standard classification primitive in the declarative domain. Its
// equivalence to the complete IEEE finite range is checked below on an
// independent arbitrary scalar, rather than re-expanded at every squared value.
bool finite(Scalar value) { return std::isfinite(value); }

bool positive(Scalar value) { return finite(value) && value > 0; }

bool nonnegative(Scalar value) { return finite(value) && value >= 0; }

void check_finite(Scalar value)
{
    constexpr auto bound = std::numeric_limits<Scalar>::max();
    __ESBMC_assert(finite(value) == (value >= -bound && value <= bound),
                   "Parameter-domain finite classification equals the complete IEEE finite range");
}

void check_minimum(std::uint64_t left, std::uint64_t right)
{
    auto const minimum = std::min(left, right);
    __ESBMC_assert(minimum <= left && minimum <= right && (minimum == left || minimum == right),
                   "Parameter-domain minimum is the least supplied integer interval");
}

bool timing_domain(formal_eskf::runtime::ImuTiming const & t)
{
    return 0 < t.minimum_period_us && t.minimum_period_us <= t.filter_interval_us &&
           t.filter_interval_us <= t.maximum_period_us && t.maximum_period_us <= t.maximum_interval_us &&
           t.gap_tolerance_us <= t.maximum_interval_us && t.maximum_lag_us != 0 && t.filter_interval_us <= 2147483647U;
}

bool timing_agrees(formal_eskf::runtime::ImuTiming const & a, formal_eskf::runtime::ImuTiming const & b)
{
    return a.filter_interval_us == b.filter_interval_us && a.minimum_period_us == b.minimum_period_us &&
           a.maximum_period_us == b.maximum_period_us && a.maximum_interval_us == b.maximum_interval_us &&
           a.gap_tolerance_us == b.gap_tolerance_us && a.maximum_age_us == b.maximum_age_us &&
           a.maximum_lag_us == b.maximum_lag_us && a.gnss_arrival_age_us == b.gnss_arrival_age_us &&
           a.magnetic_arrival_age_us == b.magnetic_arrival_age_us &&
           a.barometer_arrival_age_us == b.barometer_arrival_age_us;
}

bool gnss_domain(Session::Parameters const & p)
{
    auto const & g = p.gnss_quality;
    constexpr auto smallest = std::numeric_limits<Scalar>::min();
    Scalar const normal_bounds[]{g.velocity_limit,
                                 g.maximum_vertical_drift,
                                 g.maximum_horizontal_drift,
                                 g.maximum_speed_accuracy,
                                 g.maximum_vertical_accuracy,
                                 g.maximum_horizontal_accuracy,
                                 g.maximum_pdop};
    bool valid = true;
    for (auto bound : normal_bounds)
    {
        valid &= finite(bound) && bound >= smallest;
    }
    Scalar const horizontal_clip = 10. * g.maximum_horizontal_drift;
    Scalar const horizontal_square = g.maximum_horizontal_drift * g.maximum_horizontal_drift;
    Scalar const speed_square = g.velocity_limit * g.velocity_limit;
    return valid && finite(2. * horizontal_clip * horizontal_clip) && finite(10. * g.maximum_vertical_drift) &&
           finite(speed_square) && horizontal_square >= smallest && speed_square >= smallest &&
           g.minimum_health_time_us != 0;
}

struct Diagnostic
{
    char const * reason{};
    std::size_t size{};
};

Diagnostic expected_error(Session::Parameters const & p)
{
    prefix_quality = prefix_squares = prefix_durations = false;
    auto const & e = p.estimator;
    auto const & s = p.settings;
    auto const & t = p.observation_timing.imu;
    double const minimum_period = double(t.minimum_period_us) / 1000000.;
    auto const first_hold_us = std::uint64_t(t.gap_tolerance_us) + 1;
    // Admission picks the shorter integer-microsecond interval before converting
    // it to seconds. Keep that numerical contract explicit in the oracle.
    double const smallest_step = double(std::min<std::uint64_t>(t.minimum_period_us, first_hold_us)) / 1000000.;
    double const maximum_interval = double(t.maximum_interval_us) / 1000000.;
    double const nominal = double(t.filter_interval_us) / 1000000.;
    constexpr auto pi = std::numbers::pi_v<Scalar>;

    bool noise = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        noise &= nonnegative(e.process_noise.specific_force_variance(axis)) &&
                 nonnegative(e.process_noise.angular_rate_variance(axis)) &&
                 nonnegative(e.process_noise.accelerometer_bias_random_walk_variance_density(axis)) &&
                 nonnegative(e.process_noise.gyroscope_bias_random_walk_variance_density(axis));
    }
#if !FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
    Scalar const deviations[]{s.magnetic.heading_noise_rad,
                              s.magnetic.gate_sigma,
                              s.height.minimum_gnss_noise_m,
                              s.gnss.minimum_velocity_noise_m_s,
                              s.gnss.minimum_position_noise_m,
                              s.gnss.maximum_position_noise_m,
                              s.gnss.gate_sigma};
    bool squares = true;
    for (auto deviation : deviations)
    {
        squares &= positive(deviation * deviation);
    }
    std::uint64_t const durations[]{p.magnetic_lookup_interval_us,
                                    s.output.dead_reckoning_age_us,
                                    s.output.maximum_age_us,
                                    s.aiding.current_age_us,
                                    s.origin.retry_interval_us,
                                    s.origin.minimum_interval_us,
                                    s.origin.datum_maximum_age_us,
                                    s.magnetic.timing.fusion_timeout_us,
                                    s.magnetic.timing.maximum_interval_us,
                                    s.magnetic.maximum_heading_age_us,
                                    s.magnetic.context_maximum_age_us,
                                    s.imu.rest_maximum_age_us,
                                    s.height.context_maximum_age_us,
                                    s.gnss.timing.height_fusion_timeout_us,
                                    s.gnss.timing.height_data_timeout_us,
                                    s.gnss.timing.horizontal_timeout_us,
                                    s.gnss.maximum_aiding_age_us,
                                    s.gnss.maximum_sample_age_us,
                                    s.gnss.context_maximum_age_us};
    bool ages = true;
    for (auto duration : durations)
    {
        ages &= duration != 0;
    }

#endif

    // Ordered cross-owner acceptance clauses. Component constructors still
    // own their full local domains; this static validator is not the complete
    // constructor or timing/capacity admission contract.
    if (!(timing_domain(t) && timing_agrees(p.output.timing, t)))
    {
        return {"IMU/output timing agreement", sizeof("IMU/output timing agreement")};
    }

    if (!(positive(e.dt_min) && positive(e.dt_max) && !(e.dt_min > smallest_step) && !(e.dt_max < maximum_interval)))
    {
        return {"estimator dt bounds cover admitted intervals", sizeof("estimator dt bounds cover admitted intervals")};
    }

    if (!(!(p.startup.minimum_interval > minimum_period) && positive(p.output.minimum_interval_s) &&
          !(p.output.minimum_interval_s > smallest_step) && positive(p.output.maximum_interval_s) &&
          !(p.output.maximum_interval_s < maximum_interval)))
    {
        return {"startup/output dt bounds cover admitted intervals",
                sizeof("startup/output dt bounds cover admitted intervals")};
    }

    if (!(p.output.nominal_interval_s == nominal && s.imu.nominal_interval_s == nominal))
    {
        return {"nominal filter period agreement", sizeof("nominal filter period agreement")};
    }

    if (!(e.gravity_n(0) == 0 && e.gravity_n(1) == 0 && positive(e.gravity_n(2)) &&
          p.startup.gravity == e.gravity_n(2) && p.output.gravity_m_s2 == e.gravity_n(2)))
    {
        return {"NED gravity agreement", sizeof("NED gravity agreement")};
    }

    if (!(positive(e.minimum_quaternion_norm) && !(e.minimum_quaternion_norm > 1) &&
          positive(e.quaternion_squared_norm_tolerance) && !(e.quaternion_squared_norm_tolerance >= 1) &&
          p.output.minimum_quaternion_norm == e.minimum_quaternion_norm &&
          p.output.quaternion_squared_norm_tolerance == e.quaternion_squared_norm_tolerance))
    {
        return {"quaternion norm limits/agreement", sizeof("quaternion norm limits/agreement")};
    }

    if (!(nonnegative(s.imu.interval_history_weight) && nonnegative(s.imu.interval_sample_weight) &&
          s.imu.interval_history_weight + s.imu.interval_sample_weight == 1 && positive(s.imu.minimum_interval_ratio) &&
          !(s.imu.minimum_interval_ratio > 1) && positive(s.imu.maximum_interval_ratio) &&
          !(s.imu.maximum_interval_ratio < 1)))
    {
        return {"mean IMU period weights/bounds", sizeof("mean IMU period weights/bounds")};
    }

    if (!(positive(p.bias_learning.maximum_specific_force) && positive(p.bias_learning.maximum_angular_rate) &&
          positive(p.bias_learning.decay_time_constant)))
    {
        return {"bias learning motion limits", sizeof("bias learning motion limits")};
    }

    prefix_quality = true;

    if (!(
#if FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
            quality_accepted
#else
            gnss_domain(p)
#endif
            ))
    {
        return {"GNSS quality parameters", sizeof("GNSS quality parameters")};
    }

    if (!(noise))
    {
        return {"process noise variance/density", sizeof("process noise variance/density")};
    }

    if (!(positive(s.projection_radius_m)))
    {
        return {"projection_radius_m", sizeof("projection_radius_m")};
    }

    if (!(positive(s.gnss.gate_sigma)))
    {
        return {"gnss.gate_sigma", sizeof("gnss.gate_sigma")};
    }

    if (!(positive(s.gnss.maximum_position_noise_m)))
    {
        return {"gnss.maximum_position_noise_m", sizeof("gnss.maximum_position_noise_m")};
    }

    if (!(positive(s.gnss.minimum_position_noise_m)))
    {
        return {"gnss.minimum_position_noise_m", sizeof("gnss.minimum_position_noise_m")};
    }

    if (!(positive(s.gnss.minimum_velocity_noise_m_s)))
    {
        return {"gnss.minimum_velocity_noise_m_s", sizeof("gnss.minimum_velocity_noise_m_s")};
    }

    if (!(positive(s.gnss.vertical_variance_multiplier)))
    {
        return {"gnss.vertical_variance_multiplier", sizeof("gnss.vertical_variance_multiplier")};
    }

    if (!(positive(s.height.minimum_gnss_noise_m)))
    {
        return {"height.minimum_gnss_noise_m", sizeof("height.minimum_gnss_noise_m")};
    }

    if (!(positive(s.magnetic.gate_sigma)))
    {
        return {"magnetic.gate_sigma", sizeof("magnetic.gate_sigma")};
    }

    if (!(positive(s.magnetic.heading_noise_rad)))
    {
        return {"magnetic.heading_noise_rad", sizeof("magnetic.heading_noise_rad")};
    }

    if (!(positive(s.magnetic.maximum_heading_variance)))
    {
        return {"magnetic.maximum_heading_variance", sizeof("magnetic.maximum_heading_variance")};
    }

    if (!(positive(s.magnetic.noise_variance)))
    {
        return {"magnetic.noise_variance", sizeof("magnetic.noise_variance")};
    }

    if (!(positive(s.magnetic.field.minimum_horizontal_field)))
    {
        return {"magnetic.field.minimum_horizontal_field", sizeof("magnetic.field.minimum_horizontal_field")};
    }

    if (!(positive(s.origin.datum_maximum_distance_m)))
    {
        return {"origin.datum_maximum_distance_m", sizeof("origin.datum_maximum_distance_m")};
    }

    if (!(positive(s.origin.maximum_angle_rad)))
    {
        return {"origin.maximum_angle_rad", sizeof("origin.maximum_angle_rad")};
    }

    if (!(positive(s.origin.maximum_distance_m)))
    {
        return {"origin.maximum_distance_m", sizeof("origin.maximum_distance_m")};
    }

    if (!(positive(s.origin.maximum_speed_m_s)))
    {
        return {"origin.maximum_speed_m_s", sizeof("origin.maximum_speed_m_s")};
    }

    if (!(positive(s.origin.trigger_angle_rad)))
    {
        return {"origin.trigger_angle_rad", sizeof("origin.trigger_angle_rad")};
    }

    if (!(positive(s.origin.trigger_distance_m)))
    {
        return {"origin.trigger_distance_m", sizeof("origin.trigger_distance_m")};
    }

    if (!(positive(s.output.attitude_reset_resolution)))
    {
        return {"output.attitude_reset_resolution", sizeof("output.attitude_reset_resolution")};
    }

    if (!(positive(s.output.position_reset_resolution_m)))
    {
        return {"output.position_reset_resolution_m", sizeof("output.position_reset_resolution_m")};
    }

    if (!(positive(s.output.velocity_reset_resolution_m_s)))
    {
        return {"output.velocity_reset_resolution_m_s", sizeof("output.velocity_reset_resolution_m_s")};
    }

    prefix_squares = true;

    if (!(
#if FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
            squares_accepted
#else
            squares
#endif
            ))
    {
        return {"squared observation standard deviation/gate", sizeof("squared observation standard deviation/gate")};
    }

    prefix_durations = true;

    if (!(
#if FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
            durations_accepted
#else
            ages
#endif
            ))
    {
        return {"required nonzero duration", sizeof("required nonzero duration")};
    }

    if (!(positive(s.height.barometer_variance)))
    {
        return {"height.barometer_variance", sizeof("height.barometer_variance")};
    }

    if (!(nonnegative(p.geographic_precision.position_m) && nonnegative(p.geographic_precision.rotation)))
    {
        return {"geographic precision bounds", sizeof("geographic precision bounds")};
    }

    if (!(nonnegative(s.bias_limits.accelerometer) && nonnegative(s.bias_limits.gyroscope)))
    {
        return {"bias limits", sizeof("bias limits")};
    }

    if (!(nonnegative(s.imu.faulty_specific_force_variance)))
    {
        return {"faulty specific-force variance", sizeof("faulty specific-force variance")};
    }

    if (!(nonnegative(s.magnetic.acceleration_limit_m_s2) && !(s.magnetic.heading_noise_rad > pi) &&
          !(s.magnetic.field.minimum_horizontal_field < std::numeric_limits<Scalar>::min())))
    {
        return {"magnetic observability/heading limits", sizeof("magnetic observability/heading limits")};
    }

    if (!(nonnegative(s.magnetic.field.strength_tolerance) && nonnegative(s.magnetic.field.inclination_tolerance) &&
          !(s.magnetic.field.inclination_tolerance > pi) && nonnegative(s.magnetic.field.heading_tolerance) &&
          !(s.magnetic.field.heading_tolerance > pi)))
    {
        return {"magnetic field tolerances", sizeof("magnetic field tolerances")};
    }

    if (!(!(s.height.minimum_gnss_noise_m * s.height.minimum_gnss_noise_m > p.height.maximum_aided_gnss_variance)))
    {
        return {"GNSS height noise floor/cap", sizeof("GNSS height noise floor/cap")};
    }

    if (!(!(s.gnss.maximum_position_noise_m < s.gnss.minimum_position_noise_m)))
    {
        return {"GNSS position noise floor/cap", sizeof("GNSS position noise floor/cap")};
    }

    if (!(s.gnss.timing.horizontal_timeout_us <= std::numeric_limits<std::uint64_t>::max() / 2 &&
          s.magnetic.timing.maximum_interval_us <= std::numeric_limits<std::uint64_t>::max() / 2))
    {
        return {"doubled timeout overflow", sizeof("doubled timeout overflow")};
    }

    if (!(s.aiding.current_age_us <= s.aiding.maximum_age_us))
    {
        return {"current/maximum aiding age", sizeof("current/maximum aiding age")};
    }

    if (!(finite(s.origin.minimum_height_m) && finite(s.origin.maximum_height_m) &&
          !(s.origin.minimum_height_m >= s.origin.maximum_height_m) && positive(s.origin.maximum_latitude_deg) &&
          !(s.origin.maximum_latitude_deg > 90)))
    {
        return {"origin geographic domain", sizeof("origin geographic domain")};
    }

    if (!(!(s.origin.trigger_angle_rad > s.origin.maximum_angle_rad) &&
          !(s.origin.trigger_distance_m > s.origin.maximum_distance_m)))
    {
        return {"origin trigger/maximum bounds", sizeof("origin trigger/maximum bounds")};
    }
    return {};
}
} // namespace parameter_domain

void check_session_parameter_domain(session_proof::Session::Parameters const & parameters, unsigned character,
                                    bool accepted_quality)
{
    static_assert(!session_proof::Session::accumulated_imu && session_proof::Layout::barometer_aiding &&
                  !session_proof::Layout::ground_effect);
    parameter_domain::requested = &parameters;
    parameter_domain::squares_calls = parameter_domain::durations_calls = 0;
    parameter_domain::quality_accepted = accepted_quality;
    parameter_domain::requested_quality = &parameters.gnss_quality;
    parameter_domain::quality_calls = 0;
    auto const expected = parameter_domain::expected_error(parameters);
    auto const actual = session_proof::Session::parameter_error(parameters);
#if FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
    __ESBMC_assert(parameter_domain::quality_calls == unsigned(parameter_domain::prefix_quality) &&
                       parameter_domain::squares_calls == unsigned(parameter_domain::prefix_squares) &&
                       parameter_domain::durations_calls == unsigned(parameter_domain::prefix_durations),
                   "Static validation invokes each producer exactly when its preceding clauses are admitted");
#endif
    __ESBMC_assert((expected.reason == nullptr) == (actual == nullptr),
                   "Static session validation accepts exactly its complete cross-owner parameter domain");
    // Identical storage implies identical characters; otherwise check content.
    // No string-pooling assumption or literal-address equality is required.
    if (expected.reason != nullptr && actual != nullptr && actual != expected.reason && character < expected.size)
    {
        __ESBMC_assert(expected.reason[character] == actual[character],
                       "Static session validation reports the first rejected setting or relation");
    }
}

void verify_session_parameter_domain(session_proof::Session::Parameters parameters, unsigned character,
                                     session_proof::Scalar scalar, std::uint64_t left, std::uint64_t right,
                                     bool accepted_quality, bool accepted_squares, bool accepted_durations)
{
    parameter_domain::scalar_probe = scalar;
    parameter_domain::duration_probe = left;
    parameter_domain::squares_accepted = accepted_squares;
    parameter_domain::durations_accepted = accepted_durations;
    parameter_domain::check_finite(scalar);
    parameter_domain::check_minimum(left, right);
    // Universally quantify one diagnostic character, including the terminator.
    // This is complete string equality without a symbolic strcmp loop.
    check_session_parameter_domain(parameters, character, accepted_quality);
}

#if !FORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER
void check_session_parameter_gnss(session_proof::Session::Parameters const & parameters)
{
    auto const status = parameter_domain::Quality::validate_parameters(parameters.gnss_quality);
    __ESBMC_assert((status == formal_eskf::Status::success) == parameter_domain::gnss_domain(parameters),
                   "GNSS parameter producer admits exactly the declarative full IEEE domain");
}

void verify_session_parameter_gnss(session_proof::Session::Parameters parameters)
{
    check_session_parameter_gnss(parameters);
}
#endif
