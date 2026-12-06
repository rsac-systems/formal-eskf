// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "parameter_frame.hpp"

namespace session_configuration_proof
{
using session_proof::same;
using session_proof::Session;
using Controls = formal_eskf::runtime::GnssControls;
using MagneticSettings = Session::magnetic_model_type::Settings;

bool same_controls(Controls const & a, Controls const & b)
{
    return a.fusion.horizontal_position == b.fusion.horizontal_position && a.fusion.height == b.fusion.height &&
           a.fusion.velocity == b.fusion.velocity && a.checks.satellites == b.checks.satellites &&
           a.checks.pdop == b.checks.pdop && a.checks.horizontal_accuracy == b.checks.horizontal_accuracy &&
           a.checks.vertical_accuracy == b.checks.vertical_accuracy &&
           a.checks.speed_accuracy == b.checks.speed_accuracy &&
           a.checks.horizontal_drift == b.checks.horizontal_drift &&
           a.checks.vertical_drift == b.checks.vertical_drift &&
           a.checks.horizontal_speed == b.checks.horizontal_speed &&
           a.checks.vertical_speed == b.checks.vertical_speed && a.checks.spoofed == b.checks.spoofed;
}

bool same_magnetic(MagneticSettings const & a, MagneticSettings const & b)
{
    return a.geographic_heading == b.geographic_heading && a.saved_heading == b.saved_heading &&
           same(a.saved_declination, b.saved_declination);
}

bool same_positions(Session::SensorPositions const & a, Session::SensorPositions const & b)
{
    bool equal = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal &= same(a.imu_b(axis), b.imu_b(axis)) && same(a.gnss_b(axis), b.gnss_b(axis));
    }
    return equal;
}

// All top-level integer/enum/boolean protocol fields and Statistics. The
// configurable gravity and timing-ready flags are checked at each caller boundary.
// Typed values exclude padding; arbitrary prior values need not describe a
// reachable session for these setters to preserve them.
struct AllProtocol
{
    static constexpr bool frame_epoch = true;
    static constexpr bool msl = true;
    static constexpr bool rejections = true;
};

template <typename Scope = AllProtocol> auto protocol_values(Session const & s)
{
    return std::array{static_cast<std::uint64_t>(s.m_velocity_seed_time_us),
                      static_cast<std::uint64_t>(s.m_time_us),
                      static_cast<std::uint64_t>(s.m_initialized),
                      static_cast<std::uint64_t>(s.m_fault),
                      static_cast<std::uint64_t>(s.m_parameters_valid),
                      Scope::msl ? static_cast<std::uint64_t>(s.m_msl_initialized) : std::uint64_t{0},
                      static_cast<std::uint64_t>(s.m_seed_time_us),
                      static_cast<std::uint64_t>(s.m_heading_reference_id),
                      static_cast<std::uint64_t>(s.m_heading_reference),
                      static_cast<std::uint64_t>(s.m_gravity_clipping_available),
                      static_cast<std::uint64_t>(s.m_zero_velocity_imu_valid),
                      static_cast<std::uint64_t>(s.m_bias_stability_completion),
                      static_cast<std::uint64_t>(s.m_bias_stability_hold),
                      static_cast<std::uint64_t>(s.m_bias_stability_in_air),
                      static_cast<std::uint64_t>(s.m_heading_aligned),
                      static_cast<std::uint64_t>(s.m_external_heading),
                      static_cast<std::uint64_t>(s.m_mag_model_origin_time),
                      static_cast<std::uint64_t>(s.m_failure_status),
                      static_cast<std::uint64_t>(s.m_phase),
                      static_cast<std::uint64_t>(s.m_session_id),
                      static_cast<std::uint64_t>(s.m_evaluation_order),
                      Scope::frame_epoch ? static_cast<std::uint64_t>(s.m_frame_epoch) : std::uint64_t{0},
                      static_cast<std::uint64_t>(s.m_completed_fusion_us),
                      static_cast<std::uint64_t>(s.m_prediction_attempts),
                      static_cast<std::uint64_t>(s.m_output_prediction_attempts),
                      static_cast<std::uint64_t>(s.m_fault_count),
                      static_cast<std::uint64_t>(s.m_imu_admissions),
                      static_cast<std::uint64_t>(s.m_imu_rejections),
                      static_cast<std::uint64_t>(s.m_imu_raw_time_us),
                      static_cast<std::uint64_t>(s.m_imu_arrival_time_us),
                      static_cast<std::uint64_t>(s.m_delayed_imu_arrival_us),
                      static_cast<std::uint64_t>(s.m_imu_admission),
                      static_cast<std::uint64_t>(s.m_covariance_time_us),
                      static_cast<std::uint64_t>(s.m_operation),
                      static_cast<std::uint64_t>(s.m_failure_operation),
                      static_cast<std::uint64_t>(s.m_gnss_quality_evaluated),
                      static_cast<std::uint64_t>(s.m_gnss_selection),
                      static_cast<std::uint64_t>(s.m_magnetic_quality_evaluated),
                      static_cast<std::uint64_t>(s.m_pending_position_valid),
                      static_cast<std::uint64_t>(s.m_pending_origin_updated),
                      static_cast<std::uint64_t>(s.m_statistics.arrival_rejections),
                      static_cast<std::uint64_t>(s.m_statistics.rate_rejections),
                      static_cast<std::uint64_t>(s.m_statistics.stale_arrivals),
                      static_cast<std::uint64_t>(s.m_statistics.source_discards),
                      static_cast<std::uint64_t>(s.m_statistics.overflows),
                      static_cast<std::uint64_t>(s.m_statistics.retired_observations),
                      static_cast<std::uint64_t>(s.m_statistics.max_fusion_age),
                      static_cast<std::uint64_t>(s.m_statistics.predictions),
                      static_cast<std::uint64_t>(s.m_statistics.baro_updates),
                      Scope::rejections ? static_cast<std::uint64_t>(s.m_statistics.rejections) : std::uint64_t{0},
                      static_cast<std::uint64_t>(s.m_statistics.errors),
                      static_cast<std::uint64_t>(s.m_statistics.gaps),
                      static_cast<std::uint64_t>(s.m_statistics.mag_model_unavailable)};
}

// These snapshots cover estimator data, profiles and scalar protocol metadata.
// Nested component state/history frames remain separate obligations.
struct ProfileSnapshot
{
    Session::types_type::parameter_type parameters;
    formal_eskf::runtime::InsSettings<double> settings;
    formal_eskf::runtime::GeographicPrecision precision;
    formal_eskf::AggregateLimits<double> limits;
    formal_eskf::runtime::ImuTiming timing;
    formal_eskf::runtime::GnssQualityParameters<double> quality;
    double average_imu_interval;

    explicit ProfileSnapshot(Session const & s)
        : parameters(s.m_parameters), settings(s.m_settings), precision(s.m_geographic_precision),
          limits(s.m_aggregate_limits), timing(s.m_imu_timing), quality(s.m_gnss.quality_parameters),
          average_imu_interval(s.m_average_imu_interval)
    {
    }

    void check_profiles(Session const & s, bool retain_average = true) const
    {
        __ESBMC_assert(construction_proof::same_estimator(s.m_parameters, parameters) &&
                           construction_proof::same_settings(s.m_settings, settings) &&
                           same(s.m_geographic_precision.position_m, precision.position_m) &&
                           same(s.m_geographic_precision.rotation, precision.rotation) &&
                           same(s.m_aggregate_limits.raw_angle_rad, limits.raw_angle_rad) &&
                           same(s.m_aggregate_limits.corrected_angle_rad, limits.corrected_angle_rad) &&
                           imu_proof::same_timing(s.m_imu_timing, timing) &&
                           (!retain_average || same(s.m_average_imu_interval, average_imu_interval)),
                       "Session configuration preserves estimator, deployment, precision and timing settings");

        // The check mask is already checked against the accepted request. GNSS
        // controls may replace that mask, but never any numerical quality limit.
        auto expected_quality = quality;
        expected_quality.enabled_checks = s.m_gnss.quality_parameters.enabled_checks;
        __ESBMC_assert(construction_proof::same_quality(s.m_gnss.quality_parameters, expected_quality),
                       "Session configuration preserves all GNSS quality limits and health duration");
    }
};

struct Snapshot : ProfileSnapshot
{
    Session::Configuration configuration;
    Controls controls;
    MagneticSettings magnetic;
    Session::SensorPositions positions;
    bool gravity, parameters_valid, configured;
    std::uint64_t completed;
    session_proof::State state;
    session_proof::Covariance covariance;
    decltype(protocol_values(std::declval<Session const &>())) protocol;

    explicit Snapshot(Session const & s)
        : ProfileSnapshot(s), configuration(s.m_configuration), controls(s.gnss_controls()),
          magnetic(s.m_magnetic_settings), positions(s.m_sensor_positions), gravity(s.m_gravity_enabled),
          parameters_valid(s.m_parameters_valid), configured(s.m_configured), completed(s.m_completed_fusion_us),
          state(s.m_state), covariance(s.m_covariance), protocol(protocol_values(s))
    {
    }

    void check_retained(Session const & s) const
    {
        __ESBMC_assert(startup_proof::same_state(s.m_state, state) &&
                           geographic_frame_proof::same_matrix(s.m_covariance, covariance),
                       "Session configuration preserves every nominal-state and covariance coefficient");
        check_profiles(s);

        auto const actual_protocol = protocol_values(s);
        bool retained = true;
        for (unsigned field = 0; field < protocol.size(); ++field)
        {
            retained &= actual_protocol[field] == protocol[field];
        }
        __ESBMC_assert(retained, "Session configuration preserves all scalar protocol fields and statistics");
    }

    void check(Session const & s, bool accepted, bool changed, bool live = false) const
    {
        auto const & c = s.m_configuration;
        __ESBMC_assert(c.id == configuration.id && c.revision == configuration.revision + changed &&
                           c.rejections == configuration.rejections + !accepted &&
                           c.controls_revision == configuration.controls_revision + (live && changed) &&
                           c.controls_after_fusion_us ==
                               (live && changed ? completed : configuration.controls_after_fusion_us) &&
                           c.ready == configuration.ready && c.frozen == configuration.frozen,
                       "Configuration records only accepted changes, rejections and the completed live-control epoch");
        __ESBMC_assert(accepted ? c.error == nullptr
                                : (!live && !parameters_valid ? c.error == configuration.error : c.error != nullptr),
                       "Configuration acceptance clears errors; rejection retains or identifies its reason");
        __ESBMC_assert(s.m_configured == configured, "Settings preserve timing configuration readiness");
        check_retained(s);
    }
};
} // namespace session_configuration_proof
