// SPDX-License-Identifier: BSD-3-Clause

#include "parameter_frame.hpp"

namespace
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
// configurable gravity flag is checked separately against the accepted request.
// Typed values exclude padding; arbitrary prior values need not describe a
// reachable session for these setters to preserve them.
auto protocol_values(Session const & s)
{
    return std::array{static_cast<std::uint64_t>(s.m_velocity_seed_time_us),
                      static_cast<std::uint64_t>(s.m_time_us),
                      static_cast<std::uint64_t>(s.m_initialized),
                      static_cast<std::uint64_t>(s.m_fault),
                      static_cast<std::uint64_t>(s.m_parameters_valid),
                      static_cast<std::uint64_t>(s.m_configured),
                      static_cast<std::uint64_t>(s.m_msl_initialized),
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
                      static_cast<std::uint64_t>(s.m_frame_epoch),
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
                      static_cast<std::uint64_t>(s.m_statistics.rejections),
                      static_cast<std::uint64_t>(s.m_statistics.errors),
                      static_cast<std::uint64_t>(s.m_statistics.gaps),
                      static_cast<std::uint64_t>(s.m_statistics.mag_model_unavailable)};
}

// These snapshots cover estimator data, profiles and scalar protocol metadata.
// Nested component state/history frames remain separate obligations.
struct Snapshot
{
    Session::Configuration configuration;
    Controls controls;
    MagneticSettings magnetic;
    Session::SensorPositions positions;
    bool gravity, parameters_valid;
    std::uint64_t completed;
    session_proof::State state;
    session_proof::Covariance covariance;
    Session::types_type::parameter_type parameters;
    formal_eskf::runtime::InsSettings<double> settings;
    formal_eskf::runtime::GeographicPrecision precision;
    formal_eskf::AggregateLimits<double> limits;
    formal_eskf::runtime::ImuTiming timing;
    formal_eskf::runtime::GnssQualityParameters<double> quality;
    double average_imu_interval;
    decltype(protocol_values(std::declval<Session const &>())) protocol;

    explicit Snapshot(Session const & s)
        : configuration(s.m_configuration), controls(s.gnss_controls()), magnetic(s.m_magnetic_settings),
          positions(s.m_sensor_positions), gravity(s.m_gravity_enabled), parameters_valid(s.m_parameters_valid),
          completed(s.m_completed_fusion_us), state(s.m_state), covariance(s.m_covariance), parameters(s.m_parameters),
          settings(s.m_settings), precision(s.m_geographic_precision), limits(s.m_aggregate_limits),
          timing(s.m_imu_timing), quality(s.m_gnss.quality_parameters), average_imu_interval(s.m_average_imu_interval),
          protocol(protocol_values(s))
    {
    }

    void check_retained(Session const & s) const
    {
        __ESBMC_assert(startup_proof::same_state(s.m_state, state) &&
                           geographic_frame_proof::same_matrix(s.m_covariance, covariance),
                       "Session configuration preserves every nominal-state and covariance coefficient");
        __ESBMC_assert(construction_proof::same_estimator(s.m_parameters, parameters) &&
                           construction_proof::same_settings(s.m_settings, settings) &&
                           same(s.m_geographic_precision.position_m, precision.position_m) &&
                           same(s.m_geographic_precision.rotation, precision.rotation) &&
                           same(s.m_aggregate_limits.raw_angle_rad, limits.raw_angle_rad) &&
                           same(s.m_aggregate_limits.corrected_angle_rad, limits.corrected_angle_rad) &&
                           imu_proof::same_timing(s.m_imu_timing, timing) &&
                           same(s.m_average_imu_interval, average_imu_interval),
                       "Session configuration preserves estimator, deployment, precision and timing settings");

        // The check mask is already checked against the accepted request. GNSS
        // controls may replace that mask, but never any numerical quality limit.
        auto expected_quality = quality;
        expected_quality.enabled_checks = s.m_gnss.quality_parameters.enabled_checks;
        __ESBMC_assert(construction_proof::same_quality(s.m_gnss.quality_parameters, expected_quality),
                       "Session configuration preserves all GNSS quality limits and health duration");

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
        check_retained(s);
    }
};
} // namespace

void check_session_gravity_configuration(Session & owner, bool enabled)
{
    Snapshot const before{owner};
    bool const expected = owner.m_parameters_valid && !owner.m_fault && owner.m_time_us == 0;

    bool const accepted = owner.configure_gravity(enabled);
    __ESBMC_assert(accepted == expected && owner.m_gravity_enabled == (expected ? enabled : before.gravity),
                   "Gravity configuration is copied only before the first epoch of a valid healthy session");
    before.check(owner, expected, expected);
    __ESBMC_assert(same_controls(owner.gnss_controls(), before.controls) &&
                       same_magnetic(owner.m_magnetic_settings, before.magnetic) &&
                       same_positions(owner.m_sensor_positions, before.positions),
                   "Gravity configuration preserves the other installation and GNSS settings");
}

void check_session_magnetic_configuration(Session & owner, MagneticSettings settings)
{
    Snapshot const before{owner};
    auto const limit = Session::math_type::pi();
    bool const expected = owner.m_parameters_valid && !owner.m_fault && owner.m_time_us == 0 &&
                          std::isfinite(settings.saved_declination) && settings.saved_declination >= -limit &&
                          settings.saved_declination <= limit;
    auto const input = settings;

    bool const accepted = owner.configure_magnetic(settings);
    __ESBMC_assert(accepted == expected && (expected ? same_magnetic(owner.m_magnetic_settings, settings)
                                                     : same_magnetic(owner.m_magnetic_settings, before.magnetic)),
                   "Magnetic configuration requires finite inclusive declination bounds and unfrozen valid settings");
    before.check(owner, expected, expected);
    __ESBMC_assert(owner.m_gravity_enabled == before.gravity && same_controls(owner.gnss_controls(), before.controls) &&
                       same_positions(owner.m_sensor_positions, before.positions) && same_magnetic(settings, input),
                   "Magnetic configuration preserves its input and unrelated installation/GNSS settings");
}

void check_session_position_configuration(Session & owner, Session::SensorPositions positions)
{
    Snapshot const before{owner};
    bool finite = true;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        finite &= std::isfinite(positions.imu_b(axis)) && std::isfinite(positions.gnss_b(axis));
    }

    bool const expected = owner.m_parameters_valid && !owner.m_fault && owner.m_time_us == 0 && finite;
    auto const input = positions;

    bool const accepted = owner.configure_sensor_positions(positions);
    __ESBMC_assert(accepted == expected && (expected ? same_positions(owner.m_sensor_positions, positions)
                                                     : same_positions(owner.m_sensor_positions, before.positions)),
                   "Installation configuration copies all six finite coefficients only before the first valid epoch");
    before.check(owner, expected, expected);
    __ESBMC_assert(owner.m_gravity_enabled == before.gravity && same_controls(owner.gnss_controls(), before.controls) &&
                       same_magnetic(owner.m_magnetic_settings, before.magnetic) && same_positions(positions, input),
                   "Installation configuration preserves its input and unrelated magnetic/GNSS settings");
}

void check_session_gnss_configuration(Session & owner, Controls controls)
{
    Snapshot const before{owner};
    bool const expected = owner.m_parameters_valid && !owner.m_fault && owner.m_phase == Session::Phase::idle;
    bool const changed = expected && !same_controls(controls, before.controls);
    auto const input = controls;
    __ESBMC_assert(owner.gnss_controls_ready() == expected,
                   "GNSS control readiness uses the healthy idle event boundary");

    bool const accepted = owner.configure_gnss(controls);
    __ESBMC_assert(accepted == expected && (expected ? same_controls(owner.gnss_controls(), controls)
                                                     : same_controls(owner.gnss_controls(), before.controls)),
                   "Live GNSS controls copy every fusion/check bit together; rejected settings are retained");
    // Unlike startup-only settings, live GNSS rejection always names its own guard.
    before.check(owner, expected, changed, true);
    __ESBMC_assert(owner.m_gravity_enabled == before.gravity &&
                       same_magnetic(owner.m_magnetic_settings, before.magnetic) &&
                       same_positions(owner.m_sensor_positions, before.positions) && same_controls(controls, input),
                   "Live GNSS configuration preserves its input and installation settings");
}

void verify_session_gravity_configuration(Session owner, bool enabled)
{
    check_session_gravity_configuration(owner, enabled);
}

void verify_session_magnetic_configuration(Session owner, MagneticSettings settings)
{
    check_session_magnetic_configuration(owner, settings);
}

void verify_session_position_configuration(Session owner, Session::SensorPositions positions)
{
    check_session_position_configuration(owner, positions);
}

void verify_session_gnss_configuration(Session owner, Controls controls)
{
    check_session_gnss_configuration(owner, controls);
}

void check_session_configuration_view(Session const & owner)
{
    Snapshot const before{owner};
    auto const stored = owner.m_configuration;
    auto const view = owner.configuration();
    __ESBMC_assert(view.id == stored.id && view.revision == stored.revision &&
                       view.controls_revision == stored.controls_revision &&
                       view.controls_after_fusion_us == stored.controls_after_fusion_us &&
                       view.rejections == stored.rejections && view.error == stored.error &&
                       view.ready == (owner.m_configured && owner.m_parameters_valid && !owner.m_fault) &&
                       view.frozen == (owner.m_time_us != 0),
                   "Configuration view reports effective readiness, freeze and retained identity/error metadata");
    __ESBMC_assert(owner.m_configuration.id == stored.id && owner.m_configuration.revision == stored.revision &&
                       owner.m_configuration.controls_revision == stored.controls_revision &&
                       owner.m_configuration.controls_after_fusion_us == stored.controls_after_fusion_us &&
                       owner.m_configuration.rejections == stored.rejections &&
                       owner.m_configuration.error == stored.error && owner.m_configuration.ready == stored.ready &&
                       owner.m_configuration.frozen == stored.frozen,
                   "Reading configuration does not replace stored metadata with derived flags");
    before.check_retained(owner);
    __ESBMC_assert(owner.m_gravity_enabled == before.gravity && same_controls(owner.gnss_controls(), before.controls) &&
                       same_magnetic(owner.m_magnetic_settings, before.magnetic) &&
                       same_positions(owner.m_sensor_positions, before.positions),
                   "Configuration view preserves every mutable installation and GNSS setting");
}

void verify_session_configuration_view(Session owner) { check_session_configuration_view(owner); }
