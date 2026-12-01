// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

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

// Only the declared configuration and protocol frame is claimed. State/P and
// unrelated component histories require their own frame obligations.
struct Snapshot
{
    Session::Configuration configuration;
    Controls controls;
    MagneticSettings magnetic;
    Session::SensorPositions positions;
    bool gravity, fault, initialized, configured, parameters_valid;
    Session::Phase phase;
    session_proof::Operation operation;
    std::uint64_t epoch, completed, seed_epoch, covariance_epoch, errors, faults;

    explicit Snapshot(Session const & s)
        : configuration(s.m_configuration), controls(s.gnss_controls()), magnetic(s.m_magnetic_settings),
          positions(s.m_sensor_positions), gravity(s.m_gravity_enabled), fault(s.m_fault), initialized(s.m_initialized),
          configured(s.m_configured), parameters_valid(s.m_parameters_valid), phase(s.m_phase),
          operation(s.m_operation), epoch(s.m_time_us), completed(s.m_completed_fusion_us),
          seed_epoch(s.m_seed_time_us), covariance_epoch(s.m_covariance_time_us), errors(s.m_statistics.errors),
          faults(s.m_fault_count)
    {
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
        __ESBMC_assert(s.m_fault == fault && s.m_initialized == initialized && s.m_configured == configured &&
                           s.m_parameters_valid == parameters_valid && s.m_phase == phase &&
                           s.m_operation == operation && s.m_time_us == epoch && s.m_completed_fusion_us == completed &&
                           s.m_seed_time_us == seed_epoch && s.m_covariance_time_us == covariance_epoch &&
                           s.m_statistics.errors == errors && s.m_fault_count == faults,
                       "Configuration does not initialize, advance, clear or latch a session fault");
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
}

void verify_session_configuration_view(Session owner) { check_session_configuration_view(owner); }
