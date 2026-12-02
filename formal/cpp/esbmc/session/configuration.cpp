// SPDX-License-Identifier: BSD-3-Clause

#include "configuration_frame.hpp"

using namespace session_configuration_proof;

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
