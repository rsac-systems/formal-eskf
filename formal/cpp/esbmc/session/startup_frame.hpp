// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6 && !FORMAL_ESKF_TEST_NATIVE
#include "startup_array.hpp"
#endif

#include "settings_frame.hpp"
#include "configuration_frame.hpp"

#ifndef FORMAL_ESKF_PROOF_STARTUP_FRAME
#define FORMAL_ESKF_PROOF_STARTUP_FRAME 0
#endif

#if FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6
#include "startup_history.hpp"
#endif

#if FORMAL_ESKF_PROOF_STARTUP_FRAME <= 5
static_assert(FORMAL_ESKF_PROOF_STARTUP_FRAME >= 1 && FORMAL_ESKF_PROOF_STARTUP_FRAME <= 5);
#else
static_assert(FORMAL_ESKF_PROOF_STARTUP_FRAME >= 6 && FORMAL_ESKF_PROOF_STARTUP_FRAME <= 8);
#endif

namespace startup_frame_proof
{
using session_proof::Session;
enum class Route
{
    ordinary,
    attitude,
    navigation,
    seed
};

// These complete participants have separate producer frames. All other nested
// owners remain in the projection, including inactive arrays and workspaces.
template <Route Kind> struct Owners : settings_owner_proof::AllOwners
{
    static constexpr bool startup = Kind != Route::ordinary;
    static constexpr bool continuity = false;
    static constexpr bool gravity = Kind == Route::seed;
    static constexpr bool bias_learning_result = Kind == Route::seed;
    static constexpr bool vertical_health = Kind == Route::seed;
    static constexpr bool accelerometer_stability = false;
    static constexpr bool gyroscope_stability = false;
    static constexpr bool height_aiding = false;
    static constexpr bool tilt_alignment = Kind == Route::seed || Kind == Route::ordinary;
    static constexpr bool imu_context = Kind == Route::seed;
    static constexpr bool context = Kind == Route::seed;
    static constexpr bool diagnostic_imu_source = Kind == Route::seed;
    static constexpr bool filtered_imu_source = Kind != Route::ordinary;
    static constexpr bool origin = Kind != Route::navigation;
    static constexpr bool navigation_frame = Kind != Route::navigation;
    static constexpr bool height_datum = Kind != Route::navigation;
    static constexpr bool origin_control = Kind != Route::navigation;
};

template <Route Kind> auto retained_protocol(Session const & s)
{
    return std::array{
        Kind != Route::navigation ? static_cast<std::uint64_t>(s.m_velocity_seed_time_us) : 0,
        Kind == Route::seed ? static_cast<std::uint64_t>(s.m_time_us) : 0,
        static_cast<std::uint64_t>(s.m_parameters_valid),
        Kind != Route::navigation ? static_cast<std::uint64_t>(s.m_msl_initialized) : 0,
        static_cast<std::uint64_t>(s.m_heading_reference_id),
        (Kind == Route::ordinary || Kind == Route::seed) ? static_cast<std::uint64_t>(s.m_heading_reference) : 0,
        static_cast<std::uint64_t>(s.m_gravity_clipping_available),
        static_cast<std::uint64_t>(s.m_zero_velocity_imu_valid),
        static_cast<std::uint64_t>(s.m_bias_stability_completion),
        static_cast<std::uint64_t>(s.m_bias_stability_hold),
        static_cast<std::uint64_t>(s.m_bias_stability_in_air),
        (Kind == Route::ordinary || Kind == Route::seed) ? static_cast<std::uint64_t>(s.m_heading_aligned) : 0,
        (Kind == Route::ordinary || Kind == Route::seed) ? static_cast<std::uint64_t>(s.m_external_heading) : 0,
        static_cast<std::uint64_t>(s.m_mag_model_origin_time),
        static_cast<std::uint64_t>(s.m_phase),
        static_cast<std::uint64_t>(s.m_session_id),
        static_cast<std::uint64_t>(s.m_evaluation_order),
        static_cast<std::uint64_t>(s.m_frame_epoch),
        static_cast<std::uint64_t>(s.m_completed_fusion_us),
        static_cast<std::uint64_t>(s.m_prediction_attempts),
        static_cast<std::uint64_t>(s.m_output_prediction_attempts),
        Kind == Route::seed ? static_cast<std::uint64_t>(s.m_imu_admissions) : 0,
        Kind != Route::ordinary ? static_cast<std::uint64_t>(s.m_imu_rejections) : 0,
        Kind == Route::seed ? static_cast<std::uint64_t>(s.m_imu_raw_time_us) : 0,
        Kind == Route::seed ? static_cast<std::uint64_t>(s.m_imu_arrival_time_us) : 0,
        static_cast<std::uint64_t>(s.m_delayed_imu_arrival_us),
        Kind == Route::seed ? static_cast<std::uint64_t>(s.m_imu_admission) : 0,
        Kind == Route::seed ? static_cast<std::uint64_t>(s.m_operation) : 0,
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
        Kind == Route::seed ? static_cast<std::uint64_t>(s.m_statistics.rejections) : 0,
        static_cast<std::uint64_t>(s.m_statistics.gaps),
        static_cast<std::uint64_t>(s.m_statistics.mag_model_unavailable),
        static_cast<std::uint64_t>(s.m_gravity_enabled),
        static_cast<std::uint64_t>(s.m_configured)};
}

template <Route Kind> struct Metadata
{
    session_configuration_proof::ProfileSnapshot profiles;
    Session::Configuration configuration;
    session_configuration_proof::Controls controls;
    session_configuration_proof::MagneticSettings magnetic;
    Session::SensorPositions positions;
    decltype(retained_protocol<Kind>(std::declval<Session const &>())) protocol;

    explicit Metadata(Session const & owner)
        : profiles(owner), configuration(owner.m_configuration), controls(owner.gnss_controls()),
          magnetic(owner.m_magnetic_settings), positions(owner.m_sensor_positions),
          protocol(retained_protocol<Kind>(owner))
    {
    }

    void check(Session const & owner) const
    {
        using namespace session_configuration_proof;
        profiles.check_profiles(owner, Kind == Route::seed);
        auto const & c = owner.m_configuration;
        __ESBMC_assert(c.id == configuration.id && c.revision == configuration.revision &&
                           c.controls_revision == configuration.controls_revision &&
                           c.controls_after_fusion_us == configuration.controls_after_fusion_us &&
                           c.rejections == configuration.rejections && c.error == configuration.error &&
                           c.ready == configuration.ready && c.frozen == configuration.frozen &&
                           same_controls(owner.gnss_controls(), controls) &&
                           same_magnetic(owner.m_magnetic_settings, magnetic) &&
                           same_positions(owner.m_sensor_positions, positions),
                       "Startup retains complete configuration, live masks and installation settings");
        auto const after = retained_protocol<Kind>(owner);
        bool equal = true;
        for (unsigned field = 0; field < protocol.size(); ++field)
        {
            equal &= after[field] == protocol[field];
        }
        __ESBMC_assert(equal, "Startup retains every unrelated scalar protocol field and statistic");
    }
};

// One fixed projection per solver profile avoids building a full session copy.
// Every projection uses the same actual caller and unrestricted result domain.
template <Route Kind> struct Snapshot
{
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 1
    Metadata<Kind> before;

    explicit Snapshot(Session const & owner) : before(owner) {}

    void check(Session const & owner) const { before.check(owner); }
#elif FORMAL_ESKF_PROOF_STARTUP_FRAME >= 2 && FORMAL_ESKF_PROOF_STARTUP_FRAME <= 5
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 2
    using Values = settings_owner_proof::NavigationSnapshot;
#elif FORMAL_ESKF_PROOF_STARTUP_FRAME == 3
    using Values = settings_owner_proof::InertialSnapshot;
#elif FORMAL_ESKF_PROOF_STARTUP_FRAME == 4
    using Values = settings_owner_proof::AidingSnapshot;
#else
    using Values = settings_owner_proof::DiagnosticsSnapshot;
#endif
    Values before;

    static void capture(Session const & owner, Values & values)
    {
#if FORMAL_ESKF_PROOF_STARTUP_FRAME == 4
        settings_owner_proof::capture<true, Owners<Kind>>(owner, values);
#else
        settings_owner_proof::capture<Owners<Kind>>(owner, values);
#endif
    }

    explicit Snapshot(Session const & owner) { capture(owner, before); }

    void check(Session const & owner) const
    {
        Values after;
        capture(owner, after);
        __ESBMC_assert(after.same(before), "Startup retains complete unrelated nested owners");
    }
#else
    startup_history_proof::Frame before;

    explicit Snapshot(Session const & owner)
        : before(owner, nondet_session_history_slot() % session_proof::Layout::context_capacity)
    {
        static_assert(session_proof::Layout::context_capacity >= session_proof::Layout::imu_capacity &&
                      session_proof::Layout::context_capacity >= session_proof::Layout::gnss_capacity &&
                      session_proof::Layout::context_capacity >= session_proof::Layout::magnetic_capacity &&
                      session_proof::Layout::context_capacity >= session_proof::Layout::barometer_capacity);
    }

    void check(Session const & owner) const
    {
        __ESBMC_assert(&owner == before.owner, "History frame checks its original caller");
        before.check();
        startup_history_proof::active = nullptr;
    }
#endif
};
} // namespace startup_frame_proof
