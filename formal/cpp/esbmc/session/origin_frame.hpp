// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#ifndef FORMAL_ESKF_PROOF_ORIGIN_FRAME
#define FORMAL_ESKF_PROOF_ORIGIN_FRAME 0
#endif
// Origin coordinators inspect history metadata only. Payload access belongs
// to separately verified participants and must fail at this caller boundary.
// Native controls retain physical storage unless explicitly testing the boundary.
#if !FORMAL_ESKF_TEST_NATIVE || FORMAL_ESKF_PROOF_STARTUP_ARRAY
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 4
#include "origin_ground_storage.hpp"
#else
#include "startup_array.hpp"
#endif
#endif
#include "settings_frame.hpp"
#include "configuration_frame.hpp"
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME >= 6
#include "startup_history.hpp"
#endif

namespace origin_frame_proof
{
using session_proof::Session;
enum class Route
{
    selection,
    rebase,
    attachment
};
static_assert(FORMAL_ESKF_PROOF_ORIGIN_FRAME >= 0 && FORMAL_ESKF_PROOF_ORIGIN_FRAME <= 8);

#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
using Output = Session::output_predictor_type;
startup_history_proof::Output * expected_output;
Output const * bound_output;

void check_output(Output const & object)
{
    __ESBMC_assert(&object == bound_output && expected_output->unchanged(object),
                   "Origin caller preserves output fields outside the declared producer footprint");
}

void checkpoint_output(Output const & object)
{
    *expected_output = startup_history_proof::Output(object, expected_output->slot);
}

// Scratch is arbitrary even on a failed producer. The actual prepare/commit
// contracts separately own its values and all 64 payload positions. Caller
// payload access is rejected by startup_array.hpp; native controls use storage.
void prepare_output(Output & object, Output::RebaseCandidate const & scratch, bool prepared)
{
    check_output(object);
    object.m_rebase = scratch;
    object.m_rebase.prepared = prepared;
    checkpoint_output(object);
}

void commit_output(Output & object, Output::Sample const & current)
{
    check_output(object);
    __ESBMC_assert(object.m_rebase.prepared, "Origin caller commits only prepared output scratch");
    object.m_current = current;
    object.m_error = object.m_rebase.error;
    object.m_velocity_error_sum = object.m_rebase.velocity_sum;
    object.m_position_error_sum = object.m_rebase.position_sum;
    object.m_rebase.prepared = false;
    checkpoint_output(object);
}
#endif

template <Route Kind> struct Owners : settings_owner_proof::AllOwners
{
    static constexpr bool continuity = false;
    static constexpr bool navigation_frame = false;
    static constexpr bool origin_control = false;
    static constexpr bool tilt_alignment = false;
    static constexpr bool magnetic_heading = false;
    static constexpr bool origin = Kind != Route::attachment;
    static constexpr bool height_datum = Kind != Route::attachment;
    static constexpr bool height_aiding = Kind != Route::attachment;
    static constexpr bool resets = Kind != Route::attachment;
    static constexpr bool navigation_innovations = Kind != Route::attachment;
};

template <Route Kind> struct Protocol : session_configuration_proof::AllProtocol
{
    static constexpr bool frame_epoch = false;
    static constexpr bool msl = Kind != Route::attachment;
    static constexpr bool rejections = Kind != Route::selection;
};

template <Route Kind> struct Snapshot
{
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 0
    explicit Snapshot(Session const &) {}

    void check(Session const &) const {}
#elif FORMAL_ESKF_PROOF_ORIGIN_FRAME == 1
    session_configuration_proof::ProfileSnapshot profiles;
    Session::Configuration configuration;
    session_configuration_proof::Controls controls;
    session_configuration_proof::MagneticSettings magnetic;
    Session::SensorPositions positions;
    decltype(session_configuration_proof::protocol_values<Protocol<Kind>>(std::declval<Session const &>())) protocol;
    bool gravity, configured;

    explicit Snapshot(Session const & owner)
        : profiles(owner), configuration(owner.m_configuration), controls(owner.gnss_controls()),
          magnetic(owner.m_magnetic_settings), positions(owner.m_sensor_positions),
          protocol(session_configuration_proof::protocol_values<Protocol<Kind>>(owner)),
          gravity(owner.m_gravity_enabled), configured(owner.m_configured)
    {
    }

    void check(Session const & owner) const
    {
        using namespace session_configuration_proof;
        profiles.check_profiles(owner);
        auto const & c = owner.m_configuration;
        __ESBMC_assert(c.id == configuration.id && c.revision == configuration.revision &&
                           c.controls_revision == configuration.controls_revision &&
                           c.controls_after_fusion_us == configuration.controls_after_fusion_us &&
                           c.rejections == configuration.rejections && c.error == configuration.error &&
                           c.ready == configuration.ready && c.frozen == configuration.frozen &&
                           same_controls(owner.gnss_controls(), controls) &&
                           same_magnetic(owner.m_magnetic_settings, magnetic) &&
                           same_positions(owner.m_sensor_positions, positions) && owner.m_gravity_enabled == gravity &&
                           owner.m_configured == configured,
                       "Origin transaction preserves configuration, controls and physical sensor installation");
        auto const after = protocol_values<Protocol<Kind>>(owner);
        bool equal = true;
        for (unsigned field = 0; field < protocol.size(); ++field)
        {
            equal &= after[field] == protocol[field];
        }
        __ESBMC_assert(equal, "Origin transaction preserves every unrelated protocol field and statistic");
    }
#elif FORMAL_ESKF_PROOF_ORIGIN_FRAME <= 5
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 2
    using Values = settings_owner_proof::NavigationSnapshot;
#elif FORMAL_ESKF_PROOF_ORIGIN_FRAME == 3
    using Values = settings_owner_proof::InertialSnapshot;
#elif FORMAL_ESKF_PROOF_ORIGIN_FRAME == 4
    using Values = settings_owner_proof::AidingSnapshot;
#else
    using Values = settings_owner_proof::DiagnosticsSnapshot;
#endif
    Values before;

    static void capture(Session const & owner, Values & values)
    {
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 4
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
        __ESBMC_assert(after.same(before), "Origin transaction preserves every unrelated nested owner");
    }
#elif FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    startup_history_proof::Output expected;

    explicit Snapshot(Session const & owner)
        : expected(owner.m_output, nondet_session_history_slot() % session_proof::Layout::imu_capacity)
    {
        expected_output = &expected;
        bound_output = &owner.m_output;
    }

    void check(Session const & owner) const { check_output(owner.m_output); }
#else
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 6
    using Values = startup_history_proof::Imu;

    static auto const & component(Session const & owner) { return owner.m_imu_history; }
#else
    using Values = startup_history_proof::Observations;

    static auto const & component(Session const & owner) { return owner.m_observations; }
#endif
    Values before;

    explicit Snapshot(Session const & owner)
        : before(component(owner), nondet_session_history_slot() % session_proof::Layout::context_capacity)
    {
    }

    void check(Session const & owner) const
    {
        __ESBMC_assert(before.unchanged(component(owner)),
                       "Origin transaction preserves source identities, complete metadata and raw history payloads");
    }
#endif
};
} // namespace origin_frame_proof
