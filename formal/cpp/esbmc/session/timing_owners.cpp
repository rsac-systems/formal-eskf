// SPDX-License-Identifier: BSD-3-Clause

#include "settings_frame.hpp"
#include "configuration_frame.hpp"

#ifndef FORMAL_ESKF_TEST_NATIVE
#include "timing_contract.hpp"
#endif

namespace timing_owner_proof
{
using session_proof::Session;
using Timing = formal_eskf::runtime::TimingParameters;

bool check_metadata(Session & owner, Timing const & request)
{
    using namespace session_configuration_proof;
    Snapshot const before{owner};
    bool const accepted = owner.configure_timing(request);
    before.check_retained(owner);
    __ESBMC_assert(owner.m_gravity_enabled == before.gravity && same_controls(owner.gnss_controls(), before.controls) &&
                       same_magnetic(owner.m_magnetic_settings, before.magnetic) &&
                       same_positions(owner.m_sensor_positions, before.positions),
                   "Timing preserves all other startup settings and live GNSS masks");
    auto const & a = owner.m_configuration;
    auto const & b = before.configuration;
    __ESBMC_assert(a.id == b.id && a.controls_revision == b.controls_revision &&
                       a.controls_after_fusion_us == b.controls_after_fusion_us && a.ready == b.ready &&
                       a.frozen == b.frozen,
                   "Timing preserves configuration identity and live-control metadata");
    // Functional coordination separately checks configured, revision, rejection
    // count and error provenance; no rollback premise is introduced here.
    return accepted;
}

bool check_navigation(Session & owner, Timing const & request)
{
    settings_owner_proof::NavigationSnapshot before, after;
    settings_owner_proof::capture(owner, before);
    bool const accepted = owner.configure_timing(request);
    settings_owner_proof::capture(owner, after);
    __ESBMC_assert(after.same(before), "Timing preserves complete unrelated navigation owners");
    return accepted;
}

bool check_inertial(Session & owner, Timing const & request)
{
    settings_owner_proof::InertialSnapshot before, after;
    settings_owner_proof::capture(owner, before);
    bool const accepted = owner.configure_timing(request);
    settings_owner_proof::capture(owner, after);
    __ESBMC_assert(after.same(before), "Timing preserves complete unrelated inertial owners");
    return accepted;
}

bool check_aiding(Session & owner, Timing const & request)
{
    settings_owner_proof::AidingSnapshot before, after;
    settings_owner_proof::capture<false>(owner, before);
    bool const accepted = owner.configure_timing(request);
    settings_owner_proof::capture<false>(owner, after);
    __ESBMC_assert(after.same(before), "Timing preserves complete unrelated aiding owners");
    return accepted;
}

bool check_diagnostics(Session & owner, Timing const & request)
{
    settings_owner_proof::DiagnosticsSnapshot before, after;
    settings_owner_proof::capture(owner, before);
    bool const accepted = owner.configure_timing(request);
    settings_owner_proof::capture(owner, after);
    __ESBMC_assert(after.same(before), "Timing preserves complete unrelated diagnostics owners");
    return accepted;
}

} // namespace timing_owner_proof

#ifndef FORMAL_ESKF_TEST_NATIVE
void verify_session_timing_metadata_frame(session_proof::Session owner, timing_owner_proof::Timing request,
                                          session_timing_proof::Decisions outcomes)
{
    static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect);
    __ESBMC_assert(session_proof::Layout::barometer_aiding,
                   "Runtime layout agrees with the compiled barometer profile");
    session_timing_proof::owner = &owner;
    session_timing_proof::requested = request;
    session_timing_proof::decisions = outcomes;
    session_timing_proof::preflights = session_timing_proof::commits = 0;
    timing_owner_proof::check_metadata(owner, request);
}

void verify_session_timing_navigation_frame(session_proof::Session owner, timing_owner_proof::Timing request,
                                            session_timing_proof::Decisions outcomes)
{
    static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect);
    __ESBMC_assert(session_proof::Layout::barometer_aiding,
                   "Runtime layout agrees with the compiled barometer profile");
    session_timing_proof::owner = &owner;
    session_timing_proof::requested = request;
    session_timing_proof::decisions = outcomes;
    session_timing_proof::preflights = session_timing_proof::commits = 0;
    timing_owner_proof::check_navigation(owner, request);
}

void verify_session_timing_inertial_frame(session_proof::Session owner, timing_owner_proof::Timing request,
                                          session_timing_proof::Decisions outcomes)
{
    static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect);
    __ESBMC_assert(session_proof::Layout::barometer_aiding,
                   "Runtime layout agrees with the compiled barometer profile");
    session_timing_proof::owner = &owner;
    session_timing_proof::requested = request;
    session_timing_proof::decisions = outcomes;
    session_timing_proof::preflights = session_timing_proof::commits = 0;
    timing_owner_proof::check_inertial(owner, request);
}

void verify_session_timing_aiding_frame(session_proof::Session owner, timing_owner_proof::Timing request,
                                        session_timing_proof::Decisions outcomes)
{
    static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect);
    __ESBMC_assert(session_proof::Layout::barometer_aiding,
                   "Runtime layout agrees with the compiled barometer profile");
    session_timing_proof::owner = &owner;
    session_timing_proof::requested = request;
    session_timing_proof::decisions = outcomes;
    session_timing_proof::preflights = session_timing_proof::commits = 0;
    timing_owner_proof::check_aiding(owner, request);
}

void verify_session_timing_diagnostics_frame(session_proof::Session owner, timing_owner_proof::Timing request,
                                             session_timing_proof::Decisions outcomes)
{
    static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect);
    __ESBMC_assert(session_proof::Layout::barometer_aiding,
                   "Runtime layout agrees with the compiled barometer profile");
    session_timing_proof::owner = &owner;
    session_timing_proof::requested = request;
    session_timing_proof::decisions = outcomes;
    session_timing_proof::preflights = session_timing_proof::commits = 0;
    timing_owner_proof::check_diagnostics(owner, request);
}

#endif
