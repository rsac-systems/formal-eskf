// SPDX-License-Identifier: BSD-3-Clause

#include "settings_frame.hpp"
#include "settings_request.hpp"

namespace settings_owner_proof
{

void check_navigation(session_proof::Session & owner, settings_history_proof::Request const & request)
{
    NavigationSnapshot before, after;
    capture(owner, before);
    settings_history_proof::apply(owner, request);
    capture(owner, after);
    __ESBMC_assert(after.same(before), "Session settings preserve complete navigation owners");
}

void check_inertial(session_proof::Session & owner, settings_history_proof::Request const & request)
{
    InertialSnapshot before, after;
    capture(owner, before);
    settings_history_proof::apply(owner, request);
    capture(owner, after);
    __ESBMC_assert(after.same(before), "Session settings preserve complete inertial owners");
}

void check_aiding(session_proof::Session & owner, settings_history_proof::Request const & request)
{
    AidingSnapshot before, after;
    capture(owner, before);
    settings_history_proof::apply(owner, request);
    capture(owner, after);
    __ESBMC_assert(after.same(before), "Session settings preserve complete aiding owners");
}

void check_diagnostics(session_proof::Session & owner, settings_history_proof::Request const & request)
{
    DiagnosticsSnapshot before, after;
    capture(owner, before);
    settings_history_proof::apply(owner, request);
    capture(owner, after);
    __ESBMC_assert(after.same(before), "Session settings preserve complete diagnostics owners");
}

} // namespace settings_owner_proof

void verify_session_settings_navigation_owners(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_owner_proof::check_navigation(owner, request);
}

void verify_session_settings_inertial_owners(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_owner_proof::check_inertial(owner, request);
}

void verify_session_settings_aiding_owners(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_owner_proof::check_aiding(owner, request);
}

void verify_session_settings_diagnostics_owners(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_owner_proof::check_diagnostics(owner, request);
}
