// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/settings_owners.cpp"
#include "session_settings_fixture.hpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible settings owner witness"); }

float nondet_float() { std::abort(); }

using namespace settings_history_proof;
using namespace settings_owner_proof;

using settings_owner_controls::populate;

int main()
{
    for (Setting setting : {Setting::gravity, Setting::magnetic, Setting::positions, Setting::gnss, Setting::view})
    {
        for (bool valid : {false, true})
        {
            for (bool fault : {false, true})
            {
                for (std::uint64_t epoch : {0U, 1000U})
                {
                    for (auto phase : {Session::Phase::idle, Session::Phase::magnetic_model})
                    {
                        Session owner{session_proof::profile::session_parameters<Session>()};
                        populate(owner);
                        owner.m_parameters_valid = valid;
                        owner.m_fault = fault;
                        owner.m_time_us = epoch;
                        owner.m_phase = phase;
                        Request request{};
                        request.setting = setting;
                        request.gravity = !owner.m_gravity_enabled;
                        request.magnetic = {true, true, .7};
                        request.positions.imu_b(0) = 1.;
                        request.positions.gnss_b(1) = 2.;
                        request.gnss = owner.gnss_controls();
                        request.gnss.fusion.velocity = !request.gnss.fusion.velocity;
                        request.gnss.checks.satellites = !request.gnss.checks.satellites;

                        // Each check starts from a fresh fixture. An erroneous
                        // write to a late slot must not become the next baseline.
                        auto check_owner = [&](auto check)
                        {
                            Session candidate{session_proof::profile::session_parameters<Session>()};
                            populate(candidate);
                            candidate.m_parameters_valid = valid;
                            candidate.m_fault = fault;
                            candidate.m_time_us = epoch;
                            candidate.m_phase = phase;
                            check(candidate, request);
                        };
                        check_owner(check_navigation);
                        check_owner(check_inertial);
                        check_owner(check_aiding);
                        check_owner(check_diagnostics);
                    }
                }
            }
        }
    }
}
