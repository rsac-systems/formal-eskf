// SPDX-License-Identifier: BSD-3-Clause

#include "cold_state.hpp"

using namespace session_proof;

bool check_session_timing_cold_frame(session_proof::Session & owner, formal_eskf::runtime::TimingParameters parameters)
{
    std::uint64_t before[cold_field_count], after[cold_field_count];
    cold_fields(owner, before);
    bool const accepted = owner.configure_timing(parameters);
    __ESBMC_assert(!accepted || owner.m_configured,
                   "Actual timing acceptance establishes the configured startup premise");
    cold_fields(owner, after);
    for (unsigned field = 0; field < cold_field_count; ++field)
    {
        // Timing configuration is allowed to set its own ready flag.
        if (field != configured_field)
        {
            __ESBMC_assert(after[field] == before[field],
                           "Actual timing configuration preserves every declared startup premise");
        }
    }
    return accepted;
}

void verify_session_timing_cold_frame(session_proof::Session owner, formal_eskf::runtime::TimingParameters parameters)
{
    check_session_timing_cold_frame(owner, parameters);
}
