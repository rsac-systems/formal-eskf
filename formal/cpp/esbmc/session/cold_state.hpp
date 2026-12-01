// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace session_proof
{
inline constexpr unsigned cold_field_count = 16;
inline constexpr unsigned configured_field = 1;

// Typed startup facts only: no padding bytes, configuration-domain claim or
// unrelated-owner frame. These are the premises consumed by seed/startup.
inline void cold_fields(Session const & owner, std::uint64_t (&fields)[cold_field_count])
{
    fields[0] = owner.m_initialized;
    fields[1] = owner.m_configured;
    fields[2] = owner.m_time_us;
    fields[3] = owner.m_seed_time_us;
    fields[4] = owner.m_covariance_time_us;
    fields[5] = static_cast<unsigned>(owner.m_phase);
    fields[6] = owner.m_imu_admissions;
    fields[7] = owner.m_imu_context.time_us;
    fields[8] = owner.m_observations.m_context.m_length;
    fields[9] = owner.m_observations.m_context.m_count;
    fields[10] = owner.m_observations.m_context.m_oldest;
    fields[11] = owner.m_observations.m_context.m_write;
    fields[12] = owner.m_imu_history.m_previous.time_us;
    fields[13] = owner.m_observations.m_seed_time_us;
    fields[14] = owner.m_output.m_current.time_us;
    fields[15] = owner.m_continuity.m_state.epoch_us;
}
} // namespace session_proof
