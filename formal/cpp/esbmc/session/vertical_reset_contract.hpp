// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace formal_eskf::runtime
{
// Complete footprint of verify_session_vertical_reset. Field writes avoid
// exponential aggregate encoding when the session also resets its bias result.
// The actual owner type, input domain and surrounding caller remain unchanged.
template <> void VerticalAccelerationHealth<session_proof::Backend>::reset()
{
    m_state.likelihood = Likelihood::low;
    m_state.bad_clipping = false;
    m_state.bad_sample = false;
    m_state.bad_vertical_acceleration = false;
    m_state.last_bad_time_us = 0;
    m_state.last_good_time_us = 0;
    m_state.last_update_time_us = 0;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        m_state.clip_count[axis] = 0;
    }
}
} // namespace formal_eskf::runtime
