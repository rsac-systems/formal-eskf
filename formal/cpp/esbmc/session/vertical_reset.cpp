// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"

using session_proof::Session;

void verify_session_vertical_reset(Session::vertical_health_type owner)
{
    owner.reset();
    auto const & result = owner.state();
    __ESBMC_assert(result.likelihood == Session::vertical_health_type::Likelihood::low && !result.bad_clipping &&
                       !result.bad_sample && !result.bad_vertical_acceleration && result.last_bad_time_us == 0 &&
                       result.last_good_time_us == 0 && result.last_update_time_us == 0,
                   "Vertical reset clears every qualification flag and clock");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(result.clip_count[axis] == 0, "Vertical reset clears all clipping history");
    }
}
