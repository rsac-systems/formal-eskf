// SPDX-License-Identifier: BSD-3-Clause

#include "support.hpp"
#define FORMAL_ESKF_PROOF_SESSION_TILT 1
#include "../tilt_alignment.cpp"

static_assert(std::is_same_v<tilt_proof::Backend, session_proof::Backend>);

void verify_session_tilt(tilt_proof::Alignment alignment, tilt_proof::Quaternion q, tilt_proof::Matrix P,
                         tilt_proof::Matrix rotation, tilt_proof::Matrix middle, tilt_proof::Matrix world)
{
    check_tilt_alignment(alignment, q, P, rotation, middle, world);
}
