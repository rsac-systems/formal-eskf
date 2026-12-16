// SPDX-License-Identifier: BSD-3-Clause

#define FORMAL_ESKF_PROOF_DIRECT_TIMING
#include "support.hpp"

using session_proof::Session;
using Timing = formal_eskf::runtime::TimingParameters;

void check_session_imu_preflight(Session::imu_history_type & owner, Timing parameters,
                                 formal_eskf::runtime::ImuTiming timing)
{
    bool const admissible = owner.can_configure(parameters, timing);
    bool const committed = owner.configure(parameters, timing);
    __ESBMC_assert(!admissible || committed, "Successful IMU preflight guarantees its matching configure can commit");
}

void check_session_observation_preflight(Session::observation_history_type & owner, Timing parameters)
{
    bool const admissible = owner.can_configure(parameters, session_proof::Layout::imu_capacity);
    bool const committed = owner.configure(parameters, session_proof::Layout::imu_capacity);
    __ESBMC_assert(!admissible || committed,
                   "Successful observation preflight guarantees its matching configure can commit");
}

void check_session_output_preflight(Session::output_predictor_type & owner, Timing parameters)
{
    bool const admissible = owner.can_configure(parameters);
    bool const committed = owner.configure(parameters);
    __ESBMC_assert(!admissible || committed,
                   "Successful output preflight guarantees its matching configure can commit");
}

void check_session_height_preflight(Session::height_type & owner, Timing parameters)
{
    bool const admissible = owner.can_configure(parameters);
    bool const committed = owner.configure_timing(parameters);
    __ESBMC_assert(!admissible || committed,
                   "Successful height preflight guarantees its matching configure can commit");
}

void verify_session_imu_preflight(Session::imu_history_type owner, Timing parameters,
                                  formal_eskf::runtime::ImuTiming timing)
{
    check_session_imu_preflight(owner, parameters, timing);
}

void verify_session_observation_preflight(Session::observation_history_type owner, Timing parameters)
{
    check_session_observation_preflight(owner, parameters);
}

void verify_session_output_preflight(Session::output_predictor_type owner, Timing parameters)
{
    check_session_output_preflight(owner, parameters);
}

void verify_session_height_preflight(Session::height_type owner, Timing parameters)
{
    check_session_height_preflight(owner, parameters);
}
