// SPDX-License-Identifier: BSD-3-Clause

#include "history_frame.hpp"
#include "settings_request.hpp"

namespace settings_history_proof
{
void check_imu(Session & owner, Request const & request)
{
    history_frame_proof::check_imu(owner, [&] { apply(owner, request); });
}

void check_output(Session & owner, Request const & request)
{
    history_frame_proof::check_output(owner, [&] { apply(owner, request); });
}

void check_observations(Session & owner, Request const & request)
{
    history_frame_proof::check_observations(owner, [&] { apply(owner, request); });
}

} // namespace settings_history_proof

void verify_session_settings_imu_history(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_history_proof::check_imu(owner, request);
}

void verify_session_settings_output_history(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_history_proof::check_output(owner, request);
}

void verify_session_settings_observation_history(session_proof::Session owner, settings_history_proof::Request request)
{
    settings_history_proof::check_observations(owner, request);
}
