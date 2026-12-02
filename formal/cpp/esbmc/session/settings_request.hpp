// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "support.hpp"

namespace settings_history_proof
{
using session_proof::Session;

enum class Setting
{
    gravity,
    magnetic,
    positions,
    gnss,
    view
};

struct Request
{
    Setting setting;
    bool gravity;
    Session::magnetic_model_type::Settings magnetic;
    Session::SensorPositions positions;
    formal_eskf::runtime::GnssControls gnss;
};

// Same unrestricted, value-separated requests as configuration.cpp. Frame
// observers execute the actual setting APIs; admission/results are checked there.
void apply(Session & owner, Request const & request)
{
    switch (request.setting)
    {
    case Setting::gravity:
        (void)owner.configure_gravity(request.gravity);
        break;
    case Setting::magnetic:
        (void)owner.configure_magnetic(request.magnetic);
        break;
    case Setting::positions:
        (void)owner.configure_sensor_positions(request.positions);
        break;
    case Setting::gnss:
        (void)owner.configure_gnss(request.gnss);
        break;
    case Setting::view:
        (void)owner.configuration();
        break;
    }
}

} // namespace settings_history_proof
