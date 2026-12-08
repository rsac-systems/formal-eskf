// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <modules/mc_att_control/mc_att_control.hpp>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <cmath>

namespace formal_eskf::testing
{
void consumer_manual_heading()
{
    struct ControlledAttitude : MulticopterAttitudeControl
    {
        using ::px4::WorkItem::Run;
    };

    enum class Scenario
    {
        locked,
        unlocked,
        late_start,
        skipped_publications,
        rollover,
        manual_entry,
        disabled,
        stick
    };

    // Consumer-boundary fixtures: the real producer/reset sequence is covered by staged_consumers.
    for (auto const scenario :
         {Scenario::locked, Scenario::unlocked, Scenario::late_start, Scenario::skipped_publications,
          Scenario::rollover, Scenario::manual_entry, Scenario::disabled, Scenario::stick})
    {
        ControlledAttitude controller;
        uORB::Publication<vehicle_attitude_s> attitude_pub{ORB_ID(vehicle_attitude)};
        uORB::Publication<vehicle_local_position_s> local_pub{ORB_ID(vehicle_local_position)};
        uORB::Publication<vehicle_control_mode_s> mode_pub{ORB_ID(vehicle_control_mode)};
        uORB::Publication<manual_control_setpoint_s> manual_pub{ORB_ID(manual_control_setpoint)};
        uORB::Subscription rates_sub{ORB_ID(vehicle_rates_setpoint)};
        vehicle_rates_setpoint_s rates{};
        rates_sub.copy(&rates);

        constexpr float old_yaw = .4f, delta = -.6f, new_yaw = old_yaw + delta;
        vehicle_attitude_s attitude{};
        matrix::Quatf(matrix::Eulerf(0.f, 0.f, old_yaw)).copyTo(attitude.q);
        attitude.delta_q_reset[0] = 1.f;
        attitude.quat_reset_counter = scenario == Scenario::rollover ? 255 : 0;
        vehicle_local_position_s local{};
        local.heading_good_for_control = scenario != Scenario::unlocked;
        local.unaided_heading = NAN;
        vehicle_control_mode_s mode{};
        mode.flag_control_attitude_enabled = scenario != Scenario::disabled;
        mode.flag_control_manual_enabled = scenario != Scenario::manual_entry;
        manual_control_setpoint_s manual{};
        manual.valid = true;
        manual.throttle = .5f;

        auto publish = [&]
        {
            clock_us += 4000;
            attitude.timestamp = attitude.timestamp_sample = local.timestamp = mode.timestamp = manual.timestamp =
                clock_us;
            expect(attitude_pub.publish(attitude) && local_pub.publish(local) && mode_pub.publish(mode) &&
                       manual_pub.publish(manual),
                   "manual reset fixture reaches actual consumer subscriptions");
            controller.Run();
        };
        if (scenario != Scenario::late_start)
        {
            publish();
        }

        matrix::Quatf(matrix::Eulerf(0.f, 0.f, new_yaw)).copyTo(attitude.q);
        matrix::Quatf(matrix::Eulerf(0.f, 0.f, delta)).copyTo(attitude.delta_q_reset);
        attitude.quat_reset_counter =
            scenario == Scenario::rollover ? 0 : (scenario == Scenario::skipped_publications ? 3 : 1);
        local.heading_good_for_control = true;
        mode.flag_control_attitude_enabled = mode.flag_control_manual_enabled = true;
        manual.yaw = scenario == Scenario::stick ? .5f : 0.f;
        publish();

        float const target = matrix::Eulerf(controller._attitude_control._attitude_setpoint_q).psi();
        expect(std::abs(matrix::wrap_pi(target - new_yaw)) < 2e-6f &&
                   controller._quat_reset_counter == attitude.quat_reset_counter,
               "first reset transforms retained state before creating a target in the new heading frame");
        expect(rates_sub.update(&rates) && std::isfinite(rates.yaw) &&
                   (scenario == Scenario::stick ? rates.yaw > 0.f : std::abs(rates.yaw) < 1e-4f),
               "zero stick retains physical heading and nonzero stick retains its commanded yaw rate");
        float const retained = target;
        publish();
        expect(std::abs(matrix::wrap_pi(matrix::Eulerf(controller._attitude_control._attitude_setpoint_q).psi() -
                                        retained)) < 2e-6f,
               "repeated reset metadata cannot rotate the target a second time");
    }
}
} // namespace formal_eskf::testing
