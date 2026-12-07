// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <cmath>
#include <map>
#include <numbers>
#include <modules/land_detector/MulticopterLandDetector.h>
#include <px4_platform_common/param.h>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/vehicle_imu_status.h>

namespace formal_eskf::testing
{
namespace
{
// Only the physical input stream and clock are supplied. The pinned producer
// owns landed/at_rest, and the real module retains and consumes its publication.
class RestFixture
{
public:
    void step()
    {
        auto const epoch = input.imu.timestamp_sample + 4000;
        if (send_detector)
        {
            clock_us = epoch;
            actuator_armed_s armed{};
            armed.timestamp = epoch;
            expect(armed_pub.publish(armed), "publish disarmed producer input");
            vehicle_acceleration_s accel{};
            accel.timestamp = epoch;
            accel.xyz[2] = -9.80665f;
            expect(accel_pub.publish(accel), "publish stationary acceleration to land detector");
            vehicle_angular_velocity_s angular{};
            angular.timestamp = angular.timestamp_sample = epoch;
            angular.xyz[2] = moving ? .1f : 0.f;
            expect(angular_pub.publish(angular), "publish angular motion to the actual land detector");
            vehicle_imu_status_s status{};
            status.timestamp = epoch;
            status.gyro_device_id = input.imu.gyro_device_id;
            status.accel_vibration_metric = vibrating ? 2.f : 0.f;
            expect(imu_status_pub.publish(status), "publish selected IMU vibration evidence");
            sensor_selection_s selection{};
            selection.timestamp = epoch;
            selection.gyro_device_id = status.gyro_device_id;
            expect(selection_pub.publish(selection), "select matching real producer status stream");
            detector.Run();
            expect(land_sub.copy(&land), "real land detector produces a message");
        }
        input.step();
        expect(!input.filter.m_session.fault(), "rest/context changes preserve numerical operation");
    }

    void advance(unsigned milliseconds)
    {
        for (unsigned i = 0; i < milliseconds / 4; ++i)
        {
            step();
        }
    }

    ImuFixture input;
    land_detector::MulticopterLandDetector detector;
    bool send_detector = true, moving{}, vibrating{};
    vehicle_land_detected_s land{};
    uORB::Subscription land_sub{ORB_ID(vehicle_land_detected)};
    uORB::Publication<actuator_armed_s> armed_pub{ORB_ID(actuator_armed)};
    uORB::Publication<vehicle_acceleration_s> accel_pub{ORB_ID(vehicle_acceleration)};
    uORB::Publication<vehicle_angular_velocity_s> angular_pub{ORB_ID(vehicle_angular_velocity)};
    uORB::Publication<vehicle_imu_status_s> imu_status_pub{ORB_ID(vehicle_imu_status)};
    uORB::Publication<sensor_selection_s> selection_pub{ORB_ID(sensor_selection)};
};
} // namespace

void gravity_startup(bool parameter_enabled)
{
    std::int32_t const enabled = parameter_enabled;
    expect(param_set_no_notification(param_find("FESKF_GRAV_EN"), &enabled) == 0,
           "set startup gravity request before module construction");
    RestFixture test;
    auto & session = test.input.filter.m_session;
    expect(!session.tilt_alignment().aligned(), "a real IMU seed is not completed tilt alignment");
    bool initial = false, aligned = false, before_tilt = false;
    std::uint64_t last_success = 0, last_attempts = 0;
    // staged-ins.md defines a 60 s gravity-only refinement criterion;
    // the default ZUPT fixture's shorter observation window is not that limit.
    for (unsigned i = 0; i < 15000; ++i)
    {
        bool const was_aligned = session.tilt_alignment().aligned();
        auto const old_corrections = session.gravity().corrections;
        test.step();
        before_tilt |= !was_aligned && session.gravity().corrections > old_corrections;
        auto const & z = session.m_zero_velocity.state();
        if (z.attempts != last_attempts)
        {
            expect(z.fused && z.last_success_us == session.fusion_time_us() &&
                       z.last_success_us - last_success > 200000 && z.attempts == last_attempts + 1,
                   "one successful stationary operation per eligible delayed epoch, strictly beyond 200 ms");
            initial |= z.variance == .000001;
            aligned |= z.variance == .04;
            last_success = z.last_success_us;
            last_attempts = z.attempts;
        }
    }
    bool const gravity = ESKF_CFG_GRAVITY_AIDING && parameter_enabled;
    auto const cap = session.capabilities(clock_us);
    expect(session.initialized() && session.gravity_enabled() == gravity &&
               session.tilt_alignment().aligned() == bool(gravity || ESKF_ZUPT) &&
               cap.attitude.available == bool(gravity || ESKF_ZUPT),
           "only enabled real refinement mechanisms provide tilt service from the unchanged startup priors");
    if (gravity || ESKF_ZUPT)
    {
        auto const q = session.state().q_nb.coefficients();
        double const down_alignment = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
        expect(down_alignment >= std::cos(3. * std::numbers::pi / 180.),
               "static gravity truth meets the staged profile's three-degree endpoint tilt bound");
    }
    expect(!cap.heading.available && !cap.horizontal_position.available && !cap.global_position.available &&
               !session.navigation_frame().initialized(),
           "stationary constraints grant neither referenced heading nor geographical navigation");
    expect((session.gravity().samples > 0) == bool(ESKF_CFG_GRAVITY_AIDING) &&
               (session.gravity().corrections > 0) == gravity && before_tilt == gravity,
           "runtime OFF retains sampling; build OFF removes it; refinement has no circular alignment gate");
    expect(ESKF_ZUPT ? (initial && aligned && last_attempts > 0) : last_attempts == 0,
           "independently compiled stationary update uses both specified variances, or makes no attempts");
    estimator_status_flags_s flags{};
    uORB::Subscription flags_sub{ORB_ID(estimator_status_flags)};
    expect(flags_sub.copy(&flags) && !flags.cs_gnss_pos && !flags.cs_gnss_vel && !flags.cs_gps_hgt,
           "published source flags never identify ZUPT as GNSS");
}

void gravity_rest_producer(bool vibration)
{
    RestFixture test;
    test.advance(4000);
    auto & session = test.input.filter.m_session;
    expect(test.land.landed && test.land.at_rest && session.m_imu_context.land.known &&
               session.m_imu_context.land.at_rest && session.m_zero_velocity.state().successes > 0,
           "actual selected producer rest reaches delayed stationary correction");
    auto const first = session.m_zero_velocity.state().successes;
    test.vibrating = vibration;
    test.moving = !vibration;
    test.advance(400);
    expect(test.land.landed && !test.land.at_rest && !session.m_imu_context.land.at_rest &&
               !session.m_zero_velocity.state().sample.at_rest,
           "real angular/vibration departure leaves landed true but denies delayed ZUPT");
    auto const stopped = session.m_zero_velocity.state().successes;
    expect(stopped >= first, "already retained pre-departure rest may finish before the delayed boundary");
    test.advance(400);
    expect(session.m_zero_velocity.state().successes == stopped, "landed alone cannot resume stationary updates");

    test.moving = test.vibrating = false;
    test.advance(800);
    expect(!test.land.at_rest, "producer's independent one-second rest recovery has not elapsed");
    test.advance(600);
    expect(test.land.at_rest && session.m_zero_velocity.state().successes > stopped,
           "actual producer recovery and retained context restore eligible stationary updates");
    test.send_detector = false;
    test.advance(2600);
    expect(!session.m_imu_context.land.known && !session.m_zero_velocity.state().sample.at_rest,
           "expired producer context is unavailable despite the retained at_rest bit");
    auto const stale = session.m_zero_velocity.state().successes;
    test.advance(400);
    expect(session.m_zero_velocity.state().successes == stale, "stale context cannot refresh stationary success");
    test.send_detector = true;
    test.advance(400);
    expect(session.m_zero_velocity.state().successes > stale,
           "a fresh actual producer publication restores context without resetting prior covariance");
}

void gravity_delayed_sample()
{
    std::int32_t const disabled = 0;
    expect(param_set_no_notification(param_find("FESKF_GRAV_EN"), &disabled) == 0,
           "retain sampling while isolating its numerical oracle from correction");
    ImuFixture test;
    auto & session = test.filter.m_session;
    std::map<std::uint64_t, vehicle_imu_s> sent;
    long double x = 0, y = 0, z = 0, filtered_x = 0, filtered_y = 0, filtered_z = 0;
    unsigned partial = 0, completed = 0;
    auto last_epoch = session.fusion_time_us();
    // Every real sample integrates gyro over 4 ms and acceleration over 4.2 ms.
    // This constant accel cadence has an independent two-sample/8.4 ms oracle.
    test.imu.delta_velocity_dt = 4200;
    test.imu.delta_velocity[0] = .001f;
    test.imu.delta_velocity[1] = -.002f;
    test.imu.delta_velocity[2] = float(-9.80665 * .0042);
    test.imu.delta_angle[2] = .001f;
    for (unsigned tick = 0; tick < 250; ++tick)
    {
        auto const next = test.imu.timestamp_sample + 4000;
        sent.emplace(next, test.imu);
        test.step();
        expect(!session.fault(), "unequal valid integration periods remain admissible through Run");
        if (session.fusion_time_us() == last_epoch)
        {
            continue;
        }
        last_epoch = session.fusion_time_us();
        auto const found = sent.find(last_epoch);
        expect(found != sent.end(), "every consumed delayed interval has one actual input provenance");
        if (found == sent.end())
        {
            continue;
        }
        auto const & sample = found->second;
        long double const angle = sample.delta_angle[2], c = std::cos(angle), s = std::sin(angle);
        long double const vx = sample.delta_velocity[0], vy = sample.delta_velocity[1];
        auto const next_x = c * x + s * y + (vx + c * vx + s * vy) / 2;
        y = -s * x + c * y + (vy - s * vx + c * vy) / 2;
        x = next_x;
        z += sample.delta_velocity[2];
        ++partial;
        if (partial == 2)
        {
            ++completed;
            filtered_x = completed == 1 ? x / .0084L : .9L * filtered_x + .1L * x / .0084L;
            filtered_y = completed == 1 ? y / .0084L : .9L * filtered_y + .1L * y / .0084L;
            filtered_z = completed == 1 ? z / .0084L : .9L * filtered_z + .1L * z / .0084L;
            auto const actual = session.m_gravity.sampler.m_magnitude.filtered_specific_force_b();
            expect(session.gravity().samples == completed && session.gravity().interval_us == 8400 &&
                       std::abs(actual(0) - double(filtered_x)) < 1e-10 &&
                       std::abs(actual(1) - double(filtered_y)) < 1e-10 &&
                       std::abs(actual(2) - double(filtered_z)) < 1e-10,
                   "delayed force transport uses measured angle, acceleration duration and raw m/s^2 units");
            x = y = z = 0;
            partial = 0;
        }
        expect(session.m_gravity.sampler.m_samples == partial && session.gravity().corrections == 0,
               "non-overlapping partial intervals and runtime-disabled correction have no duplicate work");
    }
    expect(completed > 50, "exercise repeated emissions after the actual delayed horizon fills");
}
} // namespace formal_eskf::testing
