// SPDX-License-Identifier: BSD-3-Clause
#include "FormalEskf.hpp"
#include "ModuleTest.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <thread>
#include <uORB/uORBDeviceNode.hpp>

namespace formal_eskf::testing
{
namespace
{
namespace profile = formal_eskf::px4::profile;

constexpr unsigned ticks(unsigned microseconds)
{
    return (microseconds + profile::input_period_us - 1) / profile::input_period_us;
}

int command(char const * operation)
{
    char name[] = "formal_eskf";
    char argument[16]{};
    std::snprintf(argument, sizeof(argument), "%s", operation);
    char * arguments[]{name, argument};
    return FormalEskf::main(2, arguments);
}

uORB::DeviceNode * imu_node(FormalEskf & filter)
{
    return static_cast<uORB::DeviceNode *>(filter.m_imu_sub._subscription.get_node());
}

void stop_owner(bool with_reader = false)
{
    auto * filter = FormalEskf::get_instance();
    expect(filter != nullptr, "stop has a live module owner");
    if (filter == nullptr)
    {
        return;
    }
    auto * node = imu_node(*filter);
    expect(node != nullptr && node->_callbacks.size() == 1, "one IMU callback belongs to the live module");

    int stop_result = -1;
    std::thread stopper([&] { stop_result = command("stop"); });
    auto const deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!filter->should_exit() && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::yield();
    }
    expect(filter->should_exit(), "the real stop command requests owner shutdown");
    // Drive the requested owner callback synchronously. Actual scheduling is I-18.
    if (with_reader)
    {
        expect(pthread_mutex_lock(&px4_modules_mutex) == 0, "hold the real CLI reader lifetime guard");
        std::atomic<bool> cleanup_waiting{};
        std::thread owner(
            [&]
            {
                module_lock_probe = &cleanup_waiting;
                filter->Run();
                module_lock_probe = nullptr;
            });
        auto const reader_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!cleanup_waiting.load() && std::chrono::steady_clock::now() < reader_deadline)
        {
            std::this_thread::yield();
        }
        bool const retained = cleanup_waiting.load() && FormalEskf::get_instance() == filter;
        expect(retained, "owner cleanup actually reaches the lifecycle lock while the reader still owns the object");
        if (retained)
        {
            FormalEskf::Diagnostics view;
            expect(filter->read_diagnostics(view) && view.predictions > 0,
                   "the retained reader can inspect a populated session snapshot until it releases ownership");
        }
        expect(pthread_mutex_unlock(&px4_modules_mutex) == 0, "release the CLI reader lifetime guard");
        owner.join();
    }
    else
    {
        filter->Run();
    }
    stopper.join();
    expect(stop_result == 0 && FormalEskf::get_instance() == nullptr && !FormalEskf::is_running(),
           "normal CLI stop releases the single owner and task identity");
    expect(node != nullptr && node->_callbacks.empty() && live_module_perf_counters() == 0,
           "shutdown removes callbacks and releases all three perf counters");
}

// Publish actual queued inputs; no session readiness or fusion result is fabricated.
class Inputs
{
public:
    void step(FormalEskf & filter, std::uint32_t source = 101)
    {
        clock_us += profile::input_period_us;
        vehicle_imu_s imu{};
        imu.timestamp = clock_us;
        imu.timestamp_sample = clock_us;
        imu.delta_angle_dt = imu.delta_velocity_dt = profile::input_period_us;
        imu.delta_velocity[2] = float(-9.80665 * profile::input_period_us * 1e-6);
        imu.accel_device_id = source;
        imu.gyro_device_id = source + 1;
        expect(m_imu.publish(imu), "publish lifecycle IMU input");

        if (++m_steps % ticks(52000) == 0)
        {
            sensor_gps_s gps{};
            gps.timestamp = gps.timestamp_sample = clock_us;
            gps.device_id = source + 100;
            gps.fix_type = 3;
            gps.satellites_used = 12;
            gps.latitude_deg = 47.397742;
            gps.longitude_deg = 8.545594;
            gps.altitude_msl_m = 488.;
            gps.altitude_ellipsoid_m = 535.;
            gps.hdop = 0.7f;
            gps.vdop = 0.9f;
            gps.eph = 0.7f;
            gps.epv = 1.f;
            gps.s_variance_m_s = 0.2f;
            gps.vel_ned_valid = true;
            expect(m_gps.publish(gps), "publish lifecycle GNSS input");
        }
        if (m_steps % ticks(20000) == 0)
        {
            vehicle_magnetometer_s mag{};
            mag.timestamp = mag.timestamp_sample = clock_us;
            mag.device_id = source + 200;
            mag.magnetometer_ga[0] = 0.22f;
            mag.magnetometer_ga[1] = 0.01f;
            mag.magnetometer_ga[2] = 0.43f;
            expect(m_mag.publish(mag), "publish lifecycle magnetic input");
        }
        if (m_steps % ticks(12000) == 0)
        {
            vehicle_air_data_s baro{};
            baro.timestamp = baro.timestamp_sample = clock_us;
            baro.baro_device_id = source + 300;
            baro.baro_alt_meter = 488.f;
            expect(m_baro.publish(baro), "publish lifecycle barometric input");
        }
        vehicle_land_detected_s land{};
        land.timestamp = clock_us;
        land.landed = land.at_rest = true;
        expect(m_land.publish(land), "publish lifecycle land context");
        filter.Run();
    }

private:
    unsigned m_steps{};
    uORB::Publication<vehicle_imu_s> m_imu{ORB_ID(vehicle_imu)};
    uORB::Publication<sensor_gps_s> m_gps{ORB_ID(vehicle_gps_position)};
    uORB::Publication<vehicle_magnetometer_s> m_mag{ORB_ID(vehicle_magnetometer)};
    uORB::Publication<vehicle_air_data_s> m_baro{ORB_ID(vehicle_air_data)};
    uORB::Publication<vehicle_land_detected_s> m_land{ORB_ID(vehicle_land_detected)};
};

void expect_cold(FormalEskf const & filter)
{
    auto const & session = filter.m_session;
    expect(!session.initialized() && session.fusion_time_us() == 0 && session.imu_history().latest_time_us() == 0 &&
               session.m_observations.entries() == std::array<std::size_t, 3>{0, 0, 0} &&
               !session.gnss_state().quality_result.qualified && session.gnss_state().corrections == 0 &&
               session.magnetic_state().corrections == 0 && session.resets().odometry_count == 0 &&
               session.resets().attitude_count == 0 && !session.model_request().required,
           "replacement has no retained history, qualification, corrections, reset or pending model event");
}
} // namespace

void lifecycle_commands()
{
    expect(command("status") != 0 && command("stop") == 0, "status/stop handle an absent owner");
    expect(command("start") == 0, "start through the real CLI entry point");
    auto * first = FormalEskf::get_instance();
    if (first == nullptr)
    {
        expect(false, "CLI start must create the module");
        return;
    }
    expect_cold(*first);
    expect(command("status") == 0 && command("start") != 0 && FormalEskf::get_instance() == first &&
               live_module_perf_counters() == 3,
           "duplicate start cannot replace the owner or acquire another set of resources");
    Inputs inputs;
    for (unsigned i = 0; i < ticks(34000000); ++i)
    {
        inputs.step(*first);
    }
    expect(!first->m_session.fault() && first->m_session.gnss_state().quality_result.qualified &&
               first->m_session.gnss_state().corrections > 0 && first->m_session.magnetic_state().corrections > 0,
           "the stopping instance has actually qualified/fused sources, not only allocated empty histories");
    auto const last_epoch = first->m_session.imu_history().latest_time_us();
    auto const pending = first->m_session.m_observations.entries();
    auto const length = first->m_session.imu_history().configuration().imu_length;
    auto const lag = first->m_session.output_predictor().current().time_us - first->m_session.fusion_time_us();
    expect(first->m_session.imu_history().entries() == length &&
               (ESKF_CFG_IMU_ACCUMULATION ? (lag >= 200000 && lag < 216000)
                                          : lag == (length - 1) * profile::input_period_us) &&
               pending[0] > 0 && pending[1] > 0 && pending[2] > 0,
           "shutdown retains the completed-step IMU lag and pending GNSS, magnetic and barometric observations");
    stop_owner(true);
    expect(command("status") != 0 && command("stop") == 0, "repeated stop leaves no live CLI object");

    expect(command("start") == 0, "restart through the real CLI");
    auto * second = FormalEskf::get_instance();
    if (second == nullptr)
    {
        expect(false, "restart creates a replacement owner");
        return;
    }
    expect_cold(*second);
    int const attitude_sub = orb_subscribe(ORB_ID(vehicle_attitude));
    vehicle_attitude_s attitude{};
    expect(attitude_sub >= 0 && orb_copy(ORB_ID(vehicle_attitude), attitude_sub, &attitude) == 0 &&
               attitude.timestamp == 0 && attitude.timestamp_sample == 0 && std::isnan(attitude.q[0]),
           "restart replaces the previously healthy attitude with an invalid startup record");
    if (attitude_sub >= 0)
    {
        orb_unsubscribe(attitude_sub);
    }
    inputs.step(*second, 501);
    expect(second->m_session.initialized() && !second->m_session.fault() &&
               second->m_session.imu_history().source().accelerometer_id == 501 &&
               second->m_session.imu_history().latest_time_us() > last_epoch &&
               second->m_session.imu_history().delayed() == nullptr &&
               !second->m_session.gnss_state().quality_result.qualified,
           "restart seeds the new source and requires a new history/qualification interval");
    stop_owner();
}

void lifecycle_resources()
{
    enum class Failure
    {
        allocation,
        output_perf,
        fusion_perf,
        cycle_perf,
        callback
    };
    for (auto failure :
         {Failure::allocation, Failure::output_perf, Failure::fusion_perf, Failure::cycle_perf, Failure::callback})
    {
        dependency_failures = {};
        switch (failure)
        {
        case Failure::allocation:
            dependency_failures.allocation = true;
            break;
        case Failure::output_perf:
            dependency_failures.perf_name = "formal_eskf: output";
            break;
        case Failure::fusion_perf:
            dependency_failures.perf_name = "formal_eskf: fusion";
            break;
        case Failure::cycle_perf:
            dependency_failures.perf_name = "formal_eskf: cycle";
            break;
        case Failure::callback:
            dependency_failures.callback = true;
            break;
        }
        expect(command("start") != 0 && FormalEskf::get_instance() == nullptr && !FormalEskf::is_running() &&
                   live_module_perf_counters() == 0,
               "each resource failure rolls back CLI owner identity and successfully allocated perf resources");
        expect(failure != Failure::callback || dependency_failures.callback_failures > 0,
               "callback failure reached the real registration dependency");
        dependency_failures = {};
        expect(command("start") == 0, "clean retry succeeds after resource failure");
        stop_owner();
    }

    {
        FormalEskf filter;
        dependency_failures.init_mutex = &filter.m_diagnostics_mutex;
        expect(!filter.init() && !filter.m_diagnostics_ready && !filter.m_imu_sub.registered(),
               "failed diagnostics mutex prevents registration and does not mark it initialized");
        dependency_failures = {};
    }
    expect(live_module_perf_counters() == 0 && command("start") == 0,
           "mutex failure releases perf resources and permits a clean CLI startup");
    stop_owner();
}

void lifecycle_publication(orb_id_t topic, bool allocation_failure)
{
    {
        FormalEskf filter;
        dependency_failures.publication = allocation_failure ? nullptr : topic;
        dependency_failures.first_write = allocation_failure ? topic : nullptr;
        expect(!filter.init() && !filter.m_imu_sub.registered() && !filter.m_session.initialized(),
               "failed topic preparation cannot register callbacks or expose an initialized session");
        expect(!allocation_failure || dependency_failures.allocation_failures == 1,
               "the real first-write allocation, not an invented publication result, was rejected");
        dependency_failures = {};
    }
    expect(live_module_perf_counters() == 0, "publication failure releases module perf resources");
    expect(command("start") == 0, "a clean startup prepares all topics after the injected failure");
    auto * filter = FormalEskf::get_instance();
    if (filter == nullptr)
    {
        expect(false, "publication retry creates an owner");
        return;
    }
    expect_cold(*filter);
    int const subscription = orb_subscribe(topic);
    std::array<unsigned char, 512> data{};
    expect(subscription >= 0 && topic->o_size <= data.size() && orb_copy(topic, subscription, data.data()) == 0,
           "retry creates actual topic storage");
    std::uint64_t epoch{};
    std::memcpy(&epoch, data.data(), sizeof(epoch));
    expect(epoch == 0, "prepared output is not stamped as a fresh valid estimate");
    if (subscription >= 0)
    {
        orb_unsubscribe(subscription);
    }
    stop_owner();
}
} // namespace formal_eskf::testing
